// The xArm Gripper's register reads, through the library's own UxbusCmd.
//
// The controller's reply to a read over the robot's RS-485 starts with the
// host id: [host_id, unit_id, 0x03, byte_count, data (2 * count bytes)], and
// every reader takes the data from index 4. A read of `count` registers must
// therefore copy 4 + 2 * count bytes. The SDK's gripper_modbus_r16s gives
// 3 + 2 * count (SDK commit e900e5e), so the last byte was lost: pulse 840
// read 768 and an error code read 0. xarm_sdk/CMakeLists.txt corrects it in
// the copy of uxbus_cmd.cc the library is built from; without that these
// tests fail.
//
// FakeLink stands in for UxbusCmdTcp: it overrides the transport's two
// private virtuals and copies its reply into the caller's buffer the way
// UxbusCmdTcp::_recv_modbus_response does for the private protocol, at most
// ret_len bytes.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <vector>

#include "gtest/gtest.h"

#include "xarm/core/common/data_type.h"
#include "xarm/core/instruction/servo3_config.h"
#include "xarm/core/instruction/uxbus_cmd.h"
#include "xarm/core/instruction/uxbus_cmd_config.h"

namespace
{

// Read, not bound to a reference: the SDK declares these in-class without a
// definition, so EXPECT_EQ on them directly would not link.
const int kHostId = UXBUS_CONF::ROBOT_RS485_HOST_ID;
const int kGripperId = UXBUS_CONF::GRIPPER_ID;
const int kCurrPos = SERVO3_RG::CURR_POS;
const int kErrCode = SERVO3_RG::ERR_CODE;

class FakeLink : public UxbusCmd
{
public:
  // The registers the gripper answers with, 2 bytes each, high byte first.
  std::vector<unsigned char> registers;
  // Bytes after the registers in the reply. A frame never has them; here
  // they make the copy stop at ret_len alone, so the cap itself is tested.
  std::vector<unsigned char> trailing;
  // What the SDK sent and the ret_len it gave for the reply.
  std::vector<unsigned char> request;
  int ret_len = -1;

private:
  // The SDK's signatures, unsigned short included.
  int _send_modbus_request(
    unsigned char, unsigned char * pdu_data,
    unsigned short pdu_len, int) override  // NOLINT(runtime/int)
  {
    request.assign(pdu_data, pdu_data + pdu_len);
    return 1;  // the transaction id
  }

  int _recv_modbus_response(
    unsigned char, unsigned short, unsigned char * ret_data,  // NOLINT(runtime/int)
    unsigned short len, int, int) override  // NOLINT(runtime/int)
  {
    ret_len = len;
    // [host_id, unit_id, function code] as sent, then the byte count.
    std::vector<unsigned char> reply(request.begin(), request.begin() + 3);
    reply.push_back(static_cast<unsigned char>(registers.size()));
    reply.insert(reply.end(), registers.begin(), registers.end());
    reply.insert(reply.end(), trailing.begin(), trailing.end());
    if (ret_data != nullptr) {
      std::copy_n(reply.begin(), std::min<size_t>(reply.size(), len), ret_data);
    }
    return 0;
  }
};

std::vector<unsigned char> be32(int32_t value)
{
  const uint32_t v = static_cast<uint32_t>(value);
  return {
    static_cast<unsigned char>(v >> 24), static_cast<unsigned char>(v >> 16),
    static_cast<unsigned char>(v >> 8), static_cast<unsigned char>(v)};
}

TEST(GripperModbusRead, PositionKeepsAllFourBytes)
{
  // 840: nearly open (it read 768 on the real gripper). 454: about half-way.
  // -100: the bottom of the pulse range, every byte nonzero. 0x12345678: the
  // byte order.
  for (const int32_t pulse : {840, 454, 0, -100, 0x12345678}) {
    FakeLink fake;
    fake.registers = be32(pulse);
    fake.trailing = {0xEE, 0xEE};
    int read = 0;
    EXPECT_EQ(fake.gripper_modbus_get_pos(&read), 0);
    EXPECT_EQ(read, pulse);
    EXPECT_EQ(fake.ret_len, 4 + 2 * 2);
    const std::vector<unsigned char> sent = {
      static_cast<unsigned char>(kHostId), static_cast<unsigned char>(kGripperId), 0x03,
      static_cast<unsigned char>(kCurrPos >> 8), static_cast<unsigned char>(kCurrPos & 0xFF),
      0x00, 0x02};
    EXPECT_EQ(fake.request, sent);
  }
}

TEST(GripperModbusRead, ErrorCodeKeepsItsLowByte)
{
  for (const int code : {17, 0, 0x0123}) {
    FakeLink fake;
    fake.registers = {
      static_cast<unsigned char>(code >> 8), static_cast<unsigned char>(code & 0xFF)};
    int read = -1;
    EXPECT_EQ(fake.gripper_modbus_get_errcode(&read), 0);
    EXPECT_EQ(read, code);
    EXPECT_EQ(fake.ret_len, 4 + 2 * 1);
    ASSERT_GE(fake.request.size(), 5u);
    EXPECT_EQ(fake.request[3], kErrCode >> 8);
    EXPECT_EQ(fake.request[4], kErrCode & 0xFF);
  }
}

TEST(GripperModbusRead, CopyEndsAfterTheData)
{
  // XArmAPI::get_gripper_status and get_gripper_version read one register
  // into unsigned char val[6]: the copy must fill it and write nothing past
  // 4 + 2 * count.
  const unsigned char canary = 0xA5;
  for (const int count : {1, 2}) {
    FakeLink fake;
    fake.registers = {0x12, 0x34, 0x56, 0x78};
    fake.registers.resize(2 * count);
    fake.trailing = {0xEE, 0xEE, 0xEE, 0xEE};
    unsigned char buf[16];
    std::fill(std::begin(buf), std::end(buf), canary);
    EXPECT_EQ(fake.gripper_modbus_r16s(0x0000, count, buf), 0);
    const size_t end = 4 + 2 * count;
    EXPECT_EQ(fake.ret_len, static_cast<int>(end));
    EXPECT_EQ(buf[0], kHostId);
    EXPECT_EQ(buf[1], kGripperId);
    EXPECT_EQ(buf[2], 0x03);
    EXPECT_EQ(buf[3], 2 * count);
    for (int i = 0; i < 2 * count; ++i) {
      EXPECT_EQ(buf[4 + i], fake.registers[i]) << "count " << count << ", data byte " << i;
    }
    for (size_t i = end; i < sizeof(buf); ++i) {
      EXPECT_EQ(buf[i], canary) << "count " << count << ", written past the reply at " << i;
    }
    EXPECT_EQ(bin8_to_16(&buf[4]), 0x1234);
  }
}

}  // namespace
