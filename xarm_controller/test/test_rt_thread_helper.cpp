#include "xarm_controller/hardware/rt_thread_helper.h"

#include <gtest/gtest.h>

#include <string>

TEST(RtThreadHelper, TrimCommStripsTrailingNewlines)
{
  EXPECT_EQ(uf_robot_hardware::trim_comm("xarm_cmd_rx\n"), "xarm_cmd_rx");
  EXPECT_EQ(uf_robot_hardware::trim_comm("xarm_cmd_rx\r\n"), "xarm_cmd_rx");
  EXPECT_EQ(uf_robot_hardware::trim_comm("xarm_cmd_rx"), "xarm_cmd_rx");
  EXPECT_EQ(uf_robot_hardware::trim_comm(""), "");
}

TEST(RtThreadHelper, EmptyTargetIsNoOp)
{
  auto res = uf_robot_hardware::promote_threads_named("");
  EXPECT_EQ(res.status, 0);
  res = uf_robot_hardware::promote_threads_named(nullptr);
  EXPECT_EQ(res.status, 0);
}

TEST(RtThreadHelper, NonRealtimeCallerIsNoOp)
{
  auto res = uf_robot_hardware::promote_threads_named("xarm_cmd_rx");
#if defined(__linux__)
  if (!uf_robot_hardware::is_realtime_policy(res.policy)) {
    EXPECT_EQ(res.status, 0);
  } else {
    EXPECT_GE(res.status, 0);
  }
#else
  EXPECT_EQ(res.status, 0);
#endif
}
