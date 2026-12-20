cmake_minimum_required(VERSION 3.5)
project(xarm_sdk)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic
    -Wno-sign-compare
    -Wno-unused-parameter 
    -Wno-unused-variable
    -Wno-unused-but-set-variable
    -Wno-type-limits
  )
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

set(CXX_SDK_DIR cxx)
set(CXX_SDK_INC ${CXX_SDK_DIR}/include)
set(CXX_SDK_SRC ${CXX_SDK_DIR}/src)

set(CXX_SDK_SRC_XARM ${CXX_SDK_SRC}/xarm)
set(CXX_SDK_SRC_XARM_WRAPPER ${CXX_SDK_SRC_XARM}/wrapper)
set(CXX_SDK_SRC_XARM_CORE ${CXX_SDK_SRC_XARM}/core)
set(CXX_SDK_SRC_SERIAL ${CXX_SDK_SRC}/serial)

if(NOT EXISTS ${PROJECT_SOURCE_DIR}/${CXX_SDK_INC}
  OR NOT EXISTS ${PROJECT_SOURCE_DIR}/${CXX_SDK_INC}/xarm/wrapper/xarm_api.h
  OR NOT EXISTS ${PROJECT_SOURCE_DIR}/${CXX_SDK_SRC_XARM_WRAPPER}
  OR NOT EXISTS ${PROJECT_SOURCE_DIR}/${CXX_SDK_SRC_XARM_CORE}
  OR NOT EXISTS ${PROJECT_SOURCE_DIR}/${CXX_SDK_SRC_SERIAL}
  OR NOT EXISTS ${PROJECT_SOURCE_DIR}/${CXX_SDK_SRC_XARM_WRAPPER}/xarm_api.cc
)
  message(FATAL_ERROR "xarm_sdk contains sub-modules, Please use the following command to get or update the sub-module code first
  $ git pull
  $ git submodule sync
  $ git submodule update --init --remote")
endif()

include_directories(
  ${CXX_SDK_INC}
  ${ament_INCLUDE_DIRS}
)

file(GLOB_RECURSE CXX_SDK_SRC_FILES ${CXX_SDK_SRC}/*.cc)
# list(APPEND CXX_SDK_SRC_FILE_LIST ${CXX_SDK_SRC_FILES})
set(CXX_SDK_SRC_FILE_LIST "")
foreach(f ${CXX_SDK_SRC_FILES})
  if (NOT f MATCHES "bak")
    list(APPEND CXX_SDK_SRC_FILE_LIST ${f}) 
  endif()
endforeach()

# The xArm Gripper's register reads lose their last byte in the SDK pinned
# here (v1.18.2, f367943). A read over the robot's RS-485 comes back from
# UxbusCmdTcp::_recv_modbus_response as
#   rx_data = [host_id, unit_id, 0x03, byte_count, data (2 * count bytes)]
# and every reader takes the data from rx_data[4] (gripper_modbus_get_pos and
# _get_errcode, XArmAPI::get_gripper_status and get_gripper_version;
# XArmAPI::set_rs485_data skips the same leading byte). SDK commit e900e5e
# caps that copy at the rx_len the caller gives, and gripper_modbus_r16s gives
# 3 + count * 2, one byte short: pulse 840 (0x348) reads 768 (0x300), a
# gripper error code reads 0, status and version lose their low byte.
# v1.18.1 did not cap the copy and read correctly.
# There is no fork of the SDK to fix it in, so the library is built from a
# copy of uxbus_cmd.cc whose gripper read gives 4 + count * 2. If the line is
# not found exactly once, the SDK has changed it: see whether it is fixed
# there and remove this block (test/test_gripper_modbus_read.cpp checks the
# reads either way). linear_motor_modbus_r16s/w16s have the same off-by-one
# and are left as they are: no linear motor on this robot.
set(UXBUS_CMD_SDK
  ${PROJECT_SOURCE_DIR}/${CXX_SDK_SRC_XARM_CORE}/instruction/uxbus_cmd.cc)
set(UXBUS_CMD_FIXED ${CMAKE_CURRENT_BINARY_DIR}/sdk_fix/uxbus_cmd.cc)
string(CONCAT GRIPPER_READ_SDK
  "// response of reading holding registers: "
  "unit_id + funcode + byte_count + 2 * count\n"
  "  int ret = tgpio_set_modbus_func(txdata, 6, rx_data, 3 + count * 2, "
  "UXBUS_CONF::ROBOT_RS485_HOST_ID")
string(CONCAT GRIPPER_READ_FIXED
  "// response of reading holding registers: "
  "host_id + unit_id + funcode + byte_count + 2 * count "
  "(corrected by xarm_sdk/CMakeLists.txt)\n"
  "  int ret = tgpio_set_modbus_func(txdata, 6, rx_data, 4 + count * 2, "
  "UXBUS_CONF::ROBOT_RS485_HOST_ID")
file(READ ${UXBUS_CMD_SDK} UXBUS_CMD_TEXT)
string(FIND "${UXBUS_CMD_TEXT}" "${GRIPPER_READ_SDK}" GRIPPER_READ_FIRST)
string(FIND "${UXBUS_CMD_TEXT}" "${GRIPPER_READ_SDK}" GRIPPER_READ_LAST
  REVERSE)
if(GRIPPER_READ_FIRST EQUAL -1
  OR NOT GRIPPER_READ_FIRST EQUAL GRIPPER_READ_LAST)
  message(FATAL_ERROR "xarm_sdk: the gripper read's rx_len in "
    "${UXBUS_CMD_SDK} is not the one this package corrects (3 + count * 2 "
    "in gripper_modbus_r16s, expected exactly once). The SDK has changed "
    "it: check whether it now copies 4 + count * 2 bytes and remove the "
    "substitution in xarm_sdk/CMakeLists.txt.")
endif()
string(REPLACE "${GRIPPER_READ_SDK}" "${GRIPPER_READ_FIXED}"
  UXBUS_CMD_TEXT "${UXBUS_CMD_TEXT}")
file(WRITE ${UXBUS_CMD_FIXED} "${UXBUS_CMD_TEXT}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${UXBUS_CMD_SDK})
list(FIND CXX_SDK_SRC_FILE_LIST ${UXBUS_CMD_SDK} UXBUS_CMD_INDEX)
if(UXBUS_CMD_INDEX EQUAL -1)
  message(FATAL_ERROR "xarm_sdk: ${UXBUS_CMD_SDK} is not among the sources")
endif()
list(REMOVE_AT CXX_SDK_SRC_FILE_LIST ${UXBUS_CMD_INDEX})
list(APPEND CXX_SDK_SRC_FILE_LIST ${UXBUS_CMD_FIXED})

# Name the SDK's TCP receive threads on Linux so the real-time hardware plugin
# can match the command socket thread ("xarm_cmd_rx") to the controller loop's
# SCHED_FIFO priority without touching the report thread ("xarm_rpt_rx") or
# modifying the pinned xarm_sdk/cxx submodule (see tools/arm_ident/README.md).
set(SOCKET_CC_SDK
  ${PROJECT_SOURCE_DIR}/${CXX_SDK_SRC_XARM_CORE}/port/socket.cc)
set(SOCKET_CC_FIXED ${CMAKE_CURRENT_BINARY_DIR}/sdk_fix/socket.cc)
file(READ ${SOCKET_CC_SDK} SOCKET_CC_TEXT)
set(SOCKET_INCLUDE_OLD "#include <errno.h>")
set(SOCKET_INCLUDE_NEW "#include <errno.h>\n#if defined(__linux__)\n#include <pthread.h>\n#endif")
set(SOCKET_RPT_OLD "void SocketPort::recv_report_proc(void) {")
set(SOCKET_RPT_NEW "void SocketPort::recv_report_proc(void) {\n#if defined(__linux__)\n  pthread_setname_np(pthread_self(), \"xarm_rpt_rx\");\n#endif")
set(SOCKET_CMD_OLD "void SocketPort::recv_proc(void) {")
set(SOCKET_CMD_NEW "void SocketPort::recv_proc(void) {\n#if defined(__linux__)\n  pthread_setname_np(pthread_self(), \"xarm_cmd_rx\");\n#endif")
foreach(MARKER_PAIR
  "SOCKET_INCLUDE_OLD|SOCKET_INCLUDE_NEW"
  "SOCKET_RPT_OLD|SOCKET_RPT_NEW"
  "SOCKET_CMD_OLD|SOCKET_CMD_NEW")
  string(REPLACE "|" ";" PAIR_LIST "${MARKER_PAIR}")
  list(GET PAIR_LIST 0 OLD_VAR)
  list(GET PAIR_LIST 1 NEW_VAR)
  string(FIND "${SOCKET_CC_TEXT}" "${${OLD_VAR}}" MATCH_FIRST)
  string(FIND "${SOCKET_CC_TEXT}" "${${OLD_VAR}}" MATCH_LAST REVERSE)
  if(MATCH_FIRST EQUAL -1 OR NOT MATCH_FIRST EQUAL MATCH_LAST)
    message(FATAL_ERROR "xarm_sdk: expected '${${OLD_VAR}}' exactly once in "
      "${SOCKET_CC_SDK} to name the SDK receive threads.")
  endif()
  string(REPLACE "${${OLD_VAR}}" "${${NEW_VAR}}" SOCKET_CC_TEXT "${SOCKET_CC_TEXT}")
endforeach()
file(WRITE ${SOCKET_CC_FIXED} "${SOCKET_CC_TEXT}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${SOCKET_CC_SDK})
list(FIND CXX_SDK_SRC_FILE_LIST ${SOCKET_CC_SDK} SOCKET_CC_INDEX)
if(SOCKET_CC_INDEX EQUAL -1)
  message(FATAL_ERROR "xarm_sdk: ${SOCKET_CC_SDK} is not among the sources")
endif()
list(REMOVE_AT CXX_SDK_SRC_FILE_LIST ${SOCKET_CC_INDEX})
list(APPEND CXX_SDK_SRC_FILE_LIST ${SOCKET_CC_FIXED})

add_library(xarm_cxx_sdk SHARED
  ${CXX_SDK_SRC_FILE_LIST}
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_api.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_bio.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_events.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_gpio.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_gripper.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_motion.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_params.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_record.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_report.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_robotiq.cc
  # ${CXX_SDK_SRC_XARM_WRAPPER}/xarm_servo.cc

  # ${CXX_SDK_SRC_XARM_CORE}/connect.cc
  # ${CXX_SDK_SRC_XARM_CORE}/report_data.cc

  # ${CXX_SDK_SRC_XARM_CORE}/common/crc16.cc
  # ${CXX_SDK_SRC_XARM_CORE}/common/queue_memcpy.cc

  # ${CXX_SDK_SRC_XARM_CORE}/debug/debug_print.cc

  # ${CXX_SDK_SRC_XARM_CORE}/instruction/uxbus_cmd.cc
  # ${CXX_SDK_SRC_XARM_CORE}/instruction/uxbus_cmd_ser.cc
  # ${CXX_SDK_SRC_XARM_CORE}/instruction/uxbus_cmd_tcp.cc

  #  ${CXX_SDK_SRC_XARM_CORE}/os/network.cc

  # ${CXX_SDK_SRC_XARM_CORE}/port/ser.cc
  # ${CXX_SDK_SRC_XARM_CORE}/port/socket.cc

  # ${CXX_SDK_SRC_SERIAL}/serial.cc
  # ${CXX_SDK_SRC_SERIAL}/impl/unix.cc
  # ${CXX_SDK_SRC_SERIAL}/impl/win.cc
  # ${CXX_SDK_SRC_SERIAL}/impl/list_ports/list_ports_linux.cc
  # ${CXX_SDK_SRC_SERIAL}/impl/list_ports/list_ports_osx.cc
  # ${CXX_SDK_SRC_SERIAL}/impl/list_ports/list_ports_win.cc
)

if(MSVC)
  target_link_libraries(xarm_cxx_sdk 
    Ws2_32.lib
    ${catkin_LIBRARIES}
  )
endif()

ament_export_libraries(xarm_cxx_sdk)
ament_export_include_directories(${CXX_SDK_INC})

install(DIRECTORY ${CXX_SDK_INC}
        DESTINATION ${CXX_SDK_DIR})

install(
  TARGETS xarm_cxx_sdk
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  # The gripper's register reads through the library's own UxbusCmd, with
  # the controller's reply played by a stand-in for the TCP transport.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gripper_modbus_read test/test_gripper_modbus_read.cpp)
  target_link_libraries(test_gripper_modbus_read xarm_cxx_sdk)
endif()

ament_package()