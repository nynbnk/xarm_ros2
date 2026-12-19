/* report_joint_tau's message from a synthetic report (mexarm fork): no
 * controller, no node. Run with `colcon test --packages-select xarm_api
 * --ctest-args -R test_report_tau` or the binary in build/xarm_api. */
#include <gtest/gtest.h>

#include "xarm_api/report_tau.h"

namespace
{
const std::vector<std::string> NAMES = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"};

XArmReportData synthetic_dev_report()
{
    XArmReportData r("dev");
    for (int i = 0; i < 7; i++) {
        r.angle[i] = 0.1f * (i + 1);
        r.tau[i] = -1.5f + 0.25f * i;       // e.g. amperes with the flag at 1
        r.rt_joint_spds[i] = 99.0f;          // must not reach the message
    }
    r.total_num = 135;
    return r;
}
}  // namespace

TEST(ReportTau, UnitFromFlag)
{
    EXPECT_EQ(xarm_api::report_tau_unit(0, 1), "A");
    EXPECT_EQ(xarm_api::report_tau_unit(0, 0), "Nm");
    // The controller's error or warning flag on the reply: data still valid.
    EXPECT_EQ(xarm_api::report_tau_unit(1, 1), "A");
    EXPECT_EQ(xarm_api::report_tau_unit(2, 0), "Nm");
    // No answer, a timeout, a value the firmware does not document.
    EXPECT_EQ(xarm_api::report_tau_unit(-1, 1), "unknown");
    EXPECT_EQ(xarm_api::report_tau_unit(3, 1), "unknown");
    EXPECT_EQ(xarm_api::report_tau_unit(0, -1), "unknown");
    EXPECT_EQ(xarm_api::report_tau_unit(0, 2), "unknown");
}

TEST(ReportTau, InitSizesForTheArm)
{
    sensor_msgs::msg::JointState msg;
    msg.velocity = {1.0};
    xarm_api::init_report_tau_msg(NAMES, 6, "A", msg);
    EXPECT_EQ(msg.header.frame_id, "A");
    ASSERT_EQ(msg.name.size(), 6u);
    EXPECT_EQ(msg.name[0], "joint1");
    EXPECT_EQ(msg.name[5], "joint6");
    EXPECT_EQ(msg.position.size(), 6u);
    EXPECT_EQ(msg.effort.size(), 6u);
    EXPECT_TRUE(msg.velocity.empty());
}

TEST(ReportTau, InitClampsToNamesAndSeven)
{
    sensor_msgs::msg::JointState msg;
    xarm_api::init_report_tau_msg({"a", "b"}, 6, "Nm", msg);
    EXPECT_EQ(msg.name.size(), 2u);
    EXPECT_EQ(msg.effort.size(), 2u);
    xarm_api::init_report_tau_msg(NAMES, 9, "Nm", msg);
    EXPECT_EQ(msg.effort.size(), 7u);
}

TEST(ReportTau, FillCopiesAnglesAndTheBlock)
{
    sensor_msgs::msg::JointState msg;
    xarm_api::init_report_tau_msg(NAMES, 6, "A", msg);
    const XArmReportData r = synthetic_dev_report();
    xarm_api::fill_report_tau_msg(r, msg);
    for (int i = 0; i < 6; i++) {
        EXPECT_DOUBLE_EQ(msg.position[i], (double)r.angle[i]);
        EXPECT_DOUBLE_EQ(msg.effort[i], (double)r.tau[i]);
    }
    EXPECT_TRUE(msg.velocity.empty());
    EXPECT_EQ(msg.header.frame_id, "A");    // the unit is not touched per frame
}

TEST(ReportTau, FillDoesNotResize)
{
    sensor_msgs::msg::JointState msg;
    xarm_api::init_report_tau_msg(NAMES, 6, "Nm", msg);
    const double *effort_data = msg.effort.data();
    const double *position_data = msg.position.data();
    xarm_api::fill_report_tau_msg(synthetic_dev_report(), msg);
    EXPECT_EQ(msg.effort.data(), effort_data);     // no allocation in the 100 Hz callback
    EXPECT_EQ(msg.position.data(), position_data);
}
