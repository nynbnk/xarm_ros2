/* The report's joint torque block on a topic of its own (mexarm fork).
 *
 * Every report stream of the controller (normal on port 30001, rich on
 * 30002, the developer's "real" report on 30003 at 100 Hz) carries a block
 * of seven float32 values that the SDK hands over as XArmReportData::tau.
 * With the firmware setting "report tau or i" at 0 (the factory value) it is
 * the controller's model torque in N m; at 1 it is the measured motor
 * current in A (set_report_tau_or_i / get_report_tau_or_i, registers 70 and
 * 5). On firmware 1.8.103 and later the driver puts that block on no topic:
 * the effort of joint_states comes from GET_JOINT_POS (register 42), which
 * stays the model torque whatever the setting. With the driver parameter
 * `publish_report_tau` true, XArmDriver publishes the block as
 * sensor_msgs/JointState on `report_joint_tau`, built by the functions
 * below. They are kept free of the node and the SDK connection so that
 * test/test_report_tau.cpp can feed them a synthetic report.
 ============================================================================*/
#ifndef XARM_API_REPORT_TAU_H
#define XARM_API_REPORT_TAU_H

#include <string>
#include <vector>
#include <sensor_msgs/msg/joint_state.hpp>

#include "xarm/core/report_data.h"

namespace xarm_api
{
    /* header.frame_id of report_joint_tau: the unit of the effort field,
     * from one get_report_tau_or_i() read. `ret` is the SDK's code as
     * returned (the call does not filter it): 0, or 1 / 2 when the
     * controller's reply carries its error / warning flag, in which case the
     * reply's data is still valid (UXBUS_STATE::ERR_CODE, WAR_CODE). Any
     * other code means no valid answer. */
    inline std::string report_tau_unit(int ret, int tau_or_i)
    {
        if (ret != 0 && ret != 1 && ret != 2) return "unknown";
        if (tau_or_i == 1) return "A";
        if (tau_or_i == 0) return "Nm";
        return "unknown";
    }

    /* Size `msg` for `dof` joints once, at start, so that filling it in the
     * report callback allocates nothing. velocity stays empty: of the three
     * frame types only the rich one carries joint speeds, and with
     * report_type dev the SDK's rt_joint_spds are a copy of the last rich
     * frame (about 5 Hz), not of the frame being published. */
    inline void init_report_tau_msg(const std::vector<std::string> &joint_names, int dof,
                                    const std::string &unit, sensor_msgs::msg::JointState &msg)
    {
        if (dof < 0) dof = 0;
        if (dof > 7) dof = 7;    // the report carries seven values
        if ((size_t)dof > joint_names.size()) dof = (int)joint_names.size();
        msg.header.frame_id = unit;
        msg.name.assign(joint_names.begin(), joint_names.begin() + dof);
        msg.position.assign(dof, 0.0);
        msg.velocity.clear();
        msg.effort.assign(dof, 0.0);
    }

    /* position = the report's angles (rad), effort = its torque block, both
     * from the frame that triggered the callback. The stamp is set by the
     * caller: the report has no device time stamp. */
    inline void fill_report_tau_msg(const XArmReportData &report, sensor_msgs::msg::JointState &msg)
    {
        const size_t n = msg.effort.size() < 7 ? msg.effort.size() : 7;
        for (size_t i = 0; i < n; i++) {
            msg.position[i] = (double)report.angle[i];
            msg.effort[i] = (double)report.tau[i];
        }
    }
}

#endif // XARM_API_REPORT_TAU_H
