/* Copyright 2021 UFACTORY Inc. All Rights Reserved.
 *
 * Software License Agreement (BSD License)
 *
 * Author: Jason Peng <jason@ufactory.cc>
           Vinman <vinman.cub@gmail.com>
 ============================================================================*/

#include "xarm_controller/hardware/uf_robot_system_hardware.h"

#define SERVICE_CALL_FAILED 999
#define SERVICE_IS_PERSISTENT_BUT_INVALID 998
#define ROBOT_IS_DISCONNECTED -1
#define WAIT_SERVICE_TIMEOUT 996
#define VELO_DURATION 1
#define HW_IF_POSITION_MEASURED "position_measured"
#define MEASURED_STALL_CYCLES 10

namespace uf_robot_hardware
{
    static rclcpp::Logger LOGGER = rclcpp::get_logger("UFACTORY.RobotHW");

    UFRobotSystemHardware::~UFRobotSystemHardware()
    {
        ctrl_switch_worker_.stop();
    }

    template<typename ServiceT, typename SharedRequest, typename SharedResponse>
    int UFRobotSystemHardware::_call_request(std::shared_ptr<ServiceT> client, SharedRequest req, SharedResponse& res)
    {
        bool is_try_again = false;
        int failed_cnts = 0;
        while (!client->wait_for_service(std::chrono::seconds(1))) {
            if (!rclcpp::ok()) {
                RCLCPP_WARN(LOGGER, "[%s] Interrupted while waiting for the service %s.", robot_ip_.c_str(), client->get_service_name());
                return WAIT_SERVICE_TIMEOUT;
            }
            if (!is_try_again) {
                is_try_again = true;
                RCLCPP_WARN(LOGGER, "[%s] service %s not available, waiting ...", robot_ip_.c_str(), client->get_service_name());
            }
            failed_cnts += 1;
            if (failed_cnts >= 5) return WAIT_SERVICE_TIMEOUT;
        }
        auto result_future = client->async_send_request(req);
        if (rclcpp::spin_until_future_complete(hw_node_, result_future, std::chrono::seconds(1)) != rclcpp::FutureReturnCode::SUCCESS)
        {
            // RCLCPP_ERROR(LOGGER, "[%s] Failed to call service %s", robot_ip_.c_str(), client->get_service_name());
            return SERVICE_CALL_FAILED;
        }
        res = result_future.get();
        return 0;
    }

    void UFRobotSystemHardware::_init_ufactory_driver(void)
    {
        rclcpp::NodeOptions node_options;
        node_options.allow_undeclared_parameters(true);
        node_options.automatically_declare_parameters_from_overrides(true);
        node_ = rclcpp::Node::make_shared("ufactory_driver", node_options);
        hw_node_ = rclcpp::Node::make_shared("ufactory_robot_hw", node_options);

        update_goal_state_pub_ = hw_node_->create_publisher<std_msgs::msg::Empty>("/rviz/moveit/update_goal_state", 1);

        std::thread th([this]() -> void {
            rclcpp::spin(node_);
            rclcpp::shutdown();
        });
        th.detach();

        robot_ip_ = "";
        auto it = info_.hardware_parameters.find("robot_ip");
        if (it != info_.hardware_parameters.end()) {
            robot_ip_ = it->second.substr(1);
        }
        if (robot_ip_ == "") {
            RCLCPP_ERROR(LOGGER, "[%s] No param named 'robot_ip'", robot_ip_.c_str());
            rclcpp::shutdown();
            exit(1);
        }

        std::string hw_ns = "xarm";
        it = info_.hardware_parameters.find("hw_ns");
        if (it != info_.hardware_parameters.end()) {
            hw_ns = it->second;
        }
        node_->set_parameter(rclcpp::Parameter("hw_ns", hw_ns));

        std::string prefix = "";
        it = info_.hardware_parameters.find("prefix");
        if (it != info_.hardware_parameters.end()) {
            prefix = it->second.substr(1);
        }
        if (prefix != "") {
            LOGGER = rclcpp::get_logger("UFACTORY." + prefix + "RobotHW");
        }
        node_->set_parameter(rclcpp::Parameter("prefix", prefix));

        std::string report_type = "normal";
        it = info_.hardware_parameters.find("report_type");
        if (it != info_.hardware_parameters.end()) {
            report_type = it->second;
        }
        node_->set_parameter(rclcpp::Parameter("report_type", report_type));

        // The report's torque block on /<hw_ns>/report_joint_tau
        // (xarm_api/report_tau.h). Handed to the driver only when the URDF
        // names it, so a description without the parameter leaves the
        // driver node exactly as before (its default is false).
        it = info_.hardware_parameters.find("publish_report_tau");
        if (it != info_.hardware_parameters.end()) {
            bool publish_report_tau = (it->second == "True" || it->second == "true");
            node_->set_parameter(rclcpp::Parameter("publish_report_tau", publish_report_tau));
            RCLCPP_INFO(LOGGER, "[%s] publish_report_tau: %d", robot_ip_.c_str(), publish_report_tau);
        }

        std::string robot_type = "xarm";
        it = info_.hardware_parameters.find("robot_type");
        if (it != info_.hardware_parameters.end()) {
            robot_type = it->second;
        }

        RCLCPP_INFO(LOGGER, "[%s] namespace: %s", robot_ip_.c_str(), node_->get_namespace());
        RCLCPP_INFO(LOGGER, "[%s] robot_type: %s, hw_ns: %s, prefix: %s, report_type: %s", 
            robot_ip_.c_str(), robot_type.c_str(), hw_ns.c_str(), prefix.c_str(), report_type.c_str());

        int dof = 7;
        it = info_.hardware_parameters.find("dof");
        if (it != info_.hardware_parameters.end()) {
            dof = atoi(it->second.c_str());
        }
        node_->set_parameter(rclcpp::Parameter("dof", dof));

        int default_gripper_baud = 2000000;
        it = info_.hardware_parameters.find("default_gripper_baud");
        if (it != info_.hardware_parameters.end()) {
            default_gripper_baud = atoi(it->second.c_str());
        }
        node_->set_parameter(rclcpp::Parameter("default_gripper_baud", default_gripper_baud));

        bool baud_checkset = true;
        it = info_.hardware_parameters.find("baud_checkset");
        if (it != info_.hardware_parameters.end()) {
            baud_checkset = (it->second == "True" || it->second == "true");
        }
        node_->set_parameter(rclcpp::Parameter("baud_checkset", baud_checkset));

        bool add_gripper = true;
        it = info_.hardware_parameters.find("add_gripper");
        if (it != info_.hardware_parameters.end()) {
            add_gripper = (it->second == "True" || it->second == "true");
        }
        
        if (robot_type == "lite") add_gripper = false;
        node_->set_parameter(rclcpp::Parameter("add_gripper", add_gripper));

        bool add_bio_gripper = true;
        it = info_.hardware_parameters.find("add_bio_gripper");
        if (it != info_.hardware_parameters.end()) {
            add_bio_gripper = (it->second == "True" || it->second == "true");
        }
        
        if (robot_type == "lite") add_bio_gripper = false;
        node_->set_parameter(rclcpp::Parameter("add_bio_gripper", add_bio_gripper));

        it = info_.hardware_parameters.find("velocity_control");
        if (it != info_.hardware_parameters.end()) {
            velocity_control_ = (it->second == "True" || it->second == "true");
        }
        RCLCPP_INFO(LOGGER, "[%s] dof: %d, velocity_control: %d, add_gripper: %d, add_bio_gripper: %d, baud_checkset: %d, default_gripper_baud: %d", 
            robot_ip_.c_str(), dof, velocity_control_, add_gripper, add_bio_gripper, baud_checkset, default_gripper_baud);
        
        // 20250318, disable xarm_driver publish joint_states
        xarm_driver_.init(node_, robot_ip_, true);
        // 20250318, get joint_states msg reference from xarm_driver
        joint_state_msg_ = xarm_driver_.get_joint_states();
    }

    CallbackReturn UFRobotSystemHardware::on_init(const hardware_interface::HardwareComponentInterfaceParams& params)
    {
        if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
            return CallbackReturn::ERROR;
        }
        info_ = params.hardware_info;
        velocity_control_ = false;
        read_measured_position_ = false;
        measured_read_off_ = false;
        measured_stall_.store(false, std::memory_order_release);
        read_code_ = 0;
        write_code_ = 0;

        initialized_ = false;
        reactivate_controller_later_.store(false, std::memory_order_release);
        cmd_recv_prio_done_ = false;

        read_cnts_ = 0;
        read_max_time_ = 0;
        read_total_time_ = 0;
        read_failed_cnts_ = 0;
        memset(cmds_float_, 0, sizeof(cmds_float_));
        memset(prev_cmds_float_, 0, sizeof(prev_cmds_float_));

        _init_ufactory_driver();
        
        position_states_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
        velocity_states_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
        position_cmds_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
        velocity_cmds_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());

        auto measured_it = info_.hardware_parameters.find("read_measured_position");
        if (measured_it != info_.hardware_parameters.end()) {
            read_measured_position_ = (measured_it->second == "True" || measured_it->second == "true");
        }
        if (read_measured_position_) {
            measured_position_states_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
            const double rate = info_.rw_rate > 0 ? (double)info_.rw_rate : 150.0;
            measured_stall_bound_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(MEASURED_STALL_CYCLES / rate));
            RCLCPP_INFO(LOGGER, "[%s] read_measured_position: 1, one more read per cycle for <joint>/%s; it counts as stalled after %.0f ms",
                robot_ip_.c_str(), HW_IF_POSITION_MEASURED, 1000.0 * MEASURED_STALL_CYCLES / rate);
        }

        for (const hardware_interface::ComponentInfo & joint : info_.joints) {
            bool has_pos_cmd_interface = false;
            for (auto i = 0u; i < joint.command_interfaces.size(); ++i) {
                if (joint.command_interfaces[i].name == hardware_interface::HW_IF_POSITION) {
                    has_pos_cmd_interface = true;
                    break;
                }
            }
            if (!has_pos_cmd_interface) {
                RCLCPP_ERROR(LOGGER, "[%s] Joint '%s' has %ld command interfaces found, but not found %s command interface",
                    robot_ip_.c_str(), joint.name.c_str(), joint.command_interfaces.size(), hardware_interface::HW_IF_POSITION
                );
                return CallbackReturn::ERROR;
            }

            bool has_pos_state_interface = false;
            for (auto i = 0u; i < joint.state_interfaces.size(); ++i) {
                if (joint.state_interfaces[i].name == hardware_interface::HW_IF_POSITION) {
                    has_pos_state_interface = true;
                    break;
                }
            }
            if (!has_pos_state_interface) {
                RCLCPP_ERROR(LOGGER, "[%s] Joint '%s' has %ld state interfaces found, but not found %s state interface",
                    robot_ip_.c_str(), joint.name.c_str(), joint.state_interfaces.size(), hardware_interface::HW_IF_POSITION
                );
                return CallbackReturn::ERROR;
            }
        }

        RCLCPP_INFO(LOGGER, "[%s] System Sucessfully configured!", robot_ip_.c_str());
        return CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> UFRobotSystemHardware::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;
        for (uint i = 0; i < info_.joints.size(); i++) {
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_states_[i]));
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &velocity_states_[i]));
        }
        if (read_measured_position_) {
            for (uint i = 0; i < info_.joints.size(); i++) {
                state_interfaces.emplace_back(hardware_interface::StateInterface(
                    info_.joints[i].name, HW_IF_POSITION_MEASURED, &measured_position_states_[i]));
            }
        }

        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> UFRobotSystemHardware::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;
        for (uint i = 0; i < info_.joints.size(); i++) {
            command_interfaces.emplace_back(hardware_interface::CommandInterface(
                info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_cmds_[i]));
            command_interfaces.emplace_back(hardware_interface::CommandInterface(
                info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &velocity_cmds_[i]));
        }

        return command_interfaces;
    }

    CallbackReturn UFRobotSystemHardware::on_activate(const rclcpp_lifecycle::State& previous_state)
    {
        xarm_driver_.arm->clean_error();
        xarm_driver_.arm->clean_warn();
        xarm_driver_.arm->motion_enable(true);
		xarm_driver_.arm->set_mode(velocity_control_ ? XARM_MODE::VELO_JOINT : XARM_MODE::SERVO);
		xarm_driver_.arm->set_state(XARM_STATE::START);

        req_list_controller_ = std::make_shared<controller_manager_msgs::srv::ListControllers::Request>();
        res_list_controller_ = std::make_shared<controller_manager_msgs::srv::ListControllers::Response>();
        req_switch_controller_ = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
        res_switch_controller_ = std::make_shared<controller_manager_msgs::srv::SwitchController::Response>();

        client_list_controller_ = hw_node_->create_client<controller_manager_msgs::srv::ListControllers>("/controller_manager/list_controllers");
        client_switch_controller_ = hw_node_->create_client<controller_manager_msgs::srv::SwitchController>("/controller_manager/switch_controller");

        for (uint i = 0; i < position_states_.size(); i++) {
            if (std::isnan(position_states_[i])) {
                position_states_[i] = 0;
                position_cmds_[i] = 0;
            } else {
                position_cmds_[i] = position_states_[i];
            }
        }
        for (uint i = 0; i < velocity_states_.size(); i++) {
            if (std::isnan(velocity_states_[i])) {
                velocity_states_[i] = 0;
                velocity_cmds_[i] = 0;
            } else {
                velocity_cmds_[i] = velocity_states_[i];
            }
        }
        // Empty unless read_measured_position; no value until the first good read.
        std::fill(measured_position_states_.begin(), measured_position_states_.end(), std::numeric_limits<double>::quiet_NaN());
        
        RCLCPP_INFO(LOGGER, "[%s] System Sucessfully started!", robot_ip_.c_str());
        ctrl_switch_worker_.start([this](ControllerSwitchAction action) {
            if (action == ControllerSwitchAction::DEACTIVATE) {
                _deactivate_controller();
            } else if (action == ControllerSwitchAction::ACTIVATE) {
                _activate_controller();
            }
        });
        cmd_recv_prio_done_ = false;
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn UFRobotSystemHardware::on_deactivate(const rclcpp_lifecycle::State& previous_state)
    {
        RCLCPP_INFO(LOGGER, "[%s] Stopping ...please wait...", robot_ip_.c_str());

        ctrl_switch_worker_.stop();
        xarm_driver_.arm->set_mode(XARM_MODE::POSE);

        RCLCPP_INFO(LOGGER, "[%s] System sucessfully stopped!", robot_ip_.c_str());
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type UFRobotSystemHardware::read(const rclcpp::Time & time, const rclcpp::Duration &period)
    {
        read_cnts_ += 1;
        if (!cmd_recv_prio_done_) {
            const auto rt_res = promote_threads_named("xarm_cmd_rx");
            if (rt_res.status > 0) {
                cmd_recv_prio_done_ = true;
                RCLCPP_INFO(LOGGER, "[%s] Matched %d xarm_cmd_rx thread(s) to RT policy=%d priority=%d",
                    robot_ip_.c_str(), rt_res.status, rt_res.policy, rt_res.priority);
            } else if (rt_res.status < 0) {
                cmd_recv_prio_done_ = true;
                RCLCPP_WARN(LOGGER, "[%s] Could not match xarm_cmd_rx to RT policy=%d priority=%d (errno=%d); reads may stall under CPU load",
                    robot_ip_.c_str(), rt_res.policy, rt_res.priority, -rt_res.status);
            } else if (read_cnts_ >= 10) {
                cmd_recv_prio_done_ = true;
            }
        }
        read_ready_ = _xarm_is_ready_read();
        rclcpp::Time start = node_->get_clock()->now();

        read_code_ = xarm_driver_.update_joint_states(initialized_);
        // double time_sec = joint_state_msg_->header.stamp.seconds() - start.seconds();
        // read_total_time_ += time_sec;
        // if (time_sec > read_max_time_) {
        //     read_max_time_ = time_sec;
        // }
        // if (read_cnts_ % 6000 == 0) {
        //     RCLCPP_INFO(LOGGER, "[%s] [READ] cnt: %ld, max: %f, mean: %f, failed: %ld", robot_ip_.c_str(), read_cnts_, read_max_time_, read_total_time_ / read_cnts_, read_failed_cnts_);
        // }
        if (read_code_ == 0 && read_ready_) {
            for (int j = 0; j < info_.joints.size(); j++) {
                position_states_[j] = joint_state_msg_->position[j];
                velocity_states_[j] = joint_state_msg_->velocity[j];
                // effort_states_[j] = joint_state_msg_->effort[j];
            }
            if (!initialized_) {
                for (uint i = 0; i < position_states_.size(); i++) {
                    position_cmds_[i] = position_states_[i];
                    velocity_cmds_[i] = 0.0;
                }
            }
        }
        else {
            // initialized_ = read_ready_ && _xarm_is_ready_write();
            if (read_code_) {
                read_failed_cnts_ += 1;
                RCLCPP_INFO(LOGGER, "[%s] Read() returns: %d", robot_ip_.c_str(), read_code_);
                if (read_code_ == ROBOT_IS_DISCONNECTED) {
                    RCLCPP_ERROR(LOGGER, "[%s] Robot is disconnected, ros shutdown", robot_ip_.c_str());
                    rclcpp::shutdown();
                    exit(1);
				}
            }
        }
        if (read_measured_position_) {
            _read_measured_position();
        }

        return hardware_interface::return_type::OK;
    }

    // The joints' MEASURED position. position_states_ above is register 42
    // read with the byte 3, whose position is the echo of the last accepted
    // target; the same register read with the byte 1 (num = 1, what the SDK
    // sends for get_servo_angle(is_real = true)) follows the encoders.
    // get_joint_states is called directly because get_servo_angle falls back
    // to the echo without a word on firmware below 1.9.100.
    // One more synchronous request per cycle, on the same connection and with
    // the same SDK timeout (UXBUS_CONF::GET_TIMEOUT, 2 s) as the read above. A
    // cycle without a good value holds NaN.
    // A quick failure changes nothing else. A STALL (no answer, connection
    // lost, or an answer later than MEASURED_STALL_CYCLES cycles) stopped the
    // whole control loop, and an active trajectory controller would command
    // the missed motion in one jump. It is therefore taken as a failed read:
    // write() sends nothing until no controller holds a command interface
    // (_deactivate_after_stall). The driver's recovery then activates every
    // loaded controller again, as after any failed read. The extra
    // read then stays off (NaN) until the stack is restarted.
    // The bound: above the ~11 ms a gripper command holds the connection,
    // below the 200 ms after which TCP repeats a lost packet.
    void UFRobotSystemHardware::_read_measured_position(void)
    {
        float angles[7] = {0};
        int code = read_code_;
        bool stalled = false;
        // No second request (and no second timeout) after a failed first one.
        if (read_code_ == 0 && !measured_read_off_) {
            const auto start = std::chrono::steady_clock::now();
            code = xarm_driver_.arm->get_joint_states(angles, nullptr, nullptr, 1);
            stalled = code == API_CODE::RES_TIMEOUT || code == API_CODE::NO_TCP || code == API_CODE::NOT_CONNECTED
                || std::chrono::steady_clock::now() - start > measured_stall_bound_;
        }
        const bool good = code == 0 && !stalled && !measured_read_off_;
        for (size_t i = 0; i < measured_position_states_.size(); i++) {
            measured_position_states_[i] = (good && i < 7) ? (double)angles[i] : std::numeric_limits<double>::quiet_NaN();
        }
        if (stalled) {
            measured_read_off_ = true;
            measured_stall_.store(true, std::memory_order_release);
            RCLCPP_ERROR(LOGGER, "[%s] The extra read of the measured position stalled the control loop (returns: %d). All controllers are now deactivated, "
                "then the driver's recovery activates EVERY loaded controller again by itself: the arm is not switched off. "
                "%s stays NaN until this stack is restarted", robot_ip_.c_str(), code, HW_IF_POSITION_MEASURED);
        }
        else if (code != 0 && read_code_ == 0) {
            static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
            RCLCPP_WARN_THROTTLE(LOGGER, steady_clock, 2000, "[%s] The extra read of the measured position returns: %d, %s is NaN",
                robot_ip_.c_str(), code, HW_IF_POSITION_MEASURED);
        }
    }

    hardware_interface::return_type UFRobotSystemHardware::write(const rclcpp::Time & time, const rclcpp::Duration &period)
    {
        if (_need_reset()) {
            initialized_ = false;
            if ((!reactivate_controller_later_.load(std::memory_order_acquire) || measured_stall_.load(std::memory_order_acquire))
                && !ctrl_switch_worker_.busy()) {
                ctrl_switch_worker_.request(ControllerSwitchAction::DEACTIVATE);
            }
            return hardware_interface::return_type::OK;
        }
        initialized_ = true;
        if (reactivate_controller_later_.load(std::memory_order_acquire) && !ctrl_switch_worker_.busy())
        {
            if (ctrl_switch_worker_.request(ControllerSwitchAction::ACTIVATE)) {
                reactivate_controller_later_.store(false, std::memory_order_release);
            }
        }
        // std::string pos_str = "[ ";
        // std::string vel_str = "[ ";
        // for (int i = 0; i < position_cmds_.size(); i++) { 
        //     pos_str += std::to_string(position_cmds_[i]); 
        //     pos_str += " ";
        //     vel_str += std::to_string(velocity_cmds_[i]); 
        //     vel_str += " ";
        // }
        // pos_str += "]";
        // vel_str += "]";
        // RCLCPP_INFO(LOGGER, "[%s] positon: %s, velocity: %s", robot_ip_.c_str(), pos_str.c_str(), vel_str.c_str());

        int cmd_ret = 0;
        if (velocity_control_) {
            for (int i = 0; i < velocity_cmds_.size(); i++) { 
                cmds_float_[i] = (float)velocity_cmds_[i];
            }
            // RCLCPP_INFO(LOGGER, "[%s] velocity: %s", robot_ip_.c_str(), vel_str.c_str());
            cmd_ret = xarm_driver_.arm->vc_set_joint_velocity(cmds_float_, true, VELO_DURATION);
            if (cmd_ret != 0) {
                RCLCPP_WARN(LOGGER, "[%s] vc_set_joint_velocity, ret=%d", robot_ip_.c_str(), cmd_ret);
            }
        }
        else {
            for (int i = 0; i < position_cmds_.size(); i++) { 
                cmds_float_[i] = (float)position_cmds_[i];
            }
            curr_write_time_ = node_->get_clock()->now();
            if (curr_write_time_.seconds() - prev_write_time_.seconds() > 1 || _check_cmds_is_change(prev_cmds_float_, cmds_float_)) {
                // RCLCPP_INFO(LOGGER, "[%s] positon: %s", robot_ip_.c_str(), pos_str.c_str());
                cmd_ret = xarm_driver_.arm->set_servo_angle_j(cmds_float_, 0, 0, 0);
                if (cmd_ret != 0) {
                    RCLCPP_WARN(LOGGER, "[%s] set_servo_angle_j, ret= %d", robot_ip_.c_str(), cmd_ret);
                }
                if (cmd_ret == 0) {
                    prev_write_time_ = curr_write_time_;
                    for (int i = 0; i < 7; i++) { 
                        prev_cmds_float_[i] = (float)cmds_float_[i];
                    }
                }
            }
        }

        return hardware_interface::return_type::OK;
    }

    // The deactivation after a stalled extra read. Unlike the one below it
    // believes no answer: write() sends nothing until list_controllers shows
    // that no active controller holds a command interface. A switch that was
    // refused or is late leaves measured_stall_ set, and write() asks again,
    // at least 1 s apart. An unanswered switch is waited for (10 s) before
    // another is sent: a late one would otherwise be carried out after the
    // recovery and switch everything off again. If it never succeeds, the
    // firmware holds the last target it was sent and nothing moves the arm.
    void UFRobotSystemHardware::_deactivate_after_stall(void) {
        const auto now = std::chrono::steady_clock::now();
        if (now < measured_stall_retry_)
            return;
        measured_stall_retry_ = now + std::chrono::seconds(1);

        // -1: not known, 0: no controller active, 1: some, 2: one holds a command interface
        auto active = [this]() -> int {
            if (_call_request(client_list_controller_, req_list_controller_, res_list_controller_) != 0)
                return -1;
            int found = 0;
            for (const auto & c : res_list_controller_->controller) {
                if (c.state == "active")
                    found = std::max(found, c.claimed_interfaces.empty() ? 1 : 2);
            }
            return found;
        };
        // true when no switch request is open any more
        auto answered = [this]() -> bool {
            if (measured_stall_answer_.valid()
                && rclcpp::spin_until_future_complete(hw_node_, measured_stall_answer_, std::chrono::seconds(1)) != rclcpp::FutureReturnCode::SUCCESS
                && std::chrono::steady_clock::now() - measured_stall_asked_ < std::chrono::seconds(10))
                return false;
            measured_stall_answer_ = {};
            return true;
        };
        bool open = !answered();
        int state = open ? 2 : active();
        if (!open && state > 0) {
            req_switch_controller_->activate_controllers.resize(0);
            req_switch_controller_->deactivate_controllers.resize(0);
            for (const auto & c : res_list_controller_->controller) {
                req_switch_controller_->deactivate_controllers.push_back(c.name);
            }
            req_switch_controller_->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
            req_switch_controller_->timeout = rclcpp::Duration::from_seconds(2.0);
            measured_stall_switched_ = true;
            measured_stall_asked_ = std::chrono::steady_clock::now();
            measured_stall_answer_ = client_switch_controller_->async_send_request(req_switch_controller_).future.share();
            open = !answered();
            state = open ? 2 : active();
        }
        if (state < 0 || state > 1) {
            static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
            RCLCPP_ERROR_THROTTLE(LOGGER, steady_clock, 5000, "[%s] The controllers could not be deactivated after the stalled read (%s). "
                "Nothing is sent to the arm meanwhile: it holds its last target, whatever a controller commands. Trying again; "
                "if this goes on, restart the stack", robot_ip_.c_str(),
                open ? "switch_controller has not answered yet" :
                state < 0 ? "list_controllers does not answer" : "one still holds the command interfaces");
            return;
        }
        // Only what was deactivated here, or by an earlier failed read, comes back.
        if (measured_stall_switched_)
            reactivate_controller_later_.store(true, std::memory_order_release);
        measured_stall_switched_ = false;
        measured_stall_retry_ = {};
        measured_stall_.store(false, std::memory_order_release);
    }

    void UFRobotSystemHardware::_deactivate_controller(void) {
        if (measured_stall_.load(std::memory_order_acquire)) {
            _deactivate_after_stall();
            return;
        }
        if (reactivate_controller_later_.load(std::memory_order_acquire))
            return;
        // RCLCPP_INFO(LOGGER, "DEACTIVATE CONTROLLER!! ");
        int ret = _call_request(client_list_controller_, req_list_controller_, res_list_controller_);
        bool valid_operation = false;
        if (ret == 0 && res_list_controller_->controller.size() > 0) {
            req_switch_controller_->activate_controllers.resize(0);
            req_switch_controller_->deactivate_controllers.resize(res_list_controller_->controller.size());
            for (uint i = 0; i < res_list_controller_->controller.size(); i++) {
                // RCLCPP_ERROR(LOGGER, "STATE: %s", res_list_controller_->controller[i].state.c_str());
                if(res_list_controller_->controller[i].state == std::string("active")){
                // for situation of initial launch with emg stop pressed, launch file will activate controller and it takes a while
                    valid_operation = true;
                }
                // req_switch_controller_->activate_controllers[i] = res_list_controller_->controller[i].name;
                req_switch_controller_->deactivate_controllers[i] = res_list_controller_->controller[i].name;
            }
            req_switch_controller_->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
            req_switch_controller_->timeout = rclcpp::Duration::from_seconds(2.0);
            if(valid_operation)
            {
                _call_request(client_switch_controller_, req_switch_controller_, res_switch_controller_);
                reactivate_controller_later_.store(true, std::memory_order_release); // Not setting this indicator until activated controller disabled!
            }
        }
    }

    void UFRobotSystemHardware::_activate_controller(void) {
        // RCLCPP_INFO(LOGGER, "ACTIVATE CONTROLLER!! ");
        int ret = _call_request(client_list_controller_, req_list_controller_, res_list_controller_);
        if (ret == 0 && res_list_controller_->controller.size() > 0) {
            req_switch_controller_->deactivate_controllers.resize(0);
            req_switch_controller_->activate_controllers.resize(res_list_controller_->controller.size());
            for (uint i = 0; i < res_list_controller_->controller.size(); i++) {
                req_switch_controller_->activate_controllers[i] = res_list_controller_->controller[i].name;
                // req_switch_controller_->deactivate_controllers[i] = res_list_controller_->controller[i].name;
            }
            req_switch_controller_->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
            req_switch_controller_->timeout = rclcpp::Duration::from_seconds(2.0);
            _call_request(client_switch_controller_, req_switch_controller_, res_switch_controller_);
        }
        update_goal_state_pub_->publish(update_goal_state_msg_);
    }

    bool UFRobotSystemHardware::_check_cmds_is_change(float *prev, float *cur, double threshold)
	{
		for (int i = 0; i < 7; i++) {
            if (std::abs(cur[i] - prev[i]) > threshold) return true;
        }
        return false;
	}

    bool UFRobotSystemHardware::_xarm_is_ready_read(void)
    {
        static int last_err = xarm_driver_.curr_err;
		int curr_err = xarm_driver_.curr_err;
        if (curr_err != 0) {
            if (last_err != curr_err) {
                RCLCPP_ERROR(LOGGER, "[%s] UFACTORY Error detected! Code C%d -> [ %s ] ", robot_ip_.c_str(), curr_err, xarm_driver_.controller_error_interpreter(curr_err).c_str());
            }
        }
        last_err = curr_err;
        return last_err == 0;
    }

    bool UFRobotSystemHardware::_xarm_is_ready_write(void)
    {
        static bool last_not_ready = false;
        static int last_state = xarm_driver_.curr_state;
        static int last_mode = xarm_driver_.curr_mode;
        int curr_mode = xarm_driver_.curr_mode;
		int curr_state = xarm_driver_.curr_state;

        if (!_xarm_is_ready_read()) {
            last_not_ready = true;
            return false;
        }

        if (curr_state > 2) {
            if (last_state != curr_state) {
                last_state = curr_state;
                RCLCPP_WARN(LOGGER, "[%s] Robot State detected! State: %d", robot_ip_.c_str(), curr_state);
            }
            last_not_ready = true;
            return false;
        }
        last_state = curr_state;

        if (!(velocity_control_ ? curr_mode == XARM_MODE::VELO_JOINT : curr_mode == XARM_MODE::SERVO)) {
            if (last_mode != curr_mode) {
                last_mode = curr_mode;
                RCLCPP_WARN(LOGGER, "[%s] Robot Mode detected! Mode: %d", robot_ip_.c_str(), curr_mode);
            }
            last_not_ready = true;
            return false;
        }
        last_mode = curr_mode;

        if (last_not_ready) {
            RCLCPP_INFO(LOGGER, "[%s] Robot is Ready", robot_ip_.c_str());
        }
        last_not_ready = false;
        return true;
    }

    bool UFRobotSystemHardware::_need_reset()
    {
        bool is_not_ready = !_xarm_is_ready_write();
        bool write_succeed = write_code_ == 0;
        if (!write_succeed) {
            // int ret = xarm_driver_.arm->set_state(XARM_STATE::STOP);
            // RCLCPP_ERROR(LOGGER, "[%s] Write() failed, failed_ret=%d !, Setting Robot State to STOP... (ret: %d)", robot_ip_.c_str(), write_code_, ret);
            RCLCPP_ERROR(LOGGER, "[%s] Write() failed, failed_ret=%d !", robot_ip_.c_str(), write_code_);
            if (write_code_ == SERVICE_IS_PERSISTENT_BUT_INVALID || write_code_ == SERVICE_CALL_FAILED) {
                RCLCPP_ERROR(LOGGER, "[%s] Service is invaild, ros shutdown", robot_ip_.c_str());
                rclcpp::shutdown();
                exit(1);
            }
            else if (write_code_ == ROBOT_IS_DISCONNECTED) {
                RCLCPP_ERROR(LOGGER, "[%s] Robot is disconnected, ros shutdown", robot_ip_.c_str());
                rclcpp::shutdown();
                exit(1);
            }
            write_code_ = 0;
        }
        return is_not_ready || !write_succeed || read_code_ != 0 || !read_ready_ || measured_stall_.load(std::memory_order_acquire);
    }
}

