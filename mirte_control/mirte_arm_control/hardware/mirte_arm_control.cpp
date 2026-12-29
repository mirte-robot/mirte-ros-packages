#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <algorithm>
#include "mirte_arm_control/mirte_arm_control.hpp"

namespace mirte_arm_control {
using namespace std::chrono_literals;

// Format of the topics
const auto topic_format = "io/servo/hiwonder/%s/position";
// All servo commands of a control cycle go in one message to this topic of
// telemetrix, which sends them to the MCU in one command.
const auto servo_angles_topic = "io/servo/hiwonder/set_multiple_angles_callback";

hardware_interface::return_type
MirteArmHardwareInterface::write(const rclcpp::Time &time,
                                 const rclcpp::Duration &period) {
  if (!initialized) {
    if (std::all_of(std::begin(servo_data), std::end(servo_data),
                    [](Servo_data &x) { return x.init; })) {
      init_steps++;
      // period is very high the first few rounds until everything is started.
      // Wait for at least 5 seconds after the servos have sent their position
      if (init_steps >= (5.0 / period.seconds()) && init_steps >= 10) {
        initialized = true;
      }
    }
    return hardware_interface::return_type::OK;
  }
  {
    const std::lock_guard<std::mutex> lock(this->servo_angles_mutex);
    // The servos move to their command in this time (servo_target_time, at
    // least one control period).
    servo_angles_msg.angles.clear();
    servo_angles_msg.time = std::max(this->servo_target_time_, period.seconds());
    servo_stuck_msg.angles.clear();
    servo_stuck_msg.time = period.seconds();

    // Collect the commands of all servos
    for (auto i = 0; i < NUM_SERVOS; i++) {
      this->set_servo(i, time, period);
    }

    // and send them in one message
    if (this->enable) {
      if (!servo_angles_msg.angles.empty()) {
        servo_angles_pub->publish(servo_angles_msg);
      }
      if (!servo_stuck_msg.angles.empty()) {
        servo_angles_pub->publish(servo_stuck_msg);
      }
    }
  }

  return hardware_interface::return_type::OK;
}

void MirteArmHardwareInterface::add_servo_angle(
    mirte_msgs::msg::SetAngleMultiple &msg, int i, double angle) {
  mirte_msgs::msg::SetAngleNamed servo_angle;
  servo_angle.name = servo_names[i];
  servo_angle.angle = angle;
  msg.angles.push_back(servo_angle);
}

void MirteArmHardwareInterface::set_servo(int i, const rclcpp::Time &time,
                                          const rclcpp::Duration &period) {
  auto &servo = servo_data[i];
  if (std::isnan(hw_commands_[i])) {
    return;
  }
  // The position the servo is sent to. With a velocity command (feedforward,
  // from the JointTrajectoryController) and servo_lookahead > 0, this is the
  // point of the trajectory servo_lookahead seconds ahead. This makes up for
  // the delay between sending a command and the servo moving.
  double target = hw_commands_[i];
  if (!std::isnan(hw_velocity_commands_[i])) {
    target += hw_velocity_commands_[i] * this->servo_lookahead_;
  }
  // Send the servo a new command when:
  // - the command changed (the controller is moving the arm). The update dead
  //   band is small (about one servo step), so during a trajectory a command
  //   is sent every cycle, which keeps the movement smooth.
  // - the servo was moved away from its target while the command did not
  //   change (eg. by hand or gravity), so it moves back.
  bool command_changed = std::abs(servo.last_request - target) >
                         this->servo_update_dead_band_;
  bool pushed_away = servo.moved && std::abs(servo.data - servo.last_request) >
                                        this->servo_moved_dead_band_;
  servo.moved = false;

  if (command_changed || pushed_away) {
    // Added to the message of this cycle, sent in write()
    this->add_servo_angle(servo_angles_msg, i, target);

    servo.last_request = target;
    servo.last_command_time = time;
    servo.sent_stuck_command = false;
  }

  bool servo_not_at_target = std::abs(servo.data - servo.last_request) >
                             (2.0 * this->servo_moved_dead_band_);
  bool sec_since_last_command =
      (servo.last_command_time + rclcpp::Duration(1s)) < time;
  if (servo_not_at_target && sec_since_last_command &&
      !servo.sent_stuck_command) {
    // The servo might be stuck, resend the command to prevent damage
    // when the servo is 'moved', then the original command is resent.
    RCLCPP_WARN(get_logger(),
                "Servo %d might be stuck, resending command. Current: %f "
                "OriginalTarget: %f",
                i, servo.data, servo.last_request);

    // not updating last_request, as we want to resend the original command, not
    // the current position
    servo.last_command_time = time;
    servo.sent_stuck_command = true; // only do this once
    // send the current position as command to prevent damage
    this->add_servo_angle(servo_stuck_msg, i, servo.data);
  }
}

bool MirteArmHardwareInterface::connectServices() {
  servo_names.clear();
  for (size_t i = 0; i < NUM_SERVOS; i++) {
    std::string joint_name = info_.joints[i].name;
    servo_names.push_back(joint_name.substr(0, joint_name.size() - 6));
  }
  // Queue of 10, like the subscriber in telemetrix
  this->servo_angles_pub =
      nh->create_publisher<mirte_msgs::msg::SetAngleMultiple>(
          servo_angles_topic, 10);
  // ~/set_enabled on the node of this system, e.g. /mirte_arm_control/set_enabled
  // and /mirte_gripper_control/set_enabled.
  this->enable_arm_service = nh->create_service<std_srvs::srv::SetBool>(
      "~/set_enabled",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
             std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
        this->enable = request->data;
        response->success = true;
        response->message =
            this->enable ? info_.name + ": enabled" : info_.name + ": disabled";
      });
  return true;
}

void MirteArmHardwareInterface::ServoPositionCallback(
    std::shared_ptr<mirte_msgs::msg::ServoPosition> msg, int joint) {
  if (msg->angle == 0 && msg->raw == 0) {
    // This is the default value when the servo position is not yet published,
    // ignore this
    return;
  }
  auto &servo = servo_data[joint];
  servo.data = msg->angle;
  servo.init = true;
  // The servo should only be written to iff the servo gets a new location or
  // when it's moved by gravity, then it needs the command again this will check
  // that the servo is moved
  if (std::abs(servo.last_move_update - servo.data) >
      this->servo_moved_dead_band_) {
    servo.last_move_update = servo.data;
    servo.moved = true;
  }
}

std::vector<hardware_interface::StateInterface>
MirteArmHardwareInterface::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION,
        &hw_states_[i]));
    // The servos do not report a velocity, so this is always 0 (see read()).
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
        &hw_states_velocities_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
MirteArmHardwareInterface::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  for (std::size_t i = 0; i < info_.joints.size(); i++) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION,
        &hw_commands_[i]));
    // Optional velocity command (feedforward, see servo_lookahead)
    if (info_.joints[i].command_interfaces.size() == 2) {
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
          &hw_velocity_commands_[i]));
    }
  }

  return command_interfaces;
}

// READ
hardware_interface::return_type
MirteArmHardwareInterface::read(const rclcpp::Time &time,
                                const rclcpp::Duration &period) {
  for (std::size_t joint_id = 0; joint_id < NUM_SERVOS; ++joint_id) {
    // when at least one message has been received, we can set the state to the
    // servo position
    if (servo_data[joint_id].init) {
      hw_states_[joint_id] = servo_data[joint_id].data;
      // The servos do not report a velocity. Report 0 instead of NaN, so
      // controllers (and MoveIt) do not start from a NaN velocity.
      hw_states_velocities_[joint_id] = 0.0;
      if (std::isnan(hw_commands_[joint_id])) {
        // to have reproducible behaviour, if control doesnt set a command, use
        // the current position.
        // Otherwise sometimes at boot, hw_commands_[x] = hw_states_[x], and
        // sometimes not.
        // A controller may write NaN every cycle (e.g. while holding a NaN
        // position), so only log this once per joint to keep the log readable.
        if (!servo_data[joint_id].nan_command_logged) {
          RCLCPP_INFO(get_logger(),
                      "Setting hw_commands_[%zu] to current position %f "
                      "(further occurrences are logged at debug level)",
                      joint_id, servo_data[joint_id].data);
          servo_data[joint_id].nan_command_logged = true;
        } else {
          RCLCPP_DEBUG(get_logger(),
                       "Setting hw_commands_[%zu] to current position %f",
                       joint_id, servo_data[joint_id].data);
        }
        hw_commands_[joint_id] = servo_data[joint_id].data;
      }
    }
  }

  return hardware_interface::return_type::OK;
}

using namespace std::chrono_literals;

hardware_interface::CallbackReturn MirteArmHardwareInterface::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) {

  RCLCPP_INFO(get_logger(), "Successfully activated!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MirteArmHardwareInterface::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  return hardware_interface::CallbackReturn::SUCCESS;
}

void MirteArmHardwareInterface::ros_spin() { rclcpp::spin(nh); }

using namespace std::placeholders;
MirteArmHardwareInterface::MirteArmHardwareInterface() {};
hardware_interface::CallbackReturn MirteArmHardwareInterface::on_init(
    const hardware_interface::HardwareInfo &info) {
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  NUM_SERVOS = info_.joints.size();
  initialized = false;
  init_steps = 0;

  // TODO: As far as I know we are not able to get the nodehandle
  // from the plugin, so we need to start one ourselves.
  std::stringstream ss;
  ss << info_.name << "_control"; // <ros2_control name="mirte_arm"> -> /mirte_arm_control
  nh = rclcpp::Node::make_shared(ss.str());
  this->ros_thread = std::jthread([this] { this->ros_spin(); });
  try {
    // Create the parameter listener and get the parameters
    param_listener_ = std::make_shared<ParamListener>(nh);
    param_listener_->setUserCallback(
        [this](const auto &params) { this->updateParams(params); });
    this->updateParams(param_listener_->get_params());
    this->enable = this->params_.enable_default;
  } catch (const std::exception &e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n",
            e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  // Initialize custom members
  for (size_t i = 0; i < NUM_SERVOS; i++) {
    Servo_data sd;

    servo_data.push_back(sd);
  }

  // ROS2 control interfaces
  hw_states_.resize(info_.joints.size(),
                    std::numeric_limits<double>::quiet_NaN());
  hw_states_velocities_.resize(info_.joints.size(),
                               std::numeric_limits<double>::quiet_NaN());
  hw_commands_.resize(info_.joints.size(),
                      std::numeric_limits<double>::quiet_NaN());
  hw_velocity_commands_.resize(info_.joints.size(),
                               std::numeric_limits<double>::quiet_NaN());

  logger_ = std::make_shared<rclcpp::Logger>(
      rclcpp::get_logger("controller_manager.resource_manager.hardware_"
                         "component.system.MIRTE_arm"));
  clock_ = std::make_shared<rclcpp::Clock>(rclcpp::Clock());

  for (const hardware_interface::ComponentInfo &joint : info_.joints) {
    // position, and optionally velocity (feedforward, see servo_lookahead)
    if (joint.command_interfaces.size() != 1 &&
        joint.command_interfaces.size() != 2) {
      RCLCPP_FATAL(get_logger(),
                   "Joint '%s' has %zu command interfaces found. 1 or 2 "
                   "expected.",
                   joint.name.c_str(), joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joint.command_interfaces.size() == 2 &&
        joint.command_interfaces[1].name != hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_FATAL(get_logger(),
                   "Joint '%s' has second command interface %s. '%s' expected.",
                   joint.name.c_str(), joint.command_interfaces[1].name.c_str(),
                   hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[0].name !=
        hardware_interface::HW_IF_POSITION) {
      RCLCPP_FATAL(
          get_logger(),
          "Joint '%s' have %s command interfaces found. '%s' expected.",
          joint.name.c_str(), joint.command_interfaces[0].name.c_str(),
          hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 2) {
      RCLCPP_FATAL(get_logger(),
                   "Joint '%s' has %zu state interface. 2 expected.",
                   joint.name.c_str(), joint.state_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
      RCLCPP_FATAL(get_logger(),
                   "Joint '%s' have %s state interface. '%s' expected.",
                   joint.name.c_str(), joint.state_interfaces[0].name.c_str(),
                   hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MirteArmHardwareInterface::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  // Initialize the servo topics
  for (size_t i = 0; i < NUM_SERVOS; i++) {
    std::string joint_name = info_.joints[i].name;
    std::string servo_name = joint_name.substr(0, joint_name.size() - 6);
    auto servo_topic = (boost::format(topic_format) % servo_name).str();

    servo_pos_subs_.push_back(
        nh->create_subscription<mirte_msgs::msg::ServoPosition>(
            servo_topic, 1,
            [this, i](std::shared_ptr<mirte_msgs::msg::ServoPosition> msg) {
              this->ServoPositionCallback(msg, i);
            }));
  }

  if (!this->connectServices()) {
    RCLCPP_ERROR(get_logger(), "Could not connect to services");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // reset values always when configuring hardware
  for (std::size_t i = 0; i < hw_states_.size(); i++) {
    hw_states_[i] = NAN;
    hw_commands_[i] = NAN;
    hw_velocity_commands_[i] = NAN;
  }

  RCLCPP_INFO(get_logger(), "Successfully configured!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

void MirteArmHardwareInterface::updateParams(Params params) {
  this->params_ = params;

  RCLCPP_INFO(rclcpp::get_logger("mirte_arm_control"),
              "Updated servo_moved_dead_band to %f radians.",
              params.servo_moved_dead_band);
  RCLCPP_INFO(rclcpp::get_logger("mirte_arm_control"),
              "Updated servo_update_dead_band to %f radians.",
              params.servo_update_dead_band);
  RCLCPP_INFO(rclcpp::get_logger("mirte_arm_control"),
              "Updated servo_target_time to %f seconds.",
              params.servo_target_time);
  RCLCPP_INFO(rclcpp::get_logger("mirte_arm_control"),
              "Updated servo_lookahead to %f seconds.", params.servo_lookahead);
  this->servo_lookahead_ = params.servo_lookahead;
  this->servo_moved_dead_band_ = params.servo_moved_dead_band;
  this->servo_update_dead_band_ = params.servo_update_dead_band;
  this->servo_target_time_ = params.servo_target_time;
}

} // namespace mirte_arm_control

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mirte_arm_control::MirteArmHardwareInterface,
                       hardware_interface::SystemInterface)
