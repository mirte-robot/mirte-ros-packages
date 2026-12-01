#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <algorithm>
#include <boost/algorithm/string.hpp>
#include <chrono>

#include <mirte_base_control.hpp>
namespace mirte_base_control {

bool MirteBaseHWInterface::write_single(int joint, double speed,
                                        const rclcpp::Duration &period,
                                        bool &updated) {

  bool in_deadzone =
      std::abs(speed) <
      this->settings.cmd_vel_deadzone; // if set to 0 bc too low percentage
  bool to_deadzone =
      _last_sent_cmd[joint] != 0 &&
      in_deadzone; // if moving from moving to deadzone, force update
  if (in_deadzone) {
    speed = 0;
  }
  auto diff = std::abs(speed - _last_sent_cmd[joint]);
  if (!this->settings.use_single_update) {
    if (diff >= this->settings.cmd_vel_update_deadzone || to_deadzone) {
      updated = true;
      this->_last_sent_cmd[joint] = speed;

      if (this->settings.use_topic_update) {
        // publish topic
        this->publish_msgs[joint]->speed = speed;
        this->speed_publishers[joint]->publish(*this->publish_msgs[joint]);
      } else {
        this->service_requests[joint]->speed = (int)speed;
        this->service_clients[joint]->async_send_request(
            this->service_requests[joint]);
      }
    }
  } else {
    if (to_deadzone ||
        diff >= this->settings.cmd_vel_update_deadzone) { // if upd_deadzone ==
                                                          // 0, then always upd
      updated = true;
      this->_last_sent_cmd[joint] = speed;
    }
    // if another joint is sending an update, then just send all joints,
    // otherwise wait for the next loop.
    this->set_speed_multiple_request->speeds[joint].speed = speed;
  }

  return true;
}

hardware_interface::return_type
MirteBaseHWInterface::write(const rclcpp::Time &time,
                            const rclcpp::Duration &period) {

  // Putting this logic in on_init() or on_activate() will
  // deadlock the controller (PID controller will wait for
  // HW inreface to be up).
  // On Humble the PID controller starts with feedforward mode OFF and only
  // the set_feedforward_control service turns it on. Note: the service only
  // switches the mode, the term is reference * gains.<joint>.feedforward_gain
  // (default 0.0), so the gain must be set in the controller config.
  // TODO: remove from Jazzy onward: set enable_feedforward: true in the
  // pid_controller config instead (the service is deprecated there).
  if (!feedforward_enabled_ && !this->settings.pid_controller.empty()) {
    this->enable_pid_feedforward();
  }

  if (!running_) {
    for (size_t i = 0; i < NUM_JOINTS; i++) {
      cmd[i] = 0.0;
      // this will stop the motors, but will not block other nodes from sending
      // speed commands to the motors.
    }
  }

  // block for guard
  {
    // make sure the clients don't get overwritten while calling them
    const std::lock_guard<std::mutex> lock(this->service_clients_mutex);

    bool updated = false;
    for (size_t i = 0; i < NUM_JOINTS; i++) {
      if (!write_single(i, to_motor_command(cmd[i]), period, updated)) {
        // TODO: add reconnect
        return hardware_interface::return_type::ERROR;
      }
    }
    if (updated && this->settings.use_single_update) {
      if (this->settings.use_topic_update) {
        // publish topic
        for (size_t i = 0; i < NUM_JOINTS; i++) {
          this->set_speed_multiple_publish_msg->speeds[i].speed =
              this->set_speed_multiple_request->speeds[i].speed;
        }
        this->set_speed_multiple_publisher->publish(
            *this->set_speed_multiple_publish_msg);
      } else {
        this->set_speed_multiple_client->async_send_request(
            this->set_speed_multiple_request);
      }
    }
    // Set the direction in so the read() can use it
    // only fir single dir encoders
    for (size_t i = 0; i < NUM_JOINTS; i++) {
      _last_wheel_cmd_direction[i] = cmd[i] > 0.0 ? 1 : (cmd[i] < 0.0 ? -1 : 0);
    }
  }
  return hardware_interface::return_type::OK;
}

double MirteBaseHWInterface::to_motor_command(double joint_cmd) const {
  if (this->settings.max_wheel_speed <= 0.0) {
    return joint_cmd;
  }
  const double percentage = joint_cmd / this->settings.max_wheel_speed * 100.0;
  return std::clamp(percentage, -100.0, 100.0);
}

void MirteBaseHWInterface::enable_pid_feedforward() {
  using namespace std::chrono_literals;
  // A request is in flight: check it without blocking the control loop.
  if (ff_future_.has_value()) {
    if (ff_future_->wait_for(0s) != std::future_status::ready) {
      return;
    }
    auto response = ff_future_->get();
    ff_future_.reset();
    if (response && response->success) {
      feedforward_enabled_ = true;
      RCLCPP_INFO(rclcpp::get_logger("MirteBaseSystemHardware"),
                  "Enabled feedforward on %s",
                  this->settings.pid_controller.c_str());
    }
    return;
  }

  if (!ff_client_) {
    ff_client_ = nh->create_client<std_srvs::srv::SetBool>(
        "/" + this->settings.pid_controller + "/set_feedforward_control");
  }
  // The PID controller is started after the hardware, so the service may not
  // be there yet. Try again in the next write().
  if (!ff_client_->service_is_ready()) {
    return;
  }
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = true;
  ff_future_ = ff_client_->async_send_request(request).share();
}

void MirteBaseHWInterface::read_single(int joint,
                                       const rclcpp::Duration &period) {
  if (!this->settings.use_encoders) {
    // Open loop: integrate the commanded wheel velocity.
    pos[joint] += period.seconds() * cmd[joint];
    vel[joint] = cmd[joint];
    return;
  }
  const std::lock_guard<std::mutex> lock(this->encoder_mutex);

  const auto last_msg = latest_msgs_[joint].readFromRT()->msg;
  if (last_msg == nullptr) {
    return;
  }
  const auto first_msg = _last_value[joint];

  auto distance_rad = last_msg->value - first_msg->value;
  const auto period_sec = (rclcpp::Time(last_msg->header.stamp) -
                           rclcpp::Time(first_msg->header.stamp))
                              .seconds();
  _last_value[joint] = last_msg; // update last value for next loop

  if (!bidirectional) { // if encoder is counting bidirectional, then it
                        // decreases by itself, dont want to use
                        // last_wheel_cmd_direction
    distance_rad *= _last_wheel_cmd_direction[joint];
  }

  // Doesn't work with single pin encoders, but no'ones using pos for odom with
  // those anyways.

  pos[joint] += distance_rad;

  auto velo = distance_rad / period_sec;
  if (latest_msgs_[joint].readFromRT()->counter >
      0) { // if no new message, don't update.
    vel[joint] = velo;
  }
}
std::vector<hardware_interface::StateInterface>
MirteBaseHWInterface::export_state_interfaces() {
  std::cout << "export_state_interfaces" << std::endl;
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (auto i = 0u; i < info_.joints.size(); i++) {
    std::cout << "export_state_interfaces " << i
              << " name: " << info_.joints[i].name << std::endl;

    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &pos[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &vel[i]));
  }
  std::cout << "export_state_interfaces done" << std::endl;
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
MirteBaseHWInterface::export_command_interfaces() {
  std::cout << "export_command_interfaces" << std::endl;
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (auto i = 0u; i < info_.joints.size(); i++) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &cmd[i]));
  }
  std::cout << "export_command_interfaces done" << std::endl;
  return command_interfaces;
}

hardware_interface::return_type
MirteBaseHWInterface::read(const rclcpp::Time &time,
                           const rclcpp::Duration &period) {
  // std::cout << "read" << std::endl;
  for (size_t i = 0; i < NUM_JOINTS; i++) {
    this->read_single(i, period);
  }
  // std::cout << "read done" << std::endl;

  return hardware_interface::return_type::OK;
}
using namespace std::chrono_literals;

bool MirteBaseHWInterface::init_service_clients() {

  std::cout << "init_service_clients" << std::endl;
  std::cout << "settings.use_single_update: "
            << this->settings.use_single_update << std::endl;
  std::cout << "settings.use_topic_update: " << this->settings.use_topic_update
            << std::endl;

  service_clients.clear();
  service_requests.clear();
  if (!this->settings.use_single_update) {
    {
      const std::lock_guard<std::mutex> lock(this->service_clients_mutex);
      if (this->settings.use_topic_update) {
        this->publish_msgs.clear();
        this->speed_publishers.clear();
        for (size_t i = 0; i < NUM_JOINTS; i++) {
          auto pub = (boost::format(this->settings.separate_update_format) %
                      this->joints[i])
                         .str();
          auto publisher =
              nh->template create_publisher<mirte_msgs::msg::SetSpeed>(pub, 1);
          auto msg = std::make_shared<mirte_msgs::msg::SetSpeed>();
          this->publish_msgs.push_back(msg);
          this->speed_publishers.push_back(publisher);
        }
      } else {
        service_clients.clear();
        service_requests.clear();
        for (size_t i = 0; i < NUM_JOINTS; i++) {
          auto motor_service =
              (boost::format(this->settings.separate_update_format) %
               this->joints[i])
                  .str();
          auto client = nh->create_client<mirte_msgs::srv::SetMotorSpeed>(
              motor_service); // TODO: add persistent connection

          auto MAX_WAIT_TIME = 10;
          auto wait_time = 0;
          service_clients.push_back(client);
          service_requests.push_back(
              std::make_shared<mirte_msgs::srv::SetMotorSpeed::Request>());
        }
      }
    }

  } else {
    // single
    // set speed multiple request is always filled by each motor, if topic, then
    // copied to publish msg, if service, then sent as service request
    this->set_speed_multiple_request =
        std::make_shared<mirte_msgs::srv::SetSpeedMultiple::Request>();
    this->set_speed_multiple_request->speeds.resize(NUM_JOINTS);
    for (size_t i = 0;
         i <
         std::min((size_t)NUM_JOINTS,
                  (size_t)this->set_speed_multiple_request->speeds.max_size());
         i++) {
      this->set_speed_multiple_request->speeds[i].speed = 0;
      this->set_speed_multiple_request->speeds[i].name = this->joints[i];
    }

    if (this->settings.use_topic_update) {
      this->set_speed_multiple_publish_msg =
          std::make_shared<mirte_msgs::msg::SetSpeedMultiple>();
      this->set_speed_multiple_publish_msg->speeds.resize(NUM_JOINTS);
      for (auto i = 0; i < NUM_JOINTS; i++) {
        this->set_speed_multiple_publish_msg->speeds[i].name = this->joints[i];
      }
      this->set_speed_multiple_publisher =
          nh->template create_publisher<mirte_msgs::msg::SetSpeedMultiple>(
              this->settings.single_update_name, 1);
    } else {
      this->set_speed_multiple_client =
          nh->create_client<mirte_msgs::srv::SetSpeedMultiple>(
              this->settings.single_update_name);
      this->set_speed_multiple_client->async_send_request(
          this->set_speed_multiple_request);
    }

    auto MAX_WAIT_TIME = 10;
    auto wait_time = 0;
  }

  assert(this->service_clients.size() == NUM_JOINTS ||
         this->settings.use_single_update || this->settings.use_topic_update);
  assert(this->service_requests.size() == NUM_JOINTS ||
         this->settings.use_single_update || this->settings.use_topic_update);
  assert(this->publish_msgs.size() == NUM_JOINTS ||
         !this->settings.use_topic_update || this->settings.use_single_update);
  assert(this->speed_publishers.size() == NUM_JOINTS ||
         !this->settings.use_topic_update || this->settings.use_single_update);

  return true;
}

hardware_interface::CallbackReturn MirteBaseHWInterface::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  // BEGIN: This part here is for exemplary purposes - Please do not copy to
  // your production code
  RCLCPP_INFO(rclcpp::get_logger("MirteBaseSystemHardware"),
              "Activating ...please wait...");

  RCLCPP_INFO(rclcpp::get_logger("MirteBaseSystemHardware"),
              "Successfully activated!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MirteBaseHWInterface::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  // write 0s to all motors in write() to stop the robot

  for (size_t i = 0; i < NUM_JOINTS; i++) {
    cmd[i] = 0;
  }
  this->write(rclcpp::Time(),
              rclcpp::Duration(0, 100)); // send stop command to motors
  // BEGIN: This part here is for exemplary purposes - Please do not copy to
  // your production code
  // RCLCPP_INFO(rclcpp::get_logger("MirteBaseSystemHardware"), "Deactivating
  // ...please wait...");

  // for (auto i = 0; i < 2; i++)
  // {
  //   rclcpp::sleep_for(std::chrono::seconds(1));
  //   RCLCPP_INFO(
  //     rclcpp::get_logger("MirteBaseSystemHardware"), "%.1f seconds left...",
  //     2 - i);
  // }
  // END: This part here is for exemplary purposes - Please do not copy to your
  // production code

  RCLCPP_INFO(rclcpp::get_logger("MirteBaseSystemHardware"),
              "Successfully deactivated!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

void MirteBaseHWInterface::ros_spin() { rclcpp::spin(nh); }

void MirteBaseHWInterface::read_settings() {
  if (info_.hardware_parameters.count(SEPARATE_UPDATE_FORMAT_PARAM_NAME)) {
    this->settings.separate_update_format =
        info_.hardware_parameters.at(SEPARATE_UPDATE_FORMAT_PARAM_NAME);
  }
  if (info_.hardware_parameters.count(SINGLE_UPDATE_NAME_PARAM_NAME)) {
    this->settings.single_update_name =
        info_.hardware_parameters.at(SINGLE_UPDATE_NAME_PARAM_NAME);
  }
  if (info_.hardware_parameters.count(USE_TOPIC_UPDATE_PARAM_NAME)) {
    this->settings.use_topic_update =
        boost::algorithm::to_lower_copy(info_.hardware_parameters.at(
            USE_TOPIC_UPDATE_PARAM_NAME)) == "true";
  }
  if (info_.hardware_parameters.count(USE_SINGLE_UPDATE_PARAM_NAME)) {
    std::cout << "use_single_update: "
              << info_.hardware_parameters.at(USE_SINGLE_UPDATE_PARAM_NAME)
              << std::endl;
    this->settings.use_single_update =
        boost::algorithm::to_lower_copy(info_.hardware_parameters.at(
            USE_SINGLE_UPDATE_PARAM_NAME)) == "true";
  }
  if (info_.hardware_parameters.count(CMD_VEL_DEADZONE_PARAM_NAME)) {
    this->settings.cmd_vel_deadzone =
        std::stod(info_.hardware_parameters.at(CMD_VEL_DEADZONE_PARAM_NAME));
  }
  if (info_.hardware_parameters.count(CMD_VEL_UPDATE_DEADZONE_PARAM_NAME)) {
    this->settings.cmd_vel_update_deadzone = std::stod(
        info_.hardware_parameters.at(CMD_VEL_UPDATE_DEADZONE_PARAM_NAME));
    if (this->settings.cmd_vel_update_deadzone == 0) {
      // this->settings.always_send = true;
    }
  }
  if (info_.hardware_parameters.count(ENCODER_TOPIC_FORMAT_PARAM_NAME)) {
    this->settings.encoder_topic_format =
        info_.hardware_parameters.at(ENCODER_TOPIC_FORMAT_PARAM_NAME);
  }
  if (info_.hardware_parameters.count(USE_ENCODERS_PARAM_NAME)) {
    this->settings.use_encoders =
        boost::algorithm::to_lower_copy(info_.hardware_parameters.at(
            USE_ENCODERS_PARAM_NAME)) == "true";
  }
  if (info_.hardware_parameters.count(MAX_WHEEL_SPEED_PARAM_NAME)) {
    this->settings.max_wheel_speed =
        std::stod(info_.hardware_parameters.at(MAX_WHEEL_SPEED_PARAM_NAME));
  }
  if (info_.hardware_parameters.count(PID_CONTROLLER_PARAM_NAME)) {
    this->settings.pid_controller =
        info_.hardware_parameters.at(PID_CONTROLLER_PARAM_NAME);
    // "none" disables it (an empty <param> is not allowed in the URDF)
    if (boost::algorithm::to_lower_copy(this->settings.pid_controller) ==
        "none") {
      this->settings.pid_controller.clear();
    }
  }
  // Defaults match the names served by mirte_telemetrix_cpp
  // (motor/<name>/speed topic and motor/<name>/set_speed service).
  if (this->settings.separate_update_format.empty()) {
    this->settings.separate_update_format = this->settings.use_topic_update
                                                ? "/io/motor/%s/speed"
                                                : "/io/motor/%s/set_speed";
  }

  // print all settings:
  rclcpp::Logger logger = rclcpp::get_logger("MirteBaseSystemHardware");
  RCLCPP_INFO_STREAM(logger, "separate_update_format: "
                                 << this->settings.separate_update_format);
  RCLCPP_INFO_STREAM(
      logger, "single_update_name: " << this->settings.single_update_name);
  RCLCPP_INFO_STREAM(logger,
                     "use_topic_update: " << this->settings.use_topic_update);
  RCLCPP_INFO_STREAM(logger,
                     "use_single_update: " << this->settings.use_single_update);
  RCLCPP_INFO_STREAM(logger,
                     "cmd_vel_deadzone: " << this->settings.cmd_vel_deadzone);
  RCLCPP_INFO_STREAM(logger, "cmd_vel_update_deadzone: "
                                 << this->settings.cmd_vel_update_deadzone);
  RCLCPP_INFO_STREAM(
      logger, "encoder_topic_format: " << this->settings.encoder_topic_format);
  RCLCPP_INFO_STREAM(logger, "use_encoders: " << this->settings.use_encoders);
  RCLCPP_INFO_STREAM(logger,
                     "max_wheel_speed: " << this->settings.max_wheel_speed);
  RCLCPP_INFO_STREAM(logger,
                     "pid_controller: " << this->settings.pid_controller);
}

using namespace std::placeholders;
MirteBaseHWInterface::MirteBaseHWInterface() {};
hardware_interface::CallbackReturn
MirteBaseHWInterface::on_init(const hardware_interface::HardwareInfo &info) {
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::cout << "starting on_init" << std::endl;
  nh = rclcpp::Node::make_shared("mirte_base_control");
  std::cout << "on_init" << __LINE__ << std::endl;
  running_ = true;
  start_srv_ = nh->create_service<std_srvs::srv::Empty>(
      "start", std::bind(&MirteBaseHWInterface::start_callback, this, _1, _2));
  std::cout << "on_init" << __LINE__ << std::endl;
  stop_srv_ = nh->create_service<std_srvs::srv::Empty>(
      "stop", std::bind(&MirteBaseHWInterface::stop_callback, this, _1, _2));
  std::cout << "on_init" << __LINE__ << std::endl;
  std::cout << "Initializing MirteBaseHWInterface" << std::endl;
  std::cout << "on_init" << __LINE__ << std::endl;
  this->ros_thread = std::jthread([this] { this->ros_spin(); });
  this->read_settings();
  this->NUM_JOINTS = info.joints.size();
  if (this->NUM_JOINTS > 2) {
    this->bidirectional = true;
  }
  std::cout << "on_init" << __LINE__ << std::endl;
  // Initialize raw data
  for (size_t i = 0; i < NUM_JOINTS; i++) {
    // _wheel_encoder.push_back(0);
    latest_msgs_.push_back(realtime_tools::RealtimeBuffer<Encoder_store>{});
    latest_msgs_[i].writeFromNonRT(
        {std::make_shared<mirte_msgs::msg::EncoderRad>(),
         0}); // initialize with empty msg
    _last_value.push_back(std::make_shared<mirte_msgs::msg::EncoderRad>());
    _last_wheel_cmd_direction.push_back(0);
    _last_sent_cmd.push_back(-1000);

    pos.push_back(0);
    vel.push_back(0);
    eff.push_back(0);
    cmd.push_back(0);
  }
  // assert(_wheel_encoder.size() == NUM_JOINTS);
  // assert(_last_value.size() == NUM_JOINTS);
  assert(_last_wheel_cmd_direction.size() == NUM_JOINTS);
  // assert(_last_cmd.size() == NUM_JOINTS);
  assert(pos.size() == NUM_JOINTS);
  assert(vel.size() == NUM_JOINTS);
  assert(eff.size() == NUM_JOINTS);
  assert(cmd.size() == NUM_JOINTS);

  // this->joints = {"left", // Edit the control.yaml when using this for the
  //                         // normal mirte as well
  //                 "right"};
  // if (NUM_JOINTS == 4) {
  //   this->joints = {"front_left", "rear_left", "rear_right", "front_right"};
  // }
  this->joints.clear();
  this->encoders.clear();
  rcl_interfaces::msg::ParameterDescriptor read_only;
  read_only.read_only = true;
  for (size_t i = 0; i < NUM_JOINTS; i++) {
    const auto &joint = info.joints[i];
    auto name = joint.name;
    // remove _wheel_joint suffix if it exists, to get the joint name (e.g.
    // left, right), needed for the topic and service names formatting
    if (name.ends_with("_wheel_joint")) {
      name = name.substr(0, name.size() - std::string("_wheel_joint").size());
    }
    // An explicit motor/encoder name on the joint overrides the default.
    auto motor = joint.parameters.count(JOINT_MOTOR_PARAM_NAME)
                     ? joint.parameters.at(JOINT_MOTOR_PARAM_NAME)
                     : name;
    auto encoder = joint.parameters.count(JOINT_ENCODER_PARAM_NAME)
                       ? joint.parameters.at(JOINT_ENCODER_PARAM_NAME)
                       : motor;
    this->joints.push_back(motor);
    this->encoders.push_back(encoder);
    // Expose the mapping so other tools (e.g. the web interface) can read it.
    nh->declare_parameter("motors." + joint.name, motor, read_only);
    nh->declare_parameter("encoders." + joint.name, encoder, read_only);
    RCLCPP_INFO(rclcpp::get_logger("MirteBaseSystemHardware"),
                "Joint '%s': motor '%s', encoder '%s'", joint.name.c_str(),
                motor.c_str(), encoder.c_str());
  }
  std::cout << "Initializing MirteBaseHWInterface with " << NUM_JOINTS
            << " joints" << std::endl;

  for (const hardware_interface::ComponentInfo &joint : info_.joints) {
    // DiffBotSystem has exactly two states and one command interface on each
    // joint
    if (joint.command_interfaces.size() != 1) {
      RCLCPP_FATAL(rclcpp::get_logger("MirteBaseSystemHardware"),
                   "Joint '%s' has %zu command interfaces found. 1 expected.",
                   joint.name.c_str(), joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[0].name !=
        hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_FATAL(
          rclcpp::get_logger("MirteBaseSystemHardware"),
          "Joint '%s' have %s command interfaces found. '%s' expected.",
          joint.name.c_str(), joint.command_interfaces[0].name.c_str(),
          hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 2) {
      RCLCPP_FATAL(rclcpp::get_logger("MirteBaseSystemHardware"),
                   "Joint '%s' has %zu state interface. 2 expected.",
                   joint.name.c_str(), joint.state_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
      RCLCPP_FATAL(
          rclcpp::get_logger("MirteBaseSystemHardware"),
          "Joint '%s' have '%s' as first state interface. '%s' expected.",
          joint.name.c_str(), joint.state_interfaces[0].name.c_str(),
          hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_FATAL(
          rclcpp::get_logger("MirteBaseSystemHardware"),
          "Joint '%s' have '%s' as second state interface. '%s' expected.",
          joint.name.c_str(), joint.state_interfaces[1].name.c_str(),
          hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // Initialize publishers and subscribers
  for (size_t i = 0; i < NUM_JOINTS && this->settings.use_encoders; i++) {
    auto encoder_topic =
        (boost::format(this->settings.encoder_topic_format) % this->encoders[i])
            .str();
    std::cout << "add encoder topic: " << encoder_topic << std::endl;
    wheel_encoder_subs_.push_back(
        nh->create_subscription<mirte_msgs::msg::EncoderRad>(
            encoder_topic, 1,
            [this, i](std::shared_ptr<mirte_msgs::msg::EncoderRad> msg) {
              this->WheelEncoderCallback(msg, i);
            }));
  }
  assert(joints.size() == NUM_JOINTS);
  if (!this->init_service_clients()) {
    RCLCPP_ERROR(rclcpp::get_logger("MirteBaseSystemHardware"),
                 "Could not connect to services");
    return hardware_interface::CallbackReturn::ERROR;
  }
  // assert(service_requests.size() == NUM_JOINTS);

  // assert(service_clients.size() == NUM_JOINTS);
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::cout << "finished on_init" << std::endl;
  return hardware_interface::CallbackReturn::SUCCESS;
}

void MirteBaseHWInterface::start_reconnect() {
  using namespace std::chrono_literals;
  std::cout << "start_reconnect" << std::endl;
  if (this->reconnect_thread.valid()) { // does it already exist or not?

    // Use wait_for() with zero milliseconds to check thread status.
    auto status = this->reconnect_thread.wait_for(0ms);

    if (status !=
        std::future_status::ready) { // Still running -> already reconnecting
      return;
    }
  }

  /* Run the reconnection on a different thread to not pause the ros-control
    loop. The launch policy std::launch::async makes sure that the task is run
    asynchronously on a new thread. */

  this->reconnect_thread =
      std::async(std::launch::async, [this] { this->init_service_clients(); });
}

} // namespace mirte_base_control

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mirte_base_control::MirteBaseHWInterface,
                       hardware_interface::SystemInterface)
