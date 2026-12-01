// https://slaterobots.com/blog/5abd8a1ed4442a651de5cb5b/how-to-implement-ros_control-on-a-custom-robot
// Roughly based on:
// https://github.com/eborghi10/my_ROS_mobile_robot/blob/master/my_robot_base/include/my_robot_hw_interface.h
// https://github.com/PickNikRobotics/ros_control_boilerplate
// https://github.com/DeborggraeveR/ampru

// https://github.com/resibots/dynamixel_control_hw/blob/master/include/dynamixel_control_hw/hardware_interface.hpp
// https://github.com/FRC900/2018RobotCode/blob/master/zebROS_ws/src/ros_control_boilerplate/include/ros_control_boilerplate/frcrobot_hw_interface.h
// INTERESTING CLEAN ONE:
// https://github.com/ros-controls/ros_controllers/blob/indigo-devel/diff_drive_controller/test/diffbot.h

#pragma once
#define _USE_MATH_DEFINES

// ROS
#include <mirte_msgs/msg/encoder_rad.hpp>
#include <mirte_msgs/msg/set_speed.hpp>
#include <mirte_msgs/msg/set_speed_multiple.hpp>
#include <mirte_msgs/srv/set_motor_speed.hpp>
#include <mirte_msgs/srv/set_speed_multiple.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/set_bool.hpp>
// ros_control
#include "hardware_interface/actuator_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include <realtime_tools/realtime_buffer.hpp>

// ostringstream
#include <algorithm>
#include <cmath>
#include <memory>
#include <sstream>

#include <boost/format.hpp>
#include <chrono>
#include <control_toolbox/pid.hpp>
#include <future>
#include <mutex>
#include <optional>
#include <thread>
const auto max_speed = 100; // Quick fix hopefully for power dip.

namespace mirte_base_control {

class MirteBaseHWInterface : public hardware_interface::SystemInterface {
public:
  MirteBaseHWInterface();
  RCLCPP_SHARED_PTR_DEFINITIONS(MirteBaseHWInterface);

  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareInfo &info) override;

  // on_configure
  // on_cleanup
  // on_shutdown
  // on_activate
  // on_deactivate
  // on_error
  // on_init
  // export_state_interfaces
  // export_command_interfaces
  // read
  // write
  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;

  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &previous_state) override;

  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;

  bool write_single(int joint, double speed, const rclcpp::Duration &period,
                    bool &updated);

  /*
   *
   */
  hardware_interface::return_type write(const rclcpp::Time &time,
                                        const rclcpp::Duration &period);

  /**
   * Reading encoder values and setting position and velocity of encoders
   */
  void read_single(int joint, const rclcpp::Duration &period);
  /**
   * Reading encoder values and setting position and velocity of encoders
   */
  hardware_interface::return_type read(const rclcpp::Time &time,
                                       const rclcpp::Duration &period);
  std::shared_ptr<rclcpp::Node> nh;
  // rclcpp::Node private_nh;

private:
  // hardware_interface::JointStateInterface jnt_state_interface;
  // hardware_interface::VelocityJointInterface jnt_vel_interface;
  std::vector<double> cmd;
  std::vector<double> pos;
  std::vector<double> vel;
  std::vector<double> eff;

  bool running_ = true;

  // settings from hw interface params
  struct SETTINGS {
    // Empty means: pick the telemetrix default for the selected mode, see
    // read_settings(). Use %s for the motor name.
    std::string separate_update_format = "";
    std::string single_update_name = "/io/set_multiple_motor_speeds";
    std::string encoder_topic_format = "/encoder/%s/rad";
    bool use_topic_update = true;
    bool use_single_update = true;
    double cmd_vel_deadzone = 10.0;
    double cmd_vel_update_deadzone = 3.0;
    bool always_send = false; // if true, always send motor commands
    // false: no encoder feedback, the state is the integrated command
    // (open loop, as on the MIRTE Pioneer without encoders).
    bool use_encoders = true;
    // Wheel speed (rad/s) at 100% motor command. When > 0 the velocity command
    // (rad/s) is converted to a motor percentage. When <= 0 the command is
    // sent as-is (e.g. when a PID controller already outputs a percentage).
    //
    // Why this is here and not in the PID controller: conceptually this is a
    // feedforward gain (100 / max_wheel_speed) of pid_controller with
    // P=I=D=0. On Humble that chain is not possible for a diff drive:
    // pid_controller exports no state interfaces and diff_drive_controller
    // always claims state interfaces on its wheel names (even with
    // open_loop: true). From Jazzy on both are fixed, so this conversion can
    // move to gains.<joint>.feedforward_gain and this parameter can go.
    double max_wheel_speed = 0.0;
    // Name of the PID controller to enable feedforward on. "none": no PID.
    std::string pid_controller = "pid_wheels_controller";
  } settings;

  void read_settings();

  // PARAM NAMES
  const std::string SEPARATE_UPDATE_FORMAT_PARAM_NAME =
      "separate_update_format";
  const std::string SINGLE_UPDATE_NAME_PARAM_NAME = "single_update_name";
  const std::string ENCODER_TOPIC_FORMAT_PARAM_NAME = "encoder_topic_format";
  const std::string USE_TOPIC_UPDATE_PARAM_NAME = "use_topic_update";
  const std::string USE_SINGLE_UPDATE_PARAM_NAME = "use_single_update";
  const std::string CMD_VEL_DEADZONE_PARAM_NAME = "cmd_vel_deadzone";
  const std::string CMD_VEL_UPDATE_DEADZONE_PARAM_NAME =
      "cmd_vel_update_deadzone";
  const std::string USE_ENCODERS_PARAM_NAME = "use_encoders";
  const std::string MAX_WHEEL_SPEED_PARAM_NAME = "max_wheel_speed";
  const std::string PID_CONTROLLER_PARAM_NAME = "pid_controller";
  // per joint (<param> inside <joint>)
  const std::string JOINT_MOTOR_PARAM_NAME = "motor";
  const std::string JOINT_ENCODER_PARAM_NAME = "encoder";

  // Convert the joint velocity command to the value sent to the motor.
  double to_motor_command(double joint_cmd) const;

  // Enable feedforward on the PID controller without blocking write().
  void enable_pid_feedforward();
  std::shared_ptr<rclcpp::Client<std_srvs::srv::SetBool>> ff_client_;
  std::optional<rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture>
      ff_future_;

  std::vector<double> _last_sent_cmd;
  std::vector<std::shared_ptr<const mirte_msgs::msg::EncoderRad>> _last_value;
  std::vector<int> _last_wheel_cmd_direction;

  std::vector<
      std::shared_ptr<rclcpp::Subscription<mirte_msgs::msg::EncoderRad>>>
      wheel_encoder_subs_;
  std::shared_ptr<rclcpp::Service<std_srvs::srv::Empty>> start_srv_;
  std::shared_ptr<rclcpp::Service<std_srvs::srv::Empty>> stop_srv_;

  // When using services:
  std::vector<std::shared_ptr<rclcpp::Client<mirte_msgs::srv::SetMotorSpeed>>>
      service_clients;
  std::vector<std::shared_ptr<mirte_msgs::srv::SetMotorSpeed::Request>>
      service_requests;

  // Services and single:
  std::shared_ptr<rclcpp::Client<mirte_msgs::srv::SetSpeedMultiple>>
      set_speed_multiple_client;
  std::shared_ptr<mirte_msgs::srv::SetSpeedMultiple::Request>
      set_speed_multiple_request;

  // When using topics:
  // Topics and multiple:
  std::vector<std::shared_ptr<rclcpp::Publisher<mirte_msgs::msg::SetSpeed>>>
      speed_publishers;
  std::vector<std::shared_ptr<mirte_msgs::msg::SetSpeed>> publish_msgs;
  // Topics and single:
  std::shared_ptr<rclcpp::Publisher<mirte_msgs::msg::SetSpeedMultiple>>
      set_speed_multiple_publisher;
  std::shared_ptr<mirte_msgs::msg::SetSpeedMultiple>
      set_speed_multiple_publish_msg;

  // Motor and encoder names per joint, used to format the topic/service names.
  // From the joint's <param name="motor"> / <param name="encoder">, falling
  // back to the joint name without the "_wheel_joint" suffix.
  std::vector<std::string> joints;
  std::vector<std::string> encoders;

  void start_callback(std::shared_ptr<std_srvs::srv::Empty::Request> req,
                      std::shared_ptr<std_srvs::srv::Empty::Response> res) {
    running_ = true;
    // return true;
  }

  void stop_callback(std::shared_ptr<std_srvs::srv::Empty::Request> req,
                     std::shared_ptr<std_srvs::srv::Empty::Response> res) {
    running_ = false;
    // return true;
  }

  void WheelEncoderCallback(std::shared_ptr<mirte_msgs::msg::EncoderRad> msg,
                            int joint) {
    if (msg->value < this->latest_msgs_[joint].readFromNonRT()->msg->value) {
      bidirectional = true;
    }
    const std::lock_guard<std::mutex> lock(this->encoder_mutex);

    this->latest_msgs_[joint].readFromNonRT()->counter++;
    this->latest_msgs_[joint].readFromNonRT()->msg = msg;
  }

  // Thread and function to restart service clients when the service server has
  // restarted
  std::future<void> reconnect_thread;
  bool init_service_clients();
  void start_reconnect();
  std::mutex service_clients_mutex;
  std::mutex encoder_mutex;

  struct Encoder_store {
    std::shared_ptr<mirte_msgs::msg::EncoderRad> msg;
    int counter;
  };

  std::vector<realtime_tools::RealtimeBuffer<Encoder_store>> latest_msgs_{};
  // thread for ros spinning
  std::jthread ros_thread;
  void ros_spin();

  bool feedforward_enabled_ = false;
  bool bidirectional = false; // assume it is one direction, when receiving any
                              // negative value, it will be set to true
  unsigned int NUM_JOINTS = 2;

}; // class

} // namespace mirte_base_control
