#pragma once
// The "power_watcher" module of the ROS node: the battery (INA226) and the
// shutdown button and relay of the power board (MIRTE Master).
//
// Measuring is done by the PowerWatcher (power_watcher.hpp), which the OLED
// status daemon also uses while ROS does not run. This module makes it
// available in ROS:
//   topic   power/NAME           (sensor_msgs/BatteryState)
//   service power/NAME/shutdown  (std_srvs/SetBool, true: shut down)
// Whether the robot has to shut down (button held, battery low) is decided by
// mirte_power_check.sh (mirte-install-scripts), not here.
#include <memory>

#include <mirte_telemetrix_cpp/modules/base_module.hpp>
#include <mirte_telemetrix_cpp/parsers/modules/ina226_data.hpp>
#include <mirte_telemetrix_cpp/power_watcher.hpp>

#include <sensor_msgs/msg/battery_state.hpp>
#include <std_srvs/srv/set_bool.hpp>

class INA226_sensor : public Mirte_module {
public:
  INA226_sensor(NodeData node_data, INA226Data ina_data,
                std::shared_ptr<tmx_cpp::Sensors> sensors,
                std::shared_ptr<tmx_cpp::Modules> modules);

  INA226Data data;

  virtual void update() override;
  virtual void stop() override;

  static std::vector<std::shared_ptr<INA226_sensor>>
  get_ina_modules(NodeData node_data, std::shared_ptr<Parser> parser,
                  std::shared_ptr<tmx_cpp::Sensors> sensors,
                  std::shared_ptr<tmx_cpp::Modules> modules);

private:
  std::unique_ptr<mirte_power::PowerWatcher> watcher;

  // Publisher: power/NAME
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub;
  // Service: power/NAME/shutdown
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr shutdown_service;

  void shutdown_robot_service_callback(
      const std_srvs::srv::SetBool::Request::ConstSharedPtr req,
      std_srvs::srv::SetBool::Response::SharedPtr res);
#ifdef WITH_GPIO
  void battery_led_timer_callback();
#endif
};
