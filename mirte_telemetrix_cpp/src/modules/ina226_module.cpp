#include <chrono>
#include <functional>

#include <mirte_telemetrix_cpp/modules/ina226_module.hpp>
#include <mirte_telemetrix_cpp/util.hpp> // exec

using namespace std::chrono_literals;
using namespace std::placeholders; // for _1, _2, _3...

INA226_sensor::INA226_sensor(NodeData node_data, INA226Data ina_data,
                             std::shared_ptr<tmx_cpp::Sensors> sensors,
                             std::shared_ptr<tmx_cpp::Modules> modules)
    : Mirte_module(node_data, {ina_data.scl, ina_data.sda},
                   (ModuleData)ina_data),
      data(ina_data) {
  // Measuring, the button and the relay: the same code as the OLED status
  // daemon uses (see power_watcher.hpp).
  this->watcher = std::make_unique<mirte_power::PowerWatcher>(
      mirte_power::settings_from_config(ina_data), tmx, sensors, modules);

  // Use default QOS for sensor publishers as specified in REP2003
  this->battery_pub = nh->create_publisher<sensor_msgs::msg::BatteryState>(
      "power/" + this->name, rclcpp::SystemDefaultsQoS());

  this->shutdown_service = nh->create_service<std_srvs::srv::SetBool>(
      "power/" + this->name + "/shutdown",
      std::bind(&INA226_sensor::shutdown_robot_service_callback, this, _1, _2),
      rclcpp::ServicesQoS().get_rmw_qos_profile(), this->callback_group);

#ifdef WITH_GPIO // LED Battery indicator
  if (this->data.use_percentage_led) {
    node_data.add_timer(
        0.5s, std::bind(&INA226_sensor::battery_led_timer_callback, this));
  }
#endif
}

void INA226_sensor::stop() { this->watcher->stop(); }

void INA226_sensor::update() { // published at 1Hz
  if (this->battery_pub->get_subscription_count() == 0) {
    return;
  }
  auto msg = sensor_msgs::msg::BatteryState();
  msg.header = get_header();
  msg.voltage = this->watcher->voltage();
  msg.current = this->watcher->current();
  msg.percentage = this->watcher->percentage();
  this->battery_pub->publish(msg);
}

// Shut the robot down, the same way as everything else does (the reason is
// shown on the OLED). The power watcher switches the power off at the end.
void INA226_sensor::shutdown_robot_service_callback(
    const std_srvs::srv::SetBool::Request::ConstSharedPtr req,
    std_srvs::srv::SetBool::Response::SharedPtr res) {
  if (req->data) {
#ifndef MIRTE_TESTING_ON_X86
    exec("mirte_poweroff --reason 'ROS service'");
#else
    std::cout << "MIRTE_TESTING_ON_X86 is defined, not actually shutting down "
                 "the robot."
              << std::endl;
#endif
  }
  res->success = req->data;
  res->message = req->data ? "Shutting down" : "Not shutting down";
}

std::vector<std::shared_ptr<INA226_sensor>>
INA226_sensor::get_ina_modules(NodeData node_data,
                               std::shared_ptr<Parser> parser,
                               std::shared_ptr<tmx_cpp::Sensors> sensors,
                               std::shared_ptr<tmx_cpp::Modules> modules) {
  std::vector<std::shared_ptr<INA226_sensor>> new_modules;
  for (auto data : INA226Data::parse_all(parser, node_data.board)) {
    new_modules.push_back(
        std::make_shared<INA226_sensor>(node_data, data, sensors, modules));
  }
  return new_modules;
}

#ifdef WITH_GPIO
void INA226_sensor::battery_led_timer_callback() {
  // show the SOC by blinking the led. Shorter pulse -> lower SOC
  // cycle time of 5s
  auto now = std::chrono::system_clock::now().time_since_epoch() / 1ms;
  auto time_msec = now % 5000;

  auto percentage = this->watcher->percentage() * 5000;
  if (time_msec > percentage) {
    // turn off the led
    data.percentage_led_pin->write(0);
  } else {
    // turn on the led
    data.percentage_led_pin->write(1);
  }
}
#endif
