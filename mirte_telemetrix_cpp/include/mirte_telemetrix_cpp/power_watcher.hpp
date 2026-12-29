#pragma once
// The power watcher measures, but does not decide. It is used by the program
// that has the MCU: the ROS node (the "power_watcher" module, which also
// publishes the values as a ROS topic) or the OLED status daemon
// (tmx_oled_tool, while ROS does not run).
//
//   INA226 (voltage, current) and button --> PowerWatcher --> POWER_FILE
//
// POWER_FILE looks like the battery of a laptop in Linux
// (/sys/class/power_supply/BAT0/uevent), plus some MIRTE lines:
//   POWER_SUPPLY_NAME=power_watcher
//   POWER_SUPPLY_VOLTAGE_NOW=11850000      in microvolts, as in the kernel
//   POWER_SUPPLY_CURRENT_NOW=1200000       in microamperes
//   POWER_SUPPLY_CAPACITY=63               in %, of the voltage right now
//   MIRTE_BATTERY_LEVEL=65                 in %, to show (battery_level.hpp)
//   MIRTE_BATTERY_AVERAGE=11.912           the average voltage it is based on
//   MIRTE_BATTERY_STARTED=16.2             time of the first measurement
//   MIRTE_UPDATED=1313.0                   time of the measurement
//   MIRTE_BUTTON_PRESSED_SINCE=1312.4      empty: not pressed
//   MIRTE_BUTTON_PRESSES=1309.8,1310.5,1311.1  start of the last presses
//   MIRTE_BUTTON_TIME=2                    the limits from the robot config,
//   MIRTE_LOW_TIME=20                      for the script that decides
//   MIRTE_SHUTDOWN_PERCENTAGE=5
//   MIRTE_WARNING_PERCENTAGE=10
// Times are in seconds since boot (as /proc/uptime). The file is written every
// second, and right away when the button is pressed or released.
//
// mirte_power_check.sh (mirte-install-scripts) reads the file and decides
// whether the robot has to shut down (button held, battery low, no data), and
// runs the button script when the button is pressed 3 times quickly.
//
// At a shutdown (not a reboot) the power watcher also starts the countdown of
// the shutdown relay on the MCU: the MCU switches the power off once the
// computer is down.
#include <atomic>
#include <condition_variable>
#include <deque>
#include <iostream> // before Shutdown_relay.hpp, which uses std::cerr
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <tmx_cpp/modules/Shutdown_relay.hpp>
#include <tmx_cpp/sensors/INA226.hpp>
#include <tmx_cpp/tmx.hpp>

#include <mirte_telemetrix_cpp/battery_level.hpp>

class INA226Data;

namespace mirte_power {

inline const char *const POWER_FILE = "/run/mirte/power";

// The settings of the power watcher, from the robot config (see INA226Data)
struct PowerSettings {
  std::string name = "power_watcher";
  // the INA226
  uint8_t i2c_port = 0;
  uint8_t addr = 0x40;
  uint8_t sda = 0;
  uint8_t scl = 0;
  // the shutdown relay on the MCU
  bool has_relay = false;
  uint8_t relay_pin = 0;
  bool relay_off_value = false;
  uint8_t turn_off_time = 30; // seconds
  // the shutdown button
  bool has_button = false;
  uint8_t button_pin = 0;
  bool button_pressed_value = false;
  // limits, only passed on to mirte_power_check.sh
  double button_time = 1;         // seconds
  double low_time = 5;            // seconds
  double shutdown_percentage = 5; // %
  double warning_percentage = 10; // %
};

PowerSettings settings_from_config(const INA226Data &data);

class PowerWatcher {
public:
  PowerWatcher(PowerSettings settings, std::shared_ptr<tmx_cpp::TMX> tmx,
               std::shared_ptr<tmx_cpp::Sensors> sensors,
               std::shared_ptr<tmx_cpp::Modules> modules);
  ~PowerWatcher();
  // Stop writing (before the MCU connection stops)
  void stop();

  float voltage() const { return voltage_; }
  float current() const { return current_; }
  // The battery level to show (0-1), see battery_level.hpp
  float level();

private:
  void measured(float voltage, float current);
  void button_changed(uint8_t pin, uint8_t value);
  void run();
  void write_file();
  void restore_last_measurement();
  void arm_relay_at_poweroff();

  PowerSettings settings;
  std::shared_ptr<tmx_cpp::TMX> tmx;
  std::shared_ptr<tmx_cpp::INA226_module> ina226;
  std::shared_ptr<tmx_cpp::Shutdown_relay_module> relay;

  std::atomic<float> voltage_ = 0;
  std::atomic<float> current_ = 0;
  std::mutex mutex; // for the values below
  std::condition_variable wake;
  BatteryLevel battery;
  std::optional<double> measured_at;   // seconds since boot
  std::optional<double> pressed_since; // seconds since boot
  std::deque<double> presses;          // start of the last presses
  bool button_released_once = false;   // see button_changed
  bool changed = false;                // write the file right away
  bool stopping = false;
  bool relay_armed = false;
  std::thread thread;
};

} // namespace mirte_power
