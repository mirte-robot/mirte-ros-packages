#pragma once
// The OLED settings of the robot config (the yaml that ROS uses, e.g.
// mirte_bringup/config/telemetrix/mirte_user_config.yaml), for tmx_oled_tool.
#include <chrono>
#include <optional>
#include <string>

#include <mirte_telemetrix_cpp/power_watcher.hpp>

struct OledConfig {
  std::string name;   // e.g. "rear", the key under "oled:" in the yaml
  std::string port;   // serial port of the MCU, empty: not in the config
  int sda, scl, bus;  // from "connector:" or "pins:"
  bool flip;          // "flip:"
  std::string script; // "default_screen_script:", empty: not a script
  std::chrono::milliseconds interval; // "default_screen_script_update_time:"
};

// What the daemon uses from the robot config: the first OLED, and the power
// watcher (battery and shutdown button, e.g. on the MIRTE Master), if they are
// in it.
struct RobotConfig {
  std::optional<OledConfig> oled;
  std::optional<mirte_power::PowerSettings> power;
};

// Reads the config with the same code as the ROS node (Parser, Mirte_Board,
// SSD1306Data, INA226Data), so every setting means the same as in ROS.
// Returns nothing when it cannot be read.
std::optional<RobotConfig> read_robot_config(const std::string &config_file);
