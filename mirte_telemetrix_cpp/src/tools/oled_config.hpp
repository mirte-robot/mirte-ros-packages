#pragma once
// The OLED settings of the robot config (the yaml that ROS uses, e.g.
// mirte_bringup/config/telemetrix/mirte_user_config.yaml), for tmx_oled_tool.
#include <chrono>
#include <optional>
#include <string>

struct OledConfig {
  std::string name;   // e.g. "rear", the key under "oled:" in the yaml
  std::string port;   // serial port of the MCU, empty: not in the config
  int sda, scl, bus;  // from "connector:" or "pins:"
  bool flip;          // "flip:"
  std::string script; // "default_screen_script:", empty: not a script
  std::chrono::milliseconds interval; // "default_screen_script_update_time:"
};

// Reads the config with the same code as the ROS node (Parser, Mirte_Board,
// SSD1306Data), so every setting means the same as in ROS. Uses the first
// OLED in the config. Returns nothing when there is no OLED in it, or when it
// cannot be read.
std::optional<OledConfig> read_oled_config(const std::string &config_file);
