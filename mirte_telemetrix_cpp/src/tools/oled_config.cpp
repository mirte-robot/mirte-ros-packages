#include "oled_config.hpp"

#include <filesystem>
#include <iostream>

#include <rclcpp/rclcpp.hpp>

#include <mirte_telemetrix_cpp/mirte-board.hpp>
#include <mirte_telemetrix_cpp/parsers/modules/ina226_data.hpp>
#include <mirte_telemetrix_cpp/parsers/modules/ssd1306_data.hpp>
#include <mirte_telemetrix_cpp/parsers/parsers.hpp>

namespace {

bool is_executable(const std::string &path) {
  std::error_code ec;
  auto perms = std::filesystem::status(path, ec).permissions();
  return !ec && (perms & (std::filesystem::perms::owner_exec |
                          std::filesystem::perms::group_exec |
                          std::filesystem::perms::others_exec)) !=
                    std::filesystem::perms::none;
}

std::optional<RobotConfig> parse(const std::string &config_file) {
  // The parser reads the config from the parameters of a ROS node, as in the
  // ROS node (see mirte-telemetrix.cpp). This node is only used for that: it
  // does not spin and offers nothing to other nodes.
  auto node = std::make_shared<rclcpp::Node>(
      "mirte_oled_status",
      rclcpp::NodeOptions()
          .arguments({"--ros-args", "--params-file", config_file})
          .allow_undeclared_parameters(true)
          .automatically_declare_parameters_from_overrides(true)
          .start_parameter_services(false)
          .start_parameter_event_publisher(false)
          .enable_rosout(false));
  auto parser = std::make_shared<Parser>(node);

  // A "raw" board asks the MCU which pins it has, so it needs a connection;
  // the other boards know their pins (and connectors) themselves.
  auto &mirte = parser->params_object.device.mirte;
  if (mirte.type == "breadboard" && mirte.board == "raw") {
    std::cerr << "Config: the raw board needs the MCU to find the pins, give "
                 "the pins with -i"
              << std::endl;
    return {};
  }
  auto board = Mirte_Board::create(parser, nullptr);
  if (!board) {
    return {};
  }

  RobotConfig robot;
  auto powers = INA226Data::parse_all(parser, board);
  if (!powers.empty()) {
    robot.power = mirte_power::settings_from_config(powers.front());
  }

  auto oleds = SSD1306Data::parse_all(parser, board);
  if (oleds.empty()) {
    std::cerr << "Config: no OLED in " << config_file << std::endl;
    return robot;
  }
  auto &oled = oleds.front();
  if (oleds.size() > 1) {
    std::cout << "Config: " << oleds.size()
              << " OLEDs, the status screen uses the first: " << oled.name
              << std::endl;
  }
  if (oled.sda == 0xFF || oled.scl == 0xFF || oled.port == 0xFF) {
    std::cerr << "Config: could not find the pins of OLED " << oled.name
              << std::endl;
    return robot;
  }

  OledConfig config;
  config.name = oled.name;
  config.port = mirte.port;
  config.sda = oled.sda;
  config.scl = oled.scl;
  config.bus = oled.port; // the I2C bus is called "port" in the parser
  config.flip = oled.flip;
  // As in ROS, the default screen can also be an image: then there is no
  // script to show.
  if (is_executable(oled.default_screen_script)) {
    config.script = oled.default_screen_script;
  }
  config.interval = std::chrono::milliseconds(
      (int)(oled.default_screen_script_update_time * 1000));
  robot.oled = config;
  return robot;
}

} // namespace

std::optional<RobotConfig> read_robot_config(const std::string &config_file) {
  // No signal handlers from ROS: the daemon handles the signals itself.
  // No log files: they are not needed here.
  const char *argv[] = {"tmx_oled_tool", "--ros-args",
                        "--disable-external-lib-logs"};
  rclcpp::init(3, argv, rclcpp::InitOptions(),
               rclcpp::SignalHandlerOptions::None);
  std::optional<RobotConfig> config;
  try {
    config = parse(config_file);
  } catch (const std::exception &e) {
    // e.g. a wrong value in the yaml; ROS would not start either
    std::cerr << "Config: could not read " << config_file << ": " << e.what()
              << std::endl;
  }
  rclcpp::shutdown();
  if (config && config->oled) {
    auto &oled = *config->oled;
    std::cout << "Config: OLED " << oled.name << " on SDA=" << oled.sda
              << ", SCL=" << oled.scl << ", Bus=" << oled.bus
              << (oled.flip ? ", flipped" : "") << std::endl;
  }
  if (config && config->power) {
    std::cout << "Config: power watcher " << config->power->name << std::endl;
  }
  return config;
}
