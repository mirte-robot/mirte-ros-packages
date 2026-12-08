#include <boost/algorithm/string.hpp>

#include <mirte_telemetrix_cpp/ina226_parameters.hpp>
#include <mirte_telemetrix_cpp/parsers/modules/ina226_data.hpp>

INA226Data::INA226Data(std::shared_ptr<Parser> parser,
                       std::shared_ptr<Mirte_Board> board, std::string name,
                       std::map<std::string, rclcpp::ParameterValue> parameters,
                       std::set<std::string> &unused_keys)
    : I2CModuleData(parser, board, name, parameters, unused_keys,
                    get_module_type()) {
  auto logger =
      parser->logger.get_child(get_device_class()).get_child(this->name);

  // Set default for address
  if ((!parameters.count("addr")) && this->addr == 0xFF) {
    this->addr = 0x40;
  }

  if (unused_keys.erase("max_current")) {
    this->max_current = get_float(parameters["max_current"]);
  }

  if (unused_keys.erase("max_voltage")) {
    this->max_voltage = get_float(parameters["max_voltage"]);
  }

  if (unused_keys.erase("min_voltage")) {
    this->min_voltage = get_float(parameters["min_voltage"]);
  }

  if (unused_keys.erase("power_low_time")) {
    this->power_low_time = get_float(parameters["power_low_time"]);
  }

  if (unused_keys.erase("percentage_led_pin")) {
#ifdef WITH_GPIO
    this->use_percentage_led = true;
    this->percentage_led_pin =
        std::make_shared<GPIOPin>(get_string(parameters["percentage_led_pin"]),
                                  "mirte-telemetrix-battery-indicator-led");
#else
    RCLCPP_ERROR(logger, "Percentage LED is only supported on the Mirte Master "
                         "(install libgpio-dev and recompile to "
                         "enable)");
#endif
  }

  if (unused_keys.erase("turn_off_time")) {
    this->turn_off_time = parameters["turn_off_time"].get<float>();
  }

  if (unused_keys.erase("shutdown_relay_pin")) {
    this->shutdown_relay_pin =
        board->resolvePin(get_string(parameters["shutdown_relay_pin"]));
  }

  if (unused_keys.erase("shutdown_switch_in_pin")) {
    if (get_string(parameters["shutdown_switch_in_pin"]) != "NONE") {
      this->shutdown_switch_in_pin =
          board->resolvePin(get_string(parameters["shutdown_switch_in_pin"]));
    } else {
      this->shutdown_switch_in_pin = 0xFF; // invalid pin, will not be used
    }
  }
  if (unused_keys.erase("shutdown_switch_off_value")) {
    this->shutdown_switch_off_value =
        parameters["shutdown_switch_off_value"].get<bool>();
  }

  if (unused_keys.erase("shutdown_switch_off_time")) {
    this->shutdown_switch_time_sec =
        parameters["shutdown_switch_off_time"].get<double>();
  }

  if (unused_keys.erase("shutdown_percentage")) {
    this->shutdown_percentage = get_float(parameters["shutdown_percentage"]);
  }

  if (unused_keys.erase("warning_percentage")) {
    this->warning_percentage = get_float(parameters["warning_percentage"]);
  }

  if (unused_keys.erase("disable_shutdown_relay")) {
    this->disable_shutdown_relay =
        parameters["disable_shutdown_relay"].get<bool>();
  }
  if (unused_keys.erase("shutdown_relay_off_value")) {
    this->shutdown_relay_off_value =
        parameters["shutdown_relay_off_value"].get<bool>();
  }

  this->duration = DeviceDuration(1000.0 / 1.0); // 1Hz default
}

std::vector<INA226Data>
INA226Data::parse_all(std::shared_ptr<Parser> parser,
                      std::shared_ptr<Mirte_Board> board) {
  auto found_modules =
      parser->update_params_list_type("modules", "ina_module_names", "ina226");
  parser->fix_param_type_str_modules(
      "modules", found_modules,
      {"pins.sda", "pins.scl", "percentage_led_pin", "shutdown_relay_pin",
       "shutdown_switch_in_pin"});
  parser->fix_param_type_num_modules(
      "modules", found_modules,
      {"min_voltage", "max_voltage", "max_current", "turn_off_time",
       "power_low_time", "shutdown_switch_time_sec", "shutdown_switch_off_time",
       "shutdown_percentage", "warning_percentage"});
  auto param_listener =
      std::make_shared<mirte_telemetrix_cpp_ina226::ParamListener>(parser->nh);
  auto params = param_listener->get_params();
  std::vector<INA226Data> datas;
  for (const auto &[name, map_ina] : params.modules.ina_module_names_map) {
    if (boost::algorithm::to_lower_copy(map_ina.type) != "ina226") {
      continue;
    }
    std::map<std::string, rclcpp::ParameterValue> parameters;
    parameters["type"] = rclcpp::ParameterValue(map_ina.type);
    parameters["connector"] = rclcpp::ParameterValue(map_ina.connector);
    parameters["pins.sda"] = rclcpp::ParameterValue(map_ina.pins.sda);
    parameters["pins.scl"] = rclcpp::ParameterValue(map_ina.pins.scl);
    parameters["addr"] = rclcpp::ParameterValue(map_ina.addr);
    parameters["min_voltage"] = rclcpp::ParameterValue(map_ina.min_voltage);
    parameters["power_low_time"] =
        rclcpp::ParameterValue(map_ina.power_low_time);
    parameters["shutdown_percentage"] =
        rclcpp::ParameterValue(map_ina.shutdown_percentage);
    parameters["warning_percentage"] =
        rclcpp::ParameterValue(map_ina.warning_percentage);
    parameters["use_percentage_led"] =
        rclcpp::ParameterValue(map_ina.use_percentage_led);
    parameters["percentage_led_pin"] =
        rclcpp::ParameterValue(map_ina.percentage_led_pin);
    parameters["shutdown_relay_pin"] =
        rclcpp::ParameterValue(map_ina.shutdown_relay_pin);
    parameters["shutdown_switch_in_pin"] =
        rclcpp::ParameterValue(map_ina.shutdown_switch_in_pin);
    parameters["shutdown_switch_off_value"] =
        rclcpp::ParameterValue(map_ina.shutdown_switch_off_value);
    parameters["shutdown_switch_off_time"] =
        rclcpp::ParameterValue(map_ina.shutdown_switch_off_time);
    parameters["disable_shutdown_relay"] =
        rclcpp::ParameterValue(map_ina.disable_shutdown_relay);
    parameters["shutdown_relay_off_value"] =
        rclcpp::ParameterValue(map_ina.shutdown_relay_off_value);
    parameters["turn_off_time"] = rclcpp::ParameterValue(map_ina.turn_off_time);
    std::set<std::string> unused_keys = get_keys(parameters);
    datas.emplace_back(parser, board, name, parameters, unused_keys);
  }
  return datas;
}

bool INA226Data::check() {
  std::cout << "power low time ok: " << (power_low_time > 0) << std::endl;
  return power_low_time > 0 && I2CModuleData::check(get_module_type());
}
