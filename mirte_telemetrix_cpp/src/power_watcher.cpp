#include <mirte_telemetrix_cpp/power_watcher.hpp>

#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <unistd.h>
#include <utility>
#include <vector>

#include <mirte_telemetrix_cpp/last_words.hpp> // SHUTTING_DOWN_FILE
#include <mirte_telemetrix_cpp/parsers/modules/ina226_data.hpp>

using namespace std::placeholders;

namespace mirte_power {

namespace {

// Seconds since boot, the same clock as /proc/uptime
double uptime() {
  timespec ts;
  clock_gettime(CLOCK_BOOTTIME, &ts);
  return ts.tv_sec + ts.tv_nsec / 1e9;
}

std::string seconds_text(std::optional<double> seconds) {
  if (!seconds) {
    return "";
  }
  std::ostringstream text;
  text.setf(std::ios::fixed);
  text.precision(1);
  text << *seconds;
  return text.str();
}

const uint8_t NO_PIN = 0xFF;

// The number of presses in MIRTE_BUTTON_PRESSES: mirte_power_check.sh runs the
// button script when the button is pressed 3 times quickly.
const size_t PRESSES_KEPT = 3;

} // namespace

PowerSettings settings_from_config(const INA226Data &data) {
  PowerSettings settings;
  settings.name = data.name;
  settings.i2c_port = data.port;
  settings.addr = data.addr;
  settings.sda = data.sda;
  settings.scl = data.scl;
  settings.has_relay =
      !data.disable_shutdown_relay && data.shutdown_relay_pin != NO_PIN;
  settings.relay_pin = data.shutdown_relay_pin;
  settings.relay_off_value = data.shutdown_relay_off_value;
  settings.turn_off_time = (uint8_t)data.turn_off_time;
  settings.has_button = data.shutdown_switch_in_pin != NO_PIN;
  settings.button_pin = data.shutdown_switch_in_pin;
  settings.button_pressed_value = data.shutdown_switch_off_value;
  settings.button_time = data.shutdown_switch_time_sec;
  settings.low_time = data.power_low_time;
  settings.shutdown_percentage = data.shutdown_percentage;
  settings.warning_percentage = data.warning_percentage;
  return settings;
}

float percentage_from_voltage(float voltage) {
  // TODO: put this curve (and the number of cells) in the robot config
  const auto CELL_COUNT = 3;
  voltage = voltage / CELL_COUNT;
  std::vector<std::pair<float, float>> soc_levels{
      // single cell voltages vs percentage
      {0, 0},       {3.27, 0.00}, {3.61, 0.05}, {3.69, 0.10}, {3.71, 0.15},
      {3.73, 0.20}, {3.75, 0.25}, {3.77, 0.30}, {3.79, 0.35}, {3.80, 0.40},
      {3.82, 0.45}, {3.84, 0.50}, {3.85, 0.55}, {3.87, 0.60}, {3.91, 0.65},
      {3.95, 0.70}, {3.98, 0.75}, {4.02, 0.80}, {4.08, 0.85}, {4.11, 0.90},
      {4.15, 0.95}, {4.20, 1.00}, {10, 1.00}};
  for (size_t i = 1; i < soc_levels.size(); i++) {
    // the first voltage level that is higher than the voltage: the
    // percentage of the level below it
    if (voltage < soc_levels[i].first) {
      return soc_levels[i - 1].second;
    }
  }
  return 1.00;
}

PowerWatcher::PowerWatcher(PowerSettings settings,
                           std::shared_ptr<tmx_cpp::TMX> tmx,
                           std::shared_ptr<tmx_cpp::Sensors> sensors,
                           std::shared_ptr<tmx_cpp::Modules> modules)
    : settings(std::move(settings)), tmx(tmx) {
  auto &s = this->settings;
  this->restore_last_measurement();
  // The callbacks run in a thread of tmx-cpp: the MCU connection has to stop
  // before this object is gone.
  tmx->setI2CPins(s.sda, s.scl, s.i2c_port);
  this->ina226 = std::make_shared<tmx_cpp::INA226_module>(
      s.i2c_port, s.addr, std::bind(&PowerWatcher::measured, this, _1, _2));
  sensors->add_sens(this->ina226);

  if (s.has_relay) {
    this->relay = std::make_shared<tmx_cpp::Shutdown_relay_module>(
        s.relay_pin, s.turn_off_time, s.relay_off_value);
    modules->add_mod(this->relay);
  }
  if (s.has_button) {
    tmx->setPinMode(s.button_pin, tmx_cpp::TMX::PIN_MODES::DIGITAL_INPUT);
    tmx->add_digital_callback(
        s.button_pin, std::bind(&PowerWatcher::button_changed, this, _1, _2));
  }
  this->thread = std::thread(&PowerWatcher::run, this);
}

PowerWatcher::~PowerWatcher() { this->stop(); }

void PowerWatcher::stop() {
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    if (this->stopping) {
      return;
    }
    this->stopping = true;
  }
  this->wake.notify_all();
  if (this->thread.joinable()) {
    this->thread.join();
  }
}

// ROS and the OLED status daemon take over the power watcher from each other.
// Start with the last measurement of the other one (with its own time), so the
// battery does not disappear from POWER_FILE until the first new measurement.
void PowerWatcher::restore_last_measurement() {
  std::ifstream file(POWER_FILE);
  std::optional<double> voltage, current, updated, level, average, started;
  std::string line;
  while (std::getline(file, line)) {
    auto split = line.find('=');
    if (split == std::string::npos) {
      continue;
    }
    auto key = line.substr(0, split);
    std::istringstream text(line.substr(split + 1));
    double value;
    if (!(text >> value)) {
      continue; // empty or not a number
    }
    if (key == "POWER_SUPPLY_VOLTAGE_NOW") {
      voltage = value / 1e6;
    } else if (key == "POWER_SUPPLY_CURRENT_NOW") {
      current = value / 1e6;
    } else if (key == "MIRTE_BATTERY_LEVEL") {
      level = value / 100;
    } else if (key == "MIRTE_BATTERY_AVERAGE") {
      average = value;
    } else if (key == "MIRTE_BATTERY_STARTED") {
      started = value;
    } else if (key == "MIRTE_UPDATED") {
      updated = value;
    }
  }
  if (voltage && current && updated) {
    this->voltage_ = *voltage;
    this->current_ = *current;
    this->measured_at = updated;
    if (level && average && started) {
      this->battery = {level, average, *started, *updated};
    }
  }
}

float PowerWatcher::level() {
  std::lock_guard<std::mutex> lock(this->mutex);
  return this->battery.level.value_or(0);
}

void PowerWatcher::measured(float voltage, float current) {
  // The first reports after connecting can be 0 V (the INA226 has not measured
  // yet). The battery that powers the computer is never that low: not a
  // measurement.
  if (voltage < 1.0) {
    return;
  }
  this->voltage_ = voltage;
  this->current_ = current;
  std::lock_guard<std::mutex> lock(this->mutex);
  this->measured_at = uptime();
  this->battery.add(voltage, *this->measured_at);
}

void PowerWatcher::button_changed(uint8_t, uint8_t value) {
  bool pressed = (value != 0) == this->settings.button_pressed_value;
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    if (!pressed) {
      // Only count a press after the button was released once: a switch that
      // is already in the "off" position at startup must not shut down.
      this->button_released_once = true;
      this->pressed_since.reset();
    } else if (this->button_released_once && !this->pressed_since) {
      this->pressed_since = uptime();
      // Keep the last presses, for "pressed 3 times" (mirte_power_check.sh)
      this->presses.push_back(*this->pressed_since);
      while (this->presses.size() > PRESSES_KEPT) {
        this->presses.pop_front();
      }
    }
    this->changed = true;
  }
  this->wake.notify_all(); // write the file right away
}

void PowerWatcher::run() {
  std::unique_lock<std::mutex> lock(this->mutex);
  while (!this->stopping) {
    this->wake.wait_for(lock, std::chrono::seconds(1),
                        [this] { return this->changed || this->stopping; });
    if (this->stopping) {
      break;
    }
    this->changed = false;
    lock.unlock();
    this->arm_relay_at_poweroff();
    this->write_file();
    lock.lock();
  }
  // A press that we can no longer follow must not count.
  this->pressed_since.reset();
  lock.unlock();
  // Stopped at the start of a poweroff (e.g. the OLED status daemon by
  // systemd): still start the countdown of the relay.
  this->arm_relay_at_poweroff();
  this->write_file();
}

// At the start of a shutdown, mirte_shutdown.sh writes "poweroff" or "reboot"
// in SHUTTING_DOWN_FILE. At a poweroff, start the countdown of the relay: the
// MCU switches the power off once the computer is down (no USB power any more),
// or after turn_off_time.
void PowerWatcher::arm_relay_at_poweroff() {
  if (!this->relay || this->relay_armed) {
    return;
  }
  std::ifstream file(mirte_last_words::SHUTTING_DOWN_FILE);
  std::string kind;
  if (!(file >> kind) || kind != "poweroff") {
    return;
  }
  this->relay_armed = true;
  std::cout << "Power watcher: shutting down, the MCU switches the power off "
               "when the computer is down"
            << std::endl;
  this->relay->send_shutdown_signal(true);
}

void PowerWatcher::write_file() {
  std::optional<double> measured_at, pressed_since;
  std::string presses;
  BatteryLevel battery;
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    measured_at = this->measured_at;
    battery = this->battery;
    pressed_since = this->pressed_since;
    for (double press : this->presses) {
      presses += (presses.empty() ? "" : ",") + seconds_text(press);
    }
  }
  std::ostringstream text;
  text << "POWER_SUPPLY_NAME=" << this->settings.name << "\n";
  if (measured_at) {
    text << "POWER_SUPPLY_VOLTAGE_NOW=" << std::lround(voltage_ * 1e6) << "\n"
         << "POWER_SUPPLY_CURRENT_NOW=" << std::lround(current_ * 1e6) << "\n"
         << "POWER_SUPPLY_CAPACITY="
         << std::lround(percentage_from_voltage(voltage_) * 100) << "\n";
  }
  if (battery.level) {
    text << "MIRTE_BATTERY_LEVEL=" << std::lround(*battery.level * 100) << "\n"
         << "MIRTE_BATTERY_AVERAGE=" << *battery.average_voltage << "\n"
         << "MIRTE_BATTERY_STARTED=" << seconds_text(battery.started_at)
         << "\n";
  }
  text << "MIRTE_UPDATED=" << seconds_text(measured_at) << "\n"
       << "MIRTE_BUTTON_PRESSED_SINCE=" << seconds_text(pressed_since) << "\n"
       << "MIRTE_BUTTON_PRESSES=" << presses << "\n"
       << "MIRTE_BUTTON_TIME=" << this->settings.button_time << "\n"
       << "MIRTE_LOW_TIME=" << this->settings.low_time << "\n"
       << "MIRTE_SHUTDOWN_PERCENTAGE=" << this->settings.shutdown_percentage
       << "\n"
       << "MIRTE_WARNING_PERCENTAGE=" << this->settings.warning_percentage
       << "\n";

  // Write a new file and rename it: readers never see half a file.
  std::string temporary =
      std::string(POWER_FILE) + ".new." + std::to_string(getpid());
  {
    std::ofstream file(temporary);
    file << text.str();
    if (!file) {
      return; // e.g. no /run/mirte (not a MIRTE computer)
    }
  }
  std::error_code ec;
  std::filesystem::rename(temporary, POWER_FILE, ec);
  if (ec) {
    std::filesystem::remove(temporary, ec);
  }
}

} // namespace mirte_power
