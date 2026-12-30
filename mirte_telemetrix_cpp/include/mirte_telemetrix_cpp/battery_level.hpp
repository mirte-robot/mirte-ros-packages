#pragma once
// The battery level: the one percentage that is used everywhere (OLED, terminal,
// ROS topic, and the low battery warning and shutdown of mirte_power_check.sh).
//
// The voltage of a battery drops while the motors run and recovers after they
// stop, so the percentage of the voltage right now goes up and down. The
// battery level does not:
//   1. it uses the average voltage of about the last 5 minutes. With a shorter
//      average, every time the robot drives for a while lowers the level too
//      much, and because of 2 it stays there.
//   2. it only goes down. Only in the first 2 minutes it can still go up, as
//      the first measurements can be too low (ROS starts, more power is used).
// It starts again when the robot (re)boots, e.g. after charging.
#include <algorithm>
#include <optional>

namespace mirte_power {

// State of charge (0-1) of a 3 cell Li-ion battery, from its voltage.
float percentage_from_voltage(float voltage);

struct BatteryLevel {
  static constexpr double AVERAGE_TIME = 300;  // seconds
  static constexpr double STARTING_TIME = 120; // seconds

  std::optional<double> level;           // 0-1, empty: nothing measured yet
  std::optional<double> average_voltage; // V
  double started_at = 0;                 // time of the first measurement (s)
  double updated_at = 0;                 // time of the last measurement (s)

  void add(double voltage, double time) {
    if (!this->average_voltage) {
      this->average_voltage = voltage;
      this->started_at = time;
    } else {
      // Running average: the longer ago the last measurement, the more the new
      // one counts. As long as there are no 5 minutes of measurements yet: the
      // average of all of them.
      double period = std::min(time - this->started_at, AVERAGE_TIME);
      double weight =
          period > 0 ? std::min((time - this->updated_at) / period, 1.0) : 1.0;
      *this->average_voltage += weight * (voltage - *this->average_voltage);
    }
    this->updated_at = time;

    double now = percentage_from_voltage(*this->average_voltage);
    bool starting = time - this->started_at < STARTING_TIME;
    if (!this->level || starting || now < *this->level) {
      this->level = now;
    }
  }
};

} // namespace mirte_power
