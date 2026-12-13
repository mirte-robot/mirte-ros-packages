#pragma once
// "Last words" of the OLED: what the MCU shows once the computer is gone. The
// default screen script decides them when it is run with "last-words"; this is
// used by both the ROS OLED module and the OLED status daemon (tmx_oled_tool).
//
// Script output, for example:
//   @logo
//   Shutting down...        <- shown when the program stops
//   @final
//   @logo
//   You can switch off      <- shown when the computer is completely down
//   the robot now
// "@logo" shows the MIRTE logo, with the text below it. No output: nothing.
//
// At the start of a shutdown or reboot, mirte_shutdown.sh creates
// SHUTTING_DOWN_FILE. The program that uses the MCU (ROS or the OLED status
// daemon) checks for it, then shows the last words right away and draws
// nothing else after that.
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#include <tmx_cpp/modules/SSD1306_oled.hpp>

namespace mirte_last_words {

struct Stage {
  bool logo = false;
  std::string text;
  bool empty() const { return !logo && text.empty(); }
};

struct LastWords {
  Stage now;
  Stage final;
  bool has_final = false;
  bool empty() const { return now.empty() && !has_final; }
};

inline LastWords parse(const std::string &output) {
  LastWords words;
  Stage *stage = &words.now;
  std::istringstream lines(output);
  std::string line;
  while (std::getline(lines, line)) {
    if (line == "@logo") {
      stage->logo = true;
    } else if (line == "@final") {
      words.has_final = true;
      stage = &words.final;
    } else {
      stage->text += (stage->text.empty() ? "" : "\n") + line;
    }
  }
  return words;
}

// Send the last words to the MCU. Returns false if there were none.
inline bool send(const LastWords &words,
                 const std::shared_ptr<tmx_cpp::SSD1306_module> &oled) {
  if (words.empty()) {
    return false;
  }
  oled->set_last_words(words.now.logo, words.now.text);
  if (words.has_final) {
    oled->set_final_words(words.final.logo, words.final.text);
  }
  return true;
}

// Send the last words and show them right away (the MCU keeps running).
// Returns false if there were none.
inline bool show_now(const LastWords &words,
                     const std::shared_ptr<tmx_cpp::SSD1306_module> &oled) {
  if (!send(words, oled)) {
    return false;
  }
  oled->show_last_words();
  return true;
}

// Created by mirte_shutdown.sh at the start of a shutdown or reboot. /run is
// emptied at every boot, so it is never left over from an earlier shutdown.
inline const char *const SHUTTING_DOWN_FILE = "/run/mirte/shutting_down";

// True when the robot starts shutting down: show the last words now.
inline bool shutting_down() {
  std::error_code ec; // no exception when /run/mirte is not there
  return std::filesystem::exists(SHUTTING_DOWN_FILE, ec);
}

// The serial port of the MCU, written by the program that connects to it.
// When the computer is completely down, mirte_oled.shutdown (in
// mirte-install-scripts) tells only this port to show the final stage.
inline const char *const MCU_PORT_FILE = "/run/mirte/mcu_port";

inline void remember_mcu_port(const std::string &port) {
  std::error_code ec;
  auto device = std::filesystem::canonical(port, ec); // e.g. /dev/ttyUSB0
  std::ofstream(MCU_PORT_FILE) << (ec ? port : device.string()) << std::endl;
}

} // namespace mirte_last_words
