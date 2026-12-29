#include <atomic>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <ctime>
#include <optional>
#include <mirte_telemetrix_cpp/last_words.hpp>
#include <mirte_telemetrix_cpp/mcu_port.hpp>
#include <mirte_telemetrix_cpp/oled_message.hpp>
#include <tmx_cpp/modules/SSD1306_oled.hpp>
#include <tmx_cpp/port_handover.hpp>
#include <tmx_cpp/tmx.hpp>
#include <vector>

#include "oled_config.hpp"

std::string find_port();
std::string read_file(const std::string &filename);
void write_text(std::string text, bool file_mode, std::string filename,
                tmx_cpp::TMX &tmx,
                std::shared_ptr<tmx_cpp::SSD1306_module> ssd1306);
std::pair<std::shared_ptr<tmx_cpp::TMX>,
          std::shared_ptr<tmx_cpp::SSD1306_module>>
connect_oled(const std::string &port, bool flip,
             std::function<std::string()> first_text,
             std::function<void()> stop_func);
std::string run_script(const std::string &script, const std::string &arg);
bool port_locked(const std::string &port);
std::string find_mcu_board();
int run_daemon(const std::string &fixed_port, bool flip,
               const std::string &script, std::chrono::milliseconds interval,
               std::optional<mirte_power::PowerSettings> power);

// Where to look for the display when no pins are given (with -i or -c):
// sda, scl, bus
std::vector<std::tuple<int, int, int>> i2c_ports = {
    {4, 5, 0},
    {2, 3, 1},
    {10, 11, 1},
};

int main(int argc, char **argv) {
  // read arguments

  // if arg starts with /dev/ then use that as the port
  // if arg is a filename, then read the file and use the text in the file as
  // the text to send
  if (argc < 2) {
    std::cout << "Usage: " << argv[0]
              << " <text to send> [-p <port>] [-t <time=10s>] [-f <file>]"
                 " [-i <sda>,<scl>,<bus>] [--flip] [-s <script>]"
                 " [-c <config yaml>]"
              << std::endl;
    std::cout << "-c: take the OLED settings (pins, flip, script, update time,"
                 " port) from the robot config, the same yaml as ROS uses."
                 " Options given here win over the config."
              << std::endl;
    std::cout << "If no port is specified (with -p or in the config), the "
                 "program will search for the MCU"
              << std::endl;
    return 1;
  }

  std::string port;
  std::string text;
  std::optional<int> time; // seconds
  bool file_mode = false;
  std::optional<bool> flip;
  bool pins_given = false;
  std::string script;
  std::string config_file;
  for (int i = 1; i < argc; i++) {
    std::string arg = argv[i];
    if (arg == "-p" && i + 1 < argc) {
      port = argv[i + 1];
      i++;
    } else if (arg == "-t" && i + 1 < argc) {
      // Handle time argument
      try {
        time = std::stoi(argv[i + 1]);
      } catch (const std::invalid_argument &e) {
        std::cerr << "Invalid time argument: " << argv[i + 1] << std::endl;
        return 1;
      } catch (const std::out_of_range &e) {
        std::cerr << "Time argument out of range: " << argv[i + 1] << std::endl;
        return 1;
      }
      i++;
    } else if (arg == "--flip") {
      // Rotate the display 180 degrees, as the 'flip' key in the oled yaml.
      flip = true;
    } else if (arg == "-c" && i + 1 < argc) {
      config_file = argv[i + 1];
      i++;
    } else if (arg == "-i" && i + 1 < argc) {
      // Only try these i2c pins: <sda>,<scl>,<bus>
      int sda, scl, bus;
      if (std::sscanf(argv[i + 1], "%d,%d,%d", &sda, &scl, &bus) != 3) {
        std::cerr << "Invalid i2c argument, expected <sda>,<scl>,<bus>: "
                  << argv[i + 1] << std::endl;
        return 1;
      }
      i2c_ports = {{sda, scl, bus}};
      pins_given = true;
      i++;
    } else if (arg == "-s" && i + 1 < argc) {
      // Daemon mode: show the output of this script every -t seconds, and
      // hand the port over to any other program that asks for it (e.g. ROS).
      script = argv[i + 1];
      i++;
    } else if (arg == "-f" && i + 1 < argc) {
      file_mode = true;
      text = argv[i + 1];
      i++;
    } else {
      text = arg;
    }
  }

  // The settings from the config, for what is not given on the command line.
  std::chrono::milliseconds interval = std::chrono::seconds(time.value_or(10));
  std::optional<mirte_power::PowerSettings> power;
  if (!config_file.empty()) {
    auto robot = read_robot_config(config_file);
    if (robot) {
      power = robot->power;
    }
    if (auto config = robot ? robot->oled : std::nullopt) {
      if (port.empty()) {
        port = config->port;
      }
      if (!pins_given) {
        i2c_ports = {{config->sda, config->scl, config->bus}};
      }
      if (!flip) {
        flip = config->flip;
      }
      if (script.empty()) {
        script = config->script;
      }
      if (!time) {
        interval = config->interval;
      }
    } else {
      std::cerr << "Using the default settings instead of the config"
                << std::endl;
    }
  }

  if (!script.empty()) {
    // Without a port, the daemon looks for the MCU itself (and again when it
    // is gone, e.g. a USB Pico that got a new port after a reset).
    return run_daemon(port, flip.value_or(false), script, interval, power);
  }

  if (port.empty()) {
    std::cout << "No port specified, searching for available ports"
              << std::endl;
    port = find_port();
    if (port.empty()) {
      std::cout << "No available ports found" << std::endl;
      return 1;
    }
  } else {
    std::cout << "Using specified port: " << port << std::endl;
  }
  auto first_text = file_mode ? read_file(text) : text;
  auto [tmx, ssd1306] =
      connect_oled(port, flip.value_or(false), [&]() { return first_text; },
                   []() {});
  if (!ssd1306) {
    return 1;
  }

  bool first = true; // the first text is already shown while finding the display
  do {
    if (!first) {
      write_text(text, file_mode, text, *tmx, ssd1306);
    }
    first = false;

    //   sleep 10s
    if (time.value_or(10) < 0) {
      // sleep forever
      while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(100));
      }
    }
    std::this_thread::sleep_for(std::chrono::seconds(time.value_or(10)));
  } while (file_mode); // if file_mode, then keep updating screen
}

// Connect to the MCU and find the display. Returns no display on failure.
std::pair<std::shared_ptr<tmx_cpp::TMX>,
          std::shared_ptr<tmx_cpp::SSD1306_module>>
connect_oled(const std::string &port, bool flip,
             std::function<std::string()> first_text,
             std::function<void()> stop_func) {
  std::shared_ptr<tmx_cpp::TMX> tmx;
  try {
    tmx = std::make_shared<tmx_cpp::TMX>(stop_func, port);
  } catch (const std::exception &e) {
    // e.g. the port is locked, because another program uses it
    std::cout << "Could not open " << port << ": " << e.what() << std::endl;
    return {nullptr, nullptr};
  }
  std::cout << "Using port: " << port << std::endl;

  tmx->sendMessage(tmx_cpp::MESSAGE_TYPE::GET_PICO_UNIQUE_ID, {});
  tmx->setScanDelay(1000 / 10);
  auto text = first_text();
  std::shared_ptr<tmx_cpp::SSD1306_module> ssd1306;
  for (const auto &[sda, scl, bus] : i2c_ports) {
    std::cout << "Trying I2C pins: SDA=" << sda << ", SCL=" << scl
              << ", Bus=" << bus << std::endl;
    tmx->setI2CPins(sda, scl, bus, true);
    auto ssd1306_test =
        std::make_shared<tmx_cpp::SSD1306_module>(bus, 0x3C, 128, 64, flip);
    tmx->module_sys->add_mod(ssd1306_test);
    // Check for the display by sending the first text, so the screen goes
    // straight from what it showed to the new text (an empty test text would
    // blank it). Wait a bit first: a long text right after creating the module
    // gets lost, as the MCU is still busy setting up the display and its
    // serial input buffer is small.
    std::this_thread::sleep_for(300ms);
    if (ssd1306_test->send_text(text, 1000ms)) {
      std::cout << "Connected to SSD1306 on SDA=" << sda << ", SCL=" << scl
                << ", Bus=" << bus << std::endl;
      ssd1306 = ssd1306_test;
      break;
    } else {
      std::cout << "Failed to connect to SSD1306 on SDA=" << sda
                << ", SCL=" << scl << ", Bus=" << bus << std::endl;
    }
  }
  if (!ssd1306) {
    std::cout << "Failed to connect to SSD1306 on any I2C pins" << std::endl;
  }
  return {tmx, ssd1306};
}

// Daemon mode ----------------------------------------------------------------
// Shows the output of a status script while no other program uses the MCU.
// States: waiting for the port -> showing status -> (asked to hand over, or
// connection lost) -> waiting for the port again.
std::atomic<bool> handover_requested = false; // SIGUSR1: another program asks
std::atomic<bool> stop_requested = false;     // SIGTERM/SIGINT: stop daemon
std::atomic<bool> connecting = false;

// Log line starting with the seconds since boot, to compare with the boot.
std::ostream &log() {
  timespec ts;
  clock_gettime(CLOCK_BOOTTIME, &ts);
  char time[32];
  std::snprintf(time, sizeof(time), "[%.1f] ", ts.tv_sec + ts.tv_nsec / 1e9);
  return std::cout << time;
}

int run_daemon(const std::string &fixed_port, bool flip,
               const std::string &script, std::chrono::milliseconds interval,
               std::optional<mirte_power::PowerSettings> power) {
  std::signal(SIGUSR1, [](int) { handover_requested = true; });
  std::signal(SIGTERM, [](int) { stop_requested = true; });
  std::signal(SIGINT, [](int) { stop_requested = true; });
  if (interval < 100ms) {
    interval = 100ms;
  }
  log() << "Daemon started for "
        << (fixed_port.empty() ? "the MCU found by its USB id" : fixed_port)
        << ", update every " << interval.count() << " ms" << std::endl;
  std::string port = fixed_port;

  // tmx-cpp can hang while connecting when the MCU does not answer well. Then
  // stop, systemd (Restart=always) starts the daemon again.
  std::thread([]() {
    auto connect_time = 0;
    while (true) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      connect_time = connecting ? connect_time + 1 : 0;
      if (connect_time > 20) {
        log() << "Connecting takes too long, stopping" << std::endl;
        std::_Exit(1);
      }
    }
  }).detach();

  // Your own message on the OLED (see oled_message.hpp)
  mirte_oled_message::Watcher message_watcher;
  // sleep, but wake up early when a signal arrives
  // (and when showing status: when the robot starts shutting down, and when
  // your own message changes)
  auto wait = [&](std::chrono::milliseconds time, bool wake_on_shutdown = false,
                  bool wake_on_message = false) {
    auto end = std::chrono::steady_clock::now() + time;
    while (!stop_requested && !handover_requested &&
           !(wake_on_shutdown && mirte_last_words::shutting_down()) &&
           !(wake_on_message && message_watcher.changed()) &&
           std::chrono::steady_clock::now() < end) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  };

  bool was_locked = false;
  bool waiting_for_mcu = false;
  while (!stop_requested) {
    // 0. Finding the MCU (when no port was given): only MCU boards, as the
    // daemon talks to the port without asking first whether it is the MCU.
    if (fixed_port.empty() && (port.empty() || !std::filesystem::exists(port))) {
      port = find_mcu_board();
      if (port.empty()) {
        if (!waiting_for_mcu) {
          log() << "Waiting for the MCU" << std::endl;
          waiting_for_mcu = true;
        }
        wait(std::chrono::seconds(2));
        continue;
      }
      log() << "MCU on " << port << std::endl;
      waiting_for_mcu = false;
    }
    auto handover_file = tmx_cpp::handover_file(port);

    // 1. Waiting for the port, as long as another program has it.
    if (port_locked(port)) {
      was_locked = true;
      wait(std::chrono::seconds(2));
      continue;
    }
    if (was_locked) {
      // The other program closed the port, which resets the MCU.
      was_locked = false;
      wait(std::chrono::seconds(3));
      continue;
    }
    if (mirte_last_words::shutting_down()) {
      // The robot shuts down or reboots: the program that had the port (ROS)
      // already left the last words.
      wait(std::chrono::seconds(2));
      continue;
    }
    // Already tell other programs that they can ask for the port, as
    // connecting takes a few seconds.
    handover_requested = false;
    std::ofstream(handover_file) << getpid() << std::endl;
    std::atomic<bool> connection_lost = false;
    auto counter = 0;
    log() << "Connecting" << std::endl;
    connecting = true;
    // Run the script for the first text while connecting, which takes a few
    // seconds (tmx-cpp asks the MCU for its features).
    auto first_text = std::async(std::launch::async, run_script, script,
                                 std::to_string(counter++));
    auto [tmx, ssd1306] = connect_oled(
        port, flip, [&first_text]() { return first_text.get(); },
        [&connection_lost]() { connection_lost = true; });
    connecting = false;
    if (!ssd1306) {
      log() << "Connecting failed" << std::endl;
      tmx.reset(); // close the port (if it was opened)
      std::filesystem::remove(handover_file);
      port = fixed_port; // look for the MCU again (if no port was given)
      wait(std::chrono::seconds(5));
      continue;
    }

    // 2. Showing status, and watching the power (battery and shutdown button,
    // if the robot has them), as ROS does when it has the MCU.
    log() << "Showing status, handover file: " << handover_file << std::endl;
    mirte_last_words::remember_mcu_port(port); // for the final stage
    std::unique_ptr<mirte_power::PowerWatcher> power_watcher;
    if (power) {
      power_watcher = std::make_unique<mirte_power::PowerWatcher>(
          *power, tmx, tmx->sensors_sys, tmx->module_sys);
    }
    bool shutdown_handled = false;   // looked for the last words once
    bool showing_last_words = false; // and found some: show nothing else
    while (!stop_requested && !handover_requested && !connection_lost) {
      wait(interval, !shutdown_handled, true);
      if (stop_requested || handover_requested || connection_lost) {
        break;
      }
      if (!shutdown_handled && mirte_last_words::shutting_down()) {
        // The robot starts shutting down: show the last words, and nothing
        // else from now on.
        shutdown_handled = true;
        auto words = mirte_last_words::parse(run_script(script, "last-words"));
        if (mirte_last_words::show_now(words, ssd1306)) {
          showing_last_words = true;
          log() << "Showing the last words" << std::endl;
        }
      }
      if (!showing_last_words) {
        ssd1306->send_text(run_script(script, std::to_string(counter++)),
                           500ms);
      }
    }

    // 3. Release the port, then the other program can open it. When the
    // daemon stops (e.g. the robot shuts down), first tell the MCU what to
    // show once we are gone.
    if (stop_requested && !connection_lost) {
      auto words = mirte_last_words::parse(run_script(script, "last-words"));
      if (mirte_last_words::send(words, ssd1306)) {
        log() << "Left the last words" << std::endl;
      }
    }
    if (power_watcher) {
      power_watcher->stop();
    }
    tmx->stop();
    power_watcher.reset(); // only now: tmx-cpp calls it until it stops
    tmx.reset();
    std::filesystem::remove(handover_file);
    if (connection_lost) {
      log() << "Connection lost" << std::endl;
    }
    if (handover_requested) {
      log() << "Port handed over" << std::endl;
      handover_requested = false;
      // Give the other program time to connect, before trying again. Its
      // first try often fails, as closing the port resets the MCU (TODO: find
      // out why), so leave time for a second try.
      wait(std::chrono::seconds(30));
    }
  }
  if (!port.empty()) {
    std::filesystem::remove(tmx_cpp::handover_file(port));
  }
  log() << "Daemon stopped" << std::endl;
  return 0;
}

// True if a program holds the lock on the port. Checked in /proc/locks, so
// without opening the port, as opening it resets some boards (Arduino).
bool port_locked(const std::string &port) {
  struct stat st;
  if (stat(port.c_str(), &st) != 0) {
    return false;
  }
  // /proc/locks lines look like: "1: FLOCK ADVISORY WRITE 1234 00:05:567 0 EOF"
  char id[64];
  std::snprintf(id, sizeof(id), " %02x:%02x:%lu ", major(st.st_dev),
                minor(st.st_dev), (unsigned long)st.st_ino);
  std::ifstream locks("/proc/locks");
  std::string line;
  while (std::getline(locks, line)) {
    if (line.find(id) != std::string::npos) {
      return true;
    }
  }
  return false;
}

// Run the status script and return what it prints. The argument is a counter,
// so the script can show multiple pages, or "last-words".
std::string run_script(const std::string &script, const std::string &arg) {
  auto cmd = script + " " + arg;
  std::string out;
  if (auto pipe = popen(cmd.c_str(), "r")) {
    char buf[256];
    while (fgets(buf, sizeof(buf), pipe)) {
      out += buf;
    }
    pclose(pipe);
  } else {
    out = "Could not run\n" + script;
  }
  return out;
}

// The first port that answers as the MCU, as in the ROS node.
std::string find_port() {
  for (const auto &port : mirte_mcu_port::mcu_ports()) {
    if (tmx_cpp::TMX::check_port(port.port_name)) {
      return port.port_name;
    }
  }
  return "";
}

// The most likely MCU board, without opening its port (see mcu_port.hpp).
std::string find_mcu_board() {
  auto ports = mirte_mcu_port::mcu_ports(true);
  return ports.empty() ? "" : ports.front().port_name;
}

void write_text(std::string text, bool file_mode, std::string filename,
                tmx_cpp::TMX &tmx,
                std::shared_ptr<tmx_cpp::SSD1306_module> ssd1306) {
  if (file_mode) {
    text = read_file(filename);
  }
  std::cout << "Text to send: " << text << std::endl;
  ssd1306->send_text(text, 500ms);
}

std::string read_file(const std::string &filename) {
  std::ifstream file(filename);
  if (!file.is_open()) {
    std::cerr << "Could not open file: " << filename << std::endl;
    return "";
  }
  std::string content((std::istreambuf_iterator<char>(file)),
                      std::istreambuf_iterator<char>());
  file.close();
  return content;
}