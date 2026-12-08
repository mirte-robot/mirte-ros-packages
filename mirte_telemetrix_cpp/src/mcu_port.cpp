#include <mirte_telemetrix_cpp/mcu_port.hpp>

#include <algorithm>
#include <utility>

namespace mirte_mcu_port {

namespace {

// USB vendor and product ids of generic USB-serial chips.
const std::vector<std::pair<unsigned, unsigned>> generic_chips = {
    {0x10c4, 0xea60}, // CP2102, e.g. on the lidar of the MIRTE Master
    {0x0403, 0x6001}, // FTDI FT232R
    {0x0403, 0x6015}, // FTDI FT231X
};

bool is_generic_chip(const tmx_cpp::TMX::serial_port &port) {
  // Note: in tmx-cpp, "pid" holds the vendor id and "vid" the product id.
  return std::find(generic_chips.begin(), generic_chips.end(),
                   std::make_pair(port.pid, port.vid)) != generic_chips.end();
}

} // namespace

std::vector<tmx_cpp::TMX::serial_port> mcu_ports(bool only_mcu_boards) {
  std::vector<tmx_cpp::TMX::serial_port> ports;
  for (const auto &port : tmx_cpp::TMX::get_available_ports()) {
    if (!tmx_cpp::TMX::is_accepted_port(port)) {
      continue;
    }
    if (only_mcu_boards && is_generic_chip(port)) {
      continue;
    }
    ports.push_back(port);
  }
  // MCU boards first; within each group by name (e.g. /dev/ttyACM0 before
  // /dev/ttyACM1), so the choice is the same every time.
  std::sort(ports.begin(), ports.end(), [](const auto &a, const auto &b) {
    if (is_generic_chip(a) != is_generic_chip(b)) {
      return !is_generic_chip(a);
    }
    return a.port_name < b.port_name;
  });
  return ports;
}

} // namespace mirte_mcu_port
