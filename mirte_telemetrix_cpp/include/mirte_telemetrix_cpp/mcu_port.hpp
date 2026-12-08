#pragma once
// Which serial port is the MCU? Used by the ROS node and by the OLED status
// daemon (tmx_oled_tool), so both pick the same port.
#include <vector>

#include <tmx_cpp/tmx.hpp>

namespace mirte_mcu_port {

// The connected USB serial ports that tmx-cpp accepts, the most likely MCU
// first, without opening them:
// 1. MCU boards, e.g. the Raspberry Pi Pico of the MIRTE Master and the CH340
//    of the MIRTE PCB.
// 2. Generic USB-serial chips (CP2102, FTDI): other devices use them too, e.g.
//    the lidar of the MIRTE Master. Left out with only_mcu_boards, for programs
//    that use the port without first asking whether the MCU answers.
// A port set in the robot config (device.mirte.port) is used instead of this.
std::vector<tmx_cpp::TMX::serial_port> mcu_ports(bool only_mcu_boards = false);

} // namespace mirte_mcu_port
