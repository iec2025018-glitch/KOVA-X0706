// VL53L1X wiring table (change 66). Plain C++ so the host test can check it: no duplicate pin, address or topic.
// Pins 21/22 are the I2C bus. GPIO 16/17 are free on an ESP32-WROOM DevKit but taken on WROVER modules.
#pragma once
#include <stdint.h>

struct TofWire { const char *topic, *frame; uint8_t xshut, addr; bool longmode; };

static const TofWire TOF_WIRES[] = {
  {"/tof/fl_obstacle", "tof_fl_obstacle_link", 13, 0x30, true}, {"/tof/fl_cliff", "tof_fl_cliff_link", 14, 0x31, false},
  {"/tof/fr_obstacle", "tof_fr_obstacle_link", 25, 0x32, true}, {"/tof/fr_cliff", "tof_fr_cliff_link", 26, 0x33, false},
  {"/tof/bl_obstacle", "tof_bl_obstacle_link", 27, 0x34, true}, {"/tof/bl_cliff", "tof_bl_cliff_link", 32, 0x35, false},
  {"/tof/br_obstacle", "tof_br_obstacle_link", 33, 0x36, true}, {"/tof/br_cliff", "tof_br_cliff_link", 4, 0x37, false},
  // side-drop sensors on the arm ends, 65 deg down and outwards
  {"/tof/fl_side", "tof_fl_side_link", 16, 0x38, false}, {"/tof/fr_side", "tof_fr_side_link", 17, 0x39, false},
  {"/tof/bl_side", "tof_bl_side_link", 18, 0x3A, false}, {"/tof/br_side", "tof_br_side_link", 19, 0x3B, false},
};
static const int TOF_COUNT = sizeof(TOF_WIRES) / sizeof(TOF_WIRES[0]);
static const uint8_t TOF_SDA = 21, TOF_SCL = 22;
