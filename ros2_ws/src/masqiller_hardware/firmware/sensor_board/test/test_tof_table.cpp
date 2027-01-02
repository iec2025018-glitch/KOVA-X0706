// g++ -std=c++17 -Wall -o /tmp/t test_tof_table.cpp && /tmp/t
#include <cassert>
#include <cstdio>
#include <cstring>
#include <set>
#include <string>
#include "../tof_table.h"

int main() {
  std::set<int> pins = {TOF_SDA, TOF_SCL}, addr;
  std::set<std::string> topics;
  for (const auto &w : TOF_WIRES) {
    assert(pins.insert(w.xshut).second);                          // no shared XSHUT, none on the bus
    assert(w.xshut < 34 && !(w.xshut >= 6 && w.xshut <= 11));     // output capable, not the flash pins
    assert(w.xshut != 0 && w.xshut != 2 && w.xshut != 12 && w.xshut != 15);   // strapping pins
    assert(addr.insert(w.addr).second && w.addr != 0x29 && w.addr < 0x78);
    assert(topics.insert(w.topic).second);
    std::string t = w.topic + 5;                                  // "/tof/x" -> frame tof_x_link
    assert("tof_" + t + "_link" == w.frame);
  }
  assert(TOF_COUNT == 12);
  printf("PASS %d sensors\n", TOF_COUNT);
}
