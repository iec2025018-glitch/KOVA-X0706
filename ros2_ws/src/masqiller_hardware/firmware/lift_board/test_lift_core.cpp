// Host test: g++ -std=c++17 -Wall -Wextra test_lift_core.cpp -o /tmp/t && /tmp/t
#include <cstdio>
#include "lift_core.h"
using namespace lift;
static int fails = 0;
#define CHECK(c) do {if (!(c)) {++fails; std::printf("FAIL line %d: %s\n", __LINE__, #c);}} while (0)

struct Plant   // first-order motor + screw, true position in mm; switch open at <= 0
{
  float x = 20, v = 0; bool jam = false, broken = false, swapped = false, glitch = false;
  long counts() const {return static_cast<long>((swapped ? -x : x) * 200.0f);}
  bool sw() const {return glitch || broken || x <= 0.0f;}
  void run(Leg & l, float secs, bool enable = true)
  {
    for (int i = 0; i < static_cast<int>(secs * 1000); ++i) {
      const float u = l.step(0.001f, counts(), sw(), enable);
      v += (u * 10.0f - v) * 0.02f;               // 10 mm/s at full duty, 50 ms time constant
      if (!jam) {x += v * 0.001f;}
    }
  }
};

int main()
{
  {Plant p; Leg l; l.home(p.sw()); p.run(l, 10); CHECK(l.state() == State::READY); CHECK(std::fabs(l.mm()) < 0.5f);
    l.set_target(60); p.run(l, 15); CHECK(std::fabs(p.x - 60) < 0.8f); CHECK(l.state() == State::READY);
    l.set_target(500); CHECK(l.target() == 80.0f);
    l.set_target(10); p.run(l, 0.2f, false); const float x0 = p.x; p.v = 0; p.run(l, 1, false); CHECK(p.x == x0);}
  {Plant p; p.x = 0; Leg l; l.home(p.sw()); p.run(l, 10); CHECK(l.state() == State::READY);}      // starts on switch
  {Plant p; p.broken = true; Leg l; l.home(p.sw()); p.run(l, 10); CHECK(l.fault() == Fault::SWITCH_STUCK);}
  {Plant p; p.jam = true; Leg l; l.home(p.sw()); p.run(l, 2); CHECK(l.fault() == Fault::STALL);
    l.clear(); CHECK(l.state() == State::UNHOMED);}
  {Plant p; p.swapped = true; Leg l; l.home(p.sw()); p.run(l, 10);        // reversed encoder still homes by switch,
    l.set_target(40); p.run(l, 5); CHECK(l.fault() == Fault::STALL);}     // then trips on the first move
  {Plant p; Leg l; l.home(p.sw()); p.run(l, 10); l.set_target(60); p.run(l, 15);
    p.glitch = true; l.set_target(20); p.run(l, 0.005f); p.glitch = false; p.run(l, 10);   // 5 ms glitch: ignored
    CHECK(l.state() == State::READY); CHECK(std::fabs(p.x - 20) < 0.8f);
    l.set_target(60); p.run(l, 15); p.broken = true; l.set_target(20); p.run(l, 2); CHECK(l.fault() == Fault::SWITCH_EARLY);}
  std::printf("%s (%d failures)\n", fails ? "FAILED" : "all lift_core tests passed", fails);
  return fails ? 1 : 0;
}
