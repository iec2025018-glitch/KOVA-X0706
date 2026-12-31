// Run from test/host:  g++ -std=c++17 -Wall -Wextra -I../../lib/masq_core/src test_width_sensor.cpp -o build/tw && build/tw
#include <cassert>
#include <cstdio>
#include "width_sensor.h"
using namespace width_sensor;

static Fault run(float ratio_late, float step_late, float &last) {
  Checker c; last = -1;
  for (int i = 0; i < 100; i++) {
    const bool late = i >= 50;
    const float ratio = late ? ratio_late : 0.532f, step = late ? step_late : 0.0f;
    float w;
    const bool ok = c.sample(ratio * 26400, 26400, step, i * 0.01f, w);
    if (ok) last = w;
    if (late && c.fault) assert(!ok);
  }
  return c.fault;
}

int main() {
  float w;
  assert(run(0.532f, 0.0f, w) == OK && fabsf(w - 0.476f) < 1e-4f);
  assert(run(0.0f, 0.0f, w) == OUT_OF_RANGE);            // broken wire / lead
  assert(run(1.0f, 0.0f, w) == OUT_OF_RANGE);            // wiper shorted to supply
  assert(run(0.572f, 0.0f, w) == JUMP);                  // 20 mm skip
  assert(run(0.532f, 0.02f, w) == DISAGREES);            // step count moved, width did not (slip / stuck)
  Checker c; float t = 0.3f;
  assert(!c.sample(14045, 0, 0, 0, t) && c.fault == BAD_ADC && t == 0.3f);
  Checker s; s.sample(14045, 26400, 0, 0, t);
  assert(!s.sample(14045, 26400, 0, 1.0f, t) && s.fault == STALE_SENSOR);
  puts("width_sensor: 7 passed");
  return 0;
}
