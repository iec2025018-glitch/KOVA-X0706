// g++ -std=c++17 -Wall -Wextra -o /tmp/tg test_current_guard.cpp && /tmp/tg
#include <cstdio>
#include "current_guard.h"
static int pass = 0, fail = 0;
#define CHECK(c, m) do {if (c) {++pass;} else {++fail; std::printf("FAIL: %s\n", m);}} while (0)

// run at 2 ms; returns ms until a fault (or -1)
static int run(CurrentGuard & g, float duty, float amps, bool turning, int ms) {
  long n = 0;
  for (int t = 0; t < ms; t += 2) {
    if (turning) {n += 2;}
    g.step(2, duty, amps, n);
    if (g.fault() != GUARD_OK) {return t + 2;}
  }
  return -1;
}

int main() {
  { CurrentGuard g; CHECK(run(g, 0.5f, 3.0f, true, 600000) < 0, "3 A turning never trips"); }
  { CurrentGuard g; const int t = run(g, 0.5f, 6.5f, true, 30000); CHECK(g.fault() == GUARD_I2T && t > 800 && t < 1200, "6.5 A trips on I2t in about 1 s"); }
  { CurrentGuard g; const int t = run(g, 0.5f, 9.0f, true, 1000); CHECK(g.fault() == GUARD_PEAK && t <= 22, "9 A trips on peak in 20 ms"); }
  { CurrentGuard g; const int t = run(g, 0.5f, 2.0f, false, 5000); CHECK(g.fault() == GUARD_STALL && t >= 500 && t <= 504, "no encoder movement trips at 0.5 s"); }
  { CurrentGuard g; CHECK(run(g, 0.1f, 1.0f, false, 5000) < 0, "no stall trip at low duty"); }
  { CurrentGuard g; float d = 0; for (int i = 0; i < 20; ++i) {d = g.step(2, 0.5f, 6.8f, i * 10);} CHECK(d < 0.5f && d > 0, "folds back above the burst limit"); }
  { CurrentGuard g; float d = 0; for (int i = 0; i < 100; ++i) {d = g.step(2, 0.5f, 4.5f, i * 10);} CHECK(d > 0.49f, "4.5 A burst allowed");
    for (int i = 100; i < 600; ++i) {d = g.step(2, 0.5f, 4.5f, i * 10);} CHECK(d < 0.45f, "folds back to 3.7 A after 0.5 s"); }
  { CurrentGuard g; run(g, 0.5f, 9.0f, true, 1000);
    CHECK(g.step(2, 0.5f, 0.0f, 0) == 0.0f && g.fault() == GUARD_PEAK, "stays latched while commanded");
    g.step(2, 0.0f, 0.0f, 0); CHECK(g.fault() == GUARD_OK, "clears on zero command");
    CHECK(g.step(2, 0.5f, 1.0f, 100) > 0.49f, "drives again"); }
  { GuardConfig c; c.has_encoder = false; CurrentGuard g(c); CHECK(run(g, 0.5f, 2.0f, false, 5000) < 0, "no-encoder mode"); }
  std::printf("current_guard: %d passed, %d failed\n", pass, fail);
  return fail ? 1 : 0;
}
