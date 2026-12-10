#include "step_gen.h"

namespace fw
{

bool StepGen::load(int ax, int32_t n, uint32_t period_ticks)
{
  pending_[ax] += n;
  const int32_t p = pending_[ax];
  const uint32_t a = static_cast<uint32_t>(p < 0 ? -p : p);
  if (a > max_backlog_) {max_backlog_ = a;}
  bool changed = false;
  if (p != 0) {
    const int8_t d = p > 0 ? 1 : -1;
    if (d != dir_[ax]) {dir_[ax] = d; changed = true; acc_[ax] = 0;}
  }
  if (period_ticks == 0) {period_ticks = 1;}
  // ceil(|p| / ticks) in Q16, at most half a step per tick (pulse high one tick, low the next)
  uint64_t r = (static_cast<uint64_t>(a) * ONE + period_ticks - 1) / period_ticks;
  if (r > ONE / 2) {r = ONE / 2;}
  rate_[ax] = static_cast<uint32_t>(r);
  return changed;
}

uint16_t StepGen::tick()
{
  uint16_t out = 0;
  for (int k = 0; k < MAX_AXES; ++k) {
    const uint16_t bit = static_cast<uint16_t>(1u << k);
    if (pending_[k] == 0) {acc_[k] = 0; continue;}
    // accumulate on every tick (rate <= ONE/2 guarantees acc < ONE on the tick after a pulse, so the forced-low
    // tick never loses a pulse and the full 25 kHz is reachable)
    acc_[k] += rate_[k];
    if (!(high_ & bit) && acc_[k] >= ONE) {
      acc_[k] -= ONE;
      pending_[k] -= dir_[k];
      emitted_[k] += dir_[k];
      out |= bit;
    }
  }
  high_ = out;
  return out;
}

void StepGen::flush(int ax)
{
  pending_[ax] = 0;
  acc_[ax] = 0;
  rate_[ax] = 0;
}

}  // namespace fw
