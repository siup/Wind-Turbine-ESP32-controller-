// Pure motor math shared by src/motors.cpp and the native tests: duty
// scaling between the settings units and the PWM resolution, the speed to
// duty mapping, and the start kick (a short burst of extra power so a slow
// geared motor gets past static friction).
#pragma once

#include <stdint.h>

namespace motor {

constexpr int32_t kFullMilli = 100000;  // 100 % in milli-percent

// A duty in 0..255 units (rotorDuty) to a duty on a 0..full scale, rounded.
inline uint16_t dutyFrom255(uint8_t d255, uint16_t full) {
  return (uint16_t)(((uint32_t)d255 * full + 127u) / 255u);
}

// Milli-percent of full power (yawPwm, 5000 = 5 %) to a duty on 0..full,
// rounded, at least 1 for any non-zero input so a tiny ceiling still moves.
inline uint16_t dutyFromMilliPct(uint32_t mpct, uint16_t full) {
  if (mpct == 0) return 0;
  if (mpct > (uint32_t)kFullMilli) mpct = kFullMilli;
  const uint32_t d = (uint32_t)(((uint64_t)mpct * full + kFullMilli / 2) / kFullMilli);
  return (uint16_t)(d ? d : 1u);
}

// Whole percent of full power (kick settings) to a duty on 0..full.
inline uint16_t dutyFromPct(uint8_t pct, uint16_t full) {
  if (pct > 100) pct = 100;
  return (uint16_t)(((uint32_t)pct * full + 50u) / 100u);
}

// Minimum duty in 1/100 steps (min100) for a dead-band given as a percent of
// maxDuty (rotorMin), and for a power given in milli-percent of full (yawMinPwm).
inline uint32_t min100FromPct(uint16_t maxDuty, uint8_t pct) {
  return (uint32_t)maxDuty * (pct > 100 ? 100u : pct);
}
inline uint32_t min100FromMilliPct(uint32_t mpct, uint16_t full) {
  if (mpct > (uint32_t)kFullMilli) mpct = kFullMilli;
  return (uint32_t)(((uint64_t)mpct * full + 500u) / 1000u);
}

// Speed magnitude (milli-percent of the command range, 0..100000) to duty, in
// 1/100 duty steps. inMin is the slowest real command (yaw speed 20 % =
// 20000, rotor 0): from inMin to 100 % the duty goes linearly from min100 to
// max100; below inMin (a soft-start ramp passing through) it goes from 0 to
// min100. With inMin 0 this is min + (max - min) * mag / 100 %.
inline uint32_t speedToDuty100(uint32_t mag, uint16_t maxDuty, uint32_t min100, uint32_t inMin) {
  if (mag == 0) return 0;
  if (mag > (uint32_t)kFullMilli) mag = kFullMilli;
  if (inMin >= (uint32_t)kFullMilli) inMin = 0;
  const uint32_t max100 = (uint32_t)maxDuty * 100u;
  if (min100 > max100) min100 = max100;
  if (mag < inMin) return (uint32_t)(((uint64_t)min100 * mag) / inMin);
  return min100 + (uint32_t)(((uint64_t)(max100 - min100) * (mag - inMin)) / ((uint32_t)kFullMilli - inMin));
}

// The same, rounded to a PWM duty and capped at full. 0 stays 0 (coast).
inline uint16_t speedToDuty(uint32_t mag, uint16_t maxDuty, uint32_t min100, uint32_t inMin, uint16_t full) {
  uint32_t duty = (speedToDuty100(mag, maxDuty, min100, inMin) + 50u) / 100u;
  if (duty > full) duty = full;
  return (uint16_t)duty;
}

// Output power relative to the ceiling, in whole percent (0..100): what the
// yaw balance weighs travel time with ("ms at 100 %"). With a proportional
// mapping (min = inMin share of max) this equals the speed percent.
inline uint8_t relativePowerPct(uint32_t mag, uint16_t maxDuty, uint32_t min100, uint32_t inMin) {
  if (maxDuty == 0) return 0;
  const uint32_t r = (uint32_t)(((uint64_t)speedToDuty100(mag, maxDuty, min100, inMin) * 100u +
                                 (uint32_t)maxDuty * 50u) / ((uint32_t)maxDuty * 100u));
  return (uint8_t)(r > 100 ? 100 : r);
}

// Start kick. Fed the signed output (direction) every PWM write, it reports
// when a new move starts: from standstill, or a change of direction. For
// kickMs after that, the duty is raised to at least kickDuty. A zero output
// ends the kick at once, so a stop is never delayed. kickDuty 0 or kickMs 0
// disables it.
class StartKick {
 public:
  void configure(uint16_t kickDuty, uint16_t kickMs) {
    duty_ = kickDuty;
    ms_ = kickMs;
    if (!enabled()) active_ = false;
  }
  bool enabled() const { return duty_ != 0 && ms_ != 0; }

  // Forget the running kick and the last direction (stop, brake).
  void reset() {
    active_ = false;
    lastDir_ = 0;
  }

  // dir: -1, 0, +1 of the output about to be written; duty: the normal duty.
  // Returns the duty to write.
  uint16_t apply(int8_t dir, uint16_t duty, uint32_t nowMs) {
    if (dir == 0 || duty == 0) {
      reset();
      return duty;
    }
    if (dir != lastDir_) {
      lastDir_ = dir;
      active_ = enabled();
      startMs_ = nowMs;
    }
    if (active_ && (uint32_t)(nowMs - startMs_) >= ms_) active_ = false;
    if (active_ && duty < duty_) return duty_;
    return duty;
  }
  bool active() const { return active_; }

 private:
  uint16_t duty_ = 0;
  uint16_t ms_ = 0;
  uint32_t startMs_ = 0;
  int8_t lastDir_ = 0;
  bool active_ = false;
};

}  // namespace motor
