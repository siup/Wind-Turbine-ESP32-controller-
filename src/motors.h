// DRV8833 motor outputs. One MotorDriver per H-bridge (IN1/IN2 PWM via LEDC,
// 20 kHz, MOTOR_PWM_BITS), a shared SLEEP pin handled by DriverPower. Loop
// task only.
#pragma once

#include <stdint.h>

#include "motor_math.h"
#include "ramp.h"

struct Settings;

// First line of setup(): IN pins and SLEEP as OUTPUT LOW before anything
// else runs, so the motors cannot twitch during boot.
void motorsEarlyInit();

namespace DriverPower {
void begin();   // SLEEP HIGH (awake)
void wake();    // SLEEP HIGH now; called by MotorDriver before any non-zero output
// SLEEP LOW once anyActive has been false for DRIVER_SLEEP_IDLE_MS.
void tick(uint32_t nowMs, bool anyActive);
bool awake();
}  // namespace DriverPower

class MotorDriver {
 public:
  struct Config {
    uint16_t maxDuty = 0;    // PWM ceiling at 100 %, on the 0..pwmFull() scale
    uint32_t min100 = 0;     // duty at the slowest command (inMin), in 1/100 duty steps
    uint32_t inMin = 0;      // slowest real command, milli-percent (yaw 20000, rotor 0)
    uint32_t rampMs = 500;   // full-scale ramp time
    bool invert = false;     // swap direction (applied when idle, deferred otherwise)
    bool slowDecay = false;  // slow decay PWM (motorDecay)
    uint16_t kickDuty = 0;   // start kick duty (0..pwmFull()); 0 = off
    uint16_t kickMs = 0;     // start kick length; 0 = off
  };

  // Full-scale PWM value (all ones at MOTOR_PWM_BITS).
  static uint16_t pwmFull();
  // Driver settings for each motor, from the runtime settings.
  static Config rotorConfig(const Settings& s);
  static Config yawConfig(const Settings& s);

  void begin(uint8_t pinIn1, uint8_t pinIn2, const char* tag);
  void configure(const Config& c);

  // Ramped speed, -100..100 (sign = direction). Duty mapping for |p| > 0:
  // min..max duty over inMin..100 % (motor::speedToDuty), computed from the
  // milli-percent ramp value for smooth steps. A new move (from standstill
  // or a direction change) gets the start kick first, if configured.
  void setSpeed(int8_t pct);
  // Same, but this ramp only uses rampMs (used for the failsafe ramp-down).
  void setSpeedWithRamp(int8_t pct, uint32_t rampMs);
  // Coast now: both inputs LOW, target = actual = 0.
  void stop();
  // Brake now: both inputs HIGH (full duty), target = actual = 0. Lasts until
  // the next setSpeed() or until DriverPower puts the bridge to sleep.
  void brake();

  // Advances the ramp every MOTOR_TICK_MS and writes the PWM.
  void tick(uint32_t nowMs);

  int8_t target() const;        // percent
  int8_t actual() const;        // percent, ramp output
  int32_t actualMilli() const;  // milli-percent, ramp output
  bool idle() const;            // target 0 and actual 0
  // Ramp output as power relative to the ceiling, 0..100 % (no kick).
  uint8_t actualPowerPct() const;
  bool braking() const;

 private:
  void writeOutput(int32_t milli, uint32_t nowMs);
  void writePins(uint16_t d1, uint16_t d2);  // ledcWrite only on change
  void applyPendingInvert();
  uint8_t in1_ = 0, in2_ = 0;
  const char* tag_ = "";
  Config cfg_;
  bool pendingInvert_ = false;
  bool hasPendingInvert_ = false;
  Ramp ramp_;
  uint32_t overrideRampMs_ = 0;  // 0 = none
  uint32_t lastTickMs_ = 0;
  bool braking_ = false;
  bool begun_ = false;
  int32_t lastWritten_ = 0x7fffffff;  // ramp value of the last writeOutput (sentinel = force)
  uint16_t duty1_ = 0xffff, duty2_ = 0xffff;  // last PWM per input (0xffff = unknown)
  motor::StartKick kick_;
};

extern MotorDriver rotorMotor;
extern MotorDriver yawMotor;
