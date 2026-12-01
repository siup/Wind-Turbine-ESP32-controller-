// motor_math.h: duty scaling, speed to duty mapping, start kick.
#include <unity.h>

#include "motor_math.h"

using motor::StartKick;

static constexpr uint16_t kFull10 = 1023;  // 10-bit PWM
static constexpr uint16_t kFull8 = 255;

void setUp() {}
void tearDown() {}

static void test_duty_from_255_keeps_the_rotor_ceiling() {
  // rotorDuty 153/255 = 60 % stays 60 % at 10 bits.
  TEST_ASSERT_EQUAL_UINT16(614, motor::dutyFrom255(153, kFull10));
  TEST_ASSERT_EQUAL_UINT16(1023, motor::dutyFrom255(255, kFull10));
  TEST_ASSERT_EQUAL_UINT16(153, motor::dutyFrom255(153, kFull8));
  TEST_ASSERT_EQUAL_UINT16(0, motor::dutyFrom255(0, kFull10));
}

static void test_duty_from_milli_pct() {
  TEST_ASSERT_EQUAL_UINT16(51, motor::dutyFromMilliPct(5000, kFull10));   // 5 %
  TEST_ASSERT_EQUAL_UINT16(1023, motor::dutyFromMilliPct(100000, kFull10));
  TEST_ASSERT_EQUAL_UINT16(1023, motor::dutyFromMilliPct(250000, kFull10));  // clamped
  TEST_ASSERT_EQUAL_UINT16(5, motor::dutyFromMilliPct(500, kFull10));     // 0.5 %
  TEST_ASSERT_EQUAL_UINT16(1, motor::dutyFromMilliPct(10, kFull10));      // never 0 when > 0
  TEST_ASSERT_EQUAL_UINT16(0, motor::dutyFromMilliPct(0, kFull10));
}

static void test_duty_from_pct() {
  TEST_ASSERT_EQUAL_UINT16(256, motor::dutyFromPct(25, kFull10));
  TEST_ASSERT_EQUAL_UINT16(1023, motor::dutyFromPct(100, kFull10));
  TEST_ASSERT_EQUAL_UINT16(1023, motor::dutyFromPct(150, kFull10));
  TEST_ASSERT_EQUAL_UINT16(0, motor::dutyFromPct(0, kFull10));
}

static void test_speed_to_duty_yaw_at_5_percent() {
  const uint16_t max = motor::dutyFromMilliPct(5000, kFull10);  // 51
  TEST_ASSERT_EQUAL_UINT16(51, motor::speedToDuty(100000, max, 0, kFull10));  // slider 100 %
  TEST_ASSERT_EQUAL_UINT16(10, motor::speedToDuty(20000, max, 0, kFull10));   // slider 20 % = 1 %
  TEST_ASSERT_EQUAL_UINT16(31, motor::speedToDuty(60000, max, 0, kFull10));   // default 60 %
  TEST_ASSERT_EQUAL_UINT16(0, motor::speedToDuty(0, max, 0, kFull10));
}

static void test_speed_to_duty_matches_the_old_8_bit_mapping() {
  // The rotor at 10 bits gives the same fraction of full power as before at 8.
  for (uint32_t pct = 1; pct <= 100; pct++) {
    const float old8 = motor::speedToDuty(pct * 1000, 153, 20, kFull8) / 255.0f;
    const float new10 = motor::speedToDuty(pct * 1000, motor::dutyFrom255(153, kFull10), 20, kFull10) / 1023.0f;
    TEST_ASSERT_FLOAT_WITHIN(1.0f / 255.0f, old8, new10);
  }
}

static void test_speed_to_duty_dead_band_and_cap() {
  // minPct 25: 1 % already gives 25 % of the ceiling.
  TEST_ASSERT_EQUAL_UINT16(258, motor::speedToDuty(1000, 1000, 25, kFull10));
  TEST_ASSERT_EQUAL_UINT16(1000, motor::speedToDuty(100000, 1000, 25, kFull10));
  TEST_ASSERT_EQUAL_UINT16(1023, motor::speedToDuty(100000, 1023, 200, kFull10));  // minPct > 100
  TEST_ASSERT_EQUAL_UINT16(1023, motor::speedToDuty(999999, 1023, 0, kFull10));    // mag clamped
}

static void test_kick_on_start_then_normal() {
  StartKick k;
  k.configure(256, 60);
  TEST_ASSERT_EQUAL_UINT16(256, k.apply(1, 10, 1000));
  TEST_ASSERT_TRUE(k.active());
  TEST_ASSERT_EQUAL_UINT16(256, k.apply(1, 10, 1059));
  TEST_ASSERT_EQUAL_UINT16(10, k.apply(1, 10, 1060));  // kickMs over
  TEST_ASSERT_FALSE(k.active());
  TEST_ASSERT_EQUAL_UINT16(12, k.apply(1, 12, 1100));  // same move: no new kick
}

static void test_kick_never_lowers_a_higher_duty() {
  StartKick k;
  k.configure(256, 60);
  TEST_ASSERT_EQUAL_UINT16(800, k.apply(-1, 800, 0));
}

static void test_kick_again_after_stop_and_on_direction_change() {
  StartKick k;
  k.configure(300, 50);
  k.apply(1, 20, 0);
  k.apply(1, 20, 100);  // kick over
  TEST_ASSERT_EQUAL_UINT16(300, k.apply(-1, 20, 110));  // reversed: new kick
  TEST_ASSERT_EQUAL_UINT16(20, k.apply(-1, 20, 160));
  TEST_ASSERT_EQUAL_UINT16(0, k.apply(0, 0, 170));      // stop: zero, kick reset
  TEST_ASSERT_FALSE(k.active());
  TEST_ASSERT_EQUAL_UINT16(300, k.apply(-1, 20, 200));  // same direction after a stop: kick
}

static void test_zero_output_ends_a_running_kick_at_once() {
  StartKick k;
  k.configure(300, 500);
  TEST_ASSERT_EQUAL_UINT16(300, k.apply(1, 5, 0));
  TEST_ASSERT_EQUAL_UINT16(0, k.apply(1, 0, 10));  // duty 0 (stop): no kick
  TEST_ASSERT_FALSE(k.active());
  k.apply(1, 5, 20);
  k.reset();  // stop() / brake()
  TEST_ASSERT_FALSE(k.active());
}

static void test_kick_disabled() {
  StartKick k;
  k.configure(0, 60);
  TEST_ASSERT_EQUAL_UINT16(10, k.apply(1, 10, 0));
  k.configure(300, 0);
  TEST_ASSERT_EQUAL_UINT16(10, k.apply(-1, 10, 0));
  TEST_ASSERT_FALSE(k.active());
}

static void test_kick_survives_millis_wrap() {
  StartKick k;
  k.configure(200, 60);
  TEST_ASSERT_EQUAL_UINT16(200, k.apply(1, 10, 0xFFFFFFF0u));
  TEST_ASSERT_EQUAL_UINT16(200, k.apply(1, 10, 0x00000010u));  // 32 ms later
  TEST_ASSERT_EQUAL_UINT16(10, k.apply(1, 10, 0x00000030u));   // 64 ms later
}

int main(int argc, char** argv) {
  (void)argc;
  (void)argv;
  UNITY_BEGIN();
  RUN_TEST(test_duty_from_255_keeps_the_rotor_ceiling);
  RUN_TEST(test_duty_from_milli_pct);
  RUN_TEST(test_duty_from_pct);
  RUN_TEST(test_speed_to_duty_yaw_at_5_percent);
  RUN_TEST(test_speed_to_duty_matches_the_old_8_bit_mapping);
  RUN_TEST(test_speed_to_duty_dead_band_and_cap);
  RUN_TEST(test_kick_on_start_then_normal);
  RUN_TEST(test_kick_never_lowers_a_higher_duty);
  RUN_TEST(test_kick_again_after_stop_and_on_direction_change);
  RUN_TEST(test_zero_output_ends_a_running_kick_at_once);
  RUN_TEST(test_kick_disabled);
  RUN_TEST(test_kick_survives_millis_wrap);
  return UNITY_END();
}
