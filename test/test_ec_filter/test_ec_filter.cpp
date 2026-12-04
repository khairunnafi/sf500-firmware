#include <unity.h>
#include "ec_filter.h"
#include "config.h"

// Readings are one per SENSOR_READ_INTERVAL, like readSensors().
static const unsigned long TICK = SENSOR_READ_INTERVAL;

void test_reading_above_floor_is_accepted() {
  EcFloorFilter f{};
  TEST_ASSERT_EQUAL(EcFloorVerdict::Accept, filterEcReading(1.20f, 1000, f));
}

void test_brief_below_floor_glitch_is_rejected() {
  EcFloorFilter f{};
  TEST_ASSERT_EQUAL(EcFloorVerdict::Reject, filterEcReading(0.0f, 1000, f));
  TEST_ASSERT_EQUAL(EcFloorVerdict::Reject, filterEcReading(0.0f, 1000 + 10 * TICK, f));
  TEST_ASSERT_EQUAL(EcFloorVerdict::Accept, filterEcReading(1.20f, 1000 + 11 * TICK, f));
}

void test_sustained_low_is_confirmed_after_window() {
  EcFloorFilter f{};
  filterEcReading(0.04f, 1000, f);
  TEST_ASSERT_EQUAL(EcFloorVerdict::ConfirmLow,
                    filterEcReading(0.04f, 1000 + EC_IMPLAUSIBLE_CONFIRM_MS, f));
}

// PPK Setiu 2, 4 Dec 2026: plain water at 0.04 mS/cm. Only one read per confirm window
// was accepted, and each one restarted the average, so sampling sat at 1/30 forever.
// Every read after the confirmation must count until 30 samples can fill.
void test_confirmed_low_keeps_accepting_every_reading() {
  EcFloorFilter f{};
  unsigned long t = 1000;
  filterEcReading(0.04f, t, f);
  t += EC_IMPLAUSIBLE_CONFIRM_MS;
  TEST_ASSERT_EQUAL(EcFloorVerdict::ConfirmLow, filterEcReading(0.04f, t, f));
  for (int i = 1; i < EC_SAMPLES; i++) {
    t += TICK;
    TEST_ASSERT_EQUAL(EcFloorVerdict::Accept, filterEcReading(0.04f, t, f));
  }
}

// Once EC clears the floor, the glitch protection is back: a later drop to ~0 is
// rejected again until it is sustained for a fresh window.
void test_reading_above_floor_ends_confirmed_low() {
  EcFloorFilter f{};
  filterEcReading(0.04f, 1000, f);
  filterEcReading(0.04f, 1000 + EC_IMPLAUSIBLE_CONFIRM_MS, f);
  unsigned long t = 1000 + EC_IMPLAUSIBLE_CONFIRM_MS + TICK;
  TEST_ASSERT_EQUAL(EcFloorVerdict::Accept, filterEcReading(0.80f, t, f));
  TEST_ASSERT_EQUAL(EcFloorVerdict::Reject, filterEcReading(0.0f, t + TICK, f));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_reading_above_floor_is_accepted);
  RUN_TEST(test_brief_below_floor_glitch_is_rejected);
  RUN_TEST(test_sustained_low_is_confirmed_after_window);
  RUN_TEST(test_confirmed_low_keeps_accepting_every_reading);
  RUN_TEST(test_reading_above_floor_ends_confirmed_low);
  return UNITY_END();
}
