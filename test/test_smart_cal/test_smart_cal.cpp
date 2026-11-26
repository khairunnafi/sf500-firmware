#include <unity.h>
#include "smart_cal.h"

// Dose values are from the Saido (SF500-1078BC) activity log, 25 and 26 Nov 2026.

static CalibrationDose calibrationDose(float pre, float after, float secs) {
  CalibrationDose d{};
  d.preDoseEc = pre; d.ecAfter = after; d.onSeconds = secs;
  d.cycleStartMs = 1000; d.isCalibrationDose = true;
  return d;
}

static CalibrationDose deferredDose(float pre, float after, float secs) {
  CalibrationDose d = calibrationDose(pre, after, secs);
  d.isCalibrationDose = false;
  return d;
}

void test_stopped_dose_is_inconclusive() {
  CalibrationPool pool{};
  decideCalibration(calibrationDose(0.98f, 0.998f, 28), pool);
  CalibrationDose d = calibrationDose(1.40f, 1.592f, 14);  // 03:41, stopped by a spike
  d.stoppedEarly = true;
  CalibrationDecision r = decideCalibration(d, pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Inconclusive, r.outcome);
  TEST_ASSERT_EQUAL_STRING("dose stopped early", r.reason);
  TEST_ASSERT_EQUAL(0, pool.doses);
}

// Final review C1: the stopped dose ran the pump, so a pool spanning it would count its
// (spike-inflated) rise in a stored rate. The next dose must start a fresh pool.
void test_stopped_dose_rise_never_reaches_pool() {
  CalibrationPool pool{};
  decideCalibration(calibrationDose(0.98f, 0.998f, 28), pool);
  CalibrationDose stopped = calibrationDose(1.00f, 1.19f, 14);
  stopped.stoppedEarly = true;
  decideCalibration(stopped, pool);
  CalibrationDecision r = decideCalibration(calibrationDose(1.19f, 1.205f, 28), pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Pooled, r.outcome);
  TEST_ASSERT_EQUAL(1, pool.doses);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.19f, pool.startEc);
}

// Final review I2: a dead pump whose test doses are all stopped by probe noise must still
// reach the alarm, so a stopped test dose that left the tank average flat is a failed attempt.
void test_stopped_dose_without_rise_is_failed_attempt() {
  CalibrationPool pool{};
  CalibrationDose d = calibrationDose(1.00f, 1.005f, 10);
  d.stoppedEarly = true;
  CalibrationDecision r = decideCalibration(d, pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::FailedAttempt, r.outcome);
  TEST_ASSERT_EQUAL_STRING("dose stopped early", r.reason);
  TEST_ASSERT_EQUAL(0, pool.doses);
}

void test_stopped_deferred_dose_is_never_a_failed_attempt() {
  CalibrationPool pool{};
  CalibrationDose d = deferredDose(1.00f, 1.005f, 10);
  d.stoppedEarly = true;
  TEST_ASSERT_EQUAL(CalibrationOutcome::Inconclusive, decideCalibration(d, pool).outcome);
}

// Final review I1(a): a deferred dose between pooled test doses ran the pump outside the
// pool, so the pool is no longer a run of consecutive doses.
void test_deferred_dose_empties_pool() {
  CalibrationPool pool{};
  decideCalibration(calibrationDose(0.98f, 0.998f, 28), pool);
  decideCalibration(deferredDose(1.00f, 1.03f, 40), pool);
  TEST_ASSERT_EQUAL(0, pool.doses);
}

void test_capped_doses_pool_to_calibration() {
  CalibrationPool pool{};  // 18:32 to 18:37, capped at 26 to 28 s
  TEST_ASSERT_EQUAL(CalibrationOutcome::Pooled,
                    decideCalibration(calibrationDose(0.98f, 0.998f, 28), pool).outcome);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Pooled,
                    decideCalibration(calibrationDose(1.00f, 1.015f, 28), pool).outcome);
  CalibrationDecision r = decideCalibration(calibrationDose(1.01f, 1.028f, 27), pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::AcceptedPooled, r.outcome);
  TEST_ASSERT_EQUAL(3, r.pooledDoses);
  TEST_ASSERT_TRUE(r.rate >= 0.0004f && r.rate <= 0.0009f);
  TEST_ASSERT_EQUAL(0, pool.doses);
}

void test_dry_concentrate_alarms_after_five() {
  CalibrationPool pool{};
  for (int i = 0; i < 4; i++)
    TEST_ASSERT_EQUAL(CalibrationOutcome::Pooled,
                      decideCalibration(calibrationDose(1.00f, 1.00f, 27), pool).outcome);
  CalibrationDecision r = decideCalibration(calibrationDose(1.00f, 1.00f, 27), pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Alarm, r.outcome);
  TEST_ASSERT_EQUAL(5, r.pooledDoses);
}

void test_noise_alarms_by_hard_cap() {
  CalibrationPool pool{};
  bool alarmed = false;
  for (int i = 0; i < 10 && !alarmed; i++) {
    float after = (i % 2 == 0) ? 1.01f : 0.99f;
    CalibrationOutcome o = decideCalibration(calibrationDose(1.00f, after, 27), pool).outcome;
    TEST_ASSERT_NOT_EQUAL(CalibrationOutcome::Accepted, o);
    TEST_ASSERT_NOT_EQUAL(CalibrationOutcome::AcceptedPooled, o);
    alarmed = (o == CalibrationOutcome::Alarm);
  }
  TEST_ASSERT_TRUE(alarmed);
}

void test_slow_drift_alarms_at_hard_cap() {
  CalibrationPool pool{};
  for (int i = 0; i < 9; i++) {
    float pre = 1.00f + 0.005f * i;
    TEST_ASSERT_EQUAL(CalibrationOutcome::Pooled,
                      decideCalibration(calibrationDose(pre, pre + 0.005f, 27), pool).outcome);
  }
  float pre = 1.00f + 0.005f * 9;
  CalibrationDecision r = decideCalibration(calibrationDose(pre, pre + 0.005f, 27), pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Alarm, r.outcome);
  TEST_ASSERT_EQUAL(10, r.pooledDoses);
}

void test_normal_single_calibration_accepted() {
  CalibrationPool pool{};  // 26 Nov 08:28
  CalibrationDecision r = decideCalibration(calibrationDose(1.00f, 1.051f, 25), pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Accepted, r.outcome);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.00204f, r.rate);
  TEST_ASSERT_EQUAL(0, pool.doses);
}

void test_refill_during_pool_clears_pool() {
  CalibrationPool pool{};
  TEST_ASSERT_EQUAL(CalibrationOutcome::Pooled,
                    decideCalibration(calibrationDose(0.98f, 0.998f, 28), pool).outcome);
  CalibrationDose d = calibrationDose(0.90f, 0.915f, 28);
  d.waterAddedSincePoolStart = true;
  TEST_ASSERT_EQUAL(CalibrationOutcome::Pooled, decideCalibration(d, pool).outcome);
  TEST_ASSERT_EQUAL(1, pool.doses);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.90f, pool.startEc);
}

void test_water_since_dose_is_inconclusive() {
  CalibrationPool pool{};
  decideCalibration(calibrationDose(0.98f, 0.998f, 28), pool);
  CalibrationDose d = calibrationDose(1.00f, 1.05f, 25);
  d.waterAddedSinceDose = true;
  CalibrationDecision r = decideCalibration(d, pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Inconclusive, r.outcome);
  TEST_ASSERT_EQUAL_STRING("water added recently", r.reason);
  TEST_ASSERT_EQUAL(0, pool.doses);
}

void test_single_rate_out_of_range() {
  CalibrationPool pool{};
  CalibrationDecision r = decideCalibration(calibrationDose(1.00f, 1.05f, 2), pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Inconclusive, r.outcome);
  TEST_ASSERT_EQUAL_STRING("rate out of range", r.reason);
}

void test_deferred_dose_is_not_pooled() {
  CalibrationPool pool{};
  CalibrationDecision r = decideCalibration(deferredDose(1.00f, 1.03f, 40), pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Inconclusive, r.outcome);
  TEST_ASSERT_EQUAL_STRING("rise too small to calibrate", r.reason);
  TEST_ASSERT_EQUAL(0, pool.doses);
  r = decideCalibration(deferredDose(1.00f, 1.01f, 40), pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::NoResponse, r.outcome);
  TEST_ASSERT_EQUAL(0, pool.doses);
}

void test_zero_seconds_never_accepts() {
  CalibrationPool pool{};
  CalibrationDecision r = decideCalibration(calibrationDose(1.00f, 1.05f, 0), pool);
  TEST_ASSERT_EQUAL(CalibrationOutcome::Inconclusive, r.outcome);
  TEST_ASSERT_EQUAL_STRING("rate out of range", r.reason);
  for (int i = 0; i < 5; i++) {
    CalibrationOutcome o = decideCalibration(calibrationDose(1.00f, 1.01f, 0), pool).outcome;
    TEST_ASSERT_NOT_EQUAL(CalibrationOutcome::Accepted, o);
    TEST_ASSERT_NOT_EQUAL(CalibrationOutcome::AcceptedPooled, o);
  }
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_stopped_dose_is_inconclusive);
  RUN_TEST(test_stopped_dose_rise_never_reaches_pool);
  RUN_TEST(test_deferred_dose_empties_pool);
  RUN_TEST(test_stopped_dose_without_rise_is_failed_attempt);
  RUN_TEST(test_stopped_deferred_dose_is_never_a_failed_attempt);
  RUN_TEST(test_capped_doses_pool_to_calibration);
  RUN_TEST(test_dry_concentrate_alarms_after_five);
  RUN_TEST(test_noise_alarms_by_hard_cap);
  RUN_TEST(test_slow_drift_alarms_at_hard_cap);
  RUN_TEST(test_normal_single_calibration_accepted);
  RUN_TEST(test_refill_during_pool_clears_pool);
  RUN_TEST(test_water_since_dose_is_inconclusive);
  RUN_TEST(test_single_rate_out_of_range);
  RUN_TEST(test_deferred_dose_is_not_pooled);
  RUN_TEST(test_zero_seconds_never_accepts);
  return UNITY_END();
}
