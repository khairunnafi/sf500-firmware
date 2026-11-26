#pragma once
// Smart dosing calibration decision, kept free of Arduino calls so it can be unit-tested
// on the host ([env:native], test/test_smart_cal). sensors.cpp measures the dose, calls
// decideCalibration() and applies the result (store the rate, write the row, alarm).
#include <cstdint>

enum class CalibrationOutcome : uint8_t {
  Accepted,        // single dose calibrated; rate in CalibrationDecision::rate
  AcceptedPooled,  // pooled doses calibrated; rate and pooledDoses set
  Pooled,          // added to the pool, waiting for more doses
  Inconclusive,    // nothing stored, nothing counted; reason says why
  FailedAttempt,   // stopped test dose with no rise; the caller counts it toward the alarm
  NoResponse,      // deferred dose with no rise; the caller's ineffective-dose check handles it
  Alarm            // the pump is not raising EC; the caller raises ALARM_REASON_SMART_CAL_FAILED
};

// Consecutive short calibration doses added together until their combined rise can be
// measured. Value-initialised ({}) means empty. RAM only: a reboot restarts calibration.
struct CalibrationPool {
  float         startEc = 0.0f;  // preDoseEc of the first pooled dose
  float         seconds = 0.0f;  // summed measured pump on-time of pooled doses
  unsigned long startMs = 0;     // cycleStartMs of the first pooled dose
  uint8_t       doses   = 0;     // 0 = empty
};

// One finished calibration-candidate dose, as measured at the response check.
struct CalibrationDose {
  float         preDoseEc;
  float         ecAfter;                   // EC average at the response check
  float         onSeconds;                 // measured pump on-time
  unsigned long cycleStartMs;
  bool          isCalibrationDose;         // true = test dose; false = deferred stored-rate dose
  bool          stoppedEarly;              // dose was cut short by the abort margin
  bool          waterAddedSinceDose;       // water came in around or during this dose
  bool          waterAddedSincePoolStart;  // water came in since the pool started; ignored when empty
};

struct CalibrationDecision {
  CalibrationOutcome outcome;
  float              rate;         // mS/cm per second; set for Accepted and AcceptedPooled
  float              rise;         // this dose's rise, or the pooled rise for pooled outcomes
  uint8_t            pooledDoses;  // pool size after this dose, before any reset
  const char*        reason;       // set for Inconclusive, otherwise nullptr
};

/**
 * Decide what a finished calibration-candidate dose means, updating the pool in place.
 *
 * A dose stopped early is never used: the stop came from a probe spike, so its rise is not
 * the dose's. A stopped test dose that left the tank average flat is still a failed attempt,
 * so a dead pump with a noisy probe reaches the alarm. A test dose too short to measure on its own is pooled with the ones after it;
 * the pool calibrates once its combined rise reaches SMART_CAL_MIN_RISE. The alarm stays for
 * a pump that is not raising EC: SMART_CAL_MAX_RETRIES pooled doses with a combined rise under
 * DOSE_RESPONSE_THRESHOLD, or 2 * SMART_CAL_MAX_RETRIES pooled doses without a calibration.
 * The pool only spans consecutive pooled doses: a stopped dose, a deferred dose or added water
 * empties it. Zero or negative on-time never calibrates.
 */
CalibrationDecision decideCalibration(const CalibrationDose& dose, CalibrationPool& pool);
