#include "smart_cal.h"
#include "config.h"

// A pool that keeps showing a small rise ends here even if it never looks like a dead pump,
// so probe noise or slow drift cannot keep a site test-dosing forever without an alarm.
static const uint8_t CAL_POOL_MAX_DOSES = 2 * SMART_CAL_MAX_RETRIES;

static bool isRateInRange(float rise, float seconds)
{
  if (seconds <= 0.0f) return false;
  float rate = rise / seconds;
  return rate >= SMART_RATE_MIN && rate <= SMART_RATE_MAX;
}

static CalibrationDecision makeDecision(CalibrationOutcome outcome, float rise,
                                        uint8_t pooledDoses, const char* reason = nullptr)
{
  return {outcome, 0.0f, rise, pooledDoses, reason};
}

static CalibrationDecision addToPool(const CalibrationDose& dose, CalibrationPool& pool)
{
  if (pool.doses == 0)
  {
    pool.startEc = dose.preDoseEc;
    pool.startMs = dose.cycleStartMs;
  }
  pool.seconds += dose.onSeconds;
  pool.doses++;

  float   pooledRise = dose.ecAfter - pool.startEc;
  uint8_t doses      = pool.doses;
  if (pooledRise >= SMART_CAL_MIN_RISE && isRateInRange(pooledRise, pool.seconds))
  {
    CalibrationDecision accepted = makeDecision(CalibrationOutcome::AcceptedPooled, pooledRise, doses);
    accepted.rate = pooledRise / pool.seconds;
    pool = {};
    return accepted;
  }
  bool noResponse = doses >= SMART_CAL_MAX_RETRIES && pooledRise < DOSE_RESPONSE_THRESHOLD;
  if (noResponse || doses >= CAL_POOL_MAX_DOSES)
  {
    pool = {};
    return makeDecision(CalibrationOutcome::Alarm, pooledRise, doses);
  }
  return makeDecision(CalibrationOutcome::Pooled, pooledRise, doses);
}

CalibrationDecision decideCalibration(const CalibrationDose& dose, CalibrationPool& pool)
{
  float rise = dose.ecAfter - dose.preDoseEc;
  // The pool is only valid over consecutive pooled doses: a stopped or deferred dose also ran
  // the pump, so the pool's rise would include EC its on-time does not account for.
  if (dose.stoppedEarly)
  {
    pool = {};
    bool failedAttempt = dose.isCalibrationDose && rise < DOSE_RESPONSE_THRESHOLD;
    return makeDecision(failedAttempt ? CalibrationOutcome::FailedAttempt
                                      : CalibrationOutcome::Inconclusive,
                        rise, 0, "dose stopped early");
  }

  if (dose.waterAddedSinceDose)
  {
    pool = {};
    return makeDecision(CalibrationOutcome::Inconclusive, rise, 0, "water added recently");
  }
  if (pool.doses > 0 && dose.waterAddedSincePoolStart)
    pool = {};  // a refill diluted the tank since the pool started; restart from this dose

  if (rise >= SMART_CAL_MIN_RISE)
  {
    pool = {};
    if (!isRateInRange(rise, dose.onSeconds))
      return makeDecision(CalibrationOutcome::Inconclusive, rise, 0, "rate out of range");
    CalibrationDecision accepted = makeDecision(CalibrationOutcome::Accepted, rise, 0);
    accepted.rate = rise / dose.onSeconds;
    return accepted;
  }

  if (!dose.isCalibrationDose)
  {
    pool = {};
    if (rise >= DOSE_RESPONSE_THRESHOLD)
      return makeDecision(CalibrationOutcome::Inconclusive, rise, 0, "rise too small to calibrate");
    return makeDecision(CalibrationOutcome::NoResponse, rise, 0);
  }

  return addToPool(dose, pool);
}
