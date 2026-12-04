#pragma once
// EC plausibility floor, kept free of Arduino calls so it can be unit-tested on the host
// ([env:native], test/test_ec_filter). readSensors() calls filterEcReading() on every
// successful Modbus read and applies the verdict.
#include <cstdint>

enum class EcFloorVerdict : uint8_t {
  Accept,      // use the reading
  Reject,      // below EC_MIN_PLAUSIBLE: treat as a probe/Modbus glitch, keep the last value
  ConfirmLow   // below-floor reads sustained past EC_IMPLAUSIBLE_CONFIRM_MS: use the reading
               // and restart the rolling average from this new baseline
};

// Value-initialised ({}) means no below-floor streak.
struct EcFloorFilter {
  unsigned long belowSinceMs = 0;     // start of the current below-floor streak (0 = none)
  bool          lowConfirmed = false; // sustained low trusted as real until a read clears the floor
};

/**
 * Decide whether an EC reading is trusted.
 * A below-floor read is rejected until the low has lasted EC_IMPLAUSIBLE_CONFIRM_MS; from
 * then on every read is accepted until one clears the floor, so plain water can fill the
 * EC_SAMPLES window instead of being re-confirmed one read per window.
 */
EcFloorVerdict filterEcReading(float ec, unsigned long nowMs, EcFloorFilter& filter);
