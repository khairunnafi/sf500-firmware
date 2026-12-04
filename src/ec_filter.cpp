#include "ec_filter.h"
#include "config.h"

EcFloorVerdict filterEcReading(float ec, unsigned long nowMs, EcFloorFilter& filter)
{
  if (ec >= EC_MIN_PLAUSIBLE)
  {
    filter = {};
    return EcFloorVerdict::Accept;
  }

  if (filter.lowConfirmed)
    return EcFloorVerdict::Accept;

  if (filter.belowSinceMs == 0)
  {
    filter.belowSinceMs = nowMs;
    return EcFloorVerdict::Reject;
  }

  if (nowMs - filter.belowSinceMs < EC_IMPLAUSIBLE_CONFIRM_MS)
    return EcFloorVerdict::Reject;

  filter.lowConfirmed = true;
  return EcFloorVerdict::ConfirmLow;
}
