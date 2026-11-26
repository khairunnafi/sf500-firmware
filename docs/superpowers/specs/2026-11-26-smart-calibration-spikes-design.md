# Smart calibration: ignore spike-stopped doses, pool short test doses (v1.3.5)

## Why

Saido Farm 2 (SF500-1078BC, v1.3.3) had two failures on 25 Nov 2026, traced in its
activity log and in `src/sensors.cpp`:

1. **03:25 to 03:52, overshoot.** EC probe readings spiked during doses (1.55 to 2.08
   while the tank average was 1.40), stopping doses early. Two of those stopped doses
   were accepted as calibrations (03:35 `ec_rate=0.00324`, 03:41 `ec_rate=0.01370`).
   The tank's real rate, measured 26 Nov 08:38, is `0.00072`, so the stored rate was
   19x too high. Repeated short doses took EC to 1.64.
2. **18:32 to 18:41, dosing stopped overnight.** After the 18:00 refill the 18:18 dose
   missed its prediction (0.700 vs 0.063) and the device went uncalibrated. Every
   calibration dose was then capped by the headroom cap, which assumes
   `SMART_RATE_MAX` (0.02), to 26 to 28 s. At the real rate that gives rises of
   0.014 to 0.018, below `DOSE_RESPONSE_THRESHOLD` (0.02), so each counted as a
   failure. Five failures raised `ALARM_REASON_SMART_CAL_FAILED`, which needs a manual
   reset. EC stayed near 1.0 until the reset at 08:25 on 26 Nov.

The cause of the probe spikes (probe near the dosing inlet, mixing) is inferred and
outside the firmware. This change stops the firmware from acting on the spikes'
consequences.

## Goals

- A dose stopped by `DOSE_ABORT_MARGIN` never becomes a stored calibration.
- A working pump on a slow tank can always finish calibrating, even when every test
  dose is capped short.
- A pump or concentrate failure still raises an alarm.

## Non-goals

- Changing dose lengths, the headroom cap, the abort margin, or mixing and settle times.
  Every change here only withholds or delays a decision; none makes a dose longer.
- Fixing probe placement or the daily refill schedule.

## Anti-goals

- A site whose concentrate runs out must not dose silently forever with no alarm.

## Approaches considered

| Approach | Trade-off | Decision |
|---|---|---|
| A. Count a small rise on a capped test dose as "inconclusive" | Unblocks slow tanks, but a dry concentrate tank never alarms | Rejected (breaks the anti-goal) |
| B. Base the cap on the stored rate instead of `SMART_RATE_MAX` | Longer test doses, real overshoot risk on fast tanks | Rejected (medium risk, all sites) |
| C. Pool consecutive short test doses into one measurement | Uses doses the device already runs; never doses more; alarm stays for zero response | **Chosen** |

Release route chosen by the user: "go with a v1.3.5 release" (publish to all devices,
accepting that Test@OFFICE's unpublished v1.3.4 build is overwritten).

## Design

### Change 1: a stopped dose is never a calibration

In the response check (`sensors.cpp` around line 1564), if the dose was stopped by the
abort margin (`lastDoseAborted`), the calibration candidate is rejected as
`"dose stopped early"`, whatever its rise. It counts as inconclusive: nothing stored,
`calRetryCount` unchanged, and it is not added to the pool (change 2). Its row reads
`calibration inconclusive (dose stopped early, #n)`.

Exception, added after the final code review: a stopped *test* dose whose tank-average rise
is below `DOSE_RESPONSE_THRESHOLD` counts as a failed attempt (`calRetryCount++`, alarm at
`SMART_CAL_MAX_RETRIES`), as in v1.3.3. Without it, a dead pump whose test doses are all
stopped by probe noise would test-dose forever with no alarm (the anti-goal). A real spike
dose still never calibrates. User decision: "go with your recommendation". The pool is also
emptied by a stopped dose, a deferred dose, a stabilise timeout and a pause in dosing, so it
only ever spans back-to-back test doses.

This reverses the intent of the P9 comment (lines 1553 to 1556), which made aborted
calibration doses usable by measuring their on-time. That comment is updated to say why.

### Change 2: pool consecutive test doses

New state, reset wherever `calRetryCount` is reset (IDLE, accepted calibration):

- `calPoolStartEC`: `preDoseEC` of the first pooled dose.
- `calPoolSecs`: summed measured on-time (`calSecs`) of pooled doses.
- `calPoolStartMs`: `cycleStartMs` of the first pooled dose.

A calibration dose (`smartCalPhase`) that completed (not stopped) and is not accepted on
its own is added to the pool. Then:

- **Pool accepted** when `ecAverage - calPoolStartEC >= SMART_CAL_MIN_RISE`, no water
  was added since `calPoolStartMs` (`waterAddedSince`), and the pooled rate
  `(ecAverage - calPoolStartEC) / calPoolSecs` is within `SMART_RATE_MIN` to
  `SMART_RATE_MAX`. It is stored exactly like a single-dose calibration and logged as
  `Smart dosing calibrated (pooled n doses): ec_rate=...`.
- **Water added** since the pool started: the pool is cleared and restarts with the
  next dose (a refill dilutes the reading).
- **Alarm** only when `calRetryCount` reaches `SMART_CAL_MAX_RETRIES` and the pooled
  rise is below `DOSE_RESPONSE_THRESHOLD`, which means the pump is not raising EC.
  Same alarm reason and text as today.
- Reaching `SMART_CAL_MAX_RETRIES` with a pooled rise between `DOSE_RESPONSE_THRESHOLD`
  and `SMART_CAL_MIN_RISE`: keep pooling (the pump demonstrably works) up to a hard cap
  of `2 * SMART_CAL_MAX_RETRIES` attempts, then alarm. This bounds the anti-goal case
  where noise looks like a small response.

Replayed against 25 Nov: pool starts at 18:32 (pre 0.98); after the 18:37 dose the
average is about 1.03, a pooled rise of about 0.05 over about 86 s, so a rate of about
0.0006, close to the real 0.00072. Dosing continues instead of alarming at 18:41.

### Testability

The accept / pool / alarm / reject decision moves into a pure function in a new
`src/smart_cal.h` / `src/smart_cal.cpp` (no Arduino calls), taking the dose result and
pool state and returning a decision. `sensors.cpp` calls it and applies the result.
Unit tests go in `test/test_smart_cal/` under the existing `[env:native]` Unity setup.

Test cases from real log data:

| Case | Input | Expected |
|---|---|---|
| 03:41 spike-stopped dose | aborted, rise 0.192, 14 s | rejected, nothing stored, retry count unchanged |
| 18:32 to 18:41 capped doses | rises 0.018, 0.015, 0.018, ... at 26 to 28 s | pooled calibration accepted by the 3rd dose, rate 0.0004 to 0.0009 |
| Dry concentrate | five capped doses, rise 0.000 each | alarm after 5, as today |
| Noise only | rises alternating +0.01 / -0.01 | alarm by the hard cap |
| Normal single calibration | 26 Nov 08:28, 25 s, rise 0.051 | accepted on its own, as today |
| Refill during pool | water added between doses | pool cleared, no calibration from it |

### Version and release

- `FIRMWARE_VERSION` to `"1.3.5"` (skipping 1.3.4, which is an unpublished build on
  Test@OFFICE).
- Merge to `dev`, then `main`, through the repo's usual pull requests. Tag `v1.3.5`;
  `.github/workflows/release.yml` builds and publishes to `sf500-firmware-releases`.
  The tag push needs explicit sign-off at the time.
- Rollback is a further release (v1.3.6); devices never install an older version.

### After release: pass criteria (Saido, about 3 evenings)

- No calibration stored from a stopped dose.
- No `Smart calibration failed` alarm after the 18:00 refill.
- No `EC high` alarm.
- Stored rate within about 30% of later doses' measured rate (prediction error rows).

## Left to the builder

- Exact names and signature of the pure decision function.
- Log wording beyond the rows named above.
- Whether pool state needs to survive a reboot (default: no; a reboot restarts
  calibration, as today).
