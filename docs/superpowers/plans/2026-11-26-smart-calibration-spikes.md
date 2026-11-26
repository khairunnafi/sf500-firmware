# Smart calibration spikes and pooling (v1.3.5) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Stop calibrations from spike-stopped doses and let short, capped test doses add up to one calibration, without losing the "pump not working" alarm.

**Architecture:** The calibration accept / pool / alarm / reject decision moves out of the response check in `src/sensors.cpp` into a pure function in a new `src/smart_cal.cpp` (no Arduino calls). `sensors.cpp` builds the inputs (it owns `millis()`, the water-in tracking and NVS), calls the function, and applies the result. The function is unit-tested under the existing `[env:native]` Unity setup.

**Tech Stack:** C++17, PlatformIO, Arduino on ESP32-S3, Unity for native tests.

**Spec:** `docs/superpowers/specs/2026-11-26-smart-calibration-spikes-design.md`

## Global Constraints

- Branch `fix/smart-calibration-spikes` (from `origin/dev`). No commit, push, PR or tag without the user's explicit words at the time. The `v1.3.5` tag push releases to every device.
- No AI attribution in commits or PRs. Commit messages follow the repo's style: one plain sentence, version in brackets on the release commit (for example `Dose rows carry the measured result; calibration fixes (v1.3.3)`).
- No em-dashes in new comments, logs or docs.
- Never make a dose longer: dose lengths, `EC_CEILING_MARGIN`, the headroom cap, `DOSE_ABORT_MARGIN` and mix/settle times are unchanged.
- Thresholds come from `src/config.h` unchanged: `DOSE_RESPONSE_THRESHOLD 0.02f`, `SMART_CAL_MIN_RISE 0.04f`, `SMART_RATE_MIN 0.0003f`, `SMART_RATE_MAX 0.02f`, `SMART_CAL_MAX_RETRIES 5`. Hard cap = `2 * SMART_CAL_MAX_RETRIES` (10) pooled doses.
- Alarm reason and text as today: `ALARM_REASON_SMART_CAL_FAILED`, `"Smart calibration failed after N attempts"`.
- Pool state is in RAM only. A reboot empties it (spec, "Left to the builder", default no).
- `FIRMWARE_VERSION "1.3.5"` (skipping 1.3.4).
- The repo has no formatter config or linter. Match the surrounding style (2-space indent, Allman braces in `sensors.cpp`) and treat a warning-free build of both environments as the lint step.

## Review Focus

1. **Stale pool after an operator toggle or a prediction miss.** A pool left from an earlier calibration session must not be added to a new one. Expect: the pool is emptied in `AUTO_IDLE` and in `markSmartUncalibrated()`. Covered by the Task 2 review checklist (not unit-testable; it lives in `sensors.cpp`).
2. **Slow drift that looks like a small response forever.** Each dose rises by 0.005, so the pooled rise passes 0.02 but the pooled rate stays below `SMART_RATE_MIN`. Expect: an alarm at 10 pooled doses, never endless pooling. Covered by test `test_slow_drift_alarms_at_hard_cap` (Task 1).
3. **No measured pump time.** `onSeconds` is 0. Expect: never accepted, no crash, no division result stored. Covered by test `test_zero_seconds_never_accepts` (Task 1).
4. **Stabilise timeout during calibration** (`sensors.cpp:1451-1463`). This path keeps counting `calRetryCount` and alarming at 5 as today. It does not touch the pool. Expect: unchanged behaviour. Covered by the Task 2 review checklist.
5. **Deferred doses** (stored-rate dose while uncalibrated). These are never pooled and never count toward the calibration alarm. A rise below 0.02 still goes to the ineffective-dose counter. Covered by test `test_deferred_dose_is_not_pooled` (Task 1).

---

### Task 1: Pure calibration decision with tests

**Files:**
- Create: `src/smart_cal.h`
- Create: `src/smart_cal.cpp`
- Create: `test/test_smart_cal/test_smart_cal.cpp`
- Create: `test/native_shim/config_secrets.h` (empty stand-in so `config.h` compiles natively; the real file is gitignored and generated in CI)
- Modify: `platformio.ini` `[env:native]` `build_src_filter`: add `+<smart_cal.cpp>`

**Interfaces:**
- Consumes: macros from `src/config.h` listed in Global Constraints.
- Produces (used by Task 2):

```cpp
enum class CalibrationOutcome : uint8_t {
  Accepted,        // single dose calibrated; rate in decision.rate
  AcceptedPooled,  // pool calibrated; rate in decision.rate, dose count in decision.pooledDoses
  Pooled,          // added to the pool, waiting for more
  Inconclusive,    // nothing stored, nothing counted; decision.reason says why
  NoResponse,      // deferred dose with rise < DOSE_RESPONSE_THRESHOLD (caller's ineffective counter handles it)
  Alarm            // pump not raising EC; caller raises ALARM_REASON_SMART_CAL_FAILED
};

struct CalibrationPool {            // value-initialised = empty
  float         startEc = 0.0f;     // preDoseEc of the first pooled dose
  float         seconds = 0.0f;     // summed measured pump on-time
  unsigned long startMs = 0;        // cycleStartMs of the first pooled dose
  uint8_t       doses   = 0;        // 0 = empty
};

struct CalibrationDose {
  float         preDoseEc;
  float         ecAfter;                   // ecAverage at the response check
  float         onSeconds;                 // measured on-time (sensors.cpp calSecs)
  unsigned long cycleStartMs;
  bool          isCalibrationDose;         // smartCalPhase; false = deferred dose
  bool          stoppedEarly;              // lastDoseAborted
  bool          waterAddedSinceDose;       // waterAddedSince(cycleStartMs, now)
  bool          waterAddedSincePoolStart;  // waterAddedSince(pool.startMs, now); ignored when pool empty
};

struct CalibrationDecision {
  CalibrationOutcome outcome;
  float              rate;         // set for Accepted / AcceptedPooled
  float              rise;         // dose rise, or pooled rise for Pooled / AcceptedPooled / Alarm
  uint8_t            pooledDoses;  // pool size after this dose (before any reset)
  const char*        reason;       // set for Inconclusive
};

/** Decide what a finished calibration-candidate dose means. Updates pool in place. */
CalibrationDecision decideCalibration(const CalibrationDose& dose, CalibrationPool& pool);
```

**Decision rules** (evaluate in this order; this is the algorithm the tests pin):

1. `stoppedEarly`: Inconclusive, reason `"dose stopped early"`. Pool untouched.
2. `waterAddedSinceDose`: empty the pool. Inconclusive, reason `"water added recently"`.
3. Pool not empty and `waterAddedSincePoolStart`: empty the pool, then continue with this dose.
4. `rise = ecAfter - preDoseEc`. If `rise >= SMART_CAL_MIN_RISE`: empty the pool. Accepted if `onSeconds > 0` and `rise / onSeconds` is within `[SMART_RATE_MIN, SMART_RATE_MAX]`; otherwise Inconclusive, reason `"rate out of range"`.
5. Deferred dose (`!isCalibrationDose`) with a smaller rise: Inconclusive, reason `"rise too small to calibrate"` if `rise >= DOSE_RESPONSE_THRESHOLD`, else NoResponse. Pool untouched.
6. Calibration dose with a smaller rise: add it to the pool (`startEc`/`startMs` from this dose if the pool is empty, `seconds += onSeconds`, `doses++`). Then `pooledRise = ecAfter - pool.startEc`:
   - AcceptedPooled if `pooledRise >= SMART_CAL_MIN_RISE`, `pool.seconds > 0`, and `pooledRise / pool.seconds` is in range. Report `pooledDoses`, then empty the pool.
   - Alarm if `doses >= SMART_CAL_MAX_RETRIES` and `pooledRise < DOSE_RESPONSE_THRESHOLD`, or if `doses >= 2 * SMART_CAL_MAX_RETRIES`.
   - Otherwise Pooled. A pooled rate out of range keeps pooling, so the hard cap still ends it.

- [ ] **Step 1: Set up the native toolchain.** PlatformIO and a host C++ compiler are not installed on this machine (checked: no `pio`, no `g++`). Ask the user before installing either. Proposed: `pip install platformio` and a MinGW-w64 build (for example `winget install BrechtSanders.WinLibs.POSIX.UCRT`). Done when `pio --version` and `g++ --version` both print a version.

- [ ] **Step 2: Write the failing tests** in `test/test_smart_cal/test_smart_cal.cpp`, in the style of `test/test_persist/test_persist.cpp` (`setUp`/`tearDown`, `UNITY_BEGIN`/`RUN_TEST`/`UNITY_END` in `main`). Add a helper `calibrationDose(pre, after, secs)` that returns a completed calibration dose with all flags false and `cycleStartMs` 1000. Values are from the 25 and 26 Nov Saido log.

| Test | Input | Assertions |
|---|---|---|
| `test_stopped_dose_is_inconclusive` | pool holds 1 dose; dose 1.40 to 1.592, 14 s, `stoppedEarly` | Inconclusive, reason `"dose stopped early"`, `pool.doses == 1` |
| `test_capped_doses_pool_to_calibration` | (0.98, 0.998, 28), (1.00, 1.015, 28), (1.01, 1.028, 27) | Pooled, Pooled, then AcceptedPooled with `pooledDoses == 3`, `rate` within 0.0004 to 0.0009, `pool.doses == 0` |
| `test_dry_concentrate_alarms_after_five` | five doses of (1.00, 1.00, 27) | first four Pooled, fifth Alarm, `pooledDoses == 5` |
| `test_noise_alarms_by_hard_cap` | pre 1.00, after alternating 1.01 / 0.99, 27 s | Alarm on or before dose 10, never Accepted or AcceptedPooled |
| `test_slow_drift_alarms_at_hard_cap` | dose i (0-based): pre `1.00 + 0.005*i`, after `pre + 0.005`, 27 s | doses 1 to 9 Pooled, dose 10 Alarm |
| `test_normal_single_calibration_accepted` | (1.00, 1.051, 25) | Accepted, `rate` within 0.0001 of 0.00204, `pool.doses == 0` |
| `test_refill_during_pool_clears_pool` | (0.98, 0.998, 28), then (0.90, 0.915, 28) with `waterAddedSincePoolStart` | Pooled; `pool.doses == 1`; `pool.startEc` within 0.001 of 0.90 |
| `test_water_since_dose_is_inconclusive` | pool holds 1 dose; (1.00, 1.05, 25) with `waterAddedSinceDose` | Inconclusive, reason `"water added recently"`, `pool.doses == 0` |
| `test_single_rate_out_of_range` | (1.00, 1.05, 2) | Inconclusive, reason `"rate out of range"` |
| `test_deferred_dose_is_not_pooled` | deferred (1.00, 1.03, 40), then deferred (1.00, 1.01, 40) | Inconclusive `"rise too small to calibrate"`, then NoResponse; `pool.doses == 0` both times |
| `test_zero_seconds_never_accepts` | (1.00, 1.05, 0), then five of (1.00, 1.01, 0) | first Inconclusive `"rate out of range"`; the rest never Accepted or AcceptedPooled |

- [ ] **Step 3: Run the tests to see them fail.** Run `pio test -e native -f test_smart_cal`. Expected: compile failure, `smart_cal.h` not found.

- [ ] **Step 4: Implement `decideCalibration` in `src/smart_cal.cpp`,** following the decision rules above, plus the header with the Interfaces block and docstrings. Write a small `isRateInRange(float rise, float seconds)` helper, used by rules 4 and 6, that returns false when `seconds <= 0`. Add the shim header and the `build_src_filter` entry.

- [ ] **Step 5: Run the tests to see them pass.** Run `pio test -e native`. Expected: all `test_smart_cal` tests PASS, and `test_journal` and `test_persist` still PASS.

- [ ] **Step 6: Commit (only after the user says to commit).**

```bash
git add src/smart_cal.h src/smart_cal.cpp test/test_smart_cal/test_smart_cal.cpp test/native_shim/config_secrets.h platformio.ini
git commit -m "Smart calibration decision as a pure function with tests from the Saido log"
```

---

### Task 2: Use the decision in the response check

**Files:**
- Modify: `src/sensors.cpp`
  - include `smart_cal.h`
  - declare `static CalibrationPool calibrationPool;` above `markSmartUncalibrated()` (around line 265)
  - `markSmartUncalibrated()` (265-272): add `calibrationPool = {};`
  - `AUTO_IDLE` (next to `calRetryCount = 0;`, line 1038): add `calibrationPool = {};`
  - response check, calibration block (1547-1634): replace the block

**Interfaces:**
- Consumes: `decideCalibration`, `CalibrationDose`, `CalibrationPool`, `CalibrationOutcome` from Task 1.
- Produces: no new public symbols.

- [ ] **Step 1: Replace the acceptance logic.** Keep `deferredDose`, `calCandidate`, `planned` and `calSecs` as they are (lines 1564-1567). When `calCandidate`, build a `CalibrationDose` from:

| Field | Source |
|---|---|
| `preDoseEc` | `preDoseEC` |
| `ecAfter` | `ecAverage` |
| `onSeconds` | `calSecs` |
| `cycleStartMs` | `cycleStartMs` |
| `isCalibrationDose` | `smartCalPhase` |
| `stoppedEarly` | `lastDoseAborted` |
| `waterAddedSinceDose` | `waterAddedSince(cycleStartMs, now)` |
| `waterAddedSincePoolStart` | `calibrationPool.doses > 0 && waterAddedSince(calibrationPool.startMs, now)` |

Then call `decideCalibration`. Delete the old `calReject` / `calAccepted` computation, and map the outcome as follows:
- **Inconclusive:** `calReject = decision.reason`. The existing `calInconclusive` counter, row suffix and LOG line stay as they are.
- **Pooled:** row suffix `", calibration pooled (" + n + " doses, rise " + rise(3dp) + ")"`, plus a LOG line.
- **Accepted / AcceptedPooled:** the existing store block (lines 1603-1618), with `ecRiseRate = decision.rate`.
  - `wlDropRate` and `wlAtCal` use the current dose's `wlBeforeCal` and `calSecs`, as today.
  - Reset `calInconclusive`.
  - The activity message for pooled is `"Smart dosing calibrated (pooled %u doses): ec_rate=%.5f rise=%.3f mS/cm"`, which fits the existing 96-byte `calMsg`. Single doses keep today's text.
- **Alarm:** after the row is flushed, `triggerAlarm("Smart calibration failed after " + String(decision.pooledDoses) + " attempts", ALARM_REASON_SMART_CAL_FAILED); return;`
- **NoResponse:** nothing here. The existing ineffective-dose code below (line 1649 on) handles it unchanged.

Remove the response-path `calRetryCount++` and its alarm (lines 1620-1632). The stabilise-timeout path (1451-1463) keeps its own.

- [ ] **Step 2: Update the comments.**
  - Rewrite the "Calibration acceptance" and P9 comment (1553-1562) in two or three plain sentences.
    - Why a stopped dose is never a calibration: the stop was caused by a probe spike, and on 25 Nov 03:41 that stored a rate 19x too high.
    - Why short capped doses are pooled.
    - That the alarm stays for zero pooled response.
  - Keep the deferred-dose paragraph, edited to say deferred doses are not pooled.

- [ ] **Step 3: Build both environments.**
  - Copy `src/config_secrets.example.h` to `src/config_secrets.h` if it is missing. It is gitignored; never commit it.
  - Run `pio run -e esp32-s3-devkitm-1`, then `pio test -e native`.
  - Expected: firmware SUCCESS with no new warnings from `sensors.cpp` or `smart_cal.cpp`; all native tests PASS.

- [ ] **Step 4: Review checklist (by reading the diff).**
  - The pool is emptied in `AUTO_IDLE` and `markSmartUncalibrated()` (Review Focus 1).
  - The timeout path is unchanged (Review Focus 4).
  - `wasCalPhase` still guards the ineffective counter, so calibration doses never reach it.
  - No dose-length code changed (`git diff` shows nothing between lines 1159 and 1241 or in the DOSING state).

- [ ] **Step 5: Commit (only after the user says to commit).**

```bash
git add src/sensors.cpp
git commit -m "Ignore spike-stopped doses for calibration and pool short test doses"
```

---

### Task 3: Version 1.3.5 and release

**Files:**
- Modify: `src/config.h:177` to `#define FIRMWARE_VERSION "1.3.5"`
- Add: the design doc and this plan (`docs/superpowers/...`), only if the user wants them committed.

- [ ] **Step 1: Bump the version, then rebuild.** Run `pio run -e esp32-s3-devkitm-1`. Expected: SUCCESS.
- [ ] **Step 2: Commit (only after the user says to commit).** `git commit -m "Calibration ignores stopped doses and pools short test doses (v1.3.5)"`
- [ ] **Step 3: Pull requests (only after the user says to push).**
  - Push the branch and open a PR into `dev`.
  - After it merges, open a PR from `dev` into `main`, as with PR #39.
  - `gh` is not installed, so the PRs are opened on github.com unless the user installs it.
- [ ] **Step 4: Release (only after the user's explicit sign-off at that moment).**
  - `git tag v1.3.5` on the merged `main`, then `git push origin v1.3.5`.
  - Expected: the "Build and Release Firmware" Action passes, and `firmware-v1.3.5.bin` appears in both `sf500-firmware` and `sf500-firmware-releases` releases.
  - If the "Publish to OTA distribution repo" step fails, `OTA_RELEASES_TOKEN` is the suspect and devices will not update.
- [ ] **Step 5: Watch Saido for about 3 evenings** against the spec's pass criteria:
  - no calibration from a stopped dose;
  - no `Smart calibration failed` after the 18:00 refill;
  - no `EC high`;
  - prediction error rows within about 30%.
