# SF500 Firmware

ESP32-S3 firmware for the SF500 modular hydroponic auto-dosing controller.

The firmware runs on an ESP32-S3 (PlatformIO, Arduino framework). It reads Modbus sensors over RS485, doses nutrients automatically, drives two pump relays and a Tasmota smart plug, and talks to the SF500 dashboard through MQTT and Supabase. It keeps working through WiFi and cellular outages when a microSD card is fitted.

This README explains how the firmware works. Every section has a diagram. The diagrams are single-file HTML sources in [`docs/diagrams/`](docs/diagrams/) with a PNG next to each one.

## Contents

1. [How the firmware is organised](#1-how-the-firmware-is-organised)
2. [Boot sequence](#2-boot-sequence)
3. [Sensors](#3-sensors)
4. [Connectivity](#4-connectivity)
5. [Offline storage](#5-offline-storage)
6. [Auto-dosing](#6-auto-dosing)
7. [Smart plug](#7-smart-plug)
8. [Relays and remote control](#8-relays-and-remote-control)
9. [Build and flash](#9-build-and-flash)

---

## 1. How the firmware is organised

There are no RTOS tasks. Everything runs on the single Arduino loop task (20 KB stack) as a cooperative scheduler. Each job keeps its own timestamp and runs when its interval is up. Nothing in the loop may block for long, because a slow call delays every other job. A 60 s hardware watchdog resets the board if the loop ever stalls.

![Main loop](docs/diagrams/main-loop.png)

The loop has two halves. The control plane (sensors, refill cutoff, auto-dosing, schedules, sensor upload) runs on every pass as soon as a configuration is loaded, online or not. The cloud tasks only run when there is an uplink and the device is registered.

| Job | Interval |
|---|---|
| Sensor read, refill cutoff, auto-dosing | 1 s |
| Schedule check | 1 s |
| Sensor upload to `sensor_metrics` | 5 min |
| Clock snapshot to SD/NVS | 5 min |
| Device status heartbeat | 30 s |
| Config fetch from `device_management` | 10 s |
| Schedule fetch | 60 s |
| Plug state poll (HTTP plug only) | 10 s |
| SD journal backfill | 3 s between batches |
| OTA check | 6 h |

## 2. Boot sequence

`setup()` prepares the hardware, tries the saved WiFi credentials for up to 15 s, and then either brings the device online or falls back to the configuration mirrored on the SD card and in NVS.

![Boot sequence](docs/diagrams/boot-sequence.png)

- Three power cycles in quick succession force the setup portal open, because the board has no button.
- `bringOnline()` runs once per boot on whichever transport comes up first, WiFi or cellular. If registration fails it is retried every 30 s from the loop.
- With no uplink and no local mirror the device waits. With a local mirror it starts in the `OFFLINE_AUTONOMOUS` run state and dosing and schedules run from the stored values.

## 3. Sensors

### Detection

`initSensors()` scans the RS485 bus at boot and again whenever the Admin panel sends a rescan.

![Sensor detection](docs/diagrams/sensor-detection.png)

| Sensor | Modbus ID | Notes |
|---|---|---|
| EC | 3, then 3 to 5 | default ID first, range scan as fallback |
| Water level | 13 to 15 | all three IDs are always probed |
| Ambient | 20 to 22 | direct or through the LoRa bridge |
| Rain | 30 | through the LoRa bridge |
| Weather station (MET) | 35 | fixed ID, three attempts |

- The lowest water-level ID is the primary tank. It drives auto-dosing, the minimum-level gate and the refill cutoff. Up to two more tanks are display and alarm only.
- A single missed probe below the highest hit is retried once, so one bad read cannot promote a different tank to primary.
- A rescan is ignored while a dose cycle is running.
- The log line `Sensor init: EC(ID=3) WL(ID=13,14) ...` is parsed by the database trigger `trg_sync_direct_sensors` to register the sensors. Do not change its format without updating the trigger.

### Reading and upload

![Sensor read and upload](docs/diagrams/sensor-upload.png)

- EC below 0.05 mS/cm is treated as a probe or wiring fault and the last good value is kept. If the low reading lasts 120 s it is accepted as real, because a plain-water refill can legitimately dilute the tank.
- The EC average is a rolling 30-sample window. It is the value auto-dosing decides on.
- Every read is published to MQTT `sf500/{lastSix}/data`.
- Every 5 min the readings are written as `sensor_metrics` rows with their capture time. With an SD card they go to the journal. Without one they are posted directly if the uplink is up, and dropped if not.

## 4. Connectivity

### WiFi and cellular

WiFi is the preferred transport. Boards with the onboard 4G modem and a configured APN fall back to cellular. A board without a modem skips the cellular steps.

![WiFi and cellular transport](docs/diagrams/wifi-cellular-transport.png)

- Reconnecting never blocks the loop. It restarts the association every 20 s and power-cycles the radio every 120 s.
- Cellular is tried after WiFi has been down for 30 s.
- On cellular, WiFi is retried every 5 min and the device switches back once WiFi has stayed up for 15 s.
- The cellular link is checked every 20 s. If the modem reports the session gone, or MQTT has been unreachable for 3 min (a zombie session), the link is dropped after 40 s and rebuilt.
- The setup portal opens at once when there are no saved credentials. With saved credentials it is a last resort, only after 180 s down and at least one radio power-cycle with no cellular available. An auto-opened portal closes when cellular takes over.

### Run state

The run state is for observability and for gating network calls, so a dead backend can never stall the control loop.

![Run state](docs/diagrams/run-state.png)

- Two consecutive REST failures mark the uplink down. While down, one REST probe is allowed per minute.
- A successful REST call or a live MQTT connection marks the uplink up again.

## 5. Offline storage

When a microSD card is fitted, telemetry is written to a journal first and replayed later. Dosing, schedules and config keep running from the SD/NVS mirror during an outage.

![SD journal and backfill](docs/diagrams/sd-journal.png)

- The journal is `/buffer/pending.ndjson` with a read offset file. It holds `sensor_metrics`, `activity_log` and `relay_metrics` rows.
- Backfill sends 8 rows per batch, at most every 3 s, and stays idle during the dose pump phases.
- A 4xx response drops the row and moves on, except 408 and 429, which are retried. A 5xx or network error pauses the batch and retries on the next tick.
- The journal is compacted once the offset passes 512 KB. The hard cap is 256 MB. Past it, the oldest sensor rows are dropped first and audit rows are kept.
- Replayed rows keep their real capture time in `recorded_at`.
- Known gap: delivery is at least once and there is no idempotency key, so a row whose POST succeeded but timed out can be sent twice.
- Provisioning needs an 8 GB or larger industrial FAT32 card. See [`docs/microsd-provisioning.md`](docs/microsd-provisioning.md).

## 6. Auto-dosing

Auto-dosing keeps EC near the target by running the dosing pump (relay 1) and, optionally, the mixing pump (relay 2). The settings come from `device_management` and are polled every 10 s. Changing `auto_dosing` or `ec_target` resets the state machine to idle.

### State machine

![Auto-dosing states](docs/diagrams/auto-dosing-states.png)

| State | What happens | Duration |
|---|---|---|
| IDLE, startup wait | counters reset, warm-up | 60 s |
| SAMPLING | build the 30-sample average and decide whether to dose | continuous |
| PRE_MIX | mixing pump only (mixing mode) | 15 s |
| DOSING | dosing pump runs, aborts if EC exceeds target + 0.05 | dose time |
| POST_MIX | mixing pump keeps running (mixing mode) | 30 s |
| COOLDOWN | let the tank mix | 120 s, or 60 s with mixing |
| STABILISING | skip 15 readings (10 with mixing), then check the average | 180 s limit |
| ALARM | relay 1 forced off, waits for a reset | until reset |

### When it doses

![When to dose](docs/diagrams/dose-decision.png)

- The ceiling is target + 0.30. Above it, dosing is held and the alarm fires after 30 min.
- The dose line is target − 0.10, in both fixed-time and smart dosing.
- A manual relay 1 timer, or a water level below the configured minimum, skips the tick without an alarm.

### Checking the result

After settling, the firmware compares the new average with the pre-dose EC.

![Dose response check](docs/diagrams/dose-response.png)

- A rise below 0.02 mS/cm counts as an ineffective dose. Three in a row, or five in total, raise the alarm.
- Three in a row is forgiven when the whole streak still raised EC by 0.02 or more, because gains shrink near the target.
- If the plug refill ran during the cycle, or the water level jumped by 10 mm or more, the check is skipped and no counter changes. The incoming water diluted the tank, not the dose.
- If settling takes longer than 180 s the cycle counts as an ineffective dose with no data.

### Smart dosing

With smart dosing on, the firmware learns how fast EC rises per second of pump time, then sizes each dose from the remaining deficit.

![Smart dosing](docs/diagrams/smart-dosing.png)

- The calibration dose lasts at least 60 s (or `dosing_time` if longer) and is capped to 70% of the headroom below the ceiling once a rate exists.
- Calibration is deferred when the capped dose would rise less than 0.04, or when water was added in the last 15 min.
- A calibration is accepted when the rise is at least 0.04, the rate is between 0.0003 and 0.02 mS/cm per second, and no water was added. The rate and the water level at calibration are saved to NVS and survive reboots.
- A computed dose is `deficit / rate` (times 0.7 while a deferred recalibration is pending), scaled by the current water level over the level at calibration (at most 1.5 times), and limited to 5 to 300 s.
- If a computed dose misses its predicted rise by more than 30%, the rate is marked untrusted and the next dose recalibrates.
- Five failed calibrations raise the alarm.

### Alarms and recovery

![Auto-dosing alarm and recovery](docs/diagrams/auto-dosing-alarm.png)

- `No EC response` clears by itself when a refill finishes (plug off for 15 s with the water level above the minimum) or when the water level rises by 10 mm.
- `No usable EC data` clears by itself once a full window of good samples is back.
- The other alarms (ceiling hold and failed calibration) are reset by toggling auto-dosing off and on from the dashboard, or with the `reset_auto_dosing` device command.
- The dosing row in `activity_log` keeps the `Auto-dose:` or `Smart-dose` prefix. The database trigger `handle_auto_dosing_alarm()` uses it to clear the open alarm.

## 7. Smart plug

Relay 3 is a Tasmota smart plug, normally used to refill the tank or to run a fertigation line. The mode comes from `tasmota_plug_mode`.

![Smart plug refill and fertigate](docs/diagrams/smart-plug.png)

- Refill: the start is refused when the primary tank is already at 95% of its configured capacity, and the plug is switched off the moment it reaches 95%.
- Fertigate: the start is skipped unless EC is within 0.10 mS/cm of the target.
- Custom: no guard, the schedule or command runs as asked.
- The plug is driven by MQTT (`cmnd/` and `stat/` topics) or, when `tasmota_plug_host` is set, by local HTTP. HTTP exists for sites whose network blocks outbound MQTT.
- The command carries a `PulseTime`, so the plug switches itself off even if the ESP32 reboots mid-run.
- A refill during a dose cycle makes the dose response check skip, and the 15 min quiet period stops a calibration from using a tank that was just topped up.

## 8. Relays and remote control

### Schedules and timers

![Relay schedules and timers](docs/diagrams/relay-schedules.png)

- A schedule fires once per matching minute. Relays 1 and 2 are never taken over from a running dose cycle, and the skip is logged.
- Every start sets a timer. `checkRelayTimers()` runs on every pass and switches the relay off when the duration ends.
- Every relay change publishes `relay_status` (retained, with a Last Will that clears it on an ungraceful disconnect) and writes a `relay_metrics` row.

### MQTT commands

All topics are under `sf500/{lastSix}/`.

![MQTT commands](docs/diagrams/mqtt-commands.png)

| Topic | Direction | Purpose |
|---|---|---|
| `data` | device to dashboard | live readings, WiFi and cellular info, SD state, auto-dosing state |
| `relay_update` | dashboard to device | relay on and off, timers, pause and resume |
| `relay_status` | device to dashboard | current relay states and timer end |
| `wifi_cmd` | dashboard to device | `forget` or `portal` |
| `device_cmd` | dashboard to device | `rescan` or `reset_auto_dosing` |

The MQTT callback only sets flags for the risky actions (forget, portal, rescan, alarm reset). The main loop acts on them after `mqttClient.loop()` returns, to avoid re-entrancy.

### OTA updates

![OTA update](docs/diagrams/ota-update.png)

- The check reads the latest release of the public `notmohdsaif/sf500-firmware-releases` repository.
- It only flashes a strictly newer version, so a bench build that is ahead of the last tag never downgrades itself.
- It runs over WiFi only. A cellular-only device never updates itself.
- It waits while a dose is in a pump phase, because the download blocks the loop for tens of seconds.
- Bump `FIRMWARE_VERSION` in `src/config.h` in the same commit as any firmware change you intend to release.

## 9. Build and flash

```bash
cp src/config_secrets.example.h src/config_secrets.h   # then fill in AP_PASSWORD and SUPABASE_KEY
pio run                      # build
pio run --target upload      # build and flash
pio device monitor           # serial monitor, 9600 baud
pio test -e native           # host-side unit tests
```

`src/config_secrets.h` is gitignored. Opening the serial port hard-resets the ESP32-S3, so a boot line right after you open the monitor is not a spontaneous reboot.

Serial commands: `R1ON`, `R1OFF`, `R2ON`, `R2OFF`, `PLUGON`, `PLUGOFF`, `ALLON`, `ALLOFF`, `WIFIINFO`, `CELLDETECT`, `CELLTEST`, `CELLAPN`, `RAINRESET`, `SDFORMAT` and `HELP`.

### Hardware

| Pin | Function |
|---|---|
| GPIO 18 (RX) / GPIO 17 (TX) | RS485 UART1 for Modbus sensors |
| GPIO 15 | Relay 1, dosing pump |
| GPIO 16 | Relay 2, mixing pump |

Board: `esp32-s3-devkitm-1`, 8 MB flash.

### Source map

| File | Responsibility |
|---|---|
| `main.cpp` | globals, `setup()`, `loop()`, transport state machine |
| `sensors.cpp` | Modbus scan and read, EC average, auto-dosing and smart dosing |
| `relay.cpp` | relay writes, timers, schedules, refill cutoff, serial commands |
| `mqtt_handler.cpp` | MQTT reconnect and callback, plug control over MQTT or HTTP |
| `cloud.cpp` | Supabase REST: registration, upload, config, schedules, activity log |
| `cellular.cpp` | 4G modem driver |
| `netstate.cpp` | run state and uplink health |
| `sdcard.cpp`, `journal.cpp`, `backfill.cpp`, `persist.cpp` | SD health, journal, replay, local config mirror |
| `ota.cpp` | OTA check and flash |
| `wifi_portal.cpp` | setup portal |

### Editing the diagrams

Each diagram is a self-contained HTML file in `docs/diagrams/` with inline SVG. Open it in a browser to review or edit. The PNG next to it is what this README embeds. After editing an HTML file, re-export its PNG at 2x scale.
