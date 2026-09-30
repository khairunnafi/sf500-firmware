// =====================================================
// RELAY.CPP
// Relay GPIO control, timed relay, schedule check, serial commands
// =====================================================

#include "relay.h"
#include "logger.h"
#include "mqtt_handler.h"   // publishRelayStatus()
#include "cloud.h"           // logDeviceActivity(), isoNow()
#include "cellular.h"        // detectCellularModem() — CELLDETECT diagnostic
#include "globals.h"         // cellularCapable
#include "journal.h"         // journalAppend()
#include "sdcard.h"          // sdMounted()
#include "sensors.h"         // autoCycleActive()
#include <HTTPClient.h>

// =====================================================
// RELAY WRITE — sets GPIO, logs to Supabase, publishes MQTT
// =====================================================

unsigned long relayOnAtMs[2]  = {0, 0};
unsigned long relayOffAtMs[2] = {0, 0};

void writeRelay(uint8_t num, bool state)
{
  if (num < 1 || num > 2)
    return;

  uint8_t pin = (num == 1) ? RELAY1_PIN : RELAY2_PIN;
  digitalWrite(pin, state ? HIGH : LOW);
  if (state != relayStates[num - 1])
    (state ? relayOnAtMs : relayOffAtMs)[num - 1] = millis();
  relayStates[num - 1] = state;
  if (state)
    relayPausedMs[num - 1] = 0;   // switched on by anything: no longer paused

  const char *label = (num == 1) ? " (Dosing)" : " (Mixing)";
  LOGF("R%d%s -> %s\n", num, label, state ? "ON" : "OFF");

  // Echo the new state to the dashboard over whatever transport is live —
  // this is how a relay command gets confirmed and the card timer rendered.
  publishRelayStatus();

  // relay_metrics: buffer-then-drain through the SD journal when a card is
  // present (so it also accrues on cellular and through an outage); otherwise
  // the original WiFi-only direct POST, skipped during the offline debounce.
  StaticJsonDocument<160> doc;
  char relayId[10];
  sprintf(relayId, "relay_%02d", num);
  doc["device"]   = deviceName;
  doc["relay_id"] = relayId;
  doc["status"]   = state ? 1 : 0;
  String rec = isoNow();
  if (rec.length()) doc["recorded_at"] = rec;
  String payload;
  serializeJson(doc, payload);

  if (sdMounted() && journalAppend("relay_metrics", payload))
    return;

  if (WiFi.status() == WL_CONNECTED && shouldTryUplink())
  {
    HTTPClient http;
    String url = String(SUPABASE_URL) + "/rest/v1/relay_metrics";
    if (http.begin(secureClient, url))
    {
      http.addHeader("Content-Type", "application/json");
      http.addHeader("apikey", SUPABASE_KEY);
      http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
      http.setTimeout(4000);   // was 15s — relay metrics are audit-only, don't block the loop
      http.POST(payload);
      http.end();
    }
  }
}

// =====================================================
// RELAY TIMERS — auto-off after duration expires
// =====================================================

void checkRelayTimers()
{
  unsigned long now = millis();

  for (int i = 0; i < 2; i++)
  {
    if (relayDurations[i] == 0 || relayTimers[i] == 0)
      continue;

    unsigned long elapsed = now - relayTimers[i];
    unsigned long total   = relayDurations[i] * 1000UL;

    // Debug every 10 seconds
    static unsigned long lastDebug[2] = {0, 0};
    if (now - lastDebug[i] >= 10000)
    {
      // Guard against underflow before printing remaining time
      unsigned long remaining = (elapsed < total) ? (total - elapsed) / 1000 : 0;
      LOGF("R%d timer: %lus remaining\n", i + 1, remaining);
      lastDebug[i] = now;
    }

    if (elapsed >= total)
    {
      bool wasAuto = relayTimerAuto[i];
      relayDurations[i] = 0;
      relayTimers[i]    = 0;
      relayTimerAuto[i] = false;
      writeRelay(i + 1, false);
      LOGF("R%d timer expired\n", i + 1);
      // One row per finished manual/scheduled timer, written by the device so it
      // exists exactly once whether zero or several dashboards are open.
      // Auto-dosing's own timers are logged by the dosing state machine instead.
      if (!wasAuto)
      {
        char msg[48];
        snprintf(msg, sizeof(msg), "Relay %d turned OFF (timer complete)", i + 1);
        logDeviceActivity("relay", msg);
      }
    }
  }

  if (r3Duration > 0 && r3Timer > 0)
  {
    unsigned long elapsed = now - r3Timer;
    unsigned long total   = r3Duration * 1000UL;

    static unsigned long lastDebugR3 = 0;
    if (now - lastDebugR3 >= 10000)
    {
      unsigned long remaining = (elapsed < total) ? (total - elapsed) / 1000 : 0;
      LOGF("R3 timer: %lus remaining\n", remaining);
      lastDebugR3 = now;
    }

    if (elapsed >= total)
    {
      r3Duration = 0;
      r3Timer    = 0;
      writePlugRelay(false);
      LOGLN("R3 timer expired");
      logDeviceActivity("plug", "Plug turned OFF (timer complete)");
    }
  }
}

// =====================================================
// REFILL AUTO-CUTOFF — stops R3 the instant WL reaches the Refill threshold
// Runs every 1s from loop(), right after readSensors() refreshes sensors.wl.
// =====================================================

void checkRefillCutoff()
{
  if (!r3State) return;
  if (plugMode != "refill") return;
  if (!wlSensorFound || refillCutoffMm <= 0.0f) return;
  if (sensors.wl < refillCutoffMm) return;

  writePlugRelay(false);
  r3Duration = 0;
  r3Timer    = 0;
  logDeviceActivity("plug", "Refill stopped: water level reached 95%");
  publishRelayStatus("refill_complete");
}

// =====================================================
// SCHEDULE CHECK — triggers relay at configured time
// Bug fix: marker uses month+day+hour+min (no year) to avoid uint32 overflow
// =====================================================

void checkSchedules()
{
  if (scheduleCount == 0)
    return;

  time_t now = time(nullptr);
  if (now < 1000000000)
    return;

  struct tm ti;
  localtime_r(&now, &ti);

  // Unique per-minute key within a year: max = 12*1000000 + 31*10000 + 23*100 + 59 = 12,312,359
  uint32_t marker = (uint32_t)((ti.tm_mon + 1) * 1000000L
                               + ti.tm_mday   * 10000L
                               + ti.tm_hour   * 100L
                               + ti.tm_min);

  for (int i = 0; i < scheduleCount; i++)
  {
    Schedule &sch = schedules[i];

    if (!sch.enabled)                                   continue;
    if (!sch.days[ti.tm_wday])                          continue;
    if (sch.hour != (uint8_t)ti.tm_hour ||
        sch.minute != (uint8_t)ti.tm_min)               continue;
    if (lastTriggeredTime[i] == (unsigned long)marker)  continue;
    if (sch.relayNum < 1 || sch.relayNum > 3)           continue;

    if (sch.relayNum == 3)
    {
      if (!tasmotaPlugEnabled || r3Duration > 0) continue;

      if (plugMode == "refill" && wlSensorFound && refillCutoffMm > 0.0f && sensors.wl >= refillCutoffMm)
      {
        lastTriggeredTime[i] = (unsigned long)marker;
        logDeviceActivity("schedule", "Skipped Refill: water level already at 95%");
        continue;
      }

      if (plugMode == "fertigate" && ecSensorFound && fabs(sensors.ec - ecTarget) > FERTIGATE_EC_TOLERANCE)
      {
        lastTriggeredTime[i] = (unsigned long)marker;
        char msg[80];
        snprintf(msg, sizeof(msg), "Skip fertigation due to EC out of range (EC: %.2f mS/cm)", sensors.ec);
        logDeviceActivity("schedule", msg);
        continue;
      }

      LOGLNS("\n[SCHEDULE] " + sch.name);
      LOGF("  R3 (Plug) ON for %ds\n", sch.duration);
      lastTriggeredTime[i] = (unsigned long)marker;
      r3Duration = sch.duration;
      r3Timer    = millis();
      writePlugRelay(true);
      logDeviceActivity("schedule", (String("Schedule \"") + sch.name + "\": R3 ON for " + sch.duration + "s").c_str());
      continue;
    }

    int idx = sch.relayNum - 1;
    if (relayDurations[idx] > 0)
      continue;  // relay already running, skip

    // Don't take over a relay the running dosing cycle is driving (PRE_MIX runs
    // R2 with no timer, so the check above alone doesn't catch it).
    if (autoCycleActive() && (idx == 0 || autoMixing))
    {
      lastTriggeredTime[i] = (unsigned long)marker;
      logDeviceActivity("schedule", (String("Skipped \"") + sch.name + "\": auto-dosing cycle running on R" + sch.relayNum).c_str());
      continue;
    }

    LOGLNS("\n[SCHEDULE] " + sch.name);
    LOGF("  R%d ON for %ds\n", sch.relayNum, sch.duration);

    lastTriggeredTime[i]  = (unsigned long)marker;
    relayDurations[idx]   = sch.duration;
    relayTimers[idx]      = millis();
    relayTimerAuto[idx]   = false;
    writeRelay(sch.relayNum, true);
    logDeviceActivity("schedule", (String("Schedule \"") + sch.name + "\": R" + sch.relayNum + " ON for " + sch.duration + "s").c_str());
  }
}

// =====================================================
// SERIAL COMMANDS — for manual debug/testing
// =====================================================

void handleSerialCommands()
{
  if (!Serial.available())
    return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  String rawCmd = cmd;   // case preserved — needed for CELLAPN's argument
  cmd.toUpperCase();
  if (cmd.length() == 0)
    return;

  if (cmd == "R1ON")
    writeRelay(1, true);
  else if (cmd == "R1OFF")
    writeRelay(1, false);
  else if (cmd == "R2ON")
    writeRelay(2, true);
  else if (cmd == "R2OFF")
    writeRelay(2, false);
  else if (cmd == "ALLON")
  {
    writeRelay(1, true);
    delay(50);
    writeRelay(2, true);
  }
  else if (cmd == "ALLOFF")
  {
    writeRelay(1, false);
    delay(50);
    writeRelay(2, false);
  }
  else if (cmd == "PLUGON")
    writePlugRelay(true);
  else if (cmd == "PLUGOFF")
    writePlugRelay(false);
  else if (cmd == "WIFIINFO")
  {
    LOGLN("\n--- WiFi Info ---");
    if (WiFi.status() == WL_CONNECTED)
    {
      LOGLN("Status: Connected");
      LOGLNS("SSID:   " + WiFi.SSID());
      LOGLNS("IP:     " + WiFi.localIP().toString());
      LOGF("RSSI:   %d dBm\n", WiFi.RSSI());
    }
    else
    {
      LOGLN("Status: Disconnected");
    }
    wifiPrefs.begin("wifi", true);
    LOGLNS("Saved SSID: " + wifiPrefs.getString("ssid", "(none)"));
    wifiPrefs.end();
    LOGLN("-----------------\n");
  }
  else if (cmd == "RAINRESET")
  {
    if (!rainSensorFound)
    {
      LOGLN("[RAINRESET] Rain sensor not found — skipping");
    }
    else
    {
      LOGF("[RAINRESET] Writing 0x5A to register 0 on ID %d…\n", rainSensorId);
      modbus.begin(rainSensorId, Serial1);
      delay(10);
      uint8_t result = modbus.writeSingleRegister(RAIN_REG_TIPS, 0x5A);
      if (result == modbus.ku8MBSuccess)
        LOGLN("[RAINRESET] Write OK — check next [RAIN] line, should drop to 0");
      else
        LOGF("[RAINRESET] Write failed (Modbus code 0x%02X)\n", result);
    }
  }
  else if (cmd == "CELLDETECT")
  {
    LOGLN("[Cellular] Probing modem (~11s if not present)...");
    cellularCapable = detectCellularModem();
    LOGF("[Cellular] Modem %s\n", cellularCapable ? "detected" : "not present");
  }
  else if (cmd == "CELLTEST")
  {
    // Bench diagnostic: bring up cellular and prove MQTT + Supabase ride over
    // it. Not the real fallback path — that's the loop() state machine.
    if (activeTransport == TRANSPORT_CELLULAR)
    {
      LOGLN("[Cellular] Already on cellular fallback — CELLTEST skipped");
    }
    else if (!cellularCapable && !(cellularCapable = detectCellularModem()))
    {
      LOGLN("[Cellular] No modem detected — CELLTEST aborted");
    }
    else if (connectCellularData(cellularApn.length() ? cellularApn.c_str() : "ansar"))
    {
      mqttClient.disconnect();
      mqttClient.setClient(cellularClient);
      String cid = "SF500_" + lastSix + "_celltest";
      if (mqttClient.connect(cid.c_str(), MQTT_USER, MQTT_PASS))
      {
        LOGLN("[Cellular] MQTT connected over cellular");
        mqttClient.publish(mqttTopicData.c_str(), "{\"celltest\":true}");
        LOGLN("[Cellular] Test publish sent");
      }
      else
      {
        LOGF("[Cellular] MQTT connect failed, state=%d\n", mqttClient.state());
      }

      // HTTPS-over-cellular: one direct Supabase GET (clear pass/fail signal),
      // then the same call through fetchDeviceConfig()'s transport branch.
      LOGLN("[Cellular] Testing Supabase over cellular (software TLS)...");
      String body;
      String testUrl = String(SUPABASE_URL) +
                       "/rest/v1/device_management?device=eq.sf500_" + lastSix +
                       "&select=device,auto_dosing";
      int hc = cellularSupabaseRequest("GET", testUrl, "", nullptr, nullptr, body);
      LOGF("[Cellular] Supabase HTTP %d, body: %s\n", hc, body.substring(0, 120).c_str());

      activeTransport = TRANSPORT_CELLULAR;
      fetchDeviceConfig();
      activeTransport = TRANSPORT_WIFI;

      // Restore the WiFi transport — loop() reconnects MQTT over it next tick.
      mqttClient.disconnect();
      mqttClient.setClient(espClient);
    }
  }
  else if (cmd == "CELLAPN" || cmd.startsWith("CELLAPN "))
  {
    // CELLAPN            -> show current APN
    // CELLAPN <apn>      -> set + persist to NVS (fallback arms within ~60s)
    // CELLAPN -          -> clear
    int sp = rawCmd.indexOf(' ');
    if (sp < 0)
    {
      LOGLNS(cellularApn.length() ? "[Cellular] APN: " + cellularApn
                                  : String("[Cellular] APN: (none)"));
    }
    else
    {
      String arg = rawCmd.substring(sp + 1);
      arg.trim();
      cellularApn = (arg == "-") ? String("") : arg;
      wifiPrefs.begin("cellular", false);
      wifiPrefs.putString("apn", cellularApn);
      wifiPrefs.end();
      LOGLNS(cellularApn.length() ? "[Cellular] APN set + saved: " + cellularApn
                                  : String("[Cellular] APN cleared"));
    }
  }
  else if (cmd == "SDFORMAT" || cmd == "SDFORMAT CONFIRM")
  {
    if (cmd != "SDFORMAT CONFIRM")
    {
      LOGLN("[SD.format] This ERASES the whole card and writes a fresh FAT32 FS.");
      LOGLN("[SD.format] Type exactly:  SDFORMAT CONFIRM   to proceed.");
    }
    else
    {
      LOGLN("[SD.format] Confirmed — starting.");
      bool ok = sdFormatFat32();
      LOGF("[SD.format] result: %s\n", ok ? "OK, card mounted" : "FAILED");
    }
  }
  else if (cmd == "CELLKILL")
  {
    LOGLN("[Cellular] Simulating link loss (modem radio OFF)");
    setModemRadio(false);
  }
  else if (cmd == "CELLOK")
  {
    LOGLN("[Cellular] Restoring modem radio");
    setModemRadio(true);
  }
  else if (cmd == "HELP")
  {
    LOGLN("\n--- Commands ---");
    LOGLN("R1ON/R1OFF   - Relay 1 (Dosing)");
    LOGLN("R2ON/R2OFF   - Relay 2 (Mixing)");
    LOGLN("ALLON/ALLOFF - All relays");
    LOGLN("PLUGON/PLUGOFF - Relay 3 (Tasmota Plug)");
    LOGLN("WIFIINFO     - WiFi status");
    LOGLN("RAINRESET    - Try resetting rain counter (test)");
    LOGLN("CELLDETECT   - Probe for the onboard 4G modem (test)");
    LOGLN("CELLTEST     - Bring up 4G + MQTT-over-cellular (test)");
    LOGLN("CELLAPN [x]  - Show/set/clear the persisted cellular APN");
    LOGLN("CELLKILL/CELLOK - Sim link loss on/off (modem radio, test)");
    LOGLN("SDFORMAT     - Wipe + FAT32-format the microSD (needs CONFIRM)");
    LOGLN("HELP         - This list");
    LOGLN("----------------\n");
  }
  else
  {
    LOGLNS("Unknown: " + cmd + " (type HELP)");
  }
}
