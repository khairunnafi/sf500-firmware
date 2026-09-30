// =====================================================
// CLOUD.CPP
// Supabase REST API + NTP time sync
// =====================================================

#include "cloud.h"
#include "logger.h"
#include "relay.h"
#include "sensors.h"    // autoCycleActive()
#include "mqtt_handler.h"
#include "cellular.h"   // cellularSupabaseRequest() — cellular-fallback transport
#include "persist.h"    // persistConfig() / persistSchedules() — local mirror for offline cold-start
#include "journal.h"    // journalAppend() — SD telemetry buffering
#include "sdcard.h"     // sdMounted()
#include <HTTPClient.h>

// ISO-8601 (+08:00) timestamp for `recorded_at` — the real capture time, so a
// row replayed from the SD journal after a long outage doesn't collapse to the
// reconnect instant. Empty string until the clock is valid.
String isoNow()
{
  return isoFromEpoch(time(nullptr));
}

// Same wall-clock rendering as isoNow(), but from an arbitrary epoch — used by
// backfill to stamp recorded_at on a journalled row that was buffered before
// the clock was valid (so isoNow() returned "" at append time). time(nullptr)
// is the true UTC epoch — NTP's configTime(8*3600,…) and the cellular NITZ
// path both set TZ=UTC-8 (POSIX sign inverted) so localtime_r() renders it as
// local +08:00 wall clock; that's what the hardcoded "+08:00" suffix assumes.
// Must use localtime_r, not gmtime_r (gmtime_r ignores TZ and produced a
// timestamp 8h behind the real capture time — D2 bug, "00:43Z" logged for a
// real 08:43). This still depends on TZ having been set by the time this
// runs — see persist.cpp's seedClockFromStore(), which now sets it too.
String isoFromEpoch(time_t t)
{
  if (t < 1000000000) return String();
  struct tm ti;
  localtime_r(&t, &ti);
  char b[30];
  sprintf(b, "%04d-%02d-%02dT%02d:%02d:%02d+08:00",
          ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
          ti.tm_hour, ti.tm_min, ti.tm_sec);
  return String(b);
}

// =====================================================
// NTP TIME SYNC
// =====================================================

void syncTimeWithNTP()
{
  const char *servers[] = {
    "pool.ntp.org", "time.google.com",
    "time.cloudflare.com", "time.windows.com"
  };

  LOGLN("Syncing NTP...");

  for (int s = 0; s < 4; s++)
  {
    configTime(8 * 3600, 0, servers[s]);

    for (int i = 0; i < 20; i++)
    {
      time_t now = time(nullptr);
      if (now > 1000000000)
      {
        struct tm ti;
        localtime_r(&now, &ti);
        LOGF("NTP OK: %04d-%02d-%02d %02d:%02d:%02d\n",
             ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
             ti.tm_hour, ti.tm_min, ti.tm_sec);
        noteNtpSynced();   // real time now — clear the coarse-clock approx flag
        return;
      }
      delay(500);
    }
  }

  LOGLN("NTP FAILED");
}

// =====================================================
// DEVICE REGISTRATION
// =====================================================

void registerDevice()
{
  if (!shouldTryUplink()) return;
  String url = String(SUPABASE_URL) + "/rest/v1/device_management?device=eq." + deviceName;

  int    code;
  String response;

  if (activeTransport == TRANSPORT_CELLULAR)
  {
    code = cellularSupabaseRequest("GET", url, "", nullptr, nullptr, response);
  }
  else
  {
    HTTPClient http;
    if (!http.begin(secureClient, url))
      return;
    http.addHeader("apikey", SUPABASE_KEY);
    http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
    http.setTimeout(15000);
    code = http.GET();
    if (code == 200)
      response = http.getString();
    http.end();
  }
  LOGF("[REG] HTTP code: %d\n", code);
  noteUplinkResult(code == 200);

  if (code == 200)
  {
    LOGLNS("[REG] Response: " + response.substring(0, 80));

    if (response == "[]" || response.length() < 5)
    {
      // New device — register it
      String regUrl = String(SUPABASE_URL) + "/rest/v1/device_management";

      StaticJsonDocument<256> doc;
      doc["device"]   = deviceName;
      doc["mac"]      = deviceMAC;
      doc["status"]   = "online";
      doc["location"] = "Auto-registered";
      doc["sensor"]   = serialized("{}");

      String payload;
      serializeJson(doc, payload);

      int    pcode;
      String perr;
      if (activeTransport == TRANSPORT_CELLULAR)
      {
        pcode = cellularSupabaseRequest("POST", regUrl, payload, "application/json",
                                        "return=representation", perr);
      }
      else
      {
        HTTPClient http;
        if (!http.begin(secureClient, regUrl))
          return;
        http.addHeader("Content-Type", "application/json");
        http.addHeader("apikey", SUPABASE_KEY);
        http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
        http.addHeader("Prefer", "return=representation");
        pcode = http.POST(payload);
        perr  = http.getString();
        http.end();
      }
      LOGF("[REG] POST code: %d\n", pcode);
      if (pcode != 200 && pcode != 201 && pcode != 409)
        LOGLNS("[REG] POST failed: " + perr.substring(0, 120));
      isRegistered = (pcode == 200 || pcode == 201 || pcode == 409);
    }
    else
    {
      isRegistered = true;
    }
  }

  if (isRegistered)
    LOGLN("Device registered");
}

// =====================================================
// SENSOR CONFIG UPLOAD
// Bug fix: use createNestedObject for ArduinoJson v6
// =====================================================

void uploadSensorConfig()
{
  if (!ecSensorFound && !wlSensorFound && !ambSensorFound && !rainSensorFound && !metSensorFound)
    return;
  if (!shouldTryUplink()) return;

  String url = String(SUPABASE_URL) + "/rest/v1/device_management?device=eq." + deviceName;

  StaticJsonDocument<1536> doc;   // bumped for up to 7 sensor entries (incl. weather station + 2 extra WL tanks)
  JsonObject sensorObj = doc.createNestedObject("sensor");

  int idx = 1;
  if (ecSensorFound)
  {
    String key = "sensor" + String(idx++);
    JsonObject s = sensorObj.createNestedObject(key);
    s["ID"]     = String(ecSensorId);
    s["type"]   = "EC";
    s["status"] = "online";
  }
  if (wlSensorFound)
  {
    String key = "sensor" + String(idx++);
    JsonObject s = sensorObj.createNestedObject(key);
    s["ID"]     = String(wlSensorId);
    s["type"]   = "WL";
    s["status"] = "online";
  }
  for (uint8_t i = 0; i < wlExtraCount; i++)
  {
    String key = "sensor" + String(idx++);
    JsonObject s = sensorObj.createNestedObject(key);
    s["ID"]     = String(wlExtraIds[i]);
    s["type"]   = "WL";
    s["status"] = "online";
  }
  if (ambSensorFound)
  {
    String key = "sensor" + String(idx++);
    JsonObject s = sensorObj.createNestedObject(key);
    s["ID"]     = String(ambSensorId);
    s["type"]   = "Ambient";
    s["status"] = "online";
  }
  if (rainSensorFound)
  {
    String key = "sensor" + String(idx++);
    JsonObject s = sensorObj.createNestedObject(key);
    s["ID"]     = String(rainSensorId);
    s["type"]   = "Rain";
    s["status"] = "online";
  }
  if (metSensorFound)
  {
    String key = "sensor" + String(idx++);
    JsonObject s = sensorObj.createNestedObject(key);
    s["ID"]     = String(metSensorId);
    s["type"]   = "MET";
    s["status"] = "online";
  }

  String payload;
  serializeJson(doc, payload);

  int code;
  if (activeTransport == TRANSPORT_CELLULAR)
  {
    String resp;
    code = cellularSupabaseRequest("PATCH", url, payload, "application/json",
                                   "return=representation", resp);
  }
  else
  {
    HTTPClient http;
    if (!http.begin(secureClient, url))
      return;
    http.addHeader("Content-Type", "application/json");
    http.addHeader("apikey", SUPABASE_KEY);
    http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
    http.addHeader("Prefer", "return=representation");
    http.setTimeout(3000);   // can run outside boot (e.g. rescan) — keep well under MQTT keepalive
    code = http.PATCH(payload);
    http.end();
  }

  noteUplinkResult(code == 200 || code == 204);
  LOGLN(code == 200 || code == 204 ? "Sensor config uploaded" : "Config upload failed");
}

// =====================================================
// SENSOR READINGS UPLOAD
// =====================================================

void uploadSensorReadings()
{
  if (!sensors.hasData)
    return;
  // NB: no haveUplink() gate here — when an SD card is present this journals
  // the readings offline for later backfill. The no-card path checks haveUplink
  // itself before its direct POST.

  String url = String(SUPABASE_URL) + "/rest/v1/sensor_metrics";

  DynamicJsonDocument doc(3584);   // fits a full sensor set (incl. weather station + 2 extra WL tanks) + a recorded_at per row
  if (doc.capacity() == 0) { LOGLN("[UPLOAD] JSON alloc failed (low heap)"); return; }
  JsonArray arr = doc.to<JsonArray>();

  if (ecSensorFound)
  {
    char ecId[8], wtId[8];
    sprintf(ecId, "ec_%02d", ecSensorId);
    sprintf(wtId, "wt_%02d", ecSensorId);

    JsonObject ec = arr.createNestedObject();
    ec["device"]    = deviceName;
    ec["sensor_id"] = ecId;
    ec["value"]     = serialized(String(sensors.ec, 3));

    JsonObject wt = arr.createNestedObject();
    wt["device"]    = deviceName;
    wt["sensor_id"] = wtId;
    wt["value"]     = serialized(String(sensors.temp, 1));
  }

  if (wlSensorFound)
  {
    char wlId[8];
    sprintf(wlId, "wl_%02d", wlSensorId);

    JsonObject wl = arr.createNestedObject();
    wl["device"]    = deviceName;
    wl["sensor_id"] = wlId;
    wl["value"]     = sensors.wl;
  }
  for (uint8_t i = 0; i < wlExtraCount; i++)
  {
    if (!sensors.wlExtraOk[i]) continue;   // never upload a stale or never-read value
    char wlId[8];
    sprintf(wlId, "wl_%02d", wlExtraIds[i]);

    JsonObject wl = arr.createNestedObject();
    wl["device"]    = deviceName;
    wl["sensor_id"] = wlId;
    wl["value"]     = sensors.wlExtra[i];
  }

  if (ambSensorFound || metSensorFound)
  {
    // ambDataFromAmbient reflects which sensor actually wrote the shared
    // values on the most recent read (sensors.cpp) — not just which is
    // present at boot (ambSensorFound) — so a row is never tagged under
    // the wrong sensor_id when both Ambient and MET are present and
    // Ambient's read happens to fail on this tick.
    uint8_t ambientLikeId = ambDataFromAmbient ? ambSensorId : metSensorId;
    char atId[8], ahId[8], alId[8];
    sprintf(atId, "at_%02d", ambientLikeId);
    sprintf(ahId, "ah_%02d", ambientLikeId);
    sprintf(alId, "al_%02d", ambientLikeId);

    JsonObject at = arr.createNestedObject();
    at["device"]    = deviceName;
    at["sensor_id"] = atId;
    at["value"]     = serialized(String(sensors.ambTemp,  1));

    JsonObject ah = arr.createNestedObject();
    ah["device"]    = deviceName;
    ah["sensor_id"] = ahId;
    ah["value"]     = serialized(String(sensors.ambHumid, 1));

    JsonObject al = arr.createNestedObject();
    al["device"]    = deviceName;
    al["sensor_id"] = alId;
    al["value"]     = serialized(String(sensors.ambLux,   0));
  }

  if (rainSensorFound)
  {
    char rnId[8];
    sprintf(rnId, "rain_%02d", rainSensorId);

    JsonObject rn = arr.createNestedObject();
    rn["device"]    = deviceName;
    rn["sensor_id"] = rnId;
    rn["value"]     = serialized(String(sensors.rainfall, 1));
  }

  if (metSensorFound)
  {
    char wsId[8], wdId[8], noId[8], p1Id[8], p2Id[8];
    sprintf(wsId, "ws_%02d", metSensorId);
    sprintf(wdId, "wd_%02d", metSensorId);
    sprintf(noId, "no_%02d", metSensorId);
    sprintf(p1Id, "p1_%02d", metSensorId);
    sprintf(p2Id, "p2_%02d", metSensorId);

    JsonObject ws = arr.createNestedObject();
    ws["device"]    = deviceName;
    ws["sensor_id"] = wsId;
    ws["value"]     = serialized(String(sensors.windSpeed, 2));

    JsonObject wd = arr.createNestedObject();
    wd["device"]    = deviceName;
    wd["sensor_id"] = wdId;
    wd["value"]     = (int)sensors.windDir; // matches the live MQTT `met.wd` (int) cast

    JsonObject no = arr.createNestedObject();
    no["device"]    = deviceName;
    no["sensor_id"] = noId;
    no["value"]     = serialized(String(sensors.noise, 1));

    JsonObject p1 = arr.createNestedObject();
    p1["device"]    = deviceName;
    p1["sensor_id"] = p1Id;
    p1["value"]     = (int)sensors.pm25; // matches the live MQTT `met.pm25` (int) cast

    JsonObject p2 = arr.createNestedObject();
    p2["device"]    = deviceName;
    p2["sensor_id"] = p2Id;
    p2["value"]     = (int)sensors.pm10; // matches the live MQTT `met.pm10` (int) cast
  }

  String rec = isoNow();
  if (rec.length())
    for (JsonObject row : arr)
      row["recorded_at"] = rec;

  // Buffer-then-drain: one journal line per row while an SD card is present.
  if (sdMounted())
  {
    bool allBuffered = true;
    for (JsonObject row : arr)
    {
      String rj;
      serializeJson(row, rj);
      if (!journalAppend("sensor_metrics", rj)) { allBuffered = false; break; }
    }
    if (allBuffered) return;
    // An SD write failed mid-batch — fall through to a live POST of the whole
    // array. Rows already journalled will also drain via backfill (a rare
    // duplicate, preferable to losing the batch).
  }

  if (!shouldTryUplink()) return;   // no card / journal write failed, and no uplink — drop

  String payload;
  serializeJson(arr, payload);

  int code;
  if (activeTransport == TRANSPORT_CELLULAR)
  {
    String resp;
    code = cellularSupabaseRequest("POST", url, payload, "application/json",
                                   nullptr, resp);
  }
  else
  {
    HTTPClient http;
    if (!http.begin(secureClient, url))
      return;
    http.addHeader("Content-Type", "application/json");
    http.addHeader("apikey", SUPABASE_KEY);
    http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
    http.setTimeout(15000);
    code = http.POST(payload);
    http.end();
  }

  noteUplinkResult(code == 200 || code == 201);
  if (code == 200 || code == 201)
    LOGF("Uploaded %u readings\n", (unsigned)arr.size());
}

// =====================================================
// DEVICE STATUS UPDATE
// =====================================================

void updateDeviceStatus(const char *status)
{
  if (!shouldTryUplink()) return;
  String url = String(SUPABASE_URL) + "/rest/v1/device_management?device=eq." + deviceName;

  StaticJsonDocument<256> doc;
  doc["status"] = status;

  time_t now = time(nullptr);
  if (now > 1000000000)   // only include once NTP has synced
  {
    struct tm ti;
    localtime_r(&now, &ti);
    char ts[30];
    sprintf(ts, "%04d-%02d-%02dT%02d:%02d:%02d+08:00",
            ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
            ti.tm_hour, ti.tm_min, ti.tm_sec);
    doc["last_heartbeat_at"] = ts;
  }

  doc["fw_version"] = FIRMWARE_VERSION;
  doc["connectivity"] = (activeTransport == TRANSPORT_CELLULAR) ? "cellular" : "wifi";

  switch (sdHealth())
  {
    case SD_HEALTH_OK:
      doc["sd_state"]    = "ok";
      doc["sd_free_mb"]  = (uint32_t)(sdFreeBytesCached() / (1024ULL * 1024ULL));
      doc["sd_total_mb"] = sdTotalMbCached();
      break;
    case SD_HEALTH_UNREADABLE: doc["sd_state"] = "unreadable"; break;
    default:                   doc["sd_state"] = "absent";     break;
  }

  String payload;
  serializeJson(doc, payload);

  if (activeTransport == TRANSPORT_CELLULAR)
  {
    String resp;
    int code = cellularSupabaseRequest("PATCH", url, payload, "application/json", nullptr, resp);
    noteUplinkResult(code >= 200 && code < 300);
    return;
  }

  HTTPClient http;
  if (!http.begin(secureClient, url))
    return;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("apikey", SUPABASE_KEY);
  http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
  http.setTimeout(6000);   // runs every 30s in loop() — keep well under MQTT keepalive
  int code = http.PATCH(payload);
  noteUplinkResult(code >= 200 && code < 300);
  if (!(code >= 200 && code < 300)) LOGF("[status] update failed: %d\n", code);
  http.end();
}

// =====================================================
// FETCH REFILL TANK MAX — only queried while plugMode == "refill"
// =====================================================

static void fetchRefillTankMax()
{
  if (!wlSensorFound) return;
  if (!shouldTryUplink()) return;

  char sensorId[8];
  sprintf(sensorId, "wl_%02d", wlSensorId);

  String url = String(SUPABASE_URL) +
               "/rest/v1/sensor_config?device=eq." + deviceName +
               "&sensor_id=eq." + sensorId + "&select=max_thres";

  int    code;
  String response;
  if (activeTransport == TRANSPORT_CELLULAR)
  {
    code = cellularSupabaseRequest("GET", url, "", nullptr, nullptr, response);
  }
  else
  {
    HTTPClient http;
    if (!http.begin(secureClient, url))
      return;
    http.addHeader("apikey", SUPABASE_KEY);
    http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
    http.setTimeout(6000);
    code = http.GET();
    if (code == 200)
      response = http.getString();
    http.end();
  }
  noteUplinkResult(code == 200);
  if (code != 200) return;

  StaticJsonDocument<128> doc;
  if (deserializeJson(doc, response) != DeserializationError::Ok) return;
  if (doc.size() == 0) return;

  if (!doc[0]["max_thres"].isNull())
  {
    float tankMax = doc[0]["max_thres"];
    float newCutoff = tankMax * REFILL_CUTOFF_PCT;
    if (fabs(newCutoff - refillCutoffMm) > 0.5f)
    {
      refillCutoffMm = newCutoff;
      LOGF("[CONFIG] Refill cutoff: %.0fmm (%.0f%% of %.0fmm tank)\n", refillCutoffMm, REFILL_CUTOFF_PCT * 100, tankMax);
      persistConfig();
    }
  }
}

// =====================================================
// DEVICE CONFIG FETCH
// =====================================================

void fetchDeviceConfig()
{
  if (!shouldTryUplink()) return;
  String url = String(SUPABASE_URL) +
               "/rest/v1/device_management?device=eq." + deviceName +
               "&select=auto_dosing,ec_target,mixing_pump,dosing_time,smart_dosing,min_wl_dosing,tasmota_plug_topic,tasmota_plug_enabled,tasmota_plug_mode,tasmota_plug_host,cellular_apn";

  int    code;
  String response;
  if (activeTransport == TRANSPORT_CELLULAR)
  {
    code = cellularSupabaseRequest("GET", url, "", nullptr, nullptr, response);
  }
  else
  {
    HTTPClient http;
    if (!http.begin(secureClient, url))
      return;
    http.addHeader("apikey", SUPABASE_KEY);
    http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
    http.setTimeout(6000);   // runs every 10s in loop() — keep well under MQTT keepalive
    code = http.GET();
    if (code == 200)
      response = http.getString();
    http.end();
  }
  noteUplinkResult(code == 200);
  if (code != 200) { LOGF("[cfg] fetch failed: %d\n", code); return; }

  StaticJsonDocument<768> doc;
  if (deserializeJson(doc, response) != DeserializationError::Ok) return;
  if (doc.size() == 0) return;

  JsonObject dev = doc[0];
  bool changed = false;

  if (!dev["auto_dosing"].isNull())
  {
    bool newVal = dev["auto_dosing"];
    if (newVal != autoDosing)
    {
      // Captured before the reset below: was a pump phase running?
      bool wasInCycle = autoCycleActive();
      autoDosing = newVal;
      autoState = AUTO_IDLE; // state machine resets on any toggle
      // checkAutoDosing() stops running once auto-dosing is off, so write a held
      // dose row here rather than leaving it until the next time it's enabled.
      if (!autoDosing) flushPendingDoseLog("not checked, auto-dosing turned off");
      LOGLN(autoDosing ? "\n[CONFIG] Auto-Dosing ON" : "\n[CONFIG] Auto-Dosing OFF");

      if (!autoDosing && wasInCycle)
      {
        // Force the cycle's relays OFF if auto-dosing was disabled mid-cycle.
        // PRE_MIX and POST_MIX run R2 without a relay timer, so checkRelayTimers() alone
        // won't turn it off — we must clear it here explicitly. Relays the cycle
        // wasn't driving (a manual R2 with the mixing pump off) keep running.
        if (relayStates[0]) { writeRelay(1, false); relayDurations[0] = relayTimers[0] = 0; }
        if (autoMixing && relayStates[1]) { writeRelay(2, false); relayDurations[1] = relayTimers[1] = 0; }
      }

      changed = true;
    }
  }

  if (!dev["mixing_pump"].isNull())
  {
    bool newVal = dev["mixing_pump"];
    if (newVal != autoMixing)
    {
      autoMixing = newVal;
      LOGLN(autoMixing ? "[CONFIG] Mixing Pump: ENABLED" : "[CONFIG] Mixing Pump: DISABLED");
      changed = true;
    }
  }

  if (!dev["ec_target"].isNull())
  {
    float newVal = dev["ec_target"];
    ecMinusHys = newVal - EC_HYSTERESIS;
    if (abs(newVal - ecTarget) > 0.01f)
    {
      ecTarget = newVal;

      ecReadingCount = 0;
      ecReadingIndex = 0;
      autoState = AUTO_IDLE; // reset state machine when target changes

      LOGF("\n[CONFIG] EC Target: %.2f (dose below %.2f)\n", ecTarget, ecMinusHys);
      changed = true;
    }
  }

  if (!dev["dosing_time"].isNull())
  {
    unsigned int newVal = dev["dosing_time"].as<unsigned int>();
    if (newVal > 0 && newVal != dosingTime)
    {
      dosingTime = newVal;
      LOGF("[CONFIG] Dosing Time: %ds\n", dosingTime);
      changed = true;
    }
  }

  if (!dev["smart_dosing"].isNull())
  {
    // Only a change seen by an earlier fetch is an operator toggle — the first fetch after
    // boot also "changes" smartDosing from its false default (no config mirror loaded yet).
    static bool smartSeen = false;
    bool newVal = dev["smart_dosing"];
    if (newVal != smartDosing)
    {
      smartDosing = newVal;
      LOGLN(smartDosing ? "[CONFIG] Smart Dosing ON" : "[CONFIG] Smart Dosing OFF");
      // OFF->ON is the operator's "recalibrate" (Project-SF500/docs/smart-dosing.md, outside
      // this repo) — documented there but never implemented before v1.3.3. The stored rate
      // stays for the headroom cap and deferred doses; a fresh calibration overwrites it.
      if (smartDosing && smartSeen)
      {
        markSmartUncalibrated();
        LOGLN("[Smart] Toggled on — recalibrating");
      }
      changed = true;
    }
    smartSeen = true;
  }

  if (!dev["min_wl_dosing"].isNull())
  {
    unsigned int newVal = dev["min_wl_dosing"].as<unsigned int>();
    if (newVal != minWlDosing)
    {
      minWlDosing = newVal;
      if (minWlDosing > 0)
        LOGF("[CONFIG] Min WL for dosing: %dmm\n", minWlDosing);
      else
        LOGLN("[CONFIG] Min WL for dosing: disabled");
    }
  }

  if (changed && autoDosing)
    LOGF("[INFO] Dose when EC < %.2f\n", ecMinusHys);

  if (!dev["tasmota_plug_enabled"].isNull())
    tasmotaPlugEnabled = dev["tasmota_plug_enabled"].as<bool>();

  if (!dev["tasmota_plug_topic"].isNull())
  {
    String newTopic = dev["tasmota_plug_topic"].as<String>();
    if (newTopic != tasmotaPlugTopic && mqttClient.connected())
    {
      if (tasmotaPlugTopic.length() > 0)
        mqttClient.unsubscribe(("stat/" + tasmotaPlugTopic + "/POWER").c_str());
      tasmotaPlugTopic = newTopic;
      if (tasmotaPlugEnabled && tasmotaPlugTopic.length() > 0)
      {
        mqttClient.subscribe(("stat/" + tasmotaPlugTopic + "/POWER").c_str());
        LOGLNS("[CONFIG] Tasmota plug: " + tasmotaPlugTopic);
      }
    }
    else if (newTopic != tasmotaPlugTopic)
    {
      tasmotaPlugTopic = newTopic;
    }
  }

  if (!dev["tasmota_plug_mode"].isNull())
  {
    String newMode = dev["tasmota_plug_mode"].as<String>();
    if (newMode != plugMode)
    {
      plugMode = newMode;
      LOGLNS("[CONFIG] Smart Plug mode: " + plugMode);
      if (plugMode != "refill")
        refillCutoffMm = 0.0f;  // stale value must not linger if mode is switched away then back before a refetch
    }
  }

  // --- Tasmota plug: local HTTP transport (docs/plug-http-control.md) ---
  // A non-empty tasmota_plug_host switches the plug from MQTT to its LAN /cm API.
  // Recomputed every poll so it also tracks tasmota_plug_enabled flipping.
  {
    String newHost = dev["tasmota_plug_host"].isNull()
                       ? String("")
                       : dev["tasmota_plug_host"].as<String>();
    newHost.trim();
    bool newUseHttp = tasmotaPlugEnabled && newHost.length() > 0;

    if (newHost != plugHttpHost || newUseHttp != plugUseHttp)
    {
      bool wasHttp = plugUseHttp;

      // Turn the plug OFF on the transport we're leaving, while it is still the
      // active one, so a transport switch can't strand it ON. writePlugRelay()
      // routes by the current plugUseHttp, so this must run before the flip.
      if (wasHttp != newUseHttp && r3State)
      {
        writePlugRelay(false);
        r3Duration = 0;
        r3Timer    = 0;
      }

      plugHttpHost       = newHost;
      plugHttpHostIp     = IPAddress();   // force a fresh resolve on the next call
      plugUseHttp        = newUseHttp;
      plugHttpFailStreak = 0;
      plugHttpReachable  = false;         // unknown until the first successful poll

      if (mqttClient.connected() && tasmotaPlugTopic.length() > 0)
      {
        if (plugUseHttp)
        {
          // HTTP owns the plug now — stop tracking its MQTT stat topic.
          mqttClient.unsubscribe(("stat/" + tasmotaPlugTopic + "/POWER").c_str());
        }
        else if (wasHttp && tasmotaPlugEnabled)
        {
          // Back on MQTT — re-subscribe and re-query the real plug state.
          mqttClient.subscribe(("stat/" + tasmotaPlugTopic + "/POWER").c_str());
          mqttClient.publish(("cmnd/" + tasmotaPlugTopic + "/Power").c_str(), "");
        }
      }

      LOGLNS(plugUseHttp ? "[CONFIG] Plug transport: HTTP " + plugHttpHost
                         : String("[CONFIG] Plug transport: MQTT"));
    }
  }

  // Cellular fallback APN — presence of a value is what arms the fallback
  // (see the state machine in main.cpp loop()).
  {
    String newApn = dev["cellular_apn"].isNull() ? String("")
                                                 : dev["cellular_apn"].as<String>();
    newApn.trim();
    if (newApn != cellularApn)
    {
      cellularApn = newApn;
      wifiPrefs.begin("cellular", false);
      wifiPrefs.putString("apn", cellularApn);  // survives reboot / wifi forget
      wifiPrefs.end();
      LOGLNS(cellularApn.length() ? "[CONFIG] Cellular APN: " + cellularApn
                                  : String("[CONFIG] Cellular APN: (cleared)"));
    }
  }

  if (plugMode == "refill")
    fetchRefillTankMax();

  // Mirror the just-synced config locally so the device can cold-start
  // auto-dosing during a blackout. Write only on a real change (flash wear);
  // always mark the config as loaded so the control plane runs.
  if (changed)
    persistConfig();
  setConfigLoaded();
}

// =====================================================
// TASMOTA TIMER SYNC
// Pushes active R3 schedules into the plug's built-in Timer slots so schedules
// execute autonomously even when the ESP32 is offline.
// Each schedule = 2 slots (ON + OFF). Max 8 schedule pairs fit in 16 slots.
// Runs at the end of every fetchSchedules() call when the plug is connected.
// =====================================================

static void syncR3TimersToTasmota()
{
  // Plug-side Tasmota timers are an MQTT-only feature. In HTTP transport mode the
  // controller drives every R3 schedule itself (deferred: docs/plug-http-control.md).
  static bool loggedHttpSkip = false;
  if (plugUseHttp)
  {
    if (!loggedHttpSkip)
    {
      LOGLN("[R3] Plug on HTTP transport — Tasmota timer sync disabled");
      loggedHttpSkip = true;
    }
    return;
  }
  loggedHttpSkip = false;

  if (!tasmotaPlugEnabled || tasmotaPlugTopic.length() == 0) return;
  if (!mqttClient.connected()) return;

  int slot    = 1;
  int r3Count = 0;

  for (int i = 0; i < scheduleCount && slot <= 15; i++)
  {
    Schedule &sch = schedules[i];
    if (sch.relayNum != 3 || !sch.enabled) continue;
    r3Count++;

    // Build 7-char bitmask: SMTWTFS (Tasmota day order matches our days[] array)
    char days[8];
    for (int d = 0; d < 7; d++)
      days[d] = sch.days[d] ? '1' : '0';
    days[7] = '\0';

    // ON timer
    char onMsg[152];
    snprintf(onMsg, sizeof(onMsg),
      "{\"Enable\":1,\"Mode\":0,\"Time\":\"%02d:%02d\","
      "\"Window\":0,\"Days\":\"%s\",\"Repeat\":1,\"Output\":1,\"Action\":1}",
      sch.hour, sch.minute, days);
    mqttClient.publish(("cmnd/" + tasmotaPlugTopic + "/Timer" + String(slot)).c_str(), onMsg);
    slot++;

    if (slot > 16) break;

    // OFF timer = ON time + duration (rounded up to nearest minute)
    int offTotalMin = (int)sch.hour * 60 + (int)sch.minute + ((sch.duration + 59) / 60);
    int offHour = (offTotalMin / 60) % 24;
    int offMin  = offTotalMin % 60;

    char offMsg[152];
    snprintf(offMsg, sizeof(offMsg),
      "{\"Enable\":1,\"Mode\":0,\"Time\":\"%02d:%02d\","
      "\"Window\":0,\"Days\":\"%s\",\"Repeat\":1,\"Output\":1,\"Action\":0}",
      offHour, offMin, days);
    mqttClient.publish(("cmnd/" + tasmotaPlugTopic + "/Timer" + String(slot)).c_str(), offMsg);
    slot++;
  }

  // Wipe remaining slots so stale schedules don't linger after deletions
  for (; slot <= 16; slot++)
    mqttClient.publish(("cmnd/" + tasmotaPlugTopic + "/Timer" + String(slot)).c_str(),
                       "{\"Enable\":0}");

  // Enable/disable Tasmota timer feature
  mqttClient.publish(("cmnd/" + tasmotaPlugTopic + "/Timers").c_str(),
                     r3Count > 0 ? "1" : "0");

  LOGF("[R3] Synced %d schedule(s) → Tasmota timers\n", r3Count);
}

// =====================================================
// SCHEDULES FETCH
// =====================================================

void fetchSchedules()
{
  if (!shouldTryUplink()) return;
  String url = String(SUPABASE_URL) +
               "/rest/v1/relay_schedule?device=eq." + deviceName +
               "&status=eq.true&select=*";

  int    code;
  String response;
  if (activeTransport == TRANSPORT_CELLULAR)
  {
    code = cellularSupabaseRequest("GET", url, "", nullptr, nullptr, response);
  }
  else
  {
    HTTPClient http;
    if (!http.begin(secureClient, url))
      return;
    http.addHeader("apikey", SUPABASE_KEY);
    http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
    http.setTimeout(6000);   // runs every 60s in loop() — keep well under MQTT keepalive
    code = http.GET();
    if (code == 200)
      response = http.getString();
    http.end();
  }
  noteUplinkResult(code == 200);
  if (code != 200) { LOGF("[schedules] fetch failed: %d\n", code); return; }

  DynamicJsonDocument doc(4096);
  if (doc.capacity() == 0) { LOGLN("[SCHEDULE] JSON alloc failed (low heap)"); return; }
  if (deserializeJson(doc, response) != DeserializationError::Ok)
    return;

  scheduleCount = 0;

  for (JsonObject s : doc.as<JsonArray>())
  {
    if (scheduleCount >= MAX_SCHEDULES)
      break;

    Schedule &sch   = schedules[scheduleCount];
    sch.id          = s["id"];
    sch.name        = s["schedule_name"].as<String>();
    sch.hour        = s["hour"];
    sch.minute      = s["minute"];
    sch.duration    = s["duration"];
    sch.enabled     = s["status"];

    // Parse relay_id: "relay01" -> 1
    String rid  = s["relay_id"].as<String>();
    sch.relayNum = (uint8_t)rid.substring(5).toInt();

    for (int i = 0; i < 7; i++)
      sch.days[i] = false;

    const char *dayNames[] = {"sun", "mon", "tue", "wed", "thu", "fri", "sat"};
    for (JsonVariant d : s["day"].as<JsonArray>())
    {
      String ds = d.as<String>();
      for (int i = 0; i < 7; i++)
      {
        if (ds == dayNames[i]) sch.days[i] = true;
      }
    }

    scheduleCount++;
  }

  LOGF("\n[SCHEDULE] %d active\n", scheduleCount);
  for (int i = 0; i < scheduleCount; i++)
  {
    LOGF("  [%lu] %s: R%d @ %02d:%02d for %ds\n",
                  (unsigned long)schedules[i].id,
                  schedules[i].name.c_str(),
                  schedules[i].relayNum,
                  schedules[i].hour,
                  schedules[i].minute,
                  schedules[i].duration);
  }

  // Mirror to SD so schedules survive a cold boot with no connectivity.
  persistSchedules();

  // Push R3 schedules into plug-side Tasmota timers so they fire autonomously
  // even when the ESP32 is offline.
  syncR3TimersToTasmota();
}

// =====================================================
// DEVICE ACTIVITY LOGGING
// Fire-and-forget POST to activity_log table.
// =====================================================

void logDeviceActivity(const char *category, const char *action)
{
  if (!isRegistered || deviceName.isEmpty()) return;

  String url = String(SUPABASE_URL) + "/rest/v1/activity_log";

  StaticJsonDocument<320> doc;
  doc["device"]   = deviceName;
  doc["category"] = category;
  doc["action"]   = action;
  doc["source"]   = "device";
  String rec = isoNow();
  if (rec.length()) doc["recorded_at"] = rec;

  String payload;
  serializeJson(doc, payload);

  // Buffer-then-drain: while an SD card is present the row goes through the
  // journal (backfill.cpp POSTs it). If the SD write itself fails, fall back to
  // a live POST rather than lose the row.
  if (sdMounted() && journalAppend("activity_log", payload))
    return;
  if (!shouldTryUplink()) return;

  if (activeTransport == TRANSPORT_CELLULAR)
  {
    String resp;
    int code = cellularSupabaseRequest("POST", url, payload, "application/json",
                                       "return=minimal", resp);
    noteUplinkResult(code >= 200 && code < 300);
    return;
  }

  HTTPClient http;
  if (!http.begin(secureClient, url)) return;
  http.addHeader("Content-Type",  "application/json");
  http.addHeader("apikey",        SUPABASE_KEY);
  http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
  http.addHeader("Prefer",        "return=minimal");
  http.setTimeout(3000);   // keep well under MQTT keepalive — this can run outside boot (e.g. rescan)
  int code = http.POST(payload);
  noteUplinkResult(code >= 200 && code < 300);
  http.end();
}
