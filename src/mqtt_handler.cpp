// =====================================================
// MQTT_HANDLER.CPP
// MQTT connection, command callback, relay status publish
// =====================================================

#include "mqtt_handler.h"
#include "logger.h"
#include "relay.h"    // writeRelay()
#include "cloud.h"    // logDeviceActivity(), isoNow()
#include "journal.h"  // journalAppend()
#include "sdcard.h"   // sdMounted()
#include "sensors.h"  // autoCycleActive()
#include <HTTPClient.h>

// =====================================================
// RECONNECT
// =====================================================

void reconnectMQTT()
{
  // Non-blocking: one connect attempt per call, backed off. The control plane
  // (dosing, sensors, relay timers) keeps running between attempts — a dead
  // broker must never stall loop().
  static unsigned long lastTry = 0;
  if (mqttClient.connected()) return;
  if (millis() - lastTry < 5000UL) return;
  lastTry = millis();

  // LWT: an empty retained payload on relay_status, published by the broker
  // itself on an ungraceful disconnect (keepalive timeout/crash/power loss).
  // Per MQTT spec, a retained message with a zero-length payload deletes the
  // previously-retained one — so a client subscribing during such an outage
  // sees nothing (the pre-retain-fix behavior) instead of a stale, expired
  // relay/timer state with no signal it's out of date.
  String clientId = "SF500_" + lastSix;
  if (!mqttClient.connect(clientId.c_str(), MQTT_USER, MQTT_PASS,
                           topicRelayStatus.c_str(), 0, true, ""))
  {
    noteMqttState(false);
    return;
  }
  noteMqttState(true);

  mqttClient.subscribe(topicRelayUpdate.c_str());
  mqttClient.subscribe(topicWifiCmd.c_str());
  mqttClient.subscribe(topicDeviceCmd.c_str());
  if (!plugUseHttp && tasmotaPlugEnabled && tasmotaPlugTopic.length() > 0)
  {
    mqttClient.subscribe(("stat/" + tasmotaPlugTopic + "/POWER").c_str());
    // Query current plug state so r3State reflects reality after reconnect
    mqttClient.publish(("cmnd/" + tasmotaPlugTopic + "/Power").c_str(), "");
  }
  publishRelayStatus();

  // Publish wifi info immediately so dashboard updates without waiting for sensor cycle
  if (WiFi.status() == WL_CONNECTED)
  {
    StaticJsonDocument<128> doc;
    JsonObject wifiObj = doc.createNestedObject("wifi");
    wifiObj["ssid"] = WiFi.SSID();
    wifiObj["rssi"] = WiFi.RSSI();
    wifiObj["ip"]   = WiFi.localIP().toString();
    char buf[128];
    serializeJson(doc, buf);
    mqttClient.publish(mqttTopicData.c_str(), buf);
  }

  LOGLN("MQTT connected");
}

// =====================================================
// CALLBACK — handles relay update messages
// =====================================================

// "r1"/"r2"/"r3" -> 0/1/2, anything else -> -1
static int relayIndex(const char *key)
{
  if (!key) return -1;
  if (strcmp(key, "r1") == 0) return 0;
  if (strcmp(key, "r2") == 0) return 1;
  if (strcmp(key, "r3") == 0) return 2;
  return -1;
}

// The device has no hardware pause: pausing switches the relay off and keeps the
// time left in relayPausedMs; resuming starts a new timer for that time.
static void handlePauseResume(JsonDocument &doc)
{
  bool pause = doc.containsKey("pause");
  int  i     = relayIndex(doc[pause ? "pause" : "resume"].as<const char *>());
  if (i < 0)
    return;
  if (i == 2 && (!tasmotaPlugEnabled || tasmotaPlugTopic.length() == 0))
    return;

  unsigned long now = millis();

  if (pause)
  {
    unsigned int  dur   = (i < 2) ? relayDurations[i] : r3Duration;
    unsigned long start = (i < 2) ? relayTimers[i] : r3Timer;
    if (dur == 0 || start == 0)
      return;                               // no running timer to pause
    if (i < 2 && relayTimerAuto[i])
      return;                               // auto-dosing's own timer
    unsigned long total = dur * 1000UL, elapsed = now - start;
    if (elapsed >= total)
      return;

    relayPausedMs[i] = total - elapsed;     // set first: the OFF write publishes status
    if (i < 2)
    {
      relayDurations[i] = 0;
      relayTimers[i]    = 0;
      writeRelay(i + 1, false);
    }
    else
    {
      r3Duration = 0;
      r3Timer    = 0;
      writePlugRelay(false);
    }
    LOGF("R%d paused, %lus left\n", i + 1, relayPausedMs[i] / 1000);
    return;
  }

  unsigned long left = relayPausedMs[i];
  if (left == 0)
    return;
  unsigned int secs = (unsigned int)((left + 999) / 1000);

  if (i < 2)
  {
    if (autoCycleActive() && (i == 0 || autoMixing))
    {
      char msg[64];
      snprintf(msg, sizeof(msg), "Resume R%d ignored: auto-dosing cycle running", i + 1);
      logDeviceActivity("relay", msg);
      return;
    }
    relayDurations[i] = secs;
    relayTimers[i]    = now;
    relayTimerAuto[i] = false;
    writeRelay(i + 1, true);                // clears relayPausedMs[i]
  }
  else
  {
    if (plugMode == "refill" && wlSensorFound && refillCutoffMm > 0.0f && sensors.wl >= refillCutoffMm)
    {
      relayPausedMs[2] = 0;
      logDeviceActivity("plug", "Refill blocked: water level already at 95%");
      return;
    }
    if (plugMode == "fertigate" && ecSensorFound && fabs(sensors.ec - ecTarget) > FERTIGATE_EC_TOLERANCE)
    {
      relayPausedMs[2] = 0;
      logDeviceActivity("plug", "Fertigate blocked: EC out of range");
      return;
    }
    r3Duration = secs;
    r3Timer    = now;
    writePlugRelay(true);                   // clears relayPausedMs[2]
  }
  LOGF("R%d resumed for %us\n", i + 1, secs);
}

void mqttCallback(char *topic, byte *payload, unsigned int length)
{
  String topicStr = String(topic);

  // --- Tasmota plug status update ---
  if (tasmotaPlugEnabled && tasmotaPlugTopic.length() > 0 &&
      topicStr == "stat/" + tasmotaPlugTopic + "/POWER")
  {
    String msg;
    for (unsigned int i = 0; i < length; i++)
      msg += (char)payload[i];
    msg.toUpperCase();
    bool newR3State = (msg == "ON" || msg == "1");

    // Log to relay_metrics only on an actual transition — this status topic also fires
    // on every reconnect poll (see reconnectMQTT), which would otherwise duplicate-log
    // the same unchanged state on every reconnect. writePlugRelay() only logs R3 changes
    // it commands itself; this is the only place an externally-driven change (Tasmota's
    // own rule/timer, or someone toggling the plug outside this dashboard) gets captured.
    if (newR3State != r3State)
      logR3Transition(newR3State);

    r3State = newR3State;
    publishRelayStatus();
    return;
  }

  // --- WiFi command handler ---
  if (topicStr == topicWifiCmd)
  {
    String msg;
    for (unsigned int i = 0; i < length; i++)
      msg += (char)payload[i];

    StaticJsonDocument<64> doc;
    if (deserializeJson(doc, msg) == DeserializationError::Ok)
    {
      String cmd = doc["cmd"].as<String>();
      if (cmd == "forget")
      {
        LOGLN("[WiFi] Forget command received");
        pendingWifiForget = true;
      }
      else if (cmd == "portal")
      {
        LOGLN("[WiFi] Portal command received");
        pendingWifiPortal = true;
      }
    }
    return;
  }

  // --- Device command handler (sensor rescan, auto-dosing alarm reset) ---
  if (topicStr == topicDeviceCmd)
  {
    String msg;
    for (unsigned int i = 0; i < length; i++)
      msg += (char)payload[i];

    StaticJsonDocument<64> doc;
    if (deserializeJson(doc, msg) == DeserializationError::Ok)
    {
      String cmd = doc["cmd"].as<String>();
      if (cmd == "rescan")
      {
        LOGLN("[Rescan] Command received");
        pendingRescan = true;
      }
      else if (cmd == "reset_auto_dosing")
      {
        LOGLN("[Auto] Reset command received");
        pendingAutoDosingReset = true;
      }
    }
    return;
  }

  if (topicStr != topicRelayUpdate)
    return;

  // Startup protection: ignore commands for first 5 seconds
  if (!startupComplete && (millis() - startupTime < 5000))
  {
    LOGLN("Ignoring MQTT during startup");
    return;
  }
  startupComplete = true;

  String msg;
  for (unsigned int i = 0; i < length; i++)
    msg += (char)payload[i];

  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, msg) != DeserializationError::Ok)
    return;

  // Pause / resume (v1.3.2+). Dashboards also send the plain rN (and t) field in
  // the same message so older firmware still switches the relay off/on; here the
  // pause/resume key wins and the rest of the message is ignored.
  if (doc.containsKey("pause") || doc.containsKey("resume"))
  {
    handlePauseResume(doc);
    publishRelayStatus();   // always answer, even when nothing changed
    return;
  }

  unsigned int duration = doc.containsKey("t") ? doc["t"].as<unsigned int>() : 0;

  const char *keys[] = {"r1", "r2"};
  for (int i = 0; i < 2; i++)
  {
    if (!doc.containsKey(keys[i]))
      continue;

    int val = doc[keys[i]];
    if (val != 0 && val != 1)
      continue;
    if (val == 0)
      relayPausedMs[i] = 0;   // Stop on a paused relay ends the pause

    // A running dosing cycle owns R1, and R2 when the mixing pump is on. Refuse
    // manual ON so it can't overwrite the cycle's timers; OFF still goes through
    // (stopping a pump is always safe).
    if (val == 1 && autoCycleActive() && (i == 0 || autoMixing))
    {
      char msg[64];
      snprintf(msg, sizeof(msg), "Manual R%d ON ignored: auto-dosing cycle running", i + 1);
      logDeviceActivity("relay", msg);
      publishRelayStatus();   // answer the sender with the unchanged state
      continue;
    }

    if (val == 1 && duration > 0)
    {
      relayDurations[i] = duration;
      relayTimers[i]    = millis();
      relayTimerAuto[i] = false;
      writeRelay(i + 1, true);
      LOGF("R%d timed for %ds\n", i + 1, duration);
    }
    else
    {
      relayDurations[i] = 0;
      relayTimers[i]    = 0;
      writeRelay(i + 1, val == 1);
    }
  }

  if (doc.containsKey("r3") && tasmotaPlugEnabled && tasmotaPlugTopic.length() > 0)
  {
    int val = doc["r3"];
    if (val == 0 || val == 1)
    {
      if (val == 0)
        relayPausedMs[2] = 0;   // Stop on a paused plug ends the pause
      if (val == 1 && plugMode == "refill" && wlSensorFound && refillCutoffMm > 0.0f && sensors.wl >= refillCutoffMm)
      {
        logDeviceActivity("plug", "Refill blocked: water level already at 95%");
      }
      else if (val == 1 && plugMode == "fertigate" && ecSensorFound && fabs(sensors.ec - ecTarget) > FERTIGATE_EC_TOLERANCE)
      {
        logDeviceActivity("plug", "Fertigate blocked: EC out of range");
      }
      else if (val == 1 && duration > 0)
      {
        r3Duration = duration;
        r3Timer    = millis();
        writePlugRelay(true);
        LOGF("R3 (Plug) timed for %ds\n", duration);
      }
      else
      {
        r3Duration = 0;
        r3Timer    = 0;
        writePlugRelay(val == 1);
      }
    }
  }
}

// =====================================================
// PUBLISH RELAY STATUS
// =====================================================

// "2026-09-29T14:03:37+08:00" for an epoch (the firmware clock is UTC+8).
static void isoLocal(time_t t, char *out, size_t len)
{
  struct tm ti;
  localtime_r(&t, &ti);
  snprintf(out, len, "%04d-%02d-%02dT%02d:%02d:%02d+08:00",
           ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
           ti.tm_hour, ti.tm_min, ti.tm_sec);
}

// For each running timer: etN = when it ends, stN = when it started (so a
// dashboard opened mid-timer can show true progress). "et" = the latest end,
// kept for older dashboard bundles.
void publishRelayStatus(const char* r3Reason)
{
  if (!mqttClient.connected())
    return;

  StaticJsonDocument<512> doc;
  doc["r1"] = relayStates[0] ? 1 : 0;
  doc["r2"] = relayStates[1] ? 1 : 0;
  doc["r3"] = r3State ? 1 : 0;
  if (r3Reason != nullptr)
    doc["r3_reason"] = r3Reason;

  unsigned long now   = millis();
  time_t        epoch = time(nullptr);
  unsigned long maxRemaining = 0;
  char ts[30];

  auto addTimer = [&](unsigned long startedAt, unsigned int durationS, const char *etKey, const char *stKey)
  {
    if (durationS == 0 || startedAt == 0)
      return;
    unsigned long elapsed = now - startedAt;
    unsigned long total   = durationS * 1000UL;
    if (elapsed >= total)
      return;
    unsigned long remaining = total - elapsed;
    if (remaining > maxRemaining)
      maxRemaining = remaining;
    // Round the end up: truncating made dashboards show up to 1 s too little.
    isoLocal(epoch + (time_t)((remaining + 999) / 1000), ts, sizeof(ts));
    doc[etKey] = ts;   // char[] is copied into the document
    isoLocal(epoch - (time_t)(elapsed / 1000), ts, sizeof(ts));
    doc[stKey] = ts;
  };

  addTimer(relayTimers[0], relayDurations[0], "et1", "st1");
  addTimer(relayTimers[1], relayDurations[1], "et2", "st2");
  addTimer(r3Timer, r3Duration, "et3", "st3");

  // prN = seconds left on a paused timer, so every dashboard (and a reload)
  // shows the pause, not just the tab that pressed it.
  const char *prKeys[] = { "pr1", "pr2", "pr3" };
  for (int i = 0; i < 3; i++)
    if (relayPausedMs[i] > 0)
      doc[prKeys[i]] = (relayPausedMs[i] + 999) / 1000;

  if (maxRemaining > 0)
  {
    isoLocal(epoch + (time_t)((maxRemaining + 999) / 1000), ts, sizeof(ts));
    doc["et"] = ts;
  }

  char buf[512];
  serializeJson(doc, buf);
  mqttClient.publish(topicRelayStatus.c_str(), buf, true);
}

// =====================================================
// TASMOTA PLUG — LOCAL HTTP TRANSPORT (docs/plug-http-control.md)
// Used when plugHttpHost is set: the controller reaches the plug over its LAN
// /cm API instead of MQTT. All of this is inert unless plugUseHttp is true.
// =====================================================

// Percent-encode everything that is not an unreserved char — covers the spaces
// and ';' in a "Backlog ..." command string.
static String urlEncodeCmnd(const String &s)
{
  static const char *hex = "0123456789ABCDEF";
  String out;
  out.reserve(s.length() * 3);
  for (size_t i = 0; i < s.length(); i++)
  {
    char c = s[i];
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9'))
      out += c;
    else
    {
      out += '%';
      out += hex[(c >> 4) & 0x0F];
      out += hex[c & 0x0F];
    }
  }
  return out;
}

// Resolve plugHttpHost to an IPAddress, cached. A literal dotted-quad is used as
// is. An mDNS ".local" name goes through MDNS.queryHost(); anything else through
// DNS. Re-resolves only when the cache is empty, or every
// PLUG_HOST_RERESOLVE_INTERVAL. Returns false only when nothing usable is known.
static bool resolvePlugHost()
{
  if (plugHttpHost.isEmpty())
    return false;

  IPAddress literal;
  if (literal.fromString(plugHttpHost))
  {
    plugHttpHostIp = literal;
    return true;
  }

  bool haveCache = (plugHttpHostIp != IPAddress());
  unsigned long nowMs = millis();
  if (haveCache && nowMs - lastPlugHostResolve < PLUG_HOST_RERESOLVE_INTERVAL)
    return true;
  lastPlugHostResolve = nowMs;

  // One-time mDNS responder init — only ever runs on an HTTP-transport device.
  static bool mdnsStarted = false;
  if (!mdnsStarted)
    mdnsStarted = MDNS.begin(("sf500-" + lastSix).c_str());

  IPAddress resolved;
  if (plugHttpHost.endsWith(".local"))
  {
    String name = plugHttpHost.substring(0, plugHttpHost.length() - 6);
    resolved = MDNS.queryHost(name, 1500);
  }
  else
  {
    IPAddress tmp;
    if (WiFi.hostByName(plugHttpHost.c_str(), tmp) == 1)
      resolved = tmp;
  }

  if (resolved != IPAddress())
  {
    plugHttpHostIp = resolved;
    return true;
  }
  return haveCache; // fall back to a stale-but-usable cached IP if we had one
}

// Single GET to the plug's /cm endpoint. body holds the response on HTTP 200.
// Uses a throwaway WiFiClient — never the MQTT socket (espClient) or the TLS
// client (secureClient).
static bool plugHttpGet(const String &cmnd, String &body)
{
  body = "";
  if (plugHttpHost.isEmpty() || !resolvePlugHost())
    return false;

  WiFiClient client;
  HTTPClient http;
  String path = "/cm?cmnd=" + urlEncodeCmnd(cmnd);
  if (!http.begin(client, plugHttpHostIp.toString(), 80, path))
    return false;
  http.setConnectTimeout(PLUG_HTTP_TIMEOUT_MS);
  http.setTimeout(PLUG_HTTP_TIMEOUT_MS);
  int code = http.GET();
  if (code == HTTP_CODE_OK)
    body = http.getString();
  http.end();
  return code == HTTP_CODE_OK;
}

// POST relay_03 status to relay_metrics — call on an actual transition only.
// Shared by the stat/POWER handler (MQTT) and the HTTP command / poll paths.
void logR3Transition(bool newState)
{
  StaticJsonDocument<160> logDoc;
  logDoc["device"]   = deviceName;
  logDoc["relay_id"] = "relay_03";
  logDoc["status"]   = newState ? 1 : 0;
  String rec = isoNow();
  if (rec.length()) logDoc["recorded_at"] = rec;
  String postPayload;
  serializeJson(logDoc, postPayload);

  if (sdMounted() && journalAppend("relay_metrics", postPayload))
    return;

  if (WiFi.status() != WL_CONNECTED || !shouldTryUplink())
    return;

  HTTPClient http;
  String url = String(SUPABASE_URL) + "/rest/v1/relay_metrics";
  if (!http.begin(secureClient, url))
    return;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("apikey", SUPABASE_KEY);
  http.addHeader("Authorization", String("Bearer ") + SUPABASE_KEY);
  http.setTimeout(4000);
  http.POST(postPayload);
  http.end();
}

// Drive the plug ON/OFF over HTTP. Mirrors the MQTT Backlog/PulseTime logic in
// writePlugRelay(). Commits r3State + logs the transition only on a confirmed
// HTTP 200; a failure leaves r3State untouched for pollPlugHttpState() to
// reconcile. One immediate retry.
static void plugHttpCommand(bool state)
{
  String cmnd;
  if (state && r3Duration > 0)
  {
    uint32_t dur  = (r3Duration > 64800) ? 64800 : (uint32_t)r3Duration;
    uint32_t pval = (dur < 12) ? dur * 10 : dur + 100;
    cmnd = "Backlog PulseTime1 " + String((unsigned long)pval) + "; Power1 1";
  }
  else if (state)
  {
    cmnd = "Power1 1";
  }
  else
  {
    cmnd = "Backlog PulseTime1 0; Power1 0";
  }

  String body;
  bool ok = plugHttpGet(cmnd, body);
  if (!ok)
  {
    delay(PLUG_HTTP_RETRY_DELAY_MS);
    ok = plugHttpGet(cmnd, body);
  }

  if (ok)
  {
    bool changed = (state != r3State);
    r3State            = state;
    plugHttpReachable  = true;
    plugHttpFailStreak = 0;
    if (changed)
      logR3Transition(state);
    LOGF("R3 (Plug/HTTP) -> %s\n", state ? "ON" : "OFF");
  }
  else
  {
    LOGLN("[R3] HTTP command to plug failed");
  }
  publishRelayStatus();
}

// Poll the plug's current Power state over HTTP. Called from loop() every
// PLUG_HTTP_POLL_INTERVAL while plugUseHttp is true. Debounces "offline" over
// PLUG_OFFLINE_FAIL_STREAK consecutive failures; reconciles r3State against the
// plug's real state (external toggles, PulseTime expiry, plug reboot).
void pollPlugHttpState()
{
  String body;
  if (!plugHttpGet("Power", body))
  {
    if (plugHttpFailStreak < 255)
      plugHttpFailStreak++;
    if (plugHttpFailStreak >= PLUG_OFFLINE_FAIL_STREAK)
      plugHttpReachable = false;
    return;
  }

  plugHttpFailStreak = 0;
  plugHttpReachable  = true;

  String up = body;
  up.toUpperCase();
  bool newState;
  if (up.indexOf("\"ON\"") >= 0)
    newState = true;
  else if (up.indexOf("\"OFF\"") >= 0)
    newState = false;
  else
    return; // unparseable — leave state as-is

  if (newState != r3State)
  {
    logR3Transition(newState);
    r3State = newState;
    publishRelayStatus();
  }
}

// =====================================================
// WRITE PLUG RELAY — publish MQTT command to Tasmota plug
// =====================================================

void writePlugRelay(bool state)
{
  if (state)
    relayPausedMs[2] = 0;   // switched on by anything: no longer paused

  if (plugUseHttp)
  {
    plugHttpCommand(state); // owns r3State / logging / publishRelayStatus on success
    return;
  }

  if (!tasmotaPlugEnabled || tasmotaPlugTopic.length() == 0)
    return;

  String backlogTopic = "cmnd/" + tasmotaPlugTopic + "/Backlog";

  if (state && r3Duration > 0)
  {
    // Embed PulseTime so the plug auto-shuts off even if the ESP32 reboots mid-session.
    // PulseTime formula: 1-111 = value × 0.1s; 112-64900 = (value-100)s.
    uint32_t dur  = (r3Duration > 64800) ? 64800 : (uint32_t)r3Duration;
    uint32_t pval = (dur < 12) ? dur * 10 : dur + 100;
    char cmd[64];
    snprintf(cmd, sizeof(cmd), "PulseTime1 %lu; Power1 1", (unsigned long)pval);
    mqttClient.publish(backlogTopic.c_str(), cmd);
    LOGF("R3 (Plug) -> ON (PulseTime=%lus via Backlog)\n", (unsigned long)dur);
  }
  else if (state)
  {
    // ON without a duration — plain command, no PulseTime
    mqttClient.publish(("cmnd/" + tasmotaPlugTopic + "/Power").c_str(), "1");
    LOGLN("R3 (Plug) -> ON");
  }
  else
  {
    // OFF — clear PulseTime first so it doesn't fire after a future reboot
    mqttClient.publish(backlogTopic.c_str(), "PulseTime1 0; Power1 0");
    LOGLN("R3 (Plug) -> OFF (PulseTime cleared)");
  }

  r3State = state;
  logR3Transition(state);   // journal-or-POST the relay_metrics row (one path)
  publishRelayStatus();
}
