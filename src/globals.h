#pragma once

// =====================================================
// GLOBALS.H — Shared types, structs, and extern declarations
// All variables are DEFINED in main.cpp
// =====================================================

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <ESPmDNS.h>
#include <PubSubClient.h>
#include <ModbusMaster.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <vector>
#include <algorithm>
#include "config.h"
#include "netstate.h"   // RunState + haveUplink() connectivity signal

// =====================================================
// TYPES & STRUCTS
// =====================================================

enum WiFiState
{
  STATE_PORTAL,
  STATE_CONNECTING,
  STATE_ONLINE
};

struct NetItem
{
  String  ssid;
  int32_t rssi;
  bool    secure;
};

struct SensorData
{
  float ec        = 0.0f;
  float temp      = 0.0f;
  float wl        = 0.0f;
  float wlExtra[2] = {0.0f, 0.0f}; // readings for any WL sensors beyond the primary (see wlExtraIds)
  bool  wlExtraOk[2] = {false, false}; // true only if that extra's latest Modbus read succeeded — never publish/upload a stale or never-read value
  float ambHumid  = 0.0f; // shared by the old Ambient sensor and the new MET sensor's humidity
  float ambTemp   = 0.0f; // shared by the old Ambient sensor and the new MET sensor's temperature
  float ambLux    = 0.0f; // shared by the old Ambient sensor and the new MET sensor's lux
  float rainfall  = 0.0f; // mm (rain bucket: raw register * 0.1)
  float windSpeed = 0.0f; // m/s (MET sensor)
  float windDir   = 0.0f; // degrees, 0=N clockwise (MET sensor)
  float noise     = 0.0f; // dB (MET sensor)
  float pm25      = 0.0f; // ug/m3 (MET sensor)
  float pm10      = 0.0f; // ug/m3 (MET sensor)
  bool  hasData   = false;
};

struct Schedule
{
  uint32_t id;
  String   name;
  uint8_t  relayNum;
  uint8_t  hour;
  uint8_t  minute;
  uint16_t duration;
  bool     enabled;
  bool     days[7];
};

// =====================================================
// GLOBAL VARIABLE DECLARATIONS (defined in main.cpp)
// =====================================================

// Core objects
extern WiFiClient       espClient;
extern WiFiClientSecure secureClient;
extern PubSubClient     mqttClient;
extern ModbusMaster     modbus;
extern Preferences      wifiPrefs;
extern WebServer        portalServer;
extern DNSServer        dnsServer;

// WiFi state
extern WiFiState            wifiState;
extern std::vector<NetItem> scanList;

// Cellular fallback — true once the onboard 4G modem has been detected.
// Set by lazy detection on first WiFi failure (see main.cpp loop()), never
// during a normal boot. Non-4G boards leave this false forever.
extern bool                 cellularCapable;
// Latch so the ~11s modem probe runs at most once per boot even if WiFi
// keeps failing on a board with no modem.
extern bool                 cellularDetectAttempted;

// Which network path is currently carrying MQTT + Supabase traffic. Supabase
// HTTPS callers branch on this: WiFi uses HTTPClient over secureClient,
// cellular uses ArduinoHttpClient over the modem's software-TLS client
// (cellular.cpp). The state machine that flips this lives in main.cpp loop().
enum NetworkTransport { TRANSPORT_WIFI, TRANSPORT_CELLULAR };
extern NetworkTransport     activeTransport;

// device_management.cellular_apn — APN for this unit's onboard 4G SIM.
// Empty => cellular fallback stays inert even if the modem is present.
// Refreshed by fetchDeviceConfig().
extern String               cellularApn;
extern bool                 portalMode;
extern unsigned long        portalConnectStartMs;
extern unsigned long        portalStartedAt;

// Device identity
extern String deviceMAC;
extern String deviceName;
extern String lastSix;
extern bool   isRegistered;

// MQTT topics
extern String mqttTopicData;
extern String topicRelayUpdate;
extern String topicRelayStatus;
extern String topicWifiCmd;
extern String topicDeviceCmd;

// Pending WiFi commands (set in callback, executed in loop to avoid re-entrancy)
extern bool pendingWifiForget;
extern bool pendingWifiPortal;

// Pending sensor rescan (set in callback, executed in loop to avoid re-entrancy)
extern bool pendingRescan;

// Pending auto-dosing alarm reset (set in callback, executed in loop to avoid re-entrancy)
extern bool pendingAutoDosingReset;
extern uint32_t rescanSeq; // increments each time a rescan actually completes — lets the
                            // dashboard detect completion even when the result is unchanged

// Sensor state
extern uint8_t    ecSensorId;
extern uint8_t    wlSensorId;    // primary (lowest-ID) WL sensor — the dosing/mixing tank, unchanged semantics
extern uint8_t    wlExtraIds[2]; // any additional WL sensors found beyond the primary, ascending ID order
extern uint8_t    wlExtraCount;
extern uint8_t    ambSensorId;
extern uint8_t    rainSensorId;
extern int        lastRainResetDay; // local-day-of-month of last rain counter reset; -1 if never
extern bool       ecSensorFound;
extern bool       wlSensorFound;
extern bool       ambSensorFound;
extern bool       rainSensorFound;
extern uint8_t    metSensorId;
extern bool       metSensorFound;
// Which sensor actually wrote the shared sensors.ambTemp/ambHumid/ambLux
// fields on the most recent successful read — distinct from ambSensorFound
// (boot-time presence only). uploadSensorReadings() (cloud.cpp) needs this,
// not presence, to tag readings under the right sensor_id in the rare case
// both Ambient and MET are present and Ambient's read fails on a given tick.
extern bool       ambDataFromAmbient;
extern SensorData sensors;

// Relay state
extern bool          relayStates[2];
extern unsigned long relayTimers[2];
extern unsigned int  relayDurations[2];
// true while R1/R2's timer was set by auto-dosing (so its expiry isn't logged
// as a user "timer complete" event); false for manual and scheduled timers.
extern bool          relayTimerAuto[2];
// Time left (ms) of a paused manual timer for R1, R2, plug; 0 = not paused.
// Any ON write to that relay clears it (writeRelay / writePlugRelay).
extern unsigned long relayPausedMs[3];

// Tasmota Plug (Relay 3)
extern String        tasmotaPlugTopic;
extern bool          tasmotaPlugEnabled;
extern bool          r3State;
extern unsigned long r3Timer;
extern unsigned int  r3Duration;
extern String        plugMode;         // "refill" | "fertigate" | "custom"
extern float          refillCutoffMm;  // 0 until fetched; guard with > 0 before use

// Tasmota Plug — local HTTP transport (docs/plug-http-control.md)
// Active when plugHttpHost is non-empty: controller drives the plug over its LAN
// /cm API instead of MQTT. plugUseHttp is recomputed in fetchDeviceConfig().
extern String        plugHttpHost;         // device_management.tasmota_plug_host; "" => MQTT transport
extern bool          plugUseHttp;          // tasmotaPlugEnabled && plugHttpHost.length() > 0
extern IPAddress     plugHttpHostIp;       // cached resolved address; IPAddress() until resolved
extern unsigned long lastPlugHostResolve;
extern bool          plugHttpReachable;    // debounced reachability -> plug.online in the data payload
extern uint8_t       plugHttpFailStreak;   // consecutive failed polls
extern unsigned long lastPlugHttpPoll;

// EC automation — config
extern bool          autoDosing;
extern bool          autoMixing;
extern float         ecTarget;
extern float         ecMinusHys;
extern unsigned int  dosingTime;

// Smart Dosing
extern bool          smartDosing;
extern bool          smartCalibrated;
extern bool          smartCalPhase;
extern float         ecRiseRate;
extern float         wlDropRate;
extern float         wlBeforeCal;
extern float         wlAtCal;           // WL at calibration time — persisted to NVS for WL correction
extern unsigned int  computedDoseTime;
extern unsigned int  actualCalDuration; // actual calibration dose length used (≥ SMART_CAL_DURATION)
extern int           calRetryCount;     // consecutive calibration failures (separate from production doses)

// EC automation — rolling average
extern float         ecReadings[EC_SAMPLES];
extern int           ecReadingIndex;
extern int           ecReadingCount;
extern float         ecAverage;

// EC automation — state machine
enum AutoDosingState {
  AUTO_IDLE,
  AUTO_STARTUP_WAIT,
  AUTO_SAMPLING,
  AUTO_PRE_MIX,
  AUTO_DOSING,
  AUTO_POST_MIX,
  AUTO_COOLDOWN,
  AUTO_STABILISING,
  AUTO_ALARM
};
extern AutoDosingState autoState;

// Which condition put the state machine into AUTO_ALARM — needed so the
// refill-completion auto-reset (checkAutoDosing) can tell "No EC response"
// apart from the other two AUTO_ALARM causes, which it must leave alone.
enum AutoDosingAlarmReason {
  ALARM_REASON_NONE,
  ALARM_REASON_NO_EC_RESPONSE,
  ALARM_REASON_EC_CEILING,
  ALARM_REASON_SMART_CAL_FAILED,
  ALARM_REASON_EC_DATA_UNAVAILABLE // AUTO_SAMPLING stall guard — probe present but not
                                    // producing usable reads; refill can't fix this, so
                                    // intentionally excluded from the refill auto-recovery
                                    // checks below (those only match ALARM_REASON_NO_EC_RESPONSE)
};
extern AutoDosingAlarmReason lastAlarmReason;
extern unsigned long   autoStateEnteredAt;
extern float           preDoseEC;
extern int             consecutiveIneffectiveDoses;
extern int             dosesToday;
extern int             lastDoseDay;
extern time_t          lastDoseTimestamp;
extern unsigned long   doseEndTime;
extern int             stabiliseSkipCount;
extern unsigned int    activeDoseTime;     // actual duration used this cycle (smart or fixed)
extern unsigned int    minWlDosing;        // min water level mm before dosing fires (0=disabled)
extern bool            lastDoseAborted;    // true if last dose ended via P0 early abort
extern unsigned int    actualDoseElapsed;  // seconds the relay actually ran (< activeDoseTime on abort)

// Timing state
extern unsigned long lastSensorRead;
extern unsigned long lastSensorUpload;
extern unsigned long lastStatusUpdate;
extern unsigned long lastConfigCheck;
extern unsigned long lastScheduleCheck;
extern unsigned long lastScheduleFetch;
extern unsigned long lastOTACheck;

// Schedule storage
extern Schedule      schedules[MAX_SCHEDULES];
extern int           scheduleCount;
extern unsigned long lastTriggeredTime[MAX_SCHEDULES];

// Startup protection
extern unsigned long startupTime;
extern bool          startupComplete;

// Remote serial logging
#ifdef ENABLE_OTA_LOGS
extern String         topicLogs;
extern unsigned long  lastLogPublish;
#endif
