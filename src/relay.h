#pragma once
#include "globals.h"

// =====================================================
// RELAY.H
// Relay GPIO control, timed relay, schedule check, serial commands
// =====================================================

void writeRelay(uint8_t num, bool state);
// millis() of each relay's last real OFF->ON / ON->OFF edge (set by writeRelay only when
// the state actually changes) — lets auto-dosing measure how long the pump really ran.
extern unsigned long relayOnAtMs[2];
extern unsigned long relayOffAtMs[2];
void checkRelayTimers();
void checkSchedules();
void checkRefillCutoff();
void handleSerialCommands();
