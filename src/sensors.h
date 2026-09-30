#pragma once
#include "globals.h"

// =====================================================
// SENSORS.H
// Sensor init/scan, RS485/Modbus read, EC averaging, auto-dosing
// =====================================================

void initSensors();
void readSensors();
void updateECAverage(float reading);
void checkAutoDosing();
// True while auto-dosing is in a pump phase (PRE_MIX / DOSING / POST_MIX).
bool autoCycleActive();
// Writes the held per-dose activity row (if any), with `suffix` appended. Called when the
// dose's response check resolves, and by anything that ends the cycle early.
void flushPendingDoseLog(const char* suffix);
void tickStabiliseSkip();
void loadSmartCalibration();
void saveSmartCalibration();
void markSmartUncalibrated(); // stop trusting the stored rate (RAM + NVS flag)
void loadRainResetState();
void checkRainDailyReset();
