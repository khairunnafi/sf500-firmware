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
void tickStabiliseSkip();
void loadSmartCalibration();
void saveSmartCalibration();
void loadRainResetState();
void checkRainDailyReset();
