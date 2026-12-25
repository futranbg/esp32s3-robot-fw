#pragma once
#include <Arduino.h>

// Wi-Fi CSI presence/motion sensing + radar bins (fw1.2.1)
void csiSenseBegin();
void csiSenseLoop();
void csiSenseSetBusy(bool busy);
bool csiSensePresent();
bool csiSenseMotion();
bool csiSenseEnabled();
void csiSenseSetEnabled(bool en);
void csiSenseSetHoldMs(uint32_t ms);
void csiSenseSetThr(float thr);
bool csiSenseStartCalib(uint32_t ms = 10000);
String csiSenseJson();
String csiRadarJson();
bool csiSenseGlance();
