#pragma once
#include <Arduino.h>

// Wi-Fi CSI presence/motion sensing (fw1.1.0)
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
