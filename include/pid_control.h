#pragma once
#include <Arduino.h>

float getHalfRailMm();
float getRailSafeLimitMm();

void aktifkanTimerKendali();
void resetPID();
float hitungCascadePID(float dt);
void prosesTickKendali();

void mulaiMonitorPendulum();
void mulaiAutoCenterCart();
void updateAutoCenterCart();
void siapkanPosisiArm();
void mulaiSesiRunOtomatis();
void evaluasiPerformaRun(const char* alasan);
void akhiriSesiRun(const char* alasan);
void updatePendulum();
const char* getControlStateStr();
