#pragma once
#include <Arduino.h>

void tampilMenuPengujian();
void updateMenuPengujian();
void hentikanActiveTest(bool tampilPesan = false);
void updateActiveTest();

void jalankanUjiStat(int numSamples = 400);
void mulaiTestTog(int pwm10Bit, uint32_t intervalMs, int maxReversals = 0);
void mulaiTestStep(int pwm10Bit, uint32_t durationMs = 500);
void jalankanUjiStepDuaArah();
void jalankanUjiDeadband2Arah();
void mulaiTestJitter(uint32_t durationMs = 5000);
void mulaiDemoLedState();
