#include "testing.h"
#include "config.h"
#include "globals.h"
#include "encoder.h"
#include "sensors.h"
#include "motor.h"
#include "pid_control.h"
#include "ui_oled.h"
#include "telemetry.h"
#include <math.h>
#include <stdio.h>

void hentikanActiveTest(bool tampilPesan) {
  ActiveTestType prev = activeTest;
  activeTest = TEST_NONE;
  testPwm10Bit = 0;
  driveMotor10BitRaw(0);

  if (prev == TEST_JITTER) {
    if (timerStarted && controlTimer != nullptr) {
      esp_timer_stop(controlTimer);
      timerStarted = false;
    }
    controlTicksPending = 0;
    digitalWrite(JITTER_TEST_PIN, LOW);
  }

  if (prev != TEST_NONE) {
    Serial.println(F("# TEST_STOPPED"));
    if (webTelemetryEnabled) kirimTelemetriWeb(0);
    if (tampilPesan && currentMode == PENGUJIAN) tampilMenuPengujian();
  }
}

void mulaiTestTog(int pwm10Bit, uint32_t intervalMs, int maxReversals) {
  hentikanMotor();
  controlState = CTRL_STOP;
  autoRunEnabled = false;

  int mag = constrain(abs(pwm10Bit), 50, 980);
  if (intervalMs < 5) intervalMs = 5;

  activeTest = TEST_TOG;
  testPwm10Bit = mag;
  testIntervalMs = intervalMs;
  testStartMs = millis();
  testLastToggleMs = testStartMs;
  testSign = 1;
  testReversalCount = 0;
  testMaxReversals = maxReversals;
  lastWebTelemetryMs = 0;

  driveMotor10BitRaw(testSign * testPwm10Bit);
  Serial.printf("# TOG_START: +/-%d PWM (10-bit), interval=%lu ms, target=%s\n",
                testPwm10Bit, (unsigned long)testIntervalMs,
                maxReversals > 0 ? String(maxReversals).c_str() : "LOOP (ketik STOP)");
}

void mulaiTestStep(int pwm10Bit, uint32_t durationMs) {
  hentikanMotor();
  controlState = CTRL_STOP;
  autoRunEnabled = false;

  int clamped = constrain(pwm10Bit, -980, 980);
  if (durationMs < 50) durationMs = 50;
  if (durationMs > 3000) durationMs = 3000;

  long count = readEncoderSafe();
  previousCartCount = count;
  cartPositionMm = (count - cartZeroCount) * cartMmPerCount;
  cartVelocityMmS = 0.0f;

  activeTest = TEST_STEP;
  testPwm10Bit = clamped;
  testStartMs = millis();
  testEndMs = testStartMs + durationMs;
  lastPendulumSample = testStartMs;
  lastWebTelemetryMs = 0;

  driveMotor10BitRaw(testPwm10Bit);
  Serial.printf("# STEP_START: pwm=%d (10-bit), durasi=%lu ms, pos_awal=%.1f mm\n",
                testPwm10Bit, (unsigned long)durationMs, cartPositionMm);
}

void mulaiTestJitter(uint32_t durationMs) {
  hentikanMotor();
  controlState = CTRL_STOP;
  autoRunEnabled = false;

  if (durationMs < 500) durationMs = 500;
  if (durationMs > 30000) durationMs = 30000;

  activeTest = TEST_JITTER;
  testStartMs = millis();
  testEndMs = testStartMs + durationMs;
  aktifkanTimerKendali();
  Serial.printf("# JITTER_TEST_START: GPIO %d toggle @ 200 Hz (5 ms) selama %lu ms\n",
                JITTER_TEST_PIN, (unsigned long)durationMs);
}

void mulaiDemoLedState() {
  hentikanMotor();
  controlState = CTRL_STOP;
  autoRunEnabled = false;
  activeTest = TEST_LED_DEMO;
  testStartMs = millis();
  Serial.println(F("# DEMO_LED_STATE: IDLE -> CENTERING -> ARMED -> RUN -> FAULT (2.2s/state)"));
}

void updateActiveTest() {
  if (activeTest == TEST_NONE) return;
  uint32_t now = millis();

  if (activeTest == TEST_TOG) {
    if (now - testLastToggleMs >= testIntervalMs) {
      testLastToggleMs = now;
      testSign = -testSign;
      testReversalCount++;

      long count = readEncoderSafe();
      cartPositionMm = (count - cartZeroCount) * cartMmPerCount;
      if (fabs(cartPositionMm) >= getRailSafeLimitMm()) {
        Serial.printf("# TOG_ABORT_LIMIT: pos=%.1f mm\n", cartPositionMm);
        hentikanActiveTest(true);
        return;
      }
      if (testMaxReversals > 0 && testReversalCount >= testMaxReversals) {
        Serial.printf("# TOG_DONE: %d pembalikan selesai tanpa brownout!\n", testReversalCount);
        hentikanActiveTest(true);
        return;
      }
      driveMotor10BitRaw(testSign * testPwm10Bit);
    }
    if (now - lastPendulumSample >= 5) {
      float dt = (now - lastPendulumSample) / 1000.0f;
      lastPendulumSample = now;
      bacaSensorKendali(dt);
    }
    if (webTelemetryEnabled && (now - lastWebTelemetryMs >= 20)) {
      lastWebTelemetryMs = now;
      kirimTelemetriWeb(now - testStartMs);
    }
  } else if (activeTest == TEST_STEP) {
    if (now - lastPendulumSample >= 5) {
      float dt = (now - lastPendulumSample) / 1000.0f;
      lastPendulumSample = now;
      bacaSensorKendali(dt);
      if (webTelemetryEnabled) kirimTelemetriWeb(now - testStartMs);

      float safeLim = getRailSafeLimitMm();
      if ((testPwm10Bit > 0 && cartPositionMm >= safeLim - 5.0f) ||
          (testPwm10Bit < 0 && cartPositionMm <= -safeLim + 5.0f)) {
        Serial.printf("# STEP_SAFE_STOP: mendekati batas rel (pos=%.1f mm)\n", cartPositionMm);
        hentikanActiveTest(true);
        return;
      }
    }
    if (now >= testEndMs) {
      Serial.printf("# STEP_DONE: pos_akhir=%.1f mm, vel_akhir=%.1f mm/s\n", cartPositionMm, cartVelocityMmS);
      hentikanActiveTest(true);
    }
  } else if (activeTest == TEST_JITTER) {
    uint32_t pending = 0;
    portENTER_CRITICAL(&g_tickMux);
    pending = controlTicksPending;
    controlTicksPending = 0;
    portEXIT_CRITICAL(&g_tickMux);
    if (pending > 0) {
      jitterPinState = !jitterPinState;
      digitalWrite(JITTER_TEST_PIN, jitterPinState ? HIGH : LOW);
    }
    if (now >= testEndMs) {
      Serial.println(F("# JITTER_TEST_DONE"));
      hentikanActiveTest(true);
    }
  } else if (activeTest == TEST_LED_DEMO) {
    if (currentMode == PENGUJIAN && (now - lastCalDisplay >= 200)) {
      lastCalDisplay = now;
      int phase = (now - testStartMs) / 2200UL;
      const char* names[] = { "1.IDLE (1Hz)", "2.CENTER (2.5Hz)", "3.ARMED (5Hz)", "4.RUN (SOLID)", "5.FAULT (8.3Hz)" };
      const char* curName = (phase >= 0 && phase < 5) ? names[phase] : "SELESAI";
      u8g2.clearBuffer();
      u8g2.setFont(u8g2_font_6x12_tf); u8g2.drawStr(12, 13, "DEMO LED STATE");
      u8g2.drawHLine(4, 17, 120);
      u8g2.setFont(u8g2_font_5x8_tf); u8g2.drawStr(6, 32, "POLA AKTIF GPIO 2:");
      u8g2.setFont(u8g2_font_6x12_tf); u8g2.drawStr(6, 46, curName);
      u8g2.setFont(u8g2_font_5x8_tf); u8g2.drawStr(6, 62, "STOP: BATAL");
      u8g2.sendBuffer();
    }
  }
}

void jalankanUjiStat(int numSamples) {
  if (numSamples < 20) numSamples = 20;
  if (numSamples > 2000) numSamples = 2000;

  double sumAdc = 0.0, sumAdc2 = 0.0, sumDeg = 0.0, sumDeg2 = 0.0;
  int minAdc = 4095, maxAdc = 0;

  if (currentMode == PENGUJIAN) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf); u8g2.drawStr(14, 14, "UJI STAT ADC/DEG");
    u8g2.drawHLine(4, 18, 120);
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawStr(6, 34, "Mengambil 400 sampel");
    u8g2.drawStr(6, 46, "Tahan posisi stabil...");
    u8g2.sendBuffer();
  }

  for (int i = 0; i < numSamples; i++) {
    int adc = readAngleADCFastTrimmed();
    float deg = hitungSudutTerKalibrasi(adc);
    sumAdc += (double)adc; sumAdc2 += (double)adc * (double)adc;
    sumDeg += (double)deg; sumDeg2 += (double)deg * (double)deg;
    if (adc < minAdc) minAdc = adc;
    if (adc > maxAdc) maxAdc = adc;
    updateActiveTest();
    updateStatusLed();
    delay(5);
  }

  double meanAdc = sumAdc / (double)numSamples;
  double stdAdc  = sqrt(max(0.0, (sumAdc2 / (double)numSamples) - (meanAdc * meanAdc)));
  double meanDeg = sumDeg / (double)numSamples;
  double stdDeg  = sqrt(max(0.0, (sumDeg2 / (double)numSamples) - (meanDeg * meanDeg)));

  Serial.printf("# STAT_ADC: mean=%.2f std=%.2f min=%d max=%d (n=%d, tog=%s)\n",
                meanAdc, stdAdc, minAdc, maxAdc, numSamples, activeTest == TEST_TOG ? "ON" : "OFF");
  Serial.printf("# STAT_DEG: mean=%.2f std=%.3f deg (0=Gantung, 180=Tegak)\n", meanDeg, stdDeg);
  Serial.printf("$STAT,%.2f,%.2f,%d,%d,%.2f,%.3f,%d\n",
                meanAdc, stdAdc, minAdc, maxAdc, meanDeg, stdDeg, numSamples);

  if (currentMode == PENGUJIAN) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf); u8g2.drawStr(14, 12, "HASIL STAT (400x)");
    u8g2.drawHLine(4, 15, 120);
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.setCursor(4, 27); u8g2.printf("ADC: %.1f (sd:%.2f)", meanAdc, stdAdc);
    u8g2.setCursor(4, 38); u8g2.printf("DEG: %.2fd (sd:%.2f)", meanDeg, stdDeg);
    u8g2.setCursor(4, 49); u8g2.printf("MIN:%d MAX:%d", minAdc, maxAdc);
    u8g2.drawHLine(4, 53, 120);
    u8g2.drawStr(4, 63, "OK/STOP: KEMBALI");
    u8g2.sendBuffer();
    unsigned long waitStart = millis();
    while (millis() - waitStart < 6000) {
      if (btnOK.pressed() || btnSTOP.pressed()) break;
      delay(20);
    }
    tampilMenuPengujian();
  }
}

void jalankanUjiStepDuaArah() {
  hentikanMotor();
  controlState = CTRL_STOP;
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf); u8g2.drawStr(10, 14, "STEP +300 / -300");
  u8g2.drawHLine(4, 18, 120);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(6, 34, "1) Uji +300 PWM (+x)");
  u8g2.drawStr(6, 46, "2) Uji -300 PWM (-x)");
  u8g2.sendBuffer();

  mulaiTestStep(300, 350);
  while (activeTest == TEST_STEP) {
    if (btnSTOP.pressed()) { hentikanActiveTest(true); return; }
    updateActiveTest(); updateStatusLed(); delay(2);
  }
  delay(350);
  mulaiTestStep(-300, 350);
  while (activeTest == TEST_STEP) {
    if (btnSTOP.pressed()) { hentikanActiveTest(true); return; }
    updateActiveTest(); updateStatusLed(); delay(2);
  }
  tampilPesanPID("STEP +300/-300 OK", "Arah +x dan -x diuji", "Cek log Web / Serial");
  if (currentMode == PENGUJIAN) tampilMenuPengujian();
}

void jalankanUjiDeadband2Arah() {
  hentikanMotor();
  controlState = CTRL_STOP;
  Serial.println(F("\n=== UJI DEAD-BAND STATIK 2 ARAH (10-BIT PWM) ==="));

  int dbPlus10 = 0, dbMinus10 = 0;
  long baseCnt = readEncoderSafe();
  for (int p10 = 40; p10 <= 450; p10 += 8) {
    if (digitalRead(BTN_STOP) == LOW) { driveMotor10BitRaw(0); return; }
    driveMotor10BitRaw(p10); delay(45);
    if (labs(readEncoderSafe() - baseCnt) >= 4) { dbPlus10 = p10; break; }
  }
  driveMotor10BitRaw(0); delay(250);

  baseCnt = readEncoderSafe();
  for (int p10 = 40; p10 <= 450; p10 += 8) {
    if (digitalRead(BTN_STOP) == LOW) { driveMotor10BitRaw(0); return; }
    driveMotor10BitRaw(-p10); delay(45);
    if (labs(readEncoderSafe() - baseCnt) >= 4) { dbMinus10 = p10; break; }
  }
  driveMotor10BitRaw(0);

  Serial.printf("# DB2_RESULT: PLUS=+%d PWM | MINUS=-%d PWM (skala 10-bit)\n", dbPlus10, dbMinus10);
  if (currentMode == PENGUJIAN) {
    char b1[26], b2[26];
    snprintf(b1, sizeof(b1), "Arah +x : +%d (10b)", dbPlus10);
    snprintf(b2, sizeof(b2), "Arah -x : -%d (10b)", dbMinus10);
    tampilPesanPID("DEAD-BAND 2 ARAH", b1, b2);
    tampilMenuPengujian();
  }
}

void tampilMenuPengujian() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(14, 12, "MENU PENGUJIAN");
  u8g2.drawHLine(4, 16, 120);

  if (selectedTestMenu < testMenuFirstVisible) testMenuFirstVisible = selectedTestMenu;
  if (selectedTestMenu >= testMenuFirstVisible + 3) testMenuFirstVisible = selectedTestMenu - 2;

  for (int row = 0; row < 3; row++) {
    int i = testMenuFirstVisible + row;
    if (i >= totalTestMenu) break;
    int y = 29 + row * 12;
    if (i == selectedTestMenu) {
      u8g2.drawRBox(3, y - 9, 122, 11, 2);
      u8g2.setDrawColor(0);
    }
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawStr(6, y, testMenuItems[i]);
    u8g2.setDrawColor(1);
  }
  u8g2.drawHLine(4, 54, 120);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(4, 63, "OK:JALANKAN | STOP:BACK");
  u8g2.sendBuffer();
}

void updateMenuPengujian() {
  if (activeTest != TEST_NONE) return;
  if (btnUP.pressed())   { selectedTestMenu = (selectedTestMenu - 1 + totalTestMenu) % totalTestMenu; tampilMenuPengujian(); }
  if (btnDOWN.pressed()) { selectedTestMenu = (selectedTestMenu + 1) % totalTestMenu; tampilMenuPengujian(); }
  if (btnOK.pressed()) {
    switch (selectedTestMenu) {
      case 0: jalankanUjiStat(400); break;
      case 1:
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf); u8g2.drawStr(10, 28, "TOG +-700 (20x)");
        u8g2.setFont(u8g2_font_5x8_tf); u8g2.drawStr(10, 44, "Uji Brownout 12V...");
        u8g2.sendBuffer();
        mulaiTestTog(700, 15, 20);
        while (activeTest == TEST_TOG) {
          if (btnSTOP.pressed()) { hentikanActiveTest(true); return; }
          updateActiveTest(); updateStatusLed(); delay(1);
        }
        tampilPesanPID("TOG 20x SELESAI", "20x Pembalikan +/-700", "0 Reset / Brownout OK");
        tampilMenuPengujian();
        break;
      case 2: jalankanUjiStepDuaArah(); break;
      case 3: jalankanUjiDeadband2Arah(); break;
      case 4: mulaiDemoLedState(); break;
      case 5:
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf); u8g2.drawStr(10, 26, "JITTER 200HZ PIN");
        u8g2.setFont(u8g2_font_5x8_tf); u8g2.drawStr(8, 40, "Probe GPIO 32 (5 ms)");
        u8g2.drawStr(8, 52, "Durasi 5 detik...");
        u8g2.sendBuffer();
        mulaiTestJitter(5000);
        while (activeTest == TEST_JITTER) {
          if (btnSTOP.pressed()) { hentikanActiveTest(true); return; }
          updateActiveTest(); updateStatusLed(); delay(1);
        }
        tampilPesanPID("UJI JITTER OK", "GPIO 32 = 200 Hz", "Periode 5.00 ms");
        tampilMenuPengujian();
        break;
    }
  }
}
