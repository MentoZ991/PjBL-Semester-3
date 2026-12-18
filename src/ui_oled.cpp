#include "ui_oled.h"
#include "config.h"
#include "globals.h"
#include "storage.h"
#include "pid_control.h"
#include "testing.h"
#include <Wire.h>
#include <stdlib.h>

static float* getPidPointer(int idx) {
  switch (idx) {
    case 0: return &Kp_ang;
    case 1: return &Ki_ang;
    case 2: return &Kd_ang;
    case 3: return &Kp_pos;
    case 4: return &Ki_pos;
    case 5: return &Kd_pos;
    case 6: return &pwmMinMove;
    default: return nullptr;
  }
}

static float getPidStep(int idx, bool fine) {
  switch (idx) {
    case 0: return fine ? 0.5f : 2.0f;
    case 1: return fine ? 0.1f : 0.5f;
    case 2: return fine ? 0.05f : 0.25f;
    case 3: return fine ? 0.0005f : 0.002f;
    case 4: return fine ? 0.0002f : 0.001f;
    case 5: return fine ? 0.0005f : 0.002f;
    case 6: return fine ? 5.0f : 20.0f;
    default: return 0.1f;
  }
}

static int getPidDecimals(int idx) {
  if (idx == 6) return 0;
  return (idx <= 2) ? 2 : 4;
}

void initOled() {
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);
  u8g2.setBusClock(400000);
  u8g2.setI2CAddress(0x3C * 2);
  u8g2.begin();

  g_oledMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(oledRunTask, "oled_core0", 4096, nullptr, 1, &g_oledTaskHandle, 0);
}

void updateStatusLed() {
  uint32_t ms = millis();
  ControlState st = controlState;

  if (activeTest == TEST_LED_DEMO) {
    uint32_t elapsed = ms - testStartMs;
    int phase = (elapsed / 2200UL);
    if (phase == 0) st = CTRL_IDLE;
    else if (phase == 1) st = CTRL_CENTERING;
    else if (phase == 2) st = CTRL_ARMED;
    else if (phase == 3) st = CTRL_RUN;
    else if (phase == 4) st = CTRL_FAULT;
    else {
      activeTest = TEST_NONE;
      digitalWrite(LED_PIN, LOW);
      Serial.println(F("# DEMO_LED_SELESAI"));
      if (currentMode == PENGUJIAN) tampilMenuPengujian();
      return;
    }
  }

  bool ledOn = false;
  if (activeTest == TEST_TOG || activeTest == TEST_STEP || activeTest == TEST_JITTER) {
    ledOn = ((ms % 160UL) < 80UL);
  } else {
    switch (st) {
      case CTRL_RUN:       ledOn = true; break;
      case CTRL_ARMED:     ledOn = ((ms % 200UL) < 100UL); break;
      case CTRL_CENTERING: ledOn = ((ms % 400UL) < 200UL); break;
      case CTRL_FAULT:     ledOn = ((ms % 120UL) < 60UL); break;
      case CTRL_IDLE:
      case CTRL_STOP:
      default:             ledOn = ((ms % 1000UL) < 100UL); break;
    }
  }
  digitalWrite(LED_PIN, ledOn ? HIGH : LOW);
}

void tampilBoot() {
  unsigned long elapsed = millis() - bootStart;
  int progress = constrain((int)((elapsed * 100UL) / 1200UL), 0, 100);
  int fillWidth = (progress * 96) / 100;

  char text[18] = "INITIALIZING";
  for (int i = 0; i < bootDotCount; i++) {
    text[12 + i] = '.';
    text[13 + i] = '\0';
  }

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(22, 26, text);
  u8g2.drawRFrame(14, 34, 100, 10, 2);
  if (fillWidth > 0) u8g2.drawBox(16, 36, fillWidth, 6);
  u8g2.sendBuffer();
}

void updateBoot() {
  unsigned long now = millis();
  unsigned long elapsed = now - bootStart;
  if (elapsed < 1200) {
    if (now - bootUpdate >= 30) {
      bootUpdate = now;
      bootDotCount = (elapsed / 250) % 4;
      tampilBoot();
    }
  } else {
    currentMode = MENU;
    selectedMenu = 0;
    tampilMenu();
  }
}

void tampilMenu() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(29, 13, "PILIH MENU");
  u8g2.drawHLine(4, 19, 120);

  if (selectedMenu < menuFirstVisible) menuFirstVisible = selectedMenu;
  if (selectedMenu >= menuFirstVisible + 3) menuFirstVisible = selectedMenu - 2;

  for (int row = 0; row < 3; row++) {
    int i = menuFirstVisible + row;
    if (i >= totalMenu) break;
    int y = 33 + row * 14;
    if (i == selectedMenu) {
      u8g2.drawRBox(3, y - 11, 122, 14, 2);
      u8g2.setDrawColor(0);
    }
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(13, y, menuItems[i]);
    u8g2.setDrawColor(1);
  }
  u8g2.sendBuffer();
}

void tampilPesanPID(const char* judul, const char* baris1, const char* baris2) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(14, 15, judul);
  u8g2.drawHLine(4, 20, 120);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(8, 36, baris1);
  u8g2.drawStr(8, 49, baris2);
  u8g2.sendBuffer();
  delay(900);
}

void tampilHasilAnalisis() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(4, 11, "ANALISIS PERFORMA PID");
  u8g2.drawHLine(4, 14, 120);

  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setCursor(4, 24);
  u8g2.print("SKOR:"); u8g2.print(lastStabilityScore);
  u8g2.print("% | T:"); u8g2.print(lastRunDurationS, 1); u8g2.print("s");

  u8g2.setCursor(4, 34);
  u8g2.print("RMS:"); u8g2.print(lastRmsAngleDeg, 1);
  u8g2.print("d OSC:"); u8g2.print(lastOscFreqHz, 1); u8g2.print("Hz");

  u8g2.setCursor(4, 44);
  u8g2.print("KP:"); u8g2.print(Kp_ang, 1);
  u8g2.print(" KD:"); u8g2.print(Kd_ang, 2);
  u8g2.print(" M:"); u8g2.print((int)pwmMinMove);

  u8g2.drawStr(4, 53, lastLastReason);
  u8g2.drawHLine(4, 55, 120);
  u8g2.drawStr(4, 63, "STOP: KEMBALI KE MENU");
  u8g2.sendBuffer();
}

void tampilMenuPID() {
  if (pidAnalysisView) { tampilHasilAnalisis(); return; }

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(24, 12, "TUNING PID");
  u8g2.drawHLine(4, 16, 120);

  if (pidEditing && selectedPidMenu >= 0 && selectedPidMenu <= 6) {
    float* valPtr = getPidPointer(selectedPidMenu);
    float stepVal = getPidStep(selectedPidMenu, pidFineStep);
    int dec = getPidDecimals(selectedPidMenu);

    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawStr(4, 26, pidMenuItems[selectedPidMenu]);
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.setCursor(16, 40);
    u8g2.print("< "); u8g2.print(*valPtr, dec); u8g2.print(" >");
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.setCursor(4, 51);
    u8g2.print(pidFineStep ? "HALUS +/-" : "KASAR +/-"); u8g2.print(stepVal, dec);
    u8g2.drawHLine(4, 54, 120);
    u8g2.drawStr(4, 63, "OK:STEP | STOP:SIMPAN");
    u8g2.sendBuffer();
    return;
  }

  if (selectedPidMenu < pidMenuFirstVisible) pidMenuFirstVisible = selectedPidMenu;
  if (selectedPidMenu >= pidMenuFirstVisible + 3) pidMenuFirstVisible = selectedPidMenu - 2;

  for (int row = 0; row < 3; row++) {
    int i = pidMenuFirstVisible + row;
    if (i >= totalPidMenu) break;
    int y = 29 + row * 12;
    if (i == selectedPidMenu) {
      u8g2.drawRBox(3, y - 9, 122, 11, 2);
      u8g2.setDrawColor(0);
    }
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawStr(6, y, pidMenuItems[i]);
    if (i >= 0 && i <= 6) {
      float* valPtr = getPidPointer(i);
      int dec = getPidDecimals(i);
      int xVal = (i == 6) ? 96 : ((i <= 2) ? 90 : 88);
      u8g2.setCursor(xVal, y);
      u8g2.print(*valPtr, dec);
    } else if (i == 7) {
      u8g2.setCursor(94, y);
      u8g2.print(lastStabilityScore); u8g2.print("%");
    }
    u8g2.setDrawColor(1);
  }
  u8g2.drawHLine(4, 54, 120);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(4, 63, "OK:UBAH | STOP:KEMBALI");
  u8g2.sendBuffer();
}

void updateMenuPID() {
  if (pidAnalysisView) return;
  if (pidEditing && selectedPidMenu >= 0 && selectedPidMenu <= 6) {
    float* valPtr = getPidPointer(selectedPidMenu);
    float stepVal = getPidStep(selectedPidMenu, pidFineStep);
    if (btnUP.pressed()) {
      *valPtr += stepVal;
      if (selectedPidMenu == 6 && *valPtr > 600.0f) *valPtr = 600.0f;
      simpanSatuParamPID(selectedPidMenu);
      tampilMenuPID();
    }
    if (btnDOWN.pressed()) {
      *valPtr -= stepVal;
      if (*valPtr < 0.0f) *valPtr = 0.0f;
      simpanSatuParamPID(selectedPidMenu);
      tampilMenuPID();
    }
    if (btnOK.pressed()) { pidFineStep = !pidFineStep; tampilMenuPID(); }
    return;
  }
  if (btnUP.pressed())   { selectedPidMenu = (selectedPidMenu - 1 + totalPidMenu) % totalPidMenu; tampilMenuPID(); }
  if (btnDOWN.pressed()) { selectedPidMenu = (selectedPidMenu + 1) % totalPidMenu; tampilMenuPID(); }
  if (btnOK.pressed()) {
    if (selectedPidMenu >= 0 && selectedPidMenu <= 6) {
      pidEditing = true; pidFineStep = false; tampilMenuPID();
    } else if (selectedPidMenu == 7) {
      pidAnalysisView = true; tampilHasilAnalisis();
    } else if (selectedPidMenu == 8) {
      Kp_ang = 38.0f;  Ki_ang = 0.00f;   Kd_ang = 4.20f;
      Kp_pos = 0.0075f; Ki_pos = 0.0020f; Kd_pos = 0.0100f;
      pwmMinMove = 200.0f;
      pendulumPrefs.putBool("pwm_min_10b", true);
      simpanPIDKeFlash();
      tampilPesanPID("RESET DEFAULT", "Cascade PID Stabil", "Tersimpan ke Flash");
      tampilMenuPID();
    }
  }
}

void oledRunTask(void* param) {
  (void)param;
  for (;;) {
    if (g_oledRunTaskActive && g_oledMutex != nullptr) {
      OledRunSnapshot snap;
      portENTER_CRITICAL(&g_oledSnapMux);
      snap = g_oledSnap;
      portEXIT_CRITICAL(&g_oledSnapMux);

      if (xSemaphoreTake(g_oledMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        if (g_oledRunTaskActive) {
          char angleText[14], velocityText[14];
          dtostrf(snap.angleDeg, 5, 1, angleText);
          dtostrf(snap.angularVelocity, 5, 1, velocityText);

          u8g2.clearBuffer();
          u8g2.setFont(u8g2_font_6x12_tf);
          u8g2.drawStr(3, 11, "CASCADE PID");
          u8g2.drawStr(92, 11, "RUN");
          u8g2.drawHLine(3, 15, 122);
          u8g2.setFont(u8g2_font_5x8_tf);
          u8g2.drawStr(4, 27, "ANGLE:"); u8g2.drawStr(41, 27, angleText); u8g2.drawStr(80, 27, "deg");
          u8g2.drawStr(4, 38, "OMEGA:"); u8g2.drawStr(41, 38, velocityText); u8g2.drawStr(80, 38, "deg/s");
          u8g2.setCursor(4, 49);
          u8g2.print("POS:"); u8g2.print(snap.cartPositionMm, 1); u8g2.print("mm U:"); u8g2.print(snap.pwm10Bit);
          u8g2.drawHLine(3, 53, 122);
          u8g2.setCursor(4, 63);
          u8g2.print("P:"); u8g2.print(snap.kpAng, 1);
          u8g2.print(" I:"); u8g2.print(snap.kiAng, 1);
          u8g2.print(" D:"); u8g2.print(snap.kdAng, 2);
          u8g2.sendBuffer();
        }
        xSemaphoreGive(g_oledMutex);
      }
      vTaskDelay(pdMS_TO_TICKS(150));
    } else {
      vTaskDelay(pdMS_TO_TICKS(80));
    }
  }
}

void tampilPendulum() {
  char angleText[14], velocityText[14];
  dtostrf(angleDeg, 5, 1, angleText);
  dtostrf(angularVelocity, 5, 1, velocityText);
  float armSafeLimit = max(5.0f, getRailSafeLimitMm() - 8.0f);

  const char* stateText = "IDLE";
  if (controlState == CTRL_CENTERING) stateText = "CTR";
  else if (controlState == CTRL_ARMED) stateText = autoRunEnabled ? "AUTO" : "ARM";
  else if (controlState == CTRL_RUN) stateText = "RUN";
  else if (controlState == CTRL_STOP) stateText = "STOP";
  else if (controlState == CTRL_FAULT) stateText = limitTripped ? "LIMIT" : "FALL";

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(3, 11, "CASCADE PID");
  u8g2.drawStr(92, 11, stateText);
  u8g2.drawHLine(3, 15, 122);

  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(4, 27, "ANGLE:"); u8g2.drawStr(41, 27, angleText); u8g2.drawStr(80, 27, "deg");
  u8g2.drawStr(4, 38, "OMEGA:"); u8g2.drawStr(41, 38, velocityText); u8g2.drawStr(80, 38, "deg/s");
  u8g2.setCursor(4, 49);
  u8g2.print("POS:"); u8g2.print(cartPositionMm, 1); u8g2.print("mm U:"); u8g2.print(lastAppliedPwm10Bit);
  u8g2.drawHLine(3, 53, 122);

  if (!pendulumCalibrated) {
    u8g2.drawStr(4, 63, "KALIBRASI 180d DULU");
  } else if (controlState == CTRL_CENTERING) {
    u8g2.drawStr(4, 63, "KE TENGAH -> 0.0 mm...");
  } else if (controlState == CTRL_IDLE || controlState == CTRL_STOP) {
    u8g2.drawStr(4, 63, "OK: AKTIFKAN AUTO-RUN");
  } else if (controlState == CTRL_ARMED) {
    if (fabs(cartPositionMm) >= armSafeLimit) {
      u8g2.drawStr(4, 63, "PINGGIR! DN:SET TENGAH");
    } else if (uprightHoldStartMs > 0) {
      int pct = constrain((int)(((millis() - uprightHoldStartMs) * 100UL) / AUTO_HOLD_MS), 0, 100);
      u8g2.setCursor(4, 63); u8g2.print("OK! START DALAM "); u8g2.print(pct); u8g2.print("%");
    } else {
      u8g2.setCursor(4, 63); u8g2.print("TEGAK 180+-"); u8g2.print((int)roundf(armAngleTolDeg)); u8g2.print("d (AUTO)");
    }
  } else if (controlState == CTRL_FAULT) {
    u8g2.drawStr(4, 63, limitTripped ? "LIMIT UJUNG! KE TENGAH" : "SIAP UJI ULANG...");
  } else {
    u8g2.setCursor(4, 63);
    u8g2.print("P:"); u8g2.print(Kp_ang, 1);
    u8g2.print(" I:"); u8g2.print(Ki_ang, 1);
    u8g2.print(" D:"); u8g2.print(Kd_ang, 2);
  }
  u8g2.sendBuffer();
}
