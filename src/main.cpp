#include <Arduino.h>
#include "esp_system.h"
#include "config.h"
#include "types.h"
#include "globals.h"
#include "storage.h"
#include "encoder.h"
#include "sensors.h"
#include "motor.h"
#include "pid_control.h"
#include "ui_oled.h"
#include "calibration.h"
#include "testing.h"
#include "telemetry.h"

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(5);

  if (esp_reset_reason() == ESP_RST_BROWNOUT) {
    Serial.println(F("PERINGATAN: ESP32 RESTART AKIBAT BROWNOUT TEGANGAN!"));
  }

  btnOK.begin(); btnSTOP.begin(); btnUP.begin(); btnDOWN.begin();

  pinMode(LED_PIN, OUTPUT); digitalWrite(LED_PIN, LOW);
  pinMode(JITTER_TEST_PIN, OUTPUT); digitalWrite(JITTER_TEST_PIN, LOW);

  pinMode(BTS_RPWM_PIN, OUTPUT); pinMode(BTS_LPWM_PIN, OUTPUT);
  pinMode(BTS_REN_PIN, OUTPUT);  pinMode(BTS_LEN_PIN, OUTPUT);
  digitalWrite(BTS_REN_PIN, LOW); digitalWrite(BTS_LEN_PIN, LOW);
  setPwmPendulum10Bit();
  analogWrite(BTS_RPWM_PIN, 0); analogWrite(BTS_LPWM_PIN, 0);

  pinMode(PENDULUM_ADC_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(PENDULUM_ADC_PIN, ADC_11db);

  encoderBeginPcnt();
  loadAllPreferences();
  initOled();

  currentMode = BOOT;
  bootStart = millis(); bootUpdate = 0; bootDotCount = 0;
  tampilBoot();
}

void loop() {
  if (currentMode == BOOT) { updateBoot(); return; }

  bacaPerintahSerial();
  updateActiveTest();

  if (btnSTOP.pressed()) {
    if (currentMode == TUNING && pidAnalysisView) {
      pidAnalysisView = false; tampilMenuPID();
    } else if (currentMode == TUNING && pidEditing) {
      pidEditing = false;
      bool ok = simpanPIDKeFlash();
      tampilPesanPID(ok ? "PID TERSIMPAN" : "GAGAL SIMPAN NVS", pidMenuItems[selectedPidMenu], ok ? "Disimpan ke Flash" : "Cek NVS / Power");
      tampilMenuPID();
    } else if (currentMode == KALIBRASI && calAutoMmView) {
      calAutoMmView = false; tampilMenuKalibrasi();
    } else if (currentMode == KALIBRASI && calEditTolView) {
      calEditTolView = false;
      bool ok = simpanFloatTerverifikasi("arm_tol", armAngleTolDeg);
      tampilPesanKalibrasi(ok ? "TOLERANSI DISIMPAN" : "GAGAL SIMPAN NVS", "Zona Auto-Start 180d", "Tersimpan ke Flash:", -99999, armAngleTolDeg);
      tampilMenuKalibrasi();
    } else if (currentMode == KALIBRASI && calEditMarginView) {
      calEditMarginView = false;
      bool ok = simpanFloatTerverifikasi("safe_margin", railSafeMarginMm);
      tampilPesanKalibrasi(ok ? "LIMIT TERSIMPAN" : "GAGAL SIMPAN NVS", "Batas Aman Ujung Rel", "Tersimpan ke Flash:", -99999, railSafeMarginMm);
      tampilMenuKalibrasi();
    } else if (currentMode == KALIBRASI && (calMonitorView || cartCalStage > 0)) {
      calMonitorView = false; cartCalStage = 0; cartStartCaptured = false; tampilMenuKalibrasi();
    } else {
      bool wasRunning = (controlState == CTRL_RUN);
      if (activeTest != TEST_NONE) hentikanActiveTest(false);
      controlState = CTRL_STOP; autoRunEnabled = false; hentikanMotor();
      if (wasRunning) akhiriSesiRun("manual_stop");
      limitTripped = false; cartStartCaptured = false; cartCalStage = 0;
      calMonitorView = calAutoMmView = calEditMarginView = calEditTolView = false;
      pidEditing = pidAnalysisView = false;
      currentMode = MENU; digitalWrite(LED_PIN, LOW); tampilMenu();
    }
  }

  switch (currentMode) {
    case MENU:
      if (btnUP.pressed())   { selectedMenu = (selectedMenu - 1 + totalMenu) % totalMenu; tampilMenu(); }
      if (btnDOWN.pressed()) { selectedMenu = (selectedMenu + 1) % totalMenu; tampilMenu(); }
      if (btnOK.pressed()) {
        digitalWrite(LED_PIN, LOW);
        if (selectedMenu == 0) {
          currentMode = PENDULUM; autoRunEnabled = true; limitTripped = false; mulaiMonitorPendulum();
        } else if (selectedMenu == 1) {
          currentMode = PENGUJIAN; hentikanMotor(); selectedTestMenu = 0; testMenuFirstVisible = 0; tampilMenuPengujian();
        } else if (selectedMenu == 2) {
          currentMode = TUNING; hentikanMotor(); selectedPidMenu = 0; pidMenuFirstVisible = 0;
          pidEditing = pidFineStep = pidAnalysisView = false; tampilMenuPID();
        } else if (selectedMenu == 3) {
          currentMode = KALIBRASI; hentikanMotor(); selectedCalMenu = 0; calMenuFirstVisible = 0;
          calMonitorView = calAutoMmView = calEditMarginView = calEditTolView = false;
          cartCalStage = 0; cartStartCaptured = false; printHelpKalibrasi(); tampilMenuKalibrasi();
        }
      }
      break;

    case PENDULUM: {
      float armSafeLimit = max(5.0f, getRailSafeLimitMm() - 8.0f);
      if (btnOK.pressed()) {
        if (controlState == CTRL_IDLE || controlState == CTRL_STOP || controlState == CTRL_FAULT) {
          autoRunEnabled = true; limitTripped = false; siapkanPosisiArm(); resetPID(); uprightHoldStartMs = 0; mulaiAutoCenterCart();
        } else if (controlState == CTRL_ARMED) {
          if (fabs(cartPositionMm) < armSafeLimit && fabs(tiltFromUprightDeg) <= max(armAngleTolDeg + 2.0f, 10.0f) && pendulumCalibrated) {
            mulaiSesiRunOtomatis();
          }
        }
      }
      if (btnDOWN.pressed() && controlState != CTRL_RUN) {
        if (controlState == CTRL_CENTERING) { hentikanMotor(); controlState = pendulumCalibrated ? CTRL_ARMED : CTRL_IDLE; }
        resetEncoderZero(); cartZeroCount = 0; previousCartCount = 0; cartPositionMm = 0.0f; cartVelocityMmS = 0.0f;
        pendulumPrefs.putLong("cart_zero", 0); pendulumPrefs.putBool("zero_ctr_v2", true); uprightHoldStartMs = 0;
        tampilPesanPID("TITIK 0 MM SET", "Posisi Sekarang =", "0.0 mm (Tengah Rel)"); tampilPendulum();
      }
      if (controlState != CTRL_RUN && activeTest == TEST_NONE) {
        updatePendulum();
        if (controlState == CTRL_CENTERING) updateAutoCenterCart();
        if (controlState == CTRL_ARMED && autoRunEnabled && pendulumCalibrated) {
          float activeTol = (uprightHoldStartMs > 0) ? (armAngleTolDeg + 2.0f) : armAngleTolDeg;
          float activeOmegaLimit = (uprightHoldStartMs > 0) ? (ARM_OMEGA_LIMIT_DEGS + 10.0f) : ARM_OMEGA_LIMIT_DEGS;
          if (fabs(cartPositionMm) < armSafeLimit && fabs(tiltFromUprightDeg) <= activeTol && fabs(angularVelocity) <= activeOmegaLimit) {
            if (uprightHoldStartMs == 0) uprightHoldStartMs = millis();
            else if (millis() - uprightHoldStartMs >= AUTO_HOLD_MS) mulaiSesiRunOtomatis();
          } else if (uprightHoldStartMs > 0) {
            uprightHoldStartMs += 15;
            if (uprightHoldStartMs >= millis()) uprightHoldStartMs = 0;
          }
        }
        if (controlState == CTRL_FAULT && autoRunEnabled && (millis() - faultRecoveryStartMs >= FAULT_REARM_MS)) {
          uprightHoldStartMs = 0; limitTripped = false; resetPID(); mulaiAutoCenterCart();
        }
      } else {
        prosesTickKendali();
      }
      break;
    }

    case KALIBRASI: updateKalibrasi(); break;
    case PENGUJIAN: updateMenuPengujian(); break;
    case TUNING:    updateMenuPID(); break;
    default: break;
  }

  updateStatusLed();
}
