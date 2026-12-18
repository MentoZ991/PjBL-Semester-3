#include "telemetry.h"
#include "config.h"
#include "globals.h"
#include "encoder.h"
#include "motor.h"
#include "pid_control.h"
#include "calibration.h"
#include "testing.h"
#include "storage.h"
#include "ui_oled.h"
#include <math.h>

void dumpLogBufferSerial() {
  Serial.println(F("=== DUMP_LOG_START ==="));
  Serial.println(F("ms,angle_deg,omega_deg_s,cart_mm,target_deg,pwm_actual"));
  for (int i = 0; i < logCount; i++) {
    Serial.print(logBuffer[i].ms); Serial.print(',');
    Serial.print(logBuffer[i].angle_x100 / 100.0f, 2); Serial.print(',');
    Serial.print(logBuffer[i].omega_x10 / 10.0f, 1); Serial.print(',');
    Serial.print(logBuffer[i].cart_x10 / 10.0f, 1); Serial.print(',');
    Serial.print(logBuffer[i].target_x100 / 100.0f, 2); Serial.print(',');
    Serial.println(logBuffer[i].pwm_actual);
  }
  Serial.println(F("=== DUMP_LOG_END ==="));
}

void kirimTelemetriWeb(uint32_t relMs) {
  if (!webTelemetryEnabled) return;
  Serial.printf("$TEL,%s,%lu,%.2f,%.1f,%.1f,%.1f,%.2f,%d,%.1f,%.1f,%.1f,%.1f,%.1f\n",
    getControlStateStr(), (unsigned long)relMs,
    angleDeg, angularVelocity, cartPositionMm, cartVelocityMmS,
    angleReferenceDeg, lastAppliedPwm10Bit,
    pidTermP, pidTermI, pidTermD,
    getHalfRailMm(), getRailSafeLimitMm());
}

void printHelpKalibrasi() {
  Serial.println();
  Serial.println(F("=== CASCADE PID INVERTED PENDULUM (ESP32) ==="));
  Serial.println(F("KP_ANG / KI_ANG / KD_ANG <val> : atur PID sudut pendulum"));
  Serial.println(F("KP_POS / KI_POS / KD_POS <val> : atur PID posisi cart (0mm = tengah)"));
  Serial.println(F("PWM_MIN <val>                  : atur kompensasi deadband motor"));
  Serial.println(F("PLOT ON / OFF                  : tampilkan grafik P, I, D di Serial Plotter"));
  Serial.println(F("FLIP_MOTOR                     : balik polaritas arah motor (+1 / -1)"));
  Serial.println(F("SAVE_PID                       : simpan semua gain PID ke Flash"));
  Serial.println(F("AUTO_MM <jarak_mm>             : kalibrasi otomatis nilai mm/count"));
  Serial.println(F("STAT [n]                       : hitung mean & std ADC/sudut (default 400x)"));
  Serial.println(F("TOG <pwm10b> <ms> [n]          : uji pembalikan PWM (mis. TOG 700 15 20)"));
  Serial.println(F("STEP <pwm10b> <ms>             : uji step motor 10-bit (mis. STEP 300 500)"));
  Serial.println(F("DB2                            : cek dead-band statik 2 arah (+x dan -x)"));
  Serial.println(F("JITTER [ms]                    : keluarkan sinyal uji 200 Hz di GPIO 32"));
  Serial.println(F("SHOW                           : tampilkan parameter PID & ADC kalibrasi"));
  Serial.println();
}

void bacaPerintahSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch != '\n') {
      if (serialRxBuf.length() < 96) serialRxBuf += ch;
      continue;
    }
    String cmd = serialRxBuf;
    serialRxBuf = "";
    cmd.trim();
    if (cmd.length() == 0) continue;

    int split = cmd.indexOf(' ');
    String key = split < 0 ? cmd : cmd.substring(0, split);
    String argStr = split < 0 ? "" : cmd.substring(split + 1);
    argStr.trim();
    float value = argStr.toFloat();
    int sp2 = argStr.indexOf(' ');
    float value2 = sp2 < 0 ? 0.0f : argStr.substring(sp2 + 1).toFloat();
    int sp3 = sp2 < 0 ? -1 : argStr.indexOf(' ', sp2 + 1);
    int value3 = sp3 < 0 ? 0 : argStr.substring(sp3 + 1).toInt();
    key.toUpperCase();

    if (key == "STAT") { jalankanUjiStat((value >= 20.0f) ? (int)value : 400); }
    else if (key == "TOG") {
      mulaiTestTog((value != 0.0f) ? (int)fabs(value) : 700, (value2 >= 5.0f) ? (uint32_t)value2 : 15, value3);
    }
    else if (key == "STEP") { mulaiTestStep((int)value, (value2 >= 50.0f) ? (uint32_t)value2 : 500); }
    else if (key == "DB2" || key == "CHECK_DB2") { hentikanMotor(); controlState = CTRL_STOP; jalankanUjiDeadband2Arah(); }
    else if (key == "JITTER") { mulaiTestJitter((value >= 500.0f) ? (uint32_t)value : 5000); }
    else if (key == "WEB") {
      argStr.toUpperCase();
      webTelemetryEnabled = (argStr == "OFF" || argStr == "0") ? false : true;
      Serial.print(F("WEB_TELEMETRY = ")); Serial.println(webTelemetryEnabled ? "ON" : "OFF");
      if (webTelemetryEnabled) kirimTelemetriWeb(controlState == CTRL_RUN ? (millis() - sessionStartMs) : 0);
    }
    else if (key == "PLOT") {
      argStr.toUpperCase();
      serialPlotterEnabled = (argStr == "OFF" || argStr == "0") ? false : true;
      Serial.print(F("SERIAL_PLOTTER = ")); Serial.println(serialPlotterEnabled ? "ON" : "OFF");
    }
    else if (key == "AUTO_MM") {
      hentikanMotor(); controlState = CTRL_STOP;
      jalankanAutoKalibrasiMmPerCount((value >= 20.0f) ? value : railLengthMm);
      if (currentMode == PENDULUM) tampilPendulum();
      else if (currentMode == KALIBRASI) tampilMenuKalibrasi();
    }
    else if (key == "ARM_TOL") {
      armAngleTolDeg = constrain(value, 2.0f, 15.0f);
      pendulumPrefs.putFloat("arm_tol", armAngleTolDeg);
      Serial.printf("ARM_ANGLE_TOL_DEG = +-%.1f deg\n", armAngleTolDeg);
    }
    else if (key == "SAFE_MARGIN") {
      float maxM = max(12.0f, railLengthMm * 0.35f);
      railSafeMarginMm = constrain(value, 8.0f, maxM);
      pendulumPrefs.putFloat("safe_margin", railSafeMarginMm);
      Serial.printf("RAIL_SAFE_MARGIN_MM = %.1f | LIMIT = +-%.1f\n", railSafeMarginMm, getRailSafeLimitMm());
    }
    else if (key == "CHECK_MOTOR") { hentikanMotor(); controlState = CTRL_STOP; jalankanAutoCekMotor(); }
    else if (key == "FLIP_MOTOR") {
      motorDirSign = -motorDirSign; pendulumPrefs.putInt("mdir_sign", motorDirSign);
      Serial.printf("MOTOR_DIR_SIGN = %d\n", motorDirSign);
    }
    else if (key == "FLIP_POS") {
      posToAngleSign = -posToAngleSign; pendulumPrefs.putInt("pos_ang_sgn", posToAngleSign);
      Serial.printf("POS_TO_ANGLE_SIGN = %d\n", posToAngleSign);
    }
    else if (key == "ZERO_POS" || key == "SET_CENTER") {
      if (controlState != CTRL_RUN) {
        if (controlState == CTRL_CENTERING) { hentikanMotor(); controlState = pendulumCalibrated ? CTRL_ARMED : CTRL_IDLE; }
        resetEncoderZero();
        cartZeroCount = 0; previousCartCount = 0; cartPositionMm = 0.0f; cartVelocityMmS = 0.0f; uprightHoldStartMs = 0;
        Serial.println(F("CART_ZERO_OK: Posisi sekarang ditetapkan sebagai 0.0 mm."));
        if (currentMode == PENDULUM) tampilPendulum();
      }
    }
    else if (key == "CENTER") {
      if (currentMode != PENDULUM) currentMode = PENDULUM;
      if (controlState != CTRL_RUN) { autoRunEnabled = true; limitTripped = false; resetPID(); mulaiAutoCenterCart(); }
    }
    else if (key == "AUTO_RUN" || key == "RUN" || key == "START") {
      currentMode = PENDULUM; autoRunEnabled = true; limitTripped = false; mulaiMonitorPendulum();
    }
    else if (key == "STOP") {
      bool wasRunning = (controlState == CTRL_RUN);
      if (activeTest != TEST_NONE) hentikanActiveTest(true);
      controlState = CTRL_STOP; autoRunEnabled = false; hentikanMotor();
      if (wasRunning) akhiriSesiRun("serial_stop");
      if (currentMode == PENDULUM) tampilPendulum();
    }
    else if (key == "DUMP_LOG") { dumpLogBufferSerial(); }
    else if (key == "TRIM") {
      uprightTrimDeg = constrain(value, -8.0f, 8.0f);
      pendulumPrefs.putFloat("ang_trim", uprightTrimDeg);
      Serial.printf("UPRIGHT_TRIM_DEG = %.2f deg\n", uprightTrimDeg);
    }
    else if (key == "KP_POS") { Kp_pos = max(0.0f, value); simpanPIDKeFlash(); Serial.printf("KP_POS = %.4f\n", Kp_pos); }
    else if (key == "KI_POS") { Ki_pos = max(0.0f, value); simpanPIDKeFlash(); Serial.printf("KI_POS = %.5f\n", Ki_pos); }
    else if (key == "KD_POS") { Kd_pos = max(0.0f, value); simpanPIDKeFlash(); Serial.printf("KD_POS = %.4f\n", Kd_pos); }
    else if (key == "KP_ANG") { Kp_ang = max(0.0f, value); simpanPIDKeFlash(); Serial.printf("KP_ANG = %.2f\n", Kp_ang); }
    else if (key == "KI_ANG") { Ki_ang = max(0.0f, value); simpanPIDKeFlash(); Serial.printf("KI_ANG = %.3f\n", Ki_ang); }
    else if (key == "KD_ANG") { Kd_ang = max(0.0f, value); simpanPIDKeFlash(); Serial.printf("KD_ANG = %.3f\n", Kd_ang); }
    else if (key == "PWM_MIN") {
      pwmMinMove = constrain(value, 0.0f, 600.0f); pendulumPrefs.putBool("pwm_min_10b", true);
      simpanPIDKeFlash(); Serial.printf("PWM_MIN = %.0f (10-bit)\n", pwmMinMove);
    }
    else if (key == "SAVE_PID") {
      simpanPIDKeFlash();
      pendulumPrefs.putFloat("safe_margin", railSafeMarginMm);
      pendulumPrefs.putFloat("arm_tol", armAngleTolDeg);
      Serial.println(F("PID_SAVED_TO_FLASH"));
    }
    else if (key == "HELP") { printHelpKalibrasi(); }
    else if (key == "SHOW") {
      Serial.printf("PID ANG (Kp, Ki, Kd) = %.2f, %.3f, %.3f\n", Kp_ang, Ki_ang, Kd_ang);
      Serial.printf("PID POS (Kp, Ki, Kd) = %.4f, %.5f, %.4f\n", Kp_pos, Ki_pos, Kd_pos);
      Serial.printf("PWM_MIN_MOVE         = %.0f (10-bit)\n", pwmMinMove);
      Serial.printf("MOTOR_DIR_SIGN       = %d | CART_POS_MOTOR_SIGN = %d | POS_TO_ANGLE_SIGN = %d\n", motorDirSign, cartPosMotorSign, posToAngleSign);
      Serial.printf("CART_MM_PER_COUNT    = %.6f | UPRIGHT_TRIM_DEG = %.2f deg\n", cartMmPerCount, uprightTrimDeg);
      Serial.printf("RAIL_SAFE_LIMIT      = +-%.1f mm (0mm = tengah)\n", getRailSafeLimitMm());
    }
    return;
  }
}
