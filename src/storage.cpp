#include "storage.h"
#include "globals.h"
#include "motor.h"
#include "pid_control.h"
#include <math.h>

bool simpanIntTerverifikasi(const char* key, int val) {
  pendulumPrefs.putInt(key, val);
  return (pendulumPrefs.getInt(key, -99999) == val);
}

bool simpanFloatTerverifikasi(const char* key, float val) {
  pendulumPrefs.putFloat(key, val);
  float cek = pendulumPrefs.getFloat(key, -99999.0f);
  return (!isnan(cek) && fabs(cek - val) < 0.0001f);
}

void simpanSatuParamPID(int idx) {
  switch (idx) {
    case 0: pendulumPrefs.putFloat("kp_ang", Kp_ang); break;
    case 1: pendulumPrefs.putFloat("ki_ang", Ki_ang); break;
    case 2: pendulumPrefs.putFloat("kd_ang", Kd_ang); break;
    case 3: pendulumPrefs.putFloat("kp_pos", Kp_pos); break;
    case 4: pendulumPrefs.putFloat("ki_pos", Ki_pos); break;
    case 5: pendulumPrefs.putFloat("kd_pos", Kd_pos); break;
    case 6: pendulumPrefs.putFloat("pwm_min", pwmMinMove); pendulumPrefs.putBool("pwm_min_10b", true); break;
    default: break;
  }
}

bool simpanPIDKeFlash() {
  bool ok = true;
  ok &= simpanFloatTerverifikasi("kp_ang", Kp_ang);
  ok &= simpanFloatTerverifikasi("ki_ang", Ki_ang);
  ok &= simpanFloatTerverifikasi("kd_ang", Kd_ang);
  ok &= simpanFloatTerverifikasi("kp_pos", Kp_pos);
  ok &= simpanFloatTerverifikasi("ki_pos", Ki_pos);
  ok &= simpanFloatTerverifikasi("kd_pos", Kd_pos);
  ok &= simpanFloatTerverifikasi("pwm_min", pwmMinMove);
  pendulumPrefs.putBool("pwm_min_10b", true);
  ok &= simpanIntTerverifikasi("mdir_sign", motorDirSign);
  ok &= simpanIntTerverifikasi("pos_ang_sgn", posToAngleSign);
  ok &= simpanIntTerverifikasi("cpos_msign", cartPosMotorSign);

  if (!ok) {
    pendulumPrefs.end();
    if (pendulumPrefs.begin("pendulum", false)) {
      ok = true;
      ok &= simpanFloatTerverifikasi("kp_ang", Kp_ang);
      ok &= simpanFloatTerverifikasi("ki_ang", Ki_ang);
      ok &= simpanFloatTerverifikasi("kd_ang", Kd_ang);
      ok &= simpanFloatTerverifikasi("kp_pos", Kp_pos);
      ok &= simpanFloatTerverifikasi("ki_pos", Ki_pos);
      ok &= simpanFloatTerverifikasi("kd_pos", Kd_pos);
      ok &= simpanFloatTerverifikasi("pwm_min", pwmMinMove);
      ok &= simpanIntTerverifikasi("mdir_sign", motorDirSign);
      ok &= simpanIntTerverifikasi("pos_ang_sgn", posToAngleSign);
      ok &= simpanIntTerverifikasi("cpos_msign", cartPosMotorSign);
    }
  }
  Serial.println(ok ? F("PID_SAVED_OK") : F("PID_SAVE_FAIL_NVS"));
  return ok;
}

void loadAllPreferences() {
  pendulumPrefs.begin("pendulum", false);
  if (pendulumPrefs.isKey("upright")) {
    uprightADC = pendulumPrefs.getInt("upright", 2048);
    angleZeroADC = uprightADC;
    pendulumCalibrated = true;
  }
  if (pendulumPrefs.isKey("ang_zero")) {
    angleZeroADC = pendulumPrefs.getInt("ang_zero", 2048);
    uprightADC = angleZeroADC;
    angleZeroValid = true;
    pendulumCalibrated = true;
  }
  if (pendulumPrefs.isKey("ang_hang")) {
    angleHangADC = pendulumPrefs.getInt("ang_hang", 1024);
    angleHangValid = true;
  }
  if (pendulumPrefs.isKey("ang_p90")) {
    anglePlus90ADC = pendulumPrefs.getInt("ang_p90", 3100);
    anglePlus90Valid = true;
  }
  if (pendulumPrefs.isKey("ang_m90")) {
    angleMinus90ADC = pendulumPrefs.getInt("ang_m90", 995);
    angleMinus90Valid = true;
  }
  if (pendulumPrefs.isKey("mm_count")) {
    cartMmPerCount = pendulumPrefs.getFloat("mm_count", 1.0f);
  }
  cartZeroCount = 0;
  previousCartCount = 0;
  cartPositionMm = 0.0f;
  if (pendulumPrefs.isKey("rail_cnts")) totalRailCounts = pendulumPrefs.getLong("rail_cnts", 250);
  if (pendulumPrefs.isKey("rail_len")) {
    railLengthMm = pendulumPrefs.getFloat("rail_len", 250.0f);
    autoMmTargetLength = railLengthMm;
  }
  if (pendulumPrefs.isKey("safe_margin")) railSafeMarginMm = pendulumPrefs.getFloat("safe_margin", 20.0f);
  if (!pendulumPrefs.getBool("zero_ctr_v2", false)) {
    if (pendulumPrefs.isKey("cart_zero") && cartMmPerCount > 0.0001f && railLengthMm >= 20.0f) {
      cartZeroCount += (long)roundf(getHalfRailMm() / cartMmPerCount);
      pendulumPrefs.putLong("cart_zero", cartZeroCount);
    }
    pendulumPrefs.putFloat("cart_center", 0.0f);
    pendulumPrefs.putBool("zero_ctr_v2", true);
  }
  cartCenterMm = 0.0f;

  if (pendulumPrefs.isKey("arm_tol")) armAngleTolDeg = constrain(pendulumPrefs.getFloat("arm_tol", 8.0f), 2.0f, 15.0f);
  if (pendulumPrefs.isKey("mdir_sign")) {
    motorDirSign = pendulumPrefs.getInt("mdir_sign", 1);
    if (motorDirSign != 1 && motorDirSign != -1) motorDirSign = 1;
  }
  if (pendulumPrefs.isKey("pos_ang_sgn")) {
    posToAngleSign = pendulumPrefs.getInt("pos_ang_sgn", 1);
    if (posToAngleSign != 1 && posToAngleSign != -1) posToAngleSign = 1;
  }
  if (pendulumPrefs.isKey("cpos_msign")) {
    cartPosMotorSign = pendulumPrefs.getInt("cpos_msign", 1);
    if (cartPosMotorSign != 1 && cartPosMotorSign != -1) cartPosMotorSign = 1;
  }

  float vLoad;
  vLoad = pendulumPrefs.getFloat("ang_trim", 0.0f);  if (!isnan(vLoad)) uprightTrimDeg = constrain(vLoad, -8.0f, 8.0f);
  vLoad = pendulumPrefs.getFloat("kp_ang", 38.0f);   if (!isnan(vLoad)) Kp_ang = vLoad;
  vLoad = pendulumPrefs.getFloat("ki_ang", 0.00f);   if (!isnan(vLoad)) Ki_ang = vLoad;
  vLoad = pendulumPrefs.getFloat("kd_ang", 4.20f);   if (!isnan(vLoad)) Kd_ang = vLoad;
  vLoad = pendulumPrefs.getFloat("kp_pos", 0.0075f); if (!isnan(vLoad)) Kp_pos = vLoad;
  vLoad = pendulumPrefs.getFloat("ki_pos", 0.0020f); if (!isnan(vLoad)) Ki_pos = vLoad;
  vLoad = pendulumPrefs.getFloat("kd_pos", 0.0100f); if (!isnan(vLoad)) Kd_pos = vLoad;
  vLoad = pendulumPrefs.getFloat("pwm_min", 200.0f);
  if (!isnan(vLoad)) {
    if (!pendulumPrefs.getBool("pwm_min_10b", false)) {
      pwmMinMove = constrain((float)scalePwmTo10Bit(vLoad), 0.0f, 600.0f);
      pendulumPrefs.putFloat("pwm_min", pwmMinMove);
      pendulumPrefs.putBool("pwm_min_10b", true);
    } else {
      pwmMinMove = constrain(vLoad, 0.0f, 600.0f);
    }
  }
}
