#include "pid_control.h"
#include "config.h"
#include "globals.h"
#include "encoder.h"
#include "sensors.h"
#include "motor.h"
#include "ui_oled.h"
#include "telemetry.h"
#include "esp_timer.h"
#include <math.h>

float getHalfRailMm() {
  return railLengthMm * 0.5f;
}

float getRailSafeLimitMm() {
  return max(10.0f, getHalfRailMm() - railSafeMarginMm);
}

static void timerKendaliCallback(void* arg) {
  (void)arg;
  portENTER_CRITICAL(&g_tickMux);
  if (controlTicksPending < 3) controlTicksPending++;
  portEXIT_CRITICAL(&g_tickMux);
}

void aktifkanTimerKendali() {
  if (controlTimer == nullptr) {
    esp_timer_create_args_t timerArgs = {};
    timerArgs.callback = &timerKendaliCallback;
    timerArgs.name = "pid_200hz";
    esp_timer_create(&timerArgs, &controlTimer);
  }
  if (controlTimer != nullptr && !timerStarted) {
    controlTicksPending = 0;
    esp_timer_start_periodic(controlTimer, 5000);
    timerStarted = true;
  }
}

void resetPID() {
  posIntegral = 0.0f;
  angIntegral = 0.0f;
  previousPosError = 0.0f;
  previousAngError = 0.0f;
  angleReferenceDeg = 180.0f;
  pidTermP = 0.0f;
  pidTermI = 0.0f;
  pidTermD = 0.0f;
  controlOutput = 0.0f;
  lastAppliedPwm = 0;
  lastAppliedPwm10Bit = 0;
  lastAppliedPwmFloat = 0.0f;
}

float hitungCascadePID(float dt) {
  float runElapsedS = (millis() - sessionStartMs) / 1000.0f;
  float posBlend = constrain((runElapsedS - 0.12f) / 0.25f, 0.0f, 1.0f);

  float posError = 0.0f - cartPositionMm;

  if (fabs(tiltFromUprightDeg) < 8.0f && posBlend > 0.25f) {
    posIntegral += Ki_pos * posError * dt;
    posIntegral = constrain(posIntegral, -INTEGRAL_LIMIT_POS, INTEGRAL_LIMIT_POS);
  } else if (fabs(tiltFromUprightDeg) >= 14.0f) {
    posIntegral *= 0.96f;
  }

  float posReturnBoost = 1.0f + constrain((fabs(cartPositionMm) - 20.0f) / 90.0f, 0.0f, 0.45f);
  float posP = (Kp_pos * posReturnBoost) * posError;
  float posD = -(Kd_pos * posReturnBoost) * cartVelocityMmS;
  int effectivePosSign = motorDirSign * cartPosMotorSign * posToAngleSign;
  float rawAngleRef = (float)effectivePosSign * (posP + posIntegral + posD);
  float leanRefDeg = constrain(rawAngleRef * posBlend, -ANGLE_REF_LIMIT_DEG, ANGLE_REF_LIMIT_DEG);
  angleReferenceDeg = 180.0f + leanRefDeg;
  previousPosError = posError;

  float tiltError = tiltFromUprightDeg - leanRefDeg;

  float errExcess   = max(0.0f, fabs(tiltError) - 1.8f);
  float omegaExcess = max(0.0f, fabs(angularVelocity) - 26.0f);
  float distBoost   = 1.0f + constrain(errExcess * 0.15f + omegaExcess * 0.008f, 0.0f, 0.85f);

  float omegaEff = angularVelocity;
  if (fabs(tiltError) < 1.5f) {
    float aOmg = fabs(omegaEff);
    omegaEff = (aOmg <= 3.5f) ? 0.0f : ((omegaEff > 0.0f ? 1.0f : -1.0f) * (aOmg - 3.5f));
  }

  pidTermP = (Kp_ang * distBoost) * tiltError;
  pidTermD = (Kd_ang * distBoost) * omegaEff;

  if (Ki_ang <= 0.0001f) {
    angIntegral = 0.0f;
  } else {
    float preSatOut = pidTermP + angIntegral + pidTermD;
    bool notSaturated = (fabs(preSatOut) < (PWM_MAX - 10.0f));
    bool inLinearZone = (fabs(tiltError) < 12.0f);

    if (notSaturated && inLinearZone) {
      angIntegral += Ki_ang * tiltError * dt;
      angIntegral = constrain(angIntegral, -INTEGRAL_LIMIT_ANG, INTEGRAL_LIMIT_ANG);
    } else if (fabs(tiltError) >= 15.0f) {
      angIntegral *= 0.92f;
    }
  }

  pidTermI = angIntegral;
  previousAngError = tiltError;

  controlOutput = pidTermP + pidTermI + pidTermD;
  return (float)motorDirSign * controlOutput;
}

void prosesTickKendali() {
  uint32_t pending = 0;
  portENTER_CRITICAL(&g_tickMux);
  pending = controlTicksPending;
  controlTicksPending = 0;
  portEXIT_CRITICAL(&g_tickMux);

  if (pending == 0) return;

  jitterPinState = !jitterPinState;
  digitalWrite(JITTER_TEST_PIN, jitterPinState ? HIGH : LOW);

  if (controlState != CTRL_RUN) {
    hentikanMotor();
    return;
  }

  int64_t nowUs = esp_timer_get_time();
  float realDt = (lastControlUs > 0) ? ((float)(nowUs - lastControlUs) * 1e-6f) : CONTROL_DT;
  lastControlUs = nowUs;
  realDt = constrain(realDt, 0.002f, 0.015f);

  bacaSensorKendali(realDt);

  float devFromCenter = fabs(cartPositionMm);
  if (fabs(tiltFromUprightDeg) > maxAbsAngleSession) maxAbsAngleSession = fabs(tiltFromUprightDeg);
  if (devFromCenter > maxCartDevFromCenter) maxCartDevFromCenter = devFromCenter;

  runSampleCount++;
  sumSqAngle += (double)tiltFromUprightDeg * (double)tiltFromUprightDeg;
  sumSqCartErr += (double)devFromCenter * (double)devFromCenter;
  sumAbsPwm += (uint64_t)abs(lastAppliedPwm);

  int signAng = (tiltFromUprightDeg > 0.35f) ? 1 : ((tiltFromUprightDeg < -0.35f) ? -1 : 0);
  if (signAng != 0 && lastSignAngle != 0 && signAng != lastSignAngle) zeroCrossings++;
  if (signAng != 0) lastSignAngle = signAng;

  int signPwm = (lastAppliedPwm > 0) ? 1 : ((lastAppliedPwm < 0) ? -1 : 0);
  if (signPwm != 0 && lastSignPwm != 0 && signPwm != lastSignPwm) pwmReversals++;
  if (signPwm != 0) lastSignPwm = signPwm;

  float safeLim = getRailSafeLimitMm();
  bool hitLowEnd  = (cartPositionMm <= -safeLim);
  bool hitHighEnd = (cartPositionMm >=  safeLim);

  if (hitLowEnd || hitHighEnd) {
    limitTripped = true;
    controlState = CTRL_FAULT;
    remDaruratCart(hitHighEnd);
    faultRecoveryStartMs = millis();
    if (!serialPlotterEnabled) {
      Serial.print(F("SAFETY_LIMIT_TRIP! Posisi="));
      Serial.print(cartPositionMm, 1);
      Serial.println(F(" mm"));
    }
    akhiriSesiRun("rail_end_limit");
    return;
  }

  if (fabs(tiltFromUprightDeg) >= FAULT_ANGLE_LIMIT_DEG) {
    limitTripped = false;
    controlState = CTRL_FAULT;
    hentikanMotor();
    faultRecoveryStartMs = millis();
    akhiriSesiRun("angle_limit");
    return;
  }

  long nowCnt = readEncoderSafe();
  if (abs(lastAppliedPwm) >= (int)roundf(getPwmMin8Bit()) + 25) {
    if (labs(nowCnt - encoderStallRefCount) <= 1) {
      if (encoderStallStartMs == 0) encoderStallStartMs = millis();
      else if (millis() - encoderStallStartMs >= 240) {
        controlState = CTRL_FAULT;
        hentikanMotor();
        faultRecoveryStartMs = millis();
        akhiriSesiRun("encoder_stall");
        return;
      }
    } else {
      encoderStallStartMs = 0;
      encoderStallRefCount = nowCnt;
    }
  } else {
    encoderStallStartMs = 0;
    encoderStallRefCount = nowCnt;
  }

  float motorCmd = hitungCascadePID(realDt);
  if (controlState == CTRL_RUN) {
    tulisMotor(motorCmd);
    portENTER_CRITICAL(&g_oledSnapMux);
    g_oledSnap.angleDeg = angleDeg;
    g_oledSnap.angularVelocity = angularVelocity;
    g_oledSnap.cartPositionMm = cartPositionMm;
    g_oledSnap.pwm10Bit = lastAppliedPwm10Bit;
    g_oledSnap.kpAng = Kp_ang;
    g_oledSnap.kiAng = Ki_ang;
    g_oledSnap.kdAng = Kd_ang;
    portEXIT_CRITICAL(&g_oledSnapMux);
  }

  csvDivider++;
  if (csvDivider >= 4) {
    csvDivider = 0;
    uint32_t relMs = millis() - sessionStartMs;

    if (webTelemetryEnabled) {
      kirimTelemetriWeb(relMs);
    }

    if (serialPlotterEnabled) {
      Serial.print(angleDeg, 2); Serial.print(',');
      Serial.print(angleReferenceDeg, 2); Serial.print(',');
      Serial.print(cartPositionMm, 1); Serial.print(',');
      Serial.print(pidTermP, 1); Serial.print(',');
      Serial.print(pidTermI, 1); Serial.print(',');
      Serial.print(pidTermD, 1); Serial.print(',');
      Serial.println(lastAppliedPwm10Bit);
    }

    if (logCount < MAX_LOG_SAMPLES) {
      logBuffer[logCount].ms = relMs;
      logBuffer[logCount].angle_x100 = (int16_t)constrain((int)roundf(angleDeg * 100.0f), -32000, 32000);
      logBuffer[logCount].omega_x10 = (int16_t)constrain((int)roundf(angularVelocity * 10.0f), -32000, 32000);
      logBuffer[logCount].cart_x10 = (int16_t)constrain((int)roundf(cartPositionMm * 10.0f), -32000, 32000);
      logBuffer[logCount].target_x100 = (int16_t)constrain((int)roundf(angleReferenceDeg * 100.0f), -32000, 32000);
      logBuffer[logCount].pwm_actual = (int16_t)lastAppliedPwm10Bit;
      logCount++;
    }
  }
}

void mulaiMonitorPendulum() {
  int raw = analogRead(PENDULUM_ADC_PIN);
  tiltFromUprightDeg = hitungTiltDariTegak(raw);
  previousTiltDeg = tiltFromUprightDeg;
  angleDeg = tiltKeSudutAbsolut(tiltFromUprightDeg);
  previousAngleDeg = angleDeg;
  angularVelocity = 0.0f;

  long count = readEncoderSafe();
  previousCartCount = count;
  cartPositionMm = (count - cartZeroCount) * cartMmPerCount;
  cartVelocityMmS = 0.0f;

  lastPendulumSample = millis();
  lastPendulumDisplay = 0;
  uprightHoldStartMs = 0;
  hentikanMotor();
  resetPID();
  if (pendulumCalibrated) {
    mulaiAutoCenterCart();
  } else {
    controlState = CTRL_IDLE;
    tampilPendulum();
  }
}

void mulaiAutoCenterCart() {
  if (!pendulumCalibrated) {
    controlState = CTRL_IDLE;
    tampilPendulum();
    return;
  }

  long curCnt = readEncoderSafe();
  cartPositionMm = (curCnt - cartZeroCount) * cartMmPerCount;
  float maxValidPos = getHalfRailMm() + 15.0f;

  if (fabs(cartPositionMm) <= 3.0f || fabs(cartPositionMm) > maxValidPos || totalRailCounts < 40) {
    hentikanMotor();
    controlState = CTRL_ARMED;
    uprightHoldStartMs = 0;
    tampilPendulum();
    Serial.println(F("AUTO_ARM_READY: Tahan batang di zona 180 deg untuk AUTO-START."));
    return;
  }

  controlState = CTRL_CENTERING;
  uprightHoldStartMs = 0;
  centerStartMs = millis();
  centerOkSinceMs = 0;
  centerStallSinceMs = 0;
  centerStallRefCount = curCnt;
  centerStartAbsMm = fabs(cartPositionMm);
  Serial.print(F("AUTO_CENTER_START: Menuju 0.0 mm dari "));
  Serial.print(cartPositionMm, 1);
  Serial.println(F(" mm..."));
  tampilPendulum();
}

void updateAutoCenterCart() {
  unsigned long now = millis();
  long curCnt = readEncoderSafe();
  float errMm = 0.0f - cartPositionMm;
  float absErr = fabs(errMm);

  if (absErr <= 2.5f) {
    driveMotorRaw(0);
    lastAppliedPwm = 0;
    lastAppliedPwm10Bit = 0;
    lastAppliedPwmFloat = 0.0f;

    if (fabs(cartVelocityMmS) < 25.0f) {
      if (centerOkSinceMs == 0) centerOkSinceMs = now;
      if (now - centerOkSinceMs >= 220) {
        controlState = CTRL_ARMED;
        uprightHoldStartMs = 0;
        resetPID();
        Serial.println(F("AUTO_CENTER_OK: Cart di 0.0 mm, siap AUTO-START 180 deg."));
        tampilPendulum();
      }
    } else {
      centerOkSinceMs = 0;
    }
    return;
  }

  centerOkSinceMs = 0;

  if (fabs(cartPositionMm) > centerStartAbsMm + 15.0f) {
    hentikanMotor();
    controlState = CTRL_ARMED;
    Serial.println(F("AUTO_CENTER_ABORT: Arah menjauh! Jalankan 7.AUTO CEK MOTOR / 5.AUTO MM/CNT."));
    tampilPendulum();
    return;
  }

  if (now - centerStartMs > 4500) {
    hentikanMotor();
    controlState = CTRL_ARMED;
    Serial.println(F("AUTO_CENTER_TIMEOUT: Berhenti aman, masuk mode ARMED."));
    tampilPendulum();
    return;
  }

  if (labs(curCnt - centerStallRefCount) <= 1) {
    if (centerStallSinceMs == 0) centerStallSinceMs = now;
    else if (now - centerStallSinceMs >= 650) {
      hentikanMotor();
      controlState = CTRL_ARMED;
      Serial.println(F("AUTO_CENTER_STALL: Cart tertahan, masuk mode ARMED."));
      tampilPendulum();
      return;
    }
  } else {
    centerStallSinceMs = 0;
    centerStallRefCount = curCnt;
  }

  bool movingTowardCenter = (errMm * cartVelocityMmS > 0.0f);
  if (absErr < 12.0f && movingTowardCenter && fabs(cartVelocityMmS) > 110.0f) {
    driveMotorRaw(0);
    lastAppliedPwm = 0;
    lastAppliedPwm10Bit = 0;
    return;
  }

  float base8 = getPwmMin8Bit();
  int maxCenter8 = min(105, (int)roundf(base8 + 24.0f));
  int move8 = constrain((int)roundf(base8 + absErr * 0.40f), 26, max(28, maxCenter8));
  int dir = (errMm > 0.0f) ? cartPosMotorSign : -cartPosMotorSign;
  driveMotorRaw(dir * move8);
  lastAppliedPwm = dir * move8;
  lastAppliedPwm10Bit = (dir >= 0) ? scalePwmTo10Bit((float)move8) : -scalePwmTo10Bit((float)move8);
}

void siapkanPosisiArm() {
  if (!angleZeroValid) {
    uprightADC = readAngleADCPrecision();
    angleZeroADC = uprightADC;
    angleZeroValid = true;
    pendulumPrefs.putInt("upright", uprightADC);
    pendulumPrefs.putInt("ang_zero", angleZeroADC);
    pendulumCalibrated = true;
  }

  long count = readEncoderSafe();
  previousCartCount = count;
  cartPositionMm = (count - cartZeroCount) * cartMmPerCount;
  cartVelocityMmS = 0.0f;

  int raw = analogRead(PENDULUM_ADC_PIN);
  tiltFromUprightDeg = hitungTiltDariTegak(raw);
  previousTiltDeg = tiltFromUprightDeg;
  angleDeg = tiltKeSudutAbsolut(tiltFromUprightDeg);
  previousAngleDeg = angleDeg;
  angularVelocity = 0.0f;
  tampilPendulum();
}

void mulaiSesiRunOtomatis() {
  long count = readEncoderSafe();
  previousCartCount = count;
  cartPositionMm = (count - cartZeroCount) * cartMmPerCount;
  cartVelocityMmS = 0.0f;

  resetPID();
  logCount = 0;
  csvDivider = 0;
  sessionCounter++;
  sessionStartMs = millis();
  maxAbsAngleSession = 0.0f;
  maxCartDevFromCenter = 0.0f;
  lastAppliedPwm = 0;
  lastAppliedPwm10Bit = 0;
  lastAppliedPwmFloat = 0.0f;
  uprightHoldStartMs = 0;
  limitTripped = false;
  encoderStallStartMs = 0;
  encoderStallRefCount = count;

  runSampleCount = 0;
  sumSqAngle = 0.0;
  sumSqCartErr = 0.0;
  sumAbsPwm = 0;
  zeroCrossings = 0;
  pwmReversals = 0;
  lastSignAngle = 0;
  lastSignPwm = 0;

  controlState = CTRL_RUN;

  if (webTelemetryEnabled) {
    Serial.printf("$EVT,START,%lu,%.1f,%.1f\n",
      (unsigned long)sessionCounter, getHalfRailMm(), getRailSafeLimitMm());
  }

  if (serialPlotterEnabled) {
    Serial.println(F("Angle_deg,Ref_deg,Pos_mm,P_term,I_term,D_term,PWM"));
  } else {
    Serial.print(F("\n=== RUN_START #"));
    Serial.print(sessionCounter);
    Serial.print(F(" | ANG=")); Serial.print(angleDeg, 1);
    Serial.print(F("d | KP_A=")); Serial.print(Kp_ang, 1);
    Serial.print(F(" KI_A=")); Serial.print(Ki_ang, 2);
    Serial.print(F(" KD_A=")); Serial.print(Kd_ang, 2);
    Serial.print(F(" | KP_P=")); Serial.print(Kp_pos, 3);
    Serial.print(F(" KD_P=")); Serial.print(Kd_pos, 3);
    Serial.println(F(" ==="));
  }

  portENTER_CRITICAL(&g_oledSnapMux);
  g_oledSnap.angleDeg = angleDeg;
  g_oledSnap.angularVelocity = angularVelocity;
  g_oledSnap.cartPositionMm = cartPositionMm;
  g_oledSnap.pwm10Bit = lastAppliedPwm10Bit;
  g_oledSnap.kpAng = Kp_ang;
  g_oledSnap.kiAng = Ki_ang;
  g_oledSnap.kdAng = Kd_ang;
  portEXIT_CRITICAL(&g_oledSnapMux);

  tampilPendulum();
  lastControlUs = esp_timer_get_time();
  aktifkanTimerKendali();
  g_oledRunTaskActive = true;
}

void evaluasiPerformaRun(const char* alasan) {
  lastRunDurationS = (millis() - sessionStartMs) / 1000.0f;
  uint32_t n = (runSampleCount > 0) ? runSampleCount : 1;

  lastRmsAngleDeg = sqrtf((float)(sumSqAngle / (double)n));
  lastRmsCartMm   = sqrtf((float)(sumSqCartErr / (double)n));
  lastOscFreqHz   = (lastRunDurationS > 0.15f) ? (zeroCrossings / (2.0f * lastRunDurationS)) : 0.0f;
  lastChatterHz   = (lastRunDurationS > 0.15f) ? (pwmReversals / (2.0f * lastRunDurationS)) : 0.0f;

  float sDur    = min(45.0f, (lastRunDurationS / 8.0f) * 45.0f);
  float sAng    = max(0.0f, 30.0f - lastRmsAngleDeg * 5.5f);
  float sCart   = max(0.0f, 15.0f - lastRmsCartMm * 0.4f);
  float sSmooth = max(0.0f, 10.0f - max(0.0f, lastOscFreqHz - 1.5f) * 4.0f);
  lastStabilityScore = constrain((int)roundf(sDur + sAng + sCart + sSmooth), 0, 100);

  snprintf(lastLastReason, sizeof(lastLastReason), "STOP: %s", alasan);

  if (!serialPlotterEnabled) {
    Serial.println(F("--------------------------------------------------"));
    Serial.print(F("HASIL RUN #")); Serial.print(sessionCounter);
    Serial.print(F(" | Alasan: ")); Serial.println(alasan);
    Serial.print(F("SKOR STABIL : ")); Serial.print(lastStabilityScore);
    Serial.print(F("% | Durasi: ")); Serial.print(lastRunDurationS, 2); Serial.println(F(" s"));
    Serial.print(F("RMS Sudut   : ")); Serial.print(lastRmsAngleDeg, 2);
    Serial.print(F(" deg | Osc: ")); Serial.print(lastOscFreqHz, 2); Serial.println(F(" Hz"));
    Serial.println(F("--------------------------------------------------"));
  }

  if (webTelemetryEnabled) {
    Serial.printf("$EVT,STOP,%s,%d,%.2f,%.2f,%.2f\n",
      alasan, lastStabilityScore, lastRunDurationS, lastRmsAngleDeg, lastOscFreqHz);
  }

  tampilPendulum();
}

void akhiriSesiRun(const char* alasan) {
  evaluasiPerformaRun(alasan);
}

const char* getControlStateStr() {
  if (activeTest == TEST_TOG) return "TOG";
  if (activeTest == TEST_STEP) return "STEP";
  if (activeTest == TEST_JITTER) return "JITTER";
  switch (controlState) {
    case CTRL_CENTERING: return "CENTERING";
    case CTRL_ARMED:     return "ARMED";
    case CTRL_RUN:       return "RUN";
    case CTRL_STOP:      return "STOP";
    case CTRL_FAULT:     return "FAULT";
    default:             return "IDLE";
  }
}

void updatePendulum() {
  unsigned long now = millis();
  if (now - lastPendulumSample >= PENDULUM_SAMPLE_INTERVAL_MS) {
    float dt = (now - lastPendulumSample) / 1000.0f;
    lastPendulumSample = now;
    bacaSensorKendali(dt);
  }
  if (webTelemetryEnabled && (now - lastWebTelemetryMs >= 40)) {
    lastWebTelemetryMs = now;
    kirimTelemetriWeb(0);
  }
  if (now - lastPendulumDisplay >= PENDULUM_DISPLAY_INTERVAL_MS) {
    lastPendulumDisplay = now;
    tampilPendulum();
  }
}
