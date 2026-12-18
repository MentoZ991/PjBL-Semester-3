#include "motor.h"
#include "config.h"
#include "globals.h"
#include "encoder.h"
#include "pid_control.h"
#include "calibration.h"
#include <math.h>
#include <stdio.h>

int scalePwmTo10Bit(float pwm255) {
  float clamped = constrain(pwm255, 0.0f, (float)PWM_MAX);
  return (int)lroundf((clamped * (float)PEND_PWM_HW_MAX) / (float)PWM_MAX);
}

float getPwmMin8Bit() {
  return constrain((pwmMinMove * (float)PWM_MAX) / (float)PEND_PWM_HW_MAX, 0.0f, 150.0f);
}

void setPwmPendulum10Bit() {
  analogWriteResolution(BTS_RPWM_PIN, PEND_PWM_RES);
  analogWriteResolution(BTS_LPWM_PIN, PEND_PWM_RES);
  analogWriteFrequency(BTS_RPWM_PIN, PEND_PWM_FREQ);
  analogWriteFrequency(BTS_LPWM_PIN, PEND_PWM_FREQ);
}

void driveMotorRaw(int signedPwm) {
  if (signedPwm == 0) {
    analogWrite(BTS_RPWM_PIN, 0);
    analogWrite(BTS_LPWM_PIN, 0);
    digitalWrite(BTS_REN_PIN, LOW);
    digitalWrite(BTS_LEN_PIN, LOW);
    return;
  }
  int hwPwm = scalePwmTo10Bit((float)abs(signedPwm));
  digitalWrite(BTS_REN_PIN, HIGH);
  digitalWrite(BTS_LEN_PIN, HIGH);
  if (signedPwm > 0) {
    analogWrite(BTS_RPWM_PIN, hwPwm);
    analogWrite(BTS_LPWM_PIN, 0);
  } else {
    analogWrite(BTS_RPWM_PIN, 0);
    analogWrite(BTS_LPWM_PIN, hwPwm);
  }
}

void driveMotor10BitRaw(int signedPwm10Bit) {
  int clamped = constrain(signedPwm10Bit, -PEND_PWM_HW_MAX, PEND_PWM_HW_MAX);
  lastAppliedPwm10Bit = clamped;
  lastAppliedPwm = (int)lroundf(((float)clamped * (float)PWM_MAX) / (float)PEND_PWM_HW_MAX);
  lastAppliedPwmFloat = (float)lastAppliedPwm;

  if (clamped == 0) {
    analogWrite(BTS_RPWM_PIN, 0);
    analogWrite(BTS_LPWM_PIN, 0);
    digitalWrite(BTS_REN_PIN, LOW);
    digitalWrite(BTS_LEN_PIN, LOW);
    return;
  }

  int hwDir = clamped * cartPosMotorSign;
  int mag = abs(hwDir);
  digitalWrite(BTS_REN_PIN, HIGH);
  digitalWrite(BTS_LEN_PIN, HIGH);
  if (hwDir > 0) {
    analogWrite(BTS_RPWM_PIN, mag);
    analogWrite(BTS_LPWM_PIN, 0);
  } else {
    analogWrite(BTS_RPWM_PIN, 0);
    analogWrite(BTS_LPWM_PIN, mag);
  }
}

void remDaruratCart(bool hitUpperEnd) {
  g_oledRunTaskActive = false;
  if (timerStarted && controlTimer != nullptr) {
    esp_timer_stop(controlTimer);
    timerStarted = false;
  }
  controlTicksPending = 0;

  float halfRail = getHalfRailMm();
  float vTowardWall = hitUpperEnd ? cartVelocityMmS : -cartVelocityMmS;
  float distToPhysicalWall = hitUpperEnd ? (halfRail - cartPositionMm) : (halfRail + cartPositionMm);

  if (vTowardWall > 25.0f && distToPhysicalWall > HARD_BUMPER_FLOOR_MM) {
    int brakeDir = hitUpperEnd ? -cartPosMotorSign : cartPosMotorSign;
    int brakePwm = constrain((int)roundf(getPwmMin8Bit() + vTowardWall * 0.35f), 45, 165);
    driveMotorRaw(brakeDir * brakePwm);

    unsigned long t0 = millis();
    long prevCnt = readEncoderSafe();
    while (millis() - t0 < 85) {
      delay(5);
      long curCnt = readEncoderSafe();
      float curMm = (curCnt - cartZeroCount) * cartMmPerCount;
      float remWall = hitUpperEnd ? (halfRail - curMm) : (halfRail + curMm);
      long stepDiff = (curCnt - prevCnt) * (hitUpperEnd ? 1 : -1);
      prevCnt = curCnt;
      if (stepDiff <= 0 || remWall <= HARD_BUMPER_FLOOR_MM) break;
    }
  }

  analogWrite(BTS_RPWM_PIN, 0);
  analogWrite(BTS_LPWM_PIN, 0);
  digitalWrite(BTS_REN_PIN, HIGH);
  digitalWrite(BTS_LEN_PIN, HIGH);
  delay(220);

  digitalWrite(BTS_REN_PIN, LOW);
  digitalWrite(BTS_LEN_PIN, LOW);
  lastAppliedPwm = 0;
  lastAppliedPwm10Bit = 0;
  lastAppliedPwmFloat = 0.0f;
  controlOutput = 0.0f;
  if (g_oledMutex != nullptr && xSemaphoreTake(g_oledMutex, pdMS_TO_TICKS(60)) == pdTRUE) {
    xSemaphoreGive(g_oledMutex);
  }
}

void hentikanMotor() {
  g_oledRunTaskActive = false;
  bool wasMoving = (lastAppliedPwm != 0);

  if (timerStarted && controlTimer != nullptr) {
    esp_timer_stop(controlTimer);
    timerStarted = false;
  }
  controlTicksPending = 0;
  lastAppliedPwm = 0;
  lastAppliedPwm10Bit = 0;
  lastAppliedPwmFloat = 0.0f;
  controlOutput = 0.0f;

  analogWrite(BTS_RPWM_PIN, 0);
  analogWrite(BTS_LPWM_PIN, 0);

  if (wasMoving) {
    digitalWrite(BTS_REN_PIN, HIGH);
    digitalWrite(BTS_LEN_PIN, HIGH);
    delay(80);
  }

  digitalWrite(BTS_REN_PIN, LOW);
  digitalWrite(BTS_LEN_PIN, LOW);
  if (g_oledMutex != nullptr && xSemaphoreTake(g_oledMutex, pdMS_TO_TICKS(60)) == pdTRUE) {
    xSemaphoreGive(g_oledMutex);
  }
}

void tulisMotor(float signedCommand) {
  if (controlState != CTRL_RUN) {
    lastAppliedPwm = 0;
    lastAppliedPwm10Bit = 0;
    lastAppliedPwmFloat = 0.0f;
    analogWrite(BTS_RPWM_PIN, 0);
    analogWrite(BTS_LPWM_PIN, 0);
    digitalWrite(BTS_REN_PIN, LOW);
    digitalWrite(BTS_LEN_PIN, LOW);
    return;
  }

  signedCommand = constrain(signedCommand, -PWM_MAX, PWM_MAX);

  float cartCmd = signedCommand * (float)cartPosMotorSign;
  float safeLim = getRailSafeLimitMm();
  float distToMax = safeLim - cartPositionMm;
  float distToMin = cartPositionMm + safeLim;
  float velTowardMax =  cartVelocityMmS;
  float velTowardMin = -cartVelocityMmS;

  float stopDistMax = (velTowardMax > 0.0f) ? (velTowardMax * velTowardMax) / 3600.0f : 0.0f;
  float stopDistMin = (velTowardMin > 0.0f) ? (velTowardMin * velTowardMin) / 3600.0f : 0.0f;

  float minPwm8 = getPwmMin8Bit();
  if (cartCmd > 0.0f) {
    if (distToMax <= 0.0f || distToMax <= stopDistMax) {
      cartCmd = (velTowardMax > 18.0f) ? -constrain(velTowardMax * 0.45f, minPwm8, 165.0f) : 0.0f;
    } else if (distToMax < SOFT_BUMPER_ZONE_MM) {
      float ratio = distToMax / SOFT_BUMPER_ZONE_MM;
      cartCmd *= (ratio * ratio);
      if (velTowardMax > 40.0f) cartCmd -= (1.0f - ratio) * (velTowardMax * 0.25f);
    }
  }
  if (cartCmd < 0.0f) {
    if (distToMin <= 0.0f || distToMin <= stopDistMin) {
      cartCmd = (velTowardMin > 18.0f) ? constrain(velTowardMin * 0.45f, minPwm8, 165.0f) : 0.0f;
    } else if (distToMin < SOFT_BUMPER_ZONE_MM) {
      float ratio = distToMin / SOFT_BUMPER_ZONE_MM;
      cartCmd *= (ratio * ratio);
      if (velTowardMin > 40.0f) cartCmd += (1.0f - ratio) * (velTowardMin * 0.25f);
    }
  }

  signedCommand = constrain(cartCmd * (float)cartPosMotorSign, -PWM_MAX, PWM_MAX);
  float mag = fabs(signedCommand);

  float signedTargetFloat = 0.0f;
  if (mag >= DEADZONE_QUIET_FLOOR) {
    float pwmFloat = 0.0f;
    if (mag < DEADZONE_RAMP_KNEE) {
      float r = (mag - DEADZONE_QUIET_FLOOR) / (DEADZONE_RAMP_KNEE - DEADZONE_QUIET_FLOOR);
      pwmFloat = (r * r) * minPwm8;
    } else {
      pwmFloat = minPwm8 + ((mag - DEADZONE_RAMP_KNEE) / ((float)PWM_MAX - DEADZONE_RAMP_KNEE)) * ((float)PWM_MAX - minPwm8);
    }
    pwmFloat = constrain(pwmFloat, 0.0f, (float)PWM_MAX);
    signedTargetFloat = (signedCommand >= 0.0f) ? pwmFloat : -pwmFloat;
  }

  bool calmZone = (fabs(tiltFromUprightDeg) < 1.6f && fabs(angularVelocity) < 22.0f);
  float pwmOutFloat = calmZone
    ? (0.45f * lastAppliedPwmFloat + 0.55f * signedTargetFloat)
    : constrain(signedTargetFloat, lastAppliedPwmFloat - (float)MAX_PWM_STEP_PER_TICK, lastAppliedPwmFloat + (float)MAX_PWM_STEP_PER_TICK);

  if (fabs(pwmOutFloat) < 1.0f) pwmOutFloat = 0.0f;
  lastAppliedPwmFloat = pwmOutFloat;
  lastAppliedPwm = (int)roundf(pwmOutFloat);
  int hwPwm = scalePwmTo10Bit(fabsf(pwmOutFloat));
  lastAppliedPwm10Bit = (pwmOutFloat >= 0.0f) ? hwPwm : -hwPwm;

  digitalWrite(BTS_REN_PIN, HIGH);
  digitalWrite(BTS_LEN_PIN, HIGH);
  if (hwPwm == 0) {
    analogWrite(BTS_RPWM_PIN, 0);
    analogWrite(BTS_LPWM_PIN, 0);
  } else if (pwmOutFloat > 0.0f) {
    analogWrite(BTS_RPWM_PIN, hwPwm);
    analogWrite(BTS_LPWM_PIN, 0);
  } else {
    analogWrite(BTS_RPWM_PIN, 0);
    analogWrite(BTS_LPWM_PIN, hwPwm);
  }
}

void jalankanAutoCekMotor() {
  hentikanMotor();
  Serial.println(F("\n=== MULAI AUTO CEK DEADBAND MOTOR (PWM_MIN) ==="));

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(10, 13, "AUTO CEK MOTOR");
  u8g2.drawHLine(4, 17, 120);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(4, 30, "Mencari PWM mulai");
  u8g2.drawStr(4, 41, "gerak (deadband)...");
  u8g2.sendBuffer();

  int testDir = (cartPositionMm > 0.0f) ? -cartPosMotorSign : cartPosMotorSign;
  if (testDir == 0) testDir = 1;
  long baseCnt = readEncoderSafe();
  int detectedPwm = 45;

  for (int p = 18; p <= 110; p += 2) {
    if (digitalRead(BTN_STOP) == LOW) {
      driveMotorRaw(0);
      return;
    }
    driveMotorRaw(testDir * p);
    delay(40);
    long rawDiff = readEncoderSafe() - baseCnt;
    long diff = labs(rawDiff);

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(10, 13, "AUTO CEK MOTOR");
    u8g2.drawHLine(4, 17, 120);
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.setCursor(4, 32);
    u8g2.print("UJI PWM : "); u8g2.print(scalePwmTo10Bit((float)p));
    u8g2.setCursor(4, 44);
    u8g2.print("GERAK   : "); u8g2.print(diff); u8g2.print(" cnt");
    u8g2.sendBuffer();

    if (diff >= 5) {
      detectedPwm = p;
      cartPosMotorSign = ((testDir * rawDiff) > 0) ? 1 : -1;
      break;
    }
  }
  driveMotorRaw(0);
  delay(120);
  driveMotorRaw(-testDir * detectedPwm);
  delay(65);
  driveMotorRaw(0);

  int detected10Bit = scalePwmTo10Bit((float)detectedPwm);
  pwmMinMove = constrain((float)scalePwmTo10Bit((float)(detectedPwm - 2)), 80.0f, 380.0f);
  pendulumPrefs.putFloat("pwm_min", pwmMinMove);
  pendulumPrefs.putBool("pwm_min_10b", true);
  pendulumPrefs.putInt("cpos_msign", cartPosMotorSign);

  char b1[24], b2[24];
  snprintf(b1, sizeof(b1), "PWM Gerak: %d", detected10Bit);
  snprintf(b2, sizeof(b2), "PWM_MIN  : %.0f", pwmMinMove);
  tampilPesanKalibrasi("MOTOR TERKALIBRASI", b1, b2, (int)pwmMinMove);
}
