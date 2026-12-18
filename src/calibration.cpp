#include "calibration.h"
#include "config.h"
#include "globals.h"
#include "encoder.h"
#include "sensors.h"
#include "motor.h"
#include "pid_control.h"
#include "storage.h"
#include <math.h>
#include <stdio.h>

void tampilStatusAutoMeasure(const char* title, const char* tahap, const char* ket, float nilaiMm, long cnt) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(6, 12, title);
  u8g2.drawHLine(4, 15, 120);

  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(4, 27, tahap);
  u8g2.drawStr(4, 38, ket);

  u8g2.setCursor(4, 49);
  u8g2.print("POS:");
  u8g2.print(nilaiMm, 1);
  u8g2.print("mm (");
  u8g2.print(cnt);
  u8g2.print(")");

  u8g2.drawHLine(4, 53, 120);
  u8g2.drawStr(4, 63, "STOP: BATAL DARURAT");
  u8g2.sendBuffer();
}

void tampilPesanKalibrasi(const char* judul, const char* baris1, const char* baris2, int nilaiInt, float nilaiFloat) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(12, 13, judul);
  u8g2.drawHLine(4, 17, 120);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(6, 30, baris1);
  u8g2.drawStr(6, 42, baris2);
  if (nilaiInt != -99999) {
    u8g2.setCursor(6, 54);
    u8g2.print("VAL = ");
    u8g2.print(nilaiInt);
  } else if (nilaiFloat > -99990.0f) {
    u8g2.setCursor(6, 54);
    u8g2.print("VAL = ");
    u8g2.print(nilaiFloat, 1);
  }
  u8g2.sendBuffer();
  delay(1200);
}

void jalankanAutoKalibrasiMmPerCount(float jarakFisikMm) {
  hentikanMotor();
  if (jarakFisikMm < 20.0f) jarakFisikMm = 20.0f;
  float halfTargetMm = jarakFisikMm * 0.5f;

  Serial.print(F("\n=== MULAI AUTO KALIBRASI MM/COUNT (JARAK FISIK = "));
  Serial.print(jarakFisikMm, 1);
  Serial.println(F(" mm) ==="));

  int cruisePwm = constrain((int)roundf(getPwmMin8Bit()) + 12, 42, 78);
  int kickPwm   = constrain(cruisePwm + 16, 62, 95);

  int dirToPlusCount = 1;
  long probeStart = readEncoderSafe();
  driveMotorRaw(kickPwm);
  delay(110);
  driveMotorRaw(0);
  delay(60);
  long probeDiff = readEncoderSafe() - probeStart;

  if (probeDiff > 3) {
    dirToPlusCount = 1;
  } else if (probeDiff < -3) {
    dirToPlusCount = -1;
  } else {
    probeStart = readEncoderSafe();
    driveMotorRaw(-kickPwm);
    delay(110);
    driveMotorRaw(0);
    delay(60);
    probeDiff = readEncoderSafe() - probeStart;
    if (probeDiff > 3) dirToPlusCount = -1;
    else if (probeDiff < -3) dirToPlusCount = 1;
  }

  cartPosMotorSign = dirToPlusCount;
  pendulumPrefs.putInt("cpos_msign", cartPosMotorSign);

  int pwmTowardStartEnd = -dirToPlusCount * cruisePwm;
  int pwmTowardFarEnd   =  dirToPlusCount * cruisePwm;

  tampilStatusAutoMeasure("AUTO MM/COUNT", "FASE 1/3: UJUNG KIRI", "Menuju stopper -min", -halfTargetMm, readEncoderSafe());
  driveMotorRaw(-dirToPlusCount * kickPwm);
  delay(70);
  driveMotorRaw(pwmTowardStartEnd);

  unsigned long phaseStart = millis();
  unsigned long stallStart = 0;
  long lastSampleCnt = readEncoderSafe();

  while (true) {
    if (digitalRead(BTN_STOP) == LOW) {
      driveMotorRaw(0);
      tampilPesanKalibrasi("DIBATALKAN", "Auto MM/CNT Dihentikan", "Oleh Tombol STOP");
      return;
    }
    if (millis() - phaseStart > 8000) {
      driveMotorRaw(0);
      tampilPesanKalibrasi("GAGAL TIMEOUT", "Ujung Kiri Tidak", "Terdeteksi (<8s)");
      return;
    }

    delay(20);
    long nowCnt = readEncoderSafe();
    long stepDelta = labs(nowCnt - lastSampleCnt);
    lastSampleCnt = nowCnt;

    if (millis() - phaseStart > 280) {
      if (stepDelta <= 1) {
        if (stallStart == 0) stallStart = millis();
        if (millis() - stallStart >= 220) break;
      } else {
        stallStart = 0;
      }
    }
    tampilStatusAutoMeasure("AUTO MM/COUNT", "FASE 1/3: UJUNG KIRI", "Menuju stopper -min", -halfTargetMm, nowCnt);
  }

  driveMotorRaw(0);
  delay(180);

  long startStopperCount = readEncoderSafe();
  cartPositionMm = -halfTargetMm;

  tampilStatusAutoMeasure("AUTO MM/COUNT", "FASE 2/3: UJUNG KANAN", "Menuju stopper +max", -halfTargetMm, 0);
  driveMotorRaw(dirToPlusCount * kickPwm);
  delay(70);
  driveMotorRaw(pwmTowardFarEnd);

  phaseStart = millis();
  stallStart = 0;
  lastSampleCnt = startStopperCount;

  while (true) {
    if (digitalRead(BTN_STOP) == LOW) {
      driveMotorRaw(0);
      tampilPesanKalibrasi("DIBATALKAN", "Auto MM/CNT Dihentikan", "Oleh Tombol STOP");
      return;
    }
    if (millis() - phaseStart > 8000) {
      driveMotorRaw(0);
      tampilPesanKalibrasi("GAGAL TIMEOUT", "Ujung Kanan Tidak", "Terdeteksi (<8s)");
      return;
    }

    delay(20);
    long nowCnt = readEncoderSafe();
    long stepDelta = labs(nowCnt - lastSampleCnt);
    lastSampleCnt = nowCnt;
    long deltaFromStart = nowCnt - startStopperCount;
    float estMm = (deltaFromStart * cartMmPerCount) - halfTargetMm;

    if (millis() - phaseStart > 280) {
      if (stepDelta <= 1) {
        if (stallStart == 0) stallStart = millis();
        if (millis() - stallStart >= 220) break;
      } else {
        stallStart = 0;
      }
    }
    tampilStatusAutoMeasure("AUTO MM/COUNT", "FASE 2/3: UJUNG KANAN", "Menuju stopper +max", estMm, deltaFromStart);
  }

  driveMotorRaw(0);
  delay(180);

  long endCount = readEncoderSafe();
  long spanCounts = labs(endCount - startStopperCount);

  if (spanCounts < 40) {
    tampilPesanKalibrasi("KALIBRASI GAGAL", "Pulsa Terlalu Sedikit", "Cek Encoder A/B", (int)spanCounts);
    return;
  }

  totalRailCounts  = spanCounts;
  cartMmPerCount   = jarakFisikMm / (float)totalRailCounts;
  railLengthMm     = jarakFisikMm;
  cartCenterMm     = 0.0f;
  cartZeroCount    = (startStopperCount + endCount) / 2;

  if (railSafeMarginMm > railLengthMm * 0.30f) {
    railSafeMarginMm = max(10.0f, railLengthMm * 0.15f);
  }

  driveMotorRaw(-dirToPlusCount * kickPwm);
  delay(60);

  phaseStart = millis();
  int slowPwm = constrain((int)roundf(getPwmMin8Bit()) + 3, 34, 62);

  while (true) {
    if (digitalRead(BTN_STOP) == LOW || millis() - phaseStart > 6000) {
      driveMotorRaw(0);
      break;
    }

    long nowCnt = readEncoderSafe();
    float curMm = (nowCnt - cartZeroCount) * cartMmPerCount;
    float errMm = 0.0f - curMm;

    if (fabs(errMm) <= 1.2f || curMm <= 0.0f) {
      driveMotorRaw(dirToPlusCount * slowPwm);
      delay(25);
      driveMotorRaw(0);
      break;
    }

    int movePwm = (fabs(errMm) > 25.0f) ? cruisePwm : slowPwm;
    driveMotorRaw(-dirToPlusCount * movePwm);

    tampilStatusAutoMeasure("AUTO MM/COUNT", "FASE 3/3: KE TENGAH", "Menuju titik 0.0 mm", curMm, nowCnt - cartZeroCount);
    delay(10);
  }

  driveMotorRaw(0);
  delay(120);

  resetEncoderZero();
  cartZeroCount = 0;
  previousCartCount = 0;
  cartPositionMm = 0.0f;

  pendulumPrefs.putFloat("mm_count", cartMmPerCount);
  pendulumPrefs.putLong("cart_zero", 0);
  pendulumPrefs.putLong("rail_cnts", totalRailCounts);
  pendulumPrefs.putFloat("rail_len", railLengthMm);
  pendulumPrefs.putFloat("cart_center", cartCenterMm);
  pendulumPrefs.putFloat("safe_margin", railSafeMarginMm);
  pendulumPrefs.putBool("zero_ctr_v2", true);

  Serial.print(F("AUTO MM/COUNT SELESAI -> Total Pulsa = ")); Serial.print(totalRailCounts);
  Serial.print(F(" | Rel = +-")); Serial.print(getHalfRailMm(), 1);
  Serial.print(F(" mm (0mm=Tengah) | MM/COUNT = ")); Serial.println(cartMmPerCount, 6);

  char baris1[26], baris2[26];
  snprintf(baris1, sizeof(baris1), "MM/CNT: %.5f", cartMmPerCount);
  snprintf(baris2, sizeof(baris2), "0=TENGAH (+-%.0fmm)", getHalfRailMm());
  tampilPesanKalibrasi("MM/CNT TERKALIBRASI", baris1, baris2);
}

void tampilSetupAutoMm() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(14, 12, "AUTO MM/COUNT");
  u8g2.drawHLine(4, 15, 120);

  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(4, 26, "PANJANG GERAK REL:");

  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.setCursor(18, 40);
  u8g2.print("< ");
  u8g2.print(autoMmTargetLength, 0);
  u8g2.print(" mm >");

  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setCursor(4, 51);
  u8g2.print("SAAT INI: ");
  u8g2.print(cartMmPerCount, 4);

  u8g2.drawHLine(4, 54, 120);
  u8g2.drawStr(4, 63, "UP/DN:+/-5 | OK:MULAI");
  u8g2.sendBuffer();
}

void tampilEditTolAutoStart() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(6, 12, "TOL AUTO-START 180d");
  u8g2.drawHLine(4, 15, 120);

  u8g2.setCursor(20, 30);
  u8g2.print("< +-");
  u8g2.print(armAngleTolDeg, 1);
  u8g2.print(" deg >");

  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setCursor(4, 42);
  u8g2.print("ZONA:");
  u8g2.print(180.0f - armAngleTolDeg, 0);
  u8g2.print("d s/d ");
  u8g2.print(180.0f + armAngleTolDeg, 0);
  u8g2.print("d");

  u8g2.setCursor(4, 51);
  u8g2.print("TAHAN ");
  u8g2.print(AUTO_HOLD_MS);
  u8g2.print("ms -> RUN");

  u8g2.drawHLine(4, 54, 120);
  u8g2.drawStr(4, 63, "UP/DN:+/-1 | OK:SIMPAN");
  u8g2.sendBuffer();
}

void tampilEditBatasUjung() {
  float safeLim = getRailSafeLimitMm();
  float areaAktif = max(0.0f, 2.0f * safeLim);

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(12, 12, "BATAS UJUNG REL");
  u8g2.drawHLine(4, 15, 120);

  u8g2.setCursor(24, 29);
  u8g2.print("< ");
  u8g2.print(railSafeMarginMm, 0);
  u8g2.print(" mm >");

  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setCursor(4, 41);
  u8g2.print("BATAS: +-");
  u8g2.print(safeLim, 0);
  u8g2.print(" mm");

  u8g2.setCursor(4, 51);
  u8g2.print("GERAK BEBAS: ");
  u8g2.print(areaAktif, 0);
  u8g2.print(" mm");

  u8g2.drawHLine(4, 54, 120);
  u8g2.drawStr(4, 63, "UP/DN:+/-2 | OK:SIMPAN");
  u8g2.sendBuffer();
}

void tampilMenuKalibrasi() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(14, 12, "MENU KALIBRASI");
  u8g2.drawHLine(4, 16, 120);

  if (selectedCalMenu == 5 && cartCalStage == 1) {
    long currentCnt = readEncoderSafe();
    long delta = currentCnt - cartCalibrationStartCount;

    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawStr(4, 28, "1. GESER DARI UJUNG");
    u8g2.drawStr(4, 37, "   KIRI KE UJUNG KANAN");
    u8g2.setCursor(4, 49);
    u8g2.print("DELTA : "); u8g2.print(delta); u8g2.print(" cnt");
    u8g2.drawHLine(4, 54, 120);
    u8g2.drawStr(4, 63, "OK:LANJUT | STOP:BATAL");
    u8g2.sendBuffer();
    return;
  }

  if (selectedCalMenu == 5 && cartCalStage == 2) {
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawStr(4, 27, "2. PANJANG REL (MM):");
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.setCursor(18, 41);
    u8g2.print("< "); u8g2.print(cartCalDistanceMm, 0); u8g2.print(" mm >");

    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.setCursor(4, 51);
    u8g2.print("UJUNG = +-"); u8g2.print(cartCalDistanceMm * 0.5f, 1); u8g2.print(" mm");
    u8g2.drawHLine(4, 54, 120);
    u8g2.drawStr(4, 63, "UP/DN:+/-5mm | OK:SIMPAN");
    u8g2.sendBuffer();
    return;
  }

  if (selectedCalMenu < calMenuFirstVisible) calMenuFirstVisible = selectedCalMenu;
  if (selectedCalMenu >= calMenuFirstVisible + 3) calMenuFirstVisible = selectedCalMenu - 2;

  for (int row = 0; row < 3; row++) {
    int i = calMenuFirstVisible + row;
    if (i >= totalCalMenu) break;
    int y = 29 + row * 12;

    if (i == selectedCalMenu) {
      u8g2.drawRBox(3, y - 9, 122, 11, 2);
      u8g2.setDrawColor(0);
    }
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawStr(6, y, calMenuItems[i]);

    if (i == 0 && angleZeroValid)    u8g2.drawStr(98, y, "[OK]");
    if (i == 1 && angleHangValid)    u8g2.drawStr(98, y, "[OK]");
    if (i == 2 && anglePlus90Valid)  u8g2.drawStr(98, y, "[OK]");
    if (i == 3 && angleMinus90Valid) u8g2.drawStr(98, y, "[OK]");
    if (i == 4) {
      u8g2.setCursor(86, y);
      u8g2.print(cartMmPerCount, 3);
    }
    if (i == 7) u8g2.drawStr(98, y, (motorDirSign > 0) ? "[+1]" : "[-1]");
    if (i == 8) {
      u8g2.setCursor(96, y);
      u8g2.print((int)railSafeMarginMm);
      u8g2.print("mm");
    }
    if (i == 9) {
      u8g2.setCursor(92, y);
      u8g2.print("+-");
      u8g2.print((int)roundf(armAngleTolDeg));
      u8g2.print("d");
    }
    u8g2.setDrawColor(1);
  }

  u8g2.drawHLine(4, 54, 120);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(4, 63, "OK:PILIH | STOP:KEMBALI");
  u8g2.sendBuffer();
}

void tampilMonitorKalibrasi() {
  int raw = analogRead(PENDULUM_ADC_PIN);
  float deg = hitungSudutTerKalibrasi(raw);
  long count = readEncoderSafe();
  float mm = (count - cartZeroCount) * cartMmPerCount;

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(8, 12, "MONITOR KALIBRASI");
  u8g2.drawHLine(4, 15, 120);

  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setCursor(4, 26);
  u8g2.print("ADC:"); u8g2.print(raw);
  u8g2.print(" | "); u8g2.print(deg, 1); u8g2.print("deg");

  u8g2.setCursor(4, 37);
  u8g2.print("POS:"); u8g2.print(mm, 1);
  u8g2.print(" / +-"); u8g2.print(getRailSafeLimitMm(), 0);

  u8g2.setCursor(4, 48);
  u8g2.print("MM/C:"); u8g2.print(cartMmPerCount, 4);
  u8g2.print(" M:"); u8g2.print((int)railSafeMarginMm);

  u8g2.drawHLine(4, 53, 120);
  u8g2.drawStr(4, 63, "0d=GANTUNG 180d=TEGAK");
  u8g2.sendBuffer();
}

void updateKalibrasi() {
  if (calAutoMmView) {
    if (btnUP.pressed()) {
      autoMmTargetLength += 5.0f;
      if (autoMmTargetLength > 2000.0f) autoMmTargetLength = 2000.0f;
      tampilSetupAutoMm();
    }
    if (btnDOWN.pressed()) {
      autoMmTargetLength -= 5.0f;
      if (autoMmTargetLength < 20.0f) autoMmTargetLength = 20.0f;
      tampilSetupAutoMm();
    }
    if (btnOK.pressed()) {
      calAutoMmView = false;
      jalankanAutoKalibrasiMmPerCount(autoMmTargetLength);
      tampilMenuKalibrasi();
    }
    return;
  }

  if (calEditTolView) {
    if (btnUP.pressed()) {
      armAngleTolDeg = min(15.0f, armAngleTolDeg + 1.0f);
      tampilEditTolAutoStart();
    }
    if (btnDOWN.pressed()) {
      armAngleTolDeg = max(2.0f, armAngleTolDeg - 1.0f);
      tampilEditTolAutoStart();
    }
    if (btnOK.pressed()) {
      calEditTolView = false;
      bool ok = simpanFloatTerverifikasi("arm_tol", armAngleTolDeg);
      tampilPesanKalibrasi(ok ? "TOLERANSI DISIMPAN" : "GAGAL SIMPAN NVS",
                           "Zona Auto-Start 180d", "Tersimpan ke Flash:", -99999, armAngleTolDeg);
      tampilMenuKalibrasi();
    }
    return;
  }

  if (calEditMarginView) {
    float maxMargin = max(12.0f, railLengthMm * 0.35f);
    if (btnUP.pressed()) {
      railSafeMarginMm = min(maxMargin, railSafeMarginMm + 2.0f);
      tampilEditBatasUjung();
    }
    if (btnDOWN.pressed()) {
      railSafeMarginMm = max(8.0f, railSafeMarginMm - 2.0f);
      tampilEditBatasUjung();
    }
    if (btnOK.pressed()) {
      calEditMarginView = false;
      bool ok = simpanFloatTerverifikasi("safe_margin", railSafeMarginMm);
      tampilPesanKalibrasi(ok ? "LIMIT TERSIMPAN" : "GAGAL SIMPAN NVS",
                           "Batas Aman Ujung Rel", "Tersimpan ke Flash:", -99999, railSafeMarginMm);
      tampilMenuKalibrasi();
    }
    return;
  }

  if (calMonitorView) {
    if (millis() - lastCalDisplay >= 250) {
      lastCalDisplay = millis();
      tampilMonitorKalibrasi();
    }
    return;
  }

  if (selectedCalMenu == 5 && cartCalStage == 1) {
    if (millis() - lastCalDisplay >= 150) {
      lastCalDisplay = millis();
      tampilMenuKalibrasi();
    }
  }

  if (selectedCalMenu == 5 && cartCalStage == 2) {
    if (btnUP.pressed()) {
      cartCalDistanceMm += 5.0f;
      if (cartCalDistanceMm > 2000.0f) cartCalDistanceMm = 2000.0f;
      tampilMenuKalibrasi();
    }
    if (btnDOWN.pressed()) {
      cartCalDistanceMm -= 5.0f;
      if (cartCalDistanceMm < 5.0f) cartCalDistanceMm = 5.0f;
      tampilMenuKalibrasi();
    }
    if (btnOK.pressed()) {
      long deltaCount = cartCalibrationEndCount - cartCalibrationStartCount;
      cartCalStage = 0;
      cartStartCaptured = false;

      if (deltaCount != 0) {
        totalRailCounts = labs(deltaCount);
        cartMmPerCount  = cartCalDistanceMm / (float)totalRailCounts;
        cartZeroCount   = (cartCalibrationStartCount + cartCalibrationEndCount) / 2;
        railLengthMm    = cartCalDistanceMm;
        cartCenterMm    = 0.0f;

        bool ok = simpanFloatTerverifikasi("mm_count", cartMmPerCount);
        pendulumPrefs.putLong("cart_zero", cartZeroCount);
        pendulumPrefs.putLong("rail_cnts", totalRailCounts);
        pendulumPrefs.putFloat("rail_len", railLengthMm);
        pendulumPrefs.putFloat("cart_center", cartCenterMm);
        pendulumPrefs.putBool("zero_ctr_v2", true);

        char b2[24];
        snprintf(b2, sizeof(b2), "Batas: +-%.1f mm", getHalfRailMm());
        tampilPesanKalibrasi(ok ? "KALIBRASI SUKSES" : "GAGAL SIMPAN NVS",
                             "0mm=Tengah Rel", b2);
      } else {
        tampilPesanKalibrasi("KALIBRASI GAGAL", "ERROR: Encoder 0", "Cek Kabel Phase A/B");
      }
      tampilMenuKalibrasi();
    }
    return;
  }

  if (btnUP.pressed()) {
    selectedCalMenu = (selectedCalMenu - 1 + totalCalMenu) % totalCalMenu;
    tampilMenuKalibrasi();
  }
  if (btnDOWN.pressed()) {
    selectedCalMenu = (selectedCalMenu + 1) % totalCalMenu;
    tampilMenuKalibrasi();
  }
  if (btnOK.pressed()) {
    switch (selectedCalMenu) {
      case 0: {
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf);
        u8g2.drawStr(14, 30, "SAMPLING 64x...");
        u8g2.drawStr(8, 45, "TAHAN TEGAK (180d)");
        u8g2.sendBuffer();
        int adcVal = readAngleADCPrecision();
        if (adcVal < 150 || adcVal > 3945) {
          tampilPesanKalibrasi("POSISI POT SALAH", "ADC Terlalu Pinggir", "Geser Poros Pot", adcVal);
        } else {
          angleZeroADC = adcVal;
          uprightADC = adcVal;
          uprightTrimDeg = 0.0f;
          angleZeroValid = true;
          pendulumCalibrated = true;
          pendulumPrefs.putFloat("ang_trim", uprightTrimDeg);
          bool ok1 = simpanIntTerverifikasi("ang_zero", angleZeroADC);
          bool ok2 = simpanIntTerverifikasi("upright", uprightADC);
          tampilPesanKalibrasi((ok1 && ok2) ? "KALIBRASI SUKSES" : "GAGAL SIMPAN NVS",
                               "Tegak = 180 Derajat", "Tersimpan ke Flash", angleZeroADC);
        }
        tampilMenuKalibrasi();
        break;
      }
      case 1: {
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf);
        u8g2.drawStr(14, 30, "SAMPLING 64x...");
        u8g2.drawStr(6, 45, "BIARKAN GANTUNG 0d");
        u8g2.sendBuffer();
        int adcVal = readAngleADCPrecision();
        if (!angleZeroValid) {
          tampilPesanKalibrasi("URUTAN SALAH", "Kalibrasi 180 TEGAK", "Terlebih Dahulu!");
        } else if (abs(adcVal - angleZeroADC) <= 150) {
          tampilPesanKalibrasi("KALIBRASI GAGAL", "Selisih ADC < 150", "Cek Pot / Deadzone", adcVal);
        } else {
          angleHangADC = adcVal;
          angleHangValid = true;
          bool ok = simpanIntTerverifikasi("ang_hang", angleHangADC);
          tampilPesanKalibrasi(ok ? "KALIBRASI SUKSES" : "GAGAL SIMPAN NVS",
                               "Gantung = 0 Derajat", "Tersimpan ke Flash", angleHangADC);
        }
        tampilMenuKalibrasi();
        break;
      }
      case 2: {
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf);
        u8g2.drawStr(14, 30, "SAMPLING 64x...");
        u8g2.drawStr(6, 45, "KANAN DATAR (270d)");
        u8g2.sendBuffer();
        int adcVal = readAngleADCPrecision();
        if (!angleZeroValid) {
          tampilPesanKalibrasi("URUTAN SALAH", "Kalibrasi 180 TEGAK", "Terlebih Dahulu!");
        } else if (abs(adcVal - angleZeroADC) <= 80) {
          tampilPesanKalibrasi("KALIBRASI GAGAL", "Selisih ADC < 80", "Cek Pot / Deadzone", adcVal);
        } else {
          anglePlus90ADC = adcVal;
          anglePlus90Valid = true;
          bool ok = simpanIntTerverifikasi("ang_p90", anglePlus90ADC);
          tampilPesanKalibrasi(ok ? "KALIBRASI SUKSES" : "GAGAL SIMPAN NVS",
                               "Kanan = 270 Derajat", "Tersimpan ke Flash", anglePlus90ADC);
        }
        tampilMenuKalibrasi();
        break;
      }
      case 3: {
        u8g2.clearBuffer();
        u8g2.setFont(u8g2_font_6x12_tf);
        u8g2.drawStr(14, 30, "SAMPLING 64x...");
        u8g2.drawStr(8, 45, "KIRI DATAR (90d)");
        u8g2.sendBuffer();
        int adcVal = readAngleADCPrecision();
        if (!angleZeroValid) {
          tampilPesanKalibrasi("URUTAN SALAH", "Kalibrasi 180 TEGAK", "Terlebih Dahulu!");
        } else if (abs(adcVal - angleZeroADC) <= 80) {
          tampilPesanKalibrasi("KALIBRASI GAGAL", "Selisih ADC < 80", "Cek Pot / Deadzone", adcVal);
        } else {
          angleMinus90ADC = adcVal;
          angleMinus90Valid = true;
          bool ok = simpanIntTerverifikasi("ang_m90", angleMinus90ADC);
          tampilPesanKalibrasi(ok ? "KALIBRASI SUKSES" : "GAGAL SIMPAN NVS",
                               "Kiri = 90 Derajat", "Tersimpan ke Flash", angleMinus90ADC);
        }
        tampilMenuKalibrasi();
        break;
      }
      case 4:
        calAutoMmView = true;
        autoMmTargetLength = (railLengthMm >= 20.0f) ? railLengthMm : 250.0f;
        tampilSetupAutoMm();
        break;
      case 5:
        if (cartCalStage == 0) {
          cartCalibrationStartCount = readEncoderSafe();
          cartStartCaptured = true;
          cartCalStage = 1;
          tampilMenuKalibrasi();
        } else if (cartCalStage == 1) {
          cartCalibrationEndCount = readEncoderSafe();
          cartCalStage = 2;
          tampilMenuKalibrasi();
        }
        break;
      case 6:
        jalankanAutoCekMotor();
        tampilMenuKalibrasi();
        break;
      case 7:
        motorDirSign = -motorDirSign;
        pendulumPrefs.putInt("mdir_sign", motorDirSign);
        tampilPesanKalibrasi("ARAH MOTOR DIUBAH",
                             motorDirSign > 0 ? "Polaritas: +1 (Normal)" : "Polaritas: -1 (Balik)",
                             "Tersimpan ke Flash");
        tampilMenuKalibrasi();
        break;
      case 8:
        calEditMarginView = true;
        tampilEditBatasUjung();
        break;
      case 9:
        calEditTolView = true;
        tampilEditTolAutoStart();
        break;
      case 10:
        calMonitorView = true;
        lastCalDisplay = 0;
        tampilMonitorKalibrasi();
        break;
    }
  }
}
