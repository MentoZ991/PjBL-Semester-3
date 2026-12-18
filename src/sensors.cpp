#include "sensors.h"
#include "config.h"
#include "globals.h"
#include "encoder.h"
#include <stdlib.h>
#include <math.h>

static int compareInt(const void* a, const void* b) {
  return (*(const int*)a - *(const int*)b);
}

int readAngleADCFastTrimmed() {
  const int SAMPLES = 16;
  int min1 = 4096, min2 = 4096;
  int max1 = -1, max2 = -1;
  uint32_t total = 0;

  for (int i = 0; i < SAMPLES; i++) {
    int v = analogRead(PENDULUM_ADC_PIN);
    total += (uint32_t)v;
    if (v < min1) {
      min2 = min1;
      min1 = v;
    } else if (v < min2) {
      min2 = v;
    }
    if (v > max1) {
      max2 = max1;
      max1 = v;
    } else if (v > max2) {
      max2 = v;
    }
  }
  total -= (uint32_t)(min1 + min2 + max1 + max2);
  return (int)(total / 12);
}

int readAngleADCPrecision() {
  const int SAMPLES = 64;
  int buf[SAMPLES];
  for (int i = 0; i < SAMPLES; i++) {
    buf[i] = analogRead(PENDULUM_ADC_PIN);
    delayMicroseconds(300);
  }
  qsort(buf, SAMPLES, sizeof(int), compareInt);

  uint32_t total = 0;
  for (int i = 16; i < 48; i++) {
    total += buf[i];
  }
  return (int)(total / 32);
}

bool fullAngleCalibrationReady() {
  if (!angleZeroValid || !anglePlus90Valid || !angleMinus90Valid) return false;
  int diffP = anglePlus90ADC - angleZeroADC;
  int diffM = angleMinus90ADC - angleZeroADC;
  return ((diffP > 80 && diffM < -80) || (diffP < -80 && diffM > 80));
}

bool hangAngleCalibrationReady() {
  return (angleZeroValid && angleHangValid && abs(angleZeroADC - angleHangADC) > 150);
}

float hitungTiltDariTegak(int raw) {
  float t = 0.0f;
  if (fullAngleCalibrationReady()) {
    bool normalPolarity = (anglePlus90ADC > angleZeroADC);
    bool isPositiveSide = normalPolarity ? (raw >= angleZeroADC) : (raw <= angleZeroADC);
    if (isPositiveSide) {
      t = ((float)(raw - angleZeroADC) * 90.0f) / (float)(anglePlus90ADC - angleZeroADC);
    } else {
      t = ((float)(raw - angleZeroADC) * -90.0f) / (float)(angleMinus90ADC - angleZeroADC);
    }
  } else if (hangAngleCalibrationReady()) {
    t = ((float)(raw - angleZeroADC) * 180.0f) / (float)(angleZeroADC - angleHangADC);
  } else {
    t = ((float)raw - uprightADC) * (SENSOR_ELECTRICAL_DEG / 4095.0f);
  }
  return t - uprightTrimDeg;
}

float tiltKeSudutAbsolut(float tiltFromUpright) {
  float deg = 180.0f + tiltFromUpright;
  while (deg < 0.0f) deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return deg;
}

float hitungSudutTerKalibrasi(int raw) {
  return tiltKeSudutAbsolut(hitungTiltDariTegak(raw));
}

void bacaSensorKendali(float dt) {
  int raw = readAngleADCFastTrimmed();
  float rawTilt = hitungTiltDariTegak(raw);
  float angAlpha = (fabs(rawTilt) > 2.8f || fabs(angularVelocity) > 30.0f) ? 0.15f : ANGLE_LPF_ALPHA;
  tiltFromUprightDeg = (angAlpha * tiltFromUprightDeg) + ((1.0f - angAlpha) * rawTilt);
  angleDeg = tiltKeSudutAbsolut(tiltFromUprightDeg);

  if (dt > 0.0f) {
    float velocityNow = (tiltFromUprightDeg - previousTiltDeg) / dt;
    float velAlpha = (fabs(tiltFromUprightDeg) > 2.8f || fabs(angularVelocity) > 30.0f) ? 0.48f : ANG_VEL_LPF_ALPHA;
    angularVelocity = (velAlpha * angularVelocity) + ((1.0f - velAlpha) * velocityNow);
  }
  previousTiltDeg = tiltFromUprightDeg;
  previousAngleDeg = angleDeg;

  long count = readEncoderSafe();
  cartPositionMm = (count - cartZeroCount) * cartMmPerCount;
  if (dt > 0.0f) {
    float velocityCartNow = ((count - previousCartCount) * cartMmPerCount) / dt;
    cartVelocityMmS = (POS_VEL_LPF_ALPHA * cartVelocityMmS) + ((1.0f - POS_VEL_LPF_ALPHA) * velocityCartNow);
  }
  previousCartCount = count;
}
