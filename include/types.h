#pragma once
#include <Arduino.h>

enum Mode {
  BOOT,
  MENU,
  PENDULUM,
  PENGUJIAN,
  TUNING,
  KALIBRASI
};

enum ControlState {
  CTRL_IDLE,
  CTRL_CENTERING,
  CTRL_ARMED,
  CTRL_RUN,
  CTRL_STOP,
  CTRL_FAULT
};

enum ActiveTestType {
  TEST_NONE,
  TEST_TOG,
  TEST_STEP,
  TEST_JITTER,
  TEST_LED_DEMO
};

struct OledRunSnapshot {
  float angleDeg;
  float angularVelocity;
  float cartPositionMm;
  int   pwm10Bit;
  float kpAng;
  float kiAng;
  float kdAng;
};

struct LogSample {
  uint32_t ms;
  int16_t angle_x100;
  int16_t omega_x10;
  int16_t cart_x10;
  int16_t target_x100;
  int16_t pwm_actual;
};

struct Button {
  int pin;
  bool lastReading = HIGH;
  bool stableState = HIGH;
  unsigned long lastChange = 0;

  void begin() {
    pinMode(pin, INPUT_PULLUP);
  }

  bool pressed() {
    bool reading = digitalRead(pin);
    unsigned long now = millis();
    if (reading != lastReading) {
      lastChange = now;
      lastReading = reading;
    }
    if (now - lastChange >= 40) {
      if (reading != stableState) {
        stableState = reading;
        if (stableState == LOW) return true;
      }
    }
    return false;
  }
};
