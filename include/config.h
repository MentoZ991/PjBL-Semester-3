#pragma once
#include <Arduino.h>

#define OLED_SDA 21
#define OLED_SCL 22

#define LED_PIN         2
#define JITTER_TEST_PIN 32

#define BTN_OK   13
#define BTN_STOP 4
#define BTN_UP   27
#define BTN_DOWN 23

#define PENDULUM_ADC_PIN 34
#define ENCODER_A_PIN    25
#define ENCODER_B_PIN    26

#define BTS_RPWM_PIN 18
#define BTS_LPWM_PIN 19
#define BTS_REN_PIN  16
#define BTS_LEN_PIN  17

constexpr float SENSOR_ELECTRICAL_DEG = 345.0f;
constexpr float SOFT_BUMPER_ZONE_MM   = 10.0f;
constexpr float HARD_BUMPER_FLOOR_MM  = 4.0f;

constexpr int PWM_MAX         = 255;
constexpr int PEND_PWM_FREQ   = 20000;
constexpr int PEND_PWM_RES    = 10;
constexpr int PEND_PWM_HW_MAX = 1023;

constexpr float ARM_OMEGA_LIMIT_DEGS   = 45.0f;
constexpr unsigned long AUTO_HOLD_MS   = 350;
constexpr unsigned long FAULT_REARM_MS = 2200;
constexpr float FAULT_ANGLE_LIMIT_DEG  = 35.0f;

constexpr float CONTROL_DT          = 0.005f;
constexpr float INTEGRAL_LIMIT_POS  = 1.5f;
constexpr float INTEGRAL_LIMIT_ANG  = 40.0f;
constexpr float ANGLE_REF_LIMIT_DEG = 6.0f;

constexpr float ANGLE_LPF_ALPHA      = 0.35f;
constexpr float ANG_VEL_LPF_ALPHA    = 0.85f;
constexpr float POS_VEL_LPF_ALPHA    = 0.88f;
constexpr float DEADZONE_QUIET_FLOOR = 6.0f;
constexpr float DEADZONE_RAMP_KNEE   = 28.0f;
constexpr int   MAX_PWM_STEP_PER_TICK = 185;

constexpr int MAX_LOG_SAMPLES = 1000;
constexpr unsigned long PENDULUM_SAMPLE_INTERVAL_MS  = 5;
constexpr unsigned long PENDULUM_DISPLAY_INTERVAL_MS = 100;
