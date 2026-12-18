#pragma once
#include <Arduino.h>
#include <U8g2lib.h>
#include <Preferences.h>
#include "esp_timer.h"
#include "driver/pulse_cnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "types.h"
#include "config.h"

extern U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2;
extern Preferences pendulumPrefs;

extern float cartMmPerCount;
extern float railLengthMm;
extern float cartCenterMm;
extern long  totalRailCounts;
extern float railSafeMarginMm;

extern int motorDirSign;
extern int posToAngleSign;
extern int cartPosMotorSign;

extern Mode currentMode;

extern const char* menuItems[];
extern const int totalMenu;
extern int selectedMenu;
extern int menuFirstVisible;

extern const char* pidMenuItems[];
extern const int totalPidMenu;
extern int selectedPidMenu;
extern int pidMenuFirstVisible;
extern bool pidEditing;
extern bool pidFineStep;
extern bool pidAnalysisView;

extern const char* calMenuItems[];
extern const int totalCalMenu;
extern int selectedCalMenu;
extern int calMenuFirstVisible;
extern bool calMonitorView;
extern bool calAutoMmView;
extern bool calEditMarginView;
extern bool calEditTolView;
extern float autoMmTargetLength;

extern int cartCalStage;
extern long cartCalibrationStartCount;
extern long cartCalibrationEndCount;
extern bool cartStartCaptured;
extern float cartCalDistanceMm;

extern int angleZeroADC;
extern int angleHangADC;
extern int anglePlus90ADC;
extern int angleMinus90ADC;
extern bool angleZeroValid;
extern bool angleHangValid;
extern bool anglePlus90Valid;
extern bool angleMinus90Valid;
extern unsigned long lastCalDisplay;

extern ActiveTestType activeTest;
extern int      testPwm10Bit;
extern uint32_t testIntervalMs;
extern uint32_t testLastToggleMs;
extern uint32_t testStartMs;
extern uint32_t testEndMs;
extern int      testSign;
extern int      testReversalCount;
extern int      testMaxReversals;
extern bool     jitterPinState;

extern const char* testMenuItems[];
extern const int totalTestMenu;
extern int selectedTestMenu;
extern int testMenuFirstVisible;

extern unsigned long bootStart;
extern unsigned long bootUpdate;
extern int bootDotCount;

extern int uprightADC;
extern float uprightTrimDeg;
extern float angleDeg;
extern float tiltFromUprightDeg;
extern float angularVelocity;
extern float previousAngleDeg;
extern float previousTiltDeg;
extern unsigned long lastPendulumSample;
extern unsigned long lastPendulumDisplay;
extern bool pendulumCalibrated;

extern pcnt_unit_handle_t    g_pcntUnit;
extern pcnt_channel_handle_t g_pcntChA;
extern pcnt_channel_handle_t g_pcntChB;
extern portMUX_TYPE          g_encMux;
extern long                  g_encBase;
extern bool                  g_pcntOk;

extern long cartZeroCount;
extern float cartPositionMm;
extern float cartVelocityMmS;
extern long previousCartCount;

extern ControlState controlState;
extern float armAngleTolDeg;
extern bool autoRunEnabled;
extern bool limitTripped;
extern unsigned long uprightHoldStartMs;
extern unsigned long faultRecoveryStartMs;
extern unsigned long encoderStallStartMs;
extern long encoderStallRefCount;

extern unsigned long centerStartMs;
extern unsigned long centerOkSinceMs;
extern unsigned long centerStallSinceMs;
extern long centerStallRefCount;
extern float centerStartAbsMm;

extern float Kp_pos, Ki_pos, Kd_pos;
extern float Kp_ang, Ki_ang, Kd_ang;
extern float pwmMinMove;

extern float posIntegral, angIntegral;
extern float previousPosError, previousAngError;
extern float angleReferenceDeg;
extern float pidTermP, pidTermI, pidTermD;
extern float controlOutput;
extern int lastAppliedPwm;
extern int lastAppliedPwm10Bit;
extern float lastAppliedPwmFloat;

extern bool serialPlotterEnabled;
extern bool webTelemetryEnabled;
extern unsigned long lastWebTelemetryMs;

extern esp_timer_handle_t controlTimer;
extern portMUX_TYPE g_tickMux;
extern volatile uint32_t controlTicksPending;
extern volatile bool timerStarted;
extern int64_t lastControlUs;
extern int64_t lastDepControlUs;
extern String serialRxBuf;
extern uint32_t csvDivider;

extern SemaphoreHandle_t g_oledMutex;
extern portMUX_TYPE g_oledSnapMux;
extern volatile bool g_oledRunTaskActive;
extern TaskHandle_t g_oledTaskHandle;
extern OledRunSnapshot g_oledSnap;

extern uint32_t runSampleCount;
extern double sumSqAngle;
extern double sumSqCartErr;
extern uint64_t sumAbsPwm;
extern uint32_t zeroCrossings;
extern uint32_t pwmReversals;
extern int lastSignAngle;
extern int lastSignPwm;

extern float lastRunDurationS;
extern float lastRmsAngleDeg;
extern float lastRmsCartMm;
extern float lastOscFreqHz;
extern float lastChatterHz;
extern int lastStabilityScore;
extern char lastLastReason[24];

extern LogSample logBuffer[MAX_LOG_SAMPLES];
extern int logCount;
extern uint32_t sessionCounter;
extern unsigned long sessionStartMs;
extern float maxAbsAngleSession;
extern float maxCartDevFromCenter;

extern Button btnOK;
extern Button btnSTOP;
extern Button btnUP;
extern Button btnDOWN;
