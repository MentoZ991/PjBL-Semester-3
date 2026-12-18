#include "globals.h"

U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
Preferences pendulumPrefs;

float cartMmPerCount   = 1.0f;
float railLengthMm     = 250.0f;
float cartCenterMm     = 0.0f;
long  totalRailCounts  = 250;
float railSafeMarginMm = 20.0f;

int motorDirSign     = 1;
int posToAngleSign   = 1;
int cartPosMotorSign = 1;

Mode currentMode = BOOT;

const char* menuItems[] = { "PENDULUM", "PENGUJIAN", "TUNING PID", "KALIBRASI" };
const int totalMenu = 4;
int selectedMenu = 0;
int menuFirstVisible = 0;

const char* pidMenuItems[] = {
  "1.KP ANG (SUDUT)", "2.KI ANG (SUDUT)", "3.KD ANG (SUDUT)",
  "4.KP POS (CART)",  "5.KI POS (CART)",  "6.KD POS (CART)",
  "7.PWM MIN (MOTOR)","8.HASIL ANALISIS", "9.RESET DEFAULT"
};
const int totalPidMenu = 9;
int selectedPidMenu = 0;
int pidMenuFirstVisible = 0;
bool pidEditing = false;
bool pidFineStep = false;
bool pidAnalysisView = false;

const char* calMenuItems[] = {
  "1.ANG 180 TEGAK", "2.ANG 0 GANTUNG", "3.ANG 270 (+90)", "4.ANG 90 (-90)",
  "5.AUTO MM/CNT",   "6.CART DIST MANUAL", "7.AUTO CEK MOTOR", "8.BALIK ARAH MOTOR",
  "9.BATAS UJUNG (MM)", "10.TOL AUTOSTART", "11.MONITOR LIVE"
};
const int totalCalMenu = 11;
int selectedCalMenu = 0;
int calMenuFirstVisible = 0;
bool calMonitorView = false;
bool calAutoMmView = false;
bool calEditMarginView = false;
bool calEditTolView = false;
float autoMmTargetLength = 250.0f;

int cartCalStage = 0;
long cartCalibrationStartCount = 0;
long cartCalibrationEndCount = 0;
bool cartStartCaptured = false;
float cartCalDistanceMm = 250.0f;

int angleZeroADC = 2048;
int angleHangADC = 1024;
int anglePlus90ADC = 3100;
int angleMinus90ADC = 995;
bool angleZeroValid = false;
bool angleHangValid = false;
bool anglePlus90Valid = false;
bool angleMinus90Valid = false;
unsigned long lastCalDisplay = 0;

ActiveTestType activeTest = TEST_NONE;
int      testPwm10Bit      = 0;
uint32_t testIntervalMs    = 15;
uint32_t testLastToggleMs  = 0;
uint32_t testStartMs       = 0;
uint32_t testEndMs         = 0;
int      testSign          = 1;
int      testReversalCount = 0;
int      testMaxReversals  = 0;
bool     jitterPinState    = false;

const char* testMenuItems[] = {
  "1.STAT ADC/SUDUT", "2.TOG +-700 (20x)", "3.STEP +300/-300",
  "4.DEADBAND 2 ARAH", "5.DEMO LED STATE", "6.JITTER 200HZ PIN"
};
const int totalTestMenu = 6;
int selectedTestMenu = 0;
int testMenuFirstVisible = 0;

unsigned long bootStart = 0;
unsigned long bootUpdate = 0;
int bootDotCount = 0;

int uprightADC = 2048;
float uprightTrimDeg = 0.0f;
float angleDeg = 0.0f;
float tiltFromUprightDeg = 0.0f;
float angularVelocity = 0.0f;
float previousAngleDeg = 0.0f;
float previousTiltDeg = 0.0f;
unsigned long lastPendulumSample = 0;
unsigned long lastPendulumDisplay = 0;
bool pendulumCalibrated = false;

pcnt_unit_handle_t    g_pcntUnit = nullptr;
pcnt_channel_handle_t g_pcntChA  = nullptr;
pcnt_channel_handle_t g_pcntChB  = nullptr;
portMUX_TYPE          g_encMux   = portMUX_INITIALIZER_UNLOCKED;
long                  g_encBase  = 0;
bool                  g_pcntOk   = false;

long cartZeroCount = 0;
float cartPositionMm = 0.0f;
float cartVelocityMmS = 0.0f;
long previousCartCount = 0;

ControlState controlState = CTRL_IDLE;
float armAngleTolDeg = 8.0f;
bool autoRunEnabled = true;
bool limitTripped = false;
unsigned long uprightHoldStartMs = 0;
unsigned long faultRecoveryStartMs = 0;
unsigned long encoderStallStartMs = 0;
long encoderStallRefCount = 0;

unsigned long centerStartMs = 0;
unsigned long centerOkSinceMs = 0;
unsigned long centerStallSinceMs = 0;
long centerStallRefCount = 0;
float centerStartAbsMm = 0.0f;

float Kp_pos = 0.0075f, Ki_pos = 0.0020f, Kd_pos = 0.0100f;
float Kp_ang = 38.0f,   Ki_ang = 0.00f,   Kd_ang = 4.20f;
float pwmMinMove = 200.0f;

float posIntegral = 0.0f, angIntegral = 0.0f;
float previousPosError = 0.0f, previousAngError = 0.0f;
float angleReferenceDeg = 0.0f;
float pidTermP = 0.0f, pidTermI = 0.0f, pidTermD = 0.0f;
float controlOutput = 0.0f;
int lastAppliedPwm = 0;
int lastAppliedPwm10Bit = 0;
float lastAppliedPwmFloat = 0.0f;

bool serialPlotterEnabled = false;
bool webTelemetryEnabled = false;
unsigned long lastWebTelemetryMs = 0;

esp_timer_handle_t controlTimer = nullptr;
portMUX_TYPE g_tickMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t controlTicksPending = 0;
volatile bool timerStarted = false;
int64_t lastControlUs = 0;
int64_t lastDepControlUs = 0;
String serialRxBuf = "";
uint32_t csvDivider = 0;

SemaphoreHandle_t g_oledMutex = nullptr;
portMUX_TYPE g_oledSnapMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool g_oledRunTaskActive = false;
TaskHandle_t g_oledTaskHandle = nullptr;
OledRunSnapshot g_oledSnap = { 180.0f, 0.0f, 0.0f, 0, 38.0f, 0.0f, 4.2f };

uint32_t runSampleCount = 0;
double sumSqAngle = 0.0;
double sumSqCartErr = 0.0;
uint64_t sumAbsPwm = 0;
uint32_t zeroCrossings = 0;
uint32_t pwmReversals = 0;
int lastSignAngle = 0;
int lastSignPwm = 0;

float lastRunDurationS = 0.0f;
float lastRmsAngleDeg = 0.0f;
float lastRmsCartMm = 0.0f;
float lastOscFreqHz = 0.0f;
float lastChatterHz = 0.0f;
int lastStabilityScore = 0;
char lastLastReason[24] = "BELUM ADA DATA";

LogSample logBuffer[MAX_LOG_SAMPLES];
int logCount = 0;
uint32_t sessionCounter = 0;
unsigned long sessionStartMs = 0;
float maxAbsAngleSession = 0.0f;
float maxCartDevFromCenter = 0.0f;

Button btnOK   = {BTN_OK};
Button btnSTOP = {BTN_STOP};
Button btnUP   = {BTN_UP};
Button btnDOWN = {BTN_DOWN};
