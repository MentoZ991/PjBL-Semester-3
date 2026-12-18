#pragma once
#include <Arduino.h>

int scalePwmTo10Bit(float pwm255);
float getPwmMin8Bit();
void setPwmPendulum10Bit();
void driveMotorRaw(int signedPwm);
void driveMotor10BitRaw(int signedPwm10Bit);
void tulisMotor(float signedCommand);
void hentikanMotor();
void remDaruratCart(bool hitUpperEnd);
void jalankanAutoCekMotor();
