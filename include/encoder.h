#pragma once
#include <Arduino.h>

// Inisialisasi unit PCNT ESP32 untuk pembacaan quadrature encoder
bool encoderBeginPcnt();

// Pembacaan posisi encoder 32-bit secara thread-safe (auto-accumulate overflow)
long readEncoderSafe();

// Reset hitungan hardware PCNT dan basis software ke 0
void resetEncoderZero();
