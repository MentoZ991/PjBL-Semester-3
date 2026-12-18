#pragma once
#include <Arduino.h>

void printHelpKalibrasi();
void bacaPerintahSerial();
void kirimTelemetriWeb(uint32_t relMs);
void dumpLogBufferSerial();
