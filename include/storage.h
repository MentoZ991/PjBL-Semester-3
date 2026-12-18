#pragma once
#include <Arduino.h>

void loadAllPreferences();
bool simpanIntTerverifikasi(const char* key, int val);
bool simpanFloatTerverifikasi(const char* key, float val);
bool simpanPIDKeFlash();
void simpanSatuParamPID(int idx);
