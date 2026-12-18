#pragma once
#include <Arduino.h>

void initOled();
void oledRunTask(void* param);
void updateStatusLed();

void tampilBoot();
void updateBoot();
void tampilMenu();

void tampilMenuPID();
void tampilHasilAnalisis();
void updateMenuPID();
void tampilPesanPID(const char* judul, const char* baris1, const char* baris2);

void tampilPendulum();
