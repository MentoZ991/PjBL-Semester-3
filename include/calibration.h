#pragma once
#include <Arduino.h>

void tampilPesanKalibrasi(const char* judul, const char* baris1, const char* baris2, int nilaiInt = -99999, float nilaiFloat = -99999.0f);
void tampilStatusAutoMeasure(const char* title, const char* tahap, const char* ket, float nilaiMm, long cnt);
void tampilSetupAutoMm();
void tampilEditBatasUjung();
void tampilEditTolAutoStart();
void tampilMenuKalibrasi();
void tampilMonitorKalibrasi();
void updateKalibrasi();
void jalankanAutoKalibrasiMmPerCount(float jarakFisikMm);
