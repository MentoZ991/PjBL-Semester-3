#pragma once
#include <Arduino.h>

int readAngleADCFastTrimmed();
int readAngleADCPrecision();
bool fullAngleCalibrationReady();
bool hangAngleCalibrationReady();

float hitungTiltDariTegak(int raw);
float tiltKeSudutAbsolut(float tiltFromUpright);
float hitungSudutTerKalibrasi(int raw);

void bacaSensorKendali(float dt);
