#pragma once

void gyroSetup();
void turnSensorReset();
float getTurnAngleDegreesFloat();
float getTurnRateDPS();
int16_t getGyroOffset();
uint32_t getTurnAngleInDegrees();
void turnSensorUpdate();