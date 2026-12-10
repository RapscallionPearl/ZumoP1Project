#pragma once
#include "globals.h"
#include <Arduino.h>

// Initializes and calibrates the gyro sensor.
void turnSensorSetup();

// Resets the accumulated turn angle.
void turnSensorReset();

// Recalibrates the stationary gyro bias and resets the accumulated angle.
// The robot must remain completely still while this function runs.
void turnSensorRecalibrate();

// Reads a new gyro sample and updates the accumulated angle.
void turnSensorUpdate();

// Returns the current turn angle as whole degrees.
uint32_t getTurnAngleInDegrees();

// Returns the current turn angle as a floating-point degree value.
float getTurnAngleDegreesFloat();

// Returns the current turn rate in degrees per second.
float getTurnRateDPS();

// Returns the measured gyro offset.
int16_t getGyroOffset();

// Turn in the requested direction; call again with updated input to change or stop.
enum class TurnDirection
{
    Left = -1,
    Stop = 0,
    Right = 1
};

void turnByDirection(TurnDirection direction, int speed);

// Turns the robot to a target angle using PID control.
void turnToAnglePID(int targetAngle);
