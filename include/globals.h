#pragma once
#include <Arduino.h>
#include <Zumo32U4.h>
#include <Wire.h>
#include "display.h"
#include "Gyro.h"
#include "encoder.h"
#include "Proximity.h"
#include "movement.h"
#include "navigation.h"

extern Zumo32U4Encoders encoders;
extern Zumo32U4IMU imu;
extern Zumo32U4OLED oled;
extern Zumo32U4ButtonA buttonA;
extern Zumo32U4ButtonB buttonB;
extern Zumo32U4ButtonC buttonC;
extern Zumo32U4Motors motors;
extern Zumo32U4ProximitySensors proximitySensors;

// Additional gyro rate bias in raw sensor units, applied after startup calibration.
constexpr int16_t manualGyroBias = 0;

// Maximum motor speed in the units expected by setSpeeds.
constexpr int speed = 150;
// Wheel circumference used to convert encoder counts to millimetres. (given in mm, from polulu site diameter of 39 thus circumference = 39 * pi)
// corrected for precision by testing actual movement, original value was 122.5f
constexpr float wheelCirc = 116.04f;

// Program state and PID turning configuration.
constexpr float TURN_TOLERANCE = 1.0f;
constexpr float TURN_MIN_SPEED = 60.0f;
constexpr float TURN_MAX_SPEED = 150.0f;
// Signed adjustments added to turnToAnglePID() targets.
// Negative values reduce the left-turn angle.
constexpr float TURN_LEFT_TARGET_OFFSET = 0.5f;
// Negative values increase the right-turn angle magnitude.
constexpr float TURN_RIGHT_TARGET_OFFSET = -3.2f;

// Proportional gain: controls the correction based on the remaining angle.
// kp is the proportional gain constant.
// It determines how aggressively the robot will turn to correct its angle error.
// A higher value will result in faster corrections, but may cause overshooting or oscillations.
// A lower value will result in slower corrections, but may be more stable.
// hvis roboten ikke reagerer hurtigt nok → øg Kp
// hvis roboten reagerer for hurtigt og overroterer → sænk Kp
constexpr float TURN_KP = 4.5f;

// Derivative gain: reduces overshoot by reacting to the current turn rate.
// kd is the derivative gain constant.
// It determines how much the robot will react to the rate of change of the angle error.
// A higher value will result in more damping and smoother corrections, but may slow down the response.
// A lower value will result in less damping and faster corrections, but may cause overshooting
// hvis roboten reagerer for hurtigt og overroterer → øg Kd
constexpr float TURN_KD = 0.1f;