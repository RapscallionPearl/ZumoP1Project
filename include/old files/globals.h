#pragma once

#include <Arduino.h>
#include <Zumo32U4.h>

// Shared hardware objects, defined once in main.cpp.
extern Zumo32U4Encoders encoders;
extern Zumo32U4IMU imu;
extern Zumo32U4OLED oled;
extern Zumo32U4Buzzer buzzer;
extern Zumo32U4ButtonA buttonA;
extern Zumo32U4ButtonB buttonB;
extern Zumo32U4Motors motors;
extern Zumo32U4ButtonC buttonC;

extern int movementCommand;
extern int movementParameter;

// Menu thresholds and maximum selectable movement values.
extern const int countJump;
extern const int maxDist;
extern const int maxAngle;

// Maximum motor speed in the units expected by setSpeeds.
constexpr int speed = 150;
// Wheel circumference used to convert encoder counts to millimetres.
constexpr float wheelCirc = 13.0f;

// Program state and PID turning configuration.
extern int stage;
extern int chosenCommand;
constexpr float TURN_TOLERANCE = 1.5f;
constexpr float TURN_MIN_SPEED = 70.0f;
constexpr float TURN_MAX_SPEED = 150.0f;
constexpr int targetAngle = 0;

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
