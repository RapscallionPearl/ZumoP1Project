#include "gyro.h"
#include "globals.h"
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "display.h"

// Internal gyro state.
//The angle is stored in a fixed-point format so that the accumulated value remains precise without using floating-point math.
static uint32_t turnAngle = 0;
static int16_t turnRate = 0;
static int16_t gyroOffset = 0;
static uint32_t gyroLastUpdate = 0;

// Starts the gyro, calibrates its stationary offset,
// and prepares the angle integration timer for the first measurement.
void turnSensorSetup()
{
    // Initialize the I2C bus and configure the IMU for rotational sensing.
    Wire.begin();

    imu.init();
    imu.enableDefault();
    imu.configureForTurnSensing();

    // Tell the user that calibration is in progress.
    oled.clear();
    oled.print(F("Gyro Cal"));

    ledYellow(1);

    delay(500);

    // Collect gyro samples while the robot is stationary so the average reading can be removed from future measurements.
    int32_t total = 0;

    for (uint16_t i = 0; i < 1024; i += 1)
    {
        // Wait until the IMU has produced a new gyro measurement.
        while (!imu.gyroDataReady())
        {
        }

        imu.readGyro();

        total += imu.g.z;

        // Show calibration progress on the display.
        if ((i % 128) == 0)
        {
            oled.gotoXY(0, 1);
            oled.print(i / 128);
        }
    }

    ledYellow(0);

    gyroOffset = total / 1024;

    // Tell the user that calibration finished successfully.
    oled.clear();
    oled.print(F("Gyro OK"));

    delay(500);

    // Start measuring the turn angle from zero.
    turnSensorReset();
}

// Clears the accumulated angle and starts a new elapsed-time interval.
void turnSensorReset()
{
    turnAngle = 0;
    gyroLastUpdate = micros();
}

// Recalculates the gyro bias after the robot has been operating.
// This compensates for slow bias changes caused by temperature and sensor drift.
// The robot must be stationary because every sample is assumed to contain no
// real rotation.
void turnSensorRecalibrate()
{
    constexpr uint16_t recalibrationSampleCount = 128;

    motors.setSpeeds(0, 0);
    delay(100);

    oled.clear();
    oled.print(F("Gyro Recal"));

    int32_t total = 0;

    for (uint16_t sampleIndex = 0;
         sampleIndex < recalibrationSampleCount;
         sampleIndex += 1)
    {
        while (!imu.gyroDataReady())
        {
        }

        imu.readGyro();
        total += imu.g.z;
    }

    gyroOffset =
        total / recalibrationSampleCount;

    // Begin the next measurement from zero with a fresh time reference.
    turnSensorReset();

    oled.clear();
    oled.print(F("Gyro Ready"));
    delay(200);
}

// Reads the latest gyro value and integrates the rotational rate over time to update the accumulated turn angle.
void turnSensorUpdate()
{
    // Wait for and read a fresh gyro measurement.
    while (!imu.gyroDataReady())
    {
    }

    imu.readGyro();

    // Remove the stationary sensor bias found during calibration.
    turnRate = imu.g.z - gyroOffset;

    // Measure the time since the previous update.
    uint32_t now = micros();
    uint32_t dt = now - gyroLastUpdate;

    gyroLastUpdate = now;

    // Multiply angular rate by elapsed time and convert the sensor units into the fixed-point representation used by turnAngle.
    int32_t d =
        static_cast<int32_t>(turnRate) *
        static_cast<int32_t>(dt);

    turnAngle +=
        static_cast<int64_t>(d) *
        14680064LL /
        17578125LL;
    
}

// Returns the current turn angle rounded/truncated to whole degrees.
uint32_t getTurnAngleInDegrees()
{
    turnSensorUpdate();

    return ((static_cast<uint32_t>(turnAngle) >> 16) * 360) >> 16;
}

// Returns the current turn angle as a floating-point value in degrees.
float getTurnAngleDegreesFloat()
{
    turnSensorUpdate();

    return (static_cast<float>(turnAngle) * 45.0f) /
           536870912.0f;
}

// Returns the current turning speed in degrees per second.
float getTurnRateDPS()
{
    turnSensorUpdate();

    return turnRate * 0.07f;
}

// Returns the measured gyro bias used for calibration correction.
int16_t getGyroOffset()
{
    return gyroOffset;
}

// Applies a fixed-speed turn command so callers can update the direction each loop.
void turnByDirection(TurnDirection direction, int speed)
{
    const int motorCommand = static_cast<int>(speed);

    switch (direction)
    {
    case TurnDirection::Right:
        motors.setSpeeds(-motorCommand, motorCommand);
        break;

    case TurnDirection::Left:
        motors.setSpeeds(motorCommand, -motorCommand);
        break;

    case TurnDirection::Stop:
    default:
        motors.setSpeeds(0, 0);
        break;
    }
}

// Turns the robot toward targetAngle using proportional and derivative feedback based on the angle error and current turning rate.
void turnToAnglePID(int targetAngle)
{
    // Begin this turn at zero degrees and load the configured control limits.
    turnSensorReset();
    float tolerence = TURN_TOLERANCE;
    float speed = TURN_MAX_SPEED;
    float minSpeed = TURN_MIN_SPEED;

    while (true)
    {
        // Read the current angle and turning rate from the gyro.
        float angle = getTurnAngleDegreesFloat();
        float rate = getTurnRateDPS();

        // Calculate the shortest signed angular distance to the target.
        float error = targetAngle - angle;

        // Normalize the error so the robot turns the shorter way around.
        while (error > 180)
        {
            error -= 360;
        }
        while (error < -180)
        {
            error += 360;
        }

        // The display only needs the magnitude: it shows how many degrees remain, while the signed error below controls turn direction.
        oledShowRemainingAngle(fabs(error));

        // Stop once the angle is close enough and the robot has nearly stopped rotating
        // to prevent an early stop while it is still overshooting.
        if (fabs(error) <= tolerence &&
           fabs(rate) < 1.0f)
        {
            break;
        }

        // Calculate the motor command from proportional angle correction and derivative damping based on the current turning rate.
        float output =
            (TURN_KP * error) -
            (TURN_KD * rate);

        int motorCmd = static_cast<int>(output);

        // Limit the command to the configured maximum turning speed.
        motorCmd = constrain(
            motorCmd,
            -static_cast<int>(speed),
             static_cast<int>(speed));

        // Ensure the motors receive enough power to overcome static friction.
        if (abs(motorCmd) < minSpeed)
        {
            if (motorCmd >= 0)
            {
                motorCmd = minSpeed;
            }
            else
            {
                motorCmd = -minSpeed;
            }
        }

        // Drive the motors in opposite directions to rotate in place.
        motors.setSpeeds(
            -motorCmd,
             motorCmd);

        delay(2);
    }

    // Stop both motors after reaching the target angle.
    motors.setSpeeds(0, 0);
}