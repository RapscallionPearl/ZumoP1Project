#include "globals.h"

// Stops both motors.
void stopMotors()
{
    motors.setSpeeds(0, 0);
}

namespace
{
    // This gain controls how strongly the motors correct an encoder distance error.
    // Increase it if the robot corrects too slowly. Decrease it if the robot turns too sharply while correcting its encoder distance error.
    constexpr float driveEncoderCorrectionGain = 0.2f;
    // filter small corrections to avoid oscillation
    constexpr float driveEncoderCorrectionDeadband = 0.01f;
    // the maximum correction applied to the motors based on encoder distance error
    constexpr int maximumDriveEncoderCorrection = 10;
    // the minimum speed ratio
    constexpr float moveMinimumSpeedRatio = 0.6f;
    // the distance over which the robot ramps up to full speed and ramps down to minimum speed
    constexpr float moveRampDistance = 100.0f;

    float obstacleRampDownStartDistance = 0.0f;
    float obstacleRampDownDistance = 0.0f;
    int obstacleRampDownStartingSpeed = 0;
    bool obstacleRampDownIsActive = false;

    int calculateRampedMoveSpeed(float totalDistance, float distanceTravelled)
    {
        float remainingDistance = totalDistance - distanceTravelled;
        float accelerationScale = 0.0f;

        if (totalDistance >= moveRampDistance)
        {
            accelerationScale = distanceTravelled / moveRampDistance;
            if (accelerationScale > 1.0f)
            {
                accelerationScale = 1.0f;
            }
        }

        float decelerationScale = 1.0f;
        if (totalDistance >= moveRampDistance && remainingDistance < moveRampDistance)
        {
            decelerationScale = remainingDistance / moveRampDistance;
        }

        float speedScale = accelerationScale;
        if (decelerationScale < accelerationScale)
        {
            speedScale = decelerationScale;
        }

        const int minimumSpeed = static_cast<int>(speed * moveMinimumSpeedRatio);
        return minimumSpeed + static_cast<int>((speed - minimumSpeed) * speedScale);
    }
}

// Balances wheel travel using encoder distance error only.
void driveWithEncoderCorrection(
    int baseSpeed,
    float encoderDistanceError)
{
    float encoderErrorOutsideDeadband = 0.0f;

    if (encoderDistanceError > driveEncoderCorrectionDeadband)
    {
        encoderErrorOutsideDeadband = encoderDistanceError - driveEncoderCorrectionDeadband;
    }
    else if (encoderDistanceError < -driveEncoderCorrectionDeadband)
    {
        encoderErrorOutsideDeadband = encoderDistanceError + driveEncoderCorrectionDeadband;
    }

    int encoderCorrection = static_cast<int>(encoderErrorOutsideDeadband * driveEncoderCorrectionGain);
    //limits the maximum correction based on the current speed to avoid over-correction at low speeds
    int maximumCorrectionForCurrentSpeed = abs(baseSpeed) / 20;

    if (maximumCorrectionForCurrentSpeed > maximumDriveEncoderCorrection)
    {
        maximumCorrectionForCurrentSpeed = maximumDriveEncoderCorrection;
    }

    encoderCorrection = constrain(encoderCorrection, -maximumCorrectionForCurrentSpeed, maximumCorrectionForCurrentSpeed);
    displayLinewithvalue("Enc corr", encoderCorrection);
    motors.setSpeeds(baseSpeed - encoderCorrection, baseSpeed + encoderCorrection);
}

// Applies encoder balancing without resetting the encoders or stopping at a target.
float driveWithEncoderCorrectionContinuous(int baseSpeed)
{
    float distL = 0.0f;
    float distR = 0.0f;

    getSeperatedDistancee(distL, distR);
    driveWithEncoderCorrection(baseSpeed, distL - distR);

    float distanceTravelled = getDistance();

    if (baseSpeed > 0)
    {
        displayLinewithvalue("Forward mm", fabs(distanceTravelled));
    }
    else if (baseSpeed < 0)
    {
        displayLinewithvalue("Reverse mm", fabs(distanceTravelled));
    }
    else
    {
        displayLinewithvalue("Stopped mm", fabs(distanceTravelled));
    }

    return distanceTravelled;
}

// Update the ramp against accumulated encoder counts for one whole route segment.
// The caller resets the encoders once before beginning the segment.
void updateForwardMovementWithEncoderCorrection(float totalDistance)
{
    if (totalDistance <= 0.0f)
    {
        stopMotors();
        return;
    }

    float distanceTravelledByLeftWheel = 0.0f;
    float distanceTravelledByRightWheel = 0.0f;
    getSeperatedDistancee(distanceTravelledByLeftWheel, distanceTravelledByRightWheel);
    // display2lines("L: " + String(distanceTravelledByLeftWheel, 0) + "mm", "R: " + String(distanceTravelledByRightWheel, 0) + "mm");

    if (distanceTravelledByLeftWheel >= totalDistance && distanceTravelledByRightWheel >= totalDistance)
    {
        stopMotors();
        return;
    }

    float distanceTravelled = distanceTravelledByLeftWheel;
    if (distanceTravelledByRightWheel < distanceTravelled)
    {
        distanceTravelled = distanceTravelledByRightWheel;
    }

    const int currentSpeed = calculateRampedMoveSpeed(totalDistance, distanceTravelled);
    driveWithEncoderCorrection(
        currentSpeed,
        distanceTravelledByLeftWheel - distanceTravelledByRightWheel);
}

// Begin braking from the current ramp speed over no more than the requested distance.
void beginForwardObstacleRampDown(float totalDistance, float rampDownDistance)
{
    obstacleRampDownIsActive = false;

    if (totalDistance <= 0.0f || rampDownDistance <= 0.0f)
    {
        stopMotors();
        return;
    }

    float distanceTravelledByLeftWheel = 0.0f;
    float distanceTravelledByRightWheel = 0.0f;
    getSeperatedDistancee(distanceTravelledByLeftWheel, distanceTravelledByRightWheel);

    float distanceTravelled = distanceTravelledByLeftWheel;
    if (distanceTravelledByRightWheel < distanceTravelled)
    {
        distanceTravelled = distanceTravelledByRightWheel;
    }

    const float distanceRemaining = totalDistance - distanceTravelled;
    if (distanceRemaining <= 0.0f)
    {
        stopMotors();
        return;
    }

    obstacleRampDownStartDistance = distanceTravelled;
    obstacleRampDownDistance = rampDownDistance;
    if (obstacleRampDownDistance > distanceRemaining)
    {
        obstacleRampDownDistance = distanceRemaining;
    }

    obstacleRampDownStartingSpeed =
        calculateRampedMoveSpeed(totalDistance, distanceTravelled);
    obstacleRampDownIsActive = true;
}

// Keep the wheels balanced while reducing speed to the configured minimum.
// Return true after the ramp-down distance is reached and the motors are stopped.
bool updateForwardObstacleRampDown()
{
    if (!obstacleRampDownIsActive)
    {
        return true;
    }

    float distanceTravelledByLeftWheel = 0.0f;
    float distanceTravelledByRightWheel = 0.0f;
    getSeperatedDistancee(distanceTravelledByLeftWheel, distanceTravelledByRightWheel);

    float distanceTravelled = distanceTravelledByLeftWheel;
    if (distanceTravelledByRightWheel < distanceTravelled)
    {
        distanceTravelled = distanceTravelledByRightWheel;
    }

    const float distanceTravelledDuringRampDown =
        distanceTravelled - obstacleRampDownStartDistance;
    if (distanceTravelledDuringRampDown >= obstacleRampDownDistance)
    {
        obstacleRampDownIsActive = false;
        stopMotors();
        return true;
    }

    const float remainingSpeedRatio =
        1.0f - (distanceTravelledDuringRampDown / obstacleRampDownDistance);
    const int minimumSpeed = static_cast<int>(speed * moveMinimumSpeedRatio);
    const int currentSpeed =
        minimumSpeed +
        static_cast<int>((obstacleRampDownStartingSpeed - minimumSpeed) * remainingSpeedRatio);

    driveWithEncoderCorrection(
        currentSpeed,
        distanceTravelledByLeftWheel - distanceTravelledByRightWheel);

    return false;
}

void moveDistanceWithEncoderCorrection(
    float distance,
    int movementDirection)
{
    resetEncoders();

    String directionLabel = "Forward";
    if (movementDirection < 0)
    {
        directionLabel = "Reverse";
    }

    String targetLine = directionLabel;

    if (distance <= 0.0f || movementDirection == 0)
    {
        displayclearprintToLED(directionLabel, "complete");
        stopMotors();
        return;
    }

    float distL = 0.0f;
    float distR = 0.0f;

    while (true)
    {
        getSeperatedDistancee(distL, distR);

        float leftDistanceTravelled = distL * movementDirection;
        float rightDistanceTravelled = distR * movementDirection;

        if (leftDistanceTravelled >= distance && rightDistanceTravelled >= distance)
        {
            break;
        }

        float distanceTravelled = leftDistanceTravelled;
        if (rightDistanceTravelled < leftDistanceTravelled)
        {
            distanceTravelled = rightDistanceTravelled;
        }

        const int currentSpeed = calculateRampedMoveSpeed(distance, distanceTravelled);

        driveWithEncoderCorrection(movementDirection * currentSpeed, distL - distR);
    }

    stopMotors();
    displayclearprintToLED(targetLine, "Completed");
}

void moveForward(float distance)
{
    moveDistanceWithEncoderCorrection(distance, 1);
}

void moveBackward(float distance)
{
    moveDistanceWithEncoderCorrection(distance, -1);
}

void turn(float angle)
{
    turnSensorReset();
    if (angle > 0)
    {
        while (getTurnAngleDegreesFloat() < angle)
        {
            motors.setSpeeds(-speed, speed);
        }
    }
    else
    {
        while (getTurnAngleDegreesFloat() > angle)
        {
            motors.setSpeeds(speed, -speed);
        }
    }
    stopMotors();
}

// Applies a fixed-speed turn command so callers can update the direction each loop.
void turnByDirection(TurnDirection direction, int speed)
{
    const int motorCommand = static_cast<int>(speed*moveMinimumSpeedRatio);

    switch (direction)
    {
    case TurnDirection::Right:
        motors.setSpeeds(motorCommand, -motorCommand);
        break;

    case TurnDirection::Left:
        motors.setSpeeds(-motorCommand, motorCommand);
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
    float adjustedTargetAngle = static_cast<float>(targetAngle);

    if (targetAngle > 0)
    {
        adjustedTargetAngle = adjustedTargetAngle + TURN_LEFT_TARGET_OFFSET;
    }
    else if (targetAngle < 0)
    {
        adjustedTargetAngle = adjustedTargetAngle + TURN_RIGHT_TARGET_OFFSET;
    }

    while (true)
    {
        // Read the current angle and turning rate from the gyro.
        float angle = getTurnAngleDegreesFloat();
        float rate = getTurnRateDPS();

        // Calculate the shortest signed angular distance to the target.
        float error = adjustedTargetAngle - angle;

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
        displayLinewithvalue("angle",fabs(error));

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
        motors.setSpeeds(-motorCmd, motorCmd);

        delay(2);
    }

    // Stop both motors after reaching the target angle.
    motors.setSpeeds(0, 0);
    displayclearprintToLED("Turned", String(getTurnAngleDegreesFloat()));
    displayclearprintToLED("continuing", "route");
}