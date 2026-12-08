#include "NavSystem/Navigation.h"

#include "encoder.h"
#include "globals.h"
#include "gyro.h"
#include <Arduino.h>
#include <math.h>

// Private navigation settings and helper functions.
// These implementation details are kept inside this source file and are not part of the public API.
namespace
{
    // The robot is considered to have reached the target within this distance.
    constexpr float POSITION_TOLERANCE = 1.0f;

    // Minimum motor command needed to overcome motor friction while driving.
    constexpr int NAVIGATION_MIN_SPEED = 40;
    constexpr float DEGREES_TO_RADIANS = 0.0174532925f;

    // True while the navigation system is allowed to control the motors.
    bool active = false;

    // Indicates that the current target should be approached while reversing.
    bool reverseMovement = false;

    // Prevents the fixed-size movement log from repeatedly reporting that it is full.
    bool movementLogFullWarningShown = false;

    // Calculates the straight-line distance from the stored position to the stored target using the Pythagorean theorem.
    float distanceToTarget()
    {
        NavigationPoint target = navigationRepository.getTarget();
        NavigationPoint position =
            navigationRepository.getCurrentPosition();

        float x = target.x - position.x;
        float y = target.y - position.y;

        return sqrt(x * x + y * y);
    }

    // Calculates the turn needed to face the target, accounting for reverse commands.
    float turnToTarget()
    {
        float targetHeading =
            navigationRepository.getTargetOrientation();

        if (reverseMovement)
        {
            targetHeading += 180.0f;
        }

        float turn =
            targetHeading -
            navigationRepository.getCurrentOrientation();

        while (turn > 180.0f)
        {
            turn -= 360.0f;
        }

        while (turn < -180.0f)
        {
            turn += 360.0f;
        }

        return turn;
    }

    // Reads encoder movement in millimetres and records it in the repository's centimetre coordinate system.
    void recordMeasuredMovement()
    {
        float distanceMillimetres = getDistance();

        if (fabs(distanceMillimetres) > 0.0f)
        {
            float distanceCentimetres =
                distanceMillimetres / 10.0f;

            if (!navigationRepository.recordMovement(
                    distanceCentimetres,
                    0.0f))
            {
                // Keep dead-reckoned position current even after the bounded movement history is full.
                NavigationPoint position =
                    navigationRepository.getCurrentPosition();
                NavigationPoint target =
                    navigationRepository.getTarget();
                NavigationPoint origin =
                    navigationRepository.getOrigin();
                float orientation =
                    navigationRepository.getCurrentOrientation();
                float radians =
                    orientation * DEGREES_TO_RADIANS;

                position.x += distanceCentimetres * cos(radians);
                position.y += distanceCentimetres * sin(radians);
                navigationRepository.updateValues(
                    origin,
                    target,
                    position,
                    orientation);

                if (!movementLogFullWarningShown)
                {
                    Serial.println(F("Navigation movement log is full; position tracking continues without storing additional entries"));
                    movementLogFullWarningShown = true;
                }
            }

            resetEncoders();
        }
    }
}

void navigationStart(NavigationPoint target)
{
    // Store the destination and discard encoder counts from before this task.
    navigationRepository.setTarget(target);
    resetEncoders();
    reverseMovement = false;
    active = true;
}

// Establishes a local origin and heading so a relative steering plan can be
// represented as a sequence of persistent local-coordinate targets.
void navigationResetPlan()
{
    const NavigationPoint localOrigin = {0.0f, 0.0f};
    navigationRepository.updateValues(
        localOrigin,
        localOrigin,
        localOrigin,
        0.0f);
    navigationRepository.clearMovements();
    resetEncoders();
    active = false;
    reverseMovement = false;
    movementLogFullWarningShown = false;
}

// Converts the current relative drive command into an endpoint before movement
// starts, so obstacle detours do not change which point the route is pursuing.
void navigationStartPlanMovement(
    float distanceMillimetres,
    bool reverse)
{
    NavigationPoint position =
        navigationRepository.getCurrentPosition();
    float orientation =
        navigationRepository.getCurrentOrientation();
    float radians =
        orientation * DEGREES_TO_RADIANS;
    float signedDistanceCentimetres =
        distanceMillimetres / 10.0f;

    if (reverse)
    {
        signedDistanceCentimetres = -signedDistanceCentimetres;
    }

    NavigationPoint target =
    {
        position.x + signedDistanceCentimetres * cos(radians),
        position.y + signedDistanceCentimetres * sin(radians)
    };

    navigationRepository.setTarget(target);
    resetEncoders();
    reverseMovement = reverse;
    active = true;
}

// Applies measured relative rotation from a completed steering-plan turn to
// the local pose used to create subsequent command targets.
void navigationRecordTurn(float measuredTurnDegrees)
{
    float orientation =
        navigationRepository.getCurrentOrientation();
    navigationRepository.updateOrientation(
        orientation + measuredTurnDegrees);
}

// Saves the encoder movement made immediately before proximity handling takes
// control; navigationUpdate will then recalculate the route to the same target.
void navigationRecordObstacleProgress()
{
    if (active)
    {
        recordMeasuredMovement();
    }
}

void navigationUpdate()
{
    // Do nothing if navigation has not been started or has been stopped.
    if (!active)
    {
        return;
    }

    // Account for the previous drive interval before calculating the next
    // heading and remaining distance to the saved endpoint.
    recordMeasuredMovement();
    float remaining = distanceToTarget();
    if (remaining <= POSITION_TOLERANCE)
    {
        navigationStop();
        return;
    }

    float turn = turnToTarget();

    // The robot must face the target before driving. The existing PID controller performs the physical turn.
    if (fabs(turn) > TURN_TOLERANCE)
    {
        motors.setSpeeds(0, 0);

        float oldOrientation =
            navigationRepository.getCurrentOrientation();

        // turnToAnglePID uses a relative turn angle,
        //so the repository's previous orientation is used as the reference for the new heading.
        turnToAnglePID(static_cast<int>(turn));

        // Read the gyro's measured turn and update the repository instead of assuming that the requested turn was completed perfectly.
        float measuredTurn = getTurnAngleDegreesFloat();
        navigationRepository.updateOrientation(
            oldOrientation + measuredTurn);

        resetEncoders();
        return;
    }

    // Preserve the existing speed response after converting route coordinates from millimetres to centimetres.
    int motorCommand = static_cast<int>(remaining * 80.0f);
    motorCommand = constrain(
        motorCommand,
        NAVIGATION_MIN_SPEED,
        speed);

    // Equal signed motor speeds drive toward the target, including backward plan commands.
    int signedMotorCommand =
        reverseMovement ? -motorCommand : motorCommand;
    motors.setSpeeds(signedMotorCommand, signedMotorCommand);
}

void navigationStop()
{
    // Save movement made since the last update before stopping the motors.
    if (active)
    {
        recordMeasuredMovement();
    }

    motors.setSpeeds(0, 0);
    active = false;
    reverseMovement = false;
}

bool navigationIsActive()
{
    // Allows loop() or sensor code to check whether navigation is running.
    return active;
}

void navigateToTarget(NavigationPoint target)
{
    // This wrapper provides a simple blocking interface for callers that do not need to process sensors or other tasks during navigation.
    navigationStart(target);

    while (navigationIsActive())
    {
        // A short delay prevents the loop from running unnecessarily fast.
        navigationUpdate();
        delay(5);
    }
}