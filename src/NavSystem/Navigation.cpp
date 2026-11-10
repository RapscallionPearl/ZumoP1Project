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

    // True while the navigation system is allowed to control the motors.
    bool active = false;

    // Calculates the straight-line distance from the stored position to the
    // stored target using the Pythagorean theorem.
    float distanceToTarget()
    {
        NavigationPoint target = navigationRepository.getTarget();
        NavigationPoint position =
            navigationRepository.getCurrentPosition();

        float x = target.x - position.x;
        float y = target.y - position.y;

        return sqrt(x * x + y * y);
    }

    // Reads the encoder distance since the previous reset and sends the
    // measured forward movement to the repository. The repository applies the
    // current orientation and updates the world-coordinate position.
    void recordMeasuredMovement()
    {
        float distance = getDistance();

        if(fabs(distance) > 0.0f)
        {
            navigationRepository.recordMovement(distance, 0.0f);
            resetEncoders();
        }
    }
}

void navigationStart(NavigationPoint target)
{
    // Store the destination and discard encoder counts from before this task.
    navigationRepository.setTarget(target);
    resetEncoders();
    active = true;
}

void navigationUpdate()
{
    // Do nothing if navigation has not been started or has been stopped.
    if(!active)
    {
        return;
    }
    float turn = navigationRepository.getTurnToTarget();

    // The robot must face the target before driving. The existing PID
    // controller performs the physical turn.
    if(fabs(turn) > TURN_TOLERANCE)
    {
        motors.setSpeeds(0, 0);

        float oldOrientation =
            navigationRepository.getCurrentOrientation();

        // turnToAnglePID uses a relative turn angle, so the repository's
        // previous orientation is used as the reference for the new heading.
        turnToAnglePID((int)turn);

        // Read the gyro's measured turn and update the repository instead of
        // assuming that the requested turn was completed perfectly.
        float measuredTurn = getTurnAngleDegreesFloat();
        navigationRepository.updateOrientation(
            oldOrientation + measuredTurn);

        resetEncoders();
        return;
    }

    // Once the robot is facing the target, check whether it has arrived.
    float remaining = distanceToTarget();
    if(remaining <= POSITION_TOLERANCE)
    {
        navigationStop();
        return;
    }

    // Save movement from the previous update before issuing the next motor
    // command. The repository converts it into world coordinates.
    recordMeasuredMovement();

    // Slow down as the robot approaches the target, while maintaining enough
    // speed to keep the motors moving.
    int motorCommand = (int)(remaining * 8.0f);
    motorCommand = constrain(
        motorCommand,
        NAVIGATION_MIN_SPEED,
        speed);

    // Equal motor speeds drive the robot forward in a straight line.
    motors.setSpeeds(motorCommand, motorCommand);
}

void navigationStop()
{
    // Save movement made since the last update before stopping the motors.
    if(active)
    {
        recordMeasuredMovement();
    }

    motors.setSpeeds(0, 0);
    active = false;
}

bool navigationIsActive()
{
    // Allows loop() or sensor code to check whether navigation is running.
    return active;
}

void navigateToTarget(NavigationPoint target)
{
    // This wrapper provides a simple blocking interface for callers that do
    // not need to process sensors or other tasks during navigation.
    navigationStart(target);

    while(navigationIsActive())
    {
        // A short delay prevents the loop from running unnecessarily fast.
        navigationUpdate();
        delay(5);
    }
}