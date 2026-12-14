#include "globals.h"

// settin up the navigation system.
// a function for storing planned rute.
// a function for storing current maneuver.
// a function for starting obstacle avoidance.
// a function for returning to the planned rute and orientation after obstacle avoidance.


#include <avr/pgmspace.h>
#include <math.h>

namespace
{

    struct RouteStep
    {
        int16_t turnDegrees;
        uint16_t distanceMillimetres;
    };

    struct RouteRejoinPlan
    {
        bool isValid;
        uint16_t distanceToTargetMillimetres;
        int16_t turnToTargetDegrees;
        int16_t turnToPlannedHeadingDegrees;
    };

    // Keep the route in program memory so it does not occupy SRAM.
    // Each entry is a relative turn in degrees followed by forward distance in millimetres.
    // Replace this short test route with the route the robot should follow.
    // minus angles is right and positive is left
    const RouteStep plannedRoute[] PROGMEM =
    {
        {0, 1000},
        {-90, 1000},
        {-90, 1000},
        {-90, 1000},
        {-90, 0},
    };

    constexpr uint8_t plannedRouteStepCount = sizeof(plannedRoute) / sizeof(plannedRoute[0]);
    // ReadFilteredProximity returns a value from 0 to 100.
    constexpr uint8_t obstacleDetectionThreshold = 95;
    constexpr uint16_t deviationDistanceMillimetres = 300;
    constexpr uint8_t requiredFrontClearReadings = 3;
    constexpr float frontClearSafetyMarginDegrees = 30.0f;
    constexpr float maximumAvoidanceTurnDegrees = 180.0f + frontClearSafetyMarginDegrees;
    constexpr float radiansToDegrees = 57.2957795f;
    uint8_t currentRouteStepIndex = 0;
    uint16_t remainingDistanceMillimetres = 0;
    uint16_t activeMovementDistanceMillimetres = 0;
    int16_t pendingPlannedHeadingCorrectionDegrees = 0;
    bool currentManeuverInitialized = false;
    bool obstacleAvoidanceIsActive = false;
    bool wasitactive = false;
    constexpr uint16_t obstacleRampDownDistanceMillimetres = 100;

    float normalizeTurnDegrees(float turnDegrees)
    {
        while (turnDegrees > 180.0f)
        {
            turnDegrees -= 360.0f;
        }

        while (turnDegrees < -180.0f)
        {
            turnDegrees += 360.0f;
        }

        return turnDegrees;
    }

    int16_t roundTurnDegrees(float turnDegrees)
    {
        return static_cast<int16_t>(roundf(turnDegrees));
    }

    RouteRejoinPlan deviationFromRoute(
        float turnAngleDegrees,
        TurnDirection selectedTurnDirection)
    {
        RouteRejoinPlan rejoinPlan = {};

        if (selectedTurnDirection != TurnDirection::Left &&
            selectedTurnDirection != TurnDirection::Right)
        {
            stopMotors();
            return rejoinPlan;
        }

        // Preserve the distance to the interrupted route target before resetting the encoders for the side movement.
        const float originalDistanceToTargetMillimetres = static_cast<float>(remainingDistanceMillimetres);

        // Measure the fixed forward deviation from the point where the turn ends.
        resetEncoders();

        while (getDistance() < deviationDistanceMillimetres)
        {
            updateForwardMovementWithEncoderCorrection(
                static_cast<float>(deviationDistanceMillimetres));
            delay(5);
        }

        // Stop and measure the final deviation before calculating the route rejoin geometry.
        stopMotors();
        const float sideMovementDistanceMillimetres = getDistance();

        // Convert the measured turn into radians for the local-coordinate displacement calculation.
        const float turnAngleRadians = turnAngleDegrees / radiansToDegrees;

        // Express the side movement in the IMU frame, where positive X is forward and positive Y is left.
        // The positive turn angle is also left, so forward travel has cosine on X and sine on Y.
        const float sideMovementForwardOffsetX = sideMovementDistanceMillimetres * cosf(turnAngleRadians);
        const float sideMovementLeftOffsetY = sideMovementDistanceMillimetres * sinf(turnAngleRadians);

        // The interrupted target is ahead on the original route, so subtract the measured detour offsets from it.
        const float targetOffsetX = originalDistanceToTargetMillimetres - sideMovementForwardOffsetX;
        const float targetOffsetY = -sideMovementLeftOffsetY;

        // Calculate the straight-line distance from the robot's current position to the interrupted route target.
        const float calculatedDistanceToTargetMillimetres =
            sqrtf((targetOffsetX * targetOffsetX) + (targetOffsetY * targetOffsetY));

        // Reject a result that cannot fit in the route distance type instead of allowing an integer overflow.
        if (calculatedDistanceToTargetMillimetres > 65535.0f)
        {
            display2lines("Route", "Distance too large");
            return rejoinPlan;
        }

        // Calculate the target bearing relative to the original route heading.
        const float targetBearingDegrees = atan2f(targetOffsetY, targetOffsetX) * radiansToDegrees;

        // Calculate the relative turn from the robot's current detour heading toward the route target.
        const float turnToTargetDegrees = normalizeTurnDegrees(targetBearingDegrees - turnAngleDegrees);

        // Calculate the correction that restores the original route heading after the target is reached.
        const float turnToPlannedHeadingDegrees = normalizeTurnDegrees(-targetBearingDegrees);

        // Store the calculated rejoin plan using the integer units used by the existing route and turn functions.
        rejoinPlan.isValid = true;
        // Round the calculated distance to the nearest millimetre and store it as an unsigned integer. to minimize loss of precision.
        rejoinPlan.distanceToTargetMillimetres = static_cast<uint16_t>(roundf(calculatedDistanceToTargetMillimetres));
        rejoinPlan.turnToTargetDegrees = roundTurnDegrees(turnToTargetDegrees);
        rejoinPlan.turnToPlannedHeadingDegrees = roundTurnDegrees(turnToPlannedHeadingDegrees);

        // Turn toward the route target before the saved remaining distance is resumed.
        if (rejoinPlan.turnToTargetDegrees != 0)
        {
            turnToAnglePID(rejoinPlan.turnToTargetDegrees);
        }

        return rejoinPlan;
    }

    RouteStep readPlannedRouteStep(uint8_t routeStepIndex)
    {
        RouteStep routeStep = {};
        routeStep.turnDegrees = static_cast<int16_t>(pgm_read_word(&plannedRoute[routeStepIndex].turnDegrees));
        routeStep.distanceMillimetres = pgm_read_word(&plannedRoute[routeStepIndex].distanceMillimetres);
        return routeStep;
    }

    bool wasObstacleAvoidanceActive()
    {
        return wasitactive;
    }

    bool isAnObstacleAhead()
    {
        const ProximityState proximity = ReadFilteredProximity();
        return proximity.Front >= obstacleDetectionThreshold;
    }

    void completeCurrentRouteStep()
    {
        stopMotors();
        currentRouteStepIndex++;
        currentManeuverInitialized = false;
        remainingDistanceMillimetres = 0;
        activeMovementDistanceMillimetres = 0;
    }
}

// Update the remaining distance from the encoders accumulated for the current route step.
// runPlannedRute calls this after every short motor-control interval.
void CurrentManeuver()
{
    if (!currentManeuverInitialized)
    {
        return;
    }

    if (activeMovementDistanceMillimetres == 0)
    {
        return;
    }

    float leftDistanceMillimetres = 0.0f;
    float rightDistanceMillimetres = 0.0f;
    getSeperatedDistancee(leftDistanceMillimetres, rightDistanceMillimetres);

    float measuredDistanceMillimetres = leftDistanceMillimetres;
    if (rightDistanceMillimetres < measuredDistanceMillimetres)
    {
        measuredDistanceMillimetres = rightDistanceMillimetres;
    }

    if (measuredDistanceMillimetres >= activeMovementDistanceMillimetres)
    {
        remainingDistanceMillimetres = 0;
    }
    else
    {
        const uint16_t completedDistanceMillimetres = static_cast<uint16_t>(measuredDistanceMillimetres);
        remainingDistanceMillimetres = activeMovementDistanceMillimetres - completedDistanceMillimetres;
    }
}

// Ramp down over 100 mm, then stop without losing the remaining route distance.
void StartObstacleAvoidance()
{
    obstacleAvoidanceIsActive = true;
    wasitactive = true;
    CurrentManeuver();

    if (currentManeuverInitialized && remainingDistanceMillimetres > 0)
    {
        display2lines("Obstacle", "detected");
        uint16_t rampDownDistanceMillimetres = obstacleRampDownDistanceMillimetres;
        if (remainingDistanceMillimetres < rampDownDistanceMillimetres)
        {
            rampDownDistanceMillimetres = remainingDistanceMillimetres;
        }

        beginForwardObstacleRampDown(
            static_cast<float>(activeMovementDistanceMillimetres),
            static_cast<float>(rampDownDistanceMillimetres));

        while (!updateForwardObstacleRampDown())
        {
            CurrentManeuver();
            delay(5);
        }

        CurrentManeuver();
    }

    stopMotors();
    displayclearprintToLED("Obstacle", "Avoidance");

}

// Call after the obstacle avoidance maneuver has returned the robot to its planned route.
void ReturnToPlannedRute()
{
    if (!obstacleAvoidanceIsActive)
    {
        return;
    }

    if (currentManeuverInitialized && remainingDistanceMillimetres > 0)
    {
        activeMovementDistanceMillimetres = remainingDistanceMillimetres;
        resetEncoders();
    }

    obstacleAvoidanceIsActive = false;
    displayclearprintToLED("Route", "Resuming");

}

// Run each route instruction as a relative turn followed by frequent encoder and sensor updates.
void runPlannedRute()
{
    if (wasObstacleAvoidanceActive())
    {
        AvoidanceManeuver();
    }

    while (currentRouteStepIndex < plannedRouteStepCount)
    {
        const RouteStep routeStep = readPlannedRouteStep(currentRouteStepIndex);

        if (!currentManeuverInitialized)
        {
            if (routeStep.turnDegrees != 0)
            {
                turnToAnglePID(routeStep.turnDegrees);
            }

            remainingDistanceMillimetres = routeStep.distanceMillimetres;
            activeMovementDistanceMillimetres = routeStep.distanceMillimetres;
            resetEncoders();
            currentManeuverInitialized = true;
        }

        while (remainingDistanceMillimetres > 0)
        {
            if (isAnObstacleAhead())
            {
                StartObstacleAvoidance();
                AvoidanceManeuver();
                if (wasObstacleAvoidanceActive())
                {
                    return;
                }
            }

            updateForwardMovementWithEncoderCorrection(
                static_cast<float>(activeMovementDistanceMillimetres));
            CurrentManeuver();
            delay(5);
        }

        // Restore the planned heading at the target after reaching it from the detour.
        if (pendingPlannedHeadingCorrectionDegrees != 0)
        {
            turnToAnglePID(pendingPlannedHeadingCorrectionDegrees);
            pendingPlannedHeadingCorrectionDegrees = 0;
        }

        completeCurrentRouteStep();
    }

    displayclearprintToLED("Route", "Completed");

    // A later call starts the route from its first instruction again.
    currentRouteStepIndex = 0;
    currentManeuverInitialized = false;
    remainingDistanceMillimetres = 0;
    activeMovementDistanceMillimetres = 0;
}

void AvoidanceManeuver()
    // Implement the obstacle avoidance maneuver here.
    // This function should control the robot to avoid the detected obstacle
    // and return to the planned route after the maneuver is complete.
{
    if (!wasitactive)
    {
        return;
    }

    float turnAngle = getTurnAngleDegreesFloat();

    while (wasitactive)
    {
        const ProximityState initialProximity = ReadFilteredProximity();
        const bool frontIsBlocked = initialProximity.Front >= obstacleDetectionThreshold;

        turnSensorReset();
        if (!frontIsBlocked)
        {
            stopMotors();
            wasitactive = false;
            break;
        }

        // Turn toward the side with the lower front-left/front-right proximity reading.
        TurnDirection selectedTurnDirection;
        if (initialProximity.FrontLeft < initialProximity.FrontRight)
        {
            selectedTurnDirection = TurnDirection::Left;
        }
        else
        {
            selectedTurnDirection = TurnDirection::Right;
        }

        bool frontPathConfirmedClear = false;
        float turnAngleWhenFrontPathWasConfirmedClear = 0.0f;
        uint8_t consecutiveFrontClearReadings = 0;

        while (true)
        {
            const ProximityState turningProximity = ReadFilteredProximity();
            turnAngle = getTurnAngleDegreesFloat();
            const float directedTurnAngle =
                selectedTurnDirection == TurnDirection::Left ? turnAngle : -turnAngle;

            if (frontPathConfirmedClear &&
                directedTurnAngle - turnAngleWhenFrontPathWasConfirmedClear >=
                    frontClearSafetyMarginDegrees)
            {
                stopMotors();
                break;
            }

            if (directedTurnAngle >= maximumAvoidanceTurnDegrees)
            {
                stopMotors();
                displayclearprintToLED("surrounded", "help");
                while (true)
                {
                    stopMotors();
                    delay(100);
                }
            }

            if (turningProximity.Front < obstacleDetectionThreshold)
            {
                if (consecutiveFrontClearReadings < requiredFrontClearReadings)
                {
                    consecutiveFrontClearReadings++;
                }
                if (consecutiveFrontClearReadings >= requiredFrontClearReadings &&
                    !frontPathConfirmedClear)
                {
                    frontPathConfirmedClear = true;
                    turnAngleWhenFrontPathWasConfirmedClear = directedTurnAngle;
                }
            }
            else
            {
                consecutiveFrontClearReadings = 0;
            }

            turnByDirection(selectedTurnDirection, speed);
            if (selectedTurnDirection == TurnDirection::Right)
            {
                displayLinewithvalue("Right", turnAngle);
            }
            else if (selectedTurnDirection == TurnDirection::Left)
            {
                displayLinewithvalue("Left", turnAngle);
            }
            delay(5);
        }

        // Start the route rejoin only after the front path is confirmed clear.
        if (frontPathConfirmedClear)
        {
            turnAngle = getTurnAngleDegreesFloat();
            displayclearprintToLED("Turned", String(turnAngle));

            const RouteRejoinPlan rejoinPlan =
                deviationFromRoute(
                    turnAngle,
                    selectedTurnDirection);
            if (!rejoinPlan.isValid)
            {
                stopMotors();
                display2lines("Route", "Rejoin failed");
                return;
            }

            // Replace the interrupted distance with the newly calculated distance to the same route target.
            remainingDistanceMillimetres = rejoinPlan.distanceToTargetMillimetres;
            activeMovementDistanceMillimetres = rejoinPlan.distanceToTargetMillimetres;

            // Save the planned-heading correction to run after the robot reaches the route target.
            pendingPlannedHeadingCorrectionDegrees =
                rejoinPlan.turnToPlannedHeadingDegrees;

            wasitactive = false;
            break;
        }
    }

    displayclearprintToLED("Obstacle", "Cleared");
    displayclearprintToLED("Turned", String(turnAngle));
    displayclearprintToLED("Returning", "to Route");

    ReturnToPlannedRute();

}