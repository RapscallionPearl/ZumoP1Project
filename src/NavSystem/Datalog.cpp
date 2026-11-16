#include "NavSystem/Datalog.h"
#include <math.h>

NavigationRepository navigationRepository;

static constexpr float RAD_TO_DEGREES = 57.2957795f;

static float normalizeAngle(float angle)
{
    while (angle > 180.0f)
    {
        angle -= 360.0f;
    }

    while (angle < -180.0f)
    {
        angle += 360.0f;
    }

    return angle;
}

// Updates the current navigation state and the planned destination.
void NavigationRepository::updateValues(
    NavigationPoint newOrigin,
    NavigationPoint newTarget,
    NavigationPoint newCurrentPosition,
    float newCurrentOrientation)
{
    origin = newOrigin;
    target = newTarget;
    currentPosition = newCurrentPosition;
    currentOrientation = newCurrentOrientation;
}

void NavigationRepository::setTarget(NavigationPoint newTarget)
{
    target = newTarget;
}

void NavigationRepository::updateOrientation(float orientation)
{
    currentOrientation = normalizeAngle(orientation);
}

// Converts measured robot-relative movement into world coordinates, stores the converted vector,
// and updates the expected current position.
bool NavigationRepository::recordMovement(float forward, float sideways)
{
    if (movementCount >= MAX_NAVIGATION_MOVEMENTS)
    {
        return false;
    }

    float angle = currentOrientation / RAD_TO_DEGREES;
    float cosAngle = cos(angle);
    float sinAngle = sin(angle);

    float worldX = forward * cosAngle - sideways * sinAngle;
    float worldY = forward * sinAngle + sideways * cosAngle;

    movements[movementCount] = {worldX, worldY};
    movementCount += 1;

    currentPosition.x += worldX;
    currentPosition.y += worldY;

    return true;
}

// Clears the planned movements without changing the navigation coordinates.
void NavigationRepository::clearMovements()
{
    movementCount = 0;
}

NavigationPoint NavigationRepository::getOrigin() const
{
    return origin;
}

NavigationPoint NavigationRepository::getTarget() const
{
    return target;
}

NavigationPoint NavigationRepository::getCurrentPosition() const
{
    return currentPosition;
}

float NavigationRepository::getCurrentOrientation() const
{
    return currentOrientation;
}

const NavigationMovement* NavigationRepository::getMovements() const
{
    return movements;
}

uint8_t NavigationRepository::getMovementCount() const
{
    return movementCount;
}

float NavigationRepository::getTargetOrientation() const
{
    float x = target.x - currentPosition.x;
    float y = target.y - currentPosition.y;

    if (x == 0.0f && y == 0.0f)
    {
        return currentOrientation;
    }

    return normalizeAngle(atan2(y, x) * RAD_TO_DEGREES);
}

float NavigationRepository::getTurnToTarget() const
{
    return normalizeAngle(getTargetOrientation() - currentOrientation);
}