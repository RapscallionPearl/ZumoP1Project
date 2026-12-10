#include "NavSystem/Navigation.h"

/*
TODO: Connect obstacle avoidance to the steering plan without resuming the interrupted movement.
obstacleAvoidance() should record the altered movement and insert the calculated return commands into the steering plan.

1.  Have obstacleAvoidance() return an interruption result containing the
    measured side-follow distance and signed turn angle.
    These values are currently local to obstacleAvoidance(),
    so return them in a small result struct could be smart rather than losing them when the function returns.

2.  In executeMovement(), detect that result, stop the motors, and exit the active movement loop.
    Propagate the result to runSteeringCommands() so it knows the current plan command was interrupted.

3.  Copy the const startup steeringPlan into a mutable, fixed-capacity command buffer.
    When a command is interrupted, remove it and insert the commands to return to the original path

4.  Keep the plan cursor at the inserted commands until they finish.
    Then continue with the commands that followed the interrupted command.
    Do not reinsert the unfinished movement.

5.  Check buffer capacity and command limits before insertion;
    if the detour cannot be queued safely,
    stop and report failure instead of overrunning the command buffer.
    The existing runSteeringCommands() accepts a const pointer and validates drive distances against maxDist,
    so both need to be accounted for when implementing the mutable queue.

6.  Possibly rewrite the original program to use the mutable command buffer instead of a constant array
    and remove the unused original parts of the program like select movement, and execute movement,
    which are now replaced by the steering plan.
*/


#include <math.h>

#define PI 3.14159265358979323846

ReturnPathResult calculateReturnPathResult(
    float distance,
    float rotation,
    float remainingDistance)
{
    ReturnPathResult result = {};

    if (!isfinite(distance) ||
        !isfinite(rotation) ||
        !isfinite(remainingDistance) ||
        distance < 0.0f)
    {
        return result;
    }

    // Find the target vector from the detour endpoint, then turn onto it.
    const float rotationRadians = rotation * PI / 180.0f;
    const float targetX =
        remainingDistance - distance * cosf(rotationRadians);
    const float targetY =
        -distance * sinf(rotationRadians);
    const float targetHeading =
        atan2f(targetY, targetX) * 180.0f / PI;

    result.angle = targetHeading - rotation;
    while (result.angle > 180.0f)
    {
        result.angle -= 360.0f;
    }
    while (result.angle <= -180.0f)
    {
        result.angle += 360.0f;
    }

    result.distance = sqrtf(targetX * targetX + targetY * targetY);
    result.finalAngle = -targetHeading;
    while (result.finalAngle > 180.0f)
    {
        result.finalAngle -= 360.0f;
    }
    while (result.finalAngle <= -180.0f)
    {
        result.finalAngle += 360.0f;
    }

    result.valid =
        isfinite(result.angle) &&
        isfinite(result.distance) &&
        isfinite(result.finalAngle);
    return result;
}