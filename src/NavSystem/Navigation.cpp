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