#include "encoder.h"
#include "globals.h"

// Calculates the average distance travelled by the two wheels in millimetres.
float getDistance()
{
    // Read the accumulated encoder counts for each wheel.
    int countsL = encoders.getCountsLeft();
    int countsR = encoders.getCountsRight();

    // Convert encoder counts to distance using 1009 counts per revolution and
    // the wheel circumference, then average the two wheel distances.
    // the left wheel is slightly short so the correct count is not correct yet TODO - fix precision
    float distL = countsL * wheelCirc / 1023.80f;
    float distR = countsR * wheelCirc / 1022.80f;

    return (distL + distR) * 0.5f;
}

// Clears both wheel encoder counters.
void resetEncoders()
{
    encoders.getCountsAndResetLeft();
    encoders.getCountsAndResetRight();
}

// Adds the right-wheel encoder movement to the command-selection value.
void readEncodersMovement()
{
    movementCommand += encoders.getCountsRight();

    resetEncoders();
}

// Adds the left-wheel encoder movement to the movement-parameter value.
void readEncodersParameter()
{
    movementParameter += encoders.getCountsLeft();

    resetEncoders();
}