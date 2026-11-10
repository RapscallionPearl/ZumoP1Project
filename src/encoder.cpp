#include "encoder.h"
#include "globals.h"

// Calculates the average distance travelled by the two wheels in millimetres.
float getDistance()
{
    // Read the accumulated encoder counts for each wheel.
    int countsL = encoders.getCountsLeft();
    int countsR = encoders.getCountsRight();

    // Convert encoder counts to distance using 909 counts per revolution and
    // the wheel circumference, then average the two wheel distances.
    float distL = countsL * wheelCirc / 909.0f;
    float distR = countsR * wheelCirc / 909.0f;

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