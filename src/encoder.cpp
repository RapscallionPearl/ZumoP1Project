#include "encoder.h"
#include "globals.h"

// Calculates the average distance travelled by the two wheels in millimetres.
float getDistance()
{
    // Read the accumulated encoder counts for each wheel.
    int countsL = encoders.getCountsLeft();
    int countsR = encoders.getCountsRight();

    // Convert encoder counts to distance using 1025.80f counts per revolution
    // and the wheel circumference, then average the two wheel distances.
    // the exact counts per revolution have been modified by testing actual movement,
    // it could be done better but this works for now. original value was 909.9f
    float distL = countsL * wheelCirc / 1025.80f; 
    float distR = countsR * wheelCirc / 1025.80f; 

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