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

    // the value of 909.7 is the resolution of 12 (pololu spec) and a 75:1 gear ratio
    // (accurately its listed as 75.1875:1, but this is close enough for our purposes)
    float distL = countsL * wheelCirc / 909.7f; 
    float distR = countsR * wheelCirc / 909.7f; 

    return (distL + distR) * 0.5f;
}

// Clears both wheel encoder counters.
void resetEncoders()
{
    encoders.getCountsAndResetLeft();
    encoders.getCountsAndResetRight();
}

// Writes the distance traveled by each wheel to the corresponding output.
void getSeperatedDistancee(float &distL, float &distR)
{
    // Read the accumulated encoder counts for each wheel.
    int countsL = encoders.getCountsLeft();
    int countsR = encoders.getCountsRight();


    // the value of 909.7 is the resolution of 12 (pololu spec) and a 75:1 gear ratio
    // (accurately its listed as 75.81:1, but this is close enough for our purposes)
    distL = countsL * wheelCirc / 909.75f;
    distR = countsR * wheelCirc / 909.75f;
}