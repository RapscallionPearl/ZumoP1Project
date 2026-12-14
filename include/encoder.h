#pragma once


// Returns the average distance measured by both wheel encoders.
float getDistance();

// Resets both wheel encoder counters.
void resetEncoders();

// Writes the distance traveled by each wheel to the corresponding output.
void getSeperatedDistancee(float &distL, float &distR);