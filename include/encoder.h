#pragma once

// Returns the average distance measured by both wheel encoders.
float getDistance();

// Resets both wheel encoder counters.
void resetEncoders();

// Reads encoder movement used by the menu.
void readEncodersMovement();

// Reads encoder movement used to set a distance or angle.
void readEncodersParameter();

// Nikil Enjoy your time!
