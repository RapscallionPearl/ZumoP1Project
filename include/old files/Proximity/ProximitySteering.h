#pragma once
#include <Arduino.h>

// Sensor values, Error, and steering adjustments use the full -100 to +100 navigation range.
// A positive Error means the left side is more obstructed;
// a positive steering adjustment would turn the robot right.
struct ProximityState
{
    // Individual directional sensor values.
    uint8_t Left;
    uint8_t FrontLeft;
    uint8_t FrontRight;
    uint8_t Right;

    // Derived values used by navigation.
    uint8_t Front;
    uint8_t LeftSide;
    uint8_t RightSide;

    // Difference between the left and right obstacle strength.
    int8_t Error;
};

// Reads the physical sensors without filtering or range conversion.
ProximityState readProximitySensors();

// Reads, filters, normalizes, and derives the current proximity state.
ProximityState ReadFilteredProximity();

// Converts a proximity state into a bounded steering correction.
int8_t SteeringGuide(const ProximityState& state);

// Convenience function that reads the sensors and returns the correction.
int8_t GetProximitySteeringAdjustment();
