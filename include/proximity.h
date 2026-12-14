#pragma once


// all sensor values:
struct ProximityState
{
    // Individual sensor readings, including each LED phase on the side sensors.
    uint8_t LeftWithLeftLeds;
    uint8_t LeftWithRightLeds;
    uint8_t RightWithLeftLeds;
    uint8_t RightWithRightLeds;

    // Combined directional sensor values.
    uint8_t FrontLeft;
    uint8_t FrontRight;
    uint8_t Left;
    uint8_t Right;
    uint8_t Front;
};

// Reads the physical sensors without filtering or range conversion.
ProximityState readProximitySensors();

// Reads, filters, normalizes, and derives the current proximity state.
// front hits max around 200 mm (+/- 50 mm), side hits max around 100 mm (+/- 50 mm)
ProximityState ReadFilteredProximity();

// Displays a simplified version of the current proximity state on the OLED display.
void displayProximityState();