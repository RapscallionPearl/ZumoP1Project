#include "globals.h"

namespace
{
    //sensor states
    bool proximitySensorsInitialized = false;

    // alpha value for a lowpass filter to smooth the sensor readings.
    //This value determines how much weight is given to the new reading versus the previous filtered value.
    constexpr float alpha = 0.3f;

     // Filter history is kept between calls so navigation receives a stable value while the robot is moving.
    float leftWithLeftLedsFiltered = 0.0f;
    float leftWithRightLedsFiltered = 0.0f;
    float rightWithLeftLedsFiltered = 0.0f;
    float rightWithRightLedsFiltered = 0.0f;
    float frontLeftFiltered = 0.0f;
    float frontRightFiltered = 0.0f;
    float leftFiltered = 0.0f;
    float rightFiltered = 0.0f;
    float frontFiltered = 0.0f;
    bool filterInitialized = false;

    // Each physical sensor is sampled twice with different IR LEDs.
    // The stronger reading is used so the result is not biased by one LED phase.
    uint8_t combineLedReadings(uint8_t leftLedReading, uint8_t rightLedReading)
    {
        if (leftLedReading > rightLedReading)
        {
            return leftLedReading;
        }

        return rightLedReading;
    }

    uint8_t mapToRange0To100(float value)
    {
        const float maximum = proximitySensors.getNumBrightnessLevels();

        // Protect the conversion from invalid limits and clamp out-of-range readings
        // before converting them to an unsigned percentage.
        if (value <= 0.0f || maximum <= 0.0f)
        {
            return 0;
        }
        if (value >= maximum)
        {
            return 100;
        }

        return static_cast<uint8_t>((value * 100.0f) / maximum);
    }

    void initializeProximitySensors()
    {
        if (proximitySensorsInitialized)
        {
            return;
        }

        proximitySensors.initThreeSensors();
        proximitySensorsInitialized = true;
    }
}

// Reads the two LED phases and combines them into four logical directions:
// left, front-left, front-right, and right.
ProximityState readProximitySensors()
{
    initializeProximitySensors();
    proximitySensors.read();

    const uint8_t leftWithLeftLeds = proximitySensors.countsLeftWithLeftLeds();
    const uint8_t leftWithRightLeds = proximitySensors.countsLeftWithRightLeds();
    const uint8_t frontLeft = proximitySensors.countsFrontWithLeftLeds();
    const uint8_t frontRight = proximitySensors.countsFrontWithRightLeds();
    const uint8_t rightWithLeftLeds = proximitySensors.countsRightWithLeftLeds();
    const uint8_t rightWithRightLeds = proximitySensors.countsRightWithRightLeds();

    ProximityState rawState = {};
    rawState.LeftWithLeftLeds = leftWithLeftLeds;
    rawState.LeftWithRightLeds = leftWithRightLeds;
    rawState.RightWithLeftLeds = rightWithLeftLeds;
    rawState.RightWithRightLeds = rightWithRightLeds;
    rawState.FrontLeft = frontLeft;
    rawState.FrontRight = frontRight;
    rawState.Left = combineLedReadings(leftWithLeftLeds, leftWithRightLeds);
    rawState.Right = combineLedReadings(rightWithLeftLeds, rightWithRightLeds);
    rawState.Front = combineLedReadings(frontLeft, frontRight);
    return rawState;
}

// Applies an exponential moving average to each direction,
// maps the result to 0-100, and calculates the derived front, side, and error values.
ProximityState ReadFilteredProximity()
{
    const ProximityState rawState = readProximitySensors();

    if (!filterInitialized)
    {
        leftWithLeftLedsFiltered = rawState.LeftWithLeftLeds;
        leftWithRightLedsFiltered = rawState.LeftWithRightLeds;
        rightWithLeftLedsFiltered = rawState.RightWithLeftLeds;
        rightWithRightLedsFiltered = rawState.RightWithRightLeds;
        frontLeftFiltered = rawState.FrontLeft;
        frontRightFiltered = rawState.FrontRight;
        leftFiltered = rawState.Left;
        rightFiltered = rawState.Right;
        frontFiltered = rawState.Front;
        filterInitialized = true;
    }
    else
    {
        // EMA filtering: retain most of the previous value and add a portion of the newest reading.
        leftWithLeftLedsFiltered += alpha * (rawState.LeftWithLeftLeds - leftWithLeftLedsFiltered);
        leftWithRightLedsFiltered += alpha * (rawState.LeftWithRightLeds - leftWithRightLedsFiltered);
        rightWithLeftLedsFiltered += alpha * (rawState.RightWithLeftLeds - rightWithLeftLedsFiltered);
        rightWithRightLedsFiltered += alpha * (rawState.RightWithRightLeds - rightWithRightLedsFiltered);
        frontLeftFiltered += alpha * (rawState.FrontLeft - frontLeftFiltered);
        frontRightFiltered += alpha * (rawState.FrontRight - frontRightFiltered);
        leftFiltered += alpha * (rawState.Left - leftFiltered);
        rightFiltered += alpha * (rawState.Right - rightFiltered);
        frontFiltered += alpha * (rawState.Front - frontFiltered);
    }

    ProximityState state = {};
    state.LeftWithLeftLeds = mapToRange0To100(leftWithLeftLedsFiltered);
    state.LeftWithRightLeds = mapToRange0To100(leftWithRightLedsFiltered);
    state.RightWithLeftLeds = mapToRange0To100(rightWithLeftLedsFiltered);
    state.RightWithRightLeds = mapToRange0To100(rightWithRightLedsFiltered);
    state.FrontLeft = mapToRange0To100(frontLeftFiltered);
    state.FrontRight = mapToRange0To100(frontRightFiltered);
    state.Left = mapToRange0To100(leftFiltered);
    state.Right = mapToRange0To100(rightFiltered);
    state.Front = mapToRange0To100(frontFiltered);

    // A section is considered occupied when either of its contributing sensors sees the stronger obstacle signal.
    return state;
}

void displayProximityState()
{
    while (!buttonA.getSingleDebouncedPress()||!buttonB.getSingleDebouncedPress()||!buttonC.getSingleDebouncedPress()) {
        const ProximityState state = ReadFilteredProximity();
        display2lines("Fr" + String(state.FrontRight) + "Fl" + String(state.FrontLeft),
                "LS" + String(state.Left) +
                "RS" + String(state.Right));
    }
    display2lines("proximity", "Finished");
    delay(1000);
}