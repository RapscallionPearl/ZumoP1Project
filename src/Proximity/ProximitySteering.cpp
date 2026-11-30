#include <Arduino.h>
#include <Zumo32U4.h>
#include "proximity/ProximitySteering.h"

namespace
{
    // The steering module owns the sensor hardware.
    // The display only consumes the processed state through the functions declared in the header.
    Zumo32U4ProximitySensors proximitySensors;
    bool proximitySensorsInitialized = false;

    // A lower alpha responds more slowly but suppresses more sensor noise.
    constexpr float FilterAlpha = 0.3f;

    // Small left/right differences should not cause constant corrections.
    constexpr uint8_t SteeringDeadBand = 5;
    constexpr int8_t MaximumSteeringAdjustment = 100;

    // Filter history is kept between calls so navigation receives a stable value while the robot is moving.
    float leftWithLeftLedsFiltered = 0.0f;
    float leftWithRightLedsFiltered = 0.0f;
    float rightWithLeftLedsFiltered = 0.0f;
    float rightWithRightLedsFiltered = 0.0f;
    float leftFiltered = 0.0f;
    float frontLeftFiltered = 0.0f;
    float frontRightFiltered = 0.0f;
    float rightFiltered = 0.0f;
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

    int8_t clampError(int16_t value)
    {
        if (value < -100)
        {
            return -100;
        }
        if (value > 100)
        {
            return 100;
        }
        return static_cast<int8_t>(value);
    }

    int8_t clampSteeringAdjustment(int16_t value)
    {
        if (value < -MaximumSteeringAdjustment)
        {
            return -MaximumSteeringAdjustment;
        }
        if (value > MaximumSteeringAdjustment)
        {
            return MaximumSteeringAdjustment;
        }
        return static_cast<int8_t>(value);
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
    rawState.Left = combineLedReadings(leftWithLeftLeds, leftWithRightLeds);
    rawState.FrontLeft = frontLeft;
    rawState.FrontRight = frontRight;
    rawState.Right = combineLedReadings(rightWithLeftLeds, rightWithRightLeds);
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
        leftFiltered = rawState.Left;
        frontLeftFiltered = rawState.FrontLeft;
        frontRightFiltered = rawState.FrontRight;
        rightFiltered = rawState.Right;
        filterInitialized = true;
    }
    else
    {
        // EMA filtering: retain most of the previous value and add a portion of the newest reading.
        leftWithLeftLedsFiltered += FilterAlpha * (rawState.LeftWithLeftLeds - leftWithLeftLedsFiltered);
        leftWithRightLedsFiltered += FilterAlpha * (rawState.LeftWithRightLeds - leftWithRightLedsFiltered);
        rightWithLeftLedsFiltered += FilterAlpha * (rawState.RightWithLeftLeds - rightWithLeftLedsFiltered);
        rightWithRightLedsFiltered += FilterAlpha * (rawState.RightWithRightLeds - rightWithRightLedsFiltered);
        leftFiltered += FilterAlpha * (rawState.Left - leftFiltered);
        frontLeftFiltered += FilterAlpha * (rawState.FrontLeft - frontLeftFiltered);
        frontRightFiltered += FilterAlpha * (rawState.FrontRight - frontRightFiltered);
        rightFiltered += FilterAlpha * (rawState.Right - rightFiltered);
    }

    ProximityState state = {};
    state.LeftWithLeftLeds = mapToRange0To100(leftWithLeftLedsFiltered);
    state.LeftWithRightLeds = mapToRange0To100(leftWithRightLedsFiltered);
    state.RightWithLeftLeds = mapToRange0To100(rightWithLeftLedsFiltered);
    state.RightWithRightLeds = mapToRange0To100(rightWithRightLedsFiltered);
    state.Left = mapToRange0To100(leftFiltered);
    state.FrontLeft = mapToRange0To100(frontLeftFiltered);
    state.FrontRight = mapToRange0To100(frontRightFiltered);
    state.Right = mapToRange0To100(rightFiltered);

    // A section is considered occupied when either of its contributing sensors sees the stronger obstacle signal.
    state.Front = max(state.FrontLeft, state.FrontRight);
    state.LeftSide = max(state.Left, state.FrontLeft);
    state.RightSide = max(state.Right, state.FrontRight);
    const int16_t sideDifference =
        static_cast<int16_t>(state.LeftSide)
        - static_cast<int16_t>(state.RightSide);

    // Keep the side difference in the full -100 to +100 navigation range.
    state.Error = clampError(sideDifference);

    return state;
}

// Returns -100 for a full left correction and +100 for a full right correction.
// Front proximity increases the correction because an obstacle ahead requires
// a stronger turn than an obstacle beside the robot.
int8_t SteeringGuide(const ProximityState& state)
{
    if (state.Error > -SteeringDeadBand && state.Error < SteeringDeadBand)
    {
        return 0;
    }

    const int16_t frontWeight = 100 + state.Front;
    return clampSteeringAdjustment(
        static_cast<int16_t>(state.Error) * frontWeight / 100);
}

// Reads the current state and returns its signed navigation correction.
// currently not implemented, but the function is provided for future use by the navigation system.
int8_t GetProximitySteeringAdjustment()
{
    return SteeringGuide(ReadFilteredProximity());
}
