#include <Arduino.h>
#include "globals.h"
#include "proximity/prox.h"
#include "proximity/ProximitySteering.h"

namespace
{
    // The OLED has eight character columns; six bars fit across the first row, one for each sensor reading.
    constexpr uint8_t maxBarLevel = 8;
    constexpr uint8_t oledColumns = 8;
    constexpr uint8_t displayBarCount = 6;
    bool customCharactersLoaded = false;

    // Custom characters draw bars with heights from one through eight. They are stored in flash because the ATmega32U4 has limited RAM.
    const uint8_t proximityBars[][8] PROGMEM = {
        {0, 0, 0, 0, 0, 0, 0, 63},
        {0, 0, 0, 0, 0, 0, 63, 63},
        {0, 0, 0, 0, 0, 63, 63, 63},
        {0, 0, 0, 63, 63, 63, 63, 63},
        {0, 0, 63, 63, 63, 63, 63, 63},
        {0, 63, 63, 63, 63, 63, 63, 63},
        {63, 63, 63, 63, 63, 63, 63, 63},
        {63, 63, 63, 63, 63, 63, 63, 63}};

    void loadProximityCharacters()
    {
        if (customCharactersLoaded)
        {
            return;
        }

        for (uint8_t i = 0; i < 8; i += 1)
        {
            oled.loadCustomCharacter(proximityBars[i], i);
        }
        customCharactersLoaded = true;
    }

    void printBar(uint8_t height)
    {
        // The zero-height entry is a blank; the remaining entries select the OLED bar characters loaded above.
        if (height > maxBarLevel)
        {
            height = maxBarLevel;
        }

        const char barCharacters[] = {' ', 0, 1, 2, 3, 4, 5, 6, 7};
        oled.print(barCharacters[height]);
    }

    uint8_t percentageToBar(uint8_t percentage)
    {
        // Steering values are percentages, while the display uses eight bar levels.
        // Add half a level before dividing to round rather than floor.
        return static_cast<uint8_t>(
            (static_cast<uint16_t>(percentage) * maxBarLevel + 50) / 100);
    }

    int8_t valueToDisplayScale(int8_t value)
    {
        // Keep navigation values at -100 to +100 while showing a compact
        // -10 to +10 value on the OLED.
        return static_cast<int8_t>(value / 10);
    }

    void printStateBars(const ProximityState& state)
    {
        oled.gotoXY((oledColumns - displayBarCount) / 2, 0);
        printBar(percentageToBar(state.LeftWithLeftLeds));
        printBar(percentageToBar(state.LeftWithRightLeds));
        printBar(percentageToBar(state.FrontLeft));
        printBar(percentageToBar(state.FrontRight));
        printBar(percentageToBar(state.RightWithLeftLeds));
        printBar(percentageToBar(state.RightWithRightLeds));
    }

    void printStateSummary(const ProximityState& state)
    {
        // Error shows left-versus-right imbalance; S shows the resulting steering correction used by navigation.
        oled.gotoXY(0, 1);
        oled.print(F("S:"));
        oled.print(valueToDisplayScale(SteeringGuide(state)));
        oled.print(F(" E:"));
        oled.print(valueToDisplayScale(state.Error));
    }
}

// Runs the interactive proximity display until Button A is pressed. 
// Sensor acquisition and filtering moved to ProximitySteering.cpp.
void proximityTest()
{
    loadProximityCharacters();
    oled.clear();

    while (!buttonA.getSingleDebouncedPress())
    {
        const ProximityState state = ReadFilteredProximity();
        printStateBars(state);
        printStateSummary(state);
        delay(100);
    }

    oled.clear();
    oled.print(F("Finished"));
    delay(500);
}
