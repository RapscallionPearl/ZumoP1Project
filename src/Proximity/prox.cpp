#include <Arduino.h>
#include <Zumo32U4.h>

#include "globals.h"
#include "proximity/prox.h"

namespace
{
constexpr uint8_t maxBarLevel = 8;
constexpr uint8_t oledColumns = 8;
constexpr uint8_t displayBarCount = 4;
constexpr uint8_t basicBarCount = 3;

// Shared sensor instance used for all proximity measurements.
Zumo32U4ProximitySensors proximitySensors;

// Initialization flags prevent the sensors and OLED character set from being
// configured repeatedly when the test is selected more than once.
bool proximitySensorsInitialized = false;
bool customCharactersLoaded = false;

// Eight OLED characters represent bar heights from one line to eight lines.
// Height zero uses a normal space. The characters are stored in program
// memory to avoid using RAM on the ATmega32U4.
const uint8_t proximityBars[][8] PROGMEM = {
    { 0, 0, 0, 0, 0, 0, 0, 63 },
    { 0, 0, 0, 0, 0, 0, 63, 63 },
    { 0, 0, 0, 0, 0, 63, 63, 63 },
    { 0, 0, 0, 0, 63, 63, 63, 63 },
    { 0, 0, 0, 63, 63, 63, 63, 63 },
    { 0, 0, 63, 63, 63, 63, 63, 63 },
    { 0, 63, 63, 63, 63, 63, 63, 63 },
    { 63, 63, 63, 63, 63, 63, 63, 63 }
};

void loadProximityCharacters()
{
    if(customCharactersLoaded)
        return;

    // Character slots 0 through 7 correspond to bar heights 1 through 8.
    for(uint8_t i = 0; i < 8; i++)
        oled.loadCustomCharacter(proximityBars[i], i);

    customCharactersLoaded = true;
}

void printBar(uint8_t height)
{
    // Clamp invalid values so the character lookup remains within bounds.
    if(height > maxBarLevel)
        height = maxBarLevel;

    // Index zero is a blank space; indices 1 through 8 select the custom
    // characters loaded above.
    const char barCharacters[] = {' ', 0, 1, 2, 3, 4, 5, 6, 7};
    oled.print(barCharacters[height]);
}

// Converts the library's brightness-level count to the OLED's eight bar levels.
uint8_t scaleReading(uint8_t reading)
{
    return static_cast<uint8_t>(
        map(
            reading,
            0,
            proximitySensors.getNumBrightnessLevels(),
            0,
            maxBarLevel));
}

// Each physical sensor is measured with both IR LEDs. Use the stronger
// reading for its single display bar while retaining both readings in Serial.
uint8_t combinedSensorReading(uint8_t leftLedReading, uint8_t rightLedReading)
{
    return scaleReading(max(leftLedReading, rightLedReading));
}
}

// Runs the interactive proximity bar-chart test until Button A is pressed.
void proximityTest()
{
    if(!proximitySensorsInitialized)
    {
        // Configure the standard left, front, and right sensor pins.
        proximitySensors.initThreeSensors();
        proximitySensorsInitialized = true;
    }

    loadProximityCharacters();
    oled.clear();

    while(!buttonA.getSingleDebouncedPress())
    {
        // Perform the IR pulse measurement and then read the sensors without
        // emitted pulses to show their basic digital state.
        proximitySensors.read();

        bool leftActive = proximitySensors.readBasicLeft();
        bool frontActive = proximitySensors.readBasicFront();
        bool rightActive = proximitySensors.readBasicRight();

        // The first OLED row contains one combined bar for each side sensor
        // and two separate bars for the front sensor. Combining the side
        // readings makes the weaker reflected signal easier to observe.
        oled.gotoXY((oledColumns - displayBarCount) / 2, 0);
        printBar(combinedSensorReading(
            proximitySensors.countsLeftWithLeftLeds(),
            proximitySensors.countsLeftWithRightLeds()));
        printBar(scaleReading(proximitySensors.countsFrontWithLeftLeds()));
        printBar(scaleReading(proximitySensors.countsFrontWithRightLeds()));
        printBar(combinedSensorReading(
            proximitySensors.countsRightWithLeftLeds(),
            proximitySensors.countsRightWithRightLeds()));

        // The second row shows basic active/inactive states for left, front,
        // and right sensors.
        oled.gotoXY((oledColumns - basicBarCount) / 2, 1);
        printBar(leftActive ? maxBarLevel : 0);
        printBar(frontActive ? maxBarLevel : 0);
        printBar(rightActive ? maxBarLevel : 0);

        // Keep the full numeric readings available in the serial monitor for
        // calibration and troubleshooting.
        Serial.print(F("L "));
        Serial.print(proximitySensors.countsLeftWithLeftLeds());
        Serial.print(F("/"));
        Serial.print(proximitySensors.countsLeftWithRightLeds());
        Serial.print(F(" F "));
        Serial.print(proximitySensors.countsFrontWithLeftLeds());
        Serial.print(F("/"));
        Serial.print(proximitySensors.countsFrontWithRightLeds());
        Serial.print(F(" R "));
        Serial.print(proximitySensors.countsRightWithLeftLeds());
        Serial.print(F("/"));
        Serial.print(proximitySensors.countsRightWithRightLeds());
        Serial.print(F(" basic "));
        Serial.print(leftActive ? 1 : 0);
        Serial.print(frontActive ? 1 : 0);
        Serial.println(rightActive ? 1 : 0);

        delay(100);
    }

    // Leave the display in a known state before returning to the main menu.
    oled.clear();
    oled.print(F("Finished"));
    delay(500);
}