#include "globals.h"


namespace {

    // The movement loops run much faster than the OLED can usefully refresh.
    // Remembering the last refresh time prevents unnecessary redraws while
    // still allowing the displayed value to follow the robot's progress.
    unsigned long lastRemainingDisplay = 0;

    bool updateRunningDisplay()
        {
            unsigned long now = millis();
            if (now - lastRemainingDisplay <= 100) {
                return false;
            }
            lastRemainingDisplay = now;
            return true;
        }
}

void display2lines(String line1, String line2) {
    if (updateRunningDisplay()) {
        oled.clear();
        oled.gotoXY(0, 0);
        oled.print(line1);
        oled.gotoXY(0, 1);
        oled.print(line2);
    }
}

void displayLinewithvalue(String line1, float value) {
    if (updateRunningDisplay()) {
        oled.clear();
        oled.gotoXY(0, 0);
        oled.print(line1);
        oled.gotoXY(0, 1);
        oled.print(value);
    }
}

void displayValueValue(float value1, float value2) {
    if (updateRunningDisplay()) {
        oled.clear();
        oled.gotoXY(0, 0);
        oled.print(value1);
        oled.gotoXY(0, 1);
        oled.print(value2);
    }
}

void displayclearprintToLED(String line1, String line2) {
    oled.clear();
    oled.gotoXY(0, 0);
    oled.print(line1);
    oled.gotoXY(0, 1);
    oled.print(line2);
    delay(1000);
}