#pragma once

#include <Arduino.h>

// Displays two lines of text on the OLED.
void printoled(String line1, String line2);

// Displays the movement and parameter selection screens.
void oledSelectMovement();
void oledSelectParameter();

// Displays live information during the angle test.
void oledMovmentInfo();