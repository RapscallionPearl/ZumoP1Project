#pragma once

#include <Arduino.h>
#include <stddef.h>

enum class SteeringCommandType;

// Displays two lines of text on the OLED.
void printoled(String line1, String line2);

// Displays the movement and parameter selection screens.
void oledSelectMovement();
void oledSelectParameter();

// Displays live information during the angle test.
void oledMovmentInfo();

// Shows the pending command count, then the command value and count again.
void oledShowSequenceCommand(
    SteeringCommandType type,
    int value,
    size_t commandsRemaining);

// Displays the live distance or angle still needed to complete a movement.
void oledShowRemainingDistance(float distance);
void oledShowRemainingAngle(float angle);

// Displays information about obstacle avoidance.
void oledObstacleAvoidanceInfo(String info, float value);