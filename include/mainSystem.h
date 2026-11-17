#pragma once

#include <stddef.h>

// Movement operations accepted by the startup steering plan.
enum class SteeringCommandType
{
    Turn,
    Forward,
    Backward
};

// A single movement operation and its associated distance or angle.
struct SteeringCommand
{
    SteeringCommandType type;
    int value;
};

// Executes commands in order. Turn values are degrees, while drive values are
// millimetres. A negative turn value rotates in the opposite direction.
// Returns false and stops the motors when the command list is invalid.
bool runSteeringCommands(
    const SteeringCommand* commands,
    size_t commandCount);

// Stops a drive command while proximity is above the stop threshold and
// returns when the path is clear again.
void pauseForProximity();
