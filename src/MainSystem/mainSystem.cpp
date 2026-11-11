#include "mainSystem.h"
#include "globals.h"
#include "movement.h"
#include "display.h"
#include <Arduino.h>

namespace
{
    // Checks the limits before any command is started to 
    // that ensure a bad route cannot leave the robot partway
    //through an otherwise valid command sequence.
    bool isValidCommand(const SteeringCommand& command)
    {
        switch(command.type)
        {
            case SteeringCommandType::Turn:
                return command.value >= -maxAngle &&
                       command.value <= maxAngle;

            case SteeringCommandType::Forward:
            case SteeringCommandType::Backward:
                return command.value >= 0 &&
                       command.value <= maxDist;
        }

        return false;
    }

    // Provides a safe motor state for invalid input or an interrupted plan.
    void stopMotors()
    {
        motors.setSpeeds(0, 0);
    }
}

bool runSteeringCommands(
    const SteeringCommand* commands,
    size_t commandCount)
{
    // An empty plan is a valid no-op and does not require a command buffer.
    if(commandCount == 0)
    {
        return true;
    }

    if(commands == nullptr)
    {
        Serial.println(F("Steering command list is null"));
        stopMotors();
        return false;
    }

    // Validate the complete plan first so execution cannot stop after only
    // part of the route has been accepted.
    for(size_t i = 0; i < commandCount; i++)
    {
        if(!isValidCommand(commands[i]))
        {
            Serial.print(F("Invalid steering command: "));
            Serial.println(i);
            stopMotors();
            return false;
        }
    }

    // Convert each plan entry into the command format used by the movement
    // state machine, then execute it before advancing to the next entry.
    for(size_t i = 0; i < commandCount; i++)
    {
        switch(commands[i].type)
        {
            case SteeringCommandType::Turn:
                chosenCommand = 2;
                break;

            case SteeringCommandType::Forward:
                chosenCommand = 0;
                break;

            case SteeringCommandType::Backward:
                chosenCommand = 1;
                break;
        }

        movementParameter = commands[i].value;
        oledShowSequenceCommand(
            commands[i].type,
            commands[i].value,
            commandCount - i - 1);
        executeMovement();
    }

    return true;
}
