#include "mainSystem.h"
#include "globals.h"
#include "movement.h"
#include "display.h"
#include "proximity/ProximitySteering.h"
#include "NavSystem/Navigation.h"
#include "gyro.h"
#include <Arduino.h>

namespace
{
    constexpr uint8_t proximityStopThreshold = 80;
    constexpr uint8_t proximityResumeThreshold = 60;

    // Checks the limits before any command is started to ensure that a bad route cannot leave the robot partway
    // through an otherwise valid command sequence.
    bool isValidCommand(const SteeringCommand& command)
    {
        switch (command.type)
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

    uint8_t strongestProximity(
        const ProximityState& state,
        const char*& zone)
    {
        uint8_t strongest = state.Front;
        zone = "C";

        if (state.LeftSide > strongest)
        {
            strongest = state.LeftSide;
            zone = "L";
        }

        if (state.RightSide > strongest)
        {
            strongest = state.RightSide;
            zone = "R";
        }

        return strongest;
    }
}

void pauseForProximity()
{
    ProximityState state = ReadFilteredProximity();
    const char* zone = "C";
    uint8_t strongest = strongestProximity(state, zone);

    if (strongest < proximityStopThreshold)
    {
        return;
    }

    stopMotors();

    while (true)
    {
        printoled("Proximity", String(zone) + " " + String(strongest));
        delay(20);

        state = ReadFilteredProximity();
        strongest = strongestProximity(state, zone);

        if (strongest < proximityResumeThreshold)
        {
            return;
        }
    }
}

bool runSteeringCommands(
    const SteeringCommand* commands,
    size_t commandCount)
{
    // An empty plan is a valid no-op and does not require a command buffer.
    if (commandCount == 0)
    {
        return true;
    }

    if (commands == nullptr)
    {
        Serial.println(F("Steering command list is null"));
        stopMotors();
        return false;
    }

    // Validate the complete plan first so execution cannot stop after only part of the route has been accepted.
    for (size_t i = 0; i < commandCount; i += 1)
    {
        if (!isValidCommand(commands[i]))
        {
            Serial.print(F("Invalid steering command: "));
            Serial.println(i);
            stopMotors();
            return false;
        }
    }

    // Start the route in a local coordinate frame; each drive command will
    // then retain its endpoint while proximity handling temporarily interrupts it.
    navigationResetPlan();

    // Convert each plan entry into the command format used by the movement state machine,
    // then execute it before advancing to the next entry.
    for (size_t i = 0; i < commandCount; i += 1)
    {
        switch (commands[i].type)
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

        // Convert planned translations to local-coordinate targets before execution;
        // turn commands update the local heading from the gyro after they complete.
        if (commands[i].type == SteeringCommandType::Forward)
        {
            navigationStartPlanMovement(
                commands[i].value,
                false);
        }
        else if (commands[i].type == SteeringCommandType::Backward)
        {
            navigationStartPlanMovement(
                commands[i].value,
                true);
        }

        executeMovement();

        if (commands[i].type == SteeringCommandType::Turn)
        {
            navigationRecordTurn(getTurnAngleDegreesFloat());
        }
    }

    return true;
}
