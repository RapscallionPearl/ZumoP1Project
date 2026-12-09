#include "display.h"
#include "globals.h"
#include "gyro.h"
#include "mainSystem.h"
#include "Proximity/ProximityNAV.h"
#include <math.h>

namespace
{
    // The movement loops run much faster than the OLED can usefully refresh.
    // Remembering the last refresh time prevents unnecessary redraws while
    // still allowing the displayed value to follow the robot's progress.
    unsigned long lastRemainingDisplay = 0;

    bool shouldUpdateRemainingDisplay()
    {
        unsigned long now = millis();

        // millis() subtraction also works correctly when the timer rolls over.
        if (now - lastRemainingDisplay < 100)
        {
            return false;
        }

        lastRemainingDisplay = now;
        return true;
    }
}

// Clears the OLED and writes one string on each of its two text rows.
void printoled(String line1, String line2)
{
    oled.clear();

    oled.gotoXY(0, 0);
    oled.print(line1);

    oled.gotoXY(0, 1);
    oled.print(line2);
}

// Displays the currently selected movement command.
void oledSelectMovement()
{
    switch (chosenCommand)
    {
        case 0:
            printoled("Command", "Forward");
            break;

        case 1:
            printoled("Command", "Backward");
            break;

        case 2:
            printoled("Command", "Turn");
            break;
        
        case 3:
            // The test command displays the measured angle for a moment for the turn angle set at 90 degrees in the test.
            printoled("90 deg", "test");
            break;
        case 4:
            // The proximity test command displays the readings of the three proximity sensors.
            printoled("Proximity", "Test");
            break;
    }
}

// Displays either the selected turn angle or travel distance.
void oledSelectParameter()
{
    if (chosenCommand == 2)
    {
        printoled("Angle", String(movementParameter));
    }
    else
    {
        printoled("Distance", String(movementParameter));
    }
}

// Displays live turn-angle information during the angle test command.
void oledMovmentInfo()
{
    if (chosenCommand == 3)
    {
        oledShowRemainingAngle(
            fabs(movementParameter - getTurnAngleDegreesFloat()));
    }
}

// Displays the remaining command count before showing the current command.
void oledShowSequenceCommand(
    SteeringCommandType type,
    int value,
    size_t commandsRemaining)
{
    // Show the count first while the robot is still stopped. This gives the
    // user time to see how many operations remain before the next movement.
    printoled("Commands left", String(commandsRemaining + 1));
    delay(1000);

    String commandName;
    delay(1000);

    // Use short labels because the OLED has limited space on each row.
    // The value is the requested angle for a turn or distance for driving.
    switch (type)
    {
        case SteeringCommandType::Turn:
            commandName = "Turn " + String(value);
            break;

        case SteeringCommandType::Forward:
            commandName = "Fwd " + String(value);
            break;

        case SteeringCommandType::Backward:
            commandName = "Back " + String(value);
            break;
    }

    // Keep the remaining count visible alongside the command details. The
    // live movement functions replace this screen once execution starts.
    printoled(commandName, "Left " + String(commandsRemaining + 1));
}

void oledShowRemainingDistance(float distance)
{
    if (shouldUpdateRemainingDisplay())
    {
        // Negative values can occur briefly because of encoder overshoot.
        // Display zero instead of a confusing negative amount remaining.
        printoled("Distance left", String(max(0.0f, distance), 1) + " mm");
    }
}

void oledShowRemainingAngle(float angle)
{
    if (shouldUpdateRemainingDisplay())
    {
        // The caller supplies the absolute angular error, so this value is
        // the number of degrees still needed regardless of turn direction.
        printoled("Angle left", String(max(0.0f, angle), 1) + " deg");
    }
}

void oledObstacleAvoidanceInfo(String info, float value)
{
    if (shouldUpdateRemainingDisplay())
    {
        printoled(info, String(max(0.0f, value), 1) + " deg");
    }
}