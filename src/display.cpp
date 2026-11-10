#include "display.h"
#include "globals.h"
#include "gyro.h"

// Clears the OLED and writes one string on each of its two text rows.
void printoled(String line1, String line2)
{
    oled.clear();

    oled.gotoXY(0,0);
    oled.print(line1);

    oled.gotoXY(0,1);
    oled.print(line2);
}

// Displays the currently selected movement command.
void oledSelectMovement()
{
    switch(chosenCommand)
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
    if(chosenCommand == 2)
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
    if(chosenCommand == 3)
    {
        printoled("Turn Angle:" , String(getTurnAngleDegreesFloat()));
    }
}