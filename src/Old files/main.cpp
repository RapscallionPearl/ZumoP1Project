#include <Arduino.h>
#include "globals.h"
#include "gyro.h"
#include "movement.h"
#include "sound.h"
#include "mainSystem.h"

// Hardware objects used by the rest of the program.
Zumo32U4Encoders encoders;
Zumo32U4IMU imu;
Zumo32U4OLED oled;
Zumo32U4Buzzer buzzer;
Zumo32U4ButtonA buttonA;
Zumo32U4ButtonB buttonB;
Zumo32U4Motors motors;
Zumo32U4ButtonC buttonC;

int movementCommand = 0;
int movementParameter = 0;

// Menu and movement limits.
const int countJump = 100;
const int maxDist = 100;
const int maxAngle = 359;

// State-machine variables: stage controls the current program phase and chosenCommand stores the selected movement type.
int stage = 0;
int chosenCommand = 0;

// Replace this list with the route the robot should follow at startup.
const SteeringCommand steeringPlan[11] =
{
    {SteeringCommandType::Forward, 50},
    {SteeringCommandType::Turn, 270},
    {SteeringCommandType::Forward, 30},
    {SteeringCommandType::Turn, 90},
    {SteeringCommandType::Backward, 30},
    {SteeringCommandType::Turn, 180},
    {SteeringCommandType::Turn, 90},
    {SteeringCommandType::Backward, 30},
    {SteeringCommandType::Turn, 90},
    {SteeringCommandType::Backward, 20},
    {SteeringCommandType::Turn, 180},
};

bool steeringPlanCompleted = false;

// Initializes serial communication, the display, and the gyro sensor.
void setup()
{
    Serial.begin(115200);

    oled.clear();
    oled.print(F("Zumo Ready"));

    turnSensorSetup();

    delay(500);
}

// Runs the menu and movement state machine repeatedly.
void loop()
{
    if (!steeringPlanCompleted &&
       buttonB.getSingleDebouncedPress())
    {
        buttonB.waitForRelease();
        oled.clear();
        oled.print("Plan");
        delay(1000);
        countdown();
        runSteeringCommands(
            steeringPlan,
            sizeof(steeringPlan) / sizeof(steeringPlan[0]));
        steeringPlanCompleted = true;
        return;
    }

    switch (stage)
    {
        case 0:
            // Select forward, backward, or turn.
            selectMovement();
            break;

        case 1:
            // Select the distance or angle.
            selectParameter();
            break;

        case 2:
            // Count down, then execute a normal movement.
            countdown();
            executeMovement();
            break;
        
        case 3:
            // Count down, then execute the fixed-angle test.
            countdown();
            executeMovement();
            break;
        case 4:
            // Count down, then execute the proximity test.
            countdown();
            executeMovement();
            break;
    }

    delay(20);

    if (steeringPlanCompleted)
    {
        oled.clear();
        oled.print("Completed");
        delay(1000);
        steeringPlanCompleted = false;
    }
}