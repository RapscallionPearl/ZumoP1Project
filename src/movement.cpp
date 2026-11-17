#include "movement.h"
#include "globals.h"
#include "encoder.h"
#include "display.h"
#include "sound.h"
#include "gyro.h"
#include "mainSystem.h"
#include "proximity/prox.h"

// Stops both motors.
static void stop()
{
    motors.setSpeeds(0, 0);
}

namespace
{
    // The proportional gain controls how strongly the motors correct a heading error.
    // Increase this value if the robot corrects too slowly. Decrease it if the
    // robot repeatedly swings from one side to the other.
    constexpr float driveHeadingCorrectionGain = 2.0f;

    // Limit the correction so that one motor cannot receive an excessive speed
    // difference while the robot is driving straight.
    constexpr int maximumDriveHeadingCorrection = 35;

    // Drives at the requested base speed while correcting the accumulated gyro
    // heading back toward zero degrees.
    void driveWithHeadingCorrection(int baseSpeed)
    {
        float currentHeading = getTurnAngleDegreesFloat();
        float correctionValue =
            currentHeading * driveHeadingCorrectionGain;

        int headingCorrection =
            static_cast<int>(correctionValue);

        headingCorrection =
            constrain(
                headingCorrection,
                -maximumDriveHeadingCorrection,
                maximumDriveHeadingCorrection);

        int leftMotorSpeed =
            baseSpeed - headingCorrection;

        int rightMotorSpeed =
            baseSpeed + headingCorrection;

        motors.setSpeeds(
            leftMotorSpeed,
            rightMotorSpeed);
    }
}

// Reads the encoder used for menu navigation and selects a movement.
void selectMovement()
{
    readEncodersMovement();

    // A sufficiently large positive encoder movement selects the next command.
    if (movementCommand > countJump)
    {
        movementCommand = 0;

        chosenCommand += 1;

        if (chosenCommand > 4)
        {
            chosenCommand = 0;
        }

        bip();
    }

    // A sufficiently large negative encoder movement selects the previous command.
    if (movementCommand < -countJump)
    {
        movementCommand = 0;

        chosenCommand -= 1;

        if (chosenCommand < 0)
        {
            chosenCommand = 4;
        }

        bip();
    }

    // Button C starts the fixed 90-degree angle test.
    if (buttonC.isPressed())
    {
        chosenCommand = 3;
        movementParameter = 90;
        bip();

        stage = 3;

        buttonC.waitForRelease();
    }

    // Refresh the display and move to parameter selection when Button A is
    // pressed.
    oledSelectMovement();

    if (buttonA.isPressed())
    {
        if (chosenCommand == 3)
        {
            bip();
            stage = 3;
        }
        else if (chosenCommand == 4)
        {
            bip();
            stage = 4;
        }
        else
        {
            bip();
            stage = 1;

        }
        buttonA.waitForRelease();
    }
}

// Reads the parameter encoder and limits the selected distance or angle.
void selectParameter()
{
    readEncodersParameter();

    // Turns are limited in degrees; forward and backward movements in mm.
    if (chosenCommand == 2)
    {
        movementParameter =
            constrain(
                movementParameter,
                0,
                maxAngle);
    }
    else
    {
        movementParameter =
            constrain(
                movementParameter,
                0,
                maxDist);
    }

    oledSelectParameter();

    // Button A confirms the parameter and starts the countdown stage.
    if (buttonA.isPressed())
    {
        bip();

        stage = 2;

        buttonA.waitForRelease();
    }
}

// Performs the selected movement, then returns the program to the menu.
void executeMovement()
{
    resetEncoders();

    switch (chosenCommand)
    {
        case 0:
        {
            // Drive forward until the requested distance has been reached.
            turnSensorReset();

            while (true)
            {
                //checks the sensors and stops the robot if an obstacle is detected.
                pauseForProximity();

                float dist = getDistance();

                float error =
                    movementParameter -
                    dist;

                if (error <= 0)
                {
                    break;
                }

                // The encoder distance is measured continuously. Display the difference between the requested and travelled distance.
                oledShowRemainingDistance(error);

                int cmd =
                    constrain(
                        error * 8.0f,
                        40,
                        speed);

                driveWithHeadingCorrection(cmd);

                delay(5);
            }

            break;
        }

        case 1:
        {
            // Drive backward until the requested distance has been reached.
            turnSensorReset();

            while (true)
            {
                pauseForProximity();

                // getDistance() may be negative while reversing, so the absolute value is used.
                // fabs() is used to ensure the distance is positive.
                float dist =
                    fabs(getDistance());

                float error =
                    movementParameter -
                    dist;

                if (error <= 0)
                {
                    break;
                }

                oledShowRemainingDistance(error);

                int cmd =
                    constrain(
                        error * 8.0f,
                        40,
                        speed);

                driveWithHeadingCorrection(-cmd);

                delay(5);
            }

            break;
        }

        case 2:
        {
            // Rotate to the user-selected angle using gyro feedback.
            turnToAnglePID(
                movementParameter);
            break;
        }
        case 3:
        {
            // Run the fixed-angle test using the same turning controller.
            turnToAnglePID(
                movementParameter);
            break;
        }
        case 4:
        {
            // run the Proximity test to check the readings of the three proximity sensors.
            proximityTest();
            break;
        }
    }

    // Ensure the robot is stopped and clear the previous command state.
    stop();

    movementCommand = 0;
    movementParameter = 0;
    chosenCommand = 0;
    stage = 0;

    resetEncoders();
}