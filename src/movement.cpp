#include "movement.h"
#include "globals.h"
#include "encoder.h"
#include "display.h"
#include "sound.h"
#include "gyro.h"
#include "mainSystem.h"
#include "proximity/prox.h"
#include "Proximity/ProximityNAV.h"
#include "NavSystem/Navigation.h"

// Stops both motors.
static void stop()
{
    motors.setSpeeds(0, 0);
}

namespace
{
    // This gain controls how strongly the motors correct a heading error.
    // Increase it if the robot corrects too slowly. Decrease it if the robot
    // turns too sharply while correcting its heading.
    constexpr float driveHeadingCorrectionGain = 1.8f;

    // Limit the correction so that one motor cannot receive an excessive speed
    // difference while the robot is driving straight.
    constexpr int maximumDriveHeadingCorrection = 35;

    // Ignore very small heading errors because correcting sensor noise can
    // create unnecessary steering near the end of a movement.
    constexpr float driveHeadingCorrectionDeadband = 1.0f;

    // At the end of a movement, reduce steering correction as the remaining
    // distance becomes smaller. This prevents the correction from dominating
    // the final approach. larger means smaller correction at the end of a movement, smaller means larger correction at the end of a movement.
    constexpr float distanceForFullHeadingCorrection = 60.0f;

    // Drives at the requested base speed while correcting the accumulated gyro
    // heading back toward zero degrees.
    void driveWithHeadingCorrection(
        int baseSpeed,
        float remainingDistance)
    {
        float currentHeading = getTurnAngleDegreesFloat();
        float headingOutsideDeadband = 0.0f;

        if (currentHeading > driveHeadingCorrectionDeadband)
        {
            headingOutsideDeadband =
                currentHeading - driveHeadingCorrectionDeadband;
        }
        else if (currentHeading < -driveHeadingCorrectionDeadband)
        {
            headingOutsideDeadband =
                currentHeading + driveHeadingCorrectionDeadband;
        }

        float correctionValue =
            headingOutsideDeadband * driveHeadingCorrectionGain;

        float distanceCorrectionScale =
            remainingDistance / distanceForFullHeadingCorrection;

        if (distanceCorrectionScale > 1.0f)
        {
            distanceCorrectionScale = 1.0f;
        }

        if (distanceCorrectionScale < 0.0f)
        {
            distanceCorrectionScale = 0.0f;
        }

        correctionValue =
            correctionValue * distanceCorrectionScale;

        int headingCorrection =
            static_cast<int>(correctionValue);

        // Use the absolute value of the base speed so the correction limit is
        // positive when the robot is driving either forward or backward.
        int absoluteBaseSpeed =
            abs(baseSpeed);

        int maximumCorrectionForCurrentSpeed =
            absoluteBaseSpeed / 20;

        if (maximumCorrectionForCurrentSpeed >
            maximumDriveHeadingCorrection)
        {
            maximumCorrectionForCurrentSpeed =
                maximumDriveHeadingCorrection;
        }

        headingCorrection =
            constrain(
                headingCorrection,
                -maximumCorrectionForCurrentSpeed,
                maximumCorrectionForCurrentSpeed);

        int leftMotorSpeed =
            baseSpeed - headingCorrection;

        int rightMotorSpeed =
            baseSpeed + headingCorrection;

        motors.setSpeeds(
            leftMotorSpeed,
            rightMotorSpeed);
    }

    // Runs planned translations through the waypoint navigator, which retains
    // the interrupted target while proximity handling temporarily takes control.
    void executePlannedTranslation()
    {
        while (navigationIsActive())
        {
            obstacleAvoidance();

            if (navigationIsActive())
            {
                navigationUpdate();
            }

            delay(5);
        }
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

            // Reset the gyro angle so this drive command starts with a heading
            // of zero degrees.
            turnSensorReset();

            // Planned translations use the stored local endpoint so a completed
            // obstacle case resumes toward the interrupted target, not a stale distance.
            if (navigationIsActive())
            {
                executePlannedTranslation();
                break;
            }

            while (true)
            {
                // Check the sensors and stop until the path is clear if an
                // obstacle is detected.
                obstacleAvoidance();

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

                driveWithHeadingCorrection(
                    cmd,
                    error);

                delay(5);
            }

            break;
        }

        case 1:
        {
            // Drive backward until the requested distance has been reached.
            turnSensorReset();

            // Planned reverse commands keep their original local endpoint and
            // let navigation recalculate the path after proximity handling.
            if (navigationIsActive())
            {
                executePlannedTranslation();
                break;
            }

            while (true)
            {
                obstacleAvoidance();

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

                driveWithHeadingCorrection(
                    -cmd,
                    error);

                delay(5);
            }

            break;
        }

        case 2:
        {
            // Recalibrate while stationary so accumulated gyro bias does not
            // distort the user-selected rotation.
            turnSensorRecalibrate();

            // Rotate to the user-selected angle using gyro feedback.
            turnToAnglePID(
                movementParameter);
            break;
        }
        case 3:
        {
            // Recalibrate before the fixed-angle test for the same reason as
            // the normal user-selected rotation.
            turnSensorRecalibrate();

            // Run the fixed-angle test using the same turning controller.
            turnToAnglePID(
                movementParameter);
            break;
        }
        case 4:
        {
            // Run the proximity test to check the readings of the proximity sensors.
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