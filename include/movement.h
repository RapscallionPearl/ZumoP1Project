#pragma once

// Turn in the requested direction; call again with updated input to change or stop.
enum class TurnDirection
{
    Left = -1,
    Stop = 0,
    Right = 1
};

// Function declarations for movement-related functions.
void driveWithEncoderCorrection(int baseSpeed, float encoderDistanceError);
float driveWithEncoderCorrectionContinuous(int baseSpeed);
// Update forward speed for the full distance target without resetting encoder counts.
void updateForwardMovementWithEncoderCorrection(float totalDistance);
// Start and update a forward ramp-down over the requested distance without resetting encoder counts.
void beginForwardObstacleRampDown(float totalDistance, float rampDownDistance);
bool updateForwardObstacleRampDown();
void moveForward(float distance);
void moveBackward(float distance);
void turnByDirection(TurnDirection direction, int speed);
void turnToAnglePID(int targetAngle);
void stopMotors();