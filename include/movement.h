#pragma once

// Handles movement selection from the menu.
void selectMovement();

// Handles distance or angle selection from the menu.
void selectParameter();

// Executes the selected movement.
void executeMovement();

// Drives at the requested speed while correcting the gyro heading.
void driveWithHeadingCorrection(int baseSpeed, float remainingDistance);

// Drives continuously and returns cumulative encoder distance since resetEncoders().
float driveWithHeadingCorrectionContinuous(int baseSpeed);