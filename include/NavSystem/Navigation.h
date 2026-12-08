#pragma once

#include "NavSystem/Datalog.h"

// Starts a new navigation task toward the supplied world-coordinate target.
// The robot's encoder counters are reset before movement begins.
void navigationStart(NavigationPoint target);

// Defines the robot's current pose as the local route origin with a zero-degree heading.
void navigationResetPlan();

// Sets the endpoint of a forward or backward steering-plan command in the
// route's local coordinate frame and begins navigating toward it.
void navigationStartPlanMovement(float distanceMillimetres, bool reverse);

// Adds a measured relative turn to the local route orientation.
void navigationRecordTurn(float measuredTurnDegrees);

// Records encoder movement accumulated before an obstacle case takes control.
void navigationRecordObstacleProgress();

// Performs one navigation step. This function is non-blocking and should be
// called repeatedly from loop() so other code and sensors can also run.
void navigationUpdate();

// Stops navigation, records any remaining measured movement, and stops both
// motors. Sensor logic can call this when an obstacle or other event occurs.
void navigationStop();

// Reports whether the navigation task is currently running.
bool navigationIsActive();

// Runs navigationUpdate repeatedly until the target is reached. Use this only
// when no other code needs to run during navigation.
void navigateToTarget(NavigationPoint target);
