#pragma once

void runPlannedRute();
void CurrentManeuver();
void StartObstacleAvoidance();
// Call after the avoidance maneuver has returned the robot to its planned route.
void ReturnToPlannedRute();
void AvoidanceManeuver();