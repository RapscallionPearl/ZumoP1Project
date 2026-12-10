#include <Arduino.h>
#include <Zumo32U4.h>
#include <math.h>
#include "proximity/ProximityNAV.h"
#include "proximity/ProximitySteering.h"
#include "mainSystem.h"
#include "globals.h"
#include "display.h"
#include "gyro.h"
#include "movement.h"
#include "encoder.h"
#include "NavSystem/Navigation.h"

// function to safely stop and do calculations before resuming navigation
void stopMotors()
{
    motors.setSpeeds(0, 0);
}
 
enum obstacleState{
  pathClear = 0,
  obstacleFront = 1,
  obstacleLeft = 2,
  obstacleRight = 3,
  surrounded = 4,
};

enum rotationDirection{
  left = -1,
  right = 1,
};

constexpr uint8_t proximityThresholdFront = 80;
constexpr uint8_t proximityThreshold = 70;
constexpr float maximumObstacleSearchAngle = 180.0f;
constexpr uint32_t maximumObstacleSearchDurationMs = 10000;


// Herobots turn right when deciding direction to avoid an obstacle.
rotationDirection getRotationDirection( ProximityState state) {
  if (state.FrontLeft > state.FrontRight){
    return right;
  }
  else if (state.FrontRight > state.FrontLeft){
    return left;
  }
  else{
    return right; // default direction
  }
}

float getSignedRotationAngle(rotationDirection direction) {
  // The gyro getter wraps left turns into the 180-360 degree range.
  float angle = static_cast<float>(getTurnAngleInDegrees());
  if (direction == left && angle > 180.0f) {
    angle -= 360.0f;
  }
  return angle;
}

bool turnUntilSideDetected(
    TurnDirection turnDirection,
    rotationDirection rotation,
    float& rotationLog) {
  const uint32_t searchStarted = millis();

  while (true) {
    const ProximityState state = ReadFilteredProximity();
    const bool targetSideDetected =
        rotation == right
            ? state.LeftSide > proximityThreshold
            : state.RightSide > proximityThreshold;

    if (state.Front <= proximityThresholdFront && targetSideDetected) {
      return true;
    }

    if (fabsf(getSignedRotationAngle(rotation)) >= maximumObstacleSearchAngle ||
        millis() - searchStarted >= maximumObstacleSearchDurationMs) {
      turnByDirection(TurnDirection::Stop, 0);
      stopMotors();
      oledObstacleAvoidanceInfo("Side not found", 0);
      return false;
    }

    turnByDirection(turnDirection, 80);
    rotationLog = getSignedRotationAngle(rotation);
    oledObstacleAvoidanceInfo(
        rotation == right ? "Turning right" : "Turning left",
        fabsf(rotationLog));
    delay(5);
  }
}
 
obstacleState checkEnvironment( ProximityState state ) {
 
  bool isFrontBlocked = state.Front>proximityThresholdFront;
  bool isLeftBlocked = state.LeftSide>proximityThreshold;
  bool isRightBlocked = state.RightSide>proximityThreshold;
 
  if (isFrontBlocked && isLeftBlocked && isRightBlocked){
    return surrounded;
  }
 
  if (isFrontBlocked){
    return obstacleFront;
  }
 
  if (isLeftBlocked){
    return obstacleLeft;  
  }
 
  if (isRightBlocked){
    return obstacleRight;
  }
  else{
    return pathClear;
  }
};

 // Main function for obstacle avoidance, called from movement.cpp when an obstacle is detected for now.
bool obstacleAvoidance(float error) {

  ProximityState state = ReadFilteredProximity();
  enum rotationDirection rotation = getRotationDirection(state);
  enum obstacleState currentSituation = checkEnvironment(state);
  float remainingDistance = error;
  float RotationLog = 0;
  float distanceLog = 0;
 
    switch(currentSituation){
      case obstacleFront:
      oledObstacleAvoidanceInfo("Obstacle Avoidance", 0);
      //Turning right
      if (rotation == right){
        turnSensorReset();
        turnSensorRecalibrate();
        if (!turnUntilSideDetected(
                TurnDirection::Right,
                rotation,
                RotationLog)) {
          return false;
        }
        turnByDirection(TurnDirection::Stop , 0);
        RotationLog = getSignedRotationAngle(rotation);
        oledObstacleAvoidanceInfo("Stopped at", fabsf(RotationLog));

        // Start a fresh heading reference so the drive correction holds the
        // direction reached by the obstacle-avoidance turn.
        turnSensorReset();
        resetEncoders();
        while (checkEnvironment(ReadFilteredProximity()) == obstacleLeft){
            driveWithHeadingCorrectionContinuous(speed);
            delay(5);
            oledObstacleAvoidanceInfo("Driving forward", getDistance());
            if (checkEnvironment(ReadFilteredProximity()) == pathClear){
              break;
            };
          }
        stopMotors();
        distanceLog = getDistance();
        oledObstacleAvoidanceInfo("Distance", distanceLog);
        oledObstacleAvoidanceInfo("Obstacle Avoidance Complete", 0);
      }
      else if (rotation == left){
        turnSensorRecalibrate();
        if (!turnUntilSideDetected(
                TurnDirection::Left,
                rotation,
                RotationLog)) {
          return false;
        }
        turnByDirection(TurnDirection::Stop, 0);
        RotationLog = getSignedRotationAngle(rotation);
        oledObstacleAvoidanceInfo("Stopped at", fabsf(RotationLog));
        // Start a fresh heading reference so the drive correction holds the
        // direction reached by the obstacle-avoidance turn.
        turnSensorReset();
        resetEncoders();
        while (checkEnvironment(ReadFilteredProximity()) == obstacleRight){
            driveWithHeadingCorrectionContinuous(speed);
            delay(5);
            oledObstacleAvoidanceInfo("Driving forward", getDistance());
            if (checkEnvironment(ReadFilteredProximity()) == pathClear){
              break;
            };
          }
        stopMotors();
        distanceLog = getDistance();
        oledObstacleAvoidanceInfo("Distance", distanceLog);
        oledObstacleAvoidanceInfo("Obstacle Avoidance Complete", 0);
      }

      state = ReadFilteredProximity();
      while (state.Front > proximityThresholdFront) {
        stopMotors();
        oledObstacleAvoidanceInfo("Path blocked", 0);
        delay(20);
        state = ReadFilteredProximity();
      }

      // Calculate and execute the turn and drive back to the original path.

      oledObstacleAvoidanceInfo("Returning", 0);
      delay(3000);

      ReturnPathResult returnPathResult =
          calculateReturnPathResult(
              distanceLog,
              RotationLog,
              remainingDistance);
      if (!returnPathResult.valid) {
        stopMotors();
        oledObstacleAvoidanceInfo("Return path error", 0);
        return false;
      }

      turnToAnglePID(
          static_cast<int>(lroundf(returnPathResult.angle)));
      turnSensorReset();
      resetEncoders();
      while (true) {
        float returnError =
            returnPathResult.distance - getDistance();
        if (returnError <= 0.0f) {
          break;
        }

        int command =
            constrain(
                returnError * 8.0f,
                40,
                speed);
        driveWithHeadingCorrection(command, returnError);
        delay(5);
      }
      stopMotors();
      turnToAnglePID(
          static_cast<int>(lroundf(returnPathResult.finalAngle)));

      oledObstacleAvoidanceInfo("Returned to path", 0);
      delay(3000);

      break;
     
      case obstacleLeft:
        // A side-only detection leaves the forward path clear.
        break;
 
      case obstacleRight:
        // A side-only detection leaves the forward path clear.
        break;
 
      case surrounded:
        stopMotors();
        oledObstacleAvoidanceInfo("Path blocked", 0);
        while (state.Front > proximityThresholdFront) {
          delay(20);
          state = ReadFilteredProximity();
        }
        break;
      case pathClear:
        // No obstacles detected, continue with global navigation
        break;
      }
      return true;
    }