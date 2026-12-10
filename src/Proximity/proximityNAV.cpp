#include <Arduino.h>
#include <Zumo32U4.h>
#include "proximity/ProximityNAV.h"
#include "proximity/ProximitySteering.h"
#include "mainSystem.h"
#include "globals.h"
#include "display.h"
#include "gyro.h"
#include "movement.h"
#include "encoder.h"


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

constexpr uint8_t proximityThresholdFront = 30;
constexpr uint8_t proximityThreshold = 60;


// Herobots turn right when deciding direction to avoid an obstacle.
rotationDirection getRotationDirection(const ProximityState state) {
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
 
obstacleState checkEnvironment(const ProximityState state){
 
  bool isFrontBlocked = state.Front>proximityThresholdFront;
  bool isLeftBlocked = state.LeftSide>proximityThreshold;
  bool isRightBlocked = state.RightSide>proximityThreshold;
 
  while (isFrontBlocked && isLeftBlocked && isRightBlocked){ 
    return surrounded;
  }
 
  while (isFrontBlocked){
    return obstacleFront;
  }
 
  while (isLeftBlocked){
    return obstacleLeft;  
  }
 
  while (isRightBlocked){
    return obstacleRight;
  }
  
  while (!isFrontBlocked && !isLeftBlocked && !isRightBlocked){
    return pathClear;
  }
 
};
 // Main function for obstacle avoidance, called from movement.cpp when an obstacle is detected for now.
void obstacleAvoidance(float dist, float error) {

  ProximityState state = ReadFilteredProximity();
  enum rotationDirection rotation = getRotationDirection(state);
  enum obstacleState currentSituation = checkEnvironment(state);
  float currentMovement = dist;
  float remainingDistance = error;
  float RotationLog = 0;
  float distanceLog = 0;
 
    switch(currentSituation){
      case obstacleFront:
      oledObstacleAvoidanceInfo("Obstacle Avoidance", 0);
      //Turning right
      if (rotation == right){
        oledObstacleAvoidanceInfo("Turning right", RotationLog);
        turnSensorReset();
        turnSensorRecalibrate();
        while (checkEnvironment(ReadFilteredProximity()) == obstacleFront){
          turnByDirection(TurnDirection::Right, 80);
          RotationLog = getTurnAngleInDegrees();
          oledObstacleAvoidanceInfo("Turning right", RotationLog);
          if (checkEnvironment(ReadFilteredProximity()) == obstacleLeft){
            break;
          };
        }
        turnByDirection(TurnDirection::Stop , 0);
        RotationLog = getTurnAngleInDegrees();
        oledObstacleAvoidanceInfo("Stopped at", RotationLog);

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
        break;
      }
      else if (rotation == left){
        //turning left
        oledObstacleAvoidanceInfo("Turning left", 0);
        turnSensorRecalibrate();
        while (checkEnvironment(ReadFilteredProximity()) == obstacleFront){
          turnByDirection(TurnDirection::Left, 80);
          RotationLog = getTurnAngleInDegrees();
          oledObstacleAvoidanceInfo("Turning left", RotationLog);
          if (checkEnvironment(ReadFilteredProximity()) == obstacleRight){
            break;
          };
        }
        turnByDirection(TurnDirection::Stop, 0);
        RotationLog = getTurnAngleInDegrees();
        oledObstacleAvoidanceInfo("Stopped at", RotationLog);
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
        break;
      }

      // TODO: - create a return to target point and original orientation after obstacle avoidance
      // usinh the logged rotation and distance values to return to the original path and orientation.






      // turn until front is clear AND side trigger is active log rotation,
      // then drive forward utill side trigger is no longer active, then log distance.
      // create rotation and distance to return to target point, and  original orientation
      // execute the return movement, and rotation to target point origin.
      // return to global navigation

      // execute movement, turn until proximity sensor front is clear
      // Movement should be turn , then log a movement until side sensor 
      // while sensor ront= true, turn untill Front = !True, then log turn angle and contiinue to distance solving
      // distance solving, should read the side sensors and while the side sensor is =true (side of the obstacle)
      // then it should continue, untill THAT side = !True, then it should log the distance and create a Return to target point.
      // then execute that movement, and return to global navigation

      // ostacle front then turn right, drive 10 cm then turn back towards remaining distance and continue to targetpoint, and turn to 0 angle again

      break;
     
      case obstacleLeft:
        // pauseForProximity();
        // var osbstacle front True lige før?, så kør ligeud indtil obstacle left er væk, så returner til global navigation
        // var osbstacle front !True lige før så kør ligeud
        // hugRight();
        break;
 
      case obstacleRight:
        // pauseForProximity();
        // var osbstacle front True lige før?, så kør ligeud indtil obstacle right er væk, så returner til global navigation
        // var osbstacle front !True lige før så kør ligeud
        // hugLeft();
        break;
 
      case surrounded:
        // pauseForProximity();
        // you be fucked! find way out!
        // This is a last resort, try to get out of the situation
        // by moving in a random direction ?
        // backward();
        break;
      case pathClear:
        // No obstacles detected, continue with global navigation
        break;
      }
    }