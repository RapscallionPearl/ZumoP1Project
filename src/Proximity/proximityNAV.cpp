#include <Arduino.h>
#include <Zumo32U4.h>
#include "proximity/ProximityNAV.h"
#include "proximity/ProximitySteering.h"
#include "mainSystem.h"
#include "globals.h"
#include "gyreo.h"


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
  const uint8_t threshold = 80;
 
  bool isFrontBlocked = state.Front>threshold;
  bool isLeftBlocked = state.LeftSide>threshold;
  bool isRightBlocked = state.RightSide>threshold;
 
  if (isFrontBlocked && isLeftBlocked && isRightBlocked){
    return surrounded;
  }
 
  else if (isFrontBlocked){
    return obstacleFront;
  }
 
  else if (isLeftBlocked){
    return obstacleLeft;  
  }
 
  else if (isRightBlocked){
    return obstacleRight;
  }
  
  else{
    return pathClear;
  }
 
};
 
void obstacleAvoidance(float dist, float error) {
  ProximityState state = ReadFilteredProximity();
  rotationDirection rotation = getRotationDirection(state);
  enum obstacleState currentSituation = checkEnvironment(state);
  float currentMovement = dist;
  float remainingDistance = error;
  float RotationLog = 0;
 
    switch(currentSituation){
      case obstacleFront:

      stopMotors();
      turnSensorReset();

      if (rotation == right){
        // start log of rotation
        // rotate right until front is clear AND left is triggered
        // TODO - ne turn funktion that can turn till paremter says ok.
        // update log of rotation
      }
      else if (rotation == left){
        // start log of rotation
        // rotate left until front is clear AND right is triggered
        // update log of rotation
      }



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




      // pauseForProximity();
      // front obstacle, check if left or right is blocked and turn accordingly
      // forslag fra AI:
      /*if (leftSide && !rightSide){
        hugRight();
      }
      else if (rightSide && !leftSide){
        hugLeft();
      }
      else{
        // both sides are clear, choose a default direction to turn (e.g., left)
        hugLeft();
      }
      */
      // hugRight();
      break;
     
      case obstacleLeft:
        pauseForProximity();
        // var osbstacle front True lige før?, så kør ligeud indtil obstacle left er væk, så returner til global navigation
        // var osbstacle front !True lige før så kør ligeud
        // hugRight();
        break;
 
      case obstacleRight:
        pauseForProximity();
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