#include <Arduino.h>
#include <Zumo32U4.h>
#include "proximity/ProximityNAV.h"



void obstacleAvoidance(){
while (frontLeft < 3 || frontRight < 3){
  int case = 0;
  while (frontLeft < 3 && leftWithLeftLeds < 3 || leftWithRightLeds < 3){
    int case = 1;
  }

  while (frontRight < 3 && rightWithLeftLeds < 3 || rightWithRightLeds < 3){
    int case = 0;
  }  

    {
    case 0: // local navigation - sensor udslag foran eller H, kører V 
      readProximitySensors();
      hugLeft();
      updateNAV();
      case = 0;
      break;

    case 1: // local navigation - sensor udslag V, kører H
      readProximitySensors();
      hugRight();
      updateNAV();
      case = 0;
      break;

    case 2: // local navigation - sensor udslag ALLE, reverse
      readProximitySensors();
      reverse();
      turnLeft();
      forward();
      turnRight();
      updateNAV();
      case = 0;
      break;
  }
}
}


// forslag til løsning 

/*
int navigation = 0;


bool frontObstacle = (frontLeft > 3 || frontRight > 3);
bool leftSide      = (leftWithLeftLeds > 3 || leftWithRightLeds > 3);
bool rightSide     = (rightWithLeftLeds > 3 || rightWithRightLeds > 3);

bool leftObstacle  = (frontLeft > 3) && leftSide;
bool rightObstacle = (frontRight > 3) && rightSide;


void hugRight() {
  const int baseSpeed = 150;
  const int turnSpeed = 100;

  // 1. Obstacle directly ahead -> turn left to keep it on the right side
  if (frontLeft > 3 || frontRight > 3) {
    motors.setSpeeds(-turnSpeed, turnSpeed); // Pivot left
  }
  // 2. Too close to the obstacle on the right -> veer slightly left
  else if (rightWithRightLeds > 4) {
    motors.setSpeeds(baseSpeed - 40, baseSpeed + 40);
  }
  // 3. Sweet spot (reading 3 or 4) -> drive straight along the obstacle
  else if (rightWithRightLeds >= 3) {
    motors.setSpeeds(baseSpeed, baseSpeed);
  }
  // 4. Obstacle is too far or curving away -> veer right to re-acquire it
  else {
    motors.setSpeeds(baseSpeed + 50, baseSpeed - 50);
  }
}

void hugLeft() {
  const int baseSpeed = 150;
  const int turnSpeed = 100;

  // 1. Obstacle directly ahead -> turn right to keep it on the left side
  if (frontLeft > 3 || frontRight > 3) {
    motors.setSpeeds(turnSpeed, -turnSpeed); // Pivot right
  }
  // 2. Too close to the obstacle on the left -> veer slightly right
  else if (leftWithLeftLeds > 4) {
    motors.setSpeeds(baseSpeed + 40, baseSpeed - 40);
  }
  // 3. Sweet spot (reading 3 or 4) -> drive straight along the obstacle
  else if (leftWithLeftLeds >= 3) {
    motors.setSpeeds(baseSpeed, baseSpeed);
  }
  // 4. Obstacle is too far or curving away -> veer left to re-acquire it
  else {
    motors.setSpeeds(baseSpeed - 50, baseSpeed + 50);
  }
}


void updateNavigation() {
  readProximitySensors();

  // 1. Both sides blocked -> escape maneuver
  if (leftObstacle && rightObstacle) {
    navigation = 3;
  }
  // 2. Obstacle on front-left -> keep it on the left side
  else if (leftObstacle) {
    navigation = 1;
  }
  // 3. Obstacle on front-right -> keep it on the right side
  else if (rightObstacle) {
    navigation = 2;
  }
  // 4. Obstacle directly ahead -> default to hugging left (pivots right)
  else if (frontObstacle) {
    navigation = 1;
  }
  // 5. Front is clear, but keep hugging if the wall is still beside us
  else if (navigation == 1 && leftSide) {
    navigation = 1;
  }
  else if (navigation == 2 && rightSide) {
    navigation = 2;
  }
  // 6. Front and active side are clear -> return to global navigation
  else {
    navigation = 0;
  }

  switch (navigation) {
    case 0: // Global navigation
      globalNavigation();
      break;

    case 1: // Local navigation - obstacle on left (or front)
      hugLeft();
      break;

    case 2: // Local navigation - obstacle on right
      hugRight();
      break;

    case 3: // Local navigation - obstacle on both sides
      reverse();
      turnLeft();
      forward();
      turnRight();
      break;
  }

  updateNAV();
}
*/