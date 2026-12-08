#include <Arduino.h>
#include <Zumo32U4.h>
#include "proximity/ProximityNAV.h"
#include "proximity/ProximitySteering.h"
#include "mainSystem.h"
#include "NavSystem/Navigation.h"


/*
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


int navigation = 0;

// bool states for retninger - forslag vor hver side har sin egen bool state, så man kan kontrollere om der er forhindringer på den side.
bool frontObstacle = (frontLeft > 3 || frontRight > 3);
bool leftSide      = (leftWithLeftLeds > 3 || leftWithRightLeds > 3);
bool rightSide     = (rightWithLeftLeds > 3 || rightWithRightLeds > 3);

bool leftObstacle  = (frontLeft > 3) && leftSide;
bool rightObstacle = (frontRight > 3) && rightSide;


// funktion til at dreje mod højre så længe der er en forhindring til højre, så den kan følge forhindringen rundt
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

// funktion til at dreje mod venstre så længe der er en forhindring til venstre, så den kan følge forhindringen rundt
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

// funktion der afgøre hvilken del der skal køres 
void updateNavigation() {
  readProximitySensors();

  // 1. Both sides blocked -> escape maneuver
  if (leftObstacle && rightObstacle) {
    navigation = 3; // Escape maneuver: reverse, turn left, forward, turn right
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

  //den som kører navigationen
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

// -------------------------------------------------------------------------------------
// nikil løsningsforslag - ikke testet

 
enum obstacleState{
  pathClear = 0,
  obstacleFront = 1,
  obstacleLeft = 2,
  obstacleRight = 3,
  surrounded = 4,
};
 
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
 
void obstacleAvoidance() {
  ProximityState state = ReadFilteredProximity();
  enum obstacleState currentSituation = checkEnvironment(state);
 
    switch(currentSituation){
      case obstacleFront:
        // Record the interrupted drive progress before the front-obstacle case takes control.
        navigationRecordObstacleProgress();
        pauseForProximity();
        // Save any encoder progress made by the case before normal navigation resumes.
        navigationRecordObstacleProgress();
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
        // Record the interrupted drive progress before the left-obstacle case takes control.
        navigationRecordObstacleProgress();
        pauseForProximity();
        // Save any encoder progress made by the case before normal navigation resumes.
        navigationRecordObstacleProgress();
        // var osbstacle front True lige før?, så kør ligeud indtil obstacle left er væk, så returner til global navigation
        // var osbstacle front !True lige før så kør ligeud
        // hugRight();
        break;
 
      case obstacleRight:
        // Record the interrupted drive progress before the right-obstacle case takes control.
        navigationRecordObstacleProgress();
        pauseForProximity();
        // Save any encoder progress made by the case before normal navigation resumes.
        navigationRecordObstacleProgress();
        // var osbstacle front True lige før?, så kør ligeud indtil obstacle right er væk, så returner til global navigation
        // var osbstacle front !True lige før så kør ligeud
        // hugLeft();
        break;
 
      case surrounded:
        // Record the interrupted drive progress before the surrounded-obstacle case takes control.
        navigationRecordObstacleProgress();
        pauseForProximity();
        // Save any encoder progress made by the case before normal navigation resumes.
        navigationRecordObstacleProgress();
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