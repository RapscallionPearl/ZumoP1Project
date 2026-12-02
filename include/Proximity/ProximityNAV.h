#pragma once
// Runs the interactive proximity display using the processed state supplied by ProximitySteering.h.
// Exits when Button A is pressed.

void proximityTest();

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