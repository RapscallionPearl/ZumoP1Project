#include "globals.h"

Zumo32U4Encoders encoders;
Zumo32U4IMU imu;
Zumo32U4OLED oled;
Zumo32U4ButtonA buttonA;
Zumo32U4ButtonB buttonB;
Zumo32U4ButtonC buttonC;
Zumo32U4Motors motors;
Zumo32U4ProximitySensors proximitySensors;

void countdown();

void setup()
{
    Serial.begin(115200);

    display2lines("Zumo", "Starting");

    gyroSetup();

    display2lines("Cal", "Complete ");

    delay(500);
}

void loop() {
  // put your main code here, to run repeatedly:

  displayclearprintToLED("starting", "Route");
  countdown();
  runPlannedRute();
  displayclearprintToLED("Route", "Complete");
  displayclearprintToLED("starting", "again");
  


  /*display2lines("button", "A, B ,C");

  if (buttonA.isPressed()) {
    displayclearprintToLED("Button A", "pressed");
    display2lines("Moving", "500 mm");
    countdown();
    moveForward(500.0f);
  }
  if (buttonB.isPressed()) {
    displayclearprintToLED("Button B", "pressed");
    displayclearprintToLED("Proximity", "State");
    displayProximityState();
  }
  if (buttonC.isPressed()) {
    displayclearprintToLED("Button C", "pressed");
    displayclearprintToLED("Running", "Planned Route");
    countdown();
    runPlannedRute();
  }*/
}

// Shows a three-second countdown before the selected movement starts.
void countdown()
{
    display2lines("3","");

    delay(500);

    display2lines("2","");

    delay(500);

    display2lines("1","");

    delay(500);

    display2lines("GO","");

    delay(300);
}