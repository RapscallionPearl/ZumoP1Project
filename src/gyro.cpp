#include "globals.h"


// Internal gyro state.
//The angle is stored in a fixed-point format so that the accumulated value remains precise without using floating-point math.
static uint32_t turnAngle = 0;
static int16_t turnRate = 0;
static int16_t gyroOffset = 0;
static uint32_t gyroLastUpdate = 0;

void gyroSetup() {
  // Initialize the gyro and calibrate it.
    
  // initialise the I2C bus and vonfigure the IMU for rotational sensing.
  Wire.begin();

  imu.init();
  imu.enableDefault();
  imu.configureForTurnSensing();
  
  // tell that calibration is in process
  displayclearprintToLED(" Gyro ", " cal ");
  ledYellow(1);
  delay(5);
  

  // Collect gyro samples while the robot is stationary so the average reading can be removed from future measurements.
  int32_t total = 0;

  for (uint16_t i = 0; i < 1024; i += 1)
  {
      // Wait until the IMU has produced a new gyro measurement.
      while (!imu.gyroDataReady())
      {
      }

      imu.readGyro();

      total += imu.g.z;

      // Show calibration progress on the display.
      if ((i % 128) == 0)
      {
        displayLinewithvalue("Cal:", i / 128);
      }
  }

  ledYellow(0);

  gyroOffset = total / 1024;

  // Tell the user that calibration finished successfully.
  displayclearprintToLED(" Gyro ", " ok ");

  // Start measuring the turn angle from zero.
  turnSensorReset();
  display2lines(" Gyro ", " ok ");

}

// Clears the accumulated angle and starts a new elapsed-time interval.
void turnSensorReset()
{
    turnAngle = 0;
    gyroLastUpdate = micros();
}

// Reads the latest gyro value and integrates the rotational rate over time to update the accumulated turn angle.
void turnSensorUpdate()
{
    // Wait for and read a fresh gyro measurement.
    while (!imu.gyroDataReady())
    {
    }

    imu.readGyro();

    // Remove the startup-calibrated bias and the manually tuned residual bias.
    turnRate = imu.g.z - gyroOffset - manualGyroBias;

    // Measure the time since the previous update.
    uint32_t now = micros();
    uint32_t dt = now - gyroLastUpdate;

    gyroLastUpdate = now;

    // Multiply angular rate by elapsed time and convert the sensor units into the fixed-point representation used by turnAngle.
    int32_t d =
        static_cast<int32_t>(turnRate) *
        static_cast<int32_t>(dt);

    turnAngle +=
        static_cast<int64_t>(d) *
        14680064LL /
        17578125LL;
    
}

// Returns the current turn angle rounded/truncated to whole degrees.
uint32_t getTurnAngleInDegrees()
{
    turnSensorUpdate();

    return ((static_cast<uint32_t>(turnAngle) >> 16) * 360) >> 16;
}

// Returns the current turn angle as a floating-point value in degrees.
float getTurnAngleDegreesFloat()
{
    turnSensorUpdate();

    return (static_cast<float>(turnAngle) * 45.0f) /
           536870912.0f;
}

// Returns the current turning speed in degrees per second.
float getTurnRateDPS()
{
    turnSensorUpdate();

    return turnRate * 0.07f;
}

// Returns the measured gyro bias used for calibration correction.
int16_t getGyroOffset()
{
    return gyroOffset;
}