/*
====================================================================
  5-DOF ROBOT ARM CONTROLLER
  Arduino Mega 2560 + PCA9685

  PCA9685 channels:
      CH15 = Gripper
      CH14 = Wrist Roll / J1
      CH2 = Wrist Yaw  / J2
      CH3 = Elbow      / J3
      CH4 = Shoulder   / J4
      CH5 = Base       / J5

  Logical joint order used throughout software:

      [0] Base
      [1] Shoulder
      [2] Elbow
      [3] Wrist Yaw
      [4] Wrist Roll

  Positive joint angle:
      CCW when viewed along that joint's +Z axis.

  MAJOR FEATURES
  ------------------------------------------------------------------
  - Synchronized multi-joint movement
  - Quintic S-curve interpolation
  - Velocity limits
  - Acceleration limits
  - Trajectory preflight checking
  - Joint-limit checking
  - Emergency stop during motion
  - Smooth gripper motion
  - Explicit robot state machine
  - Fixed serial input buffer (no Arduino String fragmentation)
  - Teach/store pickup and drop poses
  - Single-joint jogging
  - Arbitrary full-pose movement
  - Collision-detection framework ready for FK/DH geometry

  IMPORTANT:
  ------------------------------------------------------------------
  This robot has no encoder feedback.

  "Current position" therefore means:
      LAST COMMANDED POSITION

  not necessarily:
      ACTUAL PHYSICAL POSITION

====================================================================
*/

#include "RobotConfig.h"
#include "ServoController.h"
#include "MotionPlanner.h"
#include "ArmController.h"
#include "CommandHandler.h"
#include "Safety.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "Display.h"

// ==================================================================
// SETUP
// ==================================================================

void setup()
{
    Serial.begin(9600);
    delay(2000);
    beginServoController();
    delay(500);
    Serial.println();
    initializeDisplay();
    updateDisplay(true);
    Serial.println(
        F("5-DOF robot arm controller ready.")
    );
    Serial.println(
        F("PCA9685 address: 0x40")
    );
    Serial.println(
        F("No motion occurs automatically on boot.")
    );
    Serial.println();
    Serial.println(
        F("Place arm reasonably near its calibrated")
    );
    Serial.println(
        F("center pose, clear the workspace, then type I.")
    );
    Serial.println();
    Serial.println(
        F("NOTE: geometric collision model is not")
    );
    Serial.println(
        F("configured yet. Joint-limit safety IS active.")
    );


    printMenu();
}


// ==================================================================
// MAIN LOOP
// ==================================================================

void loop()
{
    updateDisplay();
    serviceSerialCommands();
}
