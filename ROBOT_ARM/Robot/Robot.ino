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
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "Display.h"

// ==================================================================
// CORE POSE/SAFETY API
// ==================================================================

Pose getCurrentPose();
bool poseWithinJointLimits(const Pose &pose, bool report);
bool geometricCollision(const Pose &pose, bool report);
bool poseIsSafe(const Pose &pose, bool report);

// ==================================================================
// ANGLE <-> SERVO PULSE CONVERSION
// ==================================================================

// ==================================================================
// GET CURRENT COMMANDED POSE
// ==================================================================

Pose getCurrentPose()
{
    Pose pose;

    for (uint8_t i = 0; i < JOINT_COUNT; ++i)
    {
        pose.deg[i] =
            pulseToAngle(
                i,
                currentUs[i]
            );
    }
    return pose;
}

// ==================================================================
// SAFETY: JOINT LIMITS
// ==================================================================

bool poseWithinJointLimits(
    const Pose &pose,
    bool report
)
{
    for (uint8_t i = 0; i < JOINT_COUNT; ++i)
    {
        float angle = pose.deg[i];


        if (!isfinite(angle))
        {
            if (report)
            {
                Serial.print(F("SAFETY: invalid angle for "));
                Serial.println(JOINT_NAME[i]);
            }

            return false;
        }


        if (
            angle < CAL[i].minDeg ||
            angle > CAL[i].maxDeg
        )
        {
            if (report)
            {
                Serial.print(F("SAFETY: "));
                Serial.print(JOINT_NAME[i]);

                Serial.print(F(" angle "));
                Serial.print(angle, 1);

                Serial.print(F(" outside ["));
                Serial.print(CAL[i].minDeg, 1);

                Serial.print(F(", "));
                Serial.print(CAL[i].maxDeg, 1);

                Serial.println(F("]"));
            }

            return false;
        }
    }


    return true;
}


// ==================================================================
// GEOMETRIC COLLISION DETECTION
// ==================================================================

bool geometricCollision(
    const Pose &pose,
    bool report
)
{
    /*
    ================================================================

        GEOMETRIC COLLISION MODEL NOT YET CONFIGURED.

        DO NOT REMOVE THIS FUNCTION.

        This is where the actual robot geometry will go next.

        We need:

            - Base frame location
            - Joint-axis locations
            - Link lengths
            - DH parameters
            - Physical link radii / thicknesses
            - Gripper dimensions
            - Table height relative to base

        Once those are entered, this function will:

            1. Compute forward kinematics.
            2. Obtain XYZ positions of all joints.
            3. Represent links as capsules.
            4. Detect link-vs-link collisions.
            5. Detect link-vs-table collisions.
            6. Eventually detect held-object collisions.

        For NOW:

            return false;

        means:

            "No geometric collision was detected because no
             geometric model is configured."

        Joint-limit detection IS active elsewhere.

    ================================================================
    */

    (void)pose;
    (void)report;

    return false;
}


// ==================================================================

bool poseIsSafe(
    const Pose &pose,
    bool report
)
{
    if (!poseWithinJointLimits(pose, report))
        return false;


    if (geometricCollision(pose, report))
    {
        if (report)
            Serial.println(F("SAFETY: geometric collision predicted."));

        return false;
    }


    return true;
}


// Motion planning, trajectory execution, and gripper interpolation are
// implemented in MotionPlanner.cpp.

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
