#include "Safety.h"
#include "ArmController.h"
#include "ServoController.h"
#include "RobotConfig.h"
#include "JointTravelLimits.h"
#include <math.h>

// IMPORTANT: geometricCollision() remains a placeholder, not a functioning
// collision-detection system. Joint endpoint limits are enforced.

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
            angle < safeJointMinDeg(i) ||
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
                Serial.print(safeJointMinDeg(i), 1);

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


