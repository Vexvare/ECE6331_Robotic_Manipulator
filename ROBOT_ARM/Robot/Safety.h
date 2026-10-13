#pragma once

#include "MotionPlanner.h"

// All poses and position reports use the LAST COMMANDED servo position.
// There is no encoder feedback on the robot.
Pose getCurrentPose();
bool poseWithinJointLimits(const Pose &pose, bool report);
bool geometricCollision(const Pose &pose, bool report);
bool poseIsSafe(const Pose &pose, bool report);
