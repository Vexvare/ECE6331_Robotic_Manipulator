#pragma once
#include "RobotConfig.h"

// A joint-space pose, ordered Base, Shoulder, Elbow, Wrist Yaw, Wrist Roll.
struct Pose
{
    float deg[JOINT_COUNT];
};

// Existing synchronous motion API; all positions are COMMANDS, not feedback.
float smoothStep5(float t);
Pose interpolatePose(const Pose &start, const Pose &target, float progress);
unsigned long calculateTrajectoryDuration(const Pose &start, const Pose &target);
bool trajectoryIsSafe(const Pose &start, const Pose &target, unsigned long durationMs);
bool emergencyStopRequested();
bool waitUntil(unsigned long targetTime);
bool movePose(const Pose &target);
bool moveJointToAngle(uint8_t joint, float degrees);
void moveGripper(int targetUs);
