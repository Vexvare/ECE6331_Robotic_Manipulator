#pragma once
#include "RobotConfig.h"

// PCA9685 low-level interface. Angles are commanded, not measured.
void beginServoController();
void writeJointPulse(uint8_t joint, int pulseUs);
void writeGripperPulse(int pulseUs);
int angleToPulse(uint8_t joint, float angle);
float pulseToAngle(uint8_t joint, int pulse);
