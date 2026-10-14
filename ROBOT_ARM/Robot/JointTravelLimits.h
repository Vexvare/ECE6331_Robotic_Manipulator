#pragma once

#include "RobotConfig.h"

// Temporary physical holding-torque guard. The elbow lost effective
// holding/engagement around -133.8 degrees and had prior trouble near -125.
// -110 is a conservative *trial* lower limit, NOT a calibrated physical stop.
// This supplements CAL[] and deliberately does not change servo pulse mapping.
static inline float safeJointMinDeg(uint8_t joint)
{
    const float configured = CAL[joint].minDeg;
    if (joint == J_ELBOW && configured < -110.0f)
        return -110.0f;
    return configured;
}
