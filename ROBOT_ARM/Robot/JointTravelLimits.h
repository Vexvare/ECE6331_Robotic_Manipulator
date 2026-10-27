#pragma once
#include "RobotConfig.h"

// J3 is now configured to the requested nominal physical relative
// joint range [-90,+90] in CAL[]. The earlier -40 degree guard is removed.
// WARNING: nominal joint limits DO NOT PREVENT ARM SELF-COLLISION.
// J3 extreme-negative poses are only clear with a suitable J4 configuration.
// The observed ~150-degree J4 constraint was measured as an outgoing-link
// WORLD-VERTICAL bearing, not as a J4 joint-relative / servo-command angle.
// Until J4 is calibrated and the pairwise collision check is implemented,
// do not run automatic trajectories or unverified extreme movements.
static inline float safeJointMinDeg(uint8_t joint)
{
    return CAL[joint].minDeg;
}
