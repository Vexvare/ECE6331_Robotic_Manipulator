#pragma once
#include <Arduino.h>

// Five revolute joints, indexed base -> wrist.
enum JointIndex : uint8_t
{
    J_BASE = 0,
    J_SHOULDER,
    J_ELBOW,
    J_WRIST_YAW,
    J_WRIST_ROLL,
    JOINT_COUNT
};

struct Calibration
{
    int minUs;
    int zeroUs;
    int maxUs;
    float minDeg;
    float maxDeg;

    /*
       +1:
       increasing pulse width corresponds to +CCW

       -1:
       decreasing pulse width corresponds to +CCW
    */
    int8_t ccwSign;
};

extern const uint8_t JOINT_CHANNEL[JOINT_COUNT];
extern const uint8_t GRIPPER_CHANNEL;
extern const char *JOINT_NAME[JOINT_COUNT];
extern const Calibration CAL[JOINT_COUNT];

extern const int GRIPPER_MIN_US;
extern const int GRIPPER_MAX_US;
extern const int GRIPPER_OPEN_US;
extern const int GRIPPER_CENTER_US;
extern const int GRIPPER_CLOSE_US;
