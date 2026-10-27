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

// Joint 1 (base) physical angle -> PWM calibration anchors.
// Increasing physical angle corresponds to increasing pulse width.
// Points outside the operating limits in CAL[J_BASE] are retained only
// as historical observations; ServoController enforces those limits.
struct BaseCalibrationPoint
{
    float physicalDeg;
    int pulseUs;
};
extern const BaseCalibrationPoint BASE_CAL_POINTS[];
extern const uint8_t BASE_CAL_POINT_COUNT;

// Joint 2: protractor-measured physical angle -> PWM calibration anchors.
struct ShoulderCalibrationPoint
{
    float physicalDeg;
    int pulseUs;
};
extern const ShoulderCalibrationPoint SHOULDER_CAL_POINTS[];
extern const uint8_t SHOULDER_CAL_POINT_COUNT;

// Joint 3: approximate relative elbow angle -> PWM, decreasing pulses.
struct ElbowCalibrationPoint
{
    float physicalDeg;
    int pulseUs;
};
extern const ElbowCalibrationPoint ELBOW_CAL_POINTS[];
extern const uint8_t ELBOW_CAL_POINT_COUNT;

extern const int GRIPPER_MIN_US;
extern const int GRIPPER_MAX_US;
extern const int GRIPPER_OPEN_US;
extern const int GRIPPER_CENTER_US;
extern const int GRIPPER_CLOSE_US;
