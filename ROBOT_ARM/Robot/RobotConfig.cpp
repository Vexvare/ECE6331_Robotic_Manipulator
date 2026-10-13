#include "RobotConfig.h"

// ==================================================================
// JOINT DEFINITIONS
// ==================================================================




// PCA9685 channel assignments.
// Logical order is:
// base, shoulder, elbow, wrist yaw, wrist roll
//
const uint8_t JOINT_CHANNEL[JOINT_COUNT] =
{
    5,   // Base
    4,   // Shoulder / J4
    3,   // Elbow    / J3
    2,   // Wrist yaw / J2
    14   // Wrist roll / J1
};

const uint8_t GRIPPER_CHANNEL = 15;


const char *JOINT_NAME[JOINT_COUNT] =
{
    "base",
    "shoulder",
    "elbow",
    "wrist yaw",
    "wrist roll"
};


// ==================================================================
// CALIBRATION
// ==================================================================




/*
    Order:

    Base
    Shoulder / J4
    Elbow    / J3
    Wrist yaw / J2
    Wrist roll / J1
*/

const Calibration CAL[JOINT_COUNT] =
{
    { 900, 1825, 2850,  -90.0f,   90.0f, +1 },  // Base
    {1000, 1950, 2700,  -90.0f,   90.0f, +1 },  // Shoulder
    { 400, 1800, 2850, -135.0f,  135.0f, -1 },  // Elbow
    { 400, 1250, 2800, -125.0f,  125.0f, -1 },  // Wrist yaw
    { 550, 1300, 3000,  -90.0f,    90.0f, +1 }   // Wrist roll
};


// ==================================================================
// GRIPPER CALIBRATION
// ==================================================================
const int GRIPPER_MIN_US    = 1000;
const int GRIPPER_MAX_US    = 1700;
const int GRIPPER_OPEN_US   = 1200;
const int GRIPPER_CENTER_US = 1500;
const int GRIPPER_CLOSE_US  = 1650;

