#include "ServoController.h"
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

static Adafruit_PWMServoDriver pwm(0x40);

void beginServoController()
{
    Wire.begin();
    pwm.begin();
    pwm.setPWMFreq(50);
}

void writeJointPulse(uint8_t joint, int pulseUs)
{
    if (joint >= JOINT_COUNT) return;
    // Preserve the original controller's calibrated pulse values.
    if (pulseUs < CAL[joint].minUs) pulseUs = CAL[joint].minUs;
    if (pulseUs > CAL[joint].maxUs) pulseUs = CAL[joint].maxUs;
    pwm.writeMicroseconds(JOINT_CHANNEL[joint], pulseUs);
}

void writeGripperPulse(int pulseUs)
{
    if (pulseUs < GRIPPER_MIN_US) pulseUs = GRIPPER_MIN_US;
    if (pulseUs > GRIPPER_MAX_US) pulseUs = GRIPPER_MAX_US;
    pwm.writeMicroseconds(GRIPPER_CHANNEL, pulseUs);
}

int angleToPulse(uint8_t joint, float angle)
{
    if (joint >= JOINT_COUNT)
        return 1500;
    const Calibration &c = CAL[joint];

    if (angle == 0.0f)
        return c.zeroUs;
    int result = c.zeroUs;

    // --------------------------------------------------------------
    // Positive = CCW
    // --------------------------------------------------------------

    if (angle > 0.0f)
    {
        if (c.maxDeg <= 0.0f)
            return c.zeroUs;
        int endPulse;

        if (c.ccwSign > 0)
            endPulse = c.maxUs;
        else
            endPulse = c.minUs;

        result =
            c.zeroUs +
            (int)roundf(
                angle *
                (endPulse - c.zeroUs) /
                c.maxDeg
            );
    }


    // --------------------------------------------------------------
    // Negative = CW
    // --------------------------------------------------------------

    else
    {
        if (c.minDeg >= 0.0f)
            return c.zeroUs;
        int endPulse;

        if (c.ccwSign > 0)
            endPulse = c.minUs;
        else
            endPulse = c.maxUs;
        result =
            c.zeroUs +
            (int)roundf(
                angle *
                (endPulse - c.zeroUs) /
                c.minDeg
            );
    }


    // Final pulse safety clamp.

    if (result < c.minUs)
        result = c.minUs;

    if (result > c.maxUs)
        result = c.maxUs;


    return result;
}


// ==================================================================

float pulseToAngle(uint8_t joint, int pulse)
{
    if (joint >= JOINT_COUNT)
        return 0.0f;
    const Calibration &c = CAL[joint];

    if (pulse == c.zeroUs)
        return 0.0f;

    bool positiveDirection;


    if (c.ccwSign > 0)
        positiveDirection = pulse > c.zeroUs;
    else
        positiveDirection = pulse < c.zeroUs;

    int endPulse;
    float endAngle;

    if (positiveDirection)
    {
        endAngle = c.maxDeg;

        if (c.ccwSign > 0)
            endPulse = c.maxUs;
        else
            endPulse = c.minUs;
    }

    else
    {
        endAngle = c.minDeg;

        if (c.ccwSign > 0)
            endPulse = c.minUs;
        else
            endPulse = c.maxUs;
    }

    if (endPulse == c.zeroUs)
        return 0.0f;
    return
        (float)(pulse - c.zeroUs) *
        endAngle /
        (float)(endPulse - c.zeroUs);
}


