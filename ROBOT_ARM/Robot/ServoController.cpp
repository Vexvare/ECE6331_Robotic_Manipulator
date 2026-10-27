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
    // J3's raw pulses are bounded by CAL[J_ELBOW] (803..2813us).
    // IMPORTANT: this is an electrical/software range check, NOT a
    // J3/J4 collision check; do not use with automatic movement yet.
    pwm.writeMicroseconds(JOINT_CHANNEL[joint], pulseUs);
}

void writeGripperPulse(int pulseUs)
{
    if (pulseUs < GRIPPER_MIN_US) pulseUs = GRIPPER_MIN_US;
    if (pulseUs > GRIPPER_MAX_US) pulseUs = GRIPPER_MAX_US;
    pwm.writeMicroseconds(GRIPPER_CHANNEL, pulseUs);
}


// ==================================================================
// PHYSICAL-ANGLE CALIBRATION: BASE, SHOULDER, ELBOW
// ==================================================================
// Reuse piecewise-linear interpolation for J1/J2; J3 uses descending
// PWM anchors since positive J3 angle corresponds to smaller pulse width.
// The J3 -90 endpoint is mathematical extrapolation, not verified travel.
// DH angular offsets are separate from physical joint angle calibration.
template <typename Point>
static int physicalAngleToPulse(const Point *points, uint8_t count,
                                const Calibration &c, float angle)
{
    if (!isfinite(angle)) return c.zeroUs;
    if (angle <= c.minDeg) return c.minUs;
    if (angle >= c.maxDeg) return c.maxUs;
    for (uint8_t i = 1; i < count; ++i)
    {
        const Point &a = points[i - 1];
        const Point &b = points[i];
        if (angle <= b.physicalDeg)
        {
            const float t = (angle - a.physicalDeg) /
                            (b.physicalDeg - a.physicalDeg);
            int pulse = (int)roundf(a.pulseUs + t * (b.pulseUs - a.pulseUs));
            if (pulse < c.minUs) pulse = c.minUs;
            if (pulse > c.maxUs) pulse = c.maxUs;
            return pulse;
        }
    }
    return c.maxUs;
}

template <typename Point>
static float pulseToPhysicalAngle(const Point *points, uint8_t count,
                                  const Calibration &c, int pulse)
{
    if (pulse <= c.minUs) return c.minDeg;
    if (pulse >= c.maxUs) return c.maxDeg;
    for (uint8_t i = 1; i < count; ++i)
    {
        const Point &a = points[i - 1];
        const Point &b = points[i];
        if (pulse <= b.pulseUs)
        {
            const float t = float(pulse - a.pulseUs) /
                            float(b.pulseUs - a.pulseUs);
            return a.physicalDeg + t * (b.physicalDeg - a.physicalDeg);
        }
    }
    return c.maxDeg;
}

// Elbow points have DECREASING pulses with INCREASING angle.
// J3 nominal range is [-90,+90]; -90 pulse is ESTIMATED and unverified.
// Mechanical board interference depends on J4 ABSOLUTE WORLD orientation;
// it cannot be enforced as a simple J4 command threshold at present.
static int elbowPhysicalAngleToPulse(float angle)
{
    const Calibration &c = CAL[J_ELBOW];
    if (!isfinite(angle)) return c.zeroUs;
    if (angle < c.minDeg) angle = c.minDeg;
    if (angle > c.maxDeg) angle = c.maxDeg;

    for (uint8_t i = 1; i < ELBOW_CAL_POINT_COUNT; ++i)
    {
        const ElbowCalibrationPoint &a = ELBOW_CAL_POINTS[i - 1];
        const ElbowCalibrationPoint &b = ELBOW_CAL_POINTS[i];
        if (angle <= b.physicalDeg)
        {
            const float fraction = (angle - a.physicalDeg) /
                                   (b.physicalDeg - a.physicalDeg);
            int pulse = (int)roundf(a.pulseUs +
                            fraction * (b.pulseUs - a.pulseUs));
            if (pulse < c.minUs) pulse = c.minUs;
            if (pulse > c.maxUs) pulse = c.maxUs;
            return pulse;
        }
    }
    return c.minUs;
}

static float elbowPulseToPhysicalAngle(int pulse)
{
    const Calibration &c = CAL[J_ELBOW];
    if (pulse >= c.maxUs) return c.minDeg;
    if (pulse <= c.minUs) return c.maxDeg;
    for (uint8_t i = 1; i < ELBOW_CAL_POINT_COUNT; ++i)
    {
        const ElbowCalibrationPoint &a = ELBOW_CAL_POINTS[i - 1];
        const ElbowCalibrationPoint &b = ELBOW_CAL_POINTS[i];
        if (pulse >= b.pulseUs)
        {
            const float fraction = float(pulse - a.pulseUs) /
                                   float(b.pulseUs - a.pulseUs);
            return a.physicalDeg + fraction *
                   (b.physicalDeg - a.physicalDeg);
        }
    }
    return c.maxDeg;
}

int angleToPulse(uint8_t joint, float angle)
{
    if (joint >= JOINT_COUNT)
        return 1500;
    if (joint == J_BASE)
        return physicalAngleToPulse(BASE_CAL_POINTS, BASE_CAL_POINT_COUNT,
                                    CAL[J_BASE], angle);
    if (joint == J_SHOULDER)
        return physicalAngleToPulse(SHOULDER_CAL_POINTS,
                                    SHOULDER_CAL_POINT_COUNT,
                                    CAL[J_SHOULDER], angle);
    if (joint == J_ELBOW)
        return elbowPhysicalAngleToPulse(angle);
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
    if (joint == J_BASE)
        return pulseToPhysicalAngle(BASE_CAL_POINTS, BASE_CAL_POINT_COUNT,
                                    CAL[J_BASE], pulse);
    if (joint == J_SHOULDER)
        return pulseToPhysicalAngle(SHOULDER_CAL_POINTS,
                                    SHOULDER_CAL_POINT_COUNT,
                                    CAL[J_SHOULDER], pulse);
    if (joint == J_ELBOW)
        return elbowPulseToPhysicalAngle(pulse);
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


