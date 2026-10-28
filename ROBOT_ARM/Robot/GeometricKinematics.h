#pragma once

#include <stddef.h>

// Stage 1: read-only geometry for the BASE, SHOULDER, ELBOW, and J4 AXIS CENTER.
//
// All positions use millimeters and the measured world reference frame:
//   Shoulder = (0, -10, 115) mm.
//   J1=0: the elbow link bends into -world-X when physical J2 increases.
//   J1 positive: +X_world rotates toward +Y_world.
//   J2=0: shoulder-to-elbow link points straight up.
//   J3=0: outgoing link continues in the same direction as shoulder link.
// The nominal elbow-to-J4-axis distance of 99 mm is from the ORIGINAL
// DH table and remains to be verified on hardware.
//
// NO servo/PCA9685 calls exist in this module.

namespace GeometricKinematics {

struct Point3 {
    float xMm;
    float yMm;
    float zMm;
};

struct Angles3 {
    float baseDeg;
    float shoulderDeg;
    float elbowDeg;
};

struct RangeDeg {
    float minDeg;
    float maxDeg;
};

struct Limits3 {
    RangeDeg base;
    RangeDeg shoulder;
    RangeDeg elbow;
};

// Returns the center of J4's rotation axis (the wrist center for the
// first three joints), NOT the gripper jaw center/tool-center point.
Point3 forwardWristCenter(const Angles3 &q);

// Returns 0..4 geometrically valid configurations satisfying these limits.
// Branches: two base-plane choices x two elbow-up/down solutions.
// The result count may be lower after deduplicating singular configurations.
// The destination is the CENTER of J4, NOT the gripper's tool point.
size_t inverseWristCenter(const Point3 &wristCenter,
                          const Limits3 &limits,
                          Angles3 out[4]);

// Straight-line shoulder-to-wrist distance in mm, called Rxy by the user.
float shoulderToWristDistance(const Point3 &wristCenter);

} // namespace GeometricKinematics

// Stage 2: read-only forward/inverse kinematics to the on-axis TOOL TIP.
// J4->J5 = 60 mm and J5->tip = 100 mm on the same axis, through J4.
// Physical J4 zero convention: its axis aligns with the outgoing elbow link.
// This is a provisional measurement, NOT a verified PWM calibration.
// J5 roll does not affect the position of a tip on its roll axis.

namespace GeometricKinematics {

struct Angles4 {
    float baseDeg;
    float shoulderDeg;
    float elbowDeg;
    float wristPitchDeg;
};

struct Limits4 {
    RangeDeg base;
    RangeDeg shoulder;
    RangeDeg elbow;
    RangeDeg wristPitch;
};

// Signed pitch of the J5 roll/tool axis, relative to world vertical in the
// arm's radial plane. Positive pitch turns toward -X when J1=0.
float toolPitchDeg(const Angles4 &q);

// World-frame unit vector from J4 toward the tool tip.
Point3 toolAxisDirection(const Angles4 &q);

// Center of the J5 roll axis, 60 mm from the J4 pitch-rotation center.
Point3 forwardJ5Center(const Angles4 &q);

// Tool TIP position, 160 mm from the J4 pitch center along the roll axis.
// This is not necessarily the center of the gripping surface/jaw midpoint.
Point3 forwardTip(const Angles4 &q);

// Invert a desired tip position AND an absolute tool pitch in degrees.
// Returns at most four distinct (J1, J2, J3, J4) physical-angle solutions.
// J5 roll is intentionally unspecified; it does not change on-axis tip XYZ.
// Analytic geometry ONLY: no collision, servo, or hardware feedback checks.
size_t inverseTipWithPitch(const Point3 &tip,
                           float desiredToolPitchDeg,
                           const Limits4 &limits,
                           Angles4 out[4]);

} // namespace GeometricKinematics
