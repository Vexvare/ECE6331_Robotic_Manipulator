#pragma once
#include "GeometricKinematics.h"

// Executes analytic IK for a desired tool TIP XYZ (world mm) and tool pitch
// (degrees relative to world vertical). Uses the configured servo calibration.
// J5 roll and gripper are left unchanged. True only if movement completes.
bool geometricIKMove(const GeometricKinematics::Point3 &tipMm,
                     float toolPitchDeg);

// Move a selected joint pose using the same fast synchronized PWM interpolator.
// Preserves existing joint-limit checks and serial X abort.
struct Pose;
bool geometricMovePoseFast(const Pose &goal);

// Four-waypoint, moving, analytic-IK demonstration. Uses the same executor.
bool geometricIKDemo();
