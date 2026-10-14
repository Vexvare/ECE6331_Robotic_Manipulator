#pragma once
#include "MotionPlanner.h"

// Experimental model, centimeters relative to graph-paper origin.
// The tool point is the center between the gripper jaws.
struct CartesianPoint { float x, y, z; };
struct IKCandidate { Pose pose; float errorCm; };

// Diagnostic FK: multi-anchor residual correction plus raw DH comparison.
CartesianPoint rawForwardKinematics(const Pose &pose);
// Nearest-anchor coverage in [0,1]; NOT a guarantee of physical accuracy.
float localCalibrationWeight(const Pose &pose);
// Current calibration is preliminary, not safety-rated.
CartesianPoint forwardKinematics(const Pose &pose);
// Diagnostic IK only: DOES NOT MOVE SERVOS. Returns at most 4 distinct candidates.
uint8_t inverseKinematics(const CartesianPoint &target, IKCandidate *out, uint8_t capacity);
bool pointOnGraph(const CartesianPoint &target);

// Model tool axis (the final DH +Z direction), expressed in graph axes.
// Approximate only: physical jaw pointing direction is not yet calibrated.
struct ToolAxis { float x, y, z; };
ToolAxis predictedToolAxis(const Pose &pose);
