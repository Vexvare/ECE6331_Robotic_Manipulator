#include "GeometricMotion.h"
#include "RobotConfig.h"
#include "JointTravelLimits.h"
#include "ServoController.h"
#include "MotionPlanner.h"
#include "ArmController.h"
#include "Safety.h"
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>

// The live servo-pulse state is maintained by ArmController.cpp.
extern int currentUs[JOINT_COUNT];

namespace {
const unsigned long FRAME_MS = 20;        // PCA9685 servo PWM period = 20 ms
const unsigned long MIN_MOVE_MS = 450;    // short moves are still gradual
// Faster than the existing MotionPlanner (especially the shoulder). These
// are commanded speeds, not a statement about the servos' physical capability.
const float MAX_SPEED_DEG_PER_SEC[JOINT_COUNT] = {70.f, 55.f, 70.f, 90.f, 80.f};

bool abortRequested() {
    // During a blocking move, discard other serial input; X/x aborts.
    while (Serial.available() > 0) {
        const char c = (char)Serial.read();
        if (c == 'X' || c == 'x') {
            Serial.println(F("IK move interrupted by X; holding last pulse."));
            return true;
        }
    }
    return false;
}

bool moveFast(const Pose &goal) {
    if (!initialized) {
        Serial.println(F("IKGO: initialize with I first."));
        return false;
    }
    if (!poseWithinJointLimits(goal, true)) return false;

    const Pose start = getCurrentPose();
    int from[JOINT_COUNT];
    int to[JOINT_COUNT];
    float durationMs = (float)MIN_MOVE_MS;

    for (uint8_t i=0; i<JOINT_COUNT; ++i) {
        from[i] = currentUs[i];
        to[i] = angleToPulse(i, goal.deg[i]);
        const float travelDeg = fabsf(goal.deg[i] - start.deg[i]);
        // Cubic ease peak speed is 1.5 * distance / total duration.
        const float necessaryMs = 1500.f * travelDeg / MAX_SPEED_DEG_PER_SEC[i];
        if (necessaryMs > durationMs) durationMs = necessaryMs;
    }
    const unsigned long frames =
        ((unsigned long)ceilf(durationMs / (float)FRAME_MS));
    const unsigned long begin = millis();

    Serial.print(F("IK moving; frames="));
    Serial.println(frames);
    for (unsigned long step=1; step<=frames; ++step) {
        if (abortRequested()) return false;
        const float t = (float)step / (float)frames;
        const float ease = t*t*(3.f-2.f*t); // smooth start/stop

        for (uint8_t j=0; j<JOINT_COUNT; ++j) {
            const int pulse = from[j] +
                (int)roundf((float)(to[j]-from[j]) * ease);
            if (pulse != currentUs[j]) {
                writeJointPulse(j, pulse);
                currentUs[j] = pulse;
            }
        }
        const unsigned long nextTick = begin + step * FRAME_MS;
        while ((long)(millis()-nextTick) < 0) {
            if (abortRequested()) return false;
            delay(1);
        }
    }
    Serial.println(F("IK move complete (angles commanded; no encoders)."));
    return true;
}

GeometricKinematics::Limits4 liveLimits() {
    const GeometricKinematics::Limits4 limits = {
        {safeJointMinDeg(J_BASE), CAL[J_BASE].maxDeg},
        {safeJointMinDeg(J_SHOULDER), CAL[J_SHOULDER].maxDeg},
        {safeJointMinDeg(J_ELBOW), CAL[J_ELBOW].maxDeg},
        {safeJointMinDeg(J_WRIST_YAW), CAL[J_WRIST_YAW].maxDeg}
    };
    return limits;
}
}  // namespace

bool geometricMovePoseFast(const Pose &goal) {
    return moveFast(goal);
}

bool geometricIKMove(const GeometricKinematics::Point3 &tipMm,
                     float toolPitchDeg) {
    if (!initialized || armState != ArmState::IDLE) {
        Serial.println(F("IKGO: requires initialized arm in IDLE state."));
        return false;
    }
    if (!isfinite(tipMm.xMm) || !isfinite(tipMm.yMm) ||
        !isfinite(tipMm.zMm) || !isfinite(toolPitchDeg)) {
        Serial.println(F("IKGO: invalid XYZ or tool pitch."));
        return false;
    }

    GeometricKinematics::Angles4 choices[4] = {};
    const size_t n = GeometricKinematics::inverseTipWithPitch(
        tipMm, toolPitchDeg, liveLimits(), choices);
    if (n == 0) {
        Serial.println(F("IKGO: no geometric solution within J1-J4 limits."));
        return false;
    }

    const Pose current = getCurrentPose();
    Pose best = current; // keep J5 roll unchanged
    float bestCost = 1.0e30f;
    for (size_t k=0; k<n; ++k) {
        Pose p=current;
        p.deg[J_BASE] = choices[k].baseDeg;
        p.deg[J_SHOULDER] = choices[k].shoulderDeg;
        p.deg[J_ELBOW] = choices[k].elbowDeg;
        p.deg[J_WRIST_YAW] = choices[k].wristPitchDeg;
        if (!poseWithinJointLimits(p, false)) continue;
        float cost=0.0f;
        for (uint8_t j=0;j<4;j++) {
            const float d=p.deg[j]-current.deg[j];
            cost += d*d;
        }
        if (cost < bestCost) {bestCost=cost;best=p;}
    }
    if (bestCost >= 1.0e29f) {
        Serial.println(F("IKGO: no usable solution."));
        return false;
    }

    Serial.print(F("IKGO target XYZ mm: "));
    Serial.print(tipMm.xMm,1);Serial.print(' ');
    Serial.print(tipMm.yMm,1);Serial.print(' ');
    Serial.println(tipMm.zMm,1);
    Serial.print(F("Joint commands [J1 J2 J3 J4]: "));
    for (uint8_t j=0;j<4;j++) {
        if (j) Serial.print(' ');
        Serial.print(best.deg[j],1);
    }
    Serial.println();
    return moveFast(best);
}

bool geometricIKDemo() {
    if (!initialized || armState != ArmState::IDLE) {
        Serial.println(F("IKDEMO: initialize with I and use IDLE state."));
        return false;
    }
    // Targets are generated from four nominal joint poses so they are
    // geometrically reachable. We still run IK for EVERY target before moving.
    // J5 is untouched. These are modest angles, not a collision model.
    const GeometricKinematics::Angles4 examples[] = {
        {  0.f, -20.f, -30.f,  0.f },
        { 20.f, -25.f, -20.f, 10.f },
        {-15.f, -15.f, -35.f, 10.f },
        {  0.f, -20.f, -30.f,  0.f }
    };
    for (uint8_t i=0; i<sizeof(examples)/sizeof(examples[0]); ++i) {
        Serial.print(F("IKDEMO stop "));
        Serial.print(i+1);Serial.print('/');
        Serial.println(sizeof(examples)/sizeof(examples[0]));
        if (!geometricIKMove(GeometricKinematics::forwardTip(examples[i]),
                             GeometricKinematics::toolPitchDeg(examples[i]))) {
            Serial.println(F("IKDEMO stopped."));
            return false;
        }
        if (abortRequested()) return false;
        delay(200);
    }
    Serial.println(F("IKDEMO complete."));
    return true;
}
