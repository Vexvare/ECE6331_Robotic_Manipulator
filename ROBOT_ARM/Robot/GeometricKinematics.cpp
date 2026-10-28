#include "GeometricKinematics.h"
#include <math.h>

namespace GeometricKinematics {
namespace {
    const float PI_F = 3.14159265358979323846f;
    const float TO_RAD = PI_F / 180.0f;
    const float TO_DEG = 180.0f / PI_F;
    const float SHOULDER_X = 0.0f;
    const float SHOULDER_Y = -10.0f;
    const float SHOULDER_Z = 115.0f;
    const float LINK_SHOULDER_ELBOW = 104.0f;
    const float LINK_ELBOW_J4 = 99.0f; // provisional from original DH

    bool finite(float v) { return isfinite(v); }
    bool inside(float v, const RangeDeg &r) {
        return finite(v) && v >= r.minDeg - 0.001f &&
               v <= r.maxDeg + 0.001f;
    }
    float wrappedDeg(float a) {
        while (a > 180.0f) a -= 360.0f;
        while (a < -180.0f) a += 360.0f;
        return a;
    }
    float clampUnit(float x) {
        return x < -1.0f ? -1.0f : (x > 1.0f ? 1.0f : x);
    }
}

Point3 forwardWristCenter(const Angles3 &q) {
    const float b = q.baseDeg * TO_RAD;
    const float s = q.shoulderDeg * TO_RAD;
    const float e = q.elbowDeg * TO_RAD;
    // Physical link angles are referenced to world vertical.
    const float radial = LINK_SHOULDER_ELBOW * sinf(s) +
                         LINK_ELBOW_J4 * sinf(s + e);
    Point3 result = {
        SHOULDER_X - radial * cosf(b),
        SHOULDER_Y - radial * sinf(b),
        SHOULDER_Z + LINK_SHOULDER_ELBOW * cosf(s) +
                     LINK_ELBOW_J4 * cosf(s + e)
    };
    return result;
}

float shoulderToWristDistance(const Point3 &w) {
    const float dx = w.xMm - SHOULDER_X;
    const float dy = w.yMm - SHOULDER_Y;
    const float dz = w.zMm - SHOULDER_Z;
    return sqrtf(dx*dx + dy*dy + dz*dz);
}

size_t inverseWristCenter(const Point3 &w, const Limits3 &limits,
                          Angles3 out[4]) {
    if (!out || !finite(w.xMm) || !finite(w.yMm) || !finite(w.zMm))
        return 0;

    const float dx = w.xMm - SHOULDER_X;
    const float dy = w.yMm - SHOULDER_Y;
    const float dz = w.zMm - SHOULDER_Z;
    const float planarDistance = hypotf(dx, dy);
    const float Rxy = shoulderToWristDistance(w);  // user convention
    const float cosElbow =
        (Rxy*Rxy - LINK_SHOULDER_ELBOW*LINK_SHOULDER_ELBOW -
          LINK_ELBOW_J4*LINK_ELBOW_J4) /
        (2.0f * LINK_SHOULDER_ELBOW * LINK_ELBOW_J4);

    // Unreachable targets: do not silently clamp an impossible target into reach.
    if (cosElbow < -1.00001f || cosElbow > 1.00001f) return 0;
    const float elbowMagnitude = acosf(clampUnit(cosElbow));

    // Either face the wrist center, or face 180 degrees away and reach backward.
    // The second alternative is frequently ruled out by mechanical base limits.
    const bool onBaseAxis = planarDistance < 0.0001f;
    const float yaw0 = onBaseAxis ? 0.0f : atan2f(-dy, -dx) * TO_DEG;
    const float yawCandidates[2] = { wrappedDeg(yaw0),
                                     wrappedDeg(yaw0 + 180.0f) };
    size_t n = 0;
    for (int ib = 0; ib < (onBaseAxis ? 1 : 2); ++ib) {
        const float yaw = yawCandidates[ib];
        if (!inside(yaw, limits.base)) continue;
        const float rad = yaw * TO_RAD;
        // Signed distance along the physical shoulder's positive-bend direction.
        const float r = -dx*cosf(rad) - dy*sinf(rad);
        for (int ie = 0; ie < 2; ++ie) {
            const float elbow = (ie == 0 ? +1.0f : -1.0f) * elbowMagnitude;
            const float shoulder = atan2f(r, dz) -
                atan2f(LINK_ELBOW_J4*sinf(elbow),
                       LINK_SHOULDER_ELBOW + LINK_ELBOW_J4*cosf(elbow));
            const Angles3 candidate = {yaw, wrappedDeg(shoulder*TO_DEG),
                                       wrappedDeg(elbow*TO_DEG)};
            if (!inside(candidate.shoulderDeg, limits.shoulder) ||
                !inside(candidate.elbowDeg, limits.elbow)) continue;
            bool duplicate = false;
            for (size_t j = 0; j < n; ++j) {
                if (fabsf(out[j].baseDeg-candidate.baseDeg) < 0.01f &&
                    fabsf(out[j].shoulderDeg-candidate.shoulderDeg) < 0.01f &&
                    fabsf(out[j].elbowDeg-candidate.elbowDeg) < 0.01f) {
                    duplicate = true;
                    break;
                }
            }
            if (!duplicate && n < 4) out[n++] = candidate;
        }
    }
    return n;
}
} // namespace GeometricKinematics

// =============================================================
// Stage 2: full tool-tip position / pitch-aware analytic IK.
// Kept separate from the Stage 1 code for easy comparison.
// =============================================================
namespace GeometricKinematics {
namespace {
    const float RAD_PER_DEG = 0.01745329251994329577f;
    const float DEG_PER_RAD = 57.295779513082320876f;
    const float BASE_Y_MM = -10.0f;
    const float SHOULDER_Z_MM = 115.0f;
    const float UPPER_ARM_MM = 104.0f;
    const float FOREARM_MM = 99.0f;
    const float J4_TO_J5_MM = 60.0f;
    const float J5_TO_TIP_MM = 100.0f;
    const float PHYSICAL_J4_ZERO_OFFSET_DEG = 0.0f; // provisional

    float wrapAngle(float value) {
        while (value > 180.0f) value -= 360.0f;
        while (value < -180.0f) value += 360.0f;
        return value;
    }
    bool within(float value, const RangeDeg &range) {
        return isfinite(value) &&
               value >= range.minDeg - 0.001f &&
               value <= range.maxDeg + 0.001f;
    }
    float capCos(float value) {
        return value < -1.0f ? -1.0f : (value > 1.0f ? 1.0f : value);
    }
    float positionErrorMm(const Point3 &a, const Point3 &b) {
        const float dx=a.xMm-b.xMm,dy=a.yMm-b.yMm,dz=a.zMm-b.zMm;
        return sqrtf(dx*dx+dy*dy+dz*dz);
    }
    Point3 addAlongAxis(const Point3 &center, const Point3 &axis, float distanceMm) {
        Point3 tip={center.xMm+distanceMm*axis.xMm,
                    center.yMm+distanceMm*axis.yMm,
                    center.zMm+distanceMm*axis.zMm};
        return tip;
    }
}

float toolPitchDeg(const Angles4 &q) {
    return q.shoulderDeg + q.elbowDeg + q.wristPitchDeg +
           PHYSICAL_J4_ZERO_OFFSET_DEG;
}

Point3 toolAxisDirection(const Angles4 &q) {
    const float yaw=q.baseDeg*RAD_PER_DEG;
    const float pitch=toolPitchDeg(q)*RAD_PER_DEG;
    const float r=-sinf(pitch);
    Point3 axis={r*cosf(yaw),r*sinf(yaw),cosf(pitch)};
    return axis;
}

Point3 forwardJ5Center(const Angles4 &q) {
    const Angles3 first={q.baseDeg,q.shoulderDeg,q.elbowDeg};
    return addAlongAxis(forwardWristCenter(first),toolAxisDirection(q),J4_TO_J5_MM);
}

Point3 forwardTip(const Angles4 &q) {
    const Angles3 first={q.baseDeg,q.shoulderDeg,q.elbowDeg};
    return addAlongAxis(forwardWristCenter(first),toolAxisDirection(q),
                        J4_TO_J5_MM+J5_TO_TIP_MM);
}

size_t inverseTipWithPitch(const Point3 &tip,
                           float desiredToolPitchDeg,
                           const Limits4 &limits,
                           Angles4 out[4]) {
    if (!out || !isfinite(tip.xMm) || !isfinite(tip.yMm) ||
        !isfinite(tip.zMm) || !isfinite(desiredToolPitchDeg)) return 0;

    const float dx=tip.xMm;
    const float dy=tip.yMm-BASE_Y_MM;
    const float horizontal=hypotf(dx,dy);
    const float pitch=desiredToolPitchDeg*RAD_PER_DEG;
    const float tipOffsetRadial=(J4_TO_J5_MM+J5_TO_TIP_MM)*sinf(pitch);
    const float height=tip.zMm-SHOULDER_Z_MM-
                       (J4_TO_J5_MM+J5_TO_TIP_MM)*cosf(pitch);

    // The tip and tool axis must lie in J1's radial plane. For an on-axis
    // target, yaw is underdetermined: choose 0 (or nearest allowed bound).
    const bool onAxis=(horizontal < 0.001f);
    const float pointingYaw=onAxis ? 0.0f : atan2f(-dy,-dx)*DEG_PER_RAD;
    float yawOptions[2]={wrapAngle(pointingYaw),wrapAngle(pointingYaw+180.0f)};
    if (onAxis) {
        const float chosen=within(0.0f,limits.base) ? 0.0f : limits.base.minDeg;
        yawOptions[0]=chosen;
    }

    size_t count=0;
    for (int iYaw=0;iYaw<(onAxis?1:2);++iYaw) {
        const float yaw=yawOptions[iYaw];
        if (!within(yaw,limits.base)) continue;
        const float b=yaw*RAD_PER_DEG;
        const float lateral=-dx*sinf(b)+dy*cosf(b);
        if (fabsf(lateral)>0.05f) continue;
        // Signed distances in the joint's positive-flexion direction.
        const float tipRadial=-dx*cosf(b)-dy*sinf(b);
        const float wristRadial=tipRadial-tipOffsetRadial;
        const float distance2=wristRadial*wristRadial+height*height;
        float elbowCos=(distance2-UPPER_ARM_MM*UPPER_ARM_MM-
                        FOREARM_MM*FOREARM_MM)/(2.0f*UPPER_ARM_MM*FOREARM_MM);
        if (elbowCos < -1.00001f || elbowCos > 1.00001f) continue;
        elbowCos=capCos(elbowCos);
        const float elbowMag=acosf(elbowCos);

        for (int branch=0;branch<2;++branch) {
            const float elbowRad=branch==0 ? elbowMag : -elbowMag;
            const float shoulderRad=atan2f(wristRadial,height)-
                atan2f(FOREARM_MM*sinf(elbowRad),
                       UPPER_ARM_MM+FOREARM_MM*cosf(elbowRad));
            const float shoulder=wrapAngle(shoulderRad*DEG_PER_RAD);
            const float elbow=wrapAngle(elbowRad*DEG_PER_RAD);
            const float wrist=wrapAngle(desiredToolPitchDeg-
                shoulder-elbow-PHYSICAL_J4_ZERO_OFFSET_DEG);
            if (!within(shoulder,limits.shoulder) ||
                !within(elbow,limits.elbow) ||
                !within(wrist,limits.wristPitch)) continue;
            const Angles4 solution={yaw,shoulder,elbow,wrist};
            if (positionErrorMm(forwardTip(solution),tip)>0.1f) continue;
            bool duplicate=false;
            for (size_t k=0;k<count;++k) {
                if (fabsf(out[k].baseDeg-solution.baseDeg)<0.01f &&
                    fabsf(out[k].shoulderDeg-solution.shoulderDeg)<0.01f &&
                    fabsf(out[k].elbowDeg-solution.elbowDeg)<0.01f &&
                    fabsf(out[k].wristPitchDeg-solution.wristPitchDeg)<0.01f) {
                    duplicate=true;break;
                }
            }
            if (!duplicate && count<4) out[count++]=solution;
        }
    }
    return count;
}
} // namespace GeometricKinematics
