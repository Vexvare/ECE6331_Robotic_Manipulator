#include "DemoSequence.h"
#include "GeometricKinematics.h"
#include "GeometricMotion.h"
#include "RobotConfig.h"
#include "JointTravelLimits.h"
#include "ArmController.h"
#include "Safety.h"
#include "Display.h"
#include <Arduino.h>
#include <math.h>

// Set to 1 ONLY after physically moving the source cubes to the coordinates
// described in README. The default 0 keeps the original positions unchanged.
#ifndef DEMO_RELOCATE_SOURCE_LAYOUT
#define DEMO_RELOCATE_SOURCE_LAYOUT 0
#endif

// Five-block sequence driven by analytical IK (not the old regression FK/IK).
// DEMO CHECK 1/2: calculate all 20 stops without movement.
// DEMO 1/2:       calculate all 20 stops, then MOVE and operate gripper.
// T1 prefers negative elbow angles; T2 prefers positive. When the preferred
// branch is geometrically impossible, the other is used with a warning.
// Coordinate conversion and wrist pitch are provisional and user-adjustable.
namespace {

struct Block { float sx,sy,pickupZ,dx,dy,dropZ; };
static const Block BLOCKS[5] = {
  {-1.0f, 16.0f, 8.00f, 8.0f, 9.0f, 0.25f},
  {-1.0f, 16.0f, 4.75f, 9.0f, 9.0f, 4.25f},
  {-1.0f, 16.0f, 0.25f, 9.5f, 9.0f, 7.50f},
  { 6.0f,-24.0f, 1.25f, 9.0f, 10.0f, 11.25f},
  {-3.0f,-28.0f, 1.00f, 11.0f, -2.0f, 0.25f}
};

// ================================================================
// FIELD ADJUSTMENTS: tune these without changing the measured block map.
// Heights are in CENTIMETERS; X/Y adjustments are GRAPH-PAPER SQUARES.
// +Z lifts the tip away from the floor at pickup, placement and approach.
// +X/+Y nudge ALL destination stops outwards (toward the +X/+Y corner),
// while leaving every source coordinate untouched.
// Initial trial values only: tune from actual tip/jaw measurements.
// ================================================================
static const float TIP_Z_LIFT_CM = 1.00f;        // begin 10 mm higher
static const float DROP_X_OUT_GRID = 0.50f;     // begin 4.75 mm farther +X
static const float DROP_Y_OUT_GRID = 0.50f;     // begin 4.75 mm farther +Y

static const float GRID_CM_PER_SQUARE = 0.95f;
static const float FIRST_RULER_CM = -9.0f*GRID_CM_PER_SQUARE-2.0f;

// OLD graph-paper coordinates of the base rotational axis (estimate from the
// former kinematics implementation). Re-measure these for your actual setup.
// The NEW geometric FK's base rotational axis is world (0,-10) millimeters.
static const float BASE_ON_PAPER_X_CM = -4.275f;
static const float BASE_ON_PAPER_Y_CM = -4.275f;

// Gripper TOOL TIP height is assumed to equal the saved pickup/drop height.
// If saved heights refer to the jaw *center* instead, they require a tool offset.
static const float CRUISE_MIN_CM = 10.35f;
static const float CLEARANCE_CM = 4.0f;
static const bool EXTRA_RETRACT_AFTER_RELEASE = false;

// The gripper pitch is NOT prescribed: we choose J4 from a short set of
// practical wrist commands. For a chosen J4 angle, the 99-mm forearm and
// 160-mm tool axis form one effective link. This gives EXACTLY TWO elbow
// branches, rather than constraining the tool to an arbitrary world pitch.
// Only the best candidate of each elbow sign is retained. No iterative IK.
static const float WRIST_PRESETS_DEG[] = {
    -95.0f, -105.0f, -85.0f, -115.0f,
    -75.0f, -125.0f, -60.0f, 0.0f
};
static const float RAD = 0.01745329251994329577f;
static const float DEG = 57.29577951308232f;
static const float UPPER_MM = 104.0f;
static const float FOREARM_MM = 99.0f;
static const float TOOL_MM = 160.0f;
static const float SHOULDER_Z_MM = 115.0f;
static const float SHOULDER_Y_MM = -10.0f;
static const char *const STEP_NAME[4] = {
    "approach pickup", "descend to pickup",
    "lift and cross", "descend to placement"
};
static Pose plan[20]; // 20 * sizeof(Pose) = about 400 bytes on AVR.

static float sourceGridX(uint8_t b) {
#if DEMO_RELOCATE_SOURCE_LAYOUT
    if(b==0 || b==1 || b==2)return 3.0f;
    if(b==4)return -4.0f;
#endif
    return BLOCKS[b].sx;
}
static float paperXcm(float x,float y) {
    return x * (y<=-10.0f ? 1.0f : GRID_CM_PER_SQUARE);
}
static float paperYcm(float y) {
    if (y<=-10.0f) return FIRST_RULER_CM+(y+10.0f);
    if (y>=-9.0f) return GRID_CM_PER_SQUARE*y;
    return -9.0f*GRID_CM_PER_SQUARE+2.0f*(y+9.0f);
}
static GeometricKinematics::Point3 worldPoint(float gridX,float gridY,float zCm) {
    return {
        10.0f*(paperXcm(gridX,gridY)-BASE_ON_PAPER_X_CM),
        -10.0f+10.0f*(paperYcm(gridY)-BASE_ON_PAPER_Y_CM),
        10.0f*zCm
    };
}
static GeometricKinematics::Point3 targetFor(uint8_t block,uint8_t step) {
    const Block &b=BLOCKS[block];
    const float srcCruise=fmaxf(CRUISE_MIN_CM,b.pickupZ+CLEARANCE_CM);
    const float dstCruise=fmaxf(srcCruise,b.dropZ+CLEARANCE_CM);

    // Apply one common Z correction to every stop. This keeps the original
    // approach-to-contact clearance unchanged instead of flattening the path.
    if(step==0) return worldPoint(sourceGridX(block),b.sy,srcCruise+TIP_Z_LIFT_CM);
    if(step==1) return worldPoint(sourceGridX(block),b.sy,b.pickupZ+TIP_Z_LIFT_CM);

    // Only shift destinations: a pickup that already works must not move XY.
    const float destinationX=b.dx+DROP_X_OUT_GRID;
    const float destinationY=b.dy+DROP_Y_OUT_GRID;
    if(step==2) return worldPoint(destinationX,destinationY,dstCruise+TIP_Z_LIFT_CM);
    return worldPoint(destinationX,destinationY,b.dropZ+TIP_Z_LIFT_CM);
}
static void printTarget(const GeometricKinematics::Point3 &p) {
    Serial.print(p.xMm,1);Serial.print(' ');
    Serial.print(p.yMm,1);Serial.print(' ');
    Serial.print(p.zMm,1);
}
static void printJointPose(const Pose &p) {
    for(uint8_t j=0;j<JOINT_COUNT;++j) {
        if(j)Serial.print(' ');
        Serial.print(p.deg[j],1);
    }
}

static GeometricKinematics::Limits4 configuredLimits() {
    return {
        {safeJointMinDeg(J_BASE),CAL[J_BASE].maxDeg},
        {safeJointMinDeg(J_SHOULDER),CAL[J_SHOULDER].maxDeg},
        {safeJointMinDeg(J_ELBOW),CAL[J_ELBOW].maxDeg},
        {safeJointMinDeg(J_WRIST_YAW),CAL[J_WRIST_YAW].maxDeg}
    };
}

// For fixed wrist angle w, the elbow-to-tip vector consists of
//    99 mm at theta2+theta3, plus 160 mm at theta2+theta3+w.
// Combine these into an effective forearm of length L, tilted beta relative
// to the original forearm. Standard two-link IK then has only TWO elbow
// branches (+/- acos(D)). The physical elbow angle is delta-beta.
// We check a SHORT set of wrist presets and retain at most ONE configuration
// for each sign of physical J3. J5 roll is independent of tip position.
static bool solveStep(uint8_t b, uint8_t s, const Pose &prior,
                      uint8_t preferredBranch, Pose &out) {
    const GeometricKinematics::Point3 target = targetFor(b,s);
    const float dx=target.xMm;
    const float dy=target.yMm-SHOULDER_Y_MM;
    const float dz=target.zMm-SHOULDER_Z_MM;
    const float planar=hypotf(dx,dy);
    const float requiredYaw=planar<0.001f ? prior.deg[J_BASE] : atan2f(dy,dx)*DEG;
    float yaw=requiredYaw;
    // The forward-facing base bearing gives positive target x/y when the
    // arm reaches forward with negative shoulder angles. The old diagnostic
    // printed its 180-degree reverse, misleadingly reporting -97 degrees.
    Serial.print(F("Block "));Serial.print(b+1);
    Serial.print(' ');Serial.print(s+1);
    Serial.print(F("/4 "));Serial.print(STEP_NAME[s]);
    Serial.print(F(" | tip mm "));printTarget(target);
    Serial.print(F(" | J1 bearing "));Serial.println(requiredYaw,1);

    // Small bearing discrepancies (notably block 5 near -91.8 deg) can be
    // accommodated by projecting the target onto the closest reachable base
    // plane, provided the resulting XY miss is <= 10mm. We REPORT this miss;
    // it is not an exact IK solution to the original target.
    if(yaw<safeJointMinDeg(J_BASE))yaw=safeJointMinDeg(J_BASE);
    if(yaw>CAL[J_BASE].maxDeg)yaw=CAL[J_BASE].maxDeg;
    const float cosYaw=cosf(yaw*RAD), sinYaw=sinf(yaw*RAD);
    const float toward=dx*cosYaw+dy*sinYaw;
    const float lateral=-dx*sinYaw+dy*cosYaw;
    if(fabsf(lateral)>10.0f || toward<0.0f) {
        Serial.print(F("  BASE LIMIT: target needs J1="));
        Serial.print(requiredYaw,1);
        Serial.print(F(" deg; permitted ["));
        Serial.print(safeJointMinDeg(J_BASE),1);Serial.print(F(", "));
        Serial.print(CAL[J_BASE].maxDeg,1);Serial.println(F("] deg."));
        Serial.print(F("  Closest allowed base bearing misses pickup XY by "));
        Serial.print(fabsf(lateral),1);Serial.println(F(" mm."));
        Serial.println(F("  Wrist and elbow cannot correct this sideways reach error."));
        return false;
    }
    if(fabsf(lateral)>0.1f){
        Serial.print(F("  NOTICE: base at limit: approximate XY miss "));
        Serial.print(fabsf(lateral),1);Serial.println(F(" mm."));
    }
    const float radial=-toward;
    const GeometricKinematics::Point3 projected={toward*cosYaw,
                                                  SHOULDER_Y_MM+toward*sinYaw,
                                                  target.zMm};
    struct Choice { bool valid; Pose pose; float cost; };
    Choice best[2]={}; // [0] negative elbow (T1), [1] positive elbow (T2)
    best[0].cost=best[1].cost=1.0e30f;
    const float presetCount=sizeof(WRIST_PRESETS_DEG)/sizeof(WRIST_PRESETS_DEG[0]);
    for(uint8_t iw=0; iw<(uint8_t)presetCount; ++iw) {
        const float wrist=WRIST_PRESETS_DEG[iw];
        if (wrist<safeJointMinDeg(J_WRIST_YAW) || wrist>CAL[J_WRIST_YAW].maxDeg)
            continue;
        const float w=wrist*RAD;
        const float cx=FOREARM_MM+TOOL_MM*cosf(w);
        const float cy=TOOL_MM*sinf(w);
        const float effective=hypotf(cx,cy);
        const float beta=atan2f(cy,cx);
        float D=(radial*radial+dz*dz-UPPER_MM*UPPER_MM-effective*effective)/
                (2.0f*UPPER_MM*effective);
        if(D < -1.000001f || D > 1.000001f)continue;
        if(D<-1.f)D=-1.f;
        if(D>1.f)D=1.f;
        const float deltaAbs=acosf(D);
        for(uint8_t branch=0;branch<2;++branch) {
            const float delta=(branch==0?-deltaAbs:deltaAbs);
            const float sh=atan2f(radial,dz)-
                atan2f(effective*sinf(delta),UPPER_MM+effective*cosf(delta));
            float shoulder=sh*DEG;
            float elbow=(delta-beta)*DEG;
            // Normalize to the physically calibrated +/-180 degree range.
            while(shoulder>180.f)shoulder-=360.f;
            while(shoulder<-180.f)shoulder+=360.f;
            while(elbow>180.f)elbow-=360.f;
            while(elbow<-180.f)elbow+=360.f;
            const uint8_t sign=(elbow<-0.01f ? 0 : 1);
            Pose p=prior;
            p.deg[J_BASE]=yaw;
            p.deg[J_SHOULDER]=shoulder;
            p.deg[J_ELBOW]=elbow;
            p.deg[J_WRIST_YAW]=wrist;
            if(b==4 && s>=2)p.deg[J_WRIST_ROLL]=-90.0f;
            if(!poseWithinJointLimits(p,false))continue;
            const GeometricKinematics::Angles4 q={yaw,shoulder,elbow,wrist};
            const GeometricKinematics::Point3 actual=GeometricKinematics::forwardTip(q);
            const float ex=actual.xMm-projected.xMm;
            const float ey=actual.yMm-projected.yMm;
            const float ez=actual.zMm-target.zMm;
            if(ex*ex+ey*ey+ez*ez>1.0f)continue; // <=1 mm nominal FK residual
            // Prefer short motions and a reasonably down-pointing gripper.
            float cost=0.f;
            for(uint8_t j=0;j<JOINT_COUNT;j++) {
                const float travel=p.deg[j]-prior.deg[j];
                cost+=travel*travel;
            }
            // Tiny penalty favors relaxed wrists when travel is comparable.
            cost+=0.3f*(wrist+95.f)*(wrist+95.f);
            if(cost<best[sign].cost){best[sign].valid=true;best[sign].pose=p;best[sign].cost=cost;}
        }
    }
    Serial.print(F("  Elbow-UP: "));
    if(best[0].valid){printJointPose(best[0].pose);Serial.println();}
    else Serial.println(F("not available"));
    Serial.print(F("  Elbow-DOWN: "));
    if(best[1].valid){printJointPose(best[1].pose);Serial.println();}
    else Serial.println(F("not available"));
    const uint8_t desired=(preferredBranch==1?0:1);
    const uint8_t other=1-desired;
    if(best[desired].valid)out=best[desired].pose;
    else if(best[other].valid){
        out=best[other].pose;
        Serial.println(F("  NOTE: preferred branch unavailable, using other elbow branch."));
    }else{
        Serial.println(F("  NO valid elbow-up/down pose under joint limits and wrist presets."));
        return false;
    }
    return true;
}

static bool precompute(uint8_t family) {
    Pose cursor=getCurrentPose();
    for(uint8_t b=0;b<5;++b) {
        for(uint8_t s=0;s<4;++s) {
            const uint8_t idx=(uint8_t)(b*4+s);
            if(!solveStep(b,s,cursor,family,plan[idx])) {
                Serial.print(F("DEMO stopped before movement: unsolvable block "));
                Serial.print(b+1);Serial.print(F(" step "));Serial.println(s+1);
                return false;
            }
            cursor=plan[idx];
        }
    }
    return true;
}

static bool execute() {
    for(uint8_t b=0;b<5;++b) {
        Serial.print(F("\n==== MOVING BLOCK "));
        Serial.print(b+1);Serial.println(F(" / 5 ===="));
        openGripper();
        for(uint8_t s=0;s<4;++s) {
            const uint8_t idx=(uint8_t)(b*4+s);
            Serial.print(F("DEMO motion "));Serial.print(s+1);
            Serial.print(F("/4: "));Serial.println(STEP_NAME[s]);
            if(!geometricMovePoseFast(plan[idx])) {
                Serial.println(F("DEMO halted (abort, limits, or move error)."));
                return false;
            }
            if(s==1) {
                Serial.println(F("DEMO: close gripper."));
                closeGripper();
            }
        }
        Serial.println(F("DEMO: release block."));
        openGripper();
        if(EXTRA_RETRACT_AFTER_RELEASE) {
            Serial.println(F("EXTRA_RETRACT_AFTER_RELEASE not implemented in the 4-stop plan."));
            return false;
        }
    }
    const Pose home={{0.f,0.f,0.f,0.f,0.f}};
    Serial.println(F("DEMO: return to calibrated home."));
    if(!geometricMovePoseFast(home))return false;
    moveGripper(GRIPPER_CENTER_US);
    Serial.println(F("=== FIVE-BLOCK ANALYTICAL IK DEMO COMPLETE ==="));
    Serial.println(F("Grasps and final object positions were not sensor-verified."));
    return true;
}
} // anonymous namespace

bool runFiveObjectDemo(uint8_t selectedBranch,bool checkOnly) {
    if(selectedBranch!=1 && selectedBranch!=2) {
        Serial.println(F("Usage: DEMO [CHECK] 1 or DEMO [CHECK] 2"));return false;
    }
    if(!initialized || armState!=ArmState::IDLE) {
        Serial.println(F("Initialize with I and return to IDLE first."));return false;
    }
    Serial.println(F("Five-block TWO-BRANCH analytic IK (J4 pitch free)."));
    Serial.println(F("X/Y: old graph-paper squares; Z: cm; internally WORLD mm."));
#if DEMO_RELOCATE_SOURCE_LAYOUT
    Serial.println(F("RELOCATED sources: B1/2/3 at (3,15)/(3,15)/(3,14); B5 at (-4,-27)."));
#else
    Serial.println(F("Original source coordinates; J1 +/-90 range is provisional."));
#endif
    Serial.println(F("Coordinates refer to tool TIP, not guaranteed jaw-center offset."));
    Serial.print(F("FIELD ADJUST: all stops Z +"));
    Serial.print(TIP_Z_LIFT_CM,2);
    Serial.println(F(" cm; destinations shift +X/+Y in grid squares:"));
    Serial.print(F("  +X "));Serial.print(DROP_X_OUT_GRID,2);
    Serial.print(F("  +Y "));Serial.println(DROP_Y_OUT_GRID,2);
    Serial.print(F("T"));Serial.print(selectedBranch);
    Serial.println(F(" elbow branch preferred; alternate permitted if needed."));
    Serial.println(F("Checking 20 stops with TWO elbow branches each before motion..."));
    if(!precompute(selectedBranch))return false;
    if(checkOnly) {
        Serial.println(F("DEMO CHECK PASSED: all 20 analytic targets reachable. NO MOVEMENT."));
        return true;
    }
    Serial.println(F("DEMO: moving 20 planned joints poses + gripper operations."));
    Serial.println(F("No body/board collision model; use physical servo power cutoff."));
    return execute();
}
