#include "CommandHandler.h"
#include "RobotConfig.h"
#include "JointTravelLimits.h"
#include "ServoController.h"
#include "MotionPlanner.h"
#include "ArmController.h"
#include "Display.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "Safety.h"
#include "Kinematics.h"
#include "GeometricKinematics.h"
#include "GeometricMotion.h"
#include "BlockTransfer.h"
#include "AutoTransfer.h"
#include "StackTransfer.h"
#include "DemoSequence.h"

// All SERIAL XYZ inputs use grid squares for X/Y and cm for Z.
// Keep Kinematics, internal transfer planning, FK and physical geometry in cm.
// User-facing XY coordinates follow the physical paper + makeshift lower grid.
// Printed paper: 0.95 cm per square, down to Y=-9.
// Y=-10 lies an approximately 2 cm physical gap below printed Y=-9;
// subsequent negative-Y mock marks and their X ruler marks are 1 cm apart.
// This maps grid labels to PHYSICAL centimeters, used by all FK/IK internals.
static const float GRID_SQUARE_CM = 0.95f;
static const float MOCK_LAST_PRINTED_Y = -9.0f;
static const float MOCK_FIRST_Y = -10.0f;
static const float MOCK_FIRST_Y_CM = -9.0f * GRID_SQUARE_CM - 2.0f;
static float gridYToCm(float y) {
    if (y <= MOCK_FIRST_Y) return MOCK_FIRST_Y_CM + (y - MOCK_FIRST_Y);
    if (y >= MOCK_LAST_PRINTED_Y) return GRID_SQUARE_CM * y;
    // Continuous interpolation inside the nonuniform -9 to -10 gap.
    return -9.0f * GRID_SQUARE_CM + (y + 9.0f) * 2.0f;
}
static float gridXToCm(float x, float gridY) {
    return x * (gridY <= MOCK_FIRST_Y ? 1.0f : GRID_SQUARE_CM);
}
static float cmToGridY(float y) {
    if (y <= MOCK_FIRST_Y_CM) return MOCK_FIRST_Y + (y - MOCK_FIRST_Y_CM);
    if (y >= -9.0f * GRID_SQUARE_CM) return y / GRID_SQUARE_CM;
    return -9.0f + (y + 9.0f * GRID_SQUARE_CM) / 2.0f;
}
static float cmToGridX(float x, float physicalY) {
    return x / (physicalY <= MOCK_FIRST_Y_CM ? 1.0f : GRID_SQUARE_CM);
}

// Private serial input storage.
static char serialLine[128];
static uint8_t serialLength = 0;
static bool serialOverflow = false;

// IK candidates support diagnostic previews and explicit best-effort physical GO trials.
static IKCandidate previewCandidates[4];
static uint8_t previewCount = 0;
static int8_t selectedPreview = -1;
static CartesianPoint previewTarget = {0,0,0};
static bool ikStepArmed = false;
static const float IK_MAX_JOINT_STEP_DEG = 3.0f;
static const float IK_MAX_MODEL_ERROR_CM = 0.30f;

// Internal parser and presentation helpers.
static void skipSpaces(char *&cursor);
static bool parsePoseWithId(char *cursor, int &id, Pose &pose);
static bool parsePoseOnly(char *cursor, Pose &pose);
static bool parseId(char *cursor, int &id);
static void printPose(const Pose &pose);
static void printCurrentPose();
static void printState();
static void printStatus();
static void processLine(char *input);

// ==================================================================
// SERIAL PARSING HELPERS
// ==================================================================

static void skipSpaces(char *&cursor)
{
    while (
        *cursor == ' ' ||
        *cursor == '\t'
    )
    {
        ++cursor;
    }
}


// ==================================================================

static bool parsePoseWithId(
    char *cursor,
    int &id,
    Pose &pose
)
{
    skipSpaces(cursor);


    char *end;


    long parsedId =
        strtol(
            cursor,
            &end,
            10
        );


    if (
        end == cursor ||
        parsedId < 0 ||
        parsedId >= MAX_OBJECTS
    )
    {
        return false;
    }


    id =
        (int)parsedId;


    cursor = end;


    for (
        uint8_t i = 0;
        i < JOINT_COUNT;
        ++i
    )
    {
        skipSpaces(cursor);


        float value =
            strtod(
                cursor,
                &end
            );


        if (
            end == cursor ||
            !isfinite(value)
        )
        {
            return false;
        }


        if (
            value < safeJointMinDeg(i) ||
            value > CAL[i].maxDeg
        )
        {
            return false;
        }


        pose.deg[i] =
            value;


        cursor = end;
    }


    skipSpaces(cursor);


    return
        *cursor == '\0';
}


// ==================================================================

static bool parsePoseOnly(
    char *cursor,
    Pose &pose
)
{
    char *end;


    for (
        uint8_t i = 0;
        i < JOINT_COUNT;
        ++i
    )
    {
        skipSpaces(cursor);


        float value =
            strtod(
                cursor,
                &end
            );


        if (
            end == cursor ||
            !isfinite(value)
        )
        {
            return false;
        }


        if (
            value < safeJointMinDeg(i) ||
            value > CAL[i].maxDeg
        )
        {
            return false;
        }


        pose.deg[i] =
            value;


        cursor = end;
    }


    skipSpaces(cursor);


    return
        *cursor == '\0';
}


// ==================================================================

static bool parseId(
    char *cursor,
    int &id
)
{
    skipSpaces(cursor);


    char *end;


    long parsed =
        strtol(
            cursor,
            &end,
            10
        );


    if (
        end == cursor ||
        parsed < 0 ||
        parsed >= MAX_OBJECTS
    )
    {
        return false;
    }


    cursor = end;

    skipSpaces(cursor);


    if (*cursor != '\0')
        return false;


    id =
        (int)parsed;


    return true;
}


// ==================================================================
// PRINTING
// ==================================================================

static void printPose(const Pose &pose)
{
    for (
        uint8_t i = 0;
        i < JOINT_COUNT;
        ++i
    )
    {
        if (i > 0)
            Serial.print(' ');


        Serial.print(
            pose.deg[i],
            1
        );
    }


    Serial.println();
}


// ==================================================================

static void printCurrentPose()
{
    if (!initialized)
    {
        Serial.println(
            F("Current pose unknown: arm not initialized.")
        );

        return;
    }


    Pose pose =
        getCurrentPose();


    Serial.print(
        F("Pose [base shoulder elbow yaw roll]: ")
    );


    printPose(pose);
}


// ==================================================================

static void printState()
{
    Serial.print(F("State: "));


    switch (armState)
    {
        case ArmState::UNINITIALIZED:

            Serial.println(
                F("UNINITIALIZED")
            );

            break;


        case ArmState::IDLE:

            Serial.println(
                F("IDLE")
            );

            break;


        case ArmState::PICKUP_PREVIEW:

            Serial.println(
                F("PICKUP PREVIEW")
            );

            break;


        case ArmState::GRIP_TEST:

            Serial.println(
                F("GRIP TEST")
            );

            break;


        case ArmState::HOLDING_OBJECT:

            Serial.println(
                F("HOLDING OBJECT")
            );

            break;


        case ArmState::AT_DROP:

            Serial.println(
                F("AT DROP")
            );

            break;
    }
}


// ==================================================================

static void printStatus()
{
    Serial.println();

    Serial.println(
        F("========== ROBOT STATUS ==========")
    );


    printState();


    Serial.print(
        F("Active object: ")
    );

    Serial.println(
        activeObject
    );


    Serial.print(
        F("Gripper: CH")
    );

    Serial.print(
        GRIPPER_CHANNEL
    );

    Serial.print(
        F(", commanded ")
    );

    Serial.print(
        gripperUs
    );

    Serial.println(
        F(" us")
    );


    if (initialized)
        printCurrentPose();


    Serial.println();


    Serial.println(
        F("Channels:")
    );

    Serial.println(
        F("  CH15 = gripper")
    );

    Serial.println(
        F("  CH14 = wrist roll")
    );

    Serial.println(
        F("  CH2 = wrist yaw")
    );

    Serial.println(
        F("  CH3 = elbow")
    );

    Serial.println(
        F("  CH4 = shoulder")
    );

    Serial.println(
        F("  CH5 = base")
    );


    Serial.println();


    Serial.println(
        F("Safety:")
    );

    Serial.println(
        F("  Joint limits: ACTIVE")
    );

    Serial.println(
        F("  Trajectory preflight: ACTIVE")
    );

    Serial.println(
        F("  Velocity limiting: ACTIVE")
    );

    Serial.println(
        F("  Acceleration limiting: ACTIVE")
    );

    Serial.println(
        F("  Geometric collision model: NOT CONFIGURED")
    );


    Serial.println();


    for (
        uint8_t id = 0;
        id < MAX_OBJECTS;
        ++id
    )
    {
        if (
            !objects[id].hasPickup &&
            !objects[id].hasDrop
        )
        {
            continue;
        }


        Serial.print(
            F("Object ")
        );

        Serial.println(id);


        if (objects[id].hasPickup)
        {
            Serial.print(
                F("  Pickup: ")
            );

            printPose(
                objects[id].pickup
            );
        }


        if (objects[id].hasDrop)
        {
            Serial.print(
                F("  Drop:   ")
            );

            printPose(
                objects[id].drop
            );
        }
    }


    Serial.println(
        F("==================================")
    );
}


// ==================================================================
// READ-ONLY ANALYTICAL KINEMATICS DIAGNOSTICS
//
// GFK [base shoulder elbow wristPitch]   - geometric forward kinematics
// GIK xMm yMm zMm toolPitchDeg           - geometric inverse kinematics
//
// Unlike the legacy F/N/GO commands, these use WORLD MILLIMETERS,
// a point at the physical TOOL TIP, and the new rigid geometric model.
// They never command servos or arm motion.
// ==================================================================

static bool readGeometricNumbers(char *cursor, float *numbers, uint8_t count)
{
    for (uint8_t i = 0; i < count; ++i)
    {
        skipSpaces(cursor);
        char *end = cursor;
        const float value = strtod(cursor, &end);
        if (end == cursor || !isfinite(value))
            return false;
        numbers[i] = value;
        cursor = end;
    }

    skipSpaces(cursor);
    return *cursor == '\0';
}

static void printGeometricXYZ(
    const GeometricKinematics::Point3 &point)
{
    Serial.print(point.xMm, 2);
    Serial.print(F("  "));
    Serial.print(point.yMm, 2);
    Serial.print(F("  "));
    Serial.println(point.zMm, 2);
}

static void runGeometricFK(char *args)
{
    float degrees[4] = {};
    skipSpaces(args);
    if (*args == '\0')
    {
        if (!initialized)
        {
            Serial.println(F("GFK: initialize with I, or supply four angles."));
            return;
        }
        const Pose current = getCurrentPose();
        degrees[0] = current.deg[J_BASE];
        degrees[1] = current.deg[J_SHOULDER];
        degrees[2] = current.deg[J_ELBOW];
        degrees[3] = current.deg[J_WRIST_YAW]; // physical J4 wrist pitch
    }
    else if (!readGeometricNumbers(args, degrees, 4))
    {
        Serial.println(F("Usage: GFK [base shoulder elbow wristPitch]"));
        return;
    }

    const GeometricKinematics::Angles4 q = {
        degrees[0], degrees[1], degrees[2], degrees[3]
    };
    const GeometricKinematics::Angles3 first3 = {
        degrees[0], degrees[1], degrees[2]
    };
    Serial.println(F("=== GEOMETRIC FK (READ ONLY) ==="));
    Serial.println(F("Frame: world XYZ in MILLIMETERS, not grid squares."));
    Serial.println(F("Angles: commanded/supplied, NOT measured feedback."));
    Serial.print(F("J1 J2 J3 J4 (deg): "));
    for (uint8_t j=0; j<4; ++j)
    {
        if (j) Serial.print(' ');
        Serial.print(degrees[j], 2);
    }
    Serial.println();
    bool insideLimits = true;
    for (uint8_t j=0; j<4; ++j)
    {
        if (degrees[j] < safeJointMinDeg(j) ||
            degrees[j] > CAL[j].maxDeg)
            insideLimits = false;
    }
    if (!insideLimits)
        Serial.println(F("NOTE: one or more angles are outside configured limits."));
    Serial.print(F("J4 center XYZ (mm): "));
    printGeometricXYZ(GeometricKinematics::forwardWristCenter(first3));
    Serial.print(F("J5 center XYZ (mm): "));
    printGeometricXYZ(GeometricKinematics::forwardJ5Center(q));
    Serial.print(F("Tool TIP XYZ (mm): "));
    printGeometricXYZ(GeometricKinematics::forwardTip(q));
    Serial.print(F("Tool pitch from WORLD vertical (deg): "));
    Serial.println(GeometricKinematics::toolPitchDeg(q), 2);
    Serial.println(F("Tip is the axis ENDPOINT, not the jaw midpoint."));
    Serial.println(F("Rigid model only: J2 sag is NOT included."));
    Serial.println(F("NO MOTION. Current servo state unchanged."));
}

static void runGeometricIK(char *args)
{
    float value[4] = {};
    if (!readGeometricNumbers(args, value, 4))
    {
        Serial.println(F("Usage: GIK xMm yMm zMm toolPitchDeg"));
        return;
    }

    const GeometricKinematics::Point3 target = {
        value[0], value[1], value[2]
    };
    const float pitchDeg = value[3];
    const GeometricKinematics::Limits4 limits = {
        {safeJointMinDeg(J_BASE),      CAL[J_BASE].maxDeg},
        {safeJointMinDeg(J_SHOULDER),  CAL[J_SHOULDER].maxDeg},
        {safeJointMinDeg(J_ELBOW),     CAL[J_ELBOW].maxDeg},
        {safeJointMinDeg(J_WRIST_YAW), CAL[J_WRIST_YAW].maxDeg}
    };
    GeometricKinematics::Angles4 results[4] = {};
    const size_t count = GeometricKinematics::inverseTipWithPitch(
        target, pitchDeg, limits, results);

    Serial.println(F("=== GEOMETRIC IK PREVIEW (READ ONLY) ==="));
    Serial.println(F("World XYZ in MILLIMETERS; target is tool TIP."));
    Serial.print(F("Target TIP XYZ (mm): "));
    printGeometricXYZ(target);
    Serial.print(F("Requested tool pitch (deg): "));
    Serial.println(pitchDeg, 2);
    Serial.print(F("Geometrically valid candidates within J1-J4 limits: "));
    Serial.println((unsigned int)count);

    for (size_t i=0; i<count; ++i)
    {
        const GeometricKinematics::Angles4 &q = results[i];
        const GeometricKinematics::Point3 actual =
            GeometricKinematics::forwardTip(q);
        const float dx=actual.xMm-target.xMm;
        const float dy=actual.yMm-target.yMm;
        const float dz=actual.zMm-target.zMm;
        const float residual=sqrtf(dx*dx+dy*dy+dz*dz);

        Serial.print(F("Candidate "));
        Serial.print((unsigned int)(i+1));
        Serial.print(F(" [J1 J2 J3 J4] deg: "));
        Serial.print(q.baseDeg, 2);      Serial.print(' ');
        Serial.print(q.shoulderDeg, 2);  Serial.print(' ');
        Serial.print(q.elbowDeg, 2);     Serial.print(' ');
        Serial.println(q.wristPitchDeg, 2);
        Serial.print(F("  FK tip XYZ (mm): "));
        printGeometricXYZ(actual);
        Serial.print(F("  Geometric residual (mm): "));
        Serial.println(residual, 3);
    }
    if (count == 0)
        Serial.println(F("No solution for this target/pitch within configured limits."));
    Serial.println(F("J5 roll is free; no physical collision testing performed."));
    Serial.println(F("NO MOTION. Do NOT use these poses for motion yet."));
}

// ==================================================================
// COMMAND PROCESSOR
// ==================================================================

static void processLine(char *input)
{
    skipSpaces(input);


    if (!*input)
        return;

    // Executable analytical IK commands (WORLD mm and absolute tool pitch).
    // Handle ahead of the legacy GO command, which uses a different model.
    const bool isIKGO =
        (strncmp(input, "IKGO", 4)==0 || strncmp(input, "ikgo", 4)==0) &&
        (input[4]=='\0' || input[4]==' ' || input[4]=='\t');
    const bool isIKDEMO =
        (strncmp(input, "IKDEMO", 6)==0 || strncmp(input, "ikdemo", 6)==0) &&
        (input[6]=='\0' || input[6]==' ' || input[6]=='\t');
    if (isIKGO || isIKDEMO)
    {
        if (autoTransferActive() || blockTransferActive())
        {
            Serial.println(F("IK motion refused: finish/cancel transfer first."));
            return;
        }
        // Clear stale legacy IK previews, just like other motion commands.
        previewCount=0;
        selectedPreview=-1;
        ikStepArmed=false;
        if (isIKDEMO)
        {
            char *tail=input+6;
            skipSpaces(tail);
            if (*tail) { Serial.println(F("Usage: IKDEMO")); return; }
            geometricIKDemo();
            return;
        }
        float values[4]={};
        if (!readGeometricNumbers(input+4,values,4))
        {
            Serial.println(F("Usage: IKGO xMm yMm zMm toolPitchDeg"));
            return;
        }
        const GeometricKinematics::Point3 tip={values[0],values[1],values[2]};
        geometricIKMove(tip,values[3]);
        return;
    }

    // New geometric-model diagnostics. Handle before legacy 1-char parser.
    // Neither command moves the arm or changes IK preview state.
    const bool isGFK =
        (strncmp(input,"GFK",3)==0 || strncmp(input,"gfk",3)==0) &&
        (input[3]=='\0' || input[3]==' ' || input[3]=='\t');
    const bool isGIK =
        (strncmp(input,"GIK",3)==0 || strncmp(input,"gik",3)==0) &&
        (input[3]=='\0' || input[3]==' ' || input[3]=='\t');
    if (isGFK)
    {
        runGeometricFK(input+3);
        return;
    }
    if (isGIK)
    {
        runGeometricIK(input+3);
        return;
    }

    // LIFT gridX gridY finalZ(cm) -- keep physical X/Y approximately constant during
    // a source-tower rise.  Pre-plan ALL intermediate IK poses, then execute
    // short, smooth joint-space legs.  X/Y tracking is MODEL-BASED only.
    // Example, starting from the verified source-top elbow-up pose:
    //   Q 85.6 -27.4 -60 -89.3 -7.2
    //   LIFT -2 14 10.35
    if ((input[0]=='L' || input[0]=='l') &&
        (input[1]=='I' || input[1]=='i') &&
        (input[2]=='F' || input[2]=='f') &&
        (input[3]=='T' || input[3]=='t') &&
        (input[4]=='\0' || input[4]==' ' || input[4]=='\t'))
    {
        if (!initialized || armState != ArmState::IDLE ||
            autoTransferActive() || blockTransferActive()) {
            Serial.println(F("LIFT refused: initialize and finish/cancel any transfer first."));
            return;
        }
        char *p=input+4;
        float value[3]={};
        char *end;
        for(uint8_t i=0;i<3;i++) {
            skipSpaces(p);
            value[i]=strtod(p,&end);
            if(end==p || !isfinite(value[i])) {
                Serial.println(F("Usage: LIFT gridX gridY finalZ_cm"));
                return;
            }
            p=end;
        }
        skipSpaces(p);
        if(*p) {
            Serial.println(F("Usage: LIFT gridX gridY finalZ_cm"));
            return;
        }

        const Pose startingPose=getCurrentPose();
        const CartesianPoint start=forwardKinematics(startingPose);
        const float targetX=gridXToCm(value[0],value[1]), targetY=gridYToCm(value[1]), targetZ=value[2];
        const float horizontalError=hypotf(start.x-targetX,start.y-targetY);
        const float rise=targetZ-start.z;
        if(!isfinite(start.x) || !isfinite(start.y) || !isfinite(start.z) ||
           horizontalError>0.80f || localCalibrationWeight(startingPose)<0.55f) {
            Serial.println(F("LIFT refused: start pose is not sufficiently calibrated/aligned."));
            Serial.println(F("Move to a measured pickup pose first; check F."));
            return;
        }
        if(rise<0.20f || rise>6.0f || targetZ>25.0f) {
            Serial.println(F("LIFT refused: target must be 0.2 to 6.0 cm ABOVE start."));
            return;
        }
        // 0.5-cm Cartesian targets; max 12 legs, fully preplanned before motion.
        const uint8_t steps=(uint8_t)ceilf(rise/0.50f);
        if(steps==0 || steps>12) {
            Serial.println(F("LIFT refused: unsupported rise length."));
            return;
        }
        Pose waypoints[12];
        Pose previous=startingPose;
        CartesianPoint previousXYZ=start;
        selectedPreview=-1;
        previewCount=0;
        ikStepArmed=false;
        Serial.println(F("LIFT: pre-solving vertical waypoints; NO motion yet..."));
        for(uint8_t k=0;k<steps;k++) {
            const CartesianPoint goal={targetX,targetY,start.z+rise*(k+1)/steps};
            IKCandidate options[4];
            const uint8_t n=inverseKinematics(goal,options,4);
            int8_t chosen=-1;
            float bestScore=1e20f;
            for(uint8_t i=0;i<n;i++) {
                const Pose &candidate=options[i].pose;
                if(!poseWithinJointLimits(candidate,false)) continue;
                float biggest=0.0f;
                for(uint8_t j=0;j<JOINT_COUNT;j++)
                    biggest=fmaxf(biggest,fabsf(candidate.deg[j]-previous.deg[j]));
                const float coverage=localCalibrationWeight(candidate);
                if(biggest>10.0f || options[i].errorCm>0.40f || coverage<0.30f)
                    continue;
                // Reject sharp sideways excursions or downward dips in the
                // PREDICTED intermediate joint-space trajectory.
                bool continuous=true;
                const CartesianPoint next=forwardKinematics(candidate);
                for(uint8_t s=1;s<4;s++) {
                    Pose between={};
                    const float f=0.25f*s;
                    for(uint8_t j=0;j<JOINT_COUNT;j++)
                        between.deg[j]=previous.deg[j]+f*(candidate.deg[j]-previous.deg[j]);
                    const CartesianPoint mid=forwardKinematics(between);
                    if(!isfinite(mid.x)||!isfinite(mid.y)||!isfinite(mid.z)||
                       hypotf(mid.x-targetX,mid.y-targetY)>0.70f ||
                       mid.z<previousXYZ.z-0.25f || mid.z>next.z+0.35f) {
                        continuous=false;
                        break;
                    }
                }
                if(!continuous)continue;
                const float score=0.10f*biggest+4.0f*options[i].errorCm+
                                  1.5f*(1.0f-coverage);
                if(score<bestScore) {bestScore=score;chosen=i;}
            }
            if(chosen<0) {
                Serial.print(F("LIFT refused BEFORE motion at Z="));
                Serial.print(goal.z,2);
                Serial.println(F(" cm: no continuous calibrated candidate."));
                return;
            }
            waypoints[k]=options[chosen].pose;
            previous=waypoints[k];
            previousXYZ=forwardKinematics(previous);
            Serial.print(F("  Step "));Serial.print(k+1);
            Serial.print('/');Serial.print(steps);
            Serial.print(F(" model XYZ: "));
            Serial.print(previousXYZ.x,2);Serial.print(' ');
            Serial.print(previousXYZ.y,2);Serial.print(' ');
            Serial.println(previousXYZ.z,2);
        }
        Serial.println(F("LIFT preflight passed. Moving now; X aborts motion."));
        for(uint8_t k=0;k<steps;k++) {
            if(!movePose(waypoints[k])) {
                Serial.println(F("LIFT stopped or aborted. No further steps executed."));
                return;
            }
        }
        const CartesianPoint estimate=forwardKinematics(getCurrentPose());
        Serial.print(F("LIFT completed. Predicted XYZ cm: "));
        Serial.print(estimate.x,2);Serial.print(' ');
        Serial.print(estimate.y,2);Serial.print(' ');
        Serial.println(estimate.z,2);
        Serial.println(F("Measure ACTUAL jaw center; model does not sense position."));
        return;
    }

    // One-command five-object showcase; T1/T2 refer to elbow branches.
    // DE MO? (use DEMO CHECK 1, DEMO CHECK 2, DEMO 1, DEMO 2)
    if ((strncmp(input,"DEMO",4)==0 || strncmp(input,"demo",4)==0) &&
        (input[4]=='\0' || input[4]==' ' || input[4]=='\t')) {
        char *cursor=input+4;
        skipSpaces(cursor);
        bool checkOnly=false;
        if ((strncmp(cursor,"CHECK",5)==0 || strncmp(cursor,"check",5)==0) &&
            (cursor[5]=='\0'||cursor[5]==' '||cursor[5]=='\t')) {
            cursor+=5;
            skipSpaces(cursor);
            checkOnly=true;
        }
        if(autoTransferActive() || blockTransferActive()) {
            Serial.println(F("DEMO refused: another transfer workflow is active."));return;
        }
        char *end=cursor;
        const long branch=strtol(cursor,&end,10);
        if(end==cursor || branch<1 || branch>2) {
            Serial.println(F("Usage: DEMO [CHECK] 1 or DEMO [CHECK] 2"));return;
        }
        cursor=end;skipSpaces(cursor);
        if(*cursor) {
            Serial.println(F("Usage: DEMO [CHECK] 1 or DEMO [CHECK] 2"));return;
        }
        previewCount=0;
        selectedPreview=-1;
        ikStepArmed=false;
        runFiveObjectDemo((uint8_t)branch,checkOnly);
        return;
    }

    // Multi-letter GO command: execute previously selected IK solution.
    // N x y z searches, T n selects, GO drives servos toward that pose.
    if ((input[0]=='G' || input[0]=='g') &&
        (input[1]=='O' || input[1]=='o') &&
        (input[2]=='\0' || input[2]==' ' || input[2]=='\t'))
    {
        char *tail=input+2;
        skipSpaces(tail);
        ikStepArmed=false;
        if (!initialized || armState != ArmState::IDLE ||
            autoTransferActive() || blockTransferActive())
        {
            Serial.println(F("GO refused: initialize arm and finish/cancel transfer first."));
            return;
        }
        // GO x y z: solve and execute candidate 1 in one command.
        // GO (no arguments): execute the pose previously selected with N/T.
        if (*tail) {
            float v[3];
            char *end=tail;
            for(uint8_t i=0;i<3;i++) {
                skipSpaces(tail);
                v[i]=strtod(tail,&end);
                if(end==tail || !isfinite(v[i])) {
                    Serial.println(F("Usage: GO [x y z] or N x y z / T n / GO"));
                    return;
                }
                tail=end;
            }
            skipSpaces(tail);
            if(*tail) {
                Serial.println(F("Usage: GO [x y z] or N x y z / T n / GO"));
                return;
            }
            previewTarget={gridXToCm(v[0],v[1]),gridYToCm(v[1]),v[2]};
            selectedPreview=-1;
            previewCount=0;
            Serial.println(F("GO: searching best-effort IK for direct XYZ..."));
            previewCount=inverseKinematics(previewTarget,previewCandidates,4);
            if(previewCount>0) {
                selectedPreview=0;
                Serial.print(F("GO: auto-selected best ranked candidate of "));
                Serial.println(previewCount);
            }
        }
        if (selectedPreview < 0 || selectedPreview >= previewCount)
        {
            Serial.println(F("GO refused: no candidate; try N x y z and T n."));
            return;
        }
        const IKCandidate candidate=previewCandidates[selectedPreview];
        const Pose goal=candidate.pose;
        const float coverage=localCalibrationWeight(goal);
        // Best-effort physical trials: allow approximate/out-of-calibration IK.
        // Servo joint limits and finite values are still mandatory.
        if (!poseWithinJointLimits(goal,false) ||
            !isfinite(previewTarget.x) || !isfinite(previewTarget.y) ||
            !isfinite(previewTarget.z) || !isfinite(candidate.errorCm))
        {
            Serial.println(F("GO refused: invalid target, angles, or numerical solution."));
            return;
        }
        if (candidate.errorCm>0.30f || coverage<0.30f) {
            Serial.println(F("WARNING: BEST-EFFORT IK. Pose is approximate/unverified."));
            Serial.println(F("The motor pose may NOT reach the entered XYZ."));
            Serial.println(F("Keep a physical servo power cutoff available."));
        }
        Serial.print(F("GO selected solution "));Serial.println(selectedPreview+1);
        Serial.print(F("Target XYZ (cm): "));
        Serial.print(previewTarget.x,2);Serial.print(' ');
        Serial.print(previewTarget.y,2);Serial.print(' ');
        Serial.println(previewTarget.z,2);
        Serial.print(F("Commanded joint pose: "));printPose(goal);
        Serial.print(F("Model residual (cm): "));Serial.println(candidate.errorCm,2);
        Serial.print(F("Local calibration coverage: "));Serial.println(coverage,3);
        Serial.println(F("GO executing smooth joint-space trajectory. No collision detection."));
        // Invalidate selection BEFORE moving to prevent accidental retrigger.
        selectedPreview=-1;
        previewCount=0;
        const bool ok=movePose(goal); // Existing quintic planner; X abort supported.
        if (ok)
        {
            const CartesianPoint predicted=forwardKinematics(getCurrentPose());
            Serial.println(F("GO completed. Measure ACTUAL jaw-center XYZ with ruler."));
            Serial.print(F("Predicted jaw-center XYZ (cm): "));
            Serial.print(predicted.x,2);Serial.print(' ');
            Serial.print(predicted.y,2);Serial.print(' ');
            Serial.println(predicted.z,2);
            Serial.println(F("Print F for further model diagnostics."));
        }
        else Serial.println(F("GO failed or aborted. Inspect robot before further motion."));
        return;
    }

    // AUTO [CHECK] sx sy pickupZ [dx dy dropZ]
    // Completely automatic single-cube sequence using incremental XYZ paths.
    // The old Z supervised workflow is intentionally unchanged.
    if ((strncmp(input,"AUTO",4)==0 || strncmp(input,"auto",4)==0) &&
        (input[4]=='\0' || input[4]==' ' || input[4]=='\t')) {
        char *cursor=input+4;
        skipSpaces(cursor);
        bool dryRun=false;
        if ((strncmp(cursor,"CHECK",5)==0 || strncmp(cursor,"check",5)==0) &&
            (cursor[5]=='\0' || cursor[5]==' ' || cursor[5]=='\t')) {
            dryRun=true; cursor+=5;
        }
        if(autoTransferActive() || blockTransferActive()) {
            Serial.println(F("AUTO refused: another transfer is active."));return;
        }
        float args[6]={0,0,0,5.0f,5.0f,1.27f}; // XY entered in grid squares
        char *end;
        for(uint8_t i=0;i<3;i++) {
            skipSpaces(cursor);
            args[i]=strtod(cursor,&end);
            if(end==cursor || !isfinite(args[i])) {
                Serial.println(F("Usage: AUTO [CHECK] sx sy pickupZ [dx dy dropZ]"));return;
            }
            cursor=end;
        }
        skipSpaces(cursor);
        if(*cursor) {
            for(uint8_t i=3;i<6;i++) {
                args[i]=strtod(cursor,&end);
                if(end==cursor || !isfinite(args[i])) {
                    Serial.println(F("Usage: AUTO [CHECK] sx sy pickupZ [dx dy dropZ]"));return;
                }
                cursor=end;skipSpaces(cursor);
            }
        }
        if(*cursor) {
            Serial.println(F("Usage: AUTO [CHECK] sx sy pickupZ [dx dy dropZ]"));return;
        }
        previewCount=0;selectedPreview=-1;ikStepArmed=false;
        runSingleAutoTransfer(gridXToCm(args[0],args[1]),gridYToCm(args[1]),args[2],
                              gridXToCm(args[3],args[4]),gridYToCm(args[4]),args[5],dryRun);
        return;
    }

    // Multi-letter STACK command: source XY and number of cubes.
    // All three transfers are executed in sequence, but only if all
    // 6*count IK waypoints pass strict preflight checks.
    if (strncmp(input, "STACK", 5)==0 || strncmp(input, "stack", 5)==0) {
        char *cursor=input+5;
        if (*cursor && *cursor!=' ' && *cursor!='\t') {
            Serial.println(F("Usage: STACK [CHECK] sourceX sourceY count [destX destY]"));return;
        }
        skipSpaces(cursor);
        bool preflightOnly=false;
        if ((strncmp(cursor,"CHECK",5)==0 || strncmp(cursor,"check",5)==0) &&
            (cursor[5]=='\0' || cursor[5]==' ' || cursor[5]=='\t')) {
            preflightOnly=true;
            cursor+=5;
        }
        if(autoTransferActive() || blockTransferActive()) {
            Serial.println(F("STACK refused: cancel current transfer first."));return;
        }
        float args[4]={0,0,5.0f,5.0f}; // XY entered in grid squares
        char *end;
        for(uint8_t j=0;j<2;j++) {
            skipSpaces(cursor);
            args[j]=strtod(cursor,&end);
            if(end==cursor || !isfinite(args[j])) {
                Serial.println(F("Usage: STACK [CHECK] sourceX sourceY count [destX destY]"));return;
            }
            cursor=end;
        }
        skipSpaces(cursor);
        long count=strtol(cursor,&end,10);
        if(end==cursor || count<1 || count>3) {
            Serial.println(F("STACK requires 1, 2 or 3 cubes."));return;
        }
        cursor=end;
        skipSpaces(cursor);
        if(*cursor) {
            for(uint8_t j=2;j<4;j++) {
                args[j]=strtod(cursor,&end);
                if(end==cursor || !isfinite(args[j])) {
                    Serial.println(F("Usage: STACK [CHECK] sourceX sourceY count [destX destY]"));return;
                }
                cursor=end;skipSpaces(cursor);
            }
        }
        if(*cursor) {
            Serial.println(F("Usage: STACK [CHECK] sourceX sourceY count [destX destY]"));return;
        }
        previewCount=0;selectedPreview=-1;ikStepArmed=false;
        runStackTransfer(gridXToCm(args[0],args[1]),gridYToCm(args[1]),(uint8_t)count,
                         gridXToCm(args[2],args[3]),gridYToCm(args[3]),preflightOnly);
        return;
    }

    char command =
        *input++;


    if (
        command >= 'a' &&
        command <= 'z'
    )
    {
        command -=
            ('a' - 'A');
    }


    /*
        Require whitespace after command unless no parameters exist.
    */

    if (
        *input &&
        *input != ' ' &&
        *input != '\t'
    )
    {
        Serial.println(
            F("Bad command. Type ?")
        );

        return;
    }


    skipSpaces(input);

    // Any unrelated motion/command invalidates an armed trial.
    if (command != 'V' && command != 'Y' && command != 'T')
        ikStepArmed = false;
    if (command == 'I' || command == 'A' || command == 'Q' ||
        command == 'J' || command == 'P' || command == 'L' ||
        command == 'G' || command == 'H' || command == 'D' ||
        command == 'M' || command == 'E' || command == 'R' || command == 'O' ||
        command == 'C' || command == 'K')
    {
        previewCount = 0;
        selectedPreview = -1;
    }

    // While paused, only manual Q positioning and read-only diagnostics may
    // run outside the Z control flow. This prevents accidental unrelated grip
    // or automatic actions from silently invalidating the transfer stage.
    if (autoTransferActive() && command != 'Z' && command != 'Q' &&
        command != 'F' && command != 'S' && command != '?' && command != 'X') {
        Serial.println(F("AUTO paused. Use Q for alignment, Z C to resume, or Z X to cancel."));
        return;
    }

    // E x y z [solution] = direct Cartesian IK movement, no gripping.
    // Limited to small, calibrated joint changes because geometric collision
    // detection and physical position feedback are not available.
    if (command == 'E')
    {
        if (!initialized || armState != ArmState::IDLE || blockTransferActive()) {
            Serial.println(F("E rejected: initialize arm and return to IDLE first."));
            return;
        }
        float xyz[3];
        char *cursor=input, *end;
        for (uint8_t i=0; i<3; ++i) {
            skipSpaces(cursor);
            xyz[i]=strtod(cursor,&end);
            if (end==cursor || !isfinite(xyz[i])) {
                Serial.println(F("Usage: E x y z [solution 1..4]"));return;
            }
            cursor=end;
        }
        skipSpaces(cursor);
        uint8_t requested=0;
        if (*cursor) {
            long val=strtol(cursor,&end,10);
            if (end==cursor || val<1 || val>4) {
                Serial.println(F("E solution must be between 1 and 4."));return;
            }
            requested=(uint8_t)val;
            cursor=end;skipSpaces(cursor);
        }
        if (*cursor) {Serial.println(F("Usage: E x y z [solution 1..4]"));return;}
        const CartesianPoint target={gridXToCm(xyz[0],xyz[1]),gridYToCm(xyz[1]),xyz[2]};
        if (!pointOnGraph(target)) {
            Serial.println(F("E rejected: outside graph bounds."));return;
        }
        Serial.println(F("E: solving direct Cartesian target (may take time)..."));
        IKCandidate candidates[4];
        const uint8_t count=inverseKinematics(target,candidates,4);
        const Pose current=getCurrentPose();
        int best=-1;
        float bestTravel=1.0e9f;
        for (uint8_t i=0; i<count; ++i) {
            const IKCandidate &c=candidates[i];
            const float coverage=localCalibrationWeight(c.pose);
            float travel=0.0f, maxStep=0.0f;
            for (uint8_t j=0; j<JOINT_COUNT; ++j) {
                const float diff=fabsf(c.pose.deg[j]-current.deg[j]);
                travel+=diff;
                if (diff>maxStep) maxStep=diff;
            }
            const bool eligible=isfinite(c.errorCm) && c.errorCm<=0.30f &&
                isfinite(coverage) && coverage>=0.55f &&
                poseWithinJointLimits(c.pose,false) && maxStep<=12.0f;
            Serial.print(F("  "));Serial.print(i+1);
            Serial.print(F(": residual="));Serial.print(c.errorCm,2);
            Serial.print(F(" cm, coverage="));Serial.print(coverage,3);
            Serial.print(F(", max joint change="));Serial.print(maxStep,1);
            Serial.println(eligible?F(" deg, eligible"):F(" deg, REJECTED"));
            if (requested && requested!=(uint8_t)(i+1)) continue;
            if (eligible && travel<bestTravel) {best=(int)i;bestTravel=travel;}
        }
        if (best<0) {
            Serial.println(F("E canceled: no sufficiently calibrated nearby solution."));
            Serial.println(F("Use N/T for preview, or move safely closer using a verified Q pose."));
            return;
        }
        const Pose goal=candidates[best].pose;
        Serial.print(F("E selected solution "));Serial.println(best+1);
        Serial.print(F("E goal angles: "));printPose(goal);
        Serial.println(F("WARNING: collision avoidance and grip orientation are unverified."));
        Serial.println(F("Executing direct IK joint-space move; keep physical cutoff accessible."));
        const bool ok=movePose(goal);
        Serial.println(ok?F("E completed. Measure actual jaw-center XYZ; use F for model prediction."):
                          F("E failed/aborted. Inspect arm before further movement."));
        return;
    }

    // Z x y z [solution]: opt-in autonomous single-cube transfer.
    if (command == 'Z')
    {
        char *option=input;
        skipSpaces(option);
        if ((*option == 'C' || *option == 'c') && !option[1]) {
            continueAutoTransfer();return;
        }
        if ((*option == 'S' || *option == 's') && !option[1]) {
            printAutoTransferStatus();return;
        }
        if ((*option == 'X' || *option == 'x') && !option[1]) {
            cancelAutoTransfer();return;
        }
        if(autoTransferActive()) {
            Serial.println(F("AUTO paused; use Z S, Z C or Z X."));return;
        }
        char *cursor=input, *end;
        float v[3];
        for(uint8_t i=0;i<3;i++) {
            skipSpaces(cursor);
            v[i]=strtod(cursor,&end);
            if(end==cursor || !isfinite(v[i])) {
                Serial.println(F("Usage: Z x y z [pickup_solution] | Z C | Z S | Z X"));return;
            }
            cursor=end;
        }
        skipSpaces(cursor);
        uint8_t selected=0;
        if(*cursor) {
            long value=strtol(cursor,&end,10);
            if(end==cursor || value<1 || value>4) {
                Serial.println(F("Optional pickup solution must be 1..4."));return;
            }
            cursor=end;skipSpaces(cursor);
            selected=(uint8_t)value;
        }
        if(*cursor) {Serial.println(F("Usage: Z x y z [pickup_solution] | Z C | Z S | Z X"));return;}
        previewCount=0;selectedPreview=-1;ikStepArmed=false;
        if(blockTransferActive()) {
            Serial.println(F("Cancel supervised B workflow first using B X."));return;
        }
        runAutoTransfer(gridXToCm(v[0],v[1]),gridYToCm(v[1]),v[2],selected);
        return;
    }

    // --------------------------------------------------------------
    // SUPERVISED BLOCK TRANSFER (no automatic IK movement)
    // B x y z: begin with cube CENTER coordinate.
    // B X: cancel workflow; U: confirm measured checkpoint;
    // B S: reprint current checkpoint.
    // --------------------------------------------------------------
    if (command == 'B')
    {
        char *cursor=input;
        skipSpaces(cursor);
        if ((*cursor == 'X' || *cursor == 'x') && !cursor[1]) {
            cancelBlockTransfer(); return;
        }
        if ((*cursor == 'S' || *cursor == 's') && !cursor[1]) {
            printBlockTransferStatus(); return;
        }
        float v[3];
        bool valid=true;
        for (uint8_t i=0; i<3; ++i) {
            skipSpaces(cursor);
            char *end;
            v[i]=strtod(cursor,&end);
            if (end==cursor || !isfinite(v[i])) {valid=false;break;}
            cursor=end;
        }
        if (valid) {skipSpaces(cursor); if (*cursor) valid=false;}
        if (!valid) {Serial.println(F("Usage: B x y z | B S | B X"));return;}
        beginBlockTransfer(gridXToCm(v[0],v[1]),gridYToCm(v[1]),v[2]);
        return;
    }
    if (command == 'U' && !*input)
    {
        advanceBlockTransfer();
        return;
    }

    // --------------------------------------------------------------
    // HELP
    // --------------------------------------------------------------

    if (command == '?')
    {
        printMenu();

        return;
    }


    // --------------------------------------------------------------
    // STATUS
    // --------------------------------------------------------------

    if (command == 'S')
    {
        printStatus();

        return;
    }


    // --------------------------------------------------------------
    // INITIALIZE
    // --------------------------------------------------------------

    if (
        command == 'I' &&
        !*input
    )
    {
        initializeArm();

        return;
    }

    // --------------------------------------------------------------
    // A = AUTOMATIC THREE-OBJECT STACKING ROUTINE
    // --------------------------------------------------------------

    if (
        command == 'A' &&
        !*input
    )
    {
        runAutomaticStackingSequence();

        return;
    }

    // --------------------------------------------------------------
    // F = DIAGNOSTIC FORWARD KINEMATICS FOR LAST COMMANDED POSE
    // N x y z = DIAGNOSTIC POSITION-ONLY IK, NEVER MOVES THE ARM
    // --------------------------------------------------------------
    if (command == 'F' && !*input)
    {
        Pose current = getCurrentPose();
        CartesianPoint raw = rawForwardKinematics(current);
        CartesianPoint p = forwardKinematics(current);
        Serial.print(F("RAW DH FK (cm): "));
        Serial.print(raw.x, 2); Serial.print(F(" "));
        Serial.print(raw.y, 2); Serial.print(F(" "));
        Serial.println(raw.z, 2);
        Serial.print(F("Nearest calibration coverage (NOT accuracy): "));
        Serial.println(localCalibrationWeight(current), 3);
        Serial.print(F("EXPERIMENTAL FK (cm): "));
        Serial.print(p.x, 2); Serial.print(F(" "));
        Serial.print(p.y, 2); Serial.print(F(" "));
        Serial.println(p.z, 2);
        ToolAxis axis = predictedToolAxis(getCurrentPose());
        Serial.print(F("Model DH tool +Z axis XYZ: "));
        Serial.print(axis.x, 3); Serial.print(F(" "));
        Serial.print(axis.y, 3); Serial.print(F(" "));
        Serial.println(axis.z, 3);
        Serial.println(F("Jaw pointing direction versus tool +Z is NOT calibrated."));
        Serial.println(F("MODEL UNVERIFIED: compare with ruler before trusting."));
        return;
    }
    if (command == 'N')
    {
        // Every new request invalidates the previous selection, even on errors.
        previewCount = 0;
        selectedPreview = -1;
        ikStepArmed = false;
        float v[3];
        char *cursor=input;
        bool valid=true;
        for(uint8_t i=0;i<3;i++) {
            skipSpaces(cursor);
            char *end;
            v[i]=strtod(cursor,&end);
            if(end==cursor || !isfinite(v[i])) {valid=false;break;}
            cursor=end;
        }
        if(valid) {skipSpaces(cursor); if(*cursor) valid=false;}
        if(!valid) {Serial.println(F("Usage: N x y z"));return;}
        previewTarget={gridXToCm(v[0],v[1]),gridYToCm(v[1]),v[2]};
        if(!pointOnGraph(previewTarget)) {
            Serial.println(F("NOTICE: target outside marked graph; searching bounded best-effort IK anyway."));
        }
        Serial.println(F("Searching diagnostic IK; please wait..."));
        previewCount=inverseKinematics(previewTarget,previewCandidates,4);
        Serial.print(F("IK candidates (including best-effort estimates): "));
        Serial.println(previewCount);
        for(uint8_t i=0;i<previewCount;i++) {
            Serial.print(i+1);Serial.print(F(": "));
            printPose(previewCandidates[i].pose);
            Serial.print(F("   predicted error cm="));
            Serial.print(previewCandidates[i].errorCm,2);
            Serial.print(F("  coverage="));
            Serial.println(localCalibrationWeight(previewCandidates[i].pose),3);
        }
        if(previewCount && previewCandidates[0].errorCm>0.75f)
            Serial.println(F("NO CLOSE MATCH: candidates are estimates of the nearest reachable model poses."));
        Serial.println(F("Enter T 1 (or another number) for a detailed PREVIEW."));
        Serial.println(F("Model solutions are not physically validated. NO MOTION."));
        return;
    }

    // T n = Select one of the latest IK candidates for inspection ONLY.
    // Does not call movePose() or write to servos.
    if (command == 'T')
    {
        ikStepArmed = false;
        char *cursor=input;
        skipSpaces(cursor);
        char *end;
        long number=strtol(cursor,&end,10);
        if(end==cursor) {
            Serial.println(F("Usage: T 1 (after N x y z)"));return;
        }
        cursor=end;skipSpaces(cursor);
        if(*cursor || number<1 || number>previewCount) {
            Serial.println(F("Invalid index; run N then select 1..candidate count."));
            return;
        }
        selectedPreview=(int8_t)(number-1);
        ikStepArmed = false;
        const IKCandidate &candidate=previewCandidates[selectedPreview];
        const Pose &q=candidate.pose;
        CartesianPoint p=forwardKinematics(q);
        ToolAxis axis=predictedToolAxis(q);
        bool limits=poseWithinJointLimits(q,false);
        Pose current=getCurrentPose();
        float travel=0;
        for(uint8_t j=0;j<JOINT_COUNT;j++)
            travel+=fabsf(q.deg[j]-current.deg[j]);
        Serial.println(F("===== IK SOLUTION PREVIEW ====="));
        Serial.print(F("Selected candidate: "));Serial.println(number);
        Serial.print(F("Requested XY grid: "));
        Serial.print(cmToGridX(previewTarget.x,previewTarget.y),2);Serial.print(' ');
        Serial.println(cmToGridY(previewTarget.y),2);
        Serial.print(F("Target XYZ physical cm: "));
        Serial.print(previewTarget.x,2);Serial.print(' ');
        Serial.print(previewTarget.y,2);Serial.print(' ');
        Serial.println(previewTarget.z,2);
        Serial.print(F("Pose [base shoulder elbow yaw roll]: "));
        printPose(q);
        Serial.print(F("Model FK XYZ cm: "));
        Serial.print(p.x,2);Serial.print(' ');
        Serial.print(p.y,2);Serial.print(' ');
        Serial.println(p.z,2);
        Serial.print(F("Model position residual cm: "));
        Serial.println(candidate.errorCm,2);
        Serial.print(F("Within servo joint limits: "));
        Serial.println(limits?F("YES"):F("NO"));
        Serial.print(F("Summed joint travel from commanded pose: "));
        Serial.print(travel,1);Serial.println(F(" deg"));
        Serial.print(F("Model DH tool +Z axis XYZ: "));
        Serial.print(axis.x,3);Serial.print(' ');
        Serial.print(axis.y,3);Serial.print(' ');
        Serial.println(axis.z,3);
        Serial.println(F("Tool axis is NOT a calibrated jaw-down angle."));
        Serial.println(F("Geometric collision detection is NOT implemented."));
        Serial.print(F("Candidate calibration coverage (NOT accuracy): "));
        Serial.println(localCalibrationWeight(candidate.pose), 3);
        if (localCalibrationWeight(candidate.pose) < 0.30f)
            Serial.println(F("WARNING: sparse calibration; physical position may be inaccurate."));
        Serial.println(F("Selection saved. Send GO to physically move to this estimated pose."));
        Serial.println(F("==============================="));
        return;
    }

    // V: arm ONE 3-degree-per-joint incremental approach step to a selected
    // IK candidate. Y: explicitly confirm that ONE step.
    // No automatic execution of the full IK pose is allowed.
    if (command == 'V' && !*input)
    {
        ikStepArmed = false;
        if (!initialized || armState != ArmState::IDLE ||
            selectedPreview < 0 || selectedPreview >= previewCount)
        {
            Serial.println(F("V rejected: initialize, remain IDLE, then N and T."));
            return;
        }
        const IKCandidate &candidate = previewCandidates[selectedPreview];
        if (!poseWithinJointLimits(candidate.pose, false) ||
            !pointOnGraph(previewTarget) ||
            !isfinite(candidate.errorCm) ||
            candidate.errorCm > IK_MAX_MODEL_ERROR_CM ||
            localCalibrationWeight(candidate.pose) < 0.30f)
        {
            Serial.println(F("V rejected: IK model error or joint/graph limits."));
            return;
        }
        Pose current = getCurrentPose();
        float largest = 0.0f;
        for (uint8_t j=0; j<JOINT_COUNT; ++j)
        {
            const float delta = fabsf(candidate.pose.deg[j]-current.deg[j]);
            if (delta > largest) largest = delta;
        }
        if (largest < 0.1f)
        {
            Serial.println(F("Already at commanded candidate angles."));
            return;
        }
        const float fraction = largest > IK_MAX_JOINT_STEP_DEG ?
            IK_MAX_JOINT_STEP_DEG / largest : 1.0f;
        Pose step = current;
        for (uint8_t j=0; j<JOINT_COUNT; ++j)
            step.deg[j] = current.deg[j] +
                fraction*(candidate.pose.deg[j]-current.deg[j]);

        if (!poseWithinJointLimits(step, false))
        {
            Serial.println(F("V rejected: step outside joint limits."));
            return;
        }
        Serial.println(F("==== IK MANUAL TRIAL STEP ===="));
        Serial.print(F("Next command angles: "));
        printPose(step);
        Serial.print(F("Largest joint change: "));
        Serial.print(largest * fraction, 1);
        Serial.println(F(" deg"));
        Serial.println(F("WARNING: NO geometric collision checking."));
        Serial.println(F("Check entire path for cables, self-contact, table and gripper."));
        Serial.println(F("Keep power cutoff accessible. If safe, send Y."));
        Serial.println(F("Y moves ONLY this small step. Any other command cancels."));
        ikStepArmed = true;
        return;
    }

    if (command == 'Y' && !*input)
    {
        if (!ikStepArmed || !initialized || armState != ArmState::IDLE ||
            selectedPreview < 0 || selectedPreview >= previewCount)
        {
            ikStepArmed = false;
            Serial.println(F("Y rejected: use N, T, then V before Y."));
            return;
        }
        ikStepArmed = false; // one-shot; even if move fails/aborts
        Pose current = getCurrentPose();
        const Pose &target = previewCandidates[selectedPreview].pose;
        if (!poseWithinJointLimits(target, false) ||
            localCalibrationWeight(target) < 0.30f)
        {
            Serial.println(F("Y rejected: candidate limits or weak calibration coverage."));
            return;
        }
        float largest = 0.0f;
        for (uint8_t j=0; j<JOINT_COUNT; ++j)
        {
            float diff = fabsf(target.deg[j]-current.deg[j]);
            if (diff > largest) largest = diff;
        }
        float fraction = largest > IK_MAX_JOINT_STEP_DEG ?
            IK_MAX_JOINT_STEP_DEG / largest : 1.0f;
        Pose step = current;
        for (uint8_t j=0; j<JOINT_COUNT; ++j)
            step.deg[j] = current.deg[j] +
                fraction*(target.deg[j]-current.deg[j]);

        if (!poseWithinJointLimits(step, false))
        {
            Serial.println(F("Y rejected: step outside joint limits."));
            return;
        }
        Serial.println(F("Executing one guarded IK trial step..."));
        if (movePose(step))
            Serial.println(F("Step complete. Inspect physically. V then Y to continue."));
        else
            Serial.println(F("Step failed/aborted. Do NOT continue without inspection."));
        return;
    }

    // --------------------------------------------------------------
    // All commands below require initialization.
    // --------------------------------------------------------------

    if (!initialized)
    {
        Serial.println(
            F("Type I to initialize first.")
        );

        return;
    }


    // --------------------------------------------------------------
    // Q = MOVE TO ARBITRARY POSE
    //
    // Q base shoulder elbow yaw roll
    // --------------------------------------------------------------

    if (command == 'Q')
    {
        if (
            armState == ArmState::HOLDING_OBJECT ||
            armState == ArmState::AT_DROP ||
            armState == ArmState::GRIP_TEST
        )
        {
            Serial.println(
                F("Q unavailable while object handling is active.")
            );

            return;
        }


        Pose pose;


        if (!parsePoseOnly(input, pose))
        {
            Serial.println(
                F("Q requires five valid angles:")
            );

            Serial.println(
                F("Q base shoulder elbow yaw roll")
            );

            return;
        }


        activeObject = -1;

        armState =
            ArmState::IDLE;


        movePose(pose);

        return;
    }


    // --------------------------------------------------------------
    // J = MOVE SINGLE JOINT
    //
    // J 1 angle = base
    // J 2 angle = shoulder
    // ...
    // J 5 angle = wrist roll
    // --------------------------------------------------------------

    if (command == 'J')
    {
        if (
            armState == ArmState::HOLDING_OBJECT ||
            armState == ArmState::AT_DROP ||
            armState == ArmState::GRIP_TEST
        )
        {
            Serial.println(
                F("J unavailable during object handling.")
            );

            return;
        }


        char *end;


        long jointNumber =
            strtol(
                input,
                &end,
                10
            );


        if (
            end == input ||
            jointNumber < 1 ||
            jointNumber > JOINT_COUNT
        )
        {
            Serial.println(
                F("J syntax: J joint angle")
            );

            return;
        }


        input = end;

        skipSpaces(input);


        float angle =
            strtod(
                input,
                &end
            );


        if (
            end == input ||
            !isfinite(angle)
        )
        {
            Serial.println(
                F("Invalid angle.")
            );

            return;
        }


        input = end;

        skipSpaces(input);


        if (*input)
        {
            Serial.println(
                F("Extra input after angle.")
            );

            return;
        }


        uint8_t jointIndex =
            (uint8_t)(jointNumber - 1);


        if (
            angle < safeJointMinDeg(jointIndex) ||
            angle > CAL[jointIndex].maxDeg
        )
        {
            Serial.print(F("Angle outside joint limits for "));
            Serial.print(JOINT_NAME[jointIndex]);
            Serial.print(F(": requested "));
            Serial.print(angle, 1);
            Serial.print(F(" deg, permitted "));
            Serial.print(safeJointMinDeg(jointIndex), 1);
            Serial.print(F(" .. "));
            Serial.print(CAL[jointIndex].maxDeg, 1);
            Serial.println(F(" deg."));

            return;
        }


        activeObject = -1;

        armState =
            ArmState::IDLE;


        Serial.print(
            F("Moving ")
        );

        Serial.println(
            JOINT_NAME[jointIndex]
        );


        moveJointToAngle(
            jointIndex,
            angle
        );


        return;
    }


    // --------------------------------------------------------------
    // P = SAVE + PREVIEW PICKUP
    // --------------------------------------------------------------

    if (command == 'P')
    {
        if (
            armState == ArmState::HOLDING_OBJECT ||
            armState == ArmState::AT_DROP
        )
        {
            Serial.println(
                F("Already holding an object.")
            );

            return;
        }


        Pose pose;
        int id;


        if (
            !parsePoseWithId(
                input,
                id,
                pose
            )
        )
        {
            Serial.println(
                F("P syntax:")
            );

            Serial.println(
                F("P ID base shoulder elbow yaw roll")
            );

            return;
        }


        objects[id].pickup =
            pose;


        objects[id].hasPickup =
            true;


        previewPickup(id);

        return;
    }


    // --------------------------------------------------------------
    // L = LOAD SAVED PICKUP
    // --------------------------------------------------------------

    if (command == 'L')
    {
        int id;


        if (!parseId(input, id))
        {
            Serial.println(
                F("L syntax: L ID")
            );

            return;
        }


        if (
            armState == ArmState::HOLDING_OBJECT ||
            armState == ArmState::AT_DROP
        )
        {
            Serial.println(
                F("Already holding an object.")
            );

            return;
        }


        if (!objects[id].hasPickup)
        {
            Serial.println(
                F("No saved pickup for that object.")
            );

            return;
        }


        previewPickup(id);

        return;
    }


    // --------------------------------------------------------------
    // G = GRIP TEST
    // --------------------------------------------------------------

    if (
        command == 'G' &&
        !*input
    )
    {
        if (
            armState !=
            ArmState::PICKUP_PREVIEW
        )
        {
            Serial.println(
                F("Preview a pickup pose first.")
            );

            return;
        }


        closeGripper();


        armState =
            ArmState::GRIP_TEST;


        Serial.println(
            F("Check grasp visually.")
        );

        Serial.println(
            F("H = confirm hold")
        );

        Serial.println(
            F("O = reopen gripper")
        );


        return;
    }


    // --------------------------------------------------------------
    // H = CONFIRM OBJECT HELD
    // --------------------------------------------------------------

    if (
        command == 'H' &&
        !*input
    )
    {
        if (
            armState !=
            ArmState::GRIP_TEST
        )
        {
            Serial.println(
                F("Use G to test the grip first.")
            );

            return;
        }


        armState =
            ArmState::HOLDING_OBJECT;


        Serial.print(
            F("Holding object ")
        );

        Serial.println(
            activeObject
        );


        return;
    }


    // --------------------------------------------------------------
    // D = SAVE DROP POSITION
    //
    // If currently holding this object:
    //     also move to the new destination.
    // --------------------------------------------------------------

    if (command == 'D')
    {
        Pose pose;
        int id;


        if (
            !parsePoseWithId(
                input,
                id,
                pose
            )
        )
        {
            Serial.println(
                F("D syntax:")
            );

            Serial.println(
                F("D ID base shoulder elbow yaw roll")
            );

            return;
        }


        objects[id].drop =
            pose;


        objects[id].hasDrop =
            true;


        if (
            armState != ArmState::HOLDING_OBJECT &&
            armState != ArmState::AT_DROP
        )
        {
            Serial.println(
                F("Drop pose saved.")
            );

            return;
        }


        if (id != activeObject)
        {
            Serial.println(
                F("That ID is not the object currently held.")
            );

            return;
        }


        armState =
            ArmState::HOLDING_OBJECT;


        Serial.println(
            F("Moving held object to destination.")
        );


        if (movePose(pose))
        {
            armState =
                ArmState::AT_DROP;


            Serial.println(
                F("At destination. Use R to release.")
            );
        }


        return;
    }


    // --------------------------------------------------------------
    // M = MOVE HELD OBJECT TO SAVED DROP
    // --------------------------------------------------------------

    if (command == 'M')
    {
        int id;


        if (!parseId(input, id))
        {
            Serial.println(
                F("M syntax: M ID")
            );

            return;
        }


        if (
            armState != ArmState::HOLDING_OBJECT &&
            armState != ArmState::AT_DROP
        )
        {
            Serial.println(
                F("No confirmed object is being held.")
            );

            return;
        }


        if (id != activeObject)
        {
            Serial.println(
                F("That is not the active object.")
            );

            return;
        }


        if (!objects[id].hasDrop)
        {
            Serial.println(
                F("No saved drop pose for that object.")
            );

            return;
        }


        armState =
            ArmState::HOLDING_OBJECT;


        if (
            movePose(
                objects[id].drop
            )
        )
        {
            armState =
                ArmState::AT_DROP;


            Serial.println(
                F("At saved drop pose. Use R.")
            );
        }


        return;
    }


    // --------------------------------------------------------------
    // R = RELEASE
    // --------------------------------------------------------------

    if (
        command == 'R' &&
        !*input
    )
    {
        if (
            armState !=
            ArmState::AT_DROP
        )
        {
            Serial.println(
                F("Robot must be at drop pose before release.")
            );

            return;
        }


        openGripper();


        armState =
            ArmState::IDLE;


        activeObject = -1;


        Serial.println(
            F("Object released.")
        );


        return;
    }


    // --------------------------------------------------------------
    // O = OPEN GRIPPER
    // --------------------------------------------------------------

    if (
        command == 'O' &&
        !*input
    )
    {
        if (
            armState == ArmState::HOLDING_OBJECT ||
            armState == ArmState::AT_DROP
        )
        {
            Serial.println(
                F("Holding confirmed. Use R at drop pose.")
            );

            return;
        }


        openGripper();


        if (activeObject >= 0)
        {
            armState =
                ArmState::PICKUP_PREVIEW;
        }

        else
        {
            armState =
                ArmState::IDLE;
        }


        return;
    }


    // --------------------------------------------------------------
    // C = CLOSE GRIPPER STANDALONE
    // --------------------------------------------------------------

    if (
        command == 'C' &&
        !*input
    )
    {
        if (
            armState != ArmState::IDLE
        )
        {
            Serial.println(
                F("Standalone C allowed only while IDLE.")
            );

            return;
        }


        closeGripper();

        return;
    }


    // --------------------------------------------------------------
    // K = CANCEL PICKUP / GRIP TEST
    // --------------------------------------------------------------

    if (
        command == 'K' &&
        !*input
    )
    {
        if (
            armState == ArmState::HOLDING_OBJECT ||
            armState == ArmState::AT_DROP
        )
        {
            Serial.println(
                F("Cannot cancel while holding confirmed object.")
            );

            return;
        }


        openGripper();


        activeObject = -1;


        armState =
            ArmState::IDLE;


        Serial.println(
            F("Pickup operation cancelled.")
        );


        return;
    }


    Serial.println(
        F("Unknown/incomplete command. Type ?")
    );
}


// ==================================================================
// HELP MENU
// ==================================================================

void printMenu()
{
    Serial.println();
    
    Serial.println(
        F("============== COMMANDS ==============")
    );
    Serial.println(F("GFK [b s e w] - NEW geometric FK: J4/J5/TIP XYZ in world mm; NO MOTION"));
    Serial.println(F("GIK xMm yMm zMm pitch - NEW geometric IK preview; NO MOTION"));
    Serial.println(F("IKGO xMm yMm zMm pitch - ANALYTIC IK + ACTUAL MOVEMENT (world mm)"));
    Serial.println(F("IKDEMO - four-waypoint MOVING demo using analytic IK"));
    Serial.println(F("  IKGO/IKDEMO: J5 unchanged; type X during movement to abort."));
    Serial.println(F("  GFK/GIK use world MILLIMETERS and physical TOOL TIP (not grid/jaw center)."));
    Serial.println(F("  GFK alone reads current COMMANDED pose; GFK b s e w is offline."));
    Serial.println(F("  GIK pitch: tool axis angle from world vertical in radial plane."));
    Serial.println(F("  GFK/GIK do NOT check geometry collisions or J2 sag."));
    Serial.println(F("F  - predict XYZ from current commanded pose (NO MOTION)"));
    Serial.println(F("N x y z  - 2-branch IK search; x/y grid squares, z cm"));
    Serial.println(F("T 1  - select and inspect candidate 1 (NO MOTION)"));
    Serial.println(F("GO x y z - search and MOVE; x/y grid squares, z cm"));
    Serial.println(F("GO - MOVE to IK pose selected with N x y z / T n"));
    Serial.println(F("LIFT x y finalZ - x/y grid squares, finalZ in cm"));
    Serial.println(F("AUTO [CHECK] sx sy pickupZ [dx dy dropZ] - complete single-cube transfer"));
    Serial.println(F("V  - preview ONE incremental IK step (max 3 deg/joint)"));
    Serial.println(F("Y  - confirm that ONE step; repeat V/Y carefully"));
    Serial.println(F("IK has NO geometric collision or calibrated grip-angle checks."));
    Serial.println(F("B x y z - supervised transfer; x/y grid squares, cube-center z cm"));
    Serial.println(F("Z x y z [solution] - supervised transfer; x/y grid, z cm"));
    Serial.println(F("STACK CHECK x y count [dx dy] - IK preflight ONLY; NO MOTION"));
    Serial.println(F("STACK x y count [dx dy] - fully automatic top-down tower transfer"));
    Serial.println(F("DEMO CHECK 1/2 - no-motion five-object IK/path preflight"));
    Serial.println(F("DEMO 1/2 - execute 5 objects in elbow-up / elbow-down family"));
    Serial.println(F("INPUT: all XYZ commands use X/Y = GRID SQUARES, Z = centimeters."));
    Serial.println(F("Printed grid: X/Y 0.95 cm/square through Y=-9."));
    Serial.println(F("Below Y=-9: mock-grid X 1 cm/square;"));
    Serial.println(F("Y=-9 to -10 gap approx 2 cm; lower Y 1 cm steps."));
    Serial.println(F("FK output and planner diagnostics remain PHYSICAL cm."));
    Serial.println(F("Example: STACK -2 14 3 -> source (-1.90,13.30 cm), drop (4.75,4.75 cm)."));
    Serial.println(F("E x y z [solution] - direct IK move, x/y grid, z cm"));
    Serial.println(F("B S - show transfer stage; B X - cancel transfer workflow"));
    Serial.println(F("U - confirm MEASURED checkpoint / operate grip at stages"));


    Serial.println(
        F("Angles are +CCW / -CW about each joint +Z.")
    );

    Serial.println(
        F("Pose order:")
    );

    Serial.println(
        F("base shoulder elbow wristYaw wristRoll")
    );

    Serial.println();


    Serial.println(
        F("I")
    );

    Serial.println(
        F("  Initialize / return to calibrated centers.")
    );


    Serial.println();


    Serial.println(
        F("J 1 20")
    );

    Serial.println(
        F("  Smoothly move one joint.")
    );

    Serial.println(
        F("  1=base 2=shoulder 3=elbow 4=yaw 5=roll")
    );


    Serial.println();


    Serial.println(
        F("Q 0 20 -30 10 -20")
    );

    Serial.println(
        F("  Smoothly move to arbitrary full pose.")
    );


    Serial.println();


    Serial.println(
        F("P 0 -20 15 -30 0 -20")
    );

    Serial.println(
        F("  Save and preview object 0 pickup.")
    );


    Serial.println();


    Serial.println(
        F("L 0")
    );

    Serial.println(
        F("  Move to previously saved pickup.")
    );


    Serial.println();


    Serial.println(
        F("G")
    );

    Serial.println(
        F("  Close gripper for grip test.")
    );


    Serial.println(
        F("H")
    );

    Serial.println(
        F("  Confirm visually that object is held.")
    );


    Serial.println(
        F("O")
    );

    Serial.println(
        F("  Open gripper.")
    );


    Serial.println(
        F("C")
    );

    Serial.println(
        F("  Close gripper while idle.")
    );


    Serial.println(
        F("K")
    );

    Serial.println(
        F("  Cancel pickup/grip test.")
    );


    Serial.println();


    Serial.println(
        F("D 0 25 10 -30 0 -20")
    );

    Serial.println(
        F("  Save drop pose; moves there if holding object 0.")
    );


    Serial.println();


    Serial.println(
        F("M 0")
    );

    Serial.println(
        F("  Move held object 0 to saved drop pose.")
    );


    Serial.println();


    Serial.println(
        F("R")
    );

    Serial.println(
        F("  Release object at drop pose.")
    );


    Serial.println();


    Serial.println(
        F("S")
    );

    Serial.println(
        F("  Print robot status.")
    );


    Serial.println();


    Serial.println(
        F("?")
    );

    Serial.println(
        F("A")
    );

    Serial.println(
        F("  Run full automatic three-object stacking sequence.")
    );

    Serial.println();

    Serial.println(
        F("  Print this menu.")
    );


    Serial.println();


    Serial.println(
        F("X")
    );

    Serial.println(
        F("  Abort CURRENT motion.")
    );


    Serial.println();


    // Display the SAME live limits enforced by the J command,
    // rather than stale hard-coded bounds.
    Serial.println(F("Joint bounds (configured operating limits):"));
    for (uint8_t i = 0; i < JOINT_COUNT; ++i)
    {
        Serial.print(F("  "));
        Serial.print(JOINT_NAME[i]);
        Serial.print(F(": "));
        Serial.print(safeJointMinDeg(i), 1);
        Serial.print(F(" .. "));
        Serial.println(CAL[i].maxDeg, 1);
    }


    Serial.println();


    Serial.println(
        F("IMPORTANT:")
    );

    Serial.println(
        F("Joint-limit checking is active.")
    );

    Serial.println(
        F("Full geometric collision checking requires")
    );

    Serial.println(
        F("the robot link dimensions / DH model.")
    );


    Serial.println(
        F("======================================")
    );

    Serial.println();
}



void serviceSerialCommands()
{
    /*
        Fixed-size serial buffer.

        This intentionally avoids Arduino String so the AVR heap
        doesn't become fragmented during long sessions.
    */
    while (Serial.available())
    {
        char c =
            Serial.read();


        // Ignore carriage return.
        if (c == '\r')
            continue;


        // ----------------------------------------------------------
        // Complete command line.
        // ----------------------------------------------------------

        if (c == '\n')
        {
            if (serialOverflow)
            {
                Serial.println(
                    F("Line too long; command ignored.")
                );
            }

            else
            {
                serialLine[serialLength] =
                    '\0';


                processLine(
                    serialLine
                );
            }


            serialLength = 0;

            serialOverflow = false;
        }


        // ----------------------------------------------------------
        // Store another character.
        // ----------------------------------------------------------

        else if (
            serialLength <
            sizeof(serialLine) - 1
        )
        {
            serialLine[serialLength++] =
                c;
        }


        // ----------------------------------------------------------
        // Input exceeded buffer.
        // ----------------------------------------------------------

        else
        {
            serialOverflow = true;
        }
    }
}