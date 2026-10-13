#include "ArmController.h"
#include "ServoController.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

ArmState armState = ArmState::UNINITIALIZED;
ObjectPose objects[MAX_OBJECTS] = {};
int activeObject = -1;
int currentUs[JOINT_COUNT] = {};
int gripperUs = GRIPPER_CENTER_US;
bool initialized = false;

// Pose conversion is still implemented in Robot.ino until the safety/API pass.
Pose getCurrentPose();

void openGripper()
{
    moveGripper(
        GRIPPER_OPEN_US
    );
}


// ==================================================================

void closeGripper()
{
    moveGripper(
        GRIPPER_CLOSE_US
    );
}


// ==================================================================
// INITIALIZATION
// ==================================================================

void initializeArm()
{
    if (
        armState == ArmState::HOLDING_OBJECT ||
        armState == ArmState::AT_DROP
    )
    {
        Serial.println(
            F("Release the object before INIT.")
        );

        return;
    }


    /*
        If we've ALREADY initialized, we know our commanded position.

        Therefore we can smoothly move to the calibrated zero pose.
    */

    if (initialized)
    {
        Pose zeroPose;


        for (
            uint8_t i = 0;
            i < JOINT_COUNT;
            ++i
        )
        {
            zeroPose.deg[i] = 0.0f;
        }


        Serial.println(
            F("Returning smoothly to calibrated zero pose.")
        );


        movePose(zeroPose);

        moveGripper(
            GRIPPER_CENTER_US
        );


        armState =
            ArmState::IDLE;


        activeObject = -1;

        return;
    }


    /*
        FIRST initialization is special.

        We have NO ENCODERS.

        Therefore the Arduino has no idea where the robot physically
        is before this first command.

        A smooth interpolation from an UNKNOWN starting pose is
        impossible.

        The user should manually place the arm reasonably near its
        calibrated center before typing I.
    */

    Serial.println(
        F("FIRST INITIALIZATION.")
    );

    Serial.println(
        F("Commanding calibrated centers directly.")
    );

    Serial.println(
        F("Keep robot and workspace clear.")
    );


    gripperUs =
        GRIPPER_CENTER_US;


    writeGripperPulse(gripperUs);


    for (
        uint8_t i = 0;
        i < JOINT_COUNT;
        ++i
    )
    {
        currentUs[i] =
            CAL[i].zeroUs;
        updateDisplay();

        writeJointPulse(i, currentUs[i]);
    }


    initialized = true;


    armState =
        ArmState::IDLE;


    activeObject = -1;


    delay(1000);


    Serial.println(
        F("Initialization complete.")
    );
}


// ==================================================================
// PICKUP PREVIEW
// ==================================================================

void previewPickup(int id)
{
    activeObject = id;


    openGripper();


    Serial.println(
        F("Moving to pickup preview.")
    );


    if (
        movePose(
            objects[id].pickup
        )
    )
    {
        armState =
            ArmState::PICKUP_PREVIEW;


        Serial.println(
            F("Check alignment.")
        );

        Serial.println(
            F("Use G to close gripper for grip test.")
        );
    }

    else
    {
        activeObject = -1;


        armState =
            ArmState::IDLE;
    }
}


// ==================================================================
// AUTOMATIC SEQUENCE HELPERS
// ==================================================================

Pose makePose(
    float base,
    float shoulder,
    float elbow,
    float wristYaw,
    float wristRoll
)
{
    Pose pose;

    pose.deg[J_BASE]       = base;
    pose.deg[J_SHOULDER]   = shoulder;
    pose.deg[J_ELBOW]      = elbow;
    pose.deg[J_WRIST_YAW]  = wristYaw;
    pose.deg[J_WRIST_ROLL] = wristRoll;

    return pose;
}


// ==================================================================

bool moveAuto(
    float base,
    float shoulder,
    float elbow,
    float wristYaw,
    float wristRoll,
    const char *description
)
{
    Serial.print(F("AUTO: "));
    Serial.println(description);

    Pose target =
        makePose(
            base,
            shoulder,
            elbow,
            wristYaw,
            wristRoll
        );

    if (!movePose(target))
    {
        Serial.print(F("AUTO STOPPED during: "));
        Serial.println(description);

        return false;
    }

    return true;
}


// ==================================================================
// FULL AUTOMATIC THREE-OBJECT STACKING SEQUENCE
// ==================================================================

// ==================================================================
// AUTOMATIC STATE HELPERS
// ==================================================================

void autoConfirmGrip(int objectId)
{
    activeObject = objectId;
    armState = ArmState::HOLDING_OBJECT;

    Serial.print(F("AUTO: Object "));
    Serial.print(objectId + 1);
    Serial.println(F(" assumed secured."));
}


// ==================================================================

void autoReleaseObject(int objectId)
{
    armState = ArmState::AT_DROP;

    Serial.print(F("AUTO: releasing Object "));
    Serial.print(objectId + 1);
    Serial.println(F("."));

    openGripper();

    activeObject = -1;
    armState = ArmState::IDLE;
}


// ==================================================================
// AUTOMATIC THREE-OBJECT STACKING SEQUENCE
// ==================================================================

bool runAutomaticStackingSequence()
{
    Serial.println();
    Serial.println(F("===================================="));
    Serial.println(F("STARTING AUTOMATIC STACKING SEQUENCE"));
    Serial.println(F("===================================="));


    // --------------------------------------------------------------
    // Don't start automatic mode in the middle of a manual operation.
    // --------------------------------------------------------------

    if (
        armState == ArmState::HOLDING_OBJECT ||
        armState == ArmState::AT_DROP ||
        armState == ArmState::GRIP_TEST
    )
    {
        Serial.println(
            F("AUTO rejected: finish/cancel current object operation first.")
        );

        return false;
    }

    // --------------------------------------------------------------
    // INITIALIZE
    // --------------------------------------------------------------

    Serial.println(F("AUTO: initializing arm."));

    initializeArm();

    if (!initialized)
    {
        Serial.println(F("AUTO failed to initialize."));
        return false;
    }

    activeObject = -1;
    armState = ArmState::IDLE;

    // ==============================================================
    // OBJECT 1
    // ==============================================================

    Serial.println();
    Serial.println(F("---------- OBJECT 1 ----------"));

    openGripper();

    // --------------------------------------------------------------
    // Move into general pickup area.
    // --------------------------------------------------------------

    if (!moveAuto(
        30, -30, -50, -90, 0,
        "Object 1 - pre-grasp"
    ))
        return false;

    // --------------------------------------------------------------
    // Final pickup pose.
    // --------------------------------------------------------------

    if (!moveAuto(
        37, -53, -50, -88, 0,
        "Object 1 - grasp"
    ))
        return false;

    Serial.println(F("AUTO: closing gripper on Object 1."));
    closeGripper();
    autoConfirmGrip(0);

    // --------------------------------------------------------------
    // Move directly to Object 1 drop.
    // --------------------------------------------------------------

    if (!moveAuto(
        80, -41, -73, -75, -55,
        "Object 1 - place"
    ))
        return false;


    autoReleaseObject(0);

    // ==============================================================
    // TRAVEL TO OBJECT 2
    // ==============================================================

    Serial.println();
    Serial.println(F("---------- TRAVEL TO OBJECT 2 ----------"));

    // --------------------------------------------------------------
    // Retract / raise while remaining near the drop-side base angle.
    // --------------------------------------------------------------

    if (!moveAuto(
        80, -20, -65, -75, -80,
        "Travel 2 - clearance pose"
    ))
        return false;


    // --------------------------------------------------------------
    // Rotate toward Object 2 while the arm is in the clearance pose.
    // --------------------------------------------------------------

    if (!moveAuto(
        0, -20, -65, -75, -80,
        "Object 2 - overhead approach"
    ))
        return false;

    // ==============================================================
    // OBJECT 2
    // ==============================================================

    Serial.println();
    Serial.println(F("---------- OBJECT 2 ----------"));

    // --------------------------------------------------------------
    // Controlled descent toward Object 2.
    // --------------------------------------------------------------

    if (!moveAuto(
        8, -30, -70, -85, -80,
        "Object 2 - pre-grasp"
    ))
        return false;

    // --------------------------------------------------------------
    // Final pickup.
    // --------------------------------------------------------------

    if (!moveAuto(
        8, -43, -70, -88, -80,
        "Object 2 - grasp"
    ))
        return false;

    Serial.println(F("AUTO: closing gripper on Object 2."));

    closeGripper();

    autoConfirmGrip(1);

    // --------------------------------------------------------------
    // IMPORTANT:
    // Lift BEFORE traveling toward the stack.
    // --------------------------------------------------------------

    if (!moveAuto(
        0, -10, -70, -85, -80,
        "Object 2 - lift/retract"
    ))
        return false;

    // --------------------------------------------------------------
    // Place Object 2.
    // --------------------------------------------------------------

    if (!moveAuto(
        80, -32, -83, -72, -55,
        "Object 2 - place"
    ))
        return false;

    autoReleaseObject(1);

    // ==============================================================
    // TRAVEL TO OBJECT 3
    // ==============================================================

    Serial.println();
    Serial.println(F("---------- TRAVEL TO OBJECT 3 ----------"));

    // --------------------------------------------------------------
    // Raise/reconfigure on the stack side first.
    // --------------------------------------------------------------

    if (!moveAuto(
        80, -15, -26, -98, -80,
        "Travel 3 - clearance pose"
    ))
        return false;

    // --------------------------------------------------------------
    // Rotate toward Object 3 while relatively retracted.
    // --------------------------------------------------------------

    if (!moveAuto(
        -20, -15, -15, -98, -90,
        "Object 3 - overhead approach"
    ))
        return false;

    // ==============================================================
    // OBJECT 3
    // ==============================================================

    Serial.println();
    Serial.println(F("---------- OBJECT 3 ----------"));

    // --------------------------------------------------------------
    // Controlled approach.
    // --------------------------------------------------------------

    if (!moveAuto(
        -25, -30, -50, -90, -90,
        "Object 3 - pre-grasp"
    ))
        return false;


    // --------------------------------------------------------------
    // Final pickup.
    // --------------------------------------------------------------

    if (!moveAuto(
        -25, -45, -69, -75, -55,
        "Object 3 - grasp"
    ))
        return false;


    Serial.println(F("AUTO: closing gripper on Object 3."));

    closeGripper();

    autoConfirmGrip(2);


    // --------------------------------------------------------------
    // Your current Object 3 lift/travel pose.
    //
    // NOTE:
    // This moves the base from -32 degrees all the way to +69 degrees
    // while simultaneously retracting the other joints.
    //
    // It works if you've tested it, but this is the movement I'd watch
    // most carefully.
    // --------------------------------------------------------------

    if (!moveAuto(
        80, -10, -70, -85, -80,
        "Object 3 - lift / transfer"
    ))
        return false;


    // --------------------------------------------------------------
    // Final stacking position.
    // --------------------------------------------------------------

    if (!moveAuto(
        80, -40, -44, -90, -35,
        "Object 3 - place"
    ))
        return false;


    autoReleaseObject(2);



    // ==============================================================
    // COMPLETE
    // ==============================================================

    Serial.println();
    Serial.println(F("===================================="));
    Serial.println(F("AUTOMATIC STACKING SEQUENCE COMPLETE"));
    Serial.println(F("===================================="));
    Serial.println();


    return true;
}

const char *getArmStateText()
{
    switch (armState)
    {
        case ArmState::UNINITIALIZED:
            return "UNINITIALIZED";

        case ArmState::IDLE:
            return "IDLE";

        case ArmState::PICKUP_PREVIEW:
            return "PICKUP";

        case ArmState::GRIP_TEST:
            return "GRIP TEST";

        case ArmState::HOLDING_OBJECT:
            return "HOLDING";

        case ArmState::AT_DROP:
            return "AT DROP";
    }

    return "UNKNOWN";
}


// ==================================================================
// BUILD DISPLAY STATUS
// ==================================================================

DisplayStatus getDisplayStatus()
{
    DisplayStatus status;


    // --------------------------------------------------------------
    // BASIC ROBOT STATE
    // --------------------------------------------------------------

    status.initialized =
        initialized;


    status.stateText =
        getArmStateText();


    status.activeObject =
        activeObject;


    status.gripperUs =
        gripperUs;


    // --------------------------------------------------------------
    // JOINT ANGLES
    // --------------------------------------------------------------

    /*
        Give every display angle a known value before initialization.

        Display.cpp will show placeholders while status.initialized is
        false, so these zero values are not presented as a real pose.
    */

    for (
        uint8_t i = 0;
        i < DISPLAY_JOINT_COUNT;
        ++i
    )
    {
        status.jointAngles[i] =
            0.0f;
    }


    /*
        Once initialized, convert the last commanded servo positions
        into the joint angles that should be shown on the dashboard.
    */

    if (initialized)
    {
        Pose pose =
            getCurrentPose();


        for (
            uint8_t i = 0;
            i < DISPLAY_JOINT_COUNT;
            ++i
        )
        {
            status.jointAngles[i] =
                pose.deg[i];
        }
    }


    return status;
}


// ==================================================================
// UPDATE DISPLAY FROM ROBOT
// ==================================================================

void updateDisplay(bool force)
{
    DisplayStatus status =
        getDisplayStatus();


    serviceDisplay(
        status,
        force
    );
}


