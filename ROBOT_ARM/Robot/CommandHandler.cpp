#include "CommandHandler.h"
#include "RobotConfig.h"
#include "ServoController.h"
#include "MotionPlanner.h"
#include "ArmController.h"
#include "Display.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

// These pose/safety functions remain in Robot.ino until the later safety pass.
Pose getCurrentPose();
bool poseWithinJointLimits(const Pose &pose, bool report);
bool geometricCollision(const Pose &pose, bool report);
bool poseIsSafe(const Pose &pose, bool report);

// Private serial input storage.
static char serialLine[128];
static uint8_t serialLength = 0;
static bool serialOverflow = false;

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
            value < CAL[i].minDeg ||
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
            value < CAL[i].minDeg ||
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
// COMMAND PROCESSOR
// ==================================================================

static void processLine(char *input)
{
    skipSpaces(input);


    if (!*input)
        return;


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
            angle < CAL[jointIndex].minDeg ||
            angle > CAL[jointIndex].maxDeg
        )
        {
            Serial.println(
                F("Angle outside joint limits.")
            );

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


    Serial.println(
        F("Joint bounds:")
    );

    Serial.println(
        F("  Base:       -90 .. +90")
    );

    Serial.println(
        F("  Shoulder:   -90 .. +90")
    );

    Serial.println(
        F("  Elbow:     -135 .. +135")
    );

    Serial.println(
        F("  Wrist yaw: -125 .. +125")
    );

    Serial.println(
        F("  Wrist roll: -90 .. 0")
    );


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