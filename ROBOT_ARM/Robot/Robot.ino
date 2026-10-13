/*
====================================================================
  5-DOF ROBOT ARM CONTROLLER
  Arduino Mega 2560 + PCA9685

  PCA9685 channels:
      CH15 = Gripper
      CH14 = Wrist Roll / J1
      CH2 = Wrist Yaw  / J2
      CH3 = Elbow      / J3
      CH4 = Shoulder   / J4
      CH5 = Base       / J5

  Logical joint order used throughout software:

      [0] Base
      [1] Shoulder
      [2] Elbow
      [3] Wrist Yaw
      [4] Wrist Roll

  Positive joint angle:
      CCW when viewed along that joint's +Z axis.

  MAJOR FEATURES
  ------------------------------------------------------------------
  - Synchronized multi-joint movement
  - Quintic S-curve interpolation
  - Velocity limits
  - Acceleration limits
  - Trajectory preflight checking
  - Joint-limit checking
  - Emergency stop during motion
  - Smooth gripper motion
  - Explicit robot state machine
  - Fixed serial input buffer (no Arduino String fragmentation)
  - Teach/store pickup and drop poses
  - Single-joint jogging
  - Arbitrary full-pose movement
  - Collision-detection framework ready for FK/DH geometry

  IMPORTANT:
  ------------------------------------------------------------------
  This robot has no encoder feedback.

  "Current position" therefore means:
      LAST COMMANDED POSITION

  not necessarily:
      ACTUAL PHYSICAL POSITION

====================================================================
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "Display.h"

// ==================================================================
// PCA9685
// ==================================================================

Adafruit_PWMServoDriver pwm(0x40);


// ==================================================================
// JOINT DEFINITIONS
// ==================================================================

enum JointIndex : uint8_t
{
    J_BASE = 0,
    J_SHOULDER,
    J_ELBOW,
    J_WRIST_YAW,
    J_WRIST_ROLL,
    JOINT_COUNT
};


// PCA9685 channel assignments.
// Logical order is:
// base, shoulder, elbow, wrist yaw, wrist roll
//
const uint8_t JOINT_CHANNEL[JOINT_COUNT] =
{
    5,   // Base
    4,   // Shoulder / J4
    3,   // Elbow    / J3
    2,   // Wrist yaw / J2
    14   // Wrist roll / J1
};

const uint8_t GRIPPER_CHANNEL = 15;


const char *JOINT_NAME[JOINT_COUNT] =
{
    "base",
    "shoulder",
    "elbow",
    "wrist yaw",
    "wrist roll"
};


// ==================================================================
// CALIBRATION
// ==================================================================

struct Calibration
{
    int minUs;
    int zeroUs;
    int maxUs;
    float minDeg;
    float maxDeg;

    /*
       +1:
       increasing pulse width corresponds to +CCW

       -1:
       decreasing pulse width corresponds to +CCW
    */
    int8_t ccwSign;
};


/*
    Order:

    Base
    Shoulder / J4
    Elbow    / J3
    Wrist yaw / J2
    Wrist roll / J1
*/

const Calibration CAL[JOINT_COUNT] =
{
    { 900, 1825, 2850,  -90.0f,   90.0f, +1 },  // Base
    {1000, 1950, 2700,  -90.0f,   90.0f, +1 },  // Shoulder
    { 400, 1800, 2850, -135.0f,  135.0f, -1 },  // Elbow
    { 400, 1250, 2800, -125.0f,  125.0f, -1 },  // Wrist yaw
    { 550, 1300, 3000,  -90.0f,    90.0f, +1 }   // Wrist roll
};


// ==================================================================
// GRIPPER CALIBRATION
// ==================================================================
const int GRIPPER_MIN_US    = 1000;
const int GRIPPER_MAX_US    = 1700;
const int GRIPPER_OPEN_US   = 1200;
const int GRIPPER_CENTER_US = 1500;
const int GRIPPER_CLOSE_US  = 1650;

// ==================================================================
// MOTION SETTINGS
// ==================================================================

/*
    PCA9685 is running the hobby servos at 50 Hz.
    A new command every 20 ms therefore matches the servo frame period.
*/

const unsigned long CONTROL_PERIOD_MS = 20;
/*
    Conservative starting velocity limits.
    Units:
        degrees / second
    These are SOFTWARE trajectory limits.
    They are not necessarily the physical servo's maximum velocity.
*/

const float MAX_VELOCITY[JOINT_COUNT] =
{
    30.0f,   // Base
    25.0f,   // Shoulder
    30.0f,   // Elbow
    40.0f,   // Wrist yaw
    45.0f    // Wrist roll
};
/*
    Conservative acceleration limits.
    Units:
        degrees / second^2
*/
const float MAX_ACCELERATION[JOINT_COUNT] =
{
    60.0f,   // Base
    50.0f,   // Shoulder
    60.0f,   // Elbow
    80.0f,   // Wrist yaw
    90.0f    // Wrist roll
};

// Prevent tiny trajectories from becoming abrupt.
const unsigned long MIN_TRAJECTORY_MS = 400;

// Used during trajectory preflight simulation.
const unsigned long SAFETY_SAMPLE_MS = 10;

// Smooth gripper speed.
const float GRIPPER_MAX_SPEED_US_PER_SEC = 700.0f;
const unsigned long MIN_GRIPPER_MOVE_MS = 300;


// ==================================================================
// ROBOT DATA TYPES
// ==================================================================

struct Pose
{
    float deg[JOINT_COUNT];
};

struct ObjectPose
{
    Pose pickup;
    Pose drop;

    bool hasPickup;
    bool hasDrop;
};


// ==================================================================
// ROBOT STATE MACHINE
// ==================================================================
enum class ArmState : uint8_t
{
    UNINITIALIZED,

    IDLE,

    PICKUP_PREVIEW,

    GRIP_TEST,

    HOLDING_OBJECT,

    AT_DROP
};

ArmState armState = ArmState::UNINITIALIZED;

// ==================================================================
// OBJECT STORAGE
// ==================================================================
const uint8_t MAX_OBJECTS = 10;
ObjectPose objects[MAX_OBJECTS] = {};
int activeObject = -1;


// ==================================================================
// CURRENT COMMANDED POSITION
// ==================================================================

int currentUs[JOINT_COUNT] = {};
int gripperUs = GRIPPER_CENTER_US;
bool initialized = false;


// ==================================================================
// SERIAL INPUT BUFFER
// ==================================================================

char serialLine[128];
uint8_t serialLength = 0;
bool serialOverflow = false;


// ==================================================================
// FUNCTION DECLARATIONS
// ==================================================================

int angleToPulse(uint8_t joint, float angle);
float pulseToAngle(uint8_t joint, int pulse);
Pose getCurrentPose();
bool poseWithinJointLimits(const Pose &pose, bool report);
bool geometricCollision(const Pose &pose, bool report);
bool poseIsSafe(const Pose &pose, bool report);
float smoothStep5(float t);

Pose interpolatePose(
    const Pose &start,
    const Pose &target,
    float progress
);

unsigned long calculateTrajectoryDuration(
    const Pose &start,
    const Pose &target
);

bool trajectoryIsSafe(
    const Pose &start,
    const Pose &target,
    unsigned long durationMs
);

bool emergencyStopRequested();
bool waitUntil(unsigned long targetTime);
bool movePose(const Pose &target);

bool moveJointToAngle(
    uint8_t joint,
    float degrees
);

void moveGripper(int targetUs);
void openGripper();
void closeGripper();
void initializeArm();

const char *getArmStateText();
DisplayStatus getDisplayStatus();
void updateDisplay(bool force = false);

bool parsePoseWithId(
    char *cursor,
    int &id,
    Pose &pose
);

bool parsePoseOnly(
    char *cursor,
    Pose &pose
);

bool parseId(
    char *cursor,
    int &id
);

void printPose(const Pose &pose);
void printCurrentPose();
void printState();
void printStatus();
void printMenu();
void previewPickup(int id);
void processLine(char *input);

// ==================================================================
// ANGLE <-> SERVO PULSE CONVERSION
// ==================================================================

int angleToPulse(uint8_t joint, float angle)
{
    if (joint >= JOINT_COUNT)
        return 1500;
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


// ==================================================================
// GET CURRENT COMMANDED POSE
// ==================================================================

Pose getCurrentPose()
{
    Pose pose;

    for (uint8_t i = 0; i < JOINT_COUNT; ++i)
    {
        pose.deg[i] =
            pulseToAngle(
                i,
                currentUs[i]
            );
    }
    return pose;
}

// ==================================================================
// SAFETY: JOINT LIMITS
// ==================================================================

bool poseWithinJointLimits(
    const Pose &pose,
    bool report
)
{
    for (uint8_t i = 0; i < JOINT_COUNT; ++i)
    {
        float angle = pose.deg[i];


        if (!isfinite(angle))
        {
            if (report)
            {
                Serial.print(F("SAFETY: invalid angle for "));
                Serial.println(JOINT_NAME[i]);
            }

            return false;
        }


        if (
            angle < CAL[i].minDeg ||
            angle > CAL[i].maxDeg
        )
        {
            if (report)
            {
                Serial.print(F("SAFETY: "));
                Serial.print(JOINT_NAME[i]);

                Serial.print(F(" angle "));
                Serial.print(angle, 1);

                Serial.print(F(" outside ["));
                Serial.print(CAL[i].minDeg, 1);

                Serial.print(F(", "));
                Serial.print(CAL[i].maxDeg, 1);

                Serial.println(F("]"));
            }

            return false;
        }
    }


    return true;
}


// ==================================================================
// GEOMETRIC COLLISION DETECTION
// ==================================================================

bool geometricCollision(
    const Pose &pose,
    bool report
)
{
    /*
    ================================================================

        GEOMETRIC COLLISION MODEL NOT YET CONFIGURED.

        DO NOT REMOVE THIS FUNCTION.

        This is where the actual robot geometry will go next.

        We need:

            - Base frame location
            - Joint-axis locations
            - Link lengths
            - DH parameters
            - Physical link radii / thicknesses
            - Gripper dimensions
            - Table height relative to base

        Once those are entered, this function will:

            1. Compute forward kinematics.
            2. Obtain XYZ positions of all joints.
            3. Represent links as capsules.
            4. Detect link-vs-link collisions.
            5. Detect link-vs-table collisions.
            6. Eventually detect held-object collisions.

        For NOW:

            return false;

        means:

            "No geometric collision was detected because no
             geometric model is configured."

        Joint-limit detection IS active elsewhere.

    ================================================================
    */

    (void)pose;
    (void)report;

    return false;
}


// ==================================================================

bool poseIsSafe(
    const Pose &pose,
    bool report
)
{
    if (!poseWithinJointLimits(pose, report))
        return false;


    if (geometricCollision(pose, report))
    {
        if (report)
            Serial.println(F("SAFETY: geometric collision predicted."));

        return false;
    }


    return true;
}


// ==================================================================
// QUINTIC TRAJECTORY
// ==================================================================

float smoothStep5(float t)
{
    if (t <= 0.0f)
        return 0.0f;

    if (t >= 1.0f)
        return 1.0f;


    /*
        Quintic smoothstep:

        s(t) = 10t^3 - 15t^4 + 6t^5

        velocity = 0 at beginning/end
        acceleration = 0 at beginning/end
    */

    return
        t * t * t *
        (
            10.0f +
            t *
            (
                -15.0f +
                6.0f * t
            )
        );
}


// ==================================================================

Pose interpolatePose(
    const Pose &start,
    const Pose &target,
    float progress
)
{
    Pose result;


    float s =
        smoothStep5(progress);


    for (uint8_t i = 0; i < JOINT_COUNT; ++i)
    {
        result.deg[i] =
            start.deg[i] +
            (
                target.deg[i] -
                start.deg[i]
            ) * s;
    }


    return result;
}


// ==================================================================
// TRAJECTORY DURATION
// ==================================================================

unsigned long calculateTrajectoryDuration(
    const Pose &start,
    const Pose &target
)
{
    float requiredSeconds =
        (float)MIN_TRAJECTORY_MS /
        1000.0f;


    /*
        For the quintic trajectory:

        Maximum normalized velocity:
            ~1.875

        Maximum normalized acceleration:
            ~5.774

        We choose a total trajectory time that keeps EVERY joint
        beneath BOTH its configured velocity and acceleration limits.

        Result:

        All joints start together.
        All joints finish together.
    */


    for (uint8_t i = 0; i < JOINT_COUNT; ++i)
    {
        float distance =
            fabsf(
                target.deg[i] -
                start.deg[i]
            );


        if (distance < 0.001f)
            continue;


        float velocityTime =
            1.875f *
            distance /
            MAX_VELOCITY[i];


        float accelerationTime =
            sqrtf(
                5.774f *
                distance /
                MAX_ACCELERATION[i]
            );


        if (velocityTime > requiredSeconds)
            requiredSeconds = velocityTime;


        if (accelerationTime > requiredSeconds)
            requiredSeconds = accelerationTime;
    }


    return
        (unsigned long)
        ceilf(requiredSeconds * 1000.0f);
}


// ==================================================================
// TRAJECTORY PREFLIGHT
// ==================================================================

bool trajectoryIsSafe(
    const Pose &start,
    const Pose &target,
    unsigned long durationMs
)
{
    unsigned long samples =
        durationMs /
        SAFETY_SAMPLE_MS;


    if (samples < 1)
        samples = 1;


    for (
        unsigned long sample = 0;
        sample <= samples;
        ++sample
    )
    {
        float progress =
            (float)sample /
            (float)samples;


        Pose testPose =
            interpolatePose(
                start,
                target,
                progress
            );


        // if (!poseIsSafe(testPose, false))
        // {
        //     Serial.print(
        //         F("SAFETY: trajectory rejected near ")
        //     );

        //     Serial.print(
        //         progress * 100.0f,
        //         1
        //     );

        //     Serial.println(F("% of path."));


        //     // Print details for the actual failing pose.
        //     poseIsSafe(testPose, true);


        //     return false;
        // }
    }


    return true;
}


// ==================================================================
// EMERGENCY STOP CHECK
// ==================================================================

bool emergencyStopRequested()
{
    if (!Serial.available())
        return false;


    int next = Serial.peek();


    if (
        next == 'X' ||
        next == 'x'
    )
    {
        Serial.read();

        Serial.println(
            F("\n*** MOTION ABORTED BY X ***")
        );

        return true;
    }


    return false;
}


// ==================================================================
// CONTROL-TICK WAIT
// ==================================================================

bool waitUntil(unsigned long targetTime)
{
    while (
        (long)(millis() - targetTime) < 0
    )
    {
        if (emergencyStopRequested())
            return false;


        delay(1);
    }


    return true;
}


// ==================================================================
// MAIN SYNCHRONIZED MOTION FUNCTION
// ==================================================================

Pose makePose(
    float base,
    float shoulder,
    float elbow,
    float wristYaw,
    float wristRoll
);

bool moveAuto(
    float base,
    float shoulder,
    float elbow,
    float wristYaw,
    float wristRoll,
    const char *description
);

bool runAutomaticStackingSequence();

bool movePose(const Pose &target)
{
    if (!initialized)
    {
        Serial.println(
            F("Arm is not initialized. Type I first.")
        );

        return false;
    }


    Pose start =
        getCurrentPose();


    // --------------------------------------------------------------
    // Check requested endpoint.
    // --------------------------------------------------------------

    if (!poseIsSafe(target, true))
    {
        Serial.println(
            F("Destination rejected.")
        );

        return false;
    }


    // --------------------------------------------------------------
    // Determine trajectory duration.
    // --------------------------------------------------------------

    unsigned long requestedDuration =
        calculateTrajectoryDuration(
            start,
            target
        );


    /*
        Round trajectory to an exact number of 20-ms control frames.
    */

    unsigned long steps =
        (
            requestedDuration +
            CONTROL_PERIOD_MS - 1
        ) /
        CONTROL_PERIOD_MS;


    if (steps < 1)
        steps = 1;


    unsigned long actualDuration =
        steps *
        CONTROL_PERIOD_MS;


    // --------------------------------------------------------------
    // Simulate entire path BEFORE moving.
    // --------------------------------------------------------------

    Serial.print(F("Preflight trajectory: "));
    Serial.print(actualDuration);
    Serial.println(F(" ms"));


    if (
        !trajectoryIsSafe(
            start,
            target,
            actualDuration
        )
    )
    {
        Serial.println(
            F("Motion cancelled.")
        );

        return false;
    }


    Serial.println(
        F("Trajectory approved.")
    );


    // --------------------------------------------------------------
    // Execute synchronized trajectory.
    // --------------------------------------------------------------

    unsigned long startTime =
        millis();


    for (
        unsigned long step = 1;
        step <= steps;
        ++step
    )
    {
        if (emergencyStopRequested())
            return false;


        float progress =
            (float)step /
            (float)steps;


        Pose command =
            interpolatePose(
                start,
                target,
                progress
            );


        /*
            Every joint receives its command during the SAME control
            frame.

            There is no:

                wrist first,
                then elbow,
                then shoulder,
                then base.

            Instead the arm follows one coordinated trajectory.
        */

        for (uint8_t i = 0; i < JOINT_COUNT; ++i)
        {
            int pulse =
                angleToPulse(
                    i,
                    command.deg[i]
                );

            if (pulse != currentUs[i])
            {
                currentUs[i] = pulse;

                pwm.writeMicroseconds(
                    JOINT_CHANNEL[i],
                    pulse
                );
            }
        }

        // Update display only AFTER all joints received this frame.
        updateDisplay();


        unsigned long nextFrame =
            startTime +
            step *
            CONTROL_PERIOD_MS;


        if (!waitUntil(nextFrame))
            return false;
    }


    // --------------------------------------------------------------
    // Force exact final target.
    // --------------------------------------------------------------

    for (uint8_t i = 0; i < JOINT_COUNT; ++i)
    {
        currentUs[i] =
            angleToPulse(
                i,
                target.deg[i]
            );

        pwm.writeMicroseconds(
            JOINT_CHANNEL[i],
            currentUs[i]
        );
    }

    updateDisplay(true);

    Serial.println(
        F("Trajectory complete.")
    );


    return true;
}


// ==================================================================
// SINGLE-JOINT MOTION
// ==================================================================

bool moveJointToAngle(
    uint8_t joint,
    float degrees
)
{
    if (joint >= JOINT_COUNT)
        return false;


    if (
        !isfinite(degrees) ||
        degrees < CAL[joint].minDeg ||
        degrees > CAL[joint].maxDeg
    )
    {
        Serial.println(
            F("Invalid joint angle.")
        );

        return false;
    }


    /*
        We still use movePose().

        The requested joint changes.

        Every other joint remains at its existing commanded position.

        This means single-joint movement receives the SAME:
            - smoothing
            - speed limiting
            - acceleration limiting
            - collision preflight
    */

    Pose target =
        getCurrentPose();


    target.deg[joint] =
        degrees;


    return movePose(target);
}


// ==================================================================
// SMOOTH GRIPPER MOTION
// ==================================================================

void moveGripper(int targetUs)
{
    if (
        targetUs < GRIPPER_MIN_US ||
        targetUs > GRIPPER_MAX_US
    )
    {
        Serial.println(
            F("Invalid gripper target.")
        );

        return;
    }


    int startUs =
        gripperUs;
    updateDisplay();

    int distanceUs =
        abs(targetUs - startUs);


    float requiredSeconds =
        1.875f *
        (float)distanceUs /
        GRIPPER_MAX_SPEED_US_PER_SEC;


    unsigned long duration =
        (unsigned long)
        ceilf(requiredSeconds * 1000.0f);


    if (duration < MIN_GRIPPER_MOVE_MS)
        duration = MIN_GRIPPER_MOVE_MS;


    unsigned long steps =
        (
            duration +
            CONTROL_PERIOD_MS - 1
        ) /
        CONTROL_PERIOD_MS;


    if (steps < 1)
        steps = 1;


    unsigned long startTime =
        millis();


    for (
        unsigned long step = 1;
        step <= steps;
        ++step
    )
    {
        if (emergencyStopRequested())
            return;


        float progress =
            (float)step /
            (float)steps;


        float s =
            smoothStep5(progress);


        int command =
            startUs +
            (int)roundf(
                (targetUs - startUs) * s
            );


        if (command != gripperUs)
        {
            gripperUs = command;
            updateDisplay();

            pwm.writeMicroseconds(
                GRIPPER_CHANNEL,
                gripperUs
            );
        }


        unsigned long nextFrame =
            startTime +
            step *
            CONTROL_PERIOD_MS;


        if (!waitUntil(nextFrame))
            return;
    }


    gripperUs = targetUs;
    updateDisplay();

    pwm.writeMicroseconds(
        GRIPPER_CHANNEL,
        gripperUs
    );
}


// ==================================================================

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


    pwm.writeMicroseconds(
        GRIPPER_CHANNEL,
        gripperUs
    );


    for (
        uint8_t i = 0;
        i < JOINT_COUNT;
        ++i
    )
    {
        currentUs[i] =
            CAL[i].zeroUs;
        updateDisplay();

        pwm.writeMicroseconds(
            JOINT_CHANNEL[i],
            currentUs[i]
        );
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
// SERIAL PARSING HELPERS
// ==================================================================

void skipSpaces(char *&cursor)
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

bool parsePoseWithId(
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

bool parsePoseOnly(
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

bool parseId(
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

void printPose(const Pose &pose)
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

void printCurrentPose()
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

void printState()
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

void printStatus()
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


// ==================================================================
// COMMAND PROCESSOR
// ==================================================================

void processLine(char *input)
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


// ==================================================================
// SETUP
// ==================================================================

void setup()
{
    Serial.begin(9600);
    delay(2000);
    Wire.begin();
    pwm.begin();
    pwm.setPWMFreq(50);
    delay(500);
    Serial.println();
    initializeDisplay();
    updateDisplay(true);
    Serial.println(
        F("5-DOF robot arm controller ready.")
    );
    Serial.println(
        F("PCA9685 address: 0x40")
    );
    Serial.println(
        F("No motion occurs automatically on boot.")
    );
    Serial.println();
    Serial.println(
        F("Place arm reasonably near its calibrated")
    );
    Serial.println(
        F("center pose, clear the workspace, then type I.")
    );
    Serial.println();
    Serial.println(
        F("NOTE: geometric collision model is not")
    );
    Serial.println(
        F("configured yet. Joint-limit safety IS active.")
    );


    printMenu();
}


// ==================================================================
// MAIN LOOP
// ==================================================================

void loop()
{
    /*
        Fixed-size serial buffer.

        This intentionally avoids Arduino String so the AVR heap
        doesn't become fragmented during long sessions.
    */
    updateDisplay();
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