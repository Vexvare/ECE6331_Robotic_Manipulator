#include "MotionPlanner.h"
#include "ServoController.h"
#include "ArmController.h"
#include "Safety.h"
#include "JointTravelLimits.h"
#include <math.h>
#include <stdlib.h>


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



// IMPORTANT: The legacy preflight's poseIsSafe checks are COMMENTED OUT.
// This extraction preserves that behavior; collision preflight is not active.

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
    // Blocking trajectories cannot dispatch normal commands. Drain pending
    // input so an earlier I/P/etc. cannot prevent the operator's X from
    // reaching the motion-abort check. Other commands are discarded.
    // Accept X at the beginning of a line (optionally after whitespace).
    static bool atLineStart = true;

    while (Serial.available() > 0)
    {
        const char c = (char)Serial.read();
        if (c == '\n' || c == '\r')
        {
            atLineStart = true;
            continue;
        }
        if (atLineStart && (c == ' ' || c == '\t'))
            continue;
        if (atLineStart && (c == 'X' || c == 'x'))
        {
            atLineStart = true;
            Serial.println(F("\n*** MOTION ABORTED BY X ***"));
            return true;
        }
        atLineStart = false;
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

    // Serial.print(F("Preflight trajectory: "));
    // Serial.print(actualDuration);
    // Serial.println(F(" ms"));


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


    //Serial.println(
    //    F("Trajectory approved.")
    //);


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

                writeJointPulse(i, pulse);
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

        writeJointPulse(i, currentUs[i]);
    }

    updateDisplay(true);

    //Serial.println(
    //   F("Trajectory complete.")
    //);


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
        degrees < safeJointMinDeg(joint) ||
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

            writeGripperPulse(gripperUs);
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

    writeGripperPulse(gripperUs);
}


// ==================================================================

