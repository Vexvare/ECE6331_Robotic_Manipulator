#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);


// =====================================================
// PCA9685 CHANNEL ASSIGNMENTS
// =====================================================

#define GRIPPER               15
#define END_EFFECTOR_TWIST     1
#define JOINT2                 2
#define JOINT3                 3
#define JOINT4                 4
#define BASE                   5


// =====================================================
// SERVO CALIBRATION
// All values are pulse widths in microseconds.
// =====================================================


// -----------------------------------------------------
// GRIPPER
//
// Approximate range: 1000 - 1700
// Center / partially open: ~1500
//
// IMPORTANT:
// Do NOT command above 1700.
// Servo gets very hot above this value.
//
// TODO:
// Mechanically tighten jaws so they fully close at 1700.
// -----------------------------------------------------

#define GRIPPER_MIN     1000
#define GRIPPER_CENTER  1500
#define GRIPPER_MAX     1700


// -----------------------------------------------------
// END EFFECTOR TWIST
//
// Approximate currently verified range: 550 - 1800
// Center with respect to arm: ~1800
//
// Looking directly at claw:
// Lower value  = clockwise
// Higher value = counterclockwise
//
// NOTE:
// Currently CENTER == MAX because 1800 is the highest
// verified safe value.
// -----------------------------------------------------

#define TWIST_MIN       550
#define TWIST_CENTER    1800
#define TWIST_MAX       1800


// -----------------------------------------------------
// JOINT 2
//
// Approximate range: 400 - 2800
// Center: ~1320
//
// Below ~400 the servo stops producing useful motion.
// -----------------------------------------------------

#define JOINT2_MIN      400
#define JOINT2_CENTER   1320
#define JOINT2_MAX      2800


// -----------------------------------------------------
// JOINT 3
//
// Approximate range: 400 - 2850
// Center: ~1880
//
// Outside this region the servo stops producing
// useful additional motion.
// -----------------------------------------------------

#define JOINT3_MIN      400
#define JOINT3_CENTER   1880
#define JOINT3_MAX      2850


// -----------------------------------------------------
// JOINT 4
//
// Approximate safe range: 1000 - 2700
// Center: ~2000
//
// Physical movement beyond 2700 is possible, but:
//   - Servo has difficulty recovering by itself
//   - Joint carries significant weight
//   - Arm can collide with battery underneath
//
// Therefore 2700 is the SOFTWARE SAFE LIMIT.
// -----------------------------------------------------

#define JOINT4_MIN      1000
#define JOINT4_CENTER   2000
#define JOINT4_MAX      2700


// -----------------------------------------------------
// BASE
//
// Approximate range: 900 - 2850
// Center: ~1900
//
// Base movement is intentionally slowed down to reduce
// shaking of the entire robot.
// -----------------------------------------------------

#define BASE_MIN        900
#define BASE_CENTER     1900
#define BASE_MAX        2850


// =====================================================
// MOVEMENT SPEED SETTINGS
//
// Smaller step = smoother/slower
// Larger delay = slower
// =====================================================

// Most servos
#define NORMAL_STEP_US          5
#define NORMAL_DELAY_MS        10

// Joint 4 carries a lot of weight
#define JOINT4_STEP_US          3
#define JOINT4_DELAY_MS        15

// Base should move VERY smoothly
#define BASE_STEP_US            2
#define BASE_DELAY_MS          20



// =====================================================
// ROBOT JOINT ANGLE SYSTEM
//
// Convention:
//   Positive angle = CCW about +Z
//   Negative angle = CW about +Z
//
// This follows the usual robotics / DH right-hand-rule
// convention.
//
// All public movement functions use DEGREES.
// =====================================================

enum RotationDirection
{
  CW,
  CCW
};


// =====================================================
// JOINT ANGLE LIMITS
// =====================================================

// BASE
#define BASE_MIN_ANGLE      -90.0
#define BASE_MAX_ANGLE       90.0

// JOINT 4 - SHOULDER
#define JOINT4_MIN_ANGLE    -90.0
#define JOINT4_MAX_ANGLE     90.0

// JOINT 3 - ELBOW
#define JOINT3_MIN_ANGLE   -135.0
#define JOINT3_MAX_ANGLE    135.0

// JOINT 2 - WRIST YAW
#define JOINT2_MIN_ANGLE   -125.0
#define JOINT2_MAX_ANGLE    125.0

// JOINT 1 - WRIST ROLL
//
// Current calibration:
//   1800 us = centered wrist = 0 degrees
//   decreasing pulse rotates CW.
//
// About 90 degrees of usable rotation.
//
#define JOINT1_MIN_ANGLE    -90.0
#define JOINT1_MAX_ANGLE      0.0


// =====================================================
// PULSE DIRECTION CALIBRATION
//
// +1 means:
//
//     increasing pulse width -> CCW
//
// -1 means:
//
//     increasing pulse width -> CW
//
// Joint 2:
//   Higher number = CW
//   Therefore increasing pulse = CW
//
// Joint 3:
//   Lower number = CCW
//   Therefore increasing pulse = CW
//
// Joint 1:
//   Existing calibration says:
//   Lower = CW
//   Higher = CCW
//
// BASE and JOINT 4 still need one simple physical
// direction check. If either moves opposite to the
// requested direction, change +1 to -1.
// =====================================================

#define BASE_CCW_PULSE_SIGN      +1
#define JOINT4_CCW_PULSE_SIGN    +1

#define JOINT3_CCW_PULSE_SIGN    -1
#define JOINT2_CCW_PULSE_SIGN    -1

#define JOINT1_CCW_PULSE_SIGN    +1


// =====================================================
// TEST SETTINGS
// =====================================================

#define TEST_HOLD_MS           500


// =====================================================
// PICK-AND-PLACE DEMO POSITIONS
//
// These are DEMO poses, not calibrated Cartesian
// coordinates. Adjust these values to make the motion
// look natural on your particular robot.
//
// Every value remains inside the safe servo limits.
// =====================================================


// -----------------------------------------------------
// GRIPPER
// -----------------------------------------------------

#define GRIPPER_OPEN    1200
#define GRIPPER_CLOSED  1650   // Stay below 1700

// =====================================================
// PICK AND PLACE JOINT-SPACE POSITIONS
//
// ALL VALUES ARE DEGREES.
//
// Convention:
//   + angle = CCW about +Z
//   - angle = CW about +Z
//
// These are intentionally easy to tune.
// =====================================================


// -----------------------------------------------------
// PICKUP LOCATION
// -----------------------------------------------------

#define PICKUP_BASE_ANGLE          -36.0

#define PICKUP_SHOULDER_ANGLE       26.0   // Joint 4
#define PICKUP_ELBOW_ANGLE         -31.0   // Joint 3

#define PICKUP_WRIST_YAW_ANGLE       0.0   // Joint 2
#define PICKUP_WRIST_ROLL_ANGLE      0.0   // Joint 1


// -----------------------------------------------------
// CARRY / SAFE TRAVEL POSITION
//
// Arm retracts/lifts before rotating the base.
// -----------------------------------------------------

#define CARRY_SHOULDER_ANGLE         0.0
#define CARRY_ELBOW_ANGLE            0.0

#define CARRY_WRIST_YAW_ANGLE         0.0
#define CARRY_WRIST_ROLL_ANGLE        0.0


// -----------------------------------------------------
// DROP LOCATION
// -----------------------------------------------------

#define DROP_BASE_ANGLE              38.0

#define DROP_SHOULDER_ANGLE          26.0
#define DROP_ELBOW_ANGLE            -31.0

#define DROP_WRIST_YAW_ANGLE          0.0
#define DROP_WRIST_ROLL_ANGLE         0.0

// =====================================================
// MOVE SHOULDER + ELBOW TOGETHER
//
// Joint 4 = Shoulder
// Joint 3 = Elbow
//
// Input is in DEGREES.
// =====================================================

void moveShoulderElbow(
  float shoulderAngle,
  float elbowAngle
)
{
  int shoulderPulse =
    jointAngleToPulse(
      JOINT4,
      shoulderAngle
    );

  int elbowPulse =
    jointAngleToPulse(
      JOINT3,
      elbowAngle
    );


  moveTwoServosSmooth(
    JOINT4,
    shoulderPulse,

    JOINT3,
    elbowPulse
  );
}

// =====================================================
// SET WRIST ORIENTATION
//
// Joint 2 = Wrist Yaw
// Joint 1 = Wrist Roll
//
// Inputs are absolute angles in degrees.
// =====================================================

void setWristOrientation(
  float yawAngle,
  float rollAngle
)
{
  moveJointToAngle(
    JOINT2,
    yawAngle
  );


  moveJointToAngle(
    END_EFFECTOR_TWIST,
    rollAngle
  );
}

// =====================================================
// STARTUP BEHAVIOR
//
// true:
//   Robot moves to calibrated centers immediately
//   after upload/reset.
//
// false:
//   Robot does NOT receive position commands until
//   you send something through Serial Monitor.
// =====================================================

#define CENTER_ON_STARTUP true


// =====================================================
// LAST COMMANDED POSITIONS
//
// IMPORTANT:
// This is NOT actual position feedback.
//
// The PCA9685 knows what position we commanded,
// but it cannot tell us where the servo physically is.
// =====================================================

int currentPosition[16];


// =====================================================
// SETUP
// =====================================================

void setup()
{
  Serial.begin(9600);

  pwm.begin();
  pwm.setPWMFreq(50);

  delay(1000);


  // ---------------------------------------------------
  // Initialize our software position records
  // ---------------------------------------------------

  currentPosition[GRIPPER] =
    GRIPPER_CENTER;

  currentPosition[END_EFFECTOR_TWIST] =
    TWIST_CENTER;

  currentPosition[JOINT2] =
    JOINT2_CENTER;

  currentPosition[JOINT3] =
    JOINT3_CENTER;

  currentPosition[JOINT4] =
    JOINT4_CENTER;

  currentPosition[BASE] =
    BASE_CENTER;


  // ---------------------------------------------------
  // Optional startup centering
  // ---------------------------------------------------

  if (CENTER_ON_STARTUP)
  {
    Serial.println("Moving robot to calibrated centers...");

    pwm.writeMicroseconds(
      GRIPPER,
      GRIPPER_CENTER
    );

    pwm.writeMicroseconds(
      END_EFFECTOR_TWIST,
      TWIST_CENTER
    );

    pwm.writeMicroseconds(
      JOINT2,
      JOINT2_CENTER
    );

    pwm.writeMicroseconds(
      JOINT3,
      JOINT3_CENTER
    );

    pwm.writeMicroseconds(
      JOINT4,
      JOINT4_CENTER
    );

    pwm.writeMicroseconds(
      BASE,
      BASE_CENTER
    );

    delay(1500);
  }


  printMenu();
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop()
{
  if (Serial.available() > 0)
  {
    char command = Serial.read();


    switch (command)
    {
      // ------------------------------------------------
      // MAIN TESTS
      // ------------------------------------------------

      case '1':

        testBase();

        break;


      case '2':

        testAllServos();

        break;


      case '3':

        testTwoServos(
          GRIPPER,
          END_EFFECTOR_TWIST,
          "Gripper",
          "End Effector Twist"
        );

        break;


      case '4':

        testTwoServos(
          JOINT2,
          JOINT3,
          "Joint 2",
          "Joint 3"
        );

        break;


      case '5':

        testTwoServos(
          JOINT4,
          BASE,
          "Joint 4",
          "Base"
        );

        break;


      case '6':

        centerAllServos();

        break;


      case '7':

        pickupAndDrop();

        break;

      // ------------------------------------------------
      // INDIVIDUAL CENTER COMMANDS
      // ------------------------------------------------

      case 'g':

        centerServo(
          GRIPPER,
          "Gripper"
        );

        break;


      case 't':

        centerServo(
          END_EFFECTOR_TWIST,
          "End Effector Twist"
        );

        break;


      case 'j':

        centerServo(
          JOINT2,
          "Joint 2"
        );

        break;


      case 'k':

        centerServo(
          JOINT3,
          "Joint 3"
        );

        break;


      case 'l':

        centerServo(
          JOINT4,
          "Joint 4"
        );

        break;


      case 'b':

        centerServo(
          BASE,
          "Base"
        );

        break;


      // ------------------------------------------------
      // PRINT MENU
      // ------------------------------------------------

      case 'm':

        printMenu();

        break;
    }
  }
}

// =====================================================
// FLOATING-POINT MAP FUNCTION
// =====================================================

float mapFloat(
  float value,
  float inMin,
  float inMax,
  float outMin,
  float outMax
)
{
  if (inMax == inMin)
  {
    return outMin;
  }

  return
    (value - inMin) *
    (outMax - outMin) /
    (inMax - inMin) +
    outMin;
}


// =====================================================
// GET JOINT MINIMUM ANGLE
// =====================================================

float getJointMinAngle(int channel)
{
  switch (channel)
  {
    case BASE:
      return BASE_MIN_ANGLE;

    case JOINT4:
      return JOINT4_MIN_ANGLE;

    case JOINT3:
      return JOINT3_MIN_ANGLE;

    case JOINT2:
      return JOINT2_MIN_ANGLE;

    case END_EFFECTOR_TWIST:
      return JOINT1_MIN_ANGLE;

    default:
      return 0.0;
  }
}


// =====================================================
// GET JOINT MAXIMUM ANGLE
// =====================================================

float getJointMaxAngle(int channel)
{
  switch (channel)
  {
    case BASE:
      return BASE_MAX_ANGLE;

    case JOINT4:
      return JOINT4_MAX_ANGLE;

    case JOINT3:
      return JOINT3_MAX_ANGLE;

    case JOINT2:
      return JOINT2_MAX_ANGLE;

    case END_EFFECTOR_TWIST:
      return JOINT1_MAX_ANGLE;

    default:
      return 0.0;
  }
}


// =====================================================
// GET PULSE DIRECTION
//
// +1:
// increasing pulse -> CCW
//
// -1:
// increasing pulse -> CW
// =====================================================

int getCCWPulseSign(int channel)
{
  switch (channel)
  {
    case BASE:
      return BASE_CCW_PULSE_SIGN;

    case JOINT4:
      return JOINT4_CCW_PULSE_SIGN;

    case JOINT3:
      return JOINT3_CCW_PULSE_SIGN;

    case JOINT2:
      return JOINT2_CCW_PULSE_SIGN;

    case END_EFFECTOR_TWIST:
      return JOINT1_CCW_PULSE_SIGN;

    default:
      return +1;
  }
}

// =====================================================
// CONVERT JOINT ANGLE TO SERVO PULSE
//
// θ > 0  -> CCW
// θ < 0  -> CW
//
// Center pulse corresponds to θ = 0.
//
// Mapping is piecewise around center so the calibration
// does NOT require the pulse range to be perfectly
// symmetric.
// =====================================================

int jointAngleToPulse(
  int channel,
  float angle
)
{
  float minAngle =
    getJointMinAngle(channel);

  float maxAngle =
    getJointMaxAngle(channel);

  int minPulse =
    getServoMin(channel);

  int centerPulse =
    getServoCenter(channel);

  int maxPulse =
    getServoMax(channel);

  int ccwSign =
    getCCWPulseSign(channel);


  // Clamp requested angle to physical joint range

  if (angle < minAngle)
  {
    angle = minAngle;
  }

  if (angle > maxAngle)
  {
    angle = maxAngle;
  }


  // ---------------------------------------------------
  // Determine which physical pulse endpoint represents
  // CCW and which represents CW.
  // ---------------------------------------------------

  int ccwPulse;
  int cwPulse;

  if (ccwSign > 0)
  {
    ccwPulse = maxPulse;
    cwPulse  = minPulse;
  }
  else
  {
    ccwPulse = minPulse;
    cwPulse  = maxPulse;
  }


  // ---------------------------------------------------
  // POSITIVE ANGLE = CCW
  // ---------------------------------------------------

  if (angle > 0.0)
  {
    return (int) mapFloat(
      angle,

      0.0,
      maxAngle,

      centerPulse,
      ccwPulse
    );
  }


  // ---------------------------------------------------
  // NEGATIVE ANGLE = CW
  // ---------------------------------------------------

  if (angle < 0.0)
  {
    return (int) mapFloat(
      angle,

      0.0,
      minAngle,

      centerPulse,
      cwPulse
    );
  }


  // Zero degrees

  return centerPulse;
}

// =====================================================
// CONVERT CURRENT SERVO PULSE TO JOINT ANGLE
// =====================================================

float pulseToJointAngle(
  int channel,
  int pulse
)
{
  float minAngle =
    getJointMinAngle(channel);

  float maxAngle =
    getJointMaxAngle(channel);

  int minPulse =
    getServoMin(channel);

  int centerPulse =
    getServoCenter(channel);

  int maxPulse =
    getServoMax(channel);

  int ccwSign =
    getCCWPulseSign(channel);


  int ccwPulse;
  int cwPulse;


  if (ccwSign > 0)
  {
    ccwPulse = maxPulse;
    cwPulse  = minPulse;


    if (pulse >= centerPulse)
    {
      if (ccwPulse == centerPulse)
        return 0.0;

      return mapFloat(
        pulse,
        centerPulse,
        ccwPulse,
        0.0,
        maxAngle
      );
    }

    return mapFloat(
      pulse,
      centerPulse,
      cwPulse,
      0.0,
      minAngle
    );
  }


  // Pulse decreases for CCW

  ccwPulse = minPulse;
  cwPulse  = maxPulse;


  if (pulse <= centerPulse)
  {
    if (ccwPulse == centerPulse)
      return 0.0;

    return mapFloat(
      pulse,
      centerPulse,
      ccwPulse,
      0.0,
      maxAngle
    );
  }


  return mapFloat(
    pulse,
    centerPulse,
    cwPulse,
    0.0,
    minAngle
  );
}

// =====================================================
// MOVE A JOINT TO AN ABSOLUTE ANGLE
//
// Example:
//   moveJointToAngle(JOINT3, 45);
//
// means:
//
//   Joint 3 -> +45 degrees CCW from its zero position
// =====================================================

void moveJointToAngle(
  int channel,
  float angle
)
{
  float minAngle =
    getJointMinAngle(channel);

  float maxAngle =
    getJointMaxAngle(channel);


  if (angle < minAngle)
  {
    Serial.println(
      "WARNING: Joint angle below limit."
    );

    angle = minAngle;
  }


  if (angle > maxAngle)
  {
    Serial.println(
      "WARNING: Joint angle above limit."
    );

    angle = maxAngle;
  }


  int targetPulse =
    jointAngleToPulse(
      channel,
      angle
    );


  Serial.print("Joint angle target: ");
  Serial.print(angle);
  Serial.println(" degrees");


  moveServoSmooth(
    channel,
    targetPulse
  );
}

// =====================================================
// ROTATE JOINT RELATIVE TO CURRENT POSITION
//
// Example:
//
//   rotateJoint(JOINT3, CCW, 30);
//
// means:
//
//   rotate Joint 3 another 30 degrees CCW.
//
// Direction follows +Z:
//   CCW = positive
//   CW  = negative
// =====================================================

void rotateJoint(
  int channel,
  RotationDirection direction,
  float degrees
)
{
  if (degrees < 0)
  {
    degrees = -degrees;
  }


  float currentAngle =
    pulseToJointAngle(
      channel,
      currentPosition[channel]
    );


  float targetAngle =
    currentAngle;


  if (direction == CCW)
  {
    targetAngle += degrees;
  }
  else
  {
    targetAngle -= degrees;
  }


  moveJointToAngle(
    channel,
    targetAngle
  );
}

// =====================================================
// BASE
//
// ±90 degrees
// Total motion ≈ 180 degrees
// =====================================================

void rotateBase(
  RotationDirection direction,
  float degrees
)
{
  rotateJoint(
    BASE,
    direction,
    degrees
  );
}


// =====================================================
// JOINT 4 - SHOULDER
//
// ±90 degrees
// Total motion ≈ 180 degrees
// =====================================================

void rotateJoint4(
  RotationDirection direction,
  float degrees
)
{
  rotateJoint(
    JOINT4,
    direction,
    degrees
  );
}


// =====================================================
// JOINT 3 - ELBOW
//
// ±135 degrees
// Total motion ≈ 270 degrees
//
// Lower servo pulse = CCW
// =====================================================

void rotateJoint3(
  RotationDirection direction,
  float degrees
)
{
  rotateJoint(
    JOINT3,
    direction,
    degrees
  );
}


// =====================================================
// JOINT 2 - WRIST YAW
//
// ±125 degrees
// Total motion ≈ 250 degrees
//
// Higher servo pulse = CW
// Lower servo pulse  = CCW
// =====================================================

void rotateJoint2(
  RotationDirection direction,
  float degrees
)
{
  rotateJoint(
    JOINT2,
    direction,
    degrees
  );
}


// =====================================================
// JOINT 1 - WRIST ROLL
//
// Current range ≈ 90 degrees.
//
// END_EFFECTOR_TWIST is the old software name.
// Conceptually this is now Joint 1.
// =====================================================

void rotateJoint1(
  RotationDirection direction,
  float degrees
)
{
  rotateJoint(
    END_EFFECTOR_TWIST,
    direction,
    degrees
  );
}

// =====================================================
// GRIPPER
// =====================================================

void openGripper()
{
  moveServoSmooth(
    GRIPPER,
    GRIPPER_OPEN
  );
}


void closeGripper()
{
  moveServoSmooth(
    GRIPPER,
    GRIPPER_CLOSED
  );
}

// =====================================================
// GET MINIMUM FOR A SERVO
// =====================================================

int getServoMin(int channel)
{
  switch (channel)
  {
    case GRIPPER:
      return GRIPPER_MIN;

    case END_EFFECTOR_TWIST:
      return TWIST_MIN;

    case JOINT2:
      return JOINT2_MIN;

    case JOINT3:
      return JOINT3_MIN;

    case JOINT4:
      return JOINT4_MIN;

    case BASE:
      return BASE_MIN;

    default:
      return 1500;
  }
}


// =====================================================
// GET CENTER FOR A SERVO
// =====================================================

int getServoCenter(int channel)
{
  switch (channel)
  {
    case GRIPPER:
      return GRIPPER_CENTER;

    case END_EFFECTOR_TWIST:
      return TWIST_CENTER;

    case JOINT2:
      return JOINT2_CENTER;

    case JOINT3:
      return JOINT3_CENTER;

    case JOINT4:
      return JOINT4_CENTER;

    case BASE:
      return BASE_CENTER;

    default:
      return 1500;
  }
}


// =====================================================
// GET MAXIMUM FOR A SERVO
// =====================================================

int getServoMax(int channel)
{
  switch (channel)
  {
    case GRIPPER:
      return GRIPPER_MAX;

    case END_EFFECTOR_TWIST:
      return TWIST_MAX;

    case JOINT2:
      return JOINT2_MAX;

    case JOINT3:
      return JOINT3_MAX;

    case JOINT4:
      return JOINT4_MAX;

    case BASE:
      return BASE_MAX;

    default:
      return 1500;
  }
}


// =====================================================
// GET MOVEMENT STEP SIZE
// =====================================================

int getStepSize(int channel)
{
  if (channel == BASE)
  {
    return BASE_STEP_US;
  }

  if (channel == JOINT4)
  {
    return JOINT4_STEP_US;
  }

  return NORMAL_STEP_US;
}


// =====================================================
// GET MOVEMENT DELAY
// =====================================================

int getStepDelay(int channel)
{
  if (channel == BASE)
  {
    return BASE_DELAY_MS;
  }

  if (channel == JOINT4)
  {
    return JOINT4_DELAY_MS;
  }

  return NORMAL_DELAY_MS;
}


// =====================================================
// CLAMP TARGET TO SAFE SERVO RANGE
//
// No command can exceed that servo's calibrated limits.
// =====================================================

int clampServoTarget(int channel, int target)
{
  int minimum = getServoMin(channel);
  int maximum = getServoMax(channel);


  if (target < minimum)
  {
    Serial.print("WARNING: Target ");
    Serial.print(target);

    Serial.print(" below safe minimum. Clamped to ");
    Serial.println(minimum);

    return minimum;
  }


  if (target > maximum)
  {
    Serial.print("WARNING: Target ");
    Serial.print(target);

    Serial.print(" above safe maximum. Clamped to ");
    Serial.println(maximum);

    return maximum;
  }


  return target;
}


// =====================================================
// MOVE ONE SERVO SMOOTHLY
// =====================================================

void moveServoSmooth(int channel, int target)
{
  target = clampServoTarget(
    channel,
    target
  );


  int position =
    currentPosition[channel];

  int stepSize =
    getStepSize(channel);

  int stepDelay =
    getStepDelay(channel);


  // ---------------------------------------------------
  // Increase pulse width
  // ---------------------------------------------------

  while (position < target)
  {
    position += stepSize;


    if (position > target)
    {
      position = target;
    }


    pwm.writeMicroseconds(
      channel,
      position
    );


    delay(stepDelay);
  }


  // ---------------------------------------------------
  // Decrease pulse width
  // ---------------------------------------------------

  while (position > target)
  {
    position -= stepSize;


    if (position < target)
    {
      position = target;
    }


    pwm.writeMicroseconds(
      channel,
      position
    );


    delay(stepDelay);
  }


  currentPosition[channel] =
    target;
}


// =====================================================
// CENTER ONE SERVO
// =====================================================

void centerServo(
  int channel,
  const char* name
)
{
  int center =
    getServoCenter(channel);


  Serial.println();

  Serial.print("Centering ");
  Serial.println(name);

  Serial.print("Target = ");
  Serial.print(center);
  Serial.println(" us");


  moveServoSmooth(
    channel,
    center
  );


  Serial.println("Done.");
}


// =====================================================
// TEST ONE SERVO THROUGH ITS OWN SAFE RANGE
//
// Sequence:
//
// CENTER
//   ↓
// MIN
//   ↓
// MAX
//   ↓
// CENTER
// =====================================================

void testServoRange(
  int channel,
  const char* name
)
{
  int minimum =
    getServoMin(channel);

  int center =
    getServoCenter(channel);

  int maximum =
    getServoMax(channel);


  Serial.println();

  Serial.println("--------------------------------");

  Serial.print("Testing ");
  Serial.println(name);

  Serial.print("MIN    = ");
  Serial.println(minimum);

  Serial.print("CENTER = ");
  Serial.println(center);

  Serial.print("MAX    = ");
  Serial.println(maximum);

  Serial.println("--------------------------------");


  // CENTER
  Serial.println("Moving to center...");

  moveServoSmooth(
    channel,
    center
  );

  delay(TEST_HOLD_MS);


  // MIN
  Serial.println("Moving to minimum...");

  moveServoSmooth(
    channel,
    minimum
  );

  delay(TEST_HOLD_MS);


  // MAX
  Serial.println("Moving to maximum...");

  moveServoSmooth(
    channel,
    maximum
  );

  delay(TEST_HOLD_MS);


  // CENTER
  Serial.println("Returning to center...");

  moveServoSmooth(
    channel,
    center
  );

  delay(TEST_HOLD_MS);


  Serial.println("Test complete.");
}


// =====================================================
// TEST ALL SERVOS ONE AT A TIME
// =====================================================

void testAllServos()
{
  Serial.println();

  Serial.println("================================");
  Serial.println("       FULL RANGE TEST");
  Serial.println("================================");


  testServoRange(
    GRIPPER,
    "Gripper"
  );


  testServoRange(
    END_EFFECTOR_TWIST,
    "End Effector Twist"
  );


  testServoRange(
    JOINT2,
    "Joint 2"
  );


  testServoRange(
    JOINT3,
    "Joint 3"
  );


  testServoRange(
    JOINT4,
    "Joint 4"
  );


  testServoRange(
    BASE,
    "Base"
  );


  Serial.println();

  Serial.println(
    "All servo range tests complete."
  );
}


// =====================================================
// BASE TEST
// =====================================================

void testBase()
{
  Serial.println();

  Serial.println("================================");
  Serial.println("          BASE TEST");
  Serial.println("================================");


  Serial.print("Minimum: ");
  Serial.println(BASE_MIN);

  Serial.print("Center:  ");
  Serial.println(BASE_CENTER);

  Serial.print("Maximum: ");
  Serial.println(BASE_MAX);


  Serial.println();
  Serial.println("Moving to center...");

  moveServoSmooth(
    BASE,
    BASE_CENTER
  );

  delay(500);


  Serial.println(
    "Moving slowly toward minimum..."
  );

  moveServoSmooth(
    BASE,
    BASE_MIN
  );

  delay(700);


  Serial.println(
    "Moving slowly toward maximum..."
  );

  moveServoSmooth(
    BASE,
    BASE_MAX
  );

  delay(700);


  Serial.println(
    "Returning slowly to center..."
  );

  moveServoSmooth(
    BASE,
    BASE_CENTER
  );


  Serial.println(
    "Base test complete."
  );
}


// =====================================================
// MOVE TWO SERVOS SIMULTANEOUSLY
// =====================================================

void moveTwoServosSmooth(
  int channelA,
  int targetA,
  int channelB,
  int targetB
)
{
  targetA =
    clampServoTarget(
      channelA,
      targetA
    );

  targetB =
    clampServoTarget(
      channelB,
      targetB
    );


  int posA =
    currentPosition[channelA];

  int posB =
    currentPosition[channelB];


  int stepA =
    getStepSize(channelA);

  int stepB =
    getStepSize(channelB);


  int delayA =
    getStepDelay(channelA);

  int delayB =
    getStepDelay(channelB);


  // Use whichever servo requires the slower update.
  int loopDelay =
    max(delayA, delayB);


  bool finishedA = false;
  bool finishedB = false;


  while (!finishedA || !finishedB)
  {

    // =================================================
    // SERVO A
    // =================================================

    if (!finishedA)
    {
      if (posA < targetA)
      {
        posA += stepA;


        if (posA >= targetA)
        {
          posA = targetA;
          finishedA = true;
        }
      }

      else if (posA > targetA)
      {
        posA -= stepA;


        if (posA <= targetA)
        {
          posA = targetA;
          finishedA = true;
        }
      }

      else
      {
        finishedA = true;
      }


      pwm.writeMicroseconds(
        channelA,
        posA
      );
    }


    // =================================================
    // SERVO B
    // =================================================

    if (!finishedB)
    {
      if (posB < targetB)
      {
        posB += stepB;


        if (posB >= targetB)
        {
          posB = targetB;
          finishedB = true;
        }
      }

      else if (posB > targetB)
      {
        posB -= stepB;


        if (posB <= targetB)
        {
          posB = targetB;
          finishedB = true;
        }
      }

      else
      {
        finishedB = true;
      }


      pwm.writeMicroseconds(
        channelB,
        posB
      );
    }


    delay(loopDelay);
  }


  currentPosition[channelA] =
    targetA;

  currentPosition[channelB] =
    targetB;
}


// =====================================================
// TEST TWO SERVOS TOGETHER
// =====================================================

void testTwoServos(
  int channelA,
  int channelB,
  const char* nameA,
  const char* nameB
)
{
  int minA =
    getServoMin(channelA);

  int minB =
    getServoMin(channelB);

  int centerA =
    getServoCenter(channelA);

  int centerB =
    getServoCenter(channelB);

  int maxA =
    getServoMax(channelA);

  int maxB =
    getServoMax(channelB);


  Serial.println();

  Serial.println("================================");

  Serial.print("Testing ");
  Serial.print(nameA);

  Serial.print(" + ");

  Serial.println(nameB);

  Serial.println("================================");


  // ---------------------------------------------------
  // CENTER
  // ---------------------------------------------------

  Serial.println("Moving both to center...");

  moveTwoServosSmooth(
    channelA,
    centerA,

    channelB,
    centerB
  );

  delay(500);


  // ---------------------------------------------------
  // MINIMUM
  // ---------------------------------------------------

  Serial.println(
    "Moving both toward minimum..."
  );

  moveTwoServosSmooth(
    channelA,
    minA,

    channelB,
    minB
  );

  delay(500);


  // ---------------------------------------------------
  // MAXIMUM
  // ---------------------------------------------------

  Serial.println(
    "Moving both toward maximum..."
  );

  moveTwoServosSmooth(
    channelA,
    maxA,

    channelB,
    maxB
  );

  delay(500);


  // ---------------------------------------------------
  // CENTER
  // ---------------------------------------------------

  Serial.println(
    "Returning both to center..."
  );

  moveTwoServosSmooth(
    channelA,
    centerA,

    channelB,
    centerB
  );


  Serial.println(
    "Two-servo test complete."
  );
}


// =====================================================
// CENTER ALL SERVOS
// =====================================================

void centerAllServos()
{
  Serial.println();

  Serial.println(
    "Centering all servos..."
  );


  moveServoSmooth(
    GRIPPER,
    GRIPPER_CENTER
  );


  moveServoSmooth(
    END_EFFECTOR_TWIST,
    TWIST_CENTER
  );


  moveServoSmooth(
    JOINT2,
    JOINT2_CENTER
  );


  moveServoSmooth(
    JOINT3,
    JOINT3_CENTER
  );


  moveServoSmooth(
    JOINT4,
    JOINT4_CENTER
  );


  moveServoSmooth(
    BASE,
    BASE_CENTER
  );


  Serial.println(
    "All servos centered."
  );
}


// =====================================================
// PRINT SERIAL MONITOR MENU
// =====================================================

void printMenu()
{
  Serial.println();

  Serial.println(
    "================================"
  );

  Serial.println(
    "      ROBOT ARM TEST MENU"
  );

  Serial.println(
    "================================"
  );

  Serial.println();

  Serial.println(
    "1 = Slow BASE range test"
  );

  Serial.println(
    "2 = Test ALL servo ranges"
  );

  Serial.println(
    "3 = GRIPPER + TWIST"
  );

  Serial.println(
    "4 = JOINT 2 + JOINT 3"
  );

  Serial.println(
    "5 = JOINT 4 + BASE"
  );

  Serial.println(
    "6 = Center ALL servos"
  );

  Serial.println(
    "7 = Angle-based pickup and drop"
  );

  Serial.println();

  Serial.println(
    "Individual centering:"
  );

  Serial.println(
    "g = Center GRIPPER"
  );

  Serial.println(
    "t = Center END EFFECTOR TWIST"
  );

  Serial.println(
    "j = Center JOINT 2"
  );

  Serial.println(
    "k = Center JOINT 3"
  );

  Serial.println(
    "l = Center JOINT 4"
  );

  Serial.println(
    "b = Center BASE"
  );


  Serial.println();

  Serial.println(
    "m = Print this menu again"
  );

  Serial.println();

  Serial.println(
    "================================"
  );
}

// =====================================================
// PICKUP AND DROP
//
// Sequence:
//
//  1. Open gripper
//  2. Move arm into safe carry position
//  3. Rotate base toward pickup
//  4. Orient wrist for pickup
//  5. Lower/reach toward object
//  6. Close gripper
//  7. Lift object into safe carry position
//  8. Rotate base toward drop location
//  9. Orient wrist for drop
// 10. Lower object
// 11. Open gripper
// 12. Lift away
// 13. Return home
//
// All arm motion is specified in DEGREES.
// =====================================================

void pickupAndDrop()
{
  Serial.println();
  Serial.println("================================");
  Serial.println("       PICKUP AND DROP");
  Serial.println("================================");


  // ===================================================
  // STEP 1
  // OPEN GRIPPER
  // ===================================================

  Serial.println("1. Opening gripper...");

  openGripper();

  delay(700);


  // ===================================================
  // STEP 2
  // MOVE INTO SAFE CARRY POSITION
  //
  // Do this BEFORE rotating the base so the arm isn't
  // sweeping around while extended.
  // ===================================================

  Serial.println(
    "2. Moving into safe carry position..."
  );


  moveShoulderElbow(
    CARRY_SHOULDER_ANGLE,
    CARRY_ELBOW_ANGLE
  );


  setWristOrientation(
    CARRY_WRIST_YAW_ANGLE,
    CARRY_WRIST_ROLL_ANGLE
  );


  delay(700);


  // ===================================================
  // STEP 3
  // ROTATE TOWARD PICKUP LOCATION
  // ===================================================

  Serial.println(
    "3. Rotating base toward pickup..."
  );


  moveJointToAngle(
    BASE,
    PICKUP_BASE_ANGLE
  );


  delay(700);


  // ===================================================
  // STEP 4
  // SET WRIST ORIENTATION
  // ===================================================

  Serial.println(
    "4. Orienting wrist for pickup..."
  );


  setWristOrientation(
    PICKUP_WRIST_YAW_ANGLE,
    PICKUP_WRIST_ROLL_ANGLE
  );


  delay(500);


  // ===================================================
  // STEP 5
  // LOWER / REACH TOWARD OBJECT
  //
  // Only shoulder + elbow are responsible for the
  // primary reaching motion.
  // ===================================================

  Serial.println(
    "5. Reaching toward object..."
  );


  moveShoulderElbow(
    PICKUP_SHOULDER_ANGLE,
    PICKUP_ELBOW_ANGLE
  );


  delay(800);


  // ===================================================
  // STEP 6
  // GRAB OBJECT
  // ===================================================

  Serial.println(
    "6. Closing gripper..."
  );


  closeGripper();


  delay(1200);


  // ===================================================
  // STEP 7
  // LIFT / RETRACT OBJECT
  //
  // Lift BEFORE rotating the base.
  // ===================================================

  Serial.println(
    "7. Lifting object..."
  );


  moveShoulderElbow(
    CARRY_SHOULDER_ANGLE,
    CARRY_ELBOW_ANGLE
  );


  delay(800);


  // ===================================================
  // STEP 8
  // ROTATE TOWARD DROP LOCATION
  // ===================================================

  Serial.println(
    "8. Rotating toward drop location..."
  );


  moveJointToAngle(
    BASE,
    DROP_BASE_ANGLE
  );


  delay(800);


  // ===================================================
  // STEP 9
  // SET DROP WRIST ORIENTATION
  // ===================================================

  Serial.println(
    "9. Orienting wrist for drop..."
  );


  setWristOrientation(
    DROP_WRIST_YAW_ANGLE,
    DROP_WRIST_ROLL_ANGLE
  );


  delay(500);


  // ===================================================
  // STEP 10
  // LOWER OBJECT
  // ===================================================

  Serial.println(
    "10. Lowering object..."
  );


  moveShoulderElbow(
    DROP_SHOULDER_ANGLE,
    DROP_ELBOW_ANGLE
  );


  delay(800);


  // ===================================================
  // STEP 11
  // RELEASE OBJECT
  // ===================================================

  Serial.println(
    "11. Releasing object..."
  );


  openGripper();


  delay(1000);


  // ===================================================
  // STEP 12
  // MOVE AWAY FROM OBJECT
  // ===================================================

  Serial.println(
    "12. Lifting away..."
  );


  moveShoulderElbow(
    CARRY_SHOULDER_ANGLE,
    CARRY_ELBOW_ANGLE
  );


  delay(800);


  // ===================================================
  // STEP 13
  // RETURN HOME
  // ===================================================

  Serial.println(
    "13. Returning home..."
  );


  // Base home
  moveJointToAngle(
    BASE,
    0.0
  );


  // Wrist home
  setWristOrientation(
    0.0,
    0.0
  );


  // Shoulder + elbow home
  moveShoulderElbow(
    0.0,
    0.0
  );


  // Leave claw partially open / centered
  moveServoSmooth(
    GRIPPER,
    GRIPPER_CENTER
  );


  Serial.println();
  Serial.println(
    "Pickup and drop complete."
  );
}
