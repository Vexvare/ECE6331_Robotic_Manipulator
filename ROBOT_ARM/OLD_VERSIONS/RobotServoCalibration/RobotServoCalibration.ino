#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);


// =====================================================
// PCA9685 CHANNEL ASSIGNMENTS
// =====================================================

#define GRIPPER               15
#define END_EFFECTOR_TWIST     14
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
#define JOINT3_MAX      3500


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


// -----------------------------------------------------
// PICKUP LOCATION
// -----------------------------------------------------

#define PICKUP_BASE     1500

#define PICKUP_JOINT2   1500
#define PICKUP_JOINT3   2100
#define PICKUP_JOINT4   2200


// -----------------------------------------------------
// CARRY / LIFT POSITION
// -----------------------------------------------------

#define CARRY_JOINT2    1320
#define CARRY_JOINT3    1880
#define CARRY_JOINT4    2000


// -----------------------------------------------------
// DROP LOCATION
// -----------------------------------------------------

#define DROP_BASE       2300

#define DROP_JOINT2     1500
#define DROP_JOINT3     2100
#define DROP_JOINT4     2200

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

        pickAndPlaceDemo();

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
    "7 = Pick-and-place demonstration"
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
// PICK AND PLACE DEMONSTRATION
//
// Sequence:
//
// 1. Center arm
// 2. Open gripper
// 3. Rotate toward object
// 4. Lower/reach toward object
// 5. Close gripper
// 6. Lift object
// 7. Rotate toward destination
// 8. Lower object
// 9. Open gripper
// 10. Lift away
// 11. Return to center
// =====================================================

void pickAndPlaceDemo()
{
  Serial.println();
  Serial.println("================================");
  Serial.println("      PICK AND PLACE DEMO");
  Serial.println("================================");


  // ===================================================
  // STEP 1: START FROM CENTER
  // ===================================================

  Serial.println("1. Moving to starting position...");

  centerAllServos();

  delay(1000);


  // ===================================================
  // STEP 2: OPEN THE GRIPPER
  // ===================================================

  Serial.println("2. Opening gripper...");

  moveServoSmooth(
    GRIPPER,
    GRIPPER_OPEN
  );

  delay(700);


  // ===================================================
  // STEP 3: ROTATE TOWARD THE OBJECT
  // ===================================================

  Serial.println("3. Rotating toward object...");

  moveServoSmooth(
    BASE,
    PICKUP_BASE
  );

  delay(700);


  // ===================================================
  // STEP 4: REACH TOWARD THE OBJECT
  //
  // Move Joint 2 and Joint 3 together first.
  // Then move Joint 4 into the pickup orientation.
  // ===================================================

  Serial.println("4. Reaching toward object...");

  moveTwoServosSmooth(
    JOINT2,
    PICKUP_JOINT2,

    JOINT3,
    PICKUP_JOINT3
  );


  moveServoSmooth(
    JOINT4,
    PICKUP_JOINT4
  );

  delay(800);


  // ===================================================
  // STEP 5: GRAB OBJECT
  // ===================================================

  Serial.println("5. Grabbing object...");

  moveServoSmooth(
    GRIPPER,
    GRIPPER_CLOSED
  );

  delay(1200);


  // ===================================================
  // STEP 6: LIFT OBJECT
  // ===================================================

  Serial.println("6. Lifting object...");

  moveServoSmooth(
    JOINT4,
    CARRY_JOINT4
  );


  moveTwoServosSmooth(
    JOINT2,
    CARRY_JOINT2,

    JOINT3,
    CARRY_JOINT3
  );

  delay(800);


  // ===================================================
  // STEP 7: ROTATE TO DROP LOCATION
  // ===================================================

  Serial.println("7. Moving object to destination...");

  moveServoSmooth(
    BASE,
    DROP_BASE
  );

  delay(800);


  // ===================================================
  // STEP 8: LOWER OBJECT
  // ===================================================

  Serial.println("8. Lowering object...");

  moveTwoServosSmooth(
    JOINT2,
    DROP_JOINT2,

    JOINT3,
    DROP_JOINT3
  );


  moveServoSmooth(
    JOINT4,
    DROP_JOINT4
  );

  delay(800);


  // ===================================================
  // STEP 9: RELEASE OBJECT
  // ===================================================

  Serial.println("9. Releasing object...");

  moveServoSmooth(
    GRIPPER,
    GRIPPER_OPEN
  );

  delay(1000);


  // ===================================================
  // STEP 10: MOVE AWAY FROM OBJECT
  // ===================================================

  Serial.println("10. Moving away from object...");

  moveServoSmooth(
    JOINT4,
    CARRY_JOINT4
  );


  moveTwoServosSmooth(
    JOINT2,
    CARRY_JOINT2,

    JOINT3,
    CARRY_JOINT3
  );

  delay(800);


  // ===================================================
  // STEP 11: RETURN HOME
  // ===================================================

  Serial.println("11. Returning home...");

  moveServoSmooth(
    BASE,
    BASE_CENTER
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
    GRIPPER,
    GRIPPER_CENTER
  );


  Serial.println();
  Serial.println("Pick-and-place demo complete.");
}