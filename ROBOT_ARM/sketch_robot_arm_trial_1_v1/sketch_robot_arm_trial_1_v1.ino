#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);


// =====================================================
// PCA9685 CHANNEL ASSIGNMENTS
// =====================================================

#define GRIPPER 15
#define JOINT1   1
#define JOINT2   2
#define JOINT3   3
#define JOINT4   4
#define BASE     5


// =====================================================
// INDIVIDUAL SERVO CENTER POSITIONS
// =====================================================

#define GRIPPER_CENTER 1500 // range is from 1000-1700, with ~1500 in center (i.e jaw kinda open). #TODO tighten the jaws to close fully at 1700, keeping it at anything greater than 1700 gets it REALLY hot. 
#define END_EFFECTOR_TWIST_CENTER  1800 // range is from 550-1800, with about 1800 in the center (note: center in this case is w.r.t the center of the arm). Going lower tilts it CW and going higher is CCW (WRT looking at the claw).
#define JOINT2_CENTER  1320 // range is from 400-2800 with about 1330 in the center. So.. anything lower than 400 makes the servo kinda give up? 
#define JOINT3_CENTER  1880 // range is from 400-2850 with about 1880 almost exactly in the center. Anything less than 400 makes the servo kinda give up? Same for anything greater than 2850.
#define JOINT4_CENTER  2000 // range is from 1000-2700 with about 2050 almost exactly in the center. Technically it can go to 2900 but lets keep it max at 2850 
                            // because otherwise it rams the battery underneath it, AND it seems like this specific motor is carrying the most weight, 
                            // so if it's greater than 2700 it just will NOT get back into position unless the other motors assist it... 
#define BASE_CENTER    1900 // range is from 900-2850 with about 1900 almost exactly in the center.


// =====================================================
// TEMPORARY SAFE SERVO RANGE
//
// Eventually we can give EACH servo its own MIN/MAX too.
// For now these are deliberately conservative.
// =====================================================

#define SERVO_MIN 1100
#define SERVO_MAX 1900


// =====================================================
// MOVEMENT SPEED SETTINGS
// =====================================================

// Normal joints
#define NORMAL_STEP_US       5
#define NORMAL_STEP_DELAY_MS 10

// Base gets slower movement because it shakes the arm
#define BASE_STEP_US         2
#define BASE_STEP_DELAY_MS   20


// =====================================================
// CURRENT COMMANDED POSITIONS
//
// The PCA9685 does not report the actual servo position,
// so we keep track of the pulse width we last commanded.
// =====================================================

int currentPosition[16];


// =====================================================
// GET CENTER POSITION FOR ANY SERVO
// =====================================================

int getServoCenter(int channel)
{
  switch (channel)
  {
    case GRIPPER:
      return GRIPPER_CENTER;

    case JOINT1:
      return END_EFFECTOR_TWIST_CENTER;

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
// SETUP
// =====================================================

void setup()
{
  Serial.begin(9600);

  pwm.begin();
  pwm.setPWMFreq(50);

  delay(1000);


  // ---------------------------------------------------
  // Store each servo's individual center position
  // ---------------------------------------------------

  currentPosition[GRIPPER] = GRIPPER_CENTER;
  currentPosition[JOINT1]  = END_EFFECTOR_TWIST_CENTER;
  currentPosition[JOINT2]  = JOINT2_CENTER;
  currentPosition[JOINT3]  = JOINT3_CENTER;
  currentPosition[JOINT4]  = JOINT4_CENTER;
  currentPosition[BASE]    = BASE_CENTER;


  // ---------------------------------------------------
  // Move each servo to its defined center
  // ---------------------------------------------------

  pwm.writeMicroseconds(GRIPPER, GRIPPER_CENTER);
  pwm.writeMicroseconds(JOINT1,  END_EFFECTOR_TWIST_CENTER);
  pwm.writeMicroseconds(JOINT2,  JOINT2_CENTER);
  pwm.writeMicroseconds(JOINT3,  JOINT3_CENTER);
  pwm.writeMicroseconds(JOINT4,  JOINT4_CENTER);
  pwm.writeMicroseconds(BASE,    BASE_CENTER);

  delay(1500);


  // ---------------------------------------------------
  // Serial Monitor Menu
  // ---------------------------------------------------

  Serial.println();
  Serial.println("================================");
  Serial.println("      ROBOT ARM TEST MENU");
  Serial.println("================================");
  Serial.println();

  Serial.println("1 = Slow BASE test");
  Serial.println("2 = Range test ALL servos");
  Serial.println("3 = JOINT 1 + JOINT 2");
  Serial.println("4 = JOINT 3 + JOINT 4");
  Serial.println("5 = BASE + GRIPPER");
  Serial.println("6 = Center ALL servos");

  Serial.println();

  Serial.println("Individual center commands:");
  Serial.println("g = Center GRIPPER");
  Serial.println("a = Center JOINT 1");
  Serial.println("b = Center JOINT 2");
  Serial.println("c = Center JOINT 3");
  Serial.println("d = Center JOINT 4");
  Serial.println("e = Center BASE");

  Serial.println();
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop()
{
  if (Serial.available())
  {
    char command = Serial.read();

    switch (command)
    {

      // -----------------------------------------------
      // Movement tests
      // -----------------------------------------------

      case '1':
        testBase();
        break;

      case '2':
        testAllServos();
        break;

      case '3':
        testTwoServos(
          JOINT1,
          JOINT2,
          "Joint 1",
          "Joint 2"
        );
        break;

      case '4':
        testTwoServos(
          JOINT3,
          JOINT4,
          "Joint 3",
          "Joint 4"
        );
        break;

      case '5':
        testTwoServos(
          BASE,
          GRIPPER,
          "Base",
          "Gripper"
        );
        break;

      case '6':
        centerAllServos();
        break;


      // -----------------------------------------------
      // Individual centering commands
      // -----------------------------------------------

      case 'g':
        centerServo(GRIPPER, "Gripper");
        break;

      case 'a':
        centerServo(JOINT1, "Joint 1");
        break;

      case 'b':
        centerServo(JOINT2, "Joint 2");
        break;

      case 'c':
        centerServo(JOINT3, "Joint 3");
        break;

      case 'd':
        centerServo(JOINT4, "Joint 4");
        break;

      case 'e':
        centerServo(BASE, "Base");
        break;
    }
  }
}


// =====================================================
// MOVE ONE SERVO SMOOTHLY
// =====================================================

void moveServoSmooth(int channel, int target)
{
  int stepSize;
  int stepDelay;


  // ---------------------------------------------------
  // Base gets slower motion
  // ---------------------------------------------------

  if (channel == BASE)
  {
    stepSize = BASE_STEP_US;
    stepDelay = BASE_STEP_DELAY_MS;
  }
  else
  {
    stepSize = NORMAL_STEP_US;
    stepDelay = NORMAL_STEP_DELAY_MS;
  }


  int position = currentPosition[channel];


  // ---------------------------------------------------
  // Move toward a larger pulse width
  // ---------------------------------------------------

  if (target > position)
  {
    while (position < target)
    {
      position += stepSize;

      if (position > target)
      {
        position = target;
      }

      pwm.writeMicroseconds(channel, position);

      delay(stepDelay);
    }
  }


  // ---------------------------------------------------
  // Move toward a smaller pulse width
  // ---------------------------------------------------

  else if (target < position)
  {
    while (position > target)
    {
      position -= stepSize;

      if (position < target)
      {
        position = target;
      }

      pwm.writeMicroseconds(channel, position);

      delay(stepDelay);
    }
  }


  currentPosition[channel] = target;
}


// =====================================================
// CENTER ONE SERVO
// =====================================================

void centerServo(int channel, const char* name)
{
  int center = getServoCenter(channel);

  Serial.print("Centering ");
  Serial.print(name);

  Serial.print(" at ");
  Serial.print(center);

  Serial.println(" us");

  moveServoSmooth(channel, center);

  Serial.println("Done.");
}


// =====================================================
// TEST ONE SERVO THROUGH CURRENT SAFE RANGE
// =====================================================

void testServoRange(int channel, const char* name)
{
  int center = getServoCenter(channel);

  Serial.println();

  Serial.print("Testing range of ");
  Serial.println(name);


  // Center
  Serial.print(" -> Center: ");
  Serial.println(center);

  moveServoSmooth(channel, center);

  delay(500);


  // Minimum
  Serial.print(" -> Minimum: ");
  Serial.println(SERVO_MIN);

  moveServoSmooth(channel, SERVO_MIN);

  delay(500);


  // Maximum
  Serial.print(" -> Maximum: ");
  Serial.println(SERVO_MAX);

  moveServoSmooth(channel, SERVO_MAX);

  delay(500);


  // Back to that servo's individual center
  Serial.print(" -> Returning to center: ");
  Serial.println(center);

  moveServoSmooth(channel, center);

  delay(700);


  Serial.println("Done.");
}


// =====================================================
// TEST ALL SERVOS
// =====================================================

void testAllServos()
{
  Serial.println();
  Serial.println("==============================");
  Serial.println("     FULL SERVO RANGE TEST");
  Serial.println("==============================");

  testServoRange(GRIPPER, "Gripper");

  testServoRange(JOINT1, "Joint 1");

  testServoRange(JOINT2, "Joint 2");

  testServoRange(JOINT3, "Joint 3");

  testServoRange(JOINT4, "Joint 4");

  testServoRange(BASE, "Base");

  Serial.println();
  Serial.println("All range tests complete.");
}


// =====================================================
// SLOW BASE TEST
// =====================================================

void testBase()
{
  Serial.println();
  Serial.println("==============================");
  Serial.println("        SLOW BASE TEST");
  Serial.println("==============================");


  // Get the BASE'S individual center
  int center = BASE_CENTER;


  Serial.print("Center: ");
  Serial.println(center);

  moveServoSmooth(BASE, center);

  delay(500);


  Serial.println("Moving toward minimum...");

  moveServoSmooth(BASE, SERVO_MIN);

  delay(700);


  Serial.println("Moving toward maximum...");

  moveServoSmooth(BASE, SERVO_MAX);

  delay(700);


  Serial.println("Returning to center...");

  moveServoSmooth(BASE, center);


  Serial.println("Base test complete.");
}


// =====================================================
// MOVE TWO SERVOS AT THE SAME TIME
// =====================================================

void moveTwoServosSmooth(
  int channelA,
  int targetA,
  int channelB,
  int targetB)
{
  int posA = currentPosition[channelA];
  int posB = currentPosition[channelB];

  bool finishedA = false;
  bool finishedB = false;


  while (!finishedA || !finishedB)
  {

    // =================================================
    // SERVO A
    // =================================================

    if (!finishedA)
    {
      int stepA;

      if (channelA == BASE)
      {
        stepA = BASE_STEP_US;
      }
      else
      {
        stepA = NORMAL_STEP_US;
      }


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


      pwm.writeMicroseconds(channelA, posA);
    }


    // =================================================
    // SERVO B
    // =================================================

    if (!finishedB)
    {
      int stepB;

      if (channelB == BASE)
      {
        stepB = BASE_STEP_US;
      }
      else
      {
        stepB = NORMAL_STEP_US;
      }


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


      pwm.writeMicroseconds(channelB, posB);
    }


    delay(10);
  }


  currentPosition[channelA] = targetA;
  currentPosition[channelB] = targetB;
}


// =====================================================
// TEST TWO SERVOS TOGETHER
// =====================================================

void testTwoServos(
  int channelA,
  int channelB,
  const char* nameA,
  const char* nameB)
{
  Serial.println();

  Serial.print("Testing ");
  Serial.print(nameA);

  Serial.print(" + ");

  Serial.println(nameB);


  // Get each servo's OWN center
  int centerA = getServoCenter(channelA);
  int centerB = getServoCenter(channelB);


  // ---------------------------------------------------
  // Start at individual centers
  // ---------------------------------------------------

  Serial.println("Centering both...");

  moveTwoServosSmooth(
    channelA, centerA,
    channelB, centerB
  );

  delay(500);


  // ---------------------------------------------------
  // Move both toward minimum
  // ---------------------------------------------------

  Serial.println("Moving both toward minimum...");

  moveTwoServosSmooth(
    channelA, SERVO_MIN,
    channelB, SERVO_MIN
  );

  delay(700);


  // ---------------------------------------------------
  // Move both toward maximum
  // ---------------------------------------------------

  Serial.println("Moving both toward maximum...");

  moveTwoServosSmooth(
    channelA, SERVO_MAX,
    channelB, SERVO_MAX
  );

  delay(700);


  // ---------------------------------------------------
  // Return each servo to ITS OWN center
  // ---------------------------------------------------

  Serial.println("Returning both to center...");

  moveTwoServosSmooth(
    channelA, centerA,
    channelB, centerB
  );


  Serial.println("Two-servo test complete.");
}


// =====================================================
// CENTER ALL SERVOS
// =====================================================

void centerAllServos()
{
  Serial.println();
  Serial.println("Centering all servos...");


  moveServoSmooth(
    GRIPPER,
    GRIPPER_CENTER
  );

  moveServoSmooth(
    JOINT1,
    END_EFFECTOR_TWIST_CENTER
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


  Serial.println("All servos centered.");
}