#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// PCA9685 wiring: gripper on channel 15; base on channel 5.
// +angle = CCW when viewed along that joint's +Z axis.
// These are estimated angles from measured pulse endpoints, not encoder feedback.
Adafruit_PWMServoDriver pwm(0x40);
const uint8_t GRIPPER = 15;
const uint8_t JOINTS = 5;
const uint8_t MAX_OBJECTS = 10; // IDs 0..9; stored in RAM until reset.
const uint8_t channel[JOINTS] = {5, 4, 3, 2, 1};
const char *jointName[JOINTS] = {"base", "shoulder", "elbow", "wrist yaw", "wrist roll"};

struct Calibration {
  int minUs, zeroUs, maxUs;
  float minDeg, maxDeg;
  int8_t ccwSign; // +1: larger pulse is CCW; -1: smaller pulse is CCW.
};

// Order: base, shoulder/J4, elbow/J3, yaw/J2, roll/J1.
// Verify base and shoulder signs with small moves; +1 is still an assumption.
const Calibration cal[JOINTS] = {
  {900, 1900, 2850, -90, 90, +1},
  {1000, 2000, 2700, -90, 90, +1},
  {400, 1880, 2850, -135, 135, -1},
  {400, 1320, 2800, -125, 125, -1},
  {550, 1800, 1800, -90, 0, +1}
};
const int GRIPPER_OPEN_US = 1200;
const int GRIPPER_CLOSE_US = 1650; // Do not exceed the measured 1700 us limit.
const int GRIPPER_CENTER_US = 1500;
const uint8_t STEP_US[JOINTS] = {2, 3, 5, 5, 5};
const uint8_t UPDATE_TICKS[JOINTS] = {2, 2, 1, 1, 1}; // 10 ms per tick.

struct Pose { float deg[JOINTS]; };
struct ObjectPose { Pose pickup, drop; bool hasPickup, hasDrop; };
ObjectPose objects[MAX_OBJECTS] = {};
int currentUs[JOINTS] = {};
int gripperUs = GRIPPER_CENTER_US;
bool initialized = false, gripTested = false, holding = false, atDrop = false;
int activeObject = -1;
char line[112];
uint8_t lineLength = 0;
bool lineOverflow = false;

bool parsePose(char *cursor, int &id, Pose &pose);
void processLine(char *input);
bool movePose(const Pose &pose);
void printMenu();

int angleToPulse(uint8_t i, float angle) {
  const Calibration &c = cal[i];
  if (angle == 0) return c.zeroUs;
  if (angle > 0) {
    int end = c.ccwSign > 0 ? c.maxUs : c.minUs;
    return c.zeroUs + (int)roundf(angle * (end - c.zeroUs) / c.maxDeg);
  }
  int end = c.ccwSign > 0 ? c.minUs : c.maxUs;
  return c.zeroUs + (int)roundf(angle * (end - c.zeroUs) / c.minDeg);
}

float pulseToAngle(uint8_t i, int pulse) {
  const Calibration &c = cal[i];
  if (pulse == c.zeroUs) return 0;
  bool ccw = c.ccwSign > 0 ? pulse > c.zeroUs : pulse < c.zeroUs;
  int end = ccw ? (c.ccwSign > 0 ? c.maxUs : c.minUs)
                : (c.ccwSign > 0 ? c.minUs : c.maxUs);
  if (end == c.zeroUs) return 0;
  return (float)(pulse - c.zeroUs) * (ccw ? c.maxDeg : c.minDeg) / (end - c.zeroUs);
}

// A single axis shares the same direction convention as a full pose.
bool moveJointToAngle(uint8_t i, float degrees) {
  if (i >= JOINTS || !isfinite(degrees) || degrees < cal[i].minDeg || degrees > cal[i].maxDeg) return false;
  Pose pose;
  for (uint8_t j = 0; j < JOINTS; ++j) pose.deg[j] = pulseToAngle(j, currentUs[j]);
  pose.deg[i] = degrees;
  return movePose(pose);
}

void moveGripper(int target) {
  if (target < 1000 || target > 1700) return;
  while (gripperUs != target) {
    int delta = target - gripperUs;
    gripperUs += delta > 0 ? min(delta, 5) : max(delta, -5);
    pwm.writeMicroseconds(GRIPPER, gripperUs);
    delay(10);
  }
}
void openGripper() { moveGripper(GRIPPER_OPEN_US); }
void closeGripper() { moveGripper(GRIPPER_CLOSE_US); }

// Synchronized, capped pulse steps. X during motion stops at the last command.
// Joint interpolation does NOT detect obstacles, collisions, or a dropped object.
bool movePose(const Pose &pose) {
  if (!initialized) return false;
  int target[JOINTS];
  for (uint8_t i = 0; i < JOINTS; ++i) target[i] = angleToPulse(i, pose.deg[i]);
  bool moving = true;
  unsigned long tick = 0;
  while (moving) {
    if (Serial.available() && (Serial.peek() == 'X' || Serial.peek() == 'x')) {
      Serial.read();
      Serial.println(F("Stopped. Outputs still holding current commands."));
      return false;
    }
    moving = false;
    for (uint8_t i = 0; i < JOINTS; ++i) {
      if (currentUs[i] == target[i]) continue;
      moving = true;
      if (tick % UPDATE_TICKS[i]) continue;
      int delta = target[i] - currentUs[i];
      int step = STEP_US[i];
      currentUs[i] += delta > 0 ? min(delta, step) : max(delta, -step);
      pwm.writeMicroseconds(channel[i], currentUs[i]);
    }
    if (moving) { delay(10); ++tick; }
  }
  return true;
}

void initializeArm() {
  if (holding) { Serial.println(F("Release the object before INIT.")); return; }
  Serial.println(F("Moving directly to calibrated centers. Keep the path clear."));
  pwm.writeMicroseconds(GRIPPER, GRIPPER_CENTER_US);
  gripperUs = GRIPPER_CENTER_US;
  for (uint8_t i = 0; i < JOINTS; ++i) {
    currentUs[i] = cal[i].zeroUs;
    pwm.writeMicroseconds(channel[i], currentUs[i]);
  }
  initialized = true;
  gripTested = atDrop = false;
  activeObject = -1;
}

// Read exactly five finite, in-range angles; reject extra tokens and invalid IDs.
bool parsePose(char *cursor, int &id, Pose &pose) {
  char *end;
  long parsed = strtol(cursor, &end, 10);
  if (end == cursor || parsed < 0 || parsed >= MAX_OBJECTS || (*end && *end != ' ' && *end != '\t')) return false;
  id = (int)parsed;
  cursor = end;
  for (uint8_t i = 0; i < JOINTS; ++i) {
    float value = strtod(cursor, &end);
    if (end == cursor || !isfinite(value) || value < cal[i].minDeg || value > cal[i].maxDeg) return false;
    if (*end && *end != ' ' && *end != '\t') return false;
    pose.deg[i] = value;
    cursor = end;
  }
  while (*cursor == ' ' || *cursor == '\t') ++cursor;
  return *cursor == '\0';
}

bool parseId(char *cursor, int &id) {
  char *end;
  long parsed = strtol(cursor, &end, 10);
  if (end == cursor || parsed < 0 || parsed >= MAX_OBJECTS) return false;
  while (*end == ' ' || *end == '\t') ++end;
  if (*end) return false;
  id = (int)parsed;
  return true;
}

void printPose(const Pose &pose) {
  for (uint8_t i = 0; i < JOINTS; ++i) {
    Serial.print(' ');
    Serial.print(pose.deg[i], 1);
  }
  Serial.println();
}

void printStatus() {
  Serial.print(F("State: "));
  if (!initialized) Serial.println(F("not initialized"));
  else if (holding) Serial.println(atDrop ? F("holding at drop pose") : F("holding object"));
  else if (gripTested) Serial.println(F("grip test awaiting H or O"));
  else Serial.println(F("idle / pickup preview"));
  Serial.print(F("Active object: ")); Serial.println(activeObject);
  Serial.print(F("Gripper: PCA9685 channel ")); Serial.print(GRIPPER);
  Serial.print(F(", last commanded ")); Serial.print(gripperUs);
  Serial.println(F(" us (no position feedback)"));
  if (initialized) {
    Serial.print(F("Last commanded [base shoulder elbow yaw roll]:"));
    for (uint8_t i = 0; i < JOINTS; ++i) { Serial.print(' '); Serial.print(pulseToAngle(i, currentUs[i]), 1); }
    Serial.println();
  }
  for (uint8_t id = 0; id < MAX_OBJECTS; ++id) {
    if (!objects[id].hasPickup && !objects[id].hasDrop) continue;
    Serial.print(F("Object ")); Serial.println(id);
    if (objects[id].hasPickup) { Serial.print(F("  P:")); printPose(objects[id].pickup); }
    if (objects[id].hasDrop) { Serial.print(F("  D:")); printPose(objects[id].drop); }
  }
}

void previewPickup(int id) {
  activeObject = id;
  gripTested = atDrop = false;
  openGripper();
  Serial.println(F("Moving to pickup preview. Use X to stop motion."));
  if (movePose(objects[id].pickup)) Serial.println(F("Check alignment; G closes the gripper for a grip test."));
  else activeObject = -1;
}

void processLine(char *input) {
  while (*input == ' ' || *input == '\t') ++input;
  if (!*input) return;
  char command = *input++;
  if (command >= 'a' && command <= 'z') command -= 'a' - 'A';
  if (*input && *input != ' ' && *input != '\t') { Serial.println(F("Bad command. Type ?")); return; }
  while (*input == ' ' || *input == '\t') ++input;

  if (command == '?') { printMenu(); return; }
  if (command == 'S') { printStatus(); return; }
  if (command == 'I' && !*input) { initializeArm(); return; }
  if (command == 'D') {
    Pose pose; int id;
    if (!parsePose(input, id, pose)) { Serial.println(F("D: ID 0..9 followed by five in-range angles.")); return; }
    if (holding && id != activeObject) { Serial.println(F("This object is still in the gripper.")); return; }
    objects[id].drop = pose;
    objects[id].hasDrop = true;
    if (!holding) { Serial.println(F("Drop pose saved. Gripper has not been confirmed holding.")); return; }
    atDrop = false;
    Serial.println(F("Moving held object to destination. Use X to stop motion."));
    if (movePose(pose)) { atDrop = true; Serial.println(F("Check placement; R releases the object.")); }
    return;
  }
  if (!initialized) { Serial.println(F("Type I to initialize at the calibrated centers first.")); return; }

  if (command == 'P') {
    Pose pose; int id;
    if (holding) { Serial.println(F("Already holding an object. Use D/M, then R.")); return; }
    if (!parsePose(input, id, pose)) { Serial.println(F("P: ID 0..9 followed by five in-range angles.")); return; }
    objects[id].pickup = pose;
    objects[id].hasPickup = true;
    previewPickup(id);
    return;
  }
  if (command == 'L') {
    int id;
    if (!parseId(input, id) || holding || !objects[id].hasPickup) {
      Serial.println(F("L requires an ID with a saved pickup pose and an empty gripper.")); return;
    }
    previewPickup(id);
    return;
  }
  if (command == 'G' && !*input) {
    if (holding || activeObject < 0 || gripTested) { Serial.println(F("First preview a pickup pose with P.")); return; }
    closeGripper();
    gripTested = true;
    Serial.println(F("Check the grasp visually. H confirms it holds; O opens to retry."));
    return;
  }
  if (command == 'H' && !*input) {
    if (!gripTested || holding) { Serial.println(F("First test the grip with G.")); return; }
    gripTested = false;
    holding = true;
    Serial.print(F("Holding object ")); Serial.print(activeObject);
    Serial.println(F(". Enter D ID base shoulder elbow yaw roll, or M ID for a saved destination."));
    return;
  }
  if (command == 'M') {
    int id;
    if (!parseId(input, id) || !holding || activeObject != id || !objects[id].hasDrop) {
      Serial.println(F("M requires the held object's ID and a saved drop pose.")); return;
    }
    atDrop = false;
    Serial.println(F("Moving to saved drop pose. Use X to stop motion."));
    if (movePose(objects[id].drop)) { atDrop = true; Serial.println(F("Check placement; R releases the object.")); }
    return;
  }
  if (command == 'R' && !*input) {
    if (!holding || !atDrop) { Serial.println(F("First reach the drop pose with D or M.")); return; }
    openGripper();
    holding = atDrop = gripTested = false;
    activeObject = -1;
    Serial.println(F("Released. Enter P for another object. Arm stays at this pose."));
    return;
  }
  if (command == 'O' && !*input) {
    if (holding) { Serial.println(F("Holding confirmed. Release only at the drop pose with R.")); return; }
    openGripper();
    gripTested = false;
    Serial.print(F("Gripper commanded open: 1200 us on channel "));
    Serial.println(GRIPPER);
    return;
  }
  if (command == 'C' && !*input) {
    if (holding || activeObject >= 0 || gripTested) {
      Serial.println(F("Pickup preview active: use G to test its grip, or O then J to cancel.")); return;
    }
    closeGripper();
    Serial.print(F("Gripper commanded closed: 1650 us on channel "));
    Serial.println(GRIPPER);
    return;
  }
  if (command == 'J') {
    char *end;
    long index = strtol(input, &end, 10);
    if (holding || end == input || index < 1 || index > JOINTS) { Serial.println(F("J: joint 1..5 and angle; only when not holding.")); return; }
    float value = strtod(end, &input);
    while (*input == ' ' || *input == '\t') ++input;
    if (input == end || *input || !isfinite(value) || value < cal[index - 1].minDeg || value > cal[index - 1].maxDeg) {
      Serial.println(F("Invalid joint angle or extra input.")); return;
    }
    activeObject = -1;
    gripTested = false;
    Serial.print(F("Moving ")); Serial.println(jointName[index - 1]);
    moveJointToAngle(index - 1, value);
    return;
  }
  Serial.println(F("Unknown or incomplete command. Type ? for help."));
}

void printMenu() {
  Serial.println(F("\nAngles: +CCW / -CW about each joint's +Z. Order: base J4 J3 J2 J1."));
  Serial.println(F("I                         initialize centers (direct motion; clear path)"));
  Serial.println(F("J 1 10                    test base at +10 deg (1=base, 2=J4 ... 5=J1)"));
  Serial.println(F("P 0 -20 15 -30 0 -20     save/preview object 0 pickup; gripper opens"));
  Serial.println(F("L 0                       preview a previously saved pickup"));
  Serial.println(F("G                         close gripper to test grasp"));
  Serial.println(F("H                         confirm visually that object is held"));
  Serial.println(F("O                         open gripper to 1200 us (also cancels failed test)"));
  Serial.println(F("C                         close gripper to 1650 us for standalone test"));
  Serial.println(F("D 0 25 10 -30 0 -20      save destination; move there if holding"));
  Serial.println(F("M 0                       move held object to its saved destination"));
  Serial.println(F("R                         release at destination after visual check"));
  Serial.println(F("S                         status and saved poses; ? help"));
  Serial.println(F("X                         stop while moving; outputs keep holding"));
  Serial.println(F("IDs 0..9. One command per line; Serial Monitor 9600 baud, Newline."));
  Serial.println(F("Bounds: base/J4 +/-90; J3 +/-135; J2 +/-125; J1 -90..0."));
  Serial.println(F("Poses live only in RAM. No collision checks or Cartesian coordinates yet."));
}

void setup() {
  Serial.begin(9600);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(500);
  Serial.println(F("Robot arm ready. No movement on boot. Place it near center, clear the path, then type I."));
  printMenu();
}

void loop() {
  /*while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (lineOverflow) Serial.println(F("Line too long; command ignored."));
      else { line[lineLength] = '\0'; processLine(line); }
      lineLength = 0;
      lineOverflow = false;
    } else if (lineLength < sizeof(line) - 1) line[lineLength++] = c;
    else lineOverflow = true;
  }*/
  
  if(Serial.available()){
    String c = Serial.readString();
    c.trim();
    processLine(c.c_str());
  }
}
