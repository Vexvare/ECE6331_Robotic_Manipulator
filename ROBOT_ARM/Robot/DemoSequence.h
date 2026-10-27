#pragma once
#include <Arduino.h>

// Runs the five-object Demo 3 script. X/Y are specified in PAPER GRID LABELS,
// Z is physical centimeters. The final object is a figurine: estimated
// height assumes a 2.54cm cube and is NOT physically measured.
// branch 1 = elbow-up (negative elbow command), branch 2 = elbow-down.
// CHECK performs complete waypoint planning without commanding servos.
bool runFiveObjectDemo(uint8_t branch, bool checkOnly);
