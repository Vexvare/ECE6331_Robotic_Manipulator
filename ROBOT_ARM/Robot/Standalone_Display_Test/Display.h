#pragma once

#include <Arduino.h>

// Display-facing snapshot of the robot state.
// Robot control code remains independent of TFT hardware and libraries.
constexpr uint8_t DISPLAY_JOINT_COUNT = 5;

struct DisplayStatus
{
    bool initialized;
    const char *stateText;
    int activeObject;
    float jointAngles[DISPLAY_JOINT_COUNT];
    int gripperUs;
};

// Initialize the Adafruit 1.8" 128x160 ST7735 TFT once during setup().
void initializeDisplay();

// Call from loop() with the latest robot state. Only changed values redraw.
// Pass force=true after a deliberate full-dashboard reset, if necessary.
void serviceDisplay(const DisplayStatus &status, bool force = false);
