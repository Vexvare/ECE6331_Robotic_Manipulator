#pragma once

#include <Arduino.h>

// ==================================================================
// DISPLAY DATA
// ==================================================================

constexpr uint8_t DISPLAY_JOINT_COUNT = 5;

struct DisplayStatus
{
    bool initialized;
    const char *stateText;
    int activeObject;
    float jointAngles[DISPLAY_JOINT_COUNT];
    int gripperUs;
};

// ==================================================================
// PUBLIC DISPLAY FUNCTIONS
// ==================================================================

void initializeDisplay();

void serviceDisplay(
    const DisplayStatus &status,
    bool force = false
);
