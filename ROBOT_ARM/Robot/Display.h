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

// Show a persistent Demo 3 completion summary on the TFT. Height is an
// estimate from commanded placement, not a distance-sensor measurement.
void showDemoSummary(uint8_t objectsAttempted,float estimatedHeightCm,uint8_t branch);
void clearDemoSummary();
// Compact live demo page: solution count and target quadrant for filming.
void showDemoProgress(uint8_t objectNumber,uint8_t branch,uint8_t ikSolutions,
                      const char *quadrantLabel);
