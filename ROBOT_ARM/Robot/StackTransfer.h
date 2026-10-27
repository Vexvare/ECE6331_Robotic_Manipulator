#pragma once
#include <Arduino.h>

// Top-down source stack -> bottom-up destination stack.
// XYZ are PHYSICAL centimeters (printed grid squares are 0.95 cm).
// Per-cube full Cartesian route preflight, then no confirmation prompts.
// Holds no encoder or force feedback; physical grasp is not verified.
bool runStackTransfer(float sourceX, float sourceY, uint8_t cubeCount,
                      float destinationX=4.75f, float destinationY=4.75f,
                      bool preflightOnly=false);

// Fully automatic single-block pickup and drop, using cube CENTER coordinates.
// preflightOnly evaluates the entire path WITHOUT moving any motors.
bool runSingleAutoTransfer(float sourceX, float sourceY, float pickupZ,
                           float destinationX=4.75f, float destinationY=4.75f,
                           float dropZ=1.27f, bool preflightOnly=false);

// Reuse the preallocated STACK planning buffer for DEMO, which is never run
// concurrently with STACK. Prevents ~1400 bytes of duplicate SRAM allocation.
struct Pose;
Pose *stackTransferDemoWorkspace(uint8_t &capacity);
