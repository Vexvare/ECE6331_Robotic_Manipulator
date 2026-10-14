#pragma once
#include <Arduino.h>

// Supervised transfer workflow: never commands joint motion.
// XYZ coordinates are in cm, referenced to the graph-paper origin.
// Z is the cube CENTER, not its bottom surface.
void beginBlockTransfer(float x, float y, float z);
void advanceBlockTransfer();
void cancelBlockTransfer();
void printBlockTransferStatus();
bool blockTransferActive();
