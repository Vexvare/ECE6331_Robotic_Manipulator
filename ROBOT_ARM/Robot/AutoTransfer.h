#pragma once
#include <Arduino.h>
// XYZ is the center of a 2.54 cm cube, in the corrected paper frame.
void runAutoTransfer(float x, float y, float z, uint8_t solutionNumber=0);
// Pauses at manual low-height pickup and placement alignment checkpoints.
bool autoTransferActive();
void printAutoTransferStatus();
void continueAutoTransfer();
void cancelAutoTransfer();
