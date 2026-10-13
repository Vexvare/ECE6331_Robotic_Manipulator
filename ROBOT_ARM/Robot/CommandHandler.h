#pragma once

#include <Arduino.h>

// Call from loop() to collect and execute newline-terminated commands.
void serviceSerialCommands();

// Prints the available serial commands at startup or in response to ?.
void printMenu();
