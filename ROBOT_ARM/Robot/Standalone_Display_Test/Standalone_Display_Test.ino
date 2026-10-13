#include "Display.h"

// This sketch only exercises the TFT. It sends no servo commands.
static unsigned long lastUpdate = 0;
static uint32_t updateCount = 0;

void setup()
{
    Serial.begin(9600);
    initializeDisplay();
    Serial.println(F("Standalone TFT test: changing values every 100 ms."));
}

void loop()
{
    const unsigned long now = millis();
    if ((unsigned long)(now - lastUpdate) < 100) return;
    lastUpdate = now;
    ++updateCount;

    DisplayStatus status = {};
    status.initialized = (updateCount % 100) < 90;
    status.stateText = (updateCount % 40) < 20 ? "IDLE" : "GRIP_TEST";
    status.activeObject = (int)((updateCount / 20) % 3) - 1;
    for (uint8_t i = 0; i < DISPLAY_JOINT_COUNT; ++i)
    {
        const int16_t phase = (int16_t)((updateCount + i * 37UL) % 360);
        status.jointAngles[i] = (float)(phase - 180) + 0.1f * i;
    }
    status.gripperUs = 1000 + (int)(updateCount % 701);
    serviceDisplay(status);

    if (updateCount % 100 == 0)
    {
        Serial.print(F("Display updates: "));
        Serial.println(updateCount);
    }
}
