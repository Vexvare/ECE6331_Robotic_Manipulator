#include "Display.h"

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// ============================================================================
// ADAFRUIT PRODUCT 358: 1.8" ST7735 TFT, 128x160 (portrait)
//
// Display pin       ELEGOO/Arduino Mega 2560
// TFT_CS            D49
// D/C               D48
// RESET             D47
// MOSI              D51  (hardware SPI)
// SCK               D52  (hardware SPI)
// VCC               5V
// GND               GND
// LITE              5V  (backlight always on)
// MISO / CARD_CS    not connected (microSD is not used)
//
// This module intentionally owns all the TFT-specific details. Robot.ino
// should only call initializeDisplay() and serviceDisplay().
// ============================================================================
namespace
{
constexpr uint8_t TFT_CS_PIN    = 49;
constexpr uint8_t TFT_DC_PIN    = 48;
constexpr uint8_t TFT_RESET_PIN = 47;
constexpr uint8_t TFT_ROTATION  = 0; // Portrait: 128 wide x 160 high.
constexpr uint32_t TFT_SPI_HZ   = 1000000UL; // Conservative first test.
constexpr unsigned long DISPLAY_REFRESH_MS = 100UL;

// Adafruit's 1.8" breakout uses BLACKTAB in its graphicstest example.
// Do NOT use the old generic display's INITR_GREENTAB setting here.
constexpr uint8_t TFT_INIT_TAB = INITR_BLACKTAB;

// Diagnostic fallback only: 1 uses D51/D52 as bit-banged SPI.
// Leave 0 for regular operation (native hardware SPI).
#define DISPLAY_USE_SOFTWARE_SPI 0

#if DISPLAY_USE_SOFTWARE_SPI
Adafruit_ST7735 tft(TFT_CS_PIN, TFT_DC_PIN, 51, 52, TFT_RESET_PIN);
#else
Adafruit_ST7735 tft(TFT_CS_PIN, TFT_DC_PIN, TFT_RESET_PIN);
#endif

constexpr uint8_t FONT_WIDTH = 6;
constexpr uint8_t FONT_HEIGHT = 8;
constexpr uint8_t TEXT_CAPACITY = 24;
constexpr uint8_t STRIP_WIDTH = 128;
constexpr uint8_t STRIP_ROW_BYTES = (STRIP_WIDTH + 7) / 8;

// Small, reusable buffers: 128-byte 1-bit strip + 256-byte RGB565 row.
// A whole-screen RGB565 framebuffer would exceed a Mega's available SRAM.
GFXcanvas1 textStrip(STRIP_WIDTH, FONT_HEIGHT);
uint16_t pixelRow[STRIP_WIDTH];

struct DisplayField
{
    int16_t x;
    int16_t y;
    uint8_t charCount;
    uint16_t color;
};

enum FieldId : uint8_t
{
    STATE_FIELD,
    OBJECT_FIELD,
    FIRST_JOINT_FIELD,
    GRIPPER_FIELD = FIRST_JOINT_FIELD + DISPLAY_JOINT_COUNT,
    FIELD_COUNT
};

static_assert(DISPLAY_JOINT_COUNT == 5, "Dashboard expects five joint rows");

// Keep exactly the same portrait dashboard layout as the existing module.
const DisplayField fields[FIELD_COUNT] =
{
    {45,  24, 13, ST77XX_YELLOW}, // State
    {50,  36,  8, ST77XX_WHITE},  // Active object
    {68,  72,  9, ST77XX_WHITE},  // Base
    {68,  86,  9, ST77XX_WHITE},  // Shoulder
    {68, 100,  9, ST77XX_WHITE},  // Elbow
    {68, 114,  9, ST77XX_WHITE},  // Yaw
    {68, 128,  9, ST77XX_WHITE},  // Roll
    {40, 146, 13, ST77XX_GREEN}   // Gripper pulse
};

char lastText[FIELD_COUNT][TEXT_CAPACITY] = {};
unsigned long lastRefreshMs = 0;
bool displayReady = false;
bool redrawAllFields = true;

// ---------------------------------------------------------------------------
// Hardware reset (kept from the previous version that improved startup).
// The driver may also pulse RESET during initR(); the extra startup pulse
// is intentional and happens only during initialization.
// ---------------------------------------------------------------------------
void resetDisplayHardware()
{
    digitalWrite(TFT_CS_PIN, HIGH);
    pinMode(TFT_CS_PIN, OUTPUT);

    digitalWrite(TFT_DC_PIN, HIGH);
    pinMode(TFT_DC_PIN, OUTPUT);

    digitalWrite(TFT_RESET_PIN, HIGH);
    pinMode(TFT_RESET_PIN, OUTPUT);

    delay(100);
    digitalWrite(TFT_RESET_PIN, LOW);
    delay(20);
    digitalWrite(TFT_RESET_PIN, HIGH);
    delay(150);
}

// ---------------------------------------------------------------------------
// Render text once into monochrome RAM, then stream a whole rectangular field
// through hardware SPI. This avoids repeated tiny draw calls and full-screen
// clears while the robot is moving.
// ---------------------------------------------------------------------------
void drawTextField(int16_t x, int16_t y, uint8_t charCount,
                   const char *value, uint16_t foreground)
{
    if (!textStrip.getBuffer() || x < 0 || y < 0 ||
        x >= tft.width() || y >= tft.height())
    {
        return;
    }

    int16_t width = (int16_t)charCount * FONT_WIDTH;
    if (width > STRIP_WIDTH) width = STRIP_WIDTH;
    if (width > tft.width() - x) width = tft.width() - x;

    int16_t height = FONT_HEIGHT;
    if (height > tft.height() - y) height = tft.height() - y;
    if (width <= 0 || height <= 0) return;

    char clipped[TEXT_CAPACITY];
    uint8_t maxChars = (uint8_t)(width / FONT_WIDTH);
    if (maxChars >= TEXT_CAPACITY) maxChars = TEXT_CAPACITY - 1;

    uint8_t count = 0;
    if (value)
    {
        while (count < maxChars && value[count] != '\0')
        {
            clipped[count] = value[count];
            ++count;
        }
    }
    clipped[count] = '\0';

    textStrip.fillScreen(0);
    textStrip.setTextSize(1);
    textStrip.setTextWrap(false);
    textStrip.setTextColor(1);
    textStrip.setCursor(0, 0);
    textStrip.print(clipped);

    const uint8_t *bitmap = textStrip.getBuffer();

    tft.startWrite();
    tft.setAddrWindow(x, y, width, height);

    for (int16_t row = 0; row < height; ++row)
    {
        for (int16_t col = 0; col < width; ++col)
        {
            const uint8_t bits = bitmap[row * STRIP_ROW_BYTES + col / 8];
            const bool ink = (bits & (0x80 >> (col & 7))) != 0;
            pixelRow[col] = ink ? foreground : ST77XX_BLACK;
        }

        // Blocking write: reusing pixelRow on the next row is safe.
        tft.writePixels(pixelRow, (uint32_t)width);
    }

    tft.endWrite();
}

void drawDashboardLabels()
{
    drawTextField(22, 5, 14, "5-DOF ROBOT", ST77XX_CYAN);
    tft.drawFastHLine(0, 16, tft.width(), ST77XX_WHITE);

    drawTextField( 4,  24, 6, "STATE:", ST77XX_WHITE);
    drawTextField( 4,  36, 7, "OBJECT:", ST77XX_WHITE);
    drawTextField(20,  55, 14, "COMMAND ANGLES", ST77XX_CYAN);

    drawTextField(4,  72, 5, "BASE:", ST77XX_WHITE);
    drawTextField(4,  86, 9, "SHOULDER:", ST77XX_WHITE);
    drawTextField(4, 100, 6, "ELBOW:", ST77XX_WHITE);
    drawTextField(4, 114, 4, "YAW:", ST77XX_WHITE);
    drawTextField(4, 128, 5, "ROLL:", ST77XX_WHITE);
    drawTextField(4, 146, 5, "GRIP:", ST77XX_GREEN);
}

void formatAngle(float angle, char *buffer, size_t capacity)
{
    if (!isfinite(angle) || angle < -999.9f || angle > 999.9f)
    {
        snprintf(buffer, capacity, "%7s", "ERR");
        return;
    }

    const int16_t tenths = (int16_t)(
        angle * 10.0f + (angle >= 0.0f ? 0.5f : -0.5f)
    );
    const uint16_t magnitude = tenths < 0 ?
        (uint16_t)(-tenths) : (uint16_t)tenths;

    char number[12];
    snprintf(number, sizeof(number), "%s%u.%u",
             tenths < 0 ? "-" : "",
             (unsigned int)(magnitude / 10),
             (unsigned int)(magnitude % 10));
    snprintf(buffer, capacity, "%7s", number);
}

void updateField(uint8_t id, const char *value, bool force)
{
    const DisplayField &field = fields[id];
    char visible[TEXT_CAPACITY];
    const uint8_t limit = field.charCount < TEXT_CAPACITY ?
        field.charCount : TEXT_CAPACITY - 1;

    uint8_t count = 0;
    if (value)
    {
        while (count < limit && value[count])
        {
            visible[count] = value[count];
            ++count;
        }
    }
    visible[count] = '\0';

    if (force || strcmp(visible, lastText[id]) != 0)
    {
        drawTextField(field.x, field.y, field.charCount,
                      visible, field.color);
        memcpy(lastText[id], visible, count + 1);
    }
}

} // namespace

// ============================================================================
// PUBLIC INTERFACE (unchanged: no Robot.ino changes required)
// ============================================================================
void initializeDisplay()
{
    displayReady = false;
    resetDisplayHardware();
    tft.initR(TFT_INIT_TAB);

#if !DISPLAY_USE_SOFTWARE_SPI
    tft.setSPISpeed(TFT_SPI_HZ);
#endif

    tft.setRotation(TFT_ROTATION);
    tft.fillScreen(ST77XX_BLACK);

    if (!textStrip.getBuffer())
    {
        Serial.println(F("TFT: insufficient RAM for text strip"));
        return;
    }

    memset(lastText, 0, sizeof(lastText));
    drawDashboardLabels();

    lastRefreshMs = 0;
    redrawAllFields = true;
    displayReady = true;

    Serial.print(F("Adafruit TFT: ready "));
    Serial.print(tft.width());
    Serial.print(F(" x "));
    Serial.println(tft.height());
}

void serviceDisplay(const DisplayStatus &status, bool force)
{
    if (!displayReady) return;

    const unsigned long now = millis();
    if (!force && !redrawAllFields &&
        (unsigned long)(now - lastRefreshMs) < DISPLAY_REFRESH_MS)
    {
        return;
    }

    lastRefreshMs = now;
    force = force || redrawAllFields;
    char buffer[TEXT_CAPACITY];

    updateField(STATE_FIELD,
                status.stateText ? status.stateText : "UNKNOWN", force);

    if (status.activeObject >= 0)
        snprintf(buffer, sizeof(buffer), "%d", status.activeObject);
    else
        snprintf(buffer, sizeof(buffer), "-");
    updateField(OBJECT_FIELD, buffer, force);

    for (uint8_t joint = 0; joint < DISPLAY_JOINT_COUNT; ++joint)
    {
        if (status.initialized)
            formatAngle(status.jointAngles[joint], buffer, sizeof(buffer));
        else
            snprintf(buffer, sizeof(buffer), "%7s", "--.-");

        updateField(FIRST_JOINT_FIELD + joint, buffer, force);
    }

    snprintf(buffer, sizeof(buffer), "%d us", status.gripperUs);
    updateField(GRIPPER_FIELD, buffer, force);
    redrawAllFields = false;
}
