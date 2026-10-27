#include "Display.h"

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// ==================================================================
// DISPLAY CONFIGURATION
// ==================================================================
static const uint8_t TFT_CS  = 49;
static const uint8_t TFT_DC  = 48;
static const uint8_t TFT_RST = 47;
static const uint8_t TFT_ROTATION = 0; // Portrait; use 2 if upside-down.
static const uint32_t TFT_SPI_HZ = 1000000UL;
static const unsigned long DISPLAY_REFRESH_MS = 100;

/*
    First try hardware SPI at 1 MHz.

    If corruption persists, set this to 1 and upload again to test
    software SPI using the SAME Mega MOSI/SCK wiring (51 and 52).
    Software SPI is slower and is a diagnostic fallback; TFT_SPI_HZ
    only controls hardware SPI.
*/
#define DISPLAY_USE_SOFTWARE_SPI 0

#if DISPLAY_USE_SOFTWARE_SPI
static Adafruit_ST7735 tft(TFT_CS, TFT_DC, 51, 52, TFT_RST);
#else
static Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
#endif

static const uint8_t FONT_WIDTH = 6;
static const uint8_t FONT_HEIGHT = 8;
static const uint8_t STRIP_WIDTH = 128;
static const uint8_t STRIP_ROW_BYTES = (STRIP_WIDTH + 7) / 8;
static const uint8_t TEXT_CAPACITY = 24;

/*
    Allocate one 128-byte monochrome strip once, rather than a full
    screen framebuffer. One reusable RGB565 scanline uses 256 bytes.
    Text is drawn in RAM, then sent as one rectangular TFT window.
*/
static GFXcanvas1 textStrip(STRIP_WIDTH, FONT_HEIGHT);
static uint16_t pixelRow[STRIP_WIDTH];

struct DisplayField
{
    int16_t x;
    int16_t y;
    uint8_t chars;
    uint16_t color;
};

enum FieldIndex
{
    STATE_FIELD,
    OBJECT_FIELD,
    FIRST_JOINT_FIELD,
    GRIPPER_FIELD = FIRST_JOINT_FIELD + DISPLAY_JOINT_COUNT,
    FIELD_COUNT
};

static_assert(DISPLAY_JOINT_COUNT == 5, "This dashboard has five joint rows.");

static const DisplayField fields[FIELD_COUNT] =
{
    {45,  24, 13, ST77XX_YELLOW},
    {50,  36,  8, ST77XX_WHITE},
    {68,  72,  9, ST77XX_WHITE},
    {68,  86,  9, ST77XX_WHITE},
    {68, 100,  9, ST77XX_WHITE},
    {68, 114,  9, ST77XX_WHITE},
    {68, 128,  9, ST77XX_WHITE},
    {40, 146, 13, ST77XX_GREEN}
};

static char lastText[FIELD_COUNT][TEXT_CAPACITY] = {};
static unsigned long lastDisplayRefresh = 0;
static bool displayReady = false;
static bool displayNeedsFullRefresh = true;
static bool demoSummaryVisible = false;
static bool demoProgressVisible = false;

// ==================================================================
// RESET AND RECTANGULAR TEXT TRANSFER
// ==================================================================
static void hardwareResetDisplay()
{
    // Preload pin levels before enabling outputs to avoid a CS glitch.
    digitalWrite(TFT_CS, HIGH);
    pinMode(TFT_CS, OUTPUT);
    digitalWrite(TFT_DC, HIGH);
    pinMode(TFT_DC, OUTPUT);
    digitalWrite(TFT_RST, HIGH);
    pinMode(TFT_RST, OUTPUT);

    delay(100);
    digitalWrite(TFT_RST, LOW);
    delay(20);
    digitalWrite(TFT_RST, HIGH);
    delay(150);
}

static void drawTextField(
    int16_t x,
    int16_t y,
    uint8_t fieldChars,
    const char *text,
    uint16_t color
)
{
    if (!textStrip.getBuffer() || x < 0 || y < 0 ||
        x >= tft.width() || y >= tft.height())
    {
        return;
    }

    int16_t width = (int16_t)fieldChars * FONT_WIDTH;
    if (width > STRIP_WIDTH) width = STRIP_WIDTH;
    if (width > tft.width() - x) width = tft.width() - x;
    int16_t height = FONT_HEIGHT;
    if (height > tft.height() - y) height = tft.height() - y;
    if (width <= 0 || height <= 0) return;

    // Limit the input to the number of complete visible character cells.
    char clipped[TEXT_CAPACITY];
    uint8_t limit = (uint8_t)(width / FONT_WIDTH);
    if (limit >= TEXT_CAPACITY) limit = TEXT_CAPACITY - 1;
    uint8_t count = 0;
    if (text)
    {
        while (count < limit && text[count] != '\0')
        {
            clipped[count] = text[count];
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
        for (int16_t column = 0; column < width; ++column)
        {
            const uint8_t bits = bitmap[row * STRIP_ROW_BYTES + column / 8];
            const bool ink = (bits & (0x80 >> (column & 7))) != 0;
            pixelRow[column] = ink ? color : ST77XX_BLACK;
        }

        // Blocking transfer: the scanline can safely be reused afterward.
        tft.writePixels(pixelRow, (uint32_t)width);
    }

    tft.endWrite();
}

static void drawStaticDashboard()
{
    // Use the same buffered path for labels and dynamic values.
    drawTextField(22, 5, 14, "5-DOF ROBOT", ST77XX_CYAN);
    tft.drawFastHLine(0, 16, tft.width(), ST77XX_WHITE);
    drawTextField(4, 24, 6, "STATE:", ST77XX_WHITE);
    drawTextField(4, 36, 7, "OBJECT:", ST77XX_WHITE);
    drawTextField(20, 55, 14, "COMMAND ANGLES", ST77XX_CYAN);
    drawTextField(4, 72, 5, "BASE:", ST77XX_WHITE);
    drawTextField(4, 86, 9, "SHOULDER:", ST77XX_WHITE);
    drawTextField(4, 100, 6, "ELBOW:", ST77XX_WHITE);
    drawTextField(4, 114, 4, "YAW:", ST77XX_WHITE);
    drawTextField(4, 128, 5, "ROLL:", ST77XX_WHITE);
    drawTextField(4, 146, 5, "GRIP:", ST77XX_GREEN);
}

void initializeDisplay()
{
    displayReady = false;
    demoSummaryVisible = false;
    demoProgressVisible = false;
    hardwareResetDisplay();
    tft.initR(INITR_GREENTAB);

#if !DISPLAY_USE_SOFTWARE_SPI
    // initR uses the library's initialization speed. This setting takes
    // effect before rotation, screen clearing, and all dashboard writes.
    tft.setSPISpeed(TFT_SPI_HZ);
#endif

    tft.setRotation(TFT_ROTATION);
    tft.fillScreen(ST77XX_BLACK);

    if (!textStrip.getBuffer())
    {
        Serial.println(F("TFT: insufficient RAM for text strip."));
        return;
    }

    memset(lastText, 0, sizeof(lastText));
    drawStaticDashboard();
    lastDisplayRefresh = 0;
    displayNeedsFullRefresh = true;
    displayReady = true;

    Serial.print(F("TFT: portrait buffered test, "));
    Serial.print(tft.width());
    Serial.print(F(" x "));
    Serial.println(tft.height());
}

// ==================================================================
// BOUNDED FORMATTING AND CHANGE DETECTION
// ==================================================================
static void formatAngle(float angle, char *buffer, size_t capacity)
{
    // Avoid unbounded float formatting and invalid float-to-int casts.
    // These limits are display limits, not changes to the robot's pose.
    if (!isfinite(angle) || angle < -999.9f || angle > 999.9f)
    {
        snprintf(buffer, capacity, "%7s", "ERR");
        return;
    }

    const int16_t tenths = (int16_t)(
        angle * 10.0f + (angle >= 0.0f ? 0.5f : -0.5f)
    );
    const uint16_t magnitude = tenths < 0 ? (uint16_t)(-tenths) : (uint16_t)tenths;
    char number[12];
    snprintf(number, sizeof(number), "%s%u.%u",
        tenths < 0 ? "-" : "",
        (unsigned int)(magnitude / 10),
        (unsigned int)(magnitude % 10));
    snprintf(buffer, capacity, "%7s", number);
}

static void updateField(uint8_t index, const char *text, bool force)
{
    const DisplayField &field = fields[index];
    char visible[TEXT_CAPACITY];
    uint8_t count = 0;
    // Compare only text that can actually appear in this field.
    while (count < field.chars && count < TEXT_CAPACITY - 1 && text[count])
    {
        visible[count] = text[count];
        ++count;
    }
    visible[count] = '\0';

    if (force || strcmp(visible, lastText[index]) != 0)
    {
        drawTextField(field.x, field.y, field.chars, visible, field.color);
        memcpy(lastText[index], visible, count + 1);
    }
}

void serviceDisplay(const DisplayStatus &status, bool force)
{
    if (!displayReady || demoSummaryVisible || demoProgressVisible) return;
    const unsigned long now = millis();
    if (!force && !displayNeedsFullRefresh &&
        (unsigned long)(now - lastDisplayRefresh) < DISPLAY_REFRESH_MS)
    {
        return;
    }

    lastDisplayRefresh = now;
    force = force || displayNeedsFullRefresh;
    char buffer[TEXT_CAPACITY];

    updateField(STATE_FIELD, status.stateText ? status.stateText : "UNKNOWN", force);
    if (status.activeObject >= 0)
        snprintf(buffer, sizeof(buffer), "%d", status.activeObject);
    else
        snprintf(buffer, sizeof(buffer), "-");
    updateField(OBJECT_FIELD, buffer, force);

    for (uint8_t i = 0; i < DISPLAY_JOINT_COUNT; ++i)
    {
        if (status.initialized)
            formatAngle(status.jointAngles[i], buffer, sizeof(buffer));
        else
            snprintf(buffer, sizeof(buffer), "%7s", "--.-");
        updateField(FIRST_JOINT_FIELD + i, buffer, force);
    }

    snprintf(buffer, sizeof(buffer), "%d us", status.gripperUs);
    updateField(GRIPPER_FIELD, buffer, force);
    displayNeedsFullRefresh = false;
}


// ==================================================================
// DEMO COMPLETION PAGE
// ==================================================================
void showDemoSummary(uint8_t objectsAttempted,float estimatedHeightCm,uint8_t branch)
{
    if (!displayReady) return;
    demoSummaryVisible=true;
    demoProgressVisible=false;
    tft.fillScreen(ST77XX_BLACK);
    drawTextField(4, 9, 20, "ROBOT DEMO COMPLETE", ST77XX_CYAN);
    char line[24];
    snprintf(line,sizeof(line),"RUN: T%u",(unsigned)branch);
    drawTextField(4, 40, 20, line, ST77XX_WHITE);
    snprintf(line,sizeof(line),"OBJECTS: %u",(unsigned)objectsAttempted);
    drawTextField(4, 59, 20, line, ST77XX_GREEN);
    const uint16_t tenths=(uint16_t)(estimatedHeightCm*10.0f+0.5f);
    snprintf(line,sizeof(line),"HEIGHT~ %u.%u cm",(unsigned)(tenths/10),
             (unsigned)(tenths%10));
    drawTextField(4, 81, 20, line, ST77XX_YELLOW);
    drawTextField(4, 113, 20, "ESTIMATED ONLY", ST77XX_WHITE);
    drawTextField(4, 133, 20, "NO HEIGHT SENSOR", ST77XX_WHITE);
}

void clearDemoSummary()
{
    if(!displayReady || (!demoSummaryVisible && !demoProgressVisible)) return;
    demoSummaryVisible=false;
    demoProgressVisible=false;
    tft.fillScreen(ST77XX_BLACK);
    memset(lastText,0,sizeof(lastText));
    drawStaticDashboard();
    displayNeedsFullRefresh=true;
}


void showDemoProgress(uint8_t objectNumber,uint8_t branch,uint8_t ikSolutions,
                      const char *quadrantLabel)
{
    if(!displayReady || demoSummaryVisible) return;
    if(!demoProgressVisible) {
        demoProgressVisible=true;
        tft.fillScreen(ST77XX_BLACK);
        drawTextField(4, 8, 20, "INVERSE KINEMATICS", ST77XX_CYAN);
        drawTextField(4, 142, 20, "AUTO DEMO IN PROGRESS", ST77XX_GREEN);
    }
    char line[24];
    snprintf(line,sizeof(line),"SELECTED: T%u",(unsigned)branch);
    drawTextField(4, 36, 20, line, ST77XX_YELLOW);
    snprintf(line,sizeof(line),"BLOCK: %u / 5",(unsigned)objectNumber);
    drawTextField(4, 55, 20, line, ST77XX_WHITE);
    snprintf(line,sizeof(line),"IK SOLUTIONS: %u",(unsigned)ikSolutions);
    drawTextField(4, 76, 20, line, ST77XX_GREEN);
    snprintf(line,sizeof(line),"QUADRANT: %s",quadrantLabel?quadrantLabel:"?");
    drawTextField(4, 97, 20, line, ST77XX_WHITE);
    drawTextField(4, 117, 20, branch==1 ? "ELBOW UP" : "ELBOW DOWN",
                  ST77XX_YELLOW);
}
