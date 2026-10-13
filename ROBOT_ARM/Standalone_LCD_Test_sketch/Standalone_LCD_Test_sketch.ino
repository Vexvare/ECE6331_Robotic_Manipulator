#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm(0x40);

// ================================================================
// TFT PINS
// ================================================================

#define TFT_CS   49
#define TFT_DC   48
#define TFT_RST  47


// Hardware SPI on Mega 2560:
//
// MOSI = 51
// SCK  = 52
//
Adafruit_ST7735 tft =
    Adafruit_ST7735(
        TFT_CS,
        TFT_DC,
        TFT_RST
    );


// ================================================================
// TEST SETTINGS
// ================================================================

// Start with this FALSE.
//
// FALSE:
//     Screen is drawn once and never touched again.
//
// TRUE:
//     Fake joint values change periodically so we can see whether
//     updating the dashboard causes the lines.
//
const bool ENABLE_DYNAMIC_TEST = false;

const unsigned long UPDATE_INTERVAL_MS = 200;

unsigned long lastUpdate = 0;


// Fake values
float baseAngle = 0.0f;
float shoulderAngle = 0.0f;
float elbowAngle = 0.0f;
float yawAngle = 0.0f;
float rollAngle = 0.0f;

int gripperUs = 1500;


// ================================================================
// FUNCTION DECLARATIONS
// ================================================================

void initializeDisplay();

void drawStaticDashboard();

void drawDisplayField(
    int16_t x,
    int16_t y,
    uint8_t fieldChars,
    const char *text,
    uint16_t color
);

void updateFakeValues();

void updateDashboard();


// ================================================================
// SETUP
// ================================================================

void setup()
{   
    Serial.print(F("TFT width = "));
    Serial.println(tft.width());

    Serial.print(F("TFT height = "));
    Serial.println(tft.height());

    Serial.begin(9600);

    delay(500);

    initializeDisplay();

    Serial.println(
        F("Standalone LCD dashboard test running.")
    );

    Serial.println(
        F("No PCA9685, Wire, servos, or robot code active.")
    );

    Wire.begin();
    pwm.begin();
    pwm.setPWMFreq(50);

}


// ================================================================
// LOOP
// ================================================================

void loop()
{
    if (!ENABLE_DYNAMIC_TEST)
    {
        // Deliberately do absolutely nothing.
        //
        // If lines appear now, the problem has nothing to do with
        // repeatedly updating dashboard values.
        return;
    }


    unsigned long now =
        millis();


    if (
        now - lastUpdate <
        UPDATE_INTERVAL_MS
    )
    {
        return;
    }


    lastUpdate =
        now;


    updateFakeValues();

    updateDashboard();
}


// ================================================================
// DISPLAY INITIALIZATION
// ================================================================

void initializeDisplay()
{
    // We already established that GREENTAB is correct
    // for your specific ST7735 module.
    tft.initR(
        INITR_GREENTAB
    );


    // Same landscape orientation used by the robot.
    tft.setRotation(0);


    tft.fillScreen(
        ST77XX_BLACK
    );


    tft.setTextWrap(false);

    tft.setTextSize(1);


    drawStaticDashboard();


    // Initial values.
    updateDashboard();
}


// ================================================================
// STATIC DASHBOARD
// ================================================================

void drawStaticDashboard()
{
    tft.setTextWrap(false);
    tft.setTextSize(1);

    // ============================================================
    // HEADER
    // ============================================================

    tft.setTextColor(ST77XX_CYAN);

    tft.setCursor(18, 5);
    tft.print(F("5-DOF ROBOT ARM"));

    tft.drawFastHLine(
        0,
        16,
        128,
        ST77XX_WHITE
    );


    // ============================================================
    // STATUS
    // ============================================================

    tft.setTextColor(ST77XX_WHITE);

    tft.setCursor(4, 24);
    tft.print(F("STATE:"));

    tft.setCursor(4, 36);
    tft.print(F("OBJECT:"));


    // ============================================================
    // ANGLE HEADER
    // ============================================================

    tft.setTextColor(ST77XX_CYAN);

    tft.setCursor(20, 55);
    tft.print(F("COMMAND ANGLES"));


    // ============================================================
    // JOINT LABELS
    // ============================================================

    tft.setTextColor(ST77XX_WHITE);

    tft.setCursor(4, 72);
    tft.print(F("BASE:"));

    tft.setCursor(4, 86);
    tft.print(F("SHOULDER:"));

    tft.setCursor(4, 100);
    tft.print(F("ELBOW:"));

    tft.setCursor(4, 114);
    tft.print(F("YAW:"));

    tft.setCursor(4, 128);
    tft.print(F("ROLL:"));


    // ============================================================
    // GRIPPER
    // ============================================================

    tft.setTextColor(ST77XX_GREEN);

    tft.setCursor(4, 146);
    tft.print(F("GRIP:"));
}


// ================================================================
// DRAW ONE VALUE FIELD
// ================================================================

void drawDisplayField(
    int16_t x,
    int16_t y,
    uint8_t fieldChars,
    const char *text,
    uint16_t color
)
{
    char buffer[24];


    if (
        fieldChars >
        sizeof(buffer) - 1
    )
    {
        fieldChars =
            sizeof(buffer) - 1;
    }


    // Fill complete field with spaces.
    for (
        uint8_t i = 0;
        i < fieldChars;
        ++i
    )
    {
        buffer[i] =
            ' ';
    }


    buffer[fieldChars] =
        '\0';


    uint8_t length =
        strlen(text);


    if (
        length >
        fieldChars
    )
    {
        length =
            fieldChars;
    }


    memcpy(
        buffer,
        text,
        length
    );


    // Explicitly restore text state.
    tft.setTextSize(1);

    tft.setTextWrap(false);


    // Opaque text:
    //
    // foreground = requested color
    // background = black
    //
    // No fillRect() used.
    tft.setTextColor(
        color,
        ST77XX_BLACK
    );


    tft.setCursor(
        x,
        y
    );


    tft.print(
        buffer
    );
}


// ================================================================
// UPDATE DISPLAY
// ================================================================
void updateDashboard()
{
    char buffer[16];


    // ============================================================
    // STATE
    // ============================================================

    drawDisplayField(
        45,
        24,
        13,
        "IDLE",
        ST77XX_YELLOW
    );


    // ============================================================
    // OBJECT
    // ============================================================

    drawDisplayField(
        50,
        36,
        8,
        "-",
        ST77XX_WHITE
    );


    // ============================================================
    // BASE
    // ============================================================

    dtostrf(
        baseAngle,
        7,
        1,
        buffer
    );

    drawDisplayField(
        68,
        72,
        9,
        buffer,
        ST77XX_WHITE
    );


    // ============================================================
    // SHOULDER
    // ============================================================

    dtostrf(
        shoulderAngle,
        7,
        1,
        buffer
    );

    drawDisplayField(
        68,
        86,
        9,
        buffer,
        ST77XX_WHITE
    );


    // ============================================================
    // ELBOW
    // ============================================================

    dtostrf(
        elbowAngle,
        7,
        1,
        buffer
    );

    drawDisplayField(
        68,
        100,
        9,
        buffer,
        ST77XX_WHITE
    );


    // ============================================================
    // YAW
    // ============================================================

    dtostrf(
        yawAngle,
        7,
        1,
        buffer
    );

    drawDisplayField(
        68,
        114,
        9,
        buffer,
        ST77XX_WHITE
    );


    // ============================================================
    // ROLL
    // ============================================================

    dtostrf(
        rollAngle,
        7,
        1,
        buffer
    );

    drawDisplayField(
        68,
        128,
        9,
        buffer,
        ST77XX_WHITE
    );


    // ============================================================
    // GRIPPER
    // ============================================================

    snprintf(
        buffer,
        sizeof(buffer),
        "%d us",
        gripperUs
    );

    drawDisplayField(
        40,
        146,
        13,
        buffer,
        ST77XX_GREEN
    );
}


// ================================================================
// FAKE ROBOT MOVEMENT
// ================================================================

void updateFakeValues()
{
    baseAngle +=
        1.0f;


    if (
        baseAngle >
        90.0f
    )
    {
        baseAngle =
            -90.0f;
    }


    shoulderAngle =
        baseAngle * 0.5f;


    elbowAngle =
        -baseAngle;


    yawAngle =
        baseAngle * 0.75f;


    rollAngle =
        -baseAngle * 0.5f;


    gripperUs +=
        10;


    if (
        gripperUs >
        1700
    )
    {
        gripperUs =
            1200;
    }
}