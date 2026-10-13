#include "Display.h"

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

#include <string.h>
#include <stdio.h>


// ==================================================================
// PRIVATE TFT CONFIGURATION
// ==================================================================

static const uint8_t TFT_CS  = 49;
static const uint8_t TFT_DC  = 48;
static const uint8_t TFT_RST = 47;


/*
    True portrait mode for the ST7735 logical coordinate system:

        Rotation 0 -> 128 x 160
        Rotation 2 -> 128 x 160, flipped 180 degrees

    If the portrait image is upside-down on the mounted screen,
    change this from 0 to 2.
*/
static const uint8_t TFT_ROTATION = 0;


static Adafruit_ST7735 tft(
    TFT_CS,
    TFT_DC,
    TFT_RST
);


// Refresh checking can happen frequently, but actual TFT writes only
// occur when a displayed value changes.
static const unsigned long DISPLAY_REFRESH_MS = 100;

static unsigned long lastDisplayRefresh = 0;


/*
    Set true whenever the TFT is initialized/reset so that the next
    serviceDisplay() call redraws every dynamic field.
*/
static bool displayNeedsFullRefresh = true;


// ==================================================================
// PRIVATE FUNCTION DECLARATIONS
// ==================================================================

static void hardwareResetDisplay();

static void drawStaticDashboard();

static void drawDisplayField(
    int16_t x,
    int16_t y,
    uint8_t fieldChars,
    const char *text,
    uint16_t color
);

static int16_t angleToDisplayTenths(
    float angle
);


// ==================================================================
// HARDWARE RESET
// ==================================================================

static void hardwareResetDisplay()
{
    /*
        We observed that a complete power cycle could clear display
        corruption / a white-screen state.

        The Adafruit library already supports the reset pin, but this
        explicit reset pulse puts the ST7735 into a known state before
        initR() runs.

        CS is held HIGH while the controller is being reset so the TFT
        remains deselected during the reset sequence.
    */

    pinMode(TFT_CS, OUTPUT);
    digitalWrite(TFT_CS, HIGH);

    pinMode(TFT_RST, OUTPUT);

    // Allow the display power rail to settle after MCU startup.
    delay(100);

    digitalWrite(TFT_RST, HIGH);
    delay(10);

    digitalWrite(TFT_RST, LOW);
    delay(20);

    digitalWrite(TFT_RST, HIGH);

    // ST7735 needs time after reset before initialization commands.
    delay(150);
}


// ==================================================================
// DISPLAY INITIALIZATION
// ==================================================================

void initializeDisplay()
{
    hardwareResetDisplay();


    /*
        This particular 1.8" ST7735 module has already been verified
        to require INITR_GREENTAB.
    */
    tft.initR(
        INITR_GREENTAB
    );


    /*
        Portrait logical coordinate system:
            width  = 128
            height = 160
    */
    tft.setRotation(
        TFT_ROTATION
    );


    /*
        Full-screen clear happens ONCE during initialization.

        Normal display updates do NOT clear the whole screen.
    */
    tft.fillScreen(
        ST77XX_BLACK
    );


    tft.setTextWrap(false);

    tft.setTextSize(1);


    drawStaticDashboard();


    /*
        Make sure the first serviceDisplay() after initialization
        repopulates every dynamic field.
    */
    displayNeedsFullRefresh = true;

    lastDisplayRefresh = 0;
}


// ==================================================================
// STATIC DASHBOARD
// ==================================================================

static void drawStaticDashboard()
{
    tft.setTextWrap(false);

    tft.setTextSize(1);


    // --------------------------------------------------------------
    // HEADER
    // --------------------------------------------------------------

    tft.setTextColor(
        ST77XX_CYAN
    );

    tft.setCursor(
        18,
        5
    );

    tft.print(
        F("5-DOF ROBOT ARM")
    );


    tft.drawFastHLine(
        0,
        16,
        128,
        ST77XX_WHITE
    );


    // --------------------------------------------------------------
    // STATE / OBJECT
    // --------------------------------------------------------------

    tft.setTextColor(
        ST77XX_WHITE
    );


    tft.setCursor(
        4,
        24
    );

    tft.print(
        F("STATE:")
    );


    tft.setCursor(
        4,
        36
    );

    tft.print(
        F("OBJECT:")
    );


    // --------------------------------------------------------------
    // JOINT SECTION
    // --------------------------------------------------------------

    tft.setTextColor(
        ST77XX_CYAN
    );


    tft.setCursor(
        20,
        55
    );

    tft.print(
        F("COMMAND ANGLES")
    );


    tft.setTextColor(
        ST77XX_WHITE
    );


    tft.setCursor(
        4,
        72
    );

    tft.print(
        F("BASE:")
    );


    tft.setCursor(
        4,
        86
    );

    tft.print(
        F("SHOULDER:")
    );


    tft.setCursor(
        4,
        100
    );

    tft.print(
        F("ELBOW:")
    );


    tft.setCursor(
        4,
        114
    );

    tft.print(
        F("YAW:")
    );


    tft.setCursor(
        4,
        128
    );

    tft.print(
        F("ROLL:")
    );


    // --------------------------------------------------------------
    // GRIPPER
    // --------------------------------------------------------------

    tft.setTextColor(
        ST77XX_GREEN
    );


    tft.setCursor(
        4,
        146
    );

    tft.print(
        F("GRIP:")
    );
}


// ==================================================================
// DRAW ONE VALUE FIELD
// ==================================================================

static void drawDisplayField(
    int16_t x,
    int16_t y,
    uint8_t fieldChars,
    const char *text,
    uint16_t color
)
{
    char buffer[24];


    // --------------------------------------------------------------
    // Prevent writing beyond the local character buffer.
    // --------------------------------------------------------------

    if (
        fieldChars >
        sizeof(buffer) - 1
    )
    {
        fieldChars =
            sizeof(buffer) - 1;
    }


    // --------------------------------------------------------------
    // Fill the complete field with spaces.
    //
    // This lets a shorter new value completely overwrite a longer
    // previous value without clearing a large rectangle.
    // --------------------------------------------------------------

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


    // --------------------------------------------------------------
    // Copy the new text into the padded field.
    // --------------------------------------------------------------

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


    // --------------------------------------------------------------
    // Explicitly establish TFT text state.
    // --------------------------------------------------------------

    tft.setTextSize(1);

    tft.setTextWrap(false);


    /*
        Supplying both foreground and background colors makes the
        text opaque. Each character cell overwrites its old contents
        without requiring fillRect().
    */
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


// ==================================================================
// ANGLE DISPLAY HELPER
// ==================================================================

static int16_t angleToDisplayTenths(
    float angle
)
{
    /*
        The dashboard displays one decimal place.

        Convert the angle to tenths so we only redraw when the
        value visible to the user actually changes.

        Examples:
             12.34 deg -> 123
            -25.07 deg -> -251
    */

    if (angle >= 0.0f)
    {
        return (int16_t)(
            angle * 10.0f +
            0.5f
        );
    }


    return (int16_t)(
        angle * 10.0f -
        0.5f
    );
}


// ==================================================================
// DYNAMIC DISPLAY UPDATE
// ==================================================================

void serviceDisplay(
    const DisplayStatus &status,
    bool force
)
{
    unsigned long now =
        millis();


    // --------------------------------------------------------------
    // UPDATE RATE LIMIT
    // --------------------------------------------------------------

    if (
        !force &&
        !displayNeedsFullRefresh &&
        (now - lastDisplayRefresh) <
        DISPLAY_REFRESH_MS
    )
    {
        return;
    }


    lastDisplayRefresh =
        now;


    /*
        A hardware reset / reinitialization invalidates whatever was
        previously cached as "already displayed".
    */
    if (displayNeedsFullRefresh)
    {
        force = true;
    }


    // =================================================================
    // PREVIOUSLY DISPLAYED VALUES
    // =================================================================

    static char lastStateText[20] =
        "";

    static int lastObject =
        -32768;

    static bool lastInitialized =
        false;

    static int16_t lastJointTenths[DISPLAY_JOINT_COUNT] =
    {
        -32768,
        -32768,
        -32768,
        -32768,
        -32768
    };

    static int lastGripperUs =
        -32768;


    const bool initChanged =
        (
            status.initialized !=
            lastInitialized
        );


    // =================================================================
    // STATE
    // =================================================================

    const char *stateText =
        status.stateText;


    if (stateText == nullptr)
    {
        stateText =
            "UNKNOWN";
    }


    if (
        force ||
        strcmp(
            stateText,
            lastStateText
        ) != 0
    )
    {
        drawDisplayField(
            45,
            24,
            13,
            stateText,
            ST77XX_YELLOW
        );


        strncpy(
            lastStateText,
            stateText,
            sizeof(lastStateText) - 1
        );


        lastStateText[
            sizeof(lastStateText) - 1
        ] = '\0';
    }


    // =================================================================
    // OBJECT
    // =================================================================

    if (
        force ||
        status.activeObject !=
        lastObject
    )
    {
        char buffer[8];


        if (
            status.activeObject >= 0
        )
        {
            snprintf(
                buffer,
                sizeof(buffer),
                "%d",
                status.activeObject
            );
        }

        else
        {
            strcpy(
                buffer,
                "-"
            );
        }


        drawDisplayField(
            50,
            36,
            8,
            buffer,
            ST77XX_WHITE
        );


        lastObject =
            status.activeObject;
    }


    // =================================================================
    // JOINT ANGLES
    // =================================================================

    const int16_t jointY[DISPLAY_JOINT_COUNT] =
    {
        72,     // Base
        86,     // Shoulder
        100,    // Elbow
        114,    // Yaw
        128     // Roll
    };


    // --------------------------------------------------------------
    // Robot has not been initialized yet.
    // --------------------------------------------------------------

    if (!status.initialized)
    {
        if (
            force ||
            initChanged
        )
        {
            for (
                uint8_t i = 0;
                i < DISPLAY_JOINT_COUNT;
                ++i
            )
            {
                drawDisplayField(
                    68,
                    jointY[i],
                    9,
                    "--.-",
                    ST77XX_WHITE
                );


                lastJointTenths[i] =
                    -32768;
            }
        }
    }


    // --------------------------------------------------------------
    // Robot has a known commanded pose.
    // --------------------------------------------------------------

    else
    {
        for (
            uint8_t i = 0;
            i < DISPLAY_JOINT_COUNT;
            ++i
        )
        {
            int16_t displayedTenths =
                angleToDisplayTenths(
                    status.jointAngles[i]
                );


            if (
                force ||
                initChanged ||
                displayedTenths !=
                lastJointTenths[i]
            )
            {
                char buffer[12];


                dtostrf(
                    status.jointAngles[i],
                    7,
                    1,
                    buffer
                );


                drawDisplayField(
                    68,
                    jointY[i],
                    9,
                    buffer,
                    ST77XX_WHITE
                );


                lastJointTenths[i] =
                    displayedTenths;
            }
        }
    }


    // =================================================================
    // GRIPPER
    // =================================================================

    if (
        force ||
        status.gripperUs !=
        lastGripperUs
    )
    {
        char buffer[16];


        snprintf(
            buffer,
            sizeof(buffer),
            "%d us",
            status.gripperUs
        );


        drawDisplayField(
            40,
            146,
            13,
            buffer,
            ST77XX_GREEN
        );


        lastGripperUs =
            status.gripperUs;
    }


    lastInitialized =
        status.initialized;

    displayNeedsFullRefresh =
        false;
}
