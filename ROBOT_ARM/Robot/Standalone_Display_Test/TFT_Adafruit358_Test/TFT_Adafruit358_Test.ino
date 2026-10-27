// Standalone diagnostic sketch for Adafruit Product 358, 1.8" ST7735 TFT.
// Test WITHOUT robot/servo movement code. Upload as a separate Arduino sketch.
//
// Adafruit TFT -> ELEGOO Mega 2560
// VCC -> 5V, GND -> GND, LITE -> 5V
// SCK -> 52, MOSI -> 51, TFT_CS -> 49, D/C -> 48, RESET -> 47
// MISO and CARD_CS are not needed for this display-only test.

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

constexpr uint8_t TFT_CS = 49;
constexpr uint8_t TFT_DC = 48;
constexpr uint8_t TFT_RST = 47;
Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);

void setup()
{
    Serial.begin(115200);
    tft.initR(INITR_BLACKTAB);
    tft.setSPISpeed(1000000UL);
    tft.setRotation(0); // Portrait.
    tft.fillScreen(ST77XX_BLACK);

    const int16_t w = tft.width();
    tft.fillRect(0, 0, w / 3, 24, ST77XX_RED);
    tft.fillRect(w / 3, 0, w / 3, 24, ST77XX_GREEN);
    tft.fillRect(2 * (w / 3), 0, w - 2 * (w / 3), 24, ST77XX_BLUE);

    tft.setTextSize(1);
    tft.setTextWrap(false);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(8, 38);
    tft.print(F("ADAFRUIT ST7735"));
    tft.setCursor(8, 54);
    tft.print(F("MEGA 2560 SPI"));
    tft.setCursor(8, 70);
    tft.print(w);
    tft.print('x');
    tft.print(tft.height());
    tft.setCursor(8, 94);
    tft.setTextColor(ST77XX_GREEN);
    tft.print(F("WIRING TEST OK"));

    Serial.print(F("ST7735 initialized: "));
    Serial.print(w);
    Serial.print('x');
    Serial.println(tft.height());
}

void loop()
{
    // No servo commands, no repeated clearing, no animations.
}
