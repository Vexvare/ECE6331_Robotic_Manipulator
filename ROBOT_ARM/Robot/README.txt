DISPLAY SPI / BUFFERED DRAWING TEST

Install the replacement module
1. Back up the Display.cpp currently in your robot sketch folder.
2. Replace that file with the top-level Display.cpp from this package.
3. Keep your existing Display.h; the included header has the same interface.
4. Compile and upload your existing modular robot sketch.
5. If updateDisplay() was commented out for an earlier test, restore that call
   in loop(). Keep initializeDisplay(); updateDisplay(true); in setup().

The screen remains 128 x 160 portrait, using INITR_GREENTAB and Mega pins
CS=49, DC=48, RST=47. Hardware SPI uses Mega MOSI=51 and SCK=52.

What this version changes
- Hardware SPI drawing runs at 1 MHz.
- Both labels and values are rendered into one reusable monochrome strip.
- Each text field is streamed through one rectangular address window, with
  matching pixel counts and a complete black background in the same transfer.
- No repeated full-screen clears, periodic resets, or automatic recovery.
- Display caches are invalidated at initialization.
- Angle formatting is bounded; nonfinite/out-of-display-range angles show ERR.
- Refresh remains 100 ms; unchanged visible text produces no TFT writes.

The monochrome pixel storage is 128 bytes and the RGB scanline is 256 bytes;
there is also cache/object overhead. No full-screen framebuffer is allocated.
The monochrome strip is allocated once by GFXcanvas1 and checked for failure.
The narrow state field retains the previous 13-character visible limit.

Test
Start after one complete power cycle, then cause repeated value changes using
your normal commands (with servo power still disconnected). Note whether the
first dashboard is clean, approximately how many updates occur before lines,
and whether a reset after corruption now restores a clean dashboard.

If lines persist
Open Standalone_Display_Test/Standalone_Display_Test.ino in Arduino IDE,
select Mega 2560, and upload it. Display.cpp and Display.h are already copied
into that folder. It changes values 10 times per second without servo control.
Run for a few minutes. This replaces the robot sketch on the Mega; upload your
robot sketch again afterward to restore it.

Optional second communication test
In the Display.cpp you are testing, change:
    #define DISPLAY_USE_SOFTWARE_SPI 0
to:
    #define DISPLAY_USE_SOFTWARE_SPI 1
Then upload again. No wiring change is needed for Mega pins 51/52. Software SPI
also slows the driver's initialization commands, which otherwise use the
library's default speed before setSPISpeed() takes effect. Software SPI can
block the robot program longer; use it to diagnose before choosing it permanently.

Verification
Software formatting, change detection, reset-cache behavior, window bounds,
and transfer pixel counts were checked with host-side instrumented driver
substitutes. The actual Mega toolchain and physical TFT were not available
here; compile in Arduino IDE and test on your hardware. This is a candidate
fix, not a confirmed diagnosis.

Uses the existing Adafruit GFX and Adafruit ST7735/ST7789 libraries.
