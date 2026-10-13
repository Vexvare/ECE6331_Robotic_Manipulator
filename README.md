# Robotic Arm Manipulator

Arduino-based robotic arm project for ECE 6311. The arm uses an ELEGOO Mega 2560 R3 to control servos through a PCA9685 PWM driver and displays status on an ST7735 TFT screen.

## Hardware

- ELEGOO Mega 2560 R3 (ATmega2560)
- PCA9685 16-channel PWM servo driver
- Five rotary joints and a gripper (six servos total)
- 1.8-inch ST7735 TFT display
- External regulated 5 V supply for the servos

## Project files

- `ROBOT_ARM/Robot/` — main robotic arm sketch and source modules
- `ROBOT_ARM/Standalone_LCD_Test_sketch/` — LCD diagnostics
- `graphicstest/` — optional graphics test sketch (if kept)

## Setup

1. Install Arduino IDE and select **Arduino Mega or Mega 2560**.
2. Install the libraries listed in [`libraries.txt`](libraries.txt) using **Sketch > Include Library > Manage Libraries**.
3. Open the `.ino` sketch in `ROBOT_ARM/Robot/`.
4. Connect the PCA9685, display, and a suitable external servo power supply. Ensure the Arduino and servo supply share a common ground.
5. Select the correct serial port and upload.

> Servo calibration and channel mappings are hardware-specific. Verify them before commanding motion.

## Features

- Multi-servo control through PCA9685
- Calibrated joint positioning and smooth movements
- Serial control and automated pick-and-place sequences
- TFT status display

## Dependencies

See [`libraries.txt`](libraries.txt). Arduino's built-in `Wire` and `SPI` libraries are also used where applicable.
