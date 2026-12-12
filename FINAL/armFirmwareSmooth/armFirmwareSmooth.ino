#include <Wire.h>
#include <Arduino.h>

#define USE_PCA9685_SERVO_EXPANDER
#define MAX_EASING_SERVOS 4

#include "ServoEasing.hpp"

ServoEasing Servo0(PCA9685_DEFAULT_ADDRESS);
ServoEasing Servo1(PCA9685_DEFAULT_ADDRESS);
ServoEasing Servo2(PCA9685_DEFAULT_ADDRESS);
ServoEasing Servo3(PCA9685_DEFAULT_ADDRESS);


// j0...j3
uint8_t chan[] = {3, 4, 5, 6};

uint16_t limits[][2] = {
  {580, 2500},   // j0 -> base -> {min, max} -> ch3
  {1100, 2350},  // j1 -> ch4
  {500, 2180},   // j2 -> ch5
  {600, 2460}    // j3 -> ch6
};

// centers j0...j3: 1550, 1450, 1110, 930

void move(int j0, int j1, int j2, int j3){
  Servo0.easeTo((int)j0, 10);
  Servo1.easeTo((int)j1, 10);
  Servo2.easeTo((int)j2, 10);
  Servo3.easeTo((int)j3, 10);
}


void _init(){ move(1550, 1450, 1110, 930); }


void setup() {
  Serial.begin(115200);
  Servo0.attach(3);
  Servo1.attach(4);
  Servo2.attach(5);
  Servo3.attach(6);
  delay(300);
}

void loop() {
  Servo1.easeTo(40);
  for(;;);

}
