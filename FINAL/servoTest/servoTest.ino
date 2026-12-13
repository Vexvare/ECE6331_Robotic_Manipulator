#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm(0x40);

void setup() {
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(300);
}

void loop() {
  pwm.writeMicroseconds(6, 1120);
  for(;;);
}
