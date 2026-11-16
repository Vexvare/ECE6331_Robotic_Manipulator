#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

#define SERVOMIN    150
#define SERVOMAX    600
#define USMIN       600
#define USMAX       2400
#define SERVO_FREQ  50

#define XCH         5
#define YCH         4

#define XMIN        850
#define XMAX        2600

#define YMIN        900
#define YMAX        2000

void setX(uint16_t pulse){ pwm.writeMicroseconds(XCH, pulse); }
void setY(uint16_t pulse){ pwm.writeMicroseconds(YCH, pulse); }

uint16_t x;
uint16_t y;

bool parsed = false;  // false if x,y data is stale, true after parsing and before movement

void servoInit(){
  setX(1800);
  setY(YMIN);
  x = 1800;
  y = YMIN;
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ); 
  delay(300);
  servoInit();
}



// receives [<num>;]
void parse1D(String cmd){
  int semicolon = cmd.indexOf(';');
  String num = cmd.substring(0, semicolon);
  uint16_t X = num.toInt();
  if(X < XMIN || X > XMAX) return;
  parsed = true;
  setX(X);
  parsed = false;
}

// receives [<num>,<num>;]
void parse2D(String cmd){
  int comma = cmd.indexOf(',');
  int semicolon = cmd.indexOf(';');
  String numx = cmd.substring(0, comma);
  String numy = cmd.substring(comma+1, semicolon);
  uint16_t X = numx.toInt();
  uint16_t Y = numy.toInt();
  if(X < XMIN || X > XMAX) return;
  if(Y < YMIN || Y > YMAX) return;
  parsed = true;
  setX(X);
  setY(Y);
  parsed = false;
}

void loop() {
  // Command structure:
  // Init:  [0,<num>,<num>;]
  // 1D:    [1,<num>;]
  // 2D:    [2,<num>,<num>;]
  while(!Serial.available()) {}
  String cmd = Serial.readString();
  cmd.trim();
  if(cmd.charAt(0) == '0') parse2D(cmd.substring(2));   // init
  if(cmd.charAt(0) == '1') parse1D(cmd.substring(2));   // 1D
  if(cmd.charAt(0) == '2') parse2D(cmd.substring(2));   // 2D
}
