#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const uint8_t STEPS = 25;
const uint16_t MOVE_DELAY = 40; //ms

#define IN1 18
#define IN2 17
#define IN3 16
#define IN4 15
#define SOL 14

Adafruit_PWMServoDriver pwm(0x40);

// j0...j3
uint8_t chan[] = {7, 8, 9, 10};

uint16_t limits[][2] = {
  {580, 2500},   // j0 -> base -> {min, max} -> ch3
  {1100, 2350},  // j1 -> ch4
  {500, 2180},   // j2 -> ch5
  {600, 2460}    // j3 -> ch6
};

uint16_t pos[] = {0, 0, 0, 0};

// centers j0...j3: 1550, 1450, 1110, 930

void _moveLinear(uint16_t j0, uint16_t j1, uint16_t j2, uint16_t j3){
  pwm.writeMicroseconds(chan[0], j0); pos[0] = j0;
  pwm.writeMicroseconds(chan[1], j1); pos[1] = j1;
  pwm.writeMicroseconds(chan[2], j2); pos[2] = j2;
  pwm.writeMicroseconds(chan[3], j3); pos[3] = j3;
}

void _init(){ 
  _moveLinear(1550, 1500, 1150, 1120);
}

// Does absolutely nothing -> placeholder
void nop(){
  return;
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(SOL, OUTPUT);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  digitalWrite(SOL, LOW);
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(300);
  _init();
  delay(1000);
}

uint8_t buf0[80];      // allocate byte buffers of len size with some headroom
uint8_t buf1[80];       
uint8_t buf2[80];       
uint8_t buf3[80];      
uint16_t valBuf0[40];  // allcoate uint16 buffers of half byte buffer size
uint16_t valBuf1[40];  
uint16_t valBuf2[40];  
uint16_t valBuf3[40];  
uint16_t j0 = 0;
uint16_t j1 = 0;
uint16_t j2 = 0;
uint16_t j3 = 0;
uint8_t done[4] = {0, 0, 0, 0};
uint8_t doneFlag = 0;
uint8_t finished = 0;
uint8_t gripperState = 0;

void move(){
  for(uint8_t i = 0; i < STEPS; i++){
    pos[0] = valBuf0[i];
    pos[1] = valBuf1[i];
    pos[2] = valBuf2[i];
    pos[3] = valBuf3[i];
    _moveLinear(pos[0], pos[1], pos[2], pos[3]);
    delay(MOVE_DELAY);
  }
  pos[0] = j0;
  pos[1] = j1;
  pos[2] = j2;
  pos[3] = j3;
  _moveLinear(pos[0], pos[1], pos[2], pos[3]);
}

void execute(){
  finished = 1;
  done[0] = 0;
  done[1] = 0;
  done[2] = 0;
  done[3] = 0;
  move();
}

void clearBuffers(){
  for(uint8_t i = 0; i < 40; i++){
    valBuf0[i] = 0;
    valBuf1[i] = 0;
    valBuf2[i] = 0;
    valBuf3[i] = 0;
  }
  for(uint8_t i = 0; i < 80; i++){
    buf0[i] = 0;
    buf1[i] = 0;
    buf2[i] = 0;
    buf3[i] = 0;
  }
}

void openGripper(){
  digitalWrite(SOL, HIGH);
  delay(3000);
  digitalWrite(SOL, LOW);
  delay(500);
  digitalWrite(SOL, HIGH);
  delay(500);
  digitalWrite(SOL, LOW);
  delay(100);
  digitalWrite(SOL, HIGH);
  delay(300);
  digitalWrite(SOL, LOW);
  delay(100);
}

void closeGripper(){
  digitalWrite(IN1, HIGH);
  digitalWrite(IN3, HIGH);
  delay(3000);
  digitalWrite(IN1, LOW);
  digitalWrite(IN3, LOW);
}

void loop() {
  // Command format in bytes: start -> len -> little endian data
  uint8_t cmd = 0x00;
  uint8_t len = 0;
  if(Serial.available()){
    delay(20);
    Serial.readBytes(&cmd, 1);
    if(cmd == 0x70){  // Read buffer for J0
      doneFlag = 0;
      finished = 0;
      Serial.readBytes(&len, 1);
      uint8_t j0buf[2];
      Serial.readBytes(j0buf, 2);
      j0 = (j0buf[1] << 8) | j0buf[0];
      Serial.readBytes(buf0, len);
      int idx = 0;    // index in final buffer
      for(uint8_t i = 0; i < len; i++){
        if(i%2 == 0){ valBuf0[idx] = (buf0[i+1] << 8) | buf0[i]; idx++; }
      }
      done[0] = 1;
      //Serial.write(0x60);
    }
    if(cmd == 0x71){  // Read buffer for J1
      doneFlag = 0;
      finished = 0;
      Serial.readBytes(&len, 1);
      uint8_t j1buf[2];
      Serial.readBytes(j1buf, 2);
      j1 = (j1buf[1] << 8) | j1buf[0];
      Serial.readBytes(buf1, len);
      int idx = 0;    // index in final buffer
      for(uint8_t i = 0; i < len; i++){
        if(i%2 == 0){ valBuf1[idx] = (buf1[i+1] << 8) | buf1[i]; idx++; }
      }
      done[1] = 1;
      //Serial.write(0x60);
    }
    if(cmd == 0x72){  // Read buffer for J2
      doneFlag = 0;
      finished = 0;
      Serial.readBytes(&len, 1);
      uint8_t j2buf[2];
      Serial.readBytes(j2buf, 2);
      j2 = (j2buf[1] << 8) | j2buf[0];
      Serial.readBytes(buf2, len);
      int idx = 0;    // index in final buffer
      for(uint8_t i = 0; i < len; i++){
        if(i%2 == 0){ valBuf2[idx] = (buf2[i+1] << 8) | buf2[i]; idx++; }
      }
      done[2] = 1;
      //Serial.write(0x60);
    }
    if(cmd == 0x73){  // Read buffer for J3
      doneFlag = 0;
      finished = 0;
      Serial.readBytes(&len, 1);
      uint8_t j3buf[2];
      Serial.readBytes(j3buf, 2);
      j3 = (j3buf[1] << 8) | j3buf[0];
      Serial.readBytes(buf3, len);
      int idx = 0;    // index in final buffer
      for(uint8_t i = 0; i < len; i++){
        if(i%2 == 0){ valBuf3[idx] = (buf3[i+1] << 8) | buf3[i]; idx++; }
      }
      done[3] = 1;
      //Serial.write(0x60);
    }
    if(cmd == 0x74 && gripperState){ // open gripper 
      openGripper();
      gripperState = 0;
    }  
    if(cmd == 0x75 && !gripperState){ // close gripper
      closeGripper();
      gripperState = 1;   
    } 
  }
  if(done[0] && done[1] && done[2] && done[3]){ doneFlag = true; }
  if(doneFlag && !finished) execute();
}
