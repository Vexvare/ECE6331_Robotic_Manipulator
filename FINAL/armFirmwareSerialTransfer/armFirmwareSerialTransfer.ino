#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <SerialTransfer.h>

Adafruit_PWMServoDriver pwm(0x40);
SerialTransfer ser;

// j0...j3
uint8_t chan[] = {3, 4, 5, 6};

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
  _moveLinear(1550, 1450, 1110, 930);
  pos[0] = 1550;
  pos[1] = 1450;
  pos[2] = 1110;
  pos[3] = 930;
}

void setup() {
  Serial.begin(9600);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(300);
}

uint8_t buf0[80];      // allocate byte buffers of len size with some headroom
uint8_t buf1[80];       
uint8_t buf2[80];       
uint8_t buf3[80];      
uint16_t valBuf0[40];  // allcoate uint16 buffers of half byte buffer size
uint16_t valBuf1[40];  
uint16_t valBuf2[40];  
uint16_t valBuf3[40];  

uint8_t buffer[512];
uint16_t bufPtr = 0;
bool complete = true;

void loop() {
  // Command format in bytes: start -> little endian data -> end
  // 0x7E (start) <j0L> <j0H> <j1L> <j1H> <j2L> <j2H> <j3L> <j3H> (end)
  _init();
  delay(1500);
  uint8_t cmd = 0;
  uint8_t len = 0;
  uint8_t buf[16];
  if(Serial.available()){
    Serial.readBytes(&cmd, 1); // @idx 0
    if(cmd == 0x7E){
      Serial.readBytes(&len, 1);  // stores data length
      Serial.readBytes()
      uint16_t j0 = 0;
      uint16_t j1 = 0;
      uint16_t j2 = 0;
      uint16_t j3 = 0;
      //Serial.readBytes(buf, 8);   // 8 bytes of final values
      for(int i = 0; i < 8; i++){
        buf[i] = buffer[i+2];
      }
      j0 = (buf[1] << 8) | buf[0];
      j1 = (buf[3] << 8) | buf[2];
      j2 = (buf[5] << 8) | buf[4];
      j3 = (buf[7] << 8) | buf[6];
      //Serial.readBytes(buf0, len/4);
      for(int i = 0; i < len/4; i++){
        buf0[i] = buffer[i + 10];
      }
      for(int i = 0; i < len/4; i++){
        buf1[i] = buffer[i + 10 + (len/4)];
      }
      for(int i = 0; i < len/4; i++){
        buf2[i] = buffer[i + 10 + 2*(len/4)];
      }
      for(int i = 0; i < len/4; i++){
        buf3[i] = buffer[i + 10 + 3*(len/4)];
      }
      //Serial.readBytes(buf1, len/4);
      //Serial.readBytes(buf2, len/4);
      //Serial.readBytes(buf3, len/4);
      int idx = 0;    // index in final buffer
      for(int i = 0; i < len/4; i++){
        if(i%2 == 0){
          valBuf0[idx] = (buf0[i+1] << 8) | buf0[i];
          valBuf1[idx] = (buf1[i+1] << 8) | buf1[i];
          valBuf2[idx] = (buf2[i+1] << 8) | buf2[i];
          valBuf3[idx] = (buf3[i+1] << 8) | buf3[i];
          idx++;
        }
      }
      Serial.println("J0");
      for(int i = 0; i < len/4; i++){
        Serial.print(valBuf0[i]);
        Serial.print(" ");
      }
      Serial.println("J1");
      for(int i = 0; i < len/4; i++){
        Serial.print(valBuf1[i]);
        Serial.print(" ");
      }
      Serial.println("J2");
      for(int i = 0; i < len/4; i++){
        Serial.print(valBuf2[i]);
        Serial.print(" ");
      }
      Serial.println("J3");
      for(int i = 0; i < len/4; i++){
        Serial.print(valBuf3[i]);
        Serial.print(" ");
      }
      Serial.println();
    }
  }

}
