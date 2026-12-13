#define IN1 18
#define IN2 17
#define IN3 16
#define IN4 15
#define SOL 14

void openGripper(){
  digitalWrite(SOL, HIGH);
  delay(3000);
  digitalWrite(SOL, LOW);
}

void closeGripper(){
  digitalWrite(IN1, HIGH);
  digitalWrite(IN3, HIGH);
  delay(3000);
  digitalWrite(IN1, LOW);
  digitalWrite(IN3, LOW);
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
}

void loop() {
  closeGripper();
  delay(1000);
  openGripper();
  delay(1000);
}
