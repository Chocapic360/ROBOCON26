#include <Wire.h>
#include <Servo.h>

#define SLAVE_ADDRESS 0x08

Servo servo0;
Servo servo1;

void receiveEvent(int howMany) {
  if (howMany < 2) {
    while (Wire.available()) {
      Wire.read();  // clear bad/incomplete data
    }
    return;
  }

  int servoId = Wire.read();
  int angle = Wire.read();

  angle = constrain(angle, 0, 180);

  if (servoId == 0) {
    servo0.write(angle);
    Serial.print("Servo 0 -> ");
    Serial.println(angle);
  } 
  else if (servoId == 1) {
    servo1.write(angle);
    Serial.print("Servo 1 -> ");
    Serial.println(angle);
  }

  while (Wire.available()) {
    Wire.read();  // clear extra bytes if any
  }
}

void setup() {
  Serial.begin(9600);

  servo0.attach(9);
  servo1.attach(10);

  servo0.write(90);
  servo1.write(90);

  Wire.begin(SLAVE_ADDRESS);
  Wire.onReceive(receiveEvent);

  Serial.println("Arduino ready");
}

void loop() {
}