#include <Wire.h>

#define SLAVE_ADDRESS 0x08

void setup() {
  Wire.begin(SLAVE_ADDRESS);
  Wire.onReceive(receiveEvent);
  Serial.begin(9600);

  Serial.println("Arduino ready");
}

void loop() {
  delay(100);
}

void receiveEvent(int bytes) {
  Serial.print("Received: ");

  while (Wire.available()) {
    char c = Wire.read();
    Serial.print(c);
  }

  Serial.println();
}
