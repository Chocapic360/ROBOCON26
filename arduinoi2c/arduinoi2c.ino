#include <Wire.h>
#include <Servo.h>

#define I2C_ADDR 0x08

Servo servo0;
Servo servo1;

volatile uint8_t lastCommand = 0;

// motor pins
#define ML_Ctrl 4     //define the direction control pin of B motor
#define ML_PWM 5   //define the PWM control pin of B motor
#define MR_Ctrl 2    //define the direction control pin of A motor
#define MR_PWM 6   //define the PWM control pin of A motor


// response buffer
uint8_t responseBuffer[16];
uint8_t responseLength = 0;

// servo pins
#define ULTRASONIC_SERVO_PIN 9

Servo ultrasonicServo;
uint8_t ultrasonicServoAngle = 90;

// ultrasonic sensor pins
int trigPin = 12; // Trigger 
int echoPin = 13; // Echo
volatile uint16_t cachedDistanceCM = 0;
unsigned long lastUltrasonicRead = 0;

void setup() {
    // i2c setup
    Wire.begin(I2C_ADDR);
    Wire.onReceive(receiveEvent);
    Wire.onRequest(requestEvent);

    // motor pins
    pinMode(ML_Ctrl, OUTPUT);
    pinMode(ML_PWM, OUTPUT);
    pinMode(MR_Ctrl, OUTPUT);
    pinMode(MR_PWM, OUTPUT);

    // ultrasonic pins
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);

    //servo setup
    ultrasonicServo.attach(ULTRASONIC_SERVO_PIN);
    ultrasonicServo.write(ultrasonicServoAngle);

    // serial setup for debugging
    Serial.begin(9600);
}

void receiveEvent(int numBytes) {
  if (numBytes < 1) return;

  uint8_t cmd = Wire.read();

  switch (cmd) {
      case 0x01: { // servo command
          if (Wire.available() >= 2) {
              uint8_t servoId = Wire.read();
              uint8_t angle = Wire.read();

              if (servoId == 0) {
                  angle = constrain(angle, 0, 180);
                  ultrasonicServoAngle = angle;
                  ultrasonicServo.write(angle);

                  Serial.print("Ultrasonic servo angle: ");
                  Serial.println(angle);
              }
          }
          break;
      }

      case 0x02: { // motor command
          if (Wire.available() >= 4) {
              uint8_t ldir = Wire.read();
              uint8_t lspeed = Wire.read();
              uint8_t rdir = Wire.read();
              uint8_t rspeed = Wire.read();

              setMotors(ldir, lspeed, rdir, rspeed);
          }
          break;
        }
      case 0x03: { // ultrasonic
          prepareUltrasonicResponse();
          break;
      }

      case 0x06: { // stop
          stopMotors();
          break;
      }
    }
}

// Motor helper functions
void stopMotors() {
    analogWrite(ML_PWM, 0);
    analogWrite(MR_PWM, 0);
}

void setMotors(uint8_t ldir, uint8_t lspeed, uint8_t rdir, uint8_t rspeed) {
    setMotor(true, ldir, lspeed);   // left motor
    setMotor(false, rdir, rspeed);  // right motor
}

void setMotor(bool isLeft, uint8_t dir, uint8_t speed) {
    int ctrlPin, pwmPin;

    if (isLeft) {
        ctrlPin = ML_Ctrl;
        pwmPin = ML_PWM;
    } else {
        ctrlPin = MR_Ctrl;
        pwmPin = MR_PWM;
    }

    digitalWrite(ctrlPin, dir ? HIGH : LOW);
    analogWrite(pwmPin, speed);
}

// Ultrasonic helper functions
uint16_t readUltrasonicCM() {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);

    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    unsigned long duration = pulseIn(echoPin, HIGH, 30000); // timeout ~30 ms

    if (duration == 0) {
        return 999;  // no echo / out of range
    }

    uint16_t cm = (duration / 2) / 29.1;
    return cm;
}
void updateUltrasonic() {
    cachedDistanceCM = readUltrasonicCM();
}
void prepareUltrasonicResponse() {
    responseBuffer[0] = highByte(cachedDistanceCM);
    responseBuffer[1] = lowByte(cachedDistanceCM);
    responseLength = 2;
}

void requestEvent() {
  Wire.write(responseBuffer, responseLength);
}

void loop() {
  if (millis() - lastUltrasonicRead >= 50) {   // 20 Hz
    lastUltrasonicRead = millis();
    updateUltrasonic();
  }
}