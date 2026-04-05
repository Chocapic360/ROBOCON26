#include <Wire.h>
#include <Servo.h>
#include <avr/interrupt.h>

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

// ultrasonic pins
#define TRIG_PIN   12
#define ECHO0_PIN  13   // original sensor
#define ECHO1_PIN   3   // extra sensor
#define ECHO2_PIN  A1   // extra sensor

volatile uint32_t echoRiseMicros[3]  = {0, 0, 0};
volatile uint32_t echoPulseMicros[3] = {0, 0, 0};
volatile bool echoSeenHigh[3]        = {false, false, false};
volatile bool echoDone[3]            = {false, false, false};

uint16_t cachedDistanceCM[3] = {999, 999, 999};

unsigned long lastUltrasonicRead = 0;

// for pin-change interrupt tracking
volatile uint8_t lastPortBState = 0; // D8..D13
volatile uint8_t lastPortCState = 0; // A0..A5

// ---------- Interrupt helpers ----------
void handleEchoChange(uint8_t sensorIndex, bool pinStateHigh) {
    uint32_t now = micros();

    if (pinStateHigh) {
        echoRiseMicros[sensorIndex] = now;
        echoSeenHigh[sensorIndex] = true;
    } else {
        if (echoSeenHigh[sensorIndex] && !echoDone[sensorIndex]) {
            echoPulseMicros[sensorIndex] = now - echoRiseMicros[sensorIndex];
            echoDone[sensorIndex] = true;
        }
    }
}

// D3 uses external interrupt
void echo1ISR() {
    handleEchoChange(1, digitalRead(ECHO1_PIN));
}

// D13 = PB5 = PCINT5
ISR(PCINT0_vect) {
    uint8_t current = PINB;
    bool prevState = lastPortBState & _BV(PB5);
    bool currState = current & _BV(PB5);

    if (prevState != currState) {
        handleEchoChange(0, currState);
    }

    lastPortBState = current;
}

// A1 = PC1 = PCINT9
ISR(PCINT1_vect) {
    uint8_t current = PINC;
    bool prevState = lastPortCState & _BV(PC1);
    bool currState = current & _BV(PC1);

    if (prevState != currState) {
        handleEchoChange(2, currState);
    }

    lastPortCState = current;
}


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
    pinMode(TRIG_PIN, OUTPUT);
    digitalWrite(TRIG_PIN, LOW);

    pinMode(ECHO0_PIN, INPUT);
    pinMode(ECHO1_PIN, INPUT);
    pinMode(ECHO2_PIN, INPUT);

    //servo setup
    ultrasonicServo.attach(ULTRASONIC_SERVO_PIN);
    ultrasonicServo.write(ultrasonicServoAngle);

    // serial setup for debugging
    Serial.begin(9600);

    // External interrupt for D3
    attachInterrupt(digitalPinToInterrupt(ECHO1_PIN), echo1ISR, CHANGE);

    // Pin-change interrupts for D13 and A1
    lastPortBState = PINB;
    lastPortCState = PINC;

    PCICR |= _BV(PCIE0);   // enable PCINT for port B
    PCMSK0 |= _BV(PCINT5); // D13

    PCICR |= _BV(PCIE1);   // enable PCINT for port C
    PCMSK1 |= _BV(PCINT9); // A1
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
uint16_t pulseToCM(uint32_t duration) {
    if (duration == 0) return 999;
    return (uint16_t)(duration / 58UL);
}

void triggerAndReadAllUltrasonics() {
    noInterrupts();
    for (uint8_t i = 0; i < 3; i++) {
        echoRiseMicros[i] = 0;
        echoPulseMicros[i] = 0;
        echoSeenHigh[i] = false;
        echoDone[i] = false;
    }
    interrupts();

    // shared trigger pulse
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    // wait up to 30 ms for echoes
    unsigned long startWait = micros();
    while ((micros() - startWait) < 30000UL) {
        if (echoDone[0] && echoDone[1] && echoDone[2]) {
            break;
        }
    }

    noInterrupts();
    uint32_t d0 = echoPulseMicros[0];
    uint32_t d1 = echoPulseMicros[1];
    uint32_t d2 = echoPulseMicros[2];
    interrupts();

    cachedDistanceCM[0] = pulseToCM(d0);
    cachedDistanceCM[1] = pulseToCM(d1);
    cachedDistanceCM[2] = pulseToCM(d2);
}

void updateUltrasonic() {
    triggerAndReadAllUltrasonics();
}

void prepareUltrasonicResponse() {
    // 6 bytes total: [S0_H, S0_L, S1_H, S1_L, S2_H, S2_L]
    responseBuffer[0] = highByte(cachedDistanceCM[0]);
    responseBuffer[1] = lowByte(cachedDistanceCM[0]);

    responseBuffer[2] = highByte(cachedDistanceCM[1]);
    responseBuffer[3] = lowByte(cachedDistanceCM[1]);

    responseBuffer[4] = highByte(cachedDistanceCM[2]);
    responseBuffer[5] = lowByte(cachedDistanceCM[2]);

    responseLength = 6;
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