#include <avr/interrupt.h>
#include <string.h>
#include <stdlib.h>

// ================================
// BLE / Serial
// ================================
#define BLE_BAUD 9600

// ================================
// Motor pins
// ================================
#define ML_Ctrl 4
#define ML_PWM  5
#define MR_Ctrl 2
#define MR_PWM  6

// ================================
// Ultrasonic pins
// Shared trigger, 3 echoes
// left = D13, center = D3, right = A1
// ================================
#define TRIG_PIN   12
#define ECHO0_PIN  13
#define ECHO1_PIN   3
#define ECHO2_PIN  A1

// ================================
// Command buffer
// ================================
static const uint8_t CMD_BUF_SIZE = 64;
char cmdBuf[CMD_BUF_SIZE];
uint8_t cmdLen = 0;

// ================================
// Motion safety
// ================================
unsigned long lastDriveCommandMs = 0;
unsigned long bootMs = 0;
const unsigned long DRIVE_WATCHDOG_MS = 300;
const unsigned long STARTUP_IGNORE_MS = 2000;

// ================================
// Ultrasonic timing / cache
// ================================
volatile uint32_t echoRiseMicros[3]  = {0, 0, 0};
volatile uint32_t echoPulseMicros[3] = {0, 0, 0};
volatile bool echoSeenHigh[3]        = {false, false, false};
volatile bool echoDone[3]            = {false, false, false};

uint16_t cachedDistanceCM[3] = {999, 999, 999};
unsigned long lastUltrasonicRead = 0;
unsigned long ultrasonicPeriodMs = 60;

volatile uint8_t lastPortBState = 0;
volatile uint8_t lastPortCState = 0;

// ================================
// Maze solver tuning
// ================================
uint16_t frontBlockCm  = 14;
uint16_t sideOpenCm    = 18;
int mazeFwdSpeed       = 145;
int mazeTurnSpeed      = 145;
uint16_t turn90Ms      = 270;
uint16_t turnSettleMs  = 60;
uint16_t stepMs        = 60;
uint16_t startDelayMs  = 400;

// ================================
// Maze state
// ================================
enum Heading { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 };
Heading preferredHeading = EAST;
Heading currentHeading   = EAST;

bool mazeRunning = false;
bool mazeStopRequested = false;
bool followWallMode = false;
int16_t pledgeTurnSum = 0; // right = -90, left = +90

// ================================
// Helpers
// ================================
bool movementAllowed() {
  return millis() - bootMs >= STARTUP_IGNORE_MS;
}

void sendOk() {
  Serial.print("OK\n");
}

void sendErr(const char* reason) {
  Serial.print("ERR ");
  Serial.print(reason);
  Serial.print('\n');
}

void sendPong() {
  Serial.print("PONG\n");
}

void sendStatus(const char* msg) {
  Serial.print("STATUS ");
  Serial.print(msg);
  Serial.print('\n');
}

Heading parseHeading(int value) {
  value %= 4;
  if (value < 0) value += 4;
  return (Heading)value;
}

bool frontBlockedNow() {
  return cachedDistanceCM[1] <= frontBlockCm;
}

bool leftOpenNow() {
  return cachedDistanceCM[0] >= sideOpenCm;
}

bool rightOpenNow() {
  return cachedDistanceCM[2] >= sideOpenCm;
}

void headingLeft() {
  currentHeading = (Heading)((currentHeading + 3) % 4);
}

void headingRight() {
  currentHeading = (Heading)((currentHeading + 1) % 4);
}

bool canLeaveWallFollow() {
  return (currentHeading == preferredHeading) && (pledgeTurnSum == 0) && !frontBlockedNow();
}

// ================================
// Motor control
// ================================
void stopMotors() {
  analogWrite(ML_PWM, 0);
  analogWrite(MR_PWM, 0);
}

void setMotor(bool isLeft, int speed) {
  int ctrlPin = isLeft ? ML_Ctrl : MR_Ctrl;
  int pwmPin  = isLeft ? ML_PWM  : MR_PWM;

  speed = constrain(speed, -255, 255);

  if (speed >= 0) {
    digitalWrite(ctrlPin, HIGH);
    analogWrite(pwmPin, speed);
  } else {
    digitalWrite(ctrlPin, LOW);
    analogWrite(pwmPin, -speed);
  }
}

void setMotors(int leftSpeed, int rightSpeed) {
  if (!movementAllowed()) {
    stopMotors();
    return;
  }

  setMotor(true, leftSpeed);
  setMotor(false, rightSpeed);
}

// ================================
// Ultrasonic interrupt helpers
// ================================
void handleEchoChange(uint8_t sensorIndex, bool pinStateHigh) {
  uint32_t now = micros();

  if (pinStateHigh) {
    echoRiseMicros[sensorIndex] = now;
    echoSeenHigh[sensorIndex] = true;
  } else if (echoSeenHigh[sensorIndex] && !echoDone[sensorIndex]) {
    echoPulseMicros[sensorIndex] = now - echoRiseMicros[sensorIndex];
    echoDone[sensorIndex] = true;
  }
}

void echo1ISR() {
  handleEchoChange(1, digitalRead(ECHO1_PIN));
}

ISR(PCINT0_vect) {
  uint8_t current = PINB;
  bool prevState = lastPortBState & _BV(PB5);
  bool currState = current & _BV(PB5);
  if (prevState != currState) {
    handleEchoChange(0, currState);
  }
  lastPortBState = current;
}

ISR(PCINT1_vect) {
  uint8_t current = PINC;
  bool prevState = lastPortCState & _BV(PC1);
  bool currState = current & _BV(PC1);
  if (prevState != currState) {
    handleEchoChange(2, currState);
  }
  lastPortCState = current;
}

uint16_t pulseToCM(uint32_t duration) {
  if (duration == 0) return 999;
  uint16_t cm = (uint16_t)(duration / 58UL);
  if (cm == 0 || cm > 999) return 999;
  return cm;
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

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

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

void updateUltrasonicIfNeeded() {
  if (millis() - lastUltrasonicRead >= ultrasonicPeriodMs) {
    lastUltrasonicRead = millis();
    triggerAndReadAllUltrasonics();
  }
}

void sendUltrasonic() {
  Serial.print("ULTRASONIC ");
  Serial.print(cachedDistanceCM[0]);
  Serial.print(' ');
  Serial.print(cachedDistanceCM[1]);
  Serial.print(' ');
  Serial.print(cachedDistanceCM[2]);
  Serial.print('\n');
}

// ================================
// Maze runtime helpers
// ================================
void mazeStopNow() {
  mazeRunning = false;
  mazeStopRequested = false;
  followWallMode = false;
  pledgeTurnSum = 0;
  stopMotors();
}

bool checkMazeStopCommand() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r') continue;

    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      if (cmdLen > 0) {
        if (strcmp(cmdBuf, "STOP") == 0 || strcmp(cmdBuf, "STOP_MAZE") == 0) {
          cmdLen = 0;
          mazeStopRequested = true;
          return true;
        }
      }
      cmdLen = 0;
      continue;
    }

    if ((unsigned char)c < 32 || (unsigned char)c > 126) {
      continue;
    }

    if (cmdLen < (CMD_BUF_SIZE - 1)) {
      cmdBuf[cmdLen++] = c;
    } else {
      cmdLen = 0;
    }
  }

  return mazeStopRequested;
}

bool runMotorsFor(int left, int right, uint16_t ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    if (checkMazeStopCommand()) {
      mazeStopNow();
      return false;
    }
    updateUltrasonicIfNeeded();
    setMotors(left, right);
    delay(5);
  }
  stopMotors();
  return true;
}

bool stepForward() {
  return runMotorsFor(mazeFwdSpeed, mazeFwdSpeed, stepMs);
}

bool turnLeft90() {
  if (!runMotorsFor(-mazeTurnSpeed, mazeTurnSpeed, turn90Ms)) return false;
  headingLeft();
  delay(turnSettleMs);
  updateUltrasonicIfNeeded();
  return true;
}

bool turnRight90() {
  if (!runMotorsFor(mazeTurnSpeed, -mazeTurnSpeed, turn90Ms)) return false;
  headingRight();
  delay(turnSettleMs);
  updateUltrasonicIfNeeded();
  return true;
}

void runMazeSolver() {
  mazeRunning = true;
  mazeStopRequested = false;
  followWallMode = false;
  pledgeTurnSum = 0;

  stopMotors();
  delay(startDelayMs);
  triggerAndReadAllUltrasonics();
  lastUltrasonicRead = millis();
  sendStatus("maze_started");

  while (mazeRunning) {
    if (checkMazeStopCommand()) {
      mazeStopNow();
      sendStatus("maze_stopped");
      return;
    }

    updateUltrasonicIfNeeded();

    bool frontBlocked = frontBlockedNow();
    bool rightOpen = rightOpenNow();

    if (!followWallMode) {
      if (!frontBlocked) {
        if (!stepForward()) return;
      } else {
        followWallMode = true;
        if (rightOpen) {
          if (!turnRight90()) return;
          pledgeTurnSum -= 90;
          if (!stepForward()) return;
        } else {
          if (!turnLeft90()) return;
          pledgeTurnSum += 90;
          if (!stepForward()) return;
        }
      }
    } else {
      updateUltrasonicIfNeeded();
      frontBlocked = frontBlockedNow();
      rightOpen = rightOpenNow();

      if (canLeaveWallFollow()) {
        followWallMode = false;
        continue;
      }

      if (rightOpen) {
        if (!turnRight90()) return;
        pledgeTurnSum -= 90;
        if (!stepForward()) return;
      } else if (!frontBlocked) {
        if (!stepForward()) return;
      } else {
        if (!turnLeft90()) return;
        pledgeTurnSum += 90;
      }
    }
  }

  mazeStopNow();
  sendStatus("maze_done");
}

// ================================
// Command processing
// ================================
void processCommand(char* line) {
  if (strcmp(line, "PING") == 0) {
    sendPong();
    return;
  }

  if (strcmp(line, "STOP") == 0) {
    stopMotors();
    lastDriveCommandMs = 0;
    mazeStopRequested = true;
    mazeRunning = false;
    sendOk();
    return;
  }

  if (strcmp(line, "READ_ULTRASONIC") == 0) {
    sendUltrasonic();
    return;
  }

  if (strcmp(line, "START_MAZE") == 0) {
    sendOk();
    runMazeSolver();
    return;
  }

  if (strcmp(line, "STOP_MAZE") == 0) {
    mazeStopRequested = true;
    mazeStopNow();
    sendOk();
    return;
  }

  if (strncmp(line, "SET_MAZE ", 9) == 0) {
    int frontVal = 0;
    int sideVal = 0;
    int fwdVal = 0;
    int turnVal = 0;
    int turnMsVal = 0;
    int headingVal = 0;

    int parsed = sscanf(line, "SET_MAZE %d %d %d %d %d %d",
                        &frontVal, &sideVal, &fwdVal, &turnVal, &turnMsVal, &headingVal);

    if (parsed >= 5) {
      frontBlockCm = constrain(frontVal, 5, 100);
      sideOpenCm = constrain(sideVal, 5, 200);
      mazeFwdSpeed = constrain(fwdVal, 60, 255);
      mazeTurnSpeed = constrain(turnVal, 60, 255);
      turn90Ms = constrain(turnMsVal, 100, 1000);
      if (parsed >= 6) {
        preferredHeading = parseHeading(headingVal);
        currentHeading = preferredHeading;
      }
      sendOk();
      return;
    }

    sendErr("bad_set_maze_args");
    return;
  }

  if (strncmp(line, "DRIVE ", 6) == 0) {
    int left = 0;
    int right = 0;
    if (sscanf(line, "DRIVE %d %d", &left, &right) == 2) {
      left = constrain(left, -255, 255);
      right = constrain(right, -255, 255);
      mazeRunning = false;
      mazeStopRequested = false;
      setMotors(left, right);
      lastDriveCommandMs = millis();
      sendOk();
      return;
    }
    sendErr("bad_drive_args");
    return;
  }

  sendErr("unknown_command");
}

// ================================
// Serial command reader
// ================================
void readBleCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r') continue;

    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      if (cmdLen > 0) {
        processCommand(cmdBuf);
      }
      cmdLen = 0;
      continue;
    }

    if ((unsigned char)c < 32 || (unsigned char)c > 126) {
      continue;
    }

    if (cmdLen < (CMD_BUF_SIZE - 1)) {
      cmdBuf[cmdLen++] = c;
    } else {
      cmdLen = 0;
      sendErr("command_too_long");
    }
  }
}

void setup() {
  pinMode(ML_Ctrl, OUTPUT);
  pinMode(ML_PWM, OUTPUT);
  pinMode(MR_Ctrl, OUTPUT);
  pinMode(MR_PWM, OUTPUT);
  stopMotors();

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO0_PIN, INPUT);
  pinMode(ECHO1_PIN, INPUT);
  pinMode(ECHO2_PIN, INPUT);

  Serial.begin(BLE_BAUD);

  attachInterrupt(digitalPinToInterrupt(ECHO1_PIN), echo1ISR, CHANGE);
  lastPortBState = PINB;
  lastPortCState = PINC;
  PCICR |= _BV(PCIE0);
  PCMSK0 |= _BV(PCINT5);
  PCICR |= _BV(PCIE1);
  PCMSK1 |= _BV(PCINT9);

  bootMs = millis();
  lastDriveCommandMs = 0;
  triggerAndReadAllUltrasonics();
  lastUltrasonicRead = millis();
}

void loop() {
  if (!mazeRunning) {
    readBleCommands();
  }

  updateUltrasonicIfNeeded();

  if (!mazeRunning && lastDriveCommandMs != 0 && (millis() - lastDriveCommandMs) > DRIVE_WATCHDOG_MS) {
    stopMotors();
    lastDriveCommandMs = 0;
  }
}
