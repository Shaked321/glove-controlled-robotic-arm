/*
  Arm controller firmware.

  Hardware:
    - PCA9685 servo driver
    - base stepper
    - single pitch servo

  PC -> ARM:
    - DIR: <base,pitch,roll,j1,j2,grip>
    - START, PARK, STOP

  ARM -> PC:
    - @CUR,pitch,roll,j1,j2,grip,base,state
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <string.h>

const uint8_t PCA_ADDR = 0x40;
const float SERVO_FREQ = 50.0f;
Adafruit_PWMServoDriver pwm(PCA_ADDR);

// Servo channels on the PCA9685.
const uint8_t CH_PITCH   = 0;
const uint8_t CH_ROLL    = 1;
const uint8_t CH_JOINT1  = 2;
const uint8_t CH_JOINT2  = 3;
const uint8_t CH_GRIPPER = 4;

const int STEP_PIN = 5;
const int DIR_PIN  = 6;
const int EN_PIN   = 8;

const bool DISABLE_STEPPER_WHEN_IDLE = true;
const unsigned long BASE_STEP_INTERVAL_US = 9000;

unsigned long lastStepUs = 0;

const unsigned long BAUD = 115200;
const unsigned long CMD_TIMEOUT_MS = 1000;

const uint16_t UPDATE_MS = 60;
const uint8_t  NUDGE_DEG = 3;

const uint16_t SPECIAL_TICK_MS = 45;
const uint16_t BOOT_ALL_OFF_MS = 800;

const uint16_t MIN_STATUS_INTERVAL_MS = 200;
const uint16_t STATUS_HEARTBEAT_MS = 1000;

const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;

// Pitch servo
const int PITCH_MIN = 30;
const int PITCH_NEUTRAL = 89;
const int PITCH_MAX = 155;

// Roll
const int ROLL_MIN = 25;
const int ROLL_NEUTRAL = 90;
const int ROLL_MAX = 90;

// Joint 1
const int JOINT1_MIN = 15;
const int JOINT1_NEUTRAL = 90;
const int JOINT1_MAX = 175;

// Joint 2
const int JOINT2_MIN = 15;
const int JOINT2_NEUTRAL = 90;
const int JOINT2_MAX = 170;

// Gripper
const int GRIP_MIN = 0;
const int GRIP_NEUTRAL = 90;
const int GRIP_MAX = 180;

// Poses
const int PITCH_START = 40;
const int ROLL_START = 40;
const int JOINT1_START = 175;
const int JOINT2_START = 170;
const int GRIP_START = 125;

const int PITCH_PARK = 95;
const int ROLL_PARK = 25;
const int JOINT1_PARK = 175;
const int JOINT2_PARK = 100;
const int GRIP_PARK = 145;

const uint8_t RUN_STEP_NEAR_PITCH = 1;
const uint8_t RUN_STEP_MID_PITCH = 1;
const uint8_t RUN_STEP_FAR_PITCH = 1;

const uint8_t RUN_STEP_NEAR_ROLL = 1;
const uint8_t RUN_STEP_MID_ROLL = 1;
const uint8_t RUN_STEP_FAR_ROLL = 1;

const uint8_t RUN_STEP_NEAR_J1 = 1;
const uint8_t RUN_STEP_MID_J1 = 2;
const uint8_t RUN_STEP_FAR_J1 = 3;

const uint8_t RUN_STEP_NEAR_J2 = 1;
const uint8_t RUN_STEP_MID_J2 = 2;
const uint8_t RUN_STEP_FAR_J2 = 3;

const uint8_t RUN_STEP_NEAR_GRIP = 2;
const uint8_t RUN_STEP_MID_GRIP = 3;
const uint8_t RUN_STEP_FAR_GRIP = 4;

const uint8_t SPECIAL_STEP_PITCH = 1;
const uint8_t SPECIAL_STEP_ROLL = 1;
const uint8_t SPECIAL_STEP_J1 = 2;
const uint8_t SPECIAL_STEP_J2 = 2;
const uint8_t SPECIAL_STEP_GRIP = 3;

enum ArmState : uint8_t {
  ST_BOOT = 0,
  ST_PARKING = 1,
  ST_PARKED = 2,
  ST_STARTING = 3,
  ST_RUNNING = 4,
  ST_STOPPED = 5,
  ST_TIMEOUT = 6
};

struct ServoS {
  int cur;
  int tgt;
  int mn;
  int mx;
  uint8_t ch;
};

ServoS pitchS, rollS, j1, j2, grip;

int baseCmd = 0;
int pitchCmd = 0;
int rollCmd = 0;
int j1Cmd = 0;
int j2Cmd = 0;
int gripCmd = 0;

ArmState armState = ST_BOOT;

unsigned long lastCmdMs = 0;
unsigned long lastTickMs = 0;
unsigned long lastStatusMs = 0;

int lastSent_pitch = -999;
int lastSent_roll = -999;
int lastSent_j1 = -999;
int lastSent_j2 = -999;
int lastSent_grip = -999;
int lastSent_base = -999;
uint8_t lastSent_state = 255;

bool movedThisTick = false;

int clampi(int v, int lo, int hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

int sign3(int v) {
  return (v > 0) ? 1 : ((v < 0) ? -1 : 0);
}

uint16_t usToTicks(int us) {
  float t = us * SERVO_FREQ * 4096.0f / 1000000.0f;
  if (t < 0) t = 0;
  if (t > 4095) t = 4095;
  return (uint16_t)(t + 0.5f);
}

int angleToUs(int a) {
  a = clampi(a, 0, 180);
  return map(a, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
}

void setServo(uint8_t ch, int ang) {
  pwm.setPWM(ch, 0, usToTicks(angleToUs(ang)));
}

void pcaAllOff() {
  for (int ch = 0; ch < 16; ch++) {
    pwm.setPWM(ch, 0, 0);
  }
}

void clearDirectionalCommands() {
  baseCmd = 0;
  pitchCmd = 0;
  rollCmd = 0;
  j1Cmd = 0;
  j2Cmd = 0;
  gripCmd = 0;
}

void holdCurrentPoseAsTargets() {
  pitchS.tgt = pitchS.cur;
  rollS.tgt = rollS.cur;
  j1.tgt = j1.cur;
  j2.tgt = j2.cur;
  grip.tgt = grip.cur;
}

bool runMotionEnabled() {
  return armState == ST_RUNNING;
}

bool runMotionPending() {
  return (baseCmd != 0) ||
         (pitchCmd != 0) ||
         (rollCmd != 0) ||
         (j1Cmd != 0) ||
         (j2Cmd != 0) ||
         (gripCmd != 0) ||
         (pitchS.cur != pitchS.tgt) ||
         (rollS.cur != rollS.tgt) ||
         (j1.cur != j1.tgt) ||
         (j2.cur != j2.tgt) ||
         (grip.cur != grip.tgt);
}

uint8_t getRunStepByError(int aerr, uint8_t nearStep, uint8_t midStep, uint8_t farStep) {
  if (aerr >= 12) return farStep;
  if (aerr >= 5) return midStep;
  return nearStep;
}

void stepTowardProfile(ServoS &s, uint8_t nearStep, uint8_t midStep, uint8_t farStep) {
  int before = s.cur;
  int err = s.tgt - s.cur;
  int aerr = abs(err);

  if (aerr == 0) return;

  int stepDeg = getRunStepByError(aerr, nearStep, midStep, farStep);

  if (err > 0) s.cur += stepDeg;
  else s.cur -= stepDeg;

  if ((before < s.tgt && s.cur > s.tgt) || (before > s.tgt && s.cur < s.tgt)) {
    s.cur = s.tgt;
  }

  s.cur = clampi(s.cur, s.mn, s.mx);
  setServo(s.ch, s.cur);

  if (s.cur != before) {
    movedThisTick = true;
  }
}

void stepTowardSpecial(ServoS &s, uint8_t stepDeg) {
  int before = s.cur;

  if (s.cur < s.tgt) s.cur += stepDeg;
  else if (s.cur > s.tgt) s.cur -= stepDeg;

  if ((before < s.tgt && s.cur > s.tgt) || (before > s.tgt && s.cur < s.tgt)) {
    s.cur = s.tgt;
  }

  s.cur = clampi(s.cur, s.mn, s.mx);
  setServo(s.ch, s.cur);

  if (s.cur != before) {
    movedThisTick = true;
  }
}

bool statusChanged() {
  return (pitchS.cur != lastSent_pitch) ||
         (rollS.cur != lastSent_roll) ||
         (j1.cur != lastSent_j1) ||
         (j2.cur != lastSent_j2) ||
         (grip.cur != lastSent_grip) ||
         (baseCmd != lastSent_base) ||
         ((uint8_t)armState != lastSent_state);
}

void sendStatusNow() {
  Serial.print("@CUR,");
  Serial.print(pitchS.cur); Serial.print(",");
  Serial.print(rollS.cur); Serial.print(",");
  Serial.print(j1.cur); Serial.print(",");
  Serial.print(j2.cur); Serial.print(",");
  Serial.print(grip.cur); Serial.print(",");
  Serial.print(baseCmd); Serial.print(",");
  Serial.println((uint8_t)armState);

  lastSent_pitch = pitchS.cur;
  lastSent_roll = rollS.cur;
  lastSent_j1 = j1.cur;
  lastSent_j2 = j2.cur;
  lastSent_grip = grip.cur;
  lastSent_base = baseCmd;
  lastSent_state = (uint8_t)armState;
  lastStatusMs = millis();
}

void maybeSendStatus() {
  unsigned long now = millis();

  if (statusChanged()) {
    if (now - lastStatusMs >= MIN_STATUS_INTERVAL_MS) {
      sendStatusNow();
    }
  } else if (now - lastStatusMs >= STATUS_HEARTBEAT_MS) {
    sendStatusNow();
  }
}

void setStartTargets() {
  pitchS.tgt = clampi(PITCH_START, PITCH_MIN, PITCH_MAX);
  rollS.tgt = clampi(ROLL_START, ROLL_MIN, ROLL_MAX);
  j1.tgt = clampi(JOINT1_START, JOINT1_MIN, JOINT1_MAX);
  j2.tgt = clampi(JOINT2_START, JOINT2_MIN, JOINT2_MAX);
  grip.tgt = clampi(GRIP_START, GRIP_MIN, GRIP_MAX);
}

void setParkTargets() {
  pitchS.tgt = clampi(PITCH_PARK, PITCH_MIN, PITCH_MAX);
  rollS.tgt = clampi(ROLL_PARK, ROLL_MIN, ROLL_MAX);
  j1.tgt = clampi(JOINT1_PARK, JOINT1_MIN, JOINT1_MAX);
  j2.tgt = clampi(JOINT2_PARK, JOINT2_MIN, JOINT2_MAX);
  grip.tgt = clampi(GRIP_PARK, GRIP_MIN, GRIP_MAX);
}

void handleSerial();

void moveOneServoToTarget(ServoS &s, uint8_t stepDeg) {
  while (s.cur != s.tgt) {
    handleSerial();
    if (armState == ST_STOPPED) return;

    movedThisTick = false;
    stepTowardSpecial(s, stepDeg);
    maybeSendStatus();

    unsigned long tickStartMs = millis();
    while (millis() - tickStartMs < SPECIAL_TICK_MS) {
      handleSerial();
      if (armState == ST_STOPPED) return;
      delay(1);
    }
  }
}

void doStop() {
  clearDirectionalCommands();
  holdCurrentPoseAsTargets();
  armState = ST_STOPPED;
}

void doStartSequence() {
  doStop();
  armState = ST_STARTING;
  setStartTargets();

  moveOneServoToTarget(pitchS, SPECIAL_STEP_PITCH);
  if (armState == ST_STOPPED) return;

  moveOneServoToTarget(rollS, SPECIAL_STEP_ROLL);
  if (armState == ST_STOPPED) return;

  moveOneServoToTarget(j1, SPECIAL_STEP_J1);
  if (armState == ST_STOPPED) return;

  moveOneServoToTarget(j2, SPECIAL_STEP_J2);
  if (armState == ST_STOPPED) return;

  moveOneServoToTarget(grip, SPECIAL_STEP_GRIP);
  if (armState == ST_STOPPED) return;

  armState = ST_RUNNING;
  lastCmdMs = millis();
}

void doParkSequence() {
  doStop();
  armState = ST_PARKING;
  setParkTargets();
  
  moveOneServoToTarget(grip, SPECIAL_STEP_GRIP);
  if (armState == ST_STOPPED) return;
  
  moveOneServoToTarget(j2, SPECIAL_STEP_J2);
  if (armState == ST_STOPPED) return;
  
  moveOneServoToTarget(pitchS, SPECIAL_STEP_PITCH);
  if (armState == ST_STOPPED) return;

  moveOneServoToTarget(rollS, SPECIAL_STEP_ROLL);
  if (armState == ST_STOPPED) return;

  moveOneServoToTarget(j1, SPECIAL_STEP_J1);
  if (armState == ST_STOPPED) return;

  armState = ST_PARKED;
  lastCmdMs = millis();
}

void applyNudgeTargets() {
  if (pitchCmd == 0) pitchS.tgt = pitchS.cur;
  else pitchS.tgt = clampi(pitchS.tgt + pitchCmd * (int)NUDGE_DEG, PITCH_MIN, PITCH_MAX);

  if (rollCmd == 0) rollS.tgt = rollS.cur;
  else rollS.tgt = clampi(rollS.tgt + rollCmd * (int)NUDGE_DEG, ROLL_MIN, ROLL_MAX);

  if (j1Cmd == 0) j1.tgt = j1.cur;
  else j1.tgt = clampi(j1.tgt + j1Cmd * (int)NUDGE_DEG, JOINT1_MIN, JOINT1_MAX);

  if (j2Cmd == 0) j2.tgt = j2.cur;
  else j2.tgt = clampi(j2.tgt + j2Cmd * (int)NUDGE_DEG, JOINT2_MIN, JOINT2_MAX);

  if (gripCmd == 0) grip.tgt = grip.cur;
  else grip.tgt = clampi(grip.tgt + gripCmd * (int)NUDGE_DEG, GRIP_MIN, GRIP_MAX);
}

char buf[64];
int idx = 0;
bool lineOverflow = false;

bool startsWith(const char* s, const char* prefix) {
  return strncmp(s, prefix, strlen(prefix)) == 0;
}

void parseCmd(const char* s) {
  if (startsWith(s, "<STOP>")) {
    doStop();
    lastCmdMs = millis();
    return;
  }

  if (startsWith(s, "<START>")) {
    lastCmdMs = millis();
    doStartSequence();
    return;
  }

  if (startsWith(s, "<PARK>")) {
    lastCmdMs = millis();
    doParkSequence();
    return;
  }

  int b, p, r, a1, a2, g;
  if (sscanf(s, "<%d,%d,%d,%d,%d,%d>", &b, &p, &r, &a1, &a2, &g) == 6) {
    if (armState == ST_TIMEOUT) {
      armState = ST_RUNNING;
    }

    if (armState != ST_RUNNING) {
      return;
    }

    baseCmd = sign3(b);
    pitchCmd = sign3(p);
    rollCmd = sign3(r);
    j1Cmd = sign3(a1);
    j2Cmd = sign3(a2);
    gripCmd = sign3(g);

    applyNudgeTargets();
    lastCmdMs = millis();
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (!lineOverflow && idx > 0) {
        buf[idx] = 0;
        parseCmd(buf);
      }
      idx = 0;
      lineOverflow = false;
    } else if (idx < (int)sizeof(buf) - 1) {
      buf[idx++] = c;
    } else {
      lineOverflow = true;
    }
  }
}

void handleStepper() {
  if (baseCmd == 0) {
    if (DISABLE_STEPPER_WHEN_IDLE) {
      digitalWrite(EN_PIN, HIGH);
    }
    return;
  }

  digitalWrite(EN_PIN, LOW);
  digitalWrite(DIR_PIN, (baseCmd > 0) ? HIGH : LOW);

  unsigned long now = micros();
  if (now - lastStepUs >= BASE_STEP_INTERVAL_US) {
    lastStepUs = now;
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(3);
    digitalWrite(STEP_PIN, LOW);
  }
}

void setup() {
  Wire.begin();

  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  delay(300);

  pcaAllOff();
  delay(BOOT_ALL_OFF_MS);

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN,  OUTPUT);
  pinMode(EN_PIN,   OUTPUT);
  digitalWrite(EN_PIN, DISABLE_STEPPER_WHEN_IDLE ? HIGH : LOW);

  Serial.begin(BAUD);
  delay(200);
  Serial.println("ARM READY (STEPPER BASE / SINGLE PITCH)");

  pitchS = { PITCH_PARK, PITCH_PARK, PITCH_MIN, PITCH_MAX, CH_PITCH };
  rollS = { ROLL_PARK, ROLL_PARK, ROLL_MIN, ROLL_MAX, CH_ROLL };
  j1 = { JOINT1_PARK, JOINT1_PARK, JOINT1_MIN, JOINT1_MAX, CH_JOINT1 };
  j2 = { JOINT2_PARK, JOINT2_PARK, JOINT2_MIN, JOINT2_MAX, CH_JOINT2 };
  grip = { GRIP_PARK, GRIP_PARK, GRIP_MIN, GRIP_MAX, CH_GRIPPER };

  setServo(CH_PITCH, pitchS.cur);
  setServo(CH_ROLL, rollS.cur);
  setServo(CH_JOINT1, j1.cur);
  setServo(CH_JOINT2, j2.cur);
  setServo(CH_GRIPPER, grip.cur);

  armState = ST_PARKED;

  lastCmdMs = millis();
  lastTickMs = millis();
  lastStatusMs = millis();
}

void loop() {
  handleSerial();

  if (millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    if (armState == ST_RUNNING && runMotionPending()) {
      clearDirectionalCommands();
      holdCurrentPoseAsTargets();
      armState = ST_TIMEOUT;
    }
  }

  handleStepper();

  if (runMotionEnabled() && millis() - lastTickMs >= UPDATE_MS) {
    lastTickMs = millis();
    movedThisTick = false;

    stepTowardProfile(pitchS, RUN_STEP_NEAR_PITCH, RUN_STEP_MID_PITCH, RUN_STEP_FAR_PITCH);
    stepTowardProfile(rollS, RUN_STEP_NEAR_ROLL, RUN_STEP_MID_ROLL, RUN_STEP_FAR_ROLL);
    stepTowardProfile(j1, RUN_STEP_NEAR_J1, RUN_STEP_MID_J1, RUN_STEP_FAR_J1);
    stepTowardProfile(j2, RUN_STEP_NEAR_J2, RUN_STEP_MID_J2, RUN_STEP_FAR_J2);
    stepTowardProfile(grip, RUN_STEP_NEAR_GRIP, RUN_STEP_MID_GRIP, RUN_STEP_FAR_GRIP);
  }

  maybeSendStatus();
}
