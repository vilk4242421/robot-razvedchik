#include "MeMegaPi.h"

#define MOTORS_STEPPER 1
#define MOTORS_DC      2
#define MOTOR_TYPE     MOTORS_DC

#define LEFT_STEPPER_SLOT   SLOT_1
#define RIGHT_STEPPER_SLOT  SLOT_2
#define MICROSTEP           8

#define MAX_STEPS_PER_SEC   1600
#define STEPPER_ACCEL       4000
#define STEPPER_IDLE_OFF_MS 3000

#define LEFT_DC_PORT   PORT1B
#define RIGHT_DC_PORT  PORT2B

#define SERIAL_BAUD    115200
#define WATCHDOG_MS    600

int targetLeft = 0, targetRight = 0;
unsigned long lastCommandMs = 0;

#if MOTOR_TYPE == MOTORS_STEPPER
MeStepperOnBoard stepLeft(LEFT_STEPPER_SLOT);
MeStepperOnBoard stepRight(RIGHT_STEPPER_SLOT);
float curLeft = 0, curRight = 0;
unsigned long lastRampUs = 0;
unsigned long lastMoveMs = 0;
bool outputsOn = false;
#else
MeMegaPiDCMotor dcLeft(LEFT_DC_PORT);
MeMegaPiDCMotor dcRight(RIGHT_DC_PORT);
#endif

void applyTargets() {
#if MOTOR_TYPE == MOTORS_DC
  dcLeft.run(targetLeft);
  dcRight.run(targetRight);
#endif

}

void setTargets(int l, int r) {
  targetLeft = constrain(l, -255, 255);
  targetRight = constrain(r, -255, 255);
  applyTargets();
}

#if MOTOR_TYPE == MOTORS_STEPPER
float approach(float cur, float target, float maxDelta) {
  if (cur < target) return min(cur + maxDelta, target);
  if (cur > target) return max(cur - maxDelta, target);
  return cur;
}

void updateSteppers() {

  stepLeft.runSpeed();
  stepRight.runSpeed();

  unsigned long nowUs = micros();
  if (nowUs - lastRampUs < 5000) return;
  float dt = (nowUs - lastRampUs) / 1e6;
  lastRampUs = nowUs;

  float tl = (float)targetLeft  * MAX_STEPS_PER_SEC / 255.0;
  float tr = (float)targetRight * MAX_STEPS_PER_SEC / 255.0;
  float d = STEPPER_ACCEL * dt;
  curLeft = approach(curLeft, tl, d);
  curRight = approach(curRight, tr, d);
  stepLeft.setSpeed(curLeft);
  stepRight.setSpeed(curRight);

  bool moving = (curLeft != 0 || curRight != 0 || targetLeft != 0 || targetRight != 0);
  if (moving) {
    lastMoveMs = millis();
    if (!outputsOn) { stepLeft.enableOutputs(); stepRight.enableOutputs(); outputsOn = true; }
  } else if (outputsOn && millis() - lastMoveMs > STEPPER_IDLE_OFF_MS) {
    stepLeft.disableOutputs(); stepRight.disableOutputs(); outputsOn = false;
  }
}
#endif

char buf[32];
uint8_t bufLen = 0;

void handleLine(char *line) {
  lastCommandMs = millis();
  if (line[0] == 'M') {
    int l = 0, r = 0;
    if (sscanf(line + 1, "%d %d", &l, &r) == 2) setTargets(l, r);
  } else if (line[0] == 'S') {
    setTargets(0, 0);
  } else if (line[0] == '?') {
    Serial.print("OK "); Serial.print(targetLeft); Serial.print(' '); Serial.println(targetRight);
  }
}

void readSerial() {

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufLen) { buf[bufLen] = 0; handleLine(buf); bufLen = 0; }
    } else if (bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = c;
    } else {
      bufLen = 0;
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);

#if MOTOR_TYPE == MOTORS_STEPPER
  stepLeft.setMicroStep(MICROSTEP);
  stepRight.setMicroStep(MICROSTEP);
  stepLeft.setMaxSpeed(MAX_STEPS_PER_SEC);
  stepRight.setMaxSpeed(MAX_STEPS_PER_SEC);
  stepLeft.setSpeed(0);
  stepRight.setSpeed(0);
  stepLeft.disableOutputs();
  stepRight.disableOutputs();
#endif

  setTargets(0, 0);
  Serial.println("READY");
}

void loop() {
  readSerial();

  if ((targetLeft != 0 || targetRight != 0) && millis() - lastCommandMs > WATCHDOG_MS) {
    setTargets(0, 0);
  }

#if MOTOR_TYPE == MOTORS_STEPPER
  updateSteppers();
#endif
}
