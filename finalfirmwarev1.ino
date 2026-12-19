#include <Arduino.h>

// =====================================================
//          GLYPH-C6 - 7 SERVO ROBOTIC CONTROLLER
// =====================================================

// ---------------- GPIO PIN MAPPING ------------------

// Z AXIS
#define Z_FRONT  1
#define Z_BACK   1

// Y AXIS
#define Y_UP     3
#define Y_DOWN   6

// X AXIS
#define X_AXIS   18

// GRIPPER
#define GRIPPER_MAIN  7
#define GRIPPER_ADJ   14

// PUSH BUTTON
#define BUTTON_PIN    23


// ---------------- SERVO PWM SETTINGS ----------------

#define PWM_FREQ  50
#define PWM_RES   14

#define MIN_US    500
#define MAX_US    2400

#define STEP_SIZE       2
#define STEP_DELAY      50
#define AXIS_PAUSE      1000
#define GRIPPER_PAUSE   1000

#define CENTER_ANGLE    90
#define LOW_ANGLE       60
#define HIGH_ANGLE      120


// ---------------- BUTTON SETTINGS -------------------

bool systemRunning = false;

bool lastButtonReading = HIGH;
bool stableButtonState = HIGH;

unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50;


// ---------------- ANGLE TO PWM ----------------------

uint32_t angleToDuty(int angle) {

  angle = constrain(angle, 0, 180);

  uint32_t pulseUs =
      map(angle, 0, 180, MIN_US, MAX_US);

  return (pulseUs * 16383UL) / 20000UL;
}


// ---------------- SINGLE SERVO ----------------------

void moveServo(int pin, int angle) {

  ledcWrite(pin, angleToDuty(angle));
}


// ---------------- PAIR MOVEMENT ---------------------

void movePair(int pin1, int pin2, int angle) {

  uint32_t duty = angleToDuty(angle);

  // Both servos receive the same position command
  ledcWrite(pin1, duty);
  ledcWrite(pin2, duty);
}


// ---------------- BUTTON HANDLING -------------------

void checkButton() {

  bool reading = digitalRead(BUTTON_PIN);

  if (reading != lastButtonReading) {
    lastDebounceTime = millis();
  }

  if ((millis() - lastDebounceTime) > debounceDelay) {

    if (reading != stableButtonState) {

      stableButtonState = reading;

      if (stableButtonState == LOW) {

        systemRunning = !systemRunning;

        if (systemRunning) {
          Serial.println("\n>>> SYSTEM STARTED <<<");
        }
        else {
          Serial.println("\n>>> SYSTEM STOPPED <<<");
        }
      }
    }
  }

  lastButtonReading = reading;
}


// ---------------- RESPONSIVE DELAY ------------------

void controlledDelay(unsigned long duration) {

  unsigned long startTime = millis();

  while (millis() - startTime < duration) {

    checkButton();

    if (!systemRunning) {
      return;
    }

    delay(5);
  }
}


// ---------------- SMOOTH SINGLE SERVO ---------------

void sweepSingle(int pin, int startAngle, int endAngle) {

  int direction =
      (startAngle < endAngle) ? STEP_SIZE : -STEP_SIZE;

  for (int angle = startAngle;
       direction > 0 ? angle <= endAngle : angle >= endAngle;
       angle += direction) {

    checkButton();

    if (!systemRunning) return;

    moveServo(pin, angle);

    delay(STEP_DELAY);
  }

  moveServo(pin, endAngle);
}


// ---------------- SMOOTH PAIR SERVO -----------------

void sweepPair(int pin1, int pin2,
               int startAngle, int endAngle) {

  int direction =
      (startAngle < endAngle) ? STEP_SIZE : -STEP_SIZE;

  for (int angle = startAngle;
       direction > 0 ? angle <= endAngle : angle >= endAngle;
       angle += direction) {

    checkButton();

    if (!systemRunning) return;

    movePair(pin1, pin2, angle);

    delay(STEP_DELAY);
  }

  movePair(pin1, pin2, endAngle);
}


// =====================================================
//                       SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println("\n================================");
  Serial.println(" GLYPH-C6 ROBOTIC CONTROLLER");
  Serial.println(" 7 SERVO INITIALIZATION");
  Serial.println("================================");

  // Button
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  // Attach servo PWM channels
  int servoPins[] = {
    Z_FRONT,
    Z_BACK,
    Y_UP,
    Y_DOWN,
    X_AXIS,
    GRIPPER_MAIN,
    GRIPPER_ADJ
  };

  for (int i = 0; i < 7; i++) {

    bool status =
        ledcAttach(servoPins[i], PWM_FREQ, PWM_RES);

    Serial.print("GPIO ");
    Serial.print(servoPins[i]);

    Serial.println(status ? " READY" : " FAILED");
  }

  // Initial positions
  movePair(Z_FRONT, Z_BACK, CENTER_ANGLE);

  movePair(Y_UP, Y_DOWN, CENTER_ANGLE);

  moveServo(X_AXIS, CENTER_ANGLE);

  moveServo(GRIPPER_MAIN, CENTER_ANGLE);

  moveServo(GRIPPER_ADJ, CENTER_ANGLE);

  delay(1500);

  Serial.println("\nALL SERVOS INITIALIZED");

  Serial.println("\nPress button to START.");
  Serial.println("Press again to STOP.");
}


// =====================================================
//                        LOOP
// =====================================================

void loop() {

  checkButton();

  if (!systemRunning) {
    delay(10);
    return;
  }


  // ==========================================
  // 1. Z AXIS - FRONT + BACK
  // GPIO 1 + GPIO 2
  // ==========================================

  Serial.println("\n[Z AXIS] FRONT + BACK MOVING UP");

  sweepPair(Z_FRONT, Z_BACK,
            CENTER_ANGLE, HIGH_ANGLE);

  if (!systemRunning) return;

  controlledDelay(AXIS_PAUSE);

  Serial.println("[Z AXIS] FRONT + BACK MOVING DOWN");

  sweepPair(Z_FRONT, Z_BACK,
            HIGH_ANGLE, LOW_ANGLE);

  if (!systemRunning) return;

  controlledDelay(AXIS_PAUSE);

  sweepPair(Z_FRONT, Z_BACK,
            LOW_ANGLE, CENTER_ANGLE);


  // ==========================================
  // 2. Y AXIS - UP + DOWN
  // GPIO 3 + GPIO 6
  // ==========================================

  if (!systemRunning) return;

  Serial.println("\n[Y AXIS] MOVING UP");

  sweepPair(Y_UP, Y_DOWN,
            CENTER_ANGLE, HIGH_ANGLE);

  if (!systemRunning) return;

  controlledDelay(AXIS_PAUSE);

  Serial.println("[Y AXIS] MOVING DOWN");

  sweepPair(Y_UP, Y_DOWN,
            HIGH_ANGLE, LOW_ANGLE);

  if (!systemRunning) return;

  controlledDelay(AXIS_PAUSE);

  sweepPair(Y_UP, Y_DOWN,
            LOW_ANGLE, CENTER_ANGLE);


  // ==========================================
  // 3. X AXIS - SINGLE SERVO
  // GPIO 18
  // ==========================================

  if (!systemRunning) return;

  Serial.println("\n[X AXIS] MOVING");

  sweepSingle(X_AXIS, CENTER_ANGLE, HIGH_ANGLE);

  if (!systemRunning) return;

  controlledDelay(AXIS_PAUSE);

  sweepSingle(X_AXIS, HIGH_ANGLE, LOW_ANGLE);

  if (!systemRunning) return;

  sweepSingle(X_AXIS, LOW_ANGLE, CENTER_ANGLE);


  // ==========================================
  // 4. MAIN GRIPPER - SERVO 6
  // GPIO 7
  // ==========================================

  if (!systemRunning) return;

  Serial.println("\n[GRIPPER] MAIN SERVO - 90 DEGREE");

  moveServo(GRIPPER_MAIN, 90);

  controlledDelay(GRIPPER_PAUSE);


  // ==========================================
  // 5. GRIPPER ADJUSTMENT - SERVO 7
  // GPIO 14
  // ==========================================

  if (!systemRunning) return;

  Serial.println("\n[GRIPPER] ADJUSTING SERVO");

  sweepSingle(GRIPPER_ADJ,
              CENTER_ANGLE, HIGH_ANGLE);

  if (!systemRunning) return;

  controlledDelay(GRIPPER_PAUSE);

  sweepSingle(GRIPPER_ADJ,
              HIGH_ANGLE, LOW_ANGLE);

  if (!systemRunning) return;

  sweepSingle(GRIPPER_ADJ,
              LOW_ANGLE, CENTER_ANGLE);


  // ==========================================
  // CYCLE COMPLETED
  // ==========================================

  Serial.println("\n================================");
  Serial.println(" ROBOT MOVEMENT CYCLE COMPLETED");
  Serial.println("================================");

  controlledDelay(2000);
}
