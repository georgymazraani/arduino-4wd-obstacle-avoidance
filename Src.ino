/*
 * Obstacle Avoidance Robot V2 - LAFVIN 4WD Smart Car
 *
 * Hardware:
 *   - Arduino Uno + L298N motor driver + 4 DC motors
 *   - SG90 servo (powered from the battery, NOT the Uno's 5V) with HC-SR04
 *     ultrasonic mounted on it (the "scanning head")
 *   - Two HC-SR04 ultrasonics fixed at the front-left and front-right corners
 *   - HC-SR04 ultrasonic at the rear, fixed, looking backward
 *   - 2x IR sensors at the back-left and back-right corners
 *
 * Behavior:
 *   1. Cruise forward slowly. The servo-mounted "top" ultrasonic looks
 *      straight ahead and has the HIGHEST priority. Two front-corner
 *      ultrasonics are short-range backups for whatever slips past the
 *      top sensor's narrow cone.
 *   2. On a stop trigger: re-check briefly to filter glitches, then sweep
 *      L/R with the servo, then PIVOT-UNTIL-CLEAR (closed loop on the top
 *      sensor) instead of pivoting for a fixed time.
 *   3. If the servo scan says both sides are blocked in a tight corridor:
 *      reverse straight when the rear is clear instead of pivoting into walls.
 *   4. Hardware watchdog keeps firmware from hanging. No-echo readings are
 *      treated as open space during driving because HC-SR04 sensors return
 *      no echo whenever nothing is close enough to reflect.
 */

#include <Servo.h>
#include <avr/wdt.h>

// L298N motor driver
#define ENA 5
#define ENB 6
#define IN1 7
#define IN2 8
#define IN3 9
#define IN4 10

// Top HC-SR04 (mounted on the servo)
#define SCAN_TRIG 11
#define SCAN_ECHO 12

// Front-left corner HC-SR04
#define FL_TRIG A2
#define FL_ECHO A3

// Front-right corner HC-SR04
#define FR_TRIG 2
#define FR_ECHO 4

// Rear HC-SR04
#define BACK_TRIG A0
#define BACK_ECHO A1

// Rear IR proximity modules (active-HIGH on this car)
#define IR_BL A4
#define IR_BR A5

#define SERVO_PIN 3

// ----------------- TUNABLE PARAMETERS -----------------
const int CRUISE_SPEED  = 130;
const int TURN_SPEED    = 150;
const int REVERSE_SPEED = 130;
const int SIDE_NUDGE_FAST_SPEED = 125;
const int SIDE_NUDGE_SLOW_SPEED = 85;

const int TOP_OBSTACLE_DISTANCE = 22;  // cm - primary forward trigger
const int FRONT_STOP_DISTANCE   = 10;  // cm - emergency corner trigger
const int FRONT_SIDE_WARN_DISTANCE = 16; // cm - side clearance nudge, not full avoidance
const int SIDE_CLEAR_DISTANCE   = 30;  // cm - "clear" threshold for L/R sweep
const int CORRIDOR_SIDE_DISTANCE = 22; // cm - too narrow to safely pivot
const int SIDE_WIDE_OPEN        = 150; // cm - both sides wide open => phantom
const int REAR_SAFE_DISTANCE    = 15;  // cm - stop reversing nearer than this
const int MIN_VALID_CM          = 2;   // ignore anything closer than this (glitch)

const int SERVO_CENTER = 90;
const int SERVO_LEFT   = 180;
const int SERVO_RIGHT  = 0;
const int SERVO_STEP_DELAY_MS = 15;
const int SERVO_SETTLE_MS     = 180;

const int TURN_90_MS         = 400;   // short avoidance turn cap
const int MIN_PIVOT_MS       = 180;   // prevents tiny stop/start "nibbles"
const int REVERSE_MS         = 600;
const int CORRIDOR_ESCAPE_TURN_MS = 220; // short steer after backing out of a corridor
const int LOOP_DELAY_MS      = 10;    // tight loop -> ~10x faster reactivity than V2.0
const int INTER_PING_GAP_MS  = 40;    // ultrasonic cross-talk guard

// HC-SR04 timeout. 6 ms ~= 1 m max range. We never need more than ~1 m and
// shorter timeouts make the loop ~5x snappier when nothing is in front.
const unsigned long PING_TIMEOUT_US = 6000UL;

// Repeated no-echo is normal in open space, but this one-time notice helps
// diagnose wiring if the readings never change.
const int NO_ECHO_NOTICE_THRESHOLD = 30;  // ~consecutive cruise iterations

// ----------------- GLOBALS -----------------
Servo head;
int noEchoStreak = 0;
bool noEchoNoticePrinted = false;

// ----------------- MOTOR HELPERS -----------------
void driveForward(int speed = CRUISE_SPEED) {
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void driveForwardSkew(int leftSpeed, int rightSpeed) {
  analogWrite(ENA, constrain(leftSpeed, 0, 255));
  analogWrite(ENB, constrain(rightSpeed, 0, 255));
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void driveBackward(int speed = REVERSE_SPEED) {
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
}

void pivotLeft(int speed = TURN_SPEED) {
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void pivotRight(int speed = TURN_SPEED) {
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

// ----------------- ULTRASONIC -----------------
long pingDistanceCm(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, PING_TIMEOUT_US);
  if (duration == 0) return 400;          // no echo -> "far"
  return (long)(duration * 0.0343 / 2.0);
}

long frontLeftDistance()  { return pingDistanceCm(FL_TRIG,   FL_ECHO);   }
long frontRightDistance() { return pingDistanceCm(FR_TRIG,   FR_ECHO);   }
long rearDistance()       { return pingDistanceCm(BACK_TRIG, BACK_ECHO); }
long scanDistance()       { return pingDistanceCm(SCAN_TRIG, SCAN_ECHO); }

bool isClose(long cm, long threshold) {
  return cm >= MIN_VALID_CM && cm <= threshold;
}

void delayWithWatchdog(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    wdt_reset();
    delay(10);
  }
}

void moveHeadTo(int angle) {
  int current = head.read();
  if (current == angle) return;

  int step = (angle > current) ? 3 : -3;
  while (abs(angle - current) > 3) {
    current += step;
    head.write(current);
    delayWithWatchdog(SERVO_STEP_DELAY_MS);
  }
  head.write(angle);
}

long lookAndMeasure(int angle) {
  moveHeadTo(angle);
  delayWithWatchdog(SERVO_SETTLE_MS); // SG90 + ultrasonic head needs the time
  long best = 400;

  for (int i = 0; i < 3; i++) {
    long d = scanDistance();
    if (d >= MIN_VALID_CM && d < best) {
      best = d;
    }
    delayWithWatchdog(INTER_PING_GAP_MS);
  }

  return best;
}

// ----------------- IR HELPERS (rear only) -----------------
bool irBackLeft()  { return digitalRead(IR_BL) == HIGH; }
bool irBackRight() { return digitalRead(IR_BR) == HIGH; }
bool rearCornerBlocked() { return irBackLeft() || irBackRight(); }
bool rearUltrasonicClear() { return rearDistance() >= REAR_SAFE_DISTANCE; }

// ----------------- AVOIDANCE PRIMITIVES -----------------
// Reverse for at most durationMs. Bail early on rear ultrasonic OR rear IR,
// debounced (need 4 consecutive blocked reads). Returns true when the reverse
// completed without a rear-blocked bailout.
bool safeReverse(int durationMs, bool useRearIr = true) {
  unsigned long start = millis();
  driveBackward();
  int strikes = 0;
  bool bailed = false;
  while (millis() - start < (unsigned long)durationMs) {
    wdt_reset();
    bool blocked = (rearDistance() < REAR_SAFE_DISTANCE) ||
                   (useRearIr && rearCornerBlocked());
    if (blocked) {
      strikes++;
      if (strikes >= 4) {
        Serial.println(F("Rear blocked - stopping reverse."));
        bailed = true;
        break;
      }
    } else {
      strikes = 0;
    }
    delay(15);
  }
  stopMotors();
  delay(120);

  if (bailed && (millis() - start) < 100UL) {
    // We never really moved - nudge with a partial pivot to break free.
    pivotRight();
    delay(TURN_90_MS / 2);
    stopMotors();
    delay(120);
  }

  return !bailed;
}

void timedPivot(bool turnLeft, int durationMs) {
  if (turnLeft) pivotLeft();
  else          pivotRight();

  delayWithWatchdog(durationMs);
  stopMotors();
  delayWithWatchdog(120);
}

// Pivot in the chosen direction until the top sensor sees a clear path after
// a minimum committed turn, or until maxMs runs out as a safety cap.
void pivotUntilClear(bool turnLeft, unsigned long maxMs) {
  if (turnLeft) pivotLeft();
  else          pivotRight();

  unsigned long start = millis();
  int clearStrikes = 0;
  while (millis() - start < maxMs) {
    wdt_reset();
    long d = scanDistance();
    if ((millis() - start) >= MIN_PIVOT_MS && d >= SIDE_CLEAR_DISTANCE) {
      clearStrikes++;
      if (clearStrikes >= 2) break;
    } else {
      clearStrikes = 0;
    }
    delay(30);
  }
  stopMotors();
  delay(120);
}

void avoidObstacle() {
  stopMotors();
  delayWithWatchdog(250);           // lets the 5V rail settle before servo work

  // Re-verify the trigger before committing to a full sweep. Catches single-
  // ping glitches and spurious cross-talk readings.
  long verifyTop = scanDistance();
  delayWithWatchdog(INTER_PING_GAP_MS);
  long verifyFL  = frontLeftDistance();
  delayWithWatchdog(INTER_PING_GAP_MS);
  long verifyFR  = frontRightDistance();
  bool topStillClose    = isClose(verifyTop, TOP_OBSTACLE_DISTANCE);
  bool leftCornerClose  = isClose(verifyFL, FRONT_STOP_DISTANCE);
  bool rightCornerClose = isClose(verifyFR, FRONT_STOP_DISTANCE);
  bool leftCornerWarn   = isClose(verifyFL, FRONT_SIDE_WARN_DISTANCE);
  bool rightCornerWarn  = isClose(verifyFR, FRONT_SIDE_WARN_DISTANCE);
  bool bothCornersWarn  = leftCornerWarn && rightCornerWarn;

  if (!topStillClose &&
      !bothCornersWarn &&
      !leftCornerClose &&
      !rightCornerClose) {
    Serial.println(F("Trigger cleared on re-check - resuming."));
    return;
  }

  // Wide L/R sweep with the servo-mounted ultrasonic.
  long rightDist = lookAndMeasure(SERVO_RIGHT);
  long leftDist = lookAndMeasure(SERVO_LEFT);

  moveHeadTo(SERVO_CENTER);
  delayWithWatchdog(SERVO_SETTLE_MS);

  // Re-read the corner sensors after the full sweep. The car is stopped, so
  // this should not interrupt the servo motion, but it still protects the sides.
  long postFL = frontLeftDistance();
  delayWithWatchdog(INTER_PING_GAP_MS);
  long postFR = frontRightDistance();
  leftCornerClose  = leftCornerClose  || isClose(postFL, FRONT_STOP_DISTANCE);
  rightCornerClose = rightCornerClose || isClose(postFR, FRONT_STOP_DISTANCE);
  leftCornerWarn   = leftCornerWarn   || isClose(postFL, FRONT_SIDE_WARN_DISTANCE);
  rightCornerWarn  = rightCornerWarn  || isClose(postFR, FRONT_SIDE_WARN_DISTANCE);
  bothCornersWarn  = leftCornerWarn && rightCornerWarn;

  Serial.print(F("Scan  Right: ")); Serial.print(rightDist);
  Serial.print(F(" cm  |  Left: ")); Serial.print(leftDist); Serial.println(F(" cm"));

  bool leftBlocked  = isClose(leftDist, SIDE_CLEAR_DISTANCE);
  bool rightBlocked = isClose(rightDist, SIDE_CLEAR_DISTANCE);
  bool leftCorridorTight  = isClose(leftDist, CORRIDOR_SIDE_DISTANCE);
  bool rightCorridorTight = isClose(rightDist, CORRIDOR_SIDE_DISTANCE);
  bool tightCorridor = (leftCorridorTight && rightCorridorTight) ||
                       bothCornersWarn ||
                       (leftCornerClose && rightCornerClose);
  bool corridorTurnLeft;
  if (leftCornerClose && !rightCornerClose)      corridorTurnLeft = false;
  else if (rightCornerClose && !leftCornerClose) corridorTurnLeft = true;
  else                                           corridorTurnLeft = leftDist > rightDist;

  // Tight corridor / box-in case: if the servo sweep or both front corner
  // sensors say both sides are too close, back out before making a small steer.
  if (tightCorridor) {
    delayWithWatchdog(INTER_PING_GAP_MS);
    if (rearUltrasonicClear()) {
      Serial.println(F("Both sides tight. Reversing, then short escape steer."));
      bool reversed = safeReverse(REVERSE_MS, false);
      if (reversed) {
        if (corridorTurnLeft) Serial.println(F("Corridor escape steer LEFT."));
        else                  Serial.println(F("Corridor escape steer RIGHT."));
        timedPivot(corridorTurnLeft, CORRIDOR_ESCAPE_TURN_MS);
      }
    } else {
      Serial.println(F("Both sides and rear blocked. Holding position."));
      stopMotors();
      delayWithWatchdog(300);
    }
    return;
  }

  // If the re-check also cleared and both sides are wide open, the trigger was
  // almost certainly a phantom (cross-talk / momentary spike).
  if (!topStillClose && !bothCornersWarn && !leftCornerClose && !rightCornerClose &&
      leftDist > SIDE_WIDE_OPEN && rightDist > SIDE_WIDE_OPEN) {
    Serial.println(F("Both sides wide open - phantom trigger, resuming forward."));
    return;
  }

  // Pivot toward the freer side, closed-loop on the top sensor.
  bool turnLeft;
  if (leftCornerClose)    { Serial.println(F("Avoiding RIGHT (left corner close)."));  turnLeft = false; }
  else if (rightCornerClose) { Serial.println(F("Avoiding LEFT (right corner close).")); turnLeft = true;  }
  else if (leftBlocked)   { Serial.println(F("Avoiding RIGHT (left blocked)."));        turnLeft = false; }
  else if (rightBlocked)  { Serial.println(F("Avoiding LEFT (right blocked)."));        turnLeft = true;  }
  else if (leftDist > rightDist) { Serial.println(F("Avoiding LEFT."));                 turnLeft = true;  }
  else                           { Serial.println(F("Avoiding RIGHT."));                turnLeft = false; }

  pivotUntilClear(turnLeft, (unsigned long)TURN_90_MS);
}

// ----------------- SETUP / LOOP -----------------
void setup() {
  // Make sure the WDT doesn't fire while setup runs.
  wdt_disable();

  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  pinMode(SCAN_TRIG, OUTPUT); pinMode(SCAN_ECHO, INPUT);
  pinMode(FL_TRIG,   OUTPUT); pinMode(FL_ECHO,   INPUT);
  pinMode(FR_TRIG,   OUTPUT); pinMode(FR_ECHO,   INPUT);
  pinMode(BACK_TRIG, OUTPUT); pinMode(BACK_ECHO, INPUT);

  pinMode(IR_BL, INPUT);
  pinMode(IR_BR, INPUT);

  head.attach(SERVO_PIN);
  head.write(SERVO_CENTER);

  Serial.begin(115200);             // higher baud -> negligible per-loop tx blocking
  stopMotors();
  delay(1500);

  // Boot diagnostic. Close readings are suspicious; no-echo may simply mean
  // open space, but it is still useful to see during wiring checks.
  long fl = frontLeftDistance();
  long fr = frontRightDistance();
  long br = rearDistance();
  long top = scanDistance();
  Serial.print(F("Boot TOP="));   Serial.print(top); Serial.print(F("cm  "));
  Serial.print(F("FL="));         Serial.print(fl);  Serial.print(F("cm  "));
  Serial.print(F("FR="));         Serial.print(fr);  Serial.print(F("cm  "));
  Serial.print(F("rear="));       Serial.print(br);  Serial.print(F("cm  "));
  Serial.print(F("IR BL="));      Serial.print(irBackLeft());
  Serial.print(F(" BR="));        Serial.println(irBackRight());

  if (top == 400 || fl == 400 || fr == 400 || br == 400) {
    Serial.println(F("INFO: a sensor reports no-echo at boot - open space or check wiring/aim."));
  }
  if (isClose(fl, FRONT_STOP_DISTANCE) || isClose(fr, FRONT_STOP_DISTANCE)) {
    Serial.println(F("WARN: a front ultrasonic reads under stop distance at rest."));
  }

  // Arm the watchdog last, after all the slow boot work is done.
  wdt_enable(WDTO_2S);
  Serial.println(F("Ready."));
}

void loop() {
  wdt_reset();

  // Stagger the three pings with a quiet gap so they don't echo into each other.
  long top = scanDistance();
  delay(INTER_PING_GAP_MS);
  long fl  = frontLeftDistance();
  delay(INTER_PING_GAP_MS);
  long fr  = frontRightDistance();

  Serial.print(F("TOP=")); Serial.print(top);
  Serial.print(F("cm  FL=")); Serial.print(fl);
  Serial.print(F("cm  FR=")); Serial.print(fr); Serial.println(F("cm"));

  // All-front no-echo often just means open space, so do not halt here.
  // Print one notice only in case the readings never change during testing.
  if (top == 400 && fl == 400 && fr == 400) {
    noEchoStreak++;
    if (!noEchoNoticePrinted && noEchoStreak >= NO_ECHO_NOTICE_THRESHOLD) {
      Serial.println(F("INFO: all front sensors no-echo; treating as open space."));
      noEchoNoticePrinted = true;
    }
  } else {
    noEchoStreak = 0;
    noEchoNoticePrinted = false;
  }

  bool topTrigger        = isClose(top, TOP_OBSTACLE_DISTANCE);
  bool leftCornerDanger  = isClose(fl, FRONT_STOP_DISTANCE);
  bool rightCornerDanger = isClose(fr, FRONT_STOP_DISTANCE);
  bool leftSideWarn      = isClose(fl, FRONT_SIDE_WARN_DISTANCE);
  bool rightSideWarn     = isClose(fr, FRONT_SIDE_WARN_DISTANCE);
  bool bothCornersWarn   = leftSideWarn && rightSideWarn;
  bool cornerTrigger     = leftCornerDanger || rightCornerDanger || bothCornersWarn;

  if (topTrigger || cornerTrigger) {
    if (topTrigger)        Serial.println(F("Top sensor: obstacle ahead."));
    else if (bothCornersWarn) Serial.println(F("Both corner sensors: obstacle ahead."));
    else                   Serial.println(F("Corner sensor: emergency close."));
    avoidObstacle();
  } else if (leftSideWarn && !rightSideWarn) {
    Serial.println(F("Left side clearance - nudging right."));
    driveForwardSkew(SIDE_NUDGE_FAST_SPEED, SIDE_NUDGE_SLOW_SPEED);
  } else if (rightSideWarn && !leftSideWarn) {
    Serial.println(F("Right side clearance - nudging left."));
    driveForwardSkew(SIDE_NUDGE_SLOW_SPEED, SIDE_NUDGE_FAST_SPEED);
  } else {
    driveForward();
  }

  delay(LOOP_DELAY_MS);
}
