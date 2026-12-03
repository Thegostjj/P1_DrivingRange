#include <Wire.h>
#include <Zumo32U4.h>
#include <PID_v1.h>

Zumo32U4Motors motors;
Zumo32U4IMU imu;
Zumo32U4Encoders encoders;
Zumo32U4LineSensors lineSensors;
Zumo32U4ButtonA buttonA;
Zumo32U4ProximitySensors proxSensors;

const bool DEBUG = false;            // true = motors stay off, roll the wheels by hand to calibrate
const bool PROX_DEBUG = false;


// ---------- Line sensors: 0 = far left, 1 = middle, 2 = far right ----------
#define NUM_SENSORS 3
uint16_t lineSensorValues[NUM_SENSORS];
// Readings (left / middle / right) from the white -> floor -> black roll-over log:
//   white  ~ 72-80  / 72-80   / 140-148
//   floor  ~ 212-316 / 96-196 / 212-340
//   black  ~ 1136+  / 704-764 / 1016+
// Black = reading ABOVE these values (the middle sensor never gets above ~764 on tape, so one shared 800 missed it).
const uint16_t LINE_THRESHOLD[NUM_SENSORS] = { 700, 450, 680 };
// White = reading BELOW these values (lower = more reflective).
const uint16_t WHITE_THRESHOLD[NUM_SENSORS] = { 100, 80, 160 };
const bool WHITE_NEEDS_ALL = false;   // false = any sensor on white counts as the border, true = all three must be on white

// ---------- Proximity sensors ----------
const int Prox_Limit = 7;                // side sensor sum (both LED sides) at or above this = object
const uint32_t PROX_COOLDOWN_MS = 1500;  // only used if an object is still there after MAX_OBJECT_CYCLES

// Turning to face an object
const int      FACE_MIN_SUM     = 7;     // front sensor sum needed to count as "seeing" the object
const int      FACE_TOLERANCE   = 0;     // front left/right LED counts may differ by this much = facing it
const int      FACE_TURN_SPEED  = 120;    // keep it slow so the front sensor doesn't skip past the object
const uint32_t FACE_TIMEOUT_MS  = 4000;  // give up if the object is never found
const float    FACE_MAX_TURN    = 120.0; // degrees away from the lane direction before giving up
const float    FACE_MIN_TURN    = 60.0;  // degrees it must turn towards the object before "facing" counts,
                                         // so it ignores farther objects it sweeps past on the way (tune this)
const float    RETURN_TOLERANCE = 2.0;   // degrees, when turning back to the lane direction

// Driving to the object and back
const int      APPROACH_SPEED      = 100;   // speed forwards to the object and backwards again (0-400)
const long     APPROACH_MAX_COUNTS = 2000;  // stop going forwards after this many counts even if no white is found
const uint32_t PROX_SETTLE_MS      = 300;   // stand still this long before re-checking for more objects
const uint8_t  MAX_OBJECT_CYCLES   = 5;     // max objects handled in a row, so it can never loop forever

enum ProxState { PROX_IDLE, PROX_FACING, PROX_APPROACHING, PROX_BACKING, PROX_RETURNING, PROX_CHECKING };
ProxState proxState = PROX_IDLE;
int faceDir = 0;                         // +1 = object on the left, -1 = on the right
bool faceFailed = false;                 // true if the object was never found while turning
uint32_t faceStartMs = 0;
float faceStartHeading = 0;              // heading when the turn towards the object began
uint32_t settleUntil = 0;
float approachHeading = 0;               // heading held while driving to the object and back
long approachStart = 0;                  // encoder average where the drive to the object began
uint8_t objectCycles = 0;
uint32_t proxIgnoreUntil = 0;
bool proxArmed = true;                   // after a stubborn object, the sides must clear before triggering again
bool proxCheck = true;
uint32_t lastProxPrint = 0;

// ---------- Speeds ----------
const int BASE_SPEED = 120;          // 0-400
const int TURN_SPEED = 100;
const int MAX_CORRECTION = 100;

// ---------- Pattern distances, in encoder counts (tune these) ----------
const long ARM_COUNTS     = 300;     // after a turn, ignore the line for this long
const long ADVANCE_COUNTS = 300;     // roll forward after seeing the line so the wheels are over it
const long FOLLOW_COUNTS  =  1105;     // how far to follow the line before turning back (15 cm based on encoder counts.)

// ---------- Turning ----------
const float TURN_LEAD = 5.0;         // stop turning this many degrees early (coasting)

// ---------- Line following (small nudges of the target heading) ----------
const float NUDGE_RATE = 30.0;       // deg/s the target heading rotates while a side sensor sees the tape
const float MAX_NUDGE  = 6.0;        // never aim more than this far from the lane direction
uint32_t lastFollowMicros = 0;

// ---------- Gyro / PID ----------
const float HEADING_LIMIT = 3.0;     // degrees before forced correction
const int FORCED_CORRECTION = 60;

const float GYRO_SCALE = 0.07;       // deg/s per raw unit at 2000 dps
float gyroOffset = 0;
float heading = 0;                   // positive = turned left
uint32_t lastMicros = 0;

double Setpoint = 0, Input = 0, Output = 0;
double Kp = 20, Ki = 1.0, Kd = 1.0;
PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);

// ---------- Encoders ----------
long distLeft = 0, distRight = 0;    // running totals, counts
long lastDistLeft = 0, lastDistRight = 0;
float trim = 0;                      // learned left/right motor mismatch
const float KTRIM = 0.2;             // how fast the trim learns
const float TRIM_MAX = 30;

// ---------- Squaring up against the tape border ----------
const int   ALIGN_SPEED      = 100;    // wheel speed while squaring up, keep it slow
const long  ALIGN_MAX_COUNTS = 1000;   // per wheel (~4 cm): give up on that side if its edge isn't found within this
const uint8_t ALIGN_CONFIRM  = 2;     // a sensor must see the edge this many samples in a row

bool alignInit = false;
bool alignStartDark[2];              // [0] = left sensor, [1] = right sensor: was it on the tape when we began?
bool alignDone[2];                   // this side is finished (edge found, or gave up)
bool alignFound[2];                  // this side really found the edge
uint8_t alignSeen[2];                // samples in a row that the edge has been seen
long alignStartDist[2];              // wheel encoder totals when we began

// ---------- The pattern ----------
enum Action { DRIVE_TO_LINE, TURN_RIGHT, TURN_LEFT,  FOLLOW_LINE,  ALIGN_BACK,  FOLLOW_HOME,  STOP };

const Action SEQUENCE[] = {
  DRIVE_TO_LINE, ALIGN_BACK, TURN_RIGHT,  FOLLOW_LINE, TURN_RIGHT,  ALIGN_BACK,
  DRIVE_TO_LINE, ALIGN_BACK, TURN_LEFT, FOLLOW_LINE, TURN_LEFT, ALIGN_BACK
};

const uint8_t SEQ_LEN = sizeof(SEQUENCE) / sizeof(SEQUENCE[0]);
uint8_t seqIndex = 0;

bool reverseRun = false;
bool reversing = false;

uint8_t reverseReturnIndex = 0;


// Used instead of SEQUENCE once all balls are collected: turn left at the tape on the
// start side, follow it to the home line (a black line across the end of it), then stop.
const Action HOME_SEQUENCE[] = { TURN_RIGHT, FOLLOW_HOME, STOP };
const uint8_t HOME_LEN = sizeof(HOME_SEQUENCE) / sizeof(HOME_SEQUENCE[0]);
uint8_t homeIndex = 0;

// ---------- Collecting balls / going home ----------
const uint8_t TOTAL_BALLS = 5;        // how many balls there are to collect (set this to your number!)
uint8_t ballsCollected = 0;
bool goingHome = false;               // true once all balls are in and we've left the pattern
const long HOME_ARM_COUNTS     = 300;   // after turning, ignore the home line for this long
const long HOME_ADVANCE_COUNTS = 300;   // roll forward after seeing the home line so the wheels are on it
const long HOME_MAX_COUNTS     = 3000;  // stop anyway if no home line is found by now (tune)
float targetHeading = 0;             // ideal direction of the current lane (absolute, degrees)
long segStart = 0;                   // encoder average at the start of the current action
bool lineSeen = false;

void resetPID();                     // defined further down
void resetPIDTo(float sp);

// ---------------------------------------------------------------------------

void calibrateGyro() {
  ledYellow(1);
  long total = 0;
  for (uint16_t i = 0; i < 1024; i++) {
    while (!imu.gyroDataReady()) {}
    imu.readGyro();
    total += imu.g.z;
  }
  gyroOffset = total / 1024.0;
  ledYellow(0);
}

void updateHeading() {
  if (!imu.gyroDataReady()) return;
  imu.readGyro();

  uint32_t now = micros();
  float dt = (now - lastMicros) / 1000000.0;
  lastMicros = now;

  float rate = (imu.g.z - gyroOffset) * GYRO_SCALE;
  heading += rate * dt;
}

void updateEncoders() {
  distLeft  += encoders.getCountsAndResetLeft();
  distRight += encoders.getCountsAndResetRight();
}

long avgDist() {
  return (distLeft + distRight) / 2;
}

void resyncEncoders() {
  lastDistLeft = distLeft;
  lastDistRight = distRight;
}

float angleError(float a, float b)
{
    float e = a - b;

    while (e > 180.0) e -= 360.0;
    while (e <= -180.0) e += 360.0;

    return e;
}

// Reads the side sensors. Returns true if one of them sees an object, and sets
// faceDir to the side with the stronger reading (+1 = left, -1 = right).
bool sideObjectSeen() {
  proxSensors.read();
  int leftSide  = proxSensors.countsLeftWithLeftLeds()  + proxSensors.countsLeftWithRightLeds();
  int rightSide = proxSensors.countsRightWithLeftLeds() + proxSensors.countsRightWithRightLeds();

  if (PROX_DEBUG && millis() - lastProxPrint >= 100) {
    lastProxPrint = millis();
    int frontSum = proxSensors.countsFrontWithLeftLeds() + proxSensors.countsFrontWithRightLeds();
    Serial.print(F("L=")); Serial.print(leftSide);
    Serial.print(F(" F=")); Serial.print(frontSum);
    Serial.print(F(" R=")); Serial.println(rightSide);
  }

  if (leftSide >= Prox_Limit || rightSide >= Prox_Limit) {
    faceDir = (leftSide > rightSide) ? +1 : -1;
    return true;
  }
  return false;
}

void startFacing() {
  faceStartMs = millis();
  faceStartHeading = heading;
  faceFailed = false;
  proxState = PROX_FACING;
  motors.setSpeeds(0, 0);
  Serial.println(faceDir > 0 ? F("OBJECT LEFT - TURNING TO FACE IT")
                             : F("OBJECT RIGHT - TURNING TO FACE IT"));
}

// Called while driving. If a side sensor sees an object, the object sequence
// starts (handled in handleProx()).
void updateProx() {
  if (proxState != PROX_IDLE) return;
  if (millis() < proxIgnoreUntil) return;

  bool seen = sideObjectSeen();

  // After a stubborn object, wait until the sides are clear before we can trigger again
  if (!proxArmed) {
    if (!seen) proxArmed = true;
    return;
  }

  if (seen) {
    objectCycles = 1;
    startFacing();
  }
}

// Gyro PID holds Setpoint. The encoders learn the motors' built-in left/right
// mismatch (trim) while the robot is going straight, so the PID has less to fix.
// baseSpeed is negative when driving backwards.
void driveStraight(int baseSpeed) {
  bool forwards = baseSpeed > 0;
  Input = heading;
  if (myPID.Compute()) {
    double error = heading - Setpoint;
    double correction = Output;

    long dL = distLeft - lastDistLeft;
    long dR = distRight - lastDistRight;
    resyncEncoders();
    if (forwards && fabs(Output) < 15) {   // only learn while actually going straight forwards
      trim += KTRIM * (dL - dR);           // left wheel moved more -> slow the left one down
      trim = constrain(trim, -TRIM_MAX, TRIM_MAX);
    }
    correction += forwards ? trim : -trim; // the mismatch works the other way round in reverse

    if (fabs(error) > HEADING_LIMIT) {
      if (error > 0) correction = min(correction, (double)-FORCED_CORRECTION);
      else           correction = max(correction, (double)FORCED_CORRECTION);
    }

    int left  = constrain(baseSpeed - (int)correction, -400, 400);
    int right = constrain(baseSpeed + (int)correction, -400, 400);
    motors.setSpeeds(left, right);
  }

  if (proxCheck == true && forwards) {
    updateProx();
  }

}

// Tape under the middle sensor. A side sensor seeing tape means the tape is
// on that side, so aim the target heading a little toward it.
void followLine(bool leftDark, bool rightDark) {
  uint32_t now = micros();
  float dt = (now - lastFollowMicros) / 1000000.0;
  lastFollowMicros = now;
  if (dt > 0.05) dt = 0.05;

  int dir = 0;
  if (leftDark && !rightDark)      dir = +1;   // steer left
  else if (rightDark && !leftDark) dir = -1;   // steer right

  if (dir != 0) {
    Setpoint += dir * NUDGE_RATE * dt;
    Setpoint = constrain(Setpoint, targetHeading - MAX_NUDGE, targetHeading + MAX_NUDGE);
  }
  driveStraight(BASE_SPEED);
}

// The action we are on: from the normal pattern, or from the way home.
uint8_t currentAction()
{
  if (goingHome)
    return HOME_SEQUENCE[homeIndex];

  Action a = SEQUENCE[seqIndex];

  if (reverseRun)
  {
    if (a == TURN_LEFT)  return TURN_RIGHT;
    if (a == TURN_RIGHT) return TURN_LEFT;
  }

  return a;
}

bool endBorderSeen(bool leftDark, bool middleDark, bool rightDark)
{
  return leftDark && middleDark && rightDark;
}

void reversePattern()
{
  motors.setSpeeds(0, 0);

  reverseReturnIndex = seqIndex;

  Serial.print(F("REVERSING FROM SEQ "));
  Serial.println(seqIndex);

  reverseRun = !reverseRun;

  targetHeading += 180.0;

  while (targetHeading > 180.0) targetHeading -= 360.0;
  while (targetHeading <= -180.0) targetHeading += 360.0;

  reversing = true;

  Serial.println(F("END BORDER DETECTED - REVERSING"));
}

void startAction() {
  uint8_t a = currentAction();
  if (a == TURN_RIGHT) targetHeading -= 90;    // absolute heading, so turn errors never add up
  if (a == TURN_LEFT)  targetHeading += 90;
  Setpoint = targetHeading;
  segStart = avgDist();
  lineSeen = false;
  resyncEncoders();
  lastFollowMicros = micros();
  alignInit = false;

  Serial.print(F("seq="));
  Serial.print(seqIndex);

  Serial.print(F(" reverse="));
  Serial.print(reverseRun);

  Serial.print(F(" action="));
  Serial.print(currentAction());

  Serial.print(F(" target="));
  Serial.println(targetHeading);
}

void nextAction() {
  if (goingHome) {
    if (homeIndex < HOME_LEN - 1) homeIndex++;
  } else {
    seqIndex = (seqIndex + 1) % SEQ_LEN;
    // All balls collected: leave the pattern at the next left turn
    // (the tape on the side we started from) and head home instead
    if (ballsCollected >= TOTAL_BALLS && SEQUENCE[seqIndex] == TURN_LEFT) {
      goingHome = true;
      homeIndex = 0;
      Serial.println(F("ALL BALLS COLLECTED - HEADING HOME"));
    }
  }
  startAction();
}

void resetPIDTo(float sp) {
  Setpoint = sp;
  Output = 0;
  myPID.SetMode(MANUAL);
  myPID.SetMode(AUTOMATIC);
}

void resetPID() {
  resetPIDTo(targetHeading);
}

void finishTurn() {
  resetPID();
  nextAction();
}

// DEBUG mode: the motors never run. Roll the robot by hand and read the encoder
// counts (and line sensor values) in the Serial Monitor at 9600 baud.
// Press button A to zero the counts, e.g. before pushing the robot exactly 10 cm.
void calibrationMode() {
  motors.setSpeeds(0, 0);
  Serial.println(F("CALIBRATION MODE: motors off. Roll the robot by hand, press A to zero."));

  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();
  distLeft = 0;
  distRight = 0;
  uint32_t lastPrint = 0;

  while (true) {
    updateEncoders();
    if (buttonA.getSingleDebouncedPress()) {
      distLeft = 0;
      distRight = 0;
    }

    if (millis() - lastPrint >= 200) {
      lastPrint = millis();
      lineSensors.read(lineSensorValues, QTR_EMITTERS_ON);

      Serial.print(F("left: "));   Serial.print(distLeft);
      Serial.print(F("  right: ")); Serial.print(distRight);
      Serial.print(F("  avg: "));   Serial.print(avgDist());
      Serial.print(F("  | line: "));
      Serial.print(lineSensorValues[0]); Serial.print(' ');
      Serial.print(lineSensorValues[1]); Serial.print(' ');
      Serial.println(lineSensorValues[2]);
    }
  }
}

// Square the robot up to the FRONT edge of the tape (the edge you meet first when backing up
// towards it), using the two side sensors, each driving its own wheel.
//   - a sensor that starts on the floor (in front of the tape): its wheel goes BACK until the sensor sees tape
//   - a sensor that starts on the tape (the turn left us skewed): its wheel goes FORWARD until it sees floor
// Either way both sides end on the SAME edge of the tape, so the robot can never finish with one sensor
// on each side of the tape. The middle sensor isn't needed: if both sides are on the edge, it is square.
// The gyro heading is only reset if the edge was really found on both sides and the result is plausible.
void alignBack(bool leftDark, bool rightDark) {
  bool dark[2] = { leftDark, rightDark };
  long dist[2] = { distLeft, distRight };

  if (!alignInit) {
    for (uint8_t i = 0; i < 2; i++) {
      alignStartDark[i] = dark[i];
      alignStartDist[i] = dist[i];
      alignSeen[i] = 0;
      alignDone[i] = false;
      alignFound[i] = false;
    }
    alignInit = true;
  }

  int speed[2] = { 0, 0 };

  for (uint8_t i = 0; i < 2; i++) {
    if (alignDone[i]) continue;

    bool atEdge = (dark[i] != alignStartDark[i]);  // state flipped = reached the front edge
    alignSeen[i] = atEdge ? alignSeen[i] + 1 : 0;

    if (alignSeen[i] >= ALIGN_CONFIRM) {
      alignDone[i] = true;
      alignFound[i] = true;

      Serial.print(i == 0 ? F("ALIGN left edge after ")
                          : F("ALIGN right edge after "));
      Serial.print(labs(dist[i] - alignStartDist[i]));
      Serial.println(F(" counts"));
    }
    else if (labs(dist[i] - alignStartDist[i]) >= ALIGN_MAX_COUNTS) {
      alignDone[i] = true;  // never found it, stop this wheel
    }
    else {
      speed[i] = alignStartDark[i] ? ALIGN_SPEED : -ALIGN_SPEED;
    }
  }

  if (alignDone[0] && alignDone[1]) {

    motors.setSpeeds(0, 0);

    if (alignFound[0] && alignFound[1]) {

      float fix = heading - targetHeading;

      Serial.print(F("ALIGN CORRECTING "));
      Serial.println(fix);

      // Tape is the ground truth.
      heading = targetHeading;
    }
    else {
      Serial.println(F("ALIGN FAILED - keeping gyro heading"));
    }

    resetPID();

    // Optional advance after alignment
    long start = avgDist();

    while (avgDist() - start < 200) {
      updateHeading();
      updateEncoders();
      driveStraight(BASE_SPEED);
    }

    motors.setSpeeds(0, 0);

    nextAction();
    return;
  }

  motors.setSpeeds(speed[0], speed[1]);
}

// Hands control back to the normal pattern.
// objectStillThere = true if something is still beside us (don't retrigger on it at once).
void endProx(bool objectStillThere) {
  motors.setSpeeds(0, 0);
  ledGreen(0);
  resetPID();                                    // Setpoint = lane direction again
  resyncEncoders();                              // don't let the manoeuvre count as trim data
  lastFollowMicros = micros();
  proxArmed = !objectStillThere;
  proxIgnoreUntil = objectStillThere ? millis() + PROX_COOLDOWN_MS : 0;
  proxState = PROX_IDLE;
}

// Object handling, step by step:
//   FACING      turn towards the side that saw it until the FRONT sensor sees it centred
//   APPROACHING drive forwards (holding that heading), counting encoder steps,
//               until the line sensors read white (see WHITE_THRESHOLD / WHITE_NEEDS_ALL)
//   BACKING     drive backwards the same number of steps, to where we were
//   RETURNING   turn back to the lane direction (targetHeading) with the gyro
//   CHECKING    look again for more objects before moving on
// Returns true while busy, so loop() can skip the rest of the driving logic.
bool handleProx() {
  if (proxState == PROX_IDLE) return false;

  switch (proxState) {
    case PROX_FACING: {
      proxSensors.read();
      int fl = proxSensors.countsFrontWithLeftLeds();
      int fr = proxSensors.countsFrontWithRightLeds();

      // Degrees turned towards the object so far (heading is positive to the left, faceDir +1 = left)
      float turned = faceDir * (heading - faceStartHeading);

      // Facing it = turned far enough, front sensor sees it, and both LED sides see about the same
      bool facing = (turned >= FACE_MIN_TURN) &&
                    (fl + fr >= FACE_MIN_SUM) && (abs(fl - fr) <= FACE_TOLERANCE);
      bool timedOut = (millis() - faceStartMs) > FACE_TIMEOUT_MS;
      bool tooFar = fabs(heading - targetHeading) > FACE_MAX_TURN;

      if (PROX_DEBUG && millis() - lastProxPrint >= 100) {
        lastProxPrint = millis();
        Serial.print(F("FACING fl=")); Serial.print(fl);
        Serial.print(F(" fr="));      Serial.print(fr);
        Serial.print(F(" turned="));  Serial.println(turned);
      }

      if (facing) {
        motors.setSpeeds(0, 0);
        approachHeading = heading;               // drive straight along the way we are facing
        resetPIDTo(approachHeading);
        approachStart = avgDist();               // remember where the drive began
        resyncEncoders();
        proxState = PROX_APPROACHING;
        Serial.println(F("FACING OBJECT - DRIVING TO IT"));
      } else if (timedOut || tooFar) {
        motors.setSpeeds(0, 0);
        faceFailed = true;
        proxState = PROX_RETURNING;
        Serial.println(F("OBJECT LOST - RETURNING"));
      } else {
        // faceDir +1 = turn left, -1 = turn right
        motors.setSpeeds(-faceDir * FACE_TURN_SPEED, faceDir * FACE_TURN_SPEED);
      }
      break;
    }

    case PROX_APPROACHING: {
      lineSensors.read(lineSensorValues, QTR_EMITTERS_ON);
      long driven = avgDist() - approachStart;   // encoder steps counted so far
      bool w0 = lineSensorValues[0] < WHITE_THRESHOLD[0];
      bool w1 = lineSensorValues[1] < WHITE_THRESHOLD[1];
      bool w2 = lineSensorValues[2] < WHITE_THRESHOLD[2];
      bool white = WHITE_NEEDS_ALL ? (w0 && w1 && w2) : (w0 || w1 || w2);

      if (white || driven >= APPROACH_MAX_COUNTS) {
        motors.setSpeeds(0, 0);
        resetPIDTo(approachHeading);
        resyncEncoders();
        proxState = PROX_BACKING;
        if (white) {
          ballsCollected++;                      // pushed it all the way to the white: one more collected
          Serial.print(F("BALL "));
          Serial.print(ballsCollected);
          Serial.print('/');
          Serial.println(TOTAL_BALLS);
        } else {
          Serial.println(F("NO WHITE FOUND - NOT COUNTED"));
        }
        Serial.print(F("BACKING "));
        Serial.print(driven);
        Serial.println(F(" counts"));
      } else {
        driveStraight(APPROACH_SPEED);
      }
      break;
    }

    case PROX_BACKING:
      if (avgDist() - approachStart <= 0) {      // back where the drive began
        motors.setSpeeds(0, 0);
        proxState = PROX_RETURNING;
      } else {
        driveStraight(-APPROACH_SPEED);
      }
      break;

    case PROX_RETURNING: {
      float err = heading - targetHeading;       // positive = turned too far left
      if (err > RETURN_TOLERANCE) {
        motors.setSpeeds(FACE_TURN_SPEED, -FACE_TURN_SPEED);    // turn right
      } else if (err < -RETURN_TOLERANCE) {
        motors.setSpeeds(-FACE_TURN_SPEED, FACE_TURN_SPEED);    // turn left
      } else {
        motors.setSpeeds(0, 0);
        if (faceFailed) {
          endProx(true);                         // never found it, don't try again on the same thing
        } else {
          resetPID();
          settleUntil = millis() + PROX_SETTLE_MS;
          proxState = PROX_CHECKING;
        }
      }
      break;
    }

    case PROX_CHECKING: {
      motors.setSpeeds(0, 0);
      if ((int32_t)(millis() - settleUntil) < 0) break;   // let the robot settle first

      bool seen = sideObjectSeen();
      if (seen && objectCycles < MAX_OBJECT_CYCLES) {
        objectCycles++;
        Serial.println(F("ANOTHER OBJECT"));
        startFacing();
      } else {
        endProx(seen);                           // seen here means we hit the cycle limit
        Serial.println(F("PATH CLEAR - CONTINUING"));
      }
      break;
    }

    default:
      break;
  }
  return true;
}

void setup() {
  Serial.begin(9600);
  Wire.begin();

  if (!imu.init()) {
    ledRed(1);
    while (true) {}
  }
  imu.enableDefault();
  imu.configureForTurnSensing();

  uint8_t linePins[] = { SENSOR_DOWN1, SENSOR_DOWN3, SENSOR_DOWN5 };
  lineSensors.init(linePins, NUM_SENSORS);

  uint16_t levels[] = { 4, 15, 32, 55, 85, 120, 170, 230 };
  proxSensors.setBrightnessLevels(levels, 8);

  proxSensors.initThreeSensors();

  if (DEBUG) calibrationMode();   // never returns, the motors stay off

  myPID.SetOutputLimits(-MAX_CORRECTION, MAX_CORRECTION);
  myPID.SetSampleTime(20);
  myPID.SetMode(AUTOMATIC);

  calibrateGyro();             // keep the robot still
  buttonA.waitForButton();
  delay(1000);

  heading = 0;
  targetHeading = 0;
  lastMicros = micros();
  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();
  seqIndex = 0;
  startAction();
}

void loop() {
  updateHeading();
  updateEncoders();
  if (handleProx()) return;       // object sequence running, but the gyro keeps integrating

  if (reversing)
  {
      float error = angleError(heading, targetHeading);

      if (fabs(error) <= TURN_LEAD)
      {
          motors.setSpeeds(0, 0);

          reversing = false;

          heading = targetHeading;
          Setpoint = targetHeading;

          resetPID();
          lastFollowMicros = micros();

          // Skip straight to FOLLOW_LINE
          seqIndex = reverseReturnIndex;   // FOLLOW_LINE

          Serial.print(F("RETURNING TO SEQ "));
          Serial.println(reverseReturnIndex);

          segStart = avgDist();
          lineSeen = false;

          Serial.println(F("REVERSAL COMPLETE"));
      }
      else
      {
          motors.setSpeeds(TURN_SPEED, -TURN_SPEED);
      }

      return;
  }

  lineSensors.read(lineSensorValues, QTR_EMITTERS_ON);
  bool leftDark   = lineSensorValues[0] > LINE_THRESHOLD[0];
  bool middleDark = lineSensorValues[1] > LINE_THRESHOLD[1];
  bool rightDark  = lineSensorValues[2] > LINE_THRESHOLD[2];
  long travelled  = avgDist() - segStart;

  switch (currentAction()) {
    case DRIVE_TO_LINE:
      proxCheck = true;
      driveStraight(BASE_SPEED);
      if (!lineSeen) {
        if (travelled > ARM_COUNTS && (leftDark || middleDark || rightDark)) {
          lineSeen = true;
          segStart = avgDist();            // measure the advance from here
        }
      } else if (travelled >= ADVANCE_COUNTS) {
        nextAction();
      }
      break;

    case FOLLOW_LINE:
      proxCheck = false;

      followLine(leftDark, rightDark);

      // End-of-field border.
      // Only checked while advancing lanes.
      if (travelled > ARM_COUNTS &&
          endBorderSeen(leftDark, middleDark, rightDark))
      {
        reversePattern();
      }
      else if (travelled >= FOLLOW_COUNTS)
      {
        nextAction();
      }
      break;

    case TURN_RIGHT:
      motors.setSpeeds(TURN_SPEED, -TURN_SPEED);
      if (heading <= targetHeading + TURN_LEAD) finishTurn();
      break;

    case TURN_LEFT:
      motors.setSpeeds(-TURN_SPEED, TURN_SPEED);
      if (heading >= targetHeading - TURN_LEAD) finishTurn();
      break;
    
    case ALIGN_BACK:
      alignBack(leftDark, rightDark);
      break;

    // Follow the tape to the home line: a black line across the end of it makes all
    // three sensors dark at once.
    case FOLLOW_HOME:
      proxCheck = false;
      followLine(leftDark, rightDark);
      if (!lineSeen) {
        if (travelled > HOME_ARM_COUNTS && leftDark && middleDark && rightDark) {
          lineSeen = true;
          segStart = avgDist();              // measure the advance from here
        } else if (travelled >= HOME_MAX_COUNTS) {
          nextAction();                      // no home line found, stop anyway
        }
      } else if (travelled >= HOME_ADVANCE_COUNTS) {
        nextAction();
      }
      break;

    case STOP:
      motors.setSpeeds(0, 0);
      ledGreen(1);                           // home, done
      break;
  }
}