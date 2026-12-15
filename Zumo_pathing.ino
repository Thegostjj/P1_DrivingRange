// ===========================================================================
//  Zumo 32U4 - field-sweeping ball collector
// ===========================================================================
//  What the robot does:
//    1. Drives across a field in a "lawnmower" pattern (lane up, step over, lane back),
//       using the gyro to hold a straight heading and tape lines on the floor as guides.
//    2. While driving, the side proximity sensors watch for objects (balls).
//       When one is seen, the robot turns to face it, pushes it forwards until it
//       reaches the white border, backs up to where it started and carries on.
//    3. Once TOTAL_BALLS balls have been pushed to the white, it leaves the
//       pattern, follows the tape to the home line and stops.
//
//  Main building blocks (in the order they appear below):
//    - Settings / constants          (all the numbers you can tune)
//    - Gyro + encoder helpers        (heading and distance tracking)
//    - Driving helpers               (driveStraight = gyro PID, followLine = small nudges)
//    - Pattern logic                 (SEQUENCE, currentAction, nextAction, ...)
//    - Square-up routine             (alignBack)
//    - Object handling               (handleProx state machine)
//    - setup() and loop()
// ===========================================================================

#include <Wire.h>
#include <Zumo32U4.h>
#include <PID_v1.h>          // PID library, used to keep the robot on its target heading

// ---------- Zumo hardware objects ----------
Zumo32U4Motors motors;
Zumo32U4IMU imu;                       // gyro, used for heading
Zumo32U4Encoders encoders;             // wheel encoders, used for distance
Zumo32U4LineSensors lineSensors;
Zumo32U4ButtonA buttonA;
Zumo32U4ButtonB buttonB;
Zumo32U4ProximitySensors proxSensors;
Zumo32U4Buzzer buzzer;

const bool DEBUG = false;            // true = motors stay off, roll the wheels by hand to calibrate
const bool PROX_DEBUG = false;       // true = print proximity sensor readings to the Serial Monitor
bool DEVIATION_TEST = false;

bool TURN_TEST = true;
bool Turned = false;
const float TURN_TEST_ANGLE = 90.0;   // degrees per button press


// ---------- Line sensors: 0 = far left, 1 = middle, 2 = far right ----------
#define NUM_SENSORS 3
uint16_t lineSensorValues[NUM_SENSORS];   // latest raw readings, filled by lineSensors.read()
// Readings (left / middle / right) from the white -> floor -> black roll-over log:
//   white  ~ 72-80  / 72-80   / 140-148
//   floor  ~ 212-316 / 96-196 / 212-340
//   black  ~ 1136+  / 704-764 / 1016+
// Black = reading ABOVE these values (the middle sensor never gets above ~764 on tape, so one shared 800 missed it).
const uint16_t LINE_THRESHOLD[NUM_SENSORS] = { 1100, 650, 1000 };
// White = reading BELOW these values (lower = more reflective).
const uint16_t WHITE_THRESHOLD[NUM_SENSORS] = { 620, 320, 590 };
const bool WHITE_NEEDS_ALL = false;   // false = any sensor on white counts as the border, true = all three must be on white

// ---------- Proximity sensors ----------
const int Prox_Limit[2] = { 6, 5 };                // side sensor sum (both LED sides) at or above this = object
const uint32_t PROX_COOLDOWN_MS = 1500;  // only used if an object is still there after MAX_OBJECT_CYCLES

// Turning to face an object
const int      FACE_MIN_SUM     = 7;     // front sensor sum needed to count as "seeing" the object
const int      FACE_TOLERANCE   = 1;     // front left/right LED counts may differ by this much = facing it
const int      FACE_TURN_SPEED  = 100;    // keep it slow so the front sensor doesn't skip past the object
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

// The object-handling state machine (see handleProx() for what each state does)
enum ProxState { PROX_IDLE, PROX_FACING, PROX_APPROACHING, PROX_BACKING, PROX_RETURNING, PROX_CHECKING };
ProxState proxState = PROX_IDLE;
int faceDir = 0;                         // +1 = object on the left, -1 = on the right
bool faceFailed = false;                 // true if the object was never found while turning
uint32_t faceStartMs = 0;                // when the turn towards the object began (for the timeout)
float faceStartHeading = 0;              // heading when the turn towards the object began
uint32_t settleUntil = 0;                // time when the robot has stood still long enough to re-check
float approachHeading = 0;               // heading held while driving to the object and back
long approachStart = 0;                  // encoder average where the drive to the object began
uint8_t objectCycles = 0;                // how many objects have been handled in a row
uint32_t proxIgnoreUntil = 0;            // don't trigger on objects before this time (cooldown)
bool proxArmed = true;                   // after a stubborn object, the sides must clear before triggering again
bool proxCheck = true;                   // true = object detection is on (only while driving to the line)
uint32_t lastProxPrint = 0;              // rate limiter for the PROX_DEBUG printing
const long PAST_WHITE_COUNTS = 370;   // keep driving this far after first seeing white (~5 cm)

bool  whiteReached = false;           // true once white has been seen during this approach
long  whiteDist = 0;                  // encoder average at the moment white was first seen

// ---------- Speeds ----------
const int BASE_SPEED = 120;          // 0-400, normal driving speed
const int TURN_SPEED = 100;          // speed of the wheels when turning on the spot
const int MAX_CORRECTION = 100;      // largest speed difference the PID may add/subtract

// ---------- Pattern distances, in encoder counts (tune these) ----------
const long ARM_COUNTS     = 300;     // after a turn, ignore the line for this long
const long ADVANCE_COUNTS = 300;     // roll forward after seeing the line so the wheels are over it
const long FOLLOW_COUNTS  =  1621;     // how far to follow the line before turning back (22 cm based on encoder counts.)

// ---------- Turning ----------
const float TURN_LEAD = 5.0;         // stop turning this many degrees early (coasting)

// ---------- Line following (small nudges of the target heading) ----------
// The robot does not steer directly off the sensors. Instead, a side sensor that sees tape
// slowly rotates the PID's Setpoint a few degrees towards the tape, and the gyro PID does the steering.
const float NUDGE_RATE = 30.0;       // deg/s the target heading rotates while a side sensor sees the tape
const float MAX_NUDGE  = 6.0;        // never aim more than this far from the lane direction
uint32_t lastFollowMicros = 0;       // time of the previous followLine() call, to get dt

// ---------- Gyro / PID ----------
const float HEADING_LIMIT = 3.0;     // degrees before forced correction
const int FORCED_CORRECTION = 60;    // minimum correction used once the heading error exceeds HEADING_LIMIT

const float GYRO_SCALE = 0.07;       // deg/s per raw unit at 2000 dps
float gyroOffset = 0;                // average gyro reading while standing still (drift to subtract)
float heading = 0;                   // positive = turned left
uint32_t lastMicros = 0;             // time of the previous gyro reading, to get dt

double Setpoint = 0, Input = 0, Output = 0;   // PID: wanted heading, measured heading, correction out
double Kp = 4, Ki = 10, Kd = 2;
PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);

// ---------- Encoders ----------
long distLeft = 0, distRight = 0;    // running totals, counts
long lastDistLeft = 0, lastDistRight = 0;   // totals at the last trim update (to get the change since then)
float trim = 0;                      // learned left/right motor mismatch
const float KTRIM = 0.2;             // how fast the trim learns
const float TRIM_MAX = 30;           // trim is never allowed to grow beyond +/- this

// ---------- Squaring up against the tape border ----------
const int   ALIGN_SPEED      = 100;    // wheel speed while squaring up, keep it slow
const long  ALIGN_MAX_COUNTS = 1000;   // per wheel (~4 cm): give up on that side if its edge isn't found within this
const uint8_t ALIGN_CONFIRM  = 2;     // a sensor must see the edge this many samples in a row

bool alignInit = false;              // false = alignBack() has not yet recorded its starting state
bool alignStartDark[2];              // [0] = left sensor, [1] = right sensor: was it on the tape when we began?
bool alignDone[2];                   // this side is finished (edge found, or gave up)
bool alignFound[2];                  // this side really found the edge
uint8_t alignSeen[2];                // samples in a row that the edge has been seen
long alignStartDist[2];              // wheel encoder totals when we began

// ---------- Charge readings ------------
const uint16_t MAX_SAMPLES = 300;          // 300 s at 1 Hz
const uint16_t SAMPLE_INTERVAL_MS = 1000;

uint16_t samples[MAX_SAMPLES];
uint16_t sampleCount = 0;
uint32_t lastSample = 0;

// ---------- The pattern ----------
// Every step of the route is one of these actions.
//   DRIVE_TO_LINE  drive straight until the tape is reached
//   TURN_RIGHT     turn 90 degrees right (gyro)
//   TURN_LEFT      turn 90 degrees left (gyro)
//   FOLLOW_LINE    follow the tape for FOLLOW_COUNTS (the step over to the next lane)
//   ALIGN_BACK     square up against the tape edge with the two side sensors
//   FOLLOW_HOME    follow the tape until the home line is reached
//   STOP           finished
enum Action { DRIVE_TO_LINE, TURN_RIGHT, TURN_LEFT,  FOLLOW_LINE,  ALIGN_BACK,  FOLLOW_HOME,  STOP };

// One full "S" of the pattern: a lane, a step to the right, then a lane and a step to the left.
// When the end of the list is reached it wraps around to the start (see nextAction()).
const Action SEQUENCE[] = {
  DRIVE_TO_LINE, ALIGN_BACK, TURN_RIGHT,  FOLLOW_LINE, TURN_RIGHT,  ALIGN_BACK,
  DRIVE_TO_LINE, ALIGN_BACK, TURN_LEFT, FOLLOW_LINE, TURN_LEFT, ALIGN_BACK
};

const uint8_t SEQ_LEN = sizeof(SEQUENCE) / sizeof(SEQUENCE[0]);
uint8_t seqIndex = 0;                // which entry of SEQUENCE we are on

bool reverseRun = false;             // true = pattern is mirrored (left/right swapped) after hitting the end border
bool reversing = false;              // true while the robot is doing its 180 degree turn at the end border

uint8_t reverseReturnIndex = 0;      // SEQUENCE entry to continue from after the 180 degree turn


// Used instead of SEQUENCE once all balls are collected: turn right at the tape on the
// start side, follow it to the home line (a black line across the end of it), then stop.
// (Note: the old comment here said "turn left"; the actual first action is TURN_RIGHT.)
const Action HOME_SEQUENCE[] = { TURN_RIGHT, FOLLOW_HOME, STOP };
const uint8_t HOME_LEN = sizeof(HOME_SEQUENCE) / sizeof(HOME_SEQUENCE[0]);
uint8_t homeIndex = 0;               // which entry of HOME_SEQUENCE we are on

// ---------- Collecting balls / going home ----------
const uint8_t TOTAL_BALLS = 4;        // how many balls there are to collect (set this to your number!)
uint8_t ballsCollected = 0;
bool goingHome = false;               // true once all balls are in and we've left the pattern
const long HOME_ARM_COUNTS     = 300;   // after turning, ignore the home line for this long
const long HOME_ADVANCE_COUNTS = 300;   // roll forward after seeing the home line so the wheels are on it
const long HOME_MAX_COUNTS     = 5000;  // stop anyway if no home line is found by now (tune)
float targetHeading = 0;             // ideal direction of the current lane (absolute, degrees)
long segStart = 0;                   // encoder average at the start of the current action
bool lineSeen = false;               // true once the line has been seen in the current action

// Forward declarations (these are used above their definition)
void resetPID();                     // defined further down
void resetPIDTo(float sp);

// ---------------------------------------------------------------------------
//  Gyro and encoder helpers
// ---------------------------------------------------------------------------

// Measures how much the gyro reads while standing still, so that value can be
// subtracted later. The robot must not be moved while the yellow LED is on.
void calibrateGyro() {
  ledYellow(1);
  long total = 0;
  for (uint16_t i = 0; i < 1024; i++) {
    while (!imu.gyroDataReady()) {}      // wait for a fresh sample
    imu.readGyro();
    total += imu.g.z;
  }
  gyroOffset = total / 1024.0;           // average = the gyro's resting offset
  ledYellow(0);
}

// Integrates the gyro's turn rate over time to keep `heading` (degrees) up to date.
// Must be called as often as possible, otherwise turning is missed.
void updateHeading() {
  if (!imu.gyroDataReady()) return;
  imu.readGyro();

  uint32_t now = micros();
  float dt = (now - lastMicros) / 1000000.0;   // seconds since the last reading
  lastMicros = now;

  float rate = (imu.g.z - gyroOffset) * GYRO_SCALE;   // degrees per second
  heading += rate * dt;                                // degrees turned since last time
}

// Adds the encoder counts since the last call to the running wheel totals.
void updateEncoders() {
  distLeft  += encoders.getCountsAndResetLeft();
  distRight += encoders.getCountsAndResetRight();
}

// Average distance of both wheels = how far the robot has driven (counts).
long avgDist() {
  return (distLeft + distRight) / 2;
}

// Marks "now" as the starting point for the next trim calculation in driveStraight().
void resyncEncoders() {
  lastDistLeft = distLeft;
  lastDistRight = distRight;
}

// Difference a - b between two angles, wrapped into the range (-180, 180].
// Needed so that e.g. 179 and -179 degrees are seen as 2 degrees apart, not 358.
float angleError(float a, float b)
{
    float e = a - b;

    while (e > 180.0) e -= 360.0;
    while (e <= -180.0) e += 360.0;

    return e;
}

// ---------------------------------------------------------------------------
//  Object detection and driving
// ---------------------------------------------------------------------------

// Reads the side sensors. Returns true if one of them sees an object, and sets
// faceDir to the side with the stronger reading (+1 = left, -1 = right).
bool sideObjectSeen() {
  proxSensors.read();
  // Each side is the sum of its reading with the left LEDs and with the right LEDs
  int leftSide  = proxSensors.countsLeftWithLeftLeds()  + proxSensors.countsLeftWithRightLeds();
  int rightSide = proxSensors.countsRightWithLeftLeds() + proxSensors.countsRightWithRightLeds();

  // Optional live printout (max 10 times per second)
  if (PROX_DEBUG && millis() - lastProxPrint >= 100) {
    lastProxPrint = millis();
    int frontSum = proxSensors.countsFrontWithLeftLeds() + proxSensors.countsFrontWithRightLeds();
    Serial.print(F("L=")); Serial.print(leftSide);
    Serial.print(F(" F=")); Serial.print(frontSum);
    Serial.print(F(" R=")); Serial.println(rightSide);
  }

  if (leftSide >= Prox_Limit[0] || rightSide >= Prox_Limit[1]) {
    faceDir = (leftSide > rightSide) ? +1 : -1;
    return true;
  }
  return false;
}

// Starts the "turn to face the object" step of the object sequence.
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
  if (proxState != PROX_IDLE) return;          // already busy with an object
  if (millis() < proxIgnoreUntil) return;      // still in the cooldown after a stubborn object

  bool seen = sideObjectSeen();

  // After a stubborn object, wait until the sides are clear before we can trigger again
  if (!proxArmed) {
    if (!seen) proxArmed = true;
    return;
  }

  if (seen) {
    objectCycles = 1;                          // this is the first object of a possible series
    startFacing();
  }
}

// Gyro PID holds Setpoint. The encoders learn the motors' built-in left/right
// mismatch (trim) while the robot is going straight, so the PID has less to fix.
// baseSpeed is negative when driving backwards.
// Call this every loop() while driving; it only updates the motors when the PID has a new result.
void driveStraight(int baseSpeed) {
  bool forwards = baseSpeed > 0;
  Input = heading;
  if (myPID.Compute()) {                       // true when a new PID sample is ready (every 20 ms)
    double error = heading - Setpoint;         // positive = pointing too far left
    double correction = Output;

    // How far each wheel travelled since the last update
    long dL = distLeft - lastDistLeft;  
    long dR = distRight - lastDistRight;
    resyncEncoders();
    if (forwards && fabs(Output) < 15) {   // only learn while actually going straight forwards
      trim += KTRIM * (dL - dR);           // left wheel moved more -> slow the left one down
      trim = constrain(trim, -TRIM_MAX, TRIM_MAX);
    }
    correction += forwards ? trim : -trim; // the mismatch works the other way round in reverse

    // If the heading is badly off, make sure the correction is at least FORCED_CORRECTION
    // in the right direction (the PID alone can be too gentle).
    if (fabs(error) > HEADING_LIMIT) {
      if (error > 0) correction = min(correction, (double)-FORCED_CORRECTION);
      else           correction = max(correction, (double)FORCED_CORRECTION);
    }

    // Positive correction = slow the left wheel / speed up the right = steer left
    int left  = constrain(baseSpeed - (int)correction, -400, 400);
    int right = constrain(baseSpeed + (int)correction, -400, 400);
    motors.setSpeeds(left, right);
  }

  // Only look for objects while driving forwards, and only when proxCheck is on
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
  if (dt > 0.05) dt = 0.05;            // ignore long gaps (e.g. after a pause) so the nudge can't jump

  int dir = 0;
  if (leftDark && !rightDark)      dir = +1;   // steer left
  else if (rightDark && !leftDark) dir = -1;   // steer right

  if (dir != 0) {
    Setpoint += dir * NUDGE_RATE * dt;
    // Never drift more than MAX_NUDGE away from the lane direction
    Setpoint = constrain(Setpoint, targetHeading - MAX_NUDGE, targetHeading + MAX_NUDGE);
  }
  driveStraight(BASE_SPEED);
}

// ---------------------------------------------------------------------------
//  Pattern logic
// ---------------------------------------------------------------------------

// The action we are on: from the normal pattern, or from the way home.
// When the pattern is reversed (after hitting the end border) left and right turns are swapped.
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

// The end-of-field border is a black line across the lane: all three sensors dark at once.
bool endBorderSeen(bool leftDark, bool middleDark, bool rightDark)
{
  return leftDark && middleDark && rightDark;
}

// Called when the end border is found: turn the robot around 180 degrees and run the
// pattern mirrored, so it sweeps back over the field the other way.
void reversePattern()
{
  motors.setSpeeds(0, 0);

  reverseReturnIndex = seqIndex;       // continue from the same step once turned around

  Serial.print(F("REVERSING FROM SEQ "));
  Serial.println(seqIndex);

  reverseRun = !reverseRun;            // mirror the pattern (or un-mirror it)

  targetHeading += 180.0;              // new lane direction is the opposite one

  // Keep the heading within (-180, 180]
  while (targetHeading > 180.0) targetHeading -= 360.0;
  while (targetHeading <= -180.0) targetHeading += 360.0;

  reversing = true;                    // loop() now does the 180 degree turn

  Serial.println(F("END BORDER DETECTED - REVERSING"));
}

// Sets everything up for the action that is now current: new target heading
// (for turns), fresh distance reference and cleared flags.
void startAction() {
  uint8_t a = currentAction();
  if (a == TURN_RIGHT) targetHeading -= 90;    // absolute heading, so turn errors never add up
  if (a == TURN_LEFT)  targetHeading += 90;
  Setpoint = targetHeading;
  segStart = avgDist();            // distances in this action are measured from here
  lineSeen = false;
  resyncEncoders();
  lastFollowMicros = micros();
  alignInit = false;               // let alignBack() record its starting state again

  // Status printout for debugging
  Serial.print(F("seq="));
  Serial.print(seqIndex);

  Serial.print(F(" reverse="));
  Serial.print(reverseRun);

  Serial.print(F(" action="));
  Serial.print(currentAction());

  Serial.print(F(" target="));
  Serial.println(targetHeading);
}

// Moves on to the next action in the pattern (or in the way home).
void nextAction() {
  if (goingHome) {
    if (homeIndex < HOME_LEN - 1) homeIndex++;   // stays on the last entry (STOP)
  } else {
    seqIndex = (seqIndex + 1) % SEQ_LEN;         // wrap around at the end of SEQUENCE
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

// Restarts the PID with a new wanted heading and clears its old state,
// so there is no leftover "wind-up" from before.
void resetPIDTo(float sp) {
  Setpoint = sp;
  Output = 0;
  myPID.SetMode(MANUAL);       // switching off and on again resets the PID's internal sums
  myPID.SetMode(AUTOMATIC);
}

// Same, but aims at the current lane direction.
void resetPID() {
  resetPIDTo(targetHeading);
}

// A turn is done: reset the PID to the new heading and go on.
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

    // Print five times per second: encoder counts, then the three line sensor values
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

// ---------------------------------------------------------------------------
//  Squaring up against the tape
// ---------------------------------------------------------------------------

// Square the robot up to the FRONT edge of the tape (the edge you meet first when backing up
// towards it), using the two side sensors, each driving its own wheel.
//   - a sensor that starts on the floor (in front of the tape): its wheel goes BACK until the sensor sees tape
//   - a sensor that starts on the tape (the turn left us skewed): its wheel goes FORWARD until it sees floor
// Either way both sides end on the SAME edge of the tape, so the robot can never finish with one sensor
// on each side of the tape. The middle sensor isn't needed: if both sides are on the edge, it is square.
// The gyro heading is only reset if the edge was really found on both sides and the result is plausible.
void alignBack(bool leftDark, bool rightDark) {
  bool dark[2] = { leftDark, rightDark };        // index 0 = left side, 1 = right side
  long dist[2] = { distLeft, distRight };

  // First call in this action: remember where each side started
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

  int speed[2] = { 0, 0 };                       // wheel speeds to use this round

  for (uint8_t i = 0; i < 2; i++) {
    if (alignDone[i]) continue;                  // this wheel is finished, keep it stopped

    bool atEdge = (dark[i] != alignStartDark[i]);  // state flipped = reached the front edge
    alignSeen[i] = atEdge ? alignSeen[i] + 1 : 0;  // must be seen several samples in a row (filters noise)

    if (alignSeen[i] >= ALIGN_CONFIRM) {
      // Edge confirmed on this side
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
      // Keep moving: forward if we started on the tape, backward if we started on the floor
      speed[i] = alignStartDark[i] ? ALIGN_SPEED : -ALIGN_SPEED;
    }
  }

  // Both sides finished (found or given up)
  if (alignDone[0] && alignDone[1]) {

    motors.setSpeeds(0, 0);

    if (alignFound[0] && alignFound[1]) {

      float fix = heading - targetHeading;       // how much the gyro had drifted

      Serial.print(F("ALIGN CORRECTING "));
      Serial.println(fix);

      // Tape is the ground truth.
      heading = targetHeading;                   // wipe out any accumulated gyro drift
    }
    else {
      Serial.println(F("ALIGN FAILED - keeping gyro heading"));
    }

    resetPID();

    // Optional advance after alignment: drive forward a short, fixed distance (blocking loop)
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

// ---------------------------------------------------------------------------
//  Object handling
// ---------------------------------------------------------------------------

// Hands control back to the normal pattern.
// objectStillThere = true if something is still beside us (don't retrigger on it at once).
void endProx(bool objectStillThere) {
  motors.setSpeeds(0, 0);
  ledGreen(0);
  resetPID();                                    // Setpoint = lane direction again
  resyncEncoders();                              // don't let the manoeuvre count as trim data
  lastFollowMicros = micros();
  proxArmed = !objectStillThere;                 // if it is still there, wait for the sides to clear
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
    // ---- Turn on the spot until the front sensor sees the object straight ahead ----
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
        // Lock onto this direction and start driving towards the object
        motors.setSpeeds(0, 0);
        approachHeading = heading;               // drive straight along the way we are facing
        resetPIDTo(approachHeading);
        approachStart = avgDist();               // remember where the drive began
        whiteReached = false;
        resyncEncoders();
        buzzer.play("c");
        buttonA.waitForButton(); 
        lastMicros = micros();
        proxState = PROX_APPROACHING;
        Serial.println(F("FACING OBJECT - DRIVING TO IT"));
      } else if (timedOut || tooFar) {
        // Lost it: give up and turn back to the lane direction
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

    // ---- Push the object forwards until the white border is reached ----
    case PROX_APPROACHING: {
      lineSensors.read(lineSensorValues, QTR_EMITTERS_ON);
      long driven = avgDist() - approachStart;
      bool w0 = lineSensorValues[0] < WHITE_THRESHOLD[0];
      bool w1 = lineSensorValues[1] < WHITE_THRESHOLD[1];
      bool w2 = lineSensorValues[2] < WHITE_THRESHOLD[2];
      bool white = WHITE_NEEDS_ALL ? (w0 && w1 && w2) : (w0 || w1 || w2);

      // Latch the first moment white is seen, then keep going a bit further
      if (!whiteReached && white) {
        whiteReached = true;
        whiteDist = avgDist();
      }
      bool pastWhite = whiteReached && (avgDist() - whiteDist >= PAST_WHITE_COUNTS);

      if (pastWhite || driven >= APPROACH_MAX_COUNTS) {
        motors.setSpeeds(0, 0);
        resetPIDTo(approachHeading);
        resyncEncoders();
        proxState = PROX_BACKING;
        if (whiteReached) {
          ballsCollected++;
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

    // ---- Reverse back to where the drive to the object began ----
    case PROX_BACKING:
      if (avgDist() - approachStart <= 0) {      // back where the drive began
        motors.setSpeeds(0, 0);
        proxState = PROX_RETURNING;
      } else {
        driveStraight(-APPROACH_SPEED);
      }
      break;

    // ---- Turn back to the lane direction ----
    case PROX_RETURNING: {
      float err = heading - targetHeading;       // positive = turned too far left
      if (err > RETURN_TOLERANCE) {
        motors.setSpeeds(FACE_TURN_SPEED, -FACE_TURN_SPEED);    // turn right
      } else if (err < -RETURN_TOLERANCE) {
        motors.setSpeeds(-FACE_TURN_SPEED, FACE_TURN_SPEED);    // turn left
      } else {
        // Back on the lane direction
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

    // ---- Stand still briefly, then look for another object ----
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


void startLogging() {
  sampleCount = 0;
  lastSample = millis();
  samples[sampleCount++] = readBatteryMillivolts();   // rest voltage before run
}

// Call this as often as possible from loop() or your control code
void logBattery() {
  if (sampleCount < MAX_SAMPLES && millis() - lastSample >= SAMPLE_INTERVAL_MS) {
    lastSample += SAMPLE_INTERVAL_MS;
    samples[sampleCount++] = readBatteryMillivolts();
  }
}

void dumpLog() {
  while (!Serial) {}                       // wait until the serial monitor is open
  Serial.println(F("t_s,battery_mV"));
  for (uint16_t i = 0; i < sampleCount; i++) {
    Serial.print(i * (SAMPLE_INTERVAL_MS / 1000));
    Serial.print(',');
    Serial.println(samples[i]);
  }
}



// ---------------------------------------------------------------------------
//  Arduino entry points
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(9600);
  Wire.begin();

  // Start the gyro; if it fails, light the red LED and halt
  if (!imu.init()) {
    ledRed(1);
    while (true) {}
  }
  imu.enableDefault();
  imu.configureForTurnSensing();

  // Use the three line sensors on the front: DOWN1 (left), DOWN3 (middle), DOWN5 (right)
  uint8_t linePins[] = { SENSOR_DOWN1, SENSOR_DOWN3, SENSOR_DOWN5 };
  lineSensors.init(linePins, NUM_SENSORS);

  // Brightness levels the proximity sensors step through when measuring
  uint16_t levels[] = { 4, 15, 32, 55, 85, 120, 170, 230 };
  proxSensors.setBrightnessLevels(levels, 8);

  proxSensors.initThreeSensors();   // front + left + right proximity sensors

  if (DEBUG) calibrationMode();   // never returns, the motors stay off

  // PID setup: output limited to +/- MAX_CORRECTION, recalculated every 20 ms
  myPID.SetOutputLimits(-MAX_CORRECTION, MAX_CORRECTION);
  myPID.SetSampleTime(20);
  myPID.SetMode(AUTOMATIC);

  calibrateGyro();             // keep the robot still
  buttonA.waitForButton();     // place the robot on the start spot, then press A
  delay(1000);

  startLogging();

  // Start state: facing "forward" = heading 0
  heading = 0;
  targetHeading = 0;
  lastMicros = micros();
  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();
  seqIndex = 0;
  startAction();
}

uint32_t lastPrint = 0;

void loop() {
  // These two must run every loop so heading and distance are always up to date
  updateHeading();
  updateEncoders();
  logBattery();

  if (handleProx()) return;       // object sequence running, but the gyro keeps integrating

  if (DEVIATION_TEST) {
    proxCheck = false;                    // don't let the proximity sensors interrupt the test

    for (int i = 0; i < 5896; i++) {      // i was uninitialised before
      updateHeading();                    // the gyro/encoders must keep updating,
      updateEncoders();                   // otherwise driveStraight() has nothing to work with
      driveStraight(BASE_SPEED);
    }

    DEVIATION_TEST = false;                 // run the test only once
    goingHome = true;                     // makes currentAction() read from HOME_SEQUENCE
    homeIndex = HOME_LEN - 1;             // last entry = STOP
  }

  if (TURN_TEST) {
    proxCheck = false;
    Serial.println("Begining turn test.");

    while(Turned == false){
      if (buttonA.getSingleDebouncedPress()) {            // A = left
        targetHeading += TURN_TEST_ANGLE;

        // same logic as case TURN_LEFT
        motors.setSpeeds(-TURN_SPEED, TURN_SPEED);
        while (heading < targetHeading - TURN_LEAD) {
          updateHeading();
        }
        motors.setSpeeds(0, 0);

        // let it coast, keep reading the gyro so we see where it really ends up
        uint32_t t = millis();
        while (millis() - t < 400) updateHeading();

        Serial.print("LEFT  target: ");  Serial.print(targetHeading);
        Serial.print("  actual: ");      Serial.print(heading);
        Serial.print("  error: ");       Serial.println(heading - targetHeading);

        Turned = true;
      }

      if (buttonB.getSingleDebouncedPress()) {            // B = right
        targetHeading -= TURN_TEST_ANGLE;

        // same logic as case TURN_RIGHT
        motors.setSpeeds(TURN_SPEED, -TURN_SPEED);
        while (heading > targetHeading + TURN_LEAD) {
          updateHeading();
        }
        motors.setSpeeds(0, 0);

        uint32_t t = millis();
        while (millis() - t < 400) updateHeading();

        Serial.print("RIGHT target: ");  Serial.print(targetHeading);
        Serial.print("  actual: ");      Serial.print(heading);
        Serial.print("  error: ");       Serial.println(heading - targetHeading);

        Turned = true;
      }
    }

    if (Turned == true) {            // C = end the test
      TURN_TEST = false;
      goingHome = true;
      homeIndex = HOME_LEN - 1;
      Turned = false;
    }
}

  // ---- 180 degree turn after hitting the end border ----
  if (reversing)
  {
      float error = angleError(heading, targetHeading);

      if (fabs(error) <= TURN_LEAD)
      {
          // Turned (almost) all the way round: stop and resume the pattern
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
          motors.setSpeeds(TURN_SPEED, -TURN_SPEED);   // keep turning (right) on the spot
      }

      return;
  }

  // ---- Read the line sensors once per loop and work out what they see ----
  lineSensors.read(lineSensorValues, QTR_EMITTERS_ON);
  bool leftDark   = lineSensorValues[0] > LINE_THRESHOLD[0];
  bool middleDark = lineSensorValues[1] > LINE_THRESHOLD[1];
  bool rightDark  = lineSensorValues[2] > LINE_THRESHOLD[2];
  long travelled  = avgDist() - segStart;   // counts driven since the current action began

  /*if (millis() - lastPrint >= 200) {
      lastPrint = millis();
      lineSensors.read(lineSensorValues, QTR_EMITTERS_ON);

      Serial.print(F("left: "));   Serial.print(distLeft);
      Serial.print(F("  right: ")); Serial.print(distRight);
      Serial.print(F("  avg: "));   Serial.print(avgDist());
      Serial.print(F("  | line: "));
      Serial.print(lineSensorValues[0]); Serial.print(' ');
      Serial.print(lineSensorValues[1]); Serial.print(' ');
      Serial.println(lineSensorValues[2]);
    }*/

  // ---- Do whatever the current action says ----
  switch (currentAction()) {
    // Drive straight until the tape is found, then roll a bit further so the wheels are over it
    case DRIVE_TO_LINE:
      proxCheck = true;                    // objects are only looked for in this action
      driveStraight(BASE_SPEED);
      if (!lineSeen) {
        // ignore the line for the first ARM_COUNTS so the old line behind us isn't picked up
        if (travelled > ARM_COUNTS && (leftDark || middleDark || rightDark)) {
          lineSeen = true;
          segStart = avgDist();            // measure the advance from here
        }
      } else if (travelled >= ADVANCE_COUNTS) {
        nextAction();
      }
      break;

    // Follow the tape sideways for FOLLOW_COUNTS (the step over to the next lane)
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

    // Turn on the spot until the heading is within TURN_LEAD of the target (it coasts the rest)
    case TURN_RIGHT:
      motors.setSpeeds(TURN_SPEED, -TURN_SPEED);
      if (heading <= targetHeading + TURN_LEAD) finishTurn();
      break;

    case TURN_LEFT:
      motors.setSpeeds(-TURN_SPEED, TURN_SPEED);
      if (heading >= targetHeading - TURN_LEAD) finishTurn();
      break;
    
    // Square up against the tape edge (calls nextAction() itself when done)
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

    // Finished: motors off, green LED on
    case STOP:
      motors.setSpeeds(0, 0);
      ledGreen(1);                           // home, done
      if (buttonB.getSingleDebouncedPress()) {
        dumpLog();
      }
      break;
  }
}
