# P1_DrivingRange

This project runs a Pololu Zumo32U4 as a self-guided ball collector on a driving range. The robot follows a programmed route using its gyroscope and wheel encoders, detects small balls with its proximity sensors, and handles each object before continuing along its route.

Tape is used as a border reference for the robot to align against and recalibrate its heading. It is not required as a guide along the route: while driving, the Zumo uses gyro heading and encoder counts to stay on its programmed path.

## Main program

[`Zumo_pathing.ino`](Zumo_pathing.ino) is the main and current implementation.

It uses:

- The gyroscope and PID control to measure turns and hold the programmed heading.
- Wheel encoders to track travel distances, including object approaches and reversing.
- Three downward-facing line sensors to detect tape borders for alignment and white floor areas during object approaches.
- Three proximity-sensor groups to locate objects on the left or right and turn toward them.
- A repeating action sequence to drive the programmed route, make turns, and align against the tape border as a reference.
- Motor trim to compensate for small differences between the left and right wheels.

### Object handling

When a side proximity sensor detects an object, the main sketch:

1. Determines which side detected it.
2. Turns toward the object until the front proximity sensors centre it.
3. Drives forward until a white floor area or an encoder limit is reached.
4. Drives back by the same encoder distance.
5. Returns to the heading of the current lane.
6. Checks again for additional nearby objects before continuing the route.

The `DEBUG` setting in `Zumo_pathing.ino` can disable the motors for encoder and line-sensor calibration.

## Earlier sketch

[`Follow_line.ino`](Follow_line.ino) is an earlier line-following implementation. It uses five line sensors, a gyroscope, PID control, and a small state machine to follow and turn around a black tape line.

It was created as a skeleton for another project and is retained for reference. It is not the main sketch for P1_DrivingRange; use `Zumo_pathing.ino` for the driving-range behaviour.

## Dependencies

- Pololu Zumo32U4 Arduino library
- Brett Beauregard's `PID_v1` library

Both libraries are available through the Arduino IDE Library Manager.

## Hardware

- Pololu Zumo32U4
- Zumo32U4 line sensors
- Zumo32U4 proximity sensors
- Zumo32U4 onboard IMU and encoders

## Uploading and running

1. Open `Zumo_pathing.ino` in the Arduino IDE.
2. Install the Zumo32U4 and `PID_v1` libraries.
3. Select the board and port for the Zumo32U4.
4. Upload the sketch.
5. Place the Zumo at its starting position and wait for gyro calibration.
6. Press button A to start the programmed sequence.

The encoder distances and sensor thresholds in `Zumo_pathing.ino` may need tuning for the route, border location, and floor surface.
