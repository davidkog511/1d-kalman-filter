# Assignment 4: EKF pose estimation (x, y, phi)

Files
- `Assignment4_EKF.ipynb`: the deliverable notebook (model, calibration, simulation, replay of the real runs, firmware check). Run top to bottom from this folder.
- `INTERNAL-EKF-StateEstimation/`: Arduino sketch (folder name = .ino name). `state_estimator.cpp` = the EKF, `robot.cpp` = reset, trajectory tracking, QRC outputs.
- **`ROBOT_TESTS.md`: what to measure on the robot next.** `check_run.py`: quick check of one recorded run.
- `TEAMMATE_PROMPT.md`: hand-over of what was done and why.
- Data: `data/A4/`, rows in `LOGBOOK.md`.

Key settings (in the firmware, checked by the notebook)
- Effective wheelbase `L_EFF` = 0.1816 m and sensor positions `ALPHA`, `BETA`, `GAMMA` in `state_estimator.h`.
- One sensor corrects every 5 samples, front and lateral in turn (`N_CORR` = 10), so the loop stays at 10 ms.
- R = ADC noise (Assignment 3) plus a 2 mm floor. P0 = (5 mm)^2, (5 mm)^2, (0.05 rad)^2.
- Walls = average of 100 calibrated readings after Button 1. Keep the robot still for 1 s; the filter and Button 0 wait for it.
- Lateral calibration from `data/A4/calib_lateral_*`. Front calibration: an early A3 fit, not the final A3 curve. Both are to be checked with the new recordings.

Status: the sketch compiles with arduino-cli (55 408 bytes flash, 2 221 bytes RAM). Run D7 (`data/A4/D_driven_run7_test.csv`) used this firmware except the sensor positions: ALPHA, BETA, GAMMA were then 80, 65, 70 mm; the corrected 70, 74.5, 65 mm (ruler, 2026-12-10) were checked in the replay only, not on the robot. D7: loop 10.00 ms, distance 0.281 m, encoder heading -90.0 deg, end pose (0.151, -0.143) m, -88.2 deg (gyro -88.1 deg), no ruler measurement of the end pose.

Compile: `arduino-cli compile --fqbn arduino:avr:mega --libraries libraries A4_EKF/INTERNAL-EKF-StateEstimation`

QRoboticsCenter: Button 1 = reset and enable the Kalman filter (press again to disable), Button 0 = drive the reference trajectory (press again to stop).

| Channel | Content |
|---|---|
| 0, 1, 2 | x [m], y [m], phi [rad], a posteriori |
| 3, 4 | wheel speed A, B [rad/s] |
| 5, 7 | front, lateral distance [m], library reading |
| 6, 11 | lateral innovation [m] and its variance [m^2]; 0 in the samples without a lateral correction |
| 8, 9 | encoder position A, B [rad] |
| 10 | gyro z [rad/s] (since D5; before: P(y,y)) |
| 12, 13, 14 | wheel speed references, encoder heading (not in the CSV, QRC saves 0-11) |
