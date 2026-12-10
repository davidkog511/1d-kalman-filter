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

Not measured yet: this firmware compiles, but has not run on the robot.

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
