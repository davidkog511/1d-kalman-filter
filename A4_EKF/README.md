# Assignment 4: EKF pose estimation (x, y, phi)

Files
- `Assignment4_EKF.ipynb`: the deliverable notebook (model, Jacobians, calibration, simulation of the reference run, tuning check, replay of a real driven run, firmware check). Run top to bottom from this folder.
- `INTERNAL-EKF-StateEstimation/`: Arduino sketch (folder name = .ino name). `state_estimator.cpp` = the EKF, `robot.cpp` = reset, trajectory tracking, QRC outputs.
- `TEAMMATE_PROMPT.md`: full hand-over of what was done and why.
- Data: `data/A4/`, rows in `LOGBOOK.md`.

Key settings (all in the firmware, checked by the notebook): effective wheelbase `L_EFF` = 0.1816 m in `state_estimator.h` (the geometric 0.1660 m under-estimates the real turn, see notebook section 5.1); walls = average of 100 calibrated readings after Button 1 (keep the robot still for 1 s, the filter and Button 0 wait for it); front calibration from A3, lateral calibration from `data/A4/calib_lateral_*`.

Compile: `arduino-cli compile --fqbn arduino:avr:mega --libraries libraries A4_EKF/INTERNAL-EKF-StateEstimation` (the firmware in this folder was compiled and uploaded with the Arduino IDE by Toghrul and ran on the robot; arduino-cli was not run here).

QRoboticsCenter: Button 1 = reset and enable the Kalman filter (press again to disable), Button 0 = drive the reference trajectory (press again to stop). Logged channels: 0..2 = x, y, phi (a posteriori), 3/4 = wheel speeds A/B, 5 = front distance (raw library), 6 = lateral innovation, 7 = lateral distance (raw library), 8/9 = encoder positions, 10 = IMU gyro z [rad/s] (since D5; before: P(y,y)), 11 = S(1,1), 12/13 = wheel speed references, 14 = encoder heading. Only channels 0-11 show up in the CSV with the current QRC set-up.
