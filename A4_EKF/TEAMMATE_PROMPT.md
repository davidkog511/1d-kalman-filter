# Hand-over prompt: Assignment 4 (EKF) — everything done so far

Paste this into your Claude Code session (or just read it). State: 2026-12-10, corrected by David's session (control loop, schedule, R model, explanations; the new firmware has not run on the robot yet, see `ROBOT_TESTS.md`). The numbers come from the recordings in `data/A4/` and the notebook `A4_EKF/Assignment4_EKF.ipynb`. Read the code before answering; do not answer from this text alone.

## The task
Assignment 4: extended Kalman filter for the pose x = [x, y, phi] of the MECOtron in a world frame, simulated in a notebook and run on the robot (`robot.cpp`, `state_estimator.cpp`). Test trajectory: the swivel reference of `libraries/control-theory/data_swivel.h` (1405 samples at 10 ms = 14.05 s, v = 0.02 m/s, 10.5 cm straight, 90 deg right turn of radius 4.5 cm with omega = -0.445 rad/s from t = 5.26 to 8.78 s, 10.5 cm straight; reference end at about (+0.15, -0.15) m, phi = -90 deg). Deliverables (Arduino code + notebooks) go to Toledo at least 24 h before the oral defence, so every design choice must be explainable.

## Model (firmware = notebook)
- Wheels: A = left, B = right. v = R (wA + wB)/2, omega = R (wB - wA)/L_EFF. Right turn: wA > wB, phi negative. R_WHEEL = 0.0325 m, geometric WHEELBASE 0.1660 m (the template's b = 0.073 is wrong), **effective wheelbase L_EFF = 0.1816 m for the yaw rate** (see learned thing 7), TSAMPLE = 0.010 s.
- f(x,u) = [x + dt v cos(phi); y + dt v sin(phi); phi + dt omega]. F = [[1,0,-dt v sin(phi)],[0,1,dt v cos(phi)],[0,0,1]], B = dt [[R/2 cos, R/2 cos],[R/2 sin, R/2 sin],[-R/L_EFF, R/L_EFF]] (checked against finite differences in the notebook). Q = B G B^T with G = diag(0.237^2, 0.276^2) rad/s (wheel-speed noise, constant voltage, from A2).
- Sensors (body frame, x forward, y left): front at (alpha, 0) = (0.070, 0) looking forward; lateral at (-gamma, beta) = (-0.065, 0.0745) looking LEFT. alpha, beta, gamma are ruler values (2026-12-10: alpha 7.0 cm axle line to front sensor face, gamma 6.5 cm, beta = outer width 19.5 cm / 2 - 2.3 cm the sensor sits inside the wheel), about +-3 mm. With the old values (0.080, 0.065, 0.070) the valid lateral readings after the turn were 18-27 mm shorter than predicted and always rejected; with the new ones the median innovation is -0.8 to -3 mm and they are accepted (replay D1, D2, D5, D6).
- Walls ax + by = c in the start frame (world frame = start pose): front wall x = c1 with c1 = calibrated front reading + alpha, left wall y = c2 with c2 = calibrated lateral reading + beta, both from the average of 100 readings after the filter reset (Button 1), robot still. Each sensor uses the nearest wall in its viewing direction: d = (c - a sx - b sy)/D, D = a cos(theta) + b sin(theta), theta = phi + viewing offset (0 front, pi/2 lateral). H = [-a/D, -b/D, (-a dsx - b dsy)/D - d (dD)/D] (finite-difference checked).
- Scalar update, P = P - K H P, innovation gate nu^2 <= 9 S. The range check (below) removes the 24.78 m drop-outs; the gate is for wrong readings inside the range.
- **Schedule:** one sensor corrects every 5 samples, front and lateral in turn (N_CORR = 10). Correcting with both sensors every sample took 4.7 ms and slowed the loop from 10 to 13.4 ms.
- Calibration: library reading m -> distance, quadratic. Lateral: d = -0.775357 m^2 + 1.166517 m - 0.028179 (fitted on `calib_lateral_5..30cm`, residuals within 2.4 mm; the library curve 24.7694/raw + 0.0109 is wrong by +19 to +75 mm). Front: d = -0.799412 m^2 + 1.181848 m - 0.027432 (an early Assignment 3 fit on the S recordings, not the final A3 curve, which differs by 5-6 mm in x; the new recordings decide). Valid library reading 0.07-0.40 m (raw 0.0698 = the 5 cm point; below that the sensor is not monotonic and is ignored).
- R = (A3 ADC noise, NOISE_C = 0.83 counts, converted to metres)^2 + (2 mm)^2. The 2 mm floor covers calibration and geometry errors.

## Things we learned the hard way (and the rule that came out of each)
1. **Lateral readings do not follow the wall model while the robot rotates** (hand turn C: 9 mm off at the start of the turn, 44 mm at 35 deg, 80 mm at 42 deg; filter ended at -98.8 deg, robot at -90). Rule: no sensor update while the low-pass filtered yaw rate (tau = 0.3 s) exceeds 0.1 rad/s, and only when the ray is within about 32 deg of perpendicular (D > 0.85). The instantaneous yaw rate is not enough (it flickers below the threshold and updates leak in), hence the low-pass.
2. **P0 must be tight**: P0 = diag((5 mm)^2, (5 mm)^2, (0.05 rad)^2) because the world frame IS the start pose. A loose prior turned 1-2 mm of noise in the first wall reading into 5-10 deg of heading while the robot stood still.
3. **BasicLinearAlgebra**: on a 1x3 matrix `H(0)` is not `H(0,0)`; always use `H(0,j)` (we had the estimate stuck at exactly 0 because of this).
4. **The control loop must really run at 10 ms.** The trajectory advances one sample per loop. With both sensors correcting every sample, the loop took 13.4 ms on the straight and about 9 ms in the turn (the scheduler catches up). Slow loops stretch the straight, fast loops shorten the turn. D1 turned only 78 deg because of this: 8.61 ms / 10 ms x 90 deg = 77.5 deg. Rule: one sensor per 5 samples. The prediction uses the **encoder position increment / TSAMPLE** (`robot.cpp`, `_prevPosA/B`), which gives the right distance for any loop period, so the pose estimate was not affected.
5. The `robot.cpp` we started from set the motor voltages to `trajectory.v()` and `trajectory.X()` and never called `trajectory.start()/update()`: it cannot follow the reference. Replaced by reference tracking (below). (The A4 template is not in the repo, so this cannot be checked here.)
6. **After the turn the lateral sensor does not correct, and we do not know why.** In D1, D2, D5 and D6 its valid readings are 19-28 mm shorter than predicted, so the gate rejects all of them. In D3 and D4 they are below the valid range (0.07 m). Possible causes: the ruler offsets, the lateral calibration, or both. In `corner_still.csv` the calibrated lateral reading is 119 mm against 130 mm by ruler. Needs new measurements (`ROBOT_TESTS.md`); don't tune it away.

7. **The wheels over-count the yaw (skid), measured with the IMU gyro.** Channel 10 of the log is the gyro z rate (`getIMUGyroZ()`; bias from the still seconds before the motion, 0.0489 rad/s, stable to 0.0002). In D5 the gyro integrates to -82.2 deg while the encoders with L = 0.1660 say -90.0 deg (ratio 0.914); the A2 spin in place (`data/A2/R5_rotation_CW.csv`) gives 0.932 at both 4 V and 8 V, and in A2 R4 the gyro matches the tape-measured heading (-30.4 deg against about -30 deg) while the wheels say -17 deg. So L_EFF = 0.1660/0.914 = 0.1816 m in the filter and in the controller (D6 gives 0.1829, A2 0.178). Verification D6: gyro -89.4 deg, encoders with L_EFF -90.0 deg, on-board filter -87.8 deg. The gyro is not used in the filter, only as ground truth.

## Robot controller (robot.cpp, not part of the estimator)
- Reference tracking: v_ref = trajectory.v(), w_ref = trajectory.omega(), wheel references refA = (v - w L_EFF/2)/R, refB = (v + w L_EFF/2)/R, then the A3 discrete PI velocity controller (Kp = 0.4, Ki = 20, constrain +-20 V; "never change" in the course).
- Heading feedback: w_ref += clamp(K_PHI (Theta_ref - phi_odo), +-0.5) with K_PHI = 2 and phi_odo = R (posB - posA)/L_EFF - phi0 from the encoder positions (phi0 stored when Button 0 is pressed). It corrects the heading when the loop period is not 10 ms (D1, without it, turned only 78 deg; see learned thing 4).
- Button 0 resets and starts the trajectory and the controller state; pressing it again stops. The filter is independent of the controller (Button 1).

## Results (all numbers from the CSVs; ground truth by hand, so only +-1 cm / +-5 deg)
| run | file | firmware change | encoder turn | filter end pose | user |
|---|---|---|---|---|---|
| D1 | `D_driven_run1.csv` | tracking, prediction from wheel speed | -78 deg (loop 8.6 ms in the turn) | phi -89.7 deg (wrong: speed x 10 ms per sample, but the samples were shorter) | about 75 deg |
| D2 | `D_driven_run2_enc_pred_heading_fb.csv` | encoder prediction + heading feedback | -90 deg | (0.161, -0.132) m, -88.2 deg | about 85 deg; lateral face to front wall 6.5 cm |
| D3 | `D_driven_run3_frontwall_good.csv` | front wall in the filter | -90 deg | (0.181, -0.137) m, -91.7 deg | more than 80 deg; lateral face to front wall 3 cm |
| D4 | `D_driven_run4_averaged_walls_scraped.csv` | walls = average of 100 readings | -90 deg | (0.174, -0.141) m, -92.7 deg | wheel scraped the front wall at the end |
| D5 | `D_driven_run5_gyro.csv` | gyro z on channel 10 | -90 deg (gyro -82.2) | (0.181, -0.149) m, -91.3 deg | - |
| D6 | `D_driven_run6_leff.csv` | L_EFF = 0.1816 m (filter and controller) | -90.0 deg (gyro -89.4) | (0.180, -0.129) m, -87.8 deg | - |

`D_driven_run3a_frontwall_BAD.csv` is a bad run (user): do not use. In D3 the filter predicted about 5 cm for the final distance between the lateral sensor and the front wall, the ruler says 3 cm.

The path differs from the reference because of the slow loop (learned thing 4): D6 drove 30.7 cm instead of 28.1 cm (0.02 m/s x 15.43 s = 30.9 cm), and the turn started at 7.1 s instead of 5.3 s (526 samples x 13.4 ms). The pose estimate uses the real wheel motion, so it was not affected. Reference end pose: about (0.15, -0.15, -90).

## Honest limits (say these in the defence)
- **Simulation** (notebook section 5, errors relative to the walls): the EKF is better than odometry, median RMSE 5.1 mm against 10.8 mm, end position 6.2 mm against 17.7 mm, end heading 2.0 deg against 5.9 deg. An earlier version compared estimates and truth in two different frames and found no gain; that was a mistake.
- **Gate:** the range check alone already removes the drop-outs. The gate helps against wrong readings inside the range (notebook section 6). An earlier "no gate" case had also switched off the range check.
- **NIS:** about 1 in the simulation, but that is true by construction. On the real runs, before the turn, it is below 1 (notebook section 7), so R is larger than the scatter.
- **After the turn** the pose is odometry only, in all real runs (learned thing 6). A single left wall would make x unobservable altogether: our corner has an extra front wall.
- The 5 % wheel-scale error in the simulation is a bias that Q does not model, so the error is outside 3 sigma part of the time.
- alpha, beta, gamma are ruler values. The walls come from the start position; a start that is not square to the walls gives an error the filter cannot see.
- The gyro measures the rotation since the start, the filter the heading relative to the walls. They differ by the placement angle, so 1-2 deg difference is not by itself a filter error.
- The new firmware compiles with arduino-cli but has not been validated on the robot yet.

## What is left
1. **Toghrul:** `A4_EKF/ROBOT_TESTS.md` (sensor positions, new calibration of both sensors, three final runs with ruler measurements).
2. Update the constants if the new calibration says so, in the firmware **and** the notebook, and run the notebook top to bottom.
3. Defence prep: F, B, Q (B G B^T), H and its derivation, the gate and the range check, why x is unobservable with one wall, why the prediction uses encoder increments, why L_EFF (gyro evidence), the rotation rule, why one sensor per 5 samples, and the limits above.
4. Upload to Toledo at least 24 h before the defence: Arduino folder + notebook(s).

## Repo conventions that applied
`git pull` first, one topic per commit, new CSVs go to `data/A4/` with a LOGBOOK row, never edit a committed CSV, notebooks: do not edit while the other person has it open (tell Toghrul in chat first). Toghrul has the robot; David works offline.

## Files
- `A4_EKF/Assignment4_EKF.ipynb` (edit the notebook directly; it is no longer generated by a script)
- `A4_EKF/INTERNAL-EKF-StateEstimation/{INTERNAL-EKF-StateEstimation.ino, robot.cpp, robot.h, state_estimator.cpp, state_estimator.h}`
- `data/A4/*.csv` and the A4 rows of `LOGBOOK.md`
- QRC channel map: `A4_EKF/README.md`
