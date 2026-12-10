# Hand-over prompt: Assignment 4 (EKF) — everything done so far

Paste this into your Claude Code session (or just read it). State: 2026-12-09, after Toghrul's robot session. Everything below was done with Toghrul's Claude; the numbers come from the recordings in `data/A4/` and the notebook `A4_EKF/Assignment4_EKF.ipynb`. Read the code before answering; do not answer from this text alone.

## The task
Assignment 4: extended Kalman filter for the pose x = [x, y, phi] of the MECOtron in a world frame, simulated in a notebook (same structure as the 1D LKF of A3) and run on the robot (`robot.cpp`, `state_estimator.cpp`). Test trajectory: the swivel reference of `libraries/control-theory/data_swivel.h` (1405 samples at 10 ms = 14.05 s, v = 0.02 m/s, 10.5 cm straight, 90 deg right turn of radius 4.5 cm with omega = -0.445 rad/s from t = 5.26 to 8.78 s, 10.5 cm straight; reference end at about (+0.15, -0.15) m, phi = -90 deg). Deliverables (Arduino code + notebooks) go to Toledo at least 24 h before the oral defence, so every design choice must be explainable.

## Model (firmware = notebook)
- Wheels: A = left, B = right. v = R (wA + wB)/2, omega = R (wB - wA)/L_EFF. Right turn: wA > wB, phi negative. R_WHEEL = 0.0325 m, geometric WHEELBASE 0.1660 m (the template's b = 0.073 is wrong), **effective wheelbase L_EFF = 0.1816 m for the yaw rate** (see learned thing 7), TSAMPLE = 0.010 s.
- f(x,u) = [x + dt v cos(phi); y + dt v sin(phi); phi + dt omega]. F = [[1,0,-dt v sin(phi)],[0,1,dt v cos(phi)],[0,0,1]], B = dt [[R/2 cos, R/2 cos],[R/2 sin, R/2 sin],[-R/L_EFF, R/L_EFF]] (checked against finite differences in the notebook). Q = B G B^T with G = diag(0.237^2, 0.276^2) rad/s (wheel-speed noise, constant voltage, from A2).
- Sensors (body frame, x forward, y left): front at (alpha, 0) = (0.080, 0) looking forward; lateral at (-gamma, beta) = (-0.070, 0.065) looking LEFT. alpha, beta, gamma are ruler values, about +-5 mm.
- Walls ax + by = c in the start frame (world frame = start pose): front wall x = c1 with c1 = calibrated front reading + alpha, left wall y = c2 with c2 = calibrated lateral reading + beta, both taken from the first reading at the filter reset (Button 1). Each sensor uses the nearest wall in its viewing direction: d = (c - a sx - b sy)/D, D = a cos(theta) + b sin(theta), theta = phi + viewing offset (0 front, pi/2 lateral). H = [-a/D, -b/D, (-a dsx - b dsy)/D - d (dD)/D] (finite-difference checked).
- Scalar update per sensor, P = P - K H P, innovation gate nu^2 <= 9 S (rejects the 24.78 m drop-outs).
- Calibration: library reading m -> distance, quadratic. Lateral: d = -0.775357 m^2 + 1.166517 m - 0.028179 (fitted on `calib_lateral_5..30cm`, residuals within 2.4 mm; the library curve 24.7694/raw + 0.0109 is wrong by +19 to +75 mm). Front: d = -0.799412 m^2 + 1.181848 m - 0.027432 (the Assignment 3 fit; at 22 cm it is within +3 mm). Valid library reading 0.07-0.40 m (raw 0.0698 = the 5 cm point; below that the sensor is not monotonic and is ignored).
- R(d) = (sqrt(max(1 mm, 0.035 d - 2 mm)^2 + (3 mm)^2))^2: sensor noise vs distance plus a 3 mm model-error floor. Without the floor the gate locks up.

## Things we learned the hard way (and the rule that came out of each)
1. **Lateral readings do not follow the wall model while the robot rotates** (hand turn C: 9 mm off at the start of the turn, 44 mm at 35 deg, 80 mm at 42 deg; filter ended at -98.8 deg, robot at -90). Rule: no sensor update while the low-pass filtered yaw rate (tau = 0.3 s) exceeds 0.1 rad/s, and only when the ray is within about 32 deg of perpendicular (D > 0.85). The instantaneous yaw rate is not enough (it flickers below the threshold and updates leak in), hence the low-pass.
2. **P0 must be tight**: P0 = diag(1e-2, (5 mm)^2, (0.05 rad)^2) because the world frame IS the start pose. A loose prior turned 1-2 mm of noise in the first wall reading into 5-10 deg of heading while the robot stood still.
3. **BasicLinearAlgebra**: on a 1x3 matrix `H(0)` is not `H(0,0)`; always use `H(0,j)` (we had the estimate stuck at exactly 0 because of this).
4. **The measured wheel speed integrates to the wrong turn.** In the driven run D1 the logged speeds (finite differences of the encoders, noisy: sigma about 0.25 rad/s versus a 0.6 rad/s signal) integrate to -90 deg while the encoder positions give -78 deg, and the robot really turned about 75-80 deg. The firmware therefore feeds the prediction with the **encoder position increment / TSAMPLE** (`robot.cpp`, `_prevPosA/B`).
5. The template `robot.cpp` set the motor voltages to `trajectory.v()` and `trajectory.X()` and never called `trajectory.start()/update()`: it cannot follow the reference. Replaced by reference tracking (below).
6. **Calibration sensor readings below about 6 cm raw are unreliable**: after the turn the lateral sensor sits 3-6 cm from the front wall and reads 5.3-6.3 cm raw whatever the ruler says (6.5 cm and 3 cm gave raw 6.3 and 5.5 cm). We ignore it there; the end pose is dead reckoning.

7. **The wheels over-count the yaw (skid), measured with the IMU gyro.** Channel 10 of the log is the gyro z rate (`getIMUGyroZ()`; bias from the still seconds before the motion, 0.0489 rad/s, stable to 0.0002). In D5 the gyro integrates to -82.2 deg while the encoders with L = 0.1660 say -90.0 deg (ratio 0.914); the A2 spin in place (`data/A2/R5_rotation_CW.csv`) gives 0.932 at both 4 V and 8 V, and in A2 R4 the gyro matches the tape-measured heading (-30.4 deg against about -30 deg) while the wheels say -17 deg. So L_EFF = 0.1660/0.914 = 0.1816 m in the filter and in the controller (D6 gives 0.1829, A2 0.178). Verification D6: gyro -89.4 deg, encoders with L_EFF -90.0 deg, on-board filter -87.8 deg. The gyro is not used in the filter, only as ground truth.

## Robot controller (robot.cpp, not part of the estimator)
- Reference tracking: v_ref = trajectory.v(), w_ref = trajectory.omega(), wheel references refA = (v - w L_EFF/2)/R, refB = (v + w L_EFF/2)/R, then the A3 discrete PI velocity controller (Kp = 0.4, Ki = 20, constrain +-20 V; "never change" in the course).
- Heading feedback: w_ref += clamp(K_PHI (Theta_ref - phi_odo), +-0.5) with K_PHI = 2 and phi_odo = R (posB - posA)/L_EFF - phi0 from the encoder positions (phi0 stored when Button 0 is pressed). Without it the robot under-turned to about 78 deg (PI lag at the step of the omega reference).
- Button 0 resets and starts the trajectory and the controller state; pressing it again stops. The filter is independent of the controller (Button 1).

## Results (all numbers from the CSVs; ground truth by hand, so only +-1 cm / +-5 deg)
| run | file | firmware change | encoder turn | filter end pose | user |
|---|---|---|---|---|---|
| D1 | `D_driven_run1.csv` | tracking, prediction from wheel speed | -78 deg | phi -89.7 deg (wrong) | about 75 deg |
| D2 | `D_driven_run2_enc_pred_heading_fb.csv` | encoder prediction + heading feedback | -90 deg | (0.161, -0.132) m, -88.2 deg | about 85 deg; lateral face to front wall 6.5 cm |
| D3 | `D_driven_run3_frontwall_good.csv` | front wall in the filter | -90 deg | (0.181, -0.137) m, -91.7 deg | more than 80 deg; lateral face to front wall 3 cm |
| D4 | `D_driven_run4_averaged_walls_scraped.csv` | walls = average of 100 readings | -90 deg | (0.174, -0.141) m, -92.7 deg | wheel scraped the front wall at the end |
| D5 | `D_driven_run5_gyro.csv` | gyro z on channel 10 | -90 deg (gyro -82.2) | (0.181, -0.149) m, -91.3 deg | - |
| D6 | `D_driven_run6_leff.csv` | L_EFF = 0.1816 m (filter and controller) | -90.0 deg (gyro -89.4) | (0.180, -0.129) m, -87.8 deg | - |

`D_driven_run3a_frontwall_BAD.csv` is a bad run (user): do not use. The filter predicted about 5 cm for the final lateral-face-to-front-wall distance and the ruler says 3 cm, so x is probably 1-2 cm too small; the offline replay in the notebook (encoder increments, same walls) gives (0.179, -0.139, -91.7 deg), matching the on-board estimate (0.181, -0.137, -91.7 deg). With L_EFF (D6) the filter heading is within about 1.6 deg of the gyro. The robot's real path differs from the reference by about 3 cm in x and 2 cm in y at the end: the PI velocity controller lags about 1 s at the step of the wheel references at the turn start, and its integrator makes the wheels creep about 2.5 cm after the reference has ended. That does not change the estimation (it uses the real wheel motion), only how close the robot follows the reference. Reference end pose is about (0.15, -0.15, -90). The notebook replay of D6 gives the same pose as the on-board filter to the millimetre (0.180, -0.129, -87.8).

## Honest limits (say these in the defence)
- In the simulated reference run (notebook section 3/4: 5 % wheel-speed scale error, drop-outs) the EKF with gate has a median position RMSE of 8.0 mm versus 6.8 mm for prediction only (odometry drifts only about 7 mm over 28 cm). It was 10.2 mm before the wall averaging (walls from one noisy reading). What remains is the hand placement of the start (the walls assume a perfect start pose), which is not observable. The un-gated filter is 30-50x worse (333 mm), so the gate is essential. NIS mean 0.99 (ideal 1), 4.9 % above the 95 % limit. On the real run D3 the single reading was already within 1 mm of the average, so averaging changes the replay by under 1 mm.
- x is only observable through the front wall before the turn; after the turn everything is dead reckoning. A single left wall (as the course lab has) makes x unobservable altogether: our lab corner has an extra front wall.
- The lateral sensor offsets, alpha/beta/gamma, are ruler values. The heading ground truth is a hand estimate; a better one would be the distance of two points of the left side of the robot to a wall.
- The firmware compiled in the Arduino IDE and ran on the robot; arduino-cli was NOT run. The C++ was not unit-tested outside the robot; the notebook has a firmware-check cell that asserts the constants in `state_estimator.cpp` equal the notebook's.
- Speed (2 cm/s, 14 s) is the course's reference; it is "very slow" by design.

## What is left
1. Run the notebook top to bottom once more on your machine before submitting (about 3 minutes) and check the firmware-check cell passes.
2. Optional: feed-forward voltage in the trajectory controller to remove the turn lag and the creep (needs a motor model; the course says the velocity controller itself must not change, so this would be an addition on top of it). Optional: repeat the driven run 3 times to give a spread of the end pose.
3. Optional: add a process noise term that grows with the turn rate (slip) and re-measure the wheel noise for the encoder-increment input; check the NIS on the real straight sections.
4. Defence prep: be able to explain F, B, Q (B G B^T), H and its derivation, the gate, why x is unobservable on one wall, why the prediction uses encoder increments, why L_EFF (gyro evidence), the rotation rule, and the honest simulation result above.
5. Upload to Toledo at least 24 h before the defence: Arduino folder + notebook(s).

## Repo conventions that applied
`git pull` first, one topic per commit, new CSVs go to `data/A4/` with a LOGBOOK row, never edit a committed CSV, notebooks: do not edit while the other person has it open (tell Toghrul in chat first). Toghrul has the robot; David works offline.

## Files
- `A4_EKF/Assignment4_EKF.ipynb` (generated from a Python builder script on Toghrul's machine, not in the repo: edit the notebook directly from now on)
- `A4_EKF/INTERNAL-EKF-StateEstimation/{INTERNAL-EKF-StateEstimation.ino, robot.cpp, robot.h, state_estimator.cpp, state_estimator.h}`
- `data/A4/*.csv` and the A4 rows of `LOGBOOK.md`
- QRC channel map: `A4_EKF/README.md`
