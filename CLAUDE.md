# Team rules for Claude Code (read before every task)

Two people work on this repo remotely, each with their own Claude Code session.
**Toghrul** has the robot (flashing, recordings, on-robot tests). **David** works without the robot (notebooks, code review, firmware edits).

## Before and after every task
- `git pull` before changing anything. If the pull brings changes to files you're about to edit, re-read them first.
- Commit small, push right after. One topic per commit, message says what and why.
- Never push firmware that doesn't compile: `arduino-cli compile --fqbn arduino:avr:mega --libraries libraries <sketch>` (Arduino IDE ships arduino-cli).
- Don't edit a notebook the other person is working on (ask in chat first). Notebooks merge badly.
- Don't "fix" a convention below without the user explicitly asking. If something looks wrong, report it instead.
- Read the code before you answer, don't go from memory: the state unit (`Meas2State`), the logged channels (`writeValue`) and the assignment notebook in `course_material/`.

## Conventions (agreed, don't change silently)
- **State (A3):** x = -d / R_WHEEL [rad] (`Meas2State = -1/R_WHEEL`), d = distance to the wall [m]. x grows when driving forward.
- **Controller:** template law `desired_velocity = K * (_xhat - xref)` with **K < 0** (x = −d/R_WHEEL grows when driving forward, so too far from the wall means xhat − xref < 0). Only K may differ from the course template in the position controller. The velocity controller is never changed; its `constrain(±20 V)` and the resets in `init()` are template content.
- **Template:** the reference is the GitLab template saved in `course_material/A3_1D_LKF/template/` (fetched 2026-11-17), not the older Sep 25 copy. Every difference from it is listed with a reason in `A3_1D_LKF/README.md`.
- **QRC inputs:** ValueOut0 = reference distance [m], ValueOut1 = start distance [m] (both converted with Meas2State; values outside 0.04–0.30 m are ignored with a message).
- **Sensor:** `getFrontDistance()` returns metres from the library curve, which over-reads this sensor (+17 mm at 5 cm to +71 mm at 30 cm). `CorrectionUpdate` calibrates every reading first (quadratic in m, fitted on `data/A3/S_*` and the standstill points of W1–W3, one point per standstill window; W4–W7 are validation only; d = tape distance from the robot's front edge, valid 42–300 mm). At 30 cm the reading depends on the set-up, so calibration points are recorded in the drive set-up; closed-loop targets 100–200 mm. Sharp GP2Y0A41SK, valid ~0.04–0.30 m. Drop-outs read ~24.78 m. Gate: raw m must be < 0.40 m (drop-outs, NaN/inf; calibration fitted up to 0.371 m; beyond 30 cm the sensor over-reads instead of dropping out); calibrated d must be in 0.04–0.32 m. Below 4 cm the sensor reads too far – keep the robot > 4 cm from the wall.
- **Filter:** prediction model = A2 scenario 1 (wheel odometry): F = 1, B = TSAMPLE, u = mean wheel speed (wA + wB)/2 [rad/s]. H = -R_WHEEL, Q(ω) = TSAMPLE² (SIGMA_OMEGA² + (K_SLIP ω)²) per step: SIGMA_OMEGA from A2 (Q = 3.30e-6 rad² standing still), K_SLIP = 0.05 (empirical inflation while driving, tested on W1–W7 at 2.5/3.5/5 V: NIS while driving 1.16 / 1.00 / 1.46, slightly overconfident at 5 V; k = 0.10 fits all speeds better, 0.05 kept because it is the firmware tested in C6 and the end error is 3.0 mm for every k; "driving" = first wheel motion to 0.3 s after the voltage is off, not the last encoder blip; the odometry error is not proportional to speed, so it is not a slip model; was 0.10 before the calibration refit), R(d) in m², evaluated every step: ADC quantisation model with NOISE_C counts fitted on the S recordings, plus a calibration floor SIGMA_CAL² (2 mm). P0_STATE = (5 mm / R_WHEEL)² (the start distance is tape-measured and typed in ValueOut1) and P_RESYNC = 9.5 rad² (≈ 10 cm, used by the gate) are defined once in state_estimator.h.
- **Notebook and firmware must match:** same F, B, Q, H, calibration, R(d), P0, P_RESYNC, gate. If one changes, change the other in the same commit.
  - The **firmware is the reference**. The notebook does not generate C++. It has a consistency-check cell that reads the values from `state_estimator.h/.cpp` (SIGMA_OMEGA, K_SLIP, H, P0, P_RESYNC, calibration CAL_C0..2, SHARP_A/B, NOISE_C, SIGMA_CAL, gate limits M_RAW_MAX/D_MIN/D_MAX, gate threshold, re-sync count) and asserts they equal its own. That cell must pass before pushing.
  - The Python simulation implements the same gate as `CorrectionUpdate`: every reading is calibrated, raw m ≥ 0.40 m (drop-outs, NaN/inf) and calibrated d outside 0.04–0.32 m are skipped, R(d) is used in the update and the innovation test; `nu² > 9 S` is skipped unless it happens more than 20 times in a row, and then P is widened to P_RESYNC before the update; the counter starts at 0 for every run (`ResetGate()`).
  - The simulation starts like the robot: inside the sensor range (0.30 m), from the tape-measured start distance with P0. A wrong start estimate is only used to demonstrate the re-sync, and is labelled as such.
- Constants, column maps and A2 results live in `mr_common.py` – import them, don't redefine.

## A4 conventions (EKF, agreed, don't change silently)
- **Frame:** world frame = start pose of the robot (x forward, y left). theta counter-clockwise positive, so the right turn ends at phi = -90 deg. State order x = [x, y, phi], units m, m, rad.
- **Wheels:** A = left, B = right. v = R_WHEEL (wA + wB)/2, omega = R_WHEEL (wB - wA)/L_EFF, with L_EFF = 0.1816 m (effective wheelbase, from the gyro) instead of WHEELBASE.
- **Prediction input:** u = [wA, wB] = encoder increment / TSAMPLE [rad/s], so the distance rolled is right for any loop period. Q = B G B^T, G = diag(0.237^2, 0.276^2).
- **Walls:** front wall x = c1, left wall y = c2, from the average of 100 readings after Button 1 (robot still). Sensor positions ALPHA, BETA, GAMMA are only in `state_estimator.h`.
- **Schedule:** one sensor corrects every 5 samples, front and lateral in turn (N_CORR = 10). Correcting with both sensors every sample slows the loop from 10 to 13.4 ms, which spoils the trajectory.
- **R model:** (NOISE_C counts converted to metres)^2 + (2 mm)^2, see `ReadingVariance`. P0 = diag((5 mm)^2, (5 mm)^2, (0.05 rad)^2).
- **Gate:** library reading 0.07-0.40 m (removes drop-outs), then nu^2 <= 9 S. No correction while the low-pass filtered yaw rate is above 0.1 rad/s.
- **Channels:** 0-2 x, y, phi; 3/4 wheel speeds A/B; 5 front and 7 lateral library reading; 6 lateral innovation and 11 its variance (both 0 in samples without a lateral correction); 8/9 encoder positions A/B; 10 gyro z (P_yy in D1-D4). Column maps `ekf` (D1-D4) and `ekf_gyro` (D5+) in `mr_common.py`.
- **The firmware is the reference**; section 10 of `Assignment4_EKF.ipynb` checks the notebook against it and must pass before pushing.

## Data
- All recordings go to `data/A2/` or `data/A3/`, with one row per file in `LOGBOOK.md` (date, test, setup, measured distances, notes).
- File names: `S_<dist>mm.csv` (static sensor), `W<n>_start<mm>_end<mm>.csv` (drive to wall), `M<n>_lifted.csv` (voltage steps).
- Never edit or delete a CSV; add a new one instead.
- Noise values come from real data, never invented: sigma_v from the steady parts of a constant-voltage drive, sensor calibration and R(d) from static recordings at tape-measured distances (S files). Look at the raw CSV to check which column is the front distance (stable when still, drop-outs at 24.78 m). If a channel is inferred from the data and not from the source code, say so.

## Robot tests
- Guide the user through the tests in `A3_1D_LKF/README.md` one at a time. Ask for the recording before claiming anything works.
- Replay every real recording offline through the same filter as the notebook and compare with the on-board estimate (channel 9, a posteriori).

## Sketches
- `test_firmware/INTERNAL-Identification-A3/` – A3 recordings (button 1 wall drive, button 2 voltage steps lifted).
- `A3_1D_LKF/INTERNAL-StateEstimation_StateFeedback/` – closed-loop filter + controller (the graded firmware).
- Folder name must equal the .ino name (Arduino IDE requirement).

## Style
- Simple, readable code; no clever abstractions. Both users are mechatronics students, not software engineers.
- Notebooks: condensed explanations, course notation (x, P, F, B, u, Q, H, R), run top to bottom before pushing.
- A3 notebooks: `Assignment3_LKF.ipynb` (main, for submission: design table, calibration, R(d), Q(ω), filter, held-out validation, firmware check, closed loop; keep it short), `Assignment3_extensions.ipynb` (for submission: motor model, 3-state filter, IMU filter), `appendix_analysis.ipynb` (NOT for submission: detailed analysis, synthetic simulation, scans). The extensions and the appendix re-run the main notebook's code cells, so shared code lives only in the main notebook.
- Be honest about limits: simulated results are not robot results; R measured at one distance only (sensor noise grows with distance); the wheel-speed error is partly a bias that white-noise Q does not represent (a larger Q may help, check with the innovation test).
- This assignment is defended orally: after each change, give a short summary of the reasoning the user must be able to explain.
