# Robot tests for Assignment 4

**Why.** In runs D3–D6 the control loop took 13.4 ms instead of 10 ms, so the robot drove too far (D6) and turned late. D1 turned too little for the same reason: 8.6 ms per sample in the turn. The new firmware should fix this; it has not run on the robot yet.

**Before you start.** `git pull`. Battery on, same corner as D6. Put three tape marks on the robot: **M** on top, above the middle of the wheel axle; **F** and **B** on the left side, near the front and the rear, equally far from the centre line. Note s = distance between F and B.

**Step 1: measure the robot (2 min).** Axle middle → front edge (ALPHA); centre line → lateral sensor face (BETA); axle → lateral sensor, backwards (GAMMA).

**Step 2: sensors, robot still, 20 s each (about 15 min).** Battery on, motors off, filter off.
- Front, measured from the robot's **front edge**: 100, 150, 200, 250 mm → `data/A4/calib2_front_100mm.csv`, …
- Lateral, measured from the **sensor face**: 60, 80, 100, 130, 160, 200 mm → `data/A4/calib2_lateral_060mm.csv`, …

**Step 3: update the constants (your Claude Code).** Run the notebook up to section 4. If a current curve is more than 3 mm off at any point, use the new fit, in the firmware **and** the notebook. Put the measured ALPHA, BETA and GAMMA in both. The firmware check must pass. Compile, commit, push.

**Step 4: flash and do one test run.** Start: front edge about 22 cm from the front wall, lateral sensor about 13 cm from the left wall. Button 1, keep still for 3 s, Button 0. Save as `D_driven_run7_test.csv` and run `python A4_EKF/check_run.py data/A4/D_driven_run7_test.csv`.
- Loop period, distance or heading FAIL → stop and tell David.
- Only the last line FAILs → the 2 cm problem is still there. Continue, but tell David.

**Step 5: three final runs,** `D_driven_run8.csv` to `run10.csv`, same firmware for all three. Write one row per run in `data/A4/ground_truth.csv` (mm):
- Before: X = M to the front wall, Y = M to the left wall, dF and dB = F and B to the **left** wall.
- After: X and Y the same, dF and dB = F and B to the **front** wall.

**Step 6.** Add LOGBOOK rows, run the notebook top to bottom, commit, push.

**No need to redo:** hand turns and the gyro/wheelbase test.
