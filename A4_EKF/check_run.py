"""Quick check of one driven run, right after recording it.

    python A4_EKF/check_run.py data/A4/D_driven_run7.csv
"""
import sys
import numpy as np
import pandas as pd

R_WHEEL, L_EFF = 0.0325, 0.1816

df = pd.read_csv(sys.argv[1], header=1)
df.columns = df.columns.str.strip()
time = df.Time.values                                  # [ms]
pA, pB = df.ValueIn8.values, df.ValueIn9.values        # wheel positions [rad]
nu, S = df.ValueIn6.values, df.ValueIn11.values        # lateral innovation and its variance (0 = no correction)

travel = R_WHEEL * (pA + pB) / 2                       # distance driven [m]
heading = np.degrees(R_WHEEL * (pB - pA) / L_EFF)      # heading from the encoders [deg]

start = np.argmax(travel - travel[0] > 0.003)          # first sample that moved 3 mm
if travel[start] - travel[0] <= 0.003:
    sys.exit('The robot did not move in this recording.')
end = min(start + 1405, len(df) - 1)                   # the reference has 1405 samples
heading = heading - heading[start]
step = np.diff(time[start:end])                        # loop period while driving [ms]
turned = np.arange(len(df)) > start + np.argmax(heading[start:] < -75) + 150
used = turned & (S > 0)
accepted = used & (nu**2 <= 9 * S)


def report(name, value, ok):
    print(f'{"OK  " if ok else "FAIL"}  {name}: {value}')


report('mean loop period (want 9.9-10.1 ms)', f'{step.mean():.2f} ms', 9.9 <= step.mean() <= 10.1)
straight = step[:450].mean()
report('loop period on the first straight (want 9.9-10.1 ms)', f'{straight:.2f} ms', 9.9 <= straight <= 10.1)
distance = travel[-1] - travel[0]
report('distance driven (want 0.276-0.288 m)', f'{distance:.3f} m', 0.276 <= distance <= 0.288)
report('encoder heading (want -92 to -88 deg)', f'{heading[-1]:.1f} deg', -92 <= heading[-1] <= -88)
report('lateral corrections after the turn (want most accepted)',
       f'{accepted.sum()} accepted of {used.sum()}', used.sum() > 0 and accepted.sum() > 0.5 * used.sum())
