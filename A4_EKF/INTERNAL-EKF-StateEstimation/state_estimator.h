#ifndef SE_SF_H
#define SE_SF_H

#include <BasicLinearAlgebra.h>
#include "mecotron.h" // Include MECOTRON header

// Effective wheelbase [m] for the yaw rate: omega = R (wB - wA) / L_EFF. The geometric WHEELBASE is 0.1660 m, but the wheels
// over-count the yaw: gyro/wheel heading = 0.914 in the driven run D5 (-82.2 deg gyro against -90.0 deg encoders) and 0.932 in
// the A2 spin test R5, so L_EFF = 0.1660/0.914 = 0.1816 m. Used by the filter AND by the trajectory controller.
#define L_EFF 0.1816f

// Sensor positions from the middle of the wheel axle [m]
#define ALPHA 0.070f   // front sensor face, ahead of the axle (ruler 2026-12-10: 7.0 cm)
#define BETA  0.0745f  // lateral sensor face, left of the centre line (ruler: outer width 19.5 cm / 2 - 2.3 cm inside the wheel)
#define GAMMA 0.065f   // lateral sensor, behind the axle (ruler: 6.5 cm)

// IR sensors: library reading [m] -> calibrated distance [m]; NAN if the library reading is outside 0.07-0.40 m
float CalibrateFront(float m);   // front sensor
float CalibrateSide(float m);    // lateral sensor
void ResetEstimator();   // call at every filter reset (Button 1)
void PredictionUpdate(const BLA::Matrix<2> &u, BLA::Matrix<3> &xhat, BLA::Matrix<3,3> &Phat);
void CorrectionUpdate(const BLA::Matrix<2> &y, float weq1[3], float weq2[3], BLA::Matrix<3> &xhat, BLA::Matrix<3,3> &Phat, BLA::Matrix<2> &nu, BLA::Matrix<2,2> &S);



#endif // SE_SF_H
