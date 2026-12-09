#ifndef SE_SF_H
#define SE_SF_H

#include <BasicLinearAlgebra.h>
#include "mecotron.h" // Include MECOTRON header

float CalibrateSide(float m);
float CalibrateFront(float m);   // lateral IR: library reading [m] -> calibrated distance [m]; NAN outside 6-40 cm
void PredictionUpdate(const BLA::Matrix<2> &u, BLA::Matrix<3> &xhat, BLA::Matrix<3,3> &Phat);
void CorrectionUpdate(const BLA::Matrix<2> &y, float weq1[3], float weq2[3], BLA::Matrix<3> &xhat, BLA::Matrix<3,3> &Phat, BLA::Matrix<2> &nu, BLA::Matrix<2,2> &S);



#endif // SE_SF_H
