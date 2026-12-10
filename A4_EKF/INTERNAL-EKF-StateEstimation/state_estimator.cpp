#include "state_estimator.h"
#include <math.h>

// Extended Kalman filter for the pose [x, y, phi] of the differential-drive robot (world frame = start pose).
//   input   u = [wheel speed A (left), wheel speed B (right)] [rad/s]
//   sigma_wA = 0.237 rad/s, sigma_wB = 0.276 rad/s  (constant voltage)  -> Q = B*G*B'
//   both IR readings are CALIBRATED first (CalibrateFront, CalibrateSide)
//   R = ReadingVariance(m): ADC noise (grows with the distance) plus a 2 mm floor for calibration and geometry errors
//   schedule: one sensor corrects every 5 samples (front, lateral, front, ...), so the loop stays at 10 ms
//   TWO walls (set in robot.cpp at the filter reset, world frame = start pose):
//     wall 1 = front wall  x = c1, weq1 = {1, 0, front + alpha};  wall 2 = left wall  y = c2, weq2 = {0, 1, side + beta}
//   Both IR sensors may see either wall: each reading is matched to the nearest wall in its viewing direction
//   (front sensor: wall 1 at the start; lateral sensor: wall 2 at the start, wall 1 after the right turn).
//   Front wall corrects x, left wall corrects y and phi. Switch the front sensor off with USE_SENSOR[0].

static const float SIG_WA  = 0.237f;
static const float SIG_WB  = 0.276f;
static const float CAL_C2  = -0.775357f, CAL_C1 = 1.166517f, CAL_C0 = -0.028179f;   // library reading -> distance [m]
static const float CF_C2 = -0.799412f, CF_C1 = 1.181848f, CF_C0 = -0.027432f;       // front sensor: early A3 fit, to be checked with the new recordings
static const float M_MIN   = 0.07f, M_MAX = 0.4f;     // valid library readings [m]: from the 5 cm calibration point (raw 0.0698) to the 30 cm one
static const float GATE    = 9.0f;               // innovation gate nu^2/S (3 sigma): rejects wrong readings inside the valid range
static const float D_MIN   = 0.85f;              // sensor ray within about 32 deg of perpendicular to the wall
static const float OMEGA_MAX = 0.1f;       // [rad/s] no update of either sensor while the robot rotates faster than this
static const float OMEGA_TAU = 0.3f;       // [s] low-pass time constant of the yaw rate
static float g_omega = 0.0f;                       // low-pass filtered yaw rate, updated in PredictionUpdate
static const bool  USE_SENSOR[2] = { true, true };    // front sensor, lateral sensor (set the front one to false to switch it off)

// lateral IR sensor: library reading -> calibrated distance [m] (quadratic fit of the static recordings 5-30 cm); NAN outside the range
float CalibrateSide(float m) {
  if (!(m >= M_MIN && m <= M_MAX)) return NAN;          // out of range, drop-out, inf, NaN
  return (CAL_C2*m + CAL_C1)*m + CAL_C0;
}
// front IR sensor: same, with its own curve (early A3 fit)
float CalibrateFront(float m) {
  if (!(m >= M_MIN && m <= M_MAX)) return NAN;
  return (CF_C2*m + CF_C1)*m + CF_C0;
}
// Variance of a calibrated reading [m^2]: ADC jitter (NOISE_C counts, Assignment 3) converted to metres,
// plus a SIGMA_FLOOR floor for calibration and geometry errors. m = library reading, c2 and c1 = calibration curve.
static const float NOISE_C = 0.83f, SHARP_A = 24.7694f, SHARP_B = 0.0109f, SIGMA_FLOOR = 0.002f;
static float ReadingVariance(float m, float c2, float c1) {
  float adc = NOISE_C * (2.0f*c2*m + c1) * (m - SHARP_B)*(m - SHARP_B) / SHARP_A;
  return adc*adc + SIGMA_FLOOR*SIGMA_FLOOR;
}
// IR sensors in the body frame (x forward, y left): front, lateral (left)
static const float SX[2]  = { ALPHA, -GAMMA };
static const float SY[2]  = { 0.0f,   BETA };
static const float SOFF[2] = { 0.0f, 1.5707963f }; // viewing direction relative to x_B

// Correction schedule: one sensor every 5 samples (front, lateral, front, ...), because correcting both sensors
// every sample takes 4.7 ms and pushes the control loop from 10 to 13.4 ms (measured in runs D3-D6).
static const uint8_t N_CORR = 10;        // [samples] each sensor corrects once per N_CORR samples (100 ms)
static uint8_t g_step = 0;               // sample counter, 0 ... N_CORR-1

void ResetEstimator() { g_omega = 0.0f; g_step = 0; }

void PredictionUpdate(const BLA::Matrix<2> &u, BLA::Matrix<3> &xhat, BLA::Matrix<3,3> &_Phat) {
  float phi   = xhat(2);
  float v     = (u(0) + u(1)) * R_WHEEL / 2.0f;
  float omega = (u(1) - u(0)) * R_WHEEL / L_EFF;
  g_omega += (TSAMPLE / (OMEGA_TAU + TSAMPLE)) * (omega - g_omega);
  float c = cosf(phi), s = sinf(phi);

  // Jacobians of f(x,u) = [x + T v cos(phi); y + T v sin(phi); phi + T omega]
  BLA::Matrix<3,3> A = { 1.0f, 0.0f, -TSAMPLE*v*s,
                          0.0f, 1.0f,  TSAMPLE*v*c,
                          0.0f, 0.0f,  1.0f };
  float k1 = TSAMPLE*R_WHEEL/2.0f, k2 = TSAMPLE*R_WHEEL/L_EFF;
  BLA::Matrix<3,2> B = { k1*c, k1*c,
                          k1*s, k1*s,
                         -k2,   k2 };
  BLA::Matrix<2,2> Q = { SIG_WA*SIG_WA, 0.0f,
                          0.0f,          SIG_WB*SIG_WB };   // covariance of the wheel-speed inputs (G in the notebook)

  xhat(0) = xhat(0) + TSAMPLE*v*c;
  xhat(1) = xhat(1) + TSAMPLE*v*s;
  xhat(2) = xhat(2) + TSAMPLE*omega;

  _Phat = A * _Phat * ~A + B*Q*~B;
}

// h(x) and H of sensor k (0 front, 1 lateral); false if the sensor sees no wall
static bool SensorModel(const BLA::Matrix<3> &x, int k, const float w1[3], const float w2[3], float &h, BLA::Matrix<1,3> &H) {
  float phi = x(2), c = cosf(phi), s = sinf(phi), th = phi + SOFF[k];
  float sx = x(0) + c*SX[k] - s*SY[k], sy = x(1) + s*SX[k] + c*SY[k];
  float dsx = -s*SX[k] - c*SY[k],      dsy = c*SX[k] - s*SY[k];
  bool found = false; float best = 0.0f;
  for (int j = 0; j < 2; j++) {                       // nearest of the two walls in the viewing direction
    const float *w = (j == 0) ? w1 : w2;
    if (isnan(w[2])) continue;                        // wall not available (invalid reading at the reset)
    float D = w[0]*cosf(th) + w[1]*sinf(th);
    if (D < D_MIN) continue;
    float d = (w[2] - w[0]*sx - w[1]*sy) / D;
    if (d <= 0.0f || (found && d >= best)) continue;
    float dD = -w[0]*sinf(th) + w[1]*cosf(th);
    best = d; found = true;
    H(0,0) = -w[0]/D;  H(0,1) = -w[1]/D;  H(0,2) = (-w[0]*dsx - w[1]*dsy)/D - d*dD/D;
  }
  h = best;
  return found;
}

void CorrectionUpdate(const BLA::Matrix<2> &z, float weq1[3], float weq2[3], BLA::Matrix<3> &xhat, BLA::Matrix<3,3> &Phat, BLA::Matrix<2> &nu, BLA::Matrix<2,2> &S) {
  S.Fill(0); nu.Fill(0);
  uint8_t step = g_step;
  g_step = (g_step + 1) % N_CORR;
  int k;                                                // which sensor corrects this sample
  if      (step == 0)          k = 0;                   // front
  else if (step == N_CORR/2)   k = 1;                   // lateral
  else return;

  if (!USE_SENSOR[k]) return;
  if (fabsf(g_omega) > OMEGA_MAX) return;               // rotating: the readings do not follow the wall model
  float zk = (k == 0) ? CalibrateFront(z(0)) : CalibrateSide(z(1));
  if (isnan(zk)) return;                                // outside the calibrated range, or a drop-out
  float h; BLA::Matrix<1,3> H;
  if (!SensorModel(xhat, k, weq1, weq2, h, H)) return;  // the sensor sees no wall

  float R = (k == 0) ? ReadingVariance(z(0), CF_C2, CF_C1) : ReadingVariance(z(1), CAL_C2, CAL_C1);
  BLA::Matrix<1,1> HPHt = H * Phat * ~H;
  nu(k)  = zk - h;
  S(k,k) = HPHt(0,0) + R;
  if (nu(k)*nu(k) > GATE*S(k,k)) return;                // innovation gate (3 sigma)

  BLA::Matrix<3,1> K = Phat * ~H * (1.0f / S(k,k));
  xhat += K * nu(k);
  Phat -= K * (H * Phat);
}
