#ifndef ROBOT_H
#define ROBOT_H

/*
 * ROBOT Class
 *
 * Class incorporating the robot. This class is used to define state machines,
 * control algorithms, sensor readings,...
 * It should be interfaced with the communicator to send data to the world.
 *
 */

#include "mecotron.h" // Include MECOTRON header
#include <BasicLinearAlgebra.h> // Include BasicLinearAlgebra to make matrix manipulations easier
#include "state_estimator.h" // Include template to make state estimation implementation easier

//#define SWIVEL
// or
//#define PENDULUM
#include <trajectory.h> // Include trajectory, for assignment 5


class Robot : public MECOtron {
  private:
   // Class variables
    Trajectory trajectory; // define the reference trajectory object

    // Kalman filter
    BLA::Matrix<3> _xhat;       // state estimate vector
    BLA::Matrix<3,3> _Phat;     // state estimate covariance
    BLA::Matrix<2> _nu;         // innovation vector
    BLA::Matrix<2,2> _S;        // innovation covariance

    float _weq1 [3];
    float _weq2 [3];

    // Wheel velocity controller (PI, same discrete controller as Assignment 3, not changed)
    float errorA[2] = {0.0, 0.0};
    float errorB[2] = {0.0, 0.0};
    float controlA[2] = {0.0, 0.0};
    float controlB[2] = {0.0, 0.0};
    const float Kp = 0.4;
    const float Ki = 20.0;
    const float n0d0 = Kp + Ki*TSAMPLE/2;   // 0.5
    const float n1d0 = Ki*TSAMPLE;          // 0.2 (kept as in A3 template form)
    const float n2d0 = -Kp + Ki*TSAMPLE/2;  // -0.3
    const float d2d0 = -1.0;

    float _prevPosA = 0.0, _prevPosB = 0.0;   // encoder positions of the previous sample (prediction input)
    // Wall set-up after Button 1: the walls are the AVERAGE of N_INIT_WALL calibrated readings (robot standing still, 1 s)
    static const uint16_t N_INIT_WALL = 100;
    bool _initDone = true;
    uint16_t _initCount = 0, _initNF = 0, _initNS = 0;
    float _initSumF = 0.0, _initSumS = 0.0;
    float _phi0 = 0.0;          // wheel-odometry heading at the moment Button 0 is pressed [rad]
    const float K_PHI = 2.0;    // heading feedback gain [1/s]

    // Measurement to state conversion
    const float Meas2State = -1.0/R_WHEEL;

  public:
    // Constructor
    Robot() { }

    void control();

    // General functions
    bool init();  // Set up the robot


    bool moveEnabled();
    bool StateEstimationEnabled();

    void resetController();
    void resetKalmanFilter();

    void button0callback();
    void button1callback();


};

#endif // ROBOT_H
