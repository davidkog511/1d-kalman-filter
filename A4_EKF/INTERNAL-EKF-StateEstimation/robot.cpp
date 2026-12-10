/*
 * EXTENDED KALMN FILTER STATE ESTIMATION TEMPLATE
 *
 * This is a template to get you started with the implementation of the state estimation and state feedback control
 * on your own cart.
 *
 */

#include "robot.h"

bool Robot::init() {
  MECOtron::init(); // Initialize the MECOtron

  return true;
}

void Robot::control() {

  float volt_A = 0.0;
  float volt_B = 0.0;
  // Get wheel speeds
  float spA = getSpeedMotorA();
  float spB = getSpeedMotorB();
  float uA = 0.0;  // motor A voltage 
  float uB = 0.0;  // motor B voltage
  BLA::Matrix<2> speedMotor; //control signal
  BLA::Matrix<2> distance_measurements;                     // define a vector of length 2

  speedMotor.Fill(0); //Initialize matrix with zeros
  speedMotor= {spA,spB}; //Initialize matrix with zeros
  
  // Wall set-up (first second after Button 1): average the calibrated readings, no filtering yet. KEEP THE ROBOT STILL.
  if(StateEstimationEnabled() && !_initDone) {
    float cf = CalibrateFront(getFrontDistance()), cs = CalibrateSide(getSideDistance());
    if (!isnan(cf)) { _initSumF += cf; _initNF++; }
    if (!isnan(cs)) { _initSumS += cs; _initNS++; }
    _initCount++;
    _prevPosA = getPositionMotorA(); _prevPosB = getPositionMotorB();
    if (_initCount >= N_INIT_WALL) {
      _weq1[2] = (_initNF >= N_INIT_WALL/2) ? _initSumF/_initNF + 0.080 : NAN;   // + alpha; NaN = no front wall
      _weq2[2] = (_initNS >= N_INIT_WALL/2) ? _initSumS/_initNS + 0.065 : NAN;   // + beta;  NaN = no left wall
      if (isnan(_weq1[2])) message("Front distance outside 7-40 cm or invalid: front wall not used.");
      if (isnan(_weq2[2])) message("Side distance outside 7-40 cm or invalid: left wall not used, move the robot and reset again");
      _initDone = true;
      message("Walls set from the average of the first readings. Filter running.");
    }
  }

  // State estimation
  if(StateEstimationEnabled() && _initDone) {
     
    // Prediction input = encoder position increment / TSAMPLE (exact integral of the encoder motion).
    // The measured wheel speed integrated to -90 deg in the turn where the encoders gave -78 deg (run D_driven_run1).
    float posA = getPositionMotorA(), posB = getPositionMotorB();
    speedMotor = {(posA - _prevPosA)/TSAMPLE, (posB - _prevPosB)/TSAMPLE};
    _prevPosA = posA; _prevPosB = posB;
    PredictionUpdate(speedMotor, _xhat,_Phat);   // do the prediction step -> update _xhat
    
        // Correction step
    distance_measurements(0) = getFrontDistance();
    distance_measurements(1) = getSideDistance();
    CorrectionUpdate(distance_measurements, _weq1, _weq2, _xhat, _Phat, _nu, _S);     // do the correction step -> update _xhat, _Phat, _nu, _S

   }

  // TRAJECTORY TRACKING (independent of the filter): reference v and omega of the swivel trajectory are turned
  // into wheel speed references, the PI velocity controller turns them into motor voltages.
  if(moveEnabled() && _initDone) {   // wait until the walls are set; triggered by 'Button 0' in QRoboticsCenter
    float v_ref = trajectory.v();           // [m/s]
    float w_ref = trajectory.omega();       // [rad/s], positive = counter-clockwise, negative = right turn
    // Heading feedback: wheel-odometry heading (from the encoder positions, no differentiation) versus reference Theta
    float phi_odo = R_WHEEL*(getPositionMotorB() - getPositionMotorA())/L_EFF - _phi0;
    float w_fb = constrain(K_PHI*(trajectory.Theta() - phi_odo), -0.5, 0.5);
    w_ref += w_fb;
    float refA = (v_ref - w_ref*L_EFF/2.0)/R_WHEEL;   // A = left wheel [rad/s]
    float refB = (v_ref + w_ref*L_EFF/2.0)/R_WHEEL;   // B = right wheel [rad/s]
    trajectory.update();                    // next sample of the reference

    float eA = refA - spA;
    float eB = refB - spB;
    uA = n0d0*eA + n1d0*errorA[0] + n2d0*errorA[1] - d2d0*controlA[1];
    uB = n0d0*eB + n1d0*errorB[0] + n2d0*errorB[1] - d2d0*controlB[1];
    uA = constrain(uA, -20.0, 20.0);
    uB = constrain(uB, -20.0, 20.0);
    errorA[1] = errorA[0]; errorB[1] = errorB[0];
    controlA[1] = controlA[0]; controlB[1] = controlB[0];
    errorA[0] = eA; errorB[0] = eB; controlA[0] = uA; controlB[0] = uB;

    setVoltageMotorA(uA);
    setVoltageMotorB(uB);
    writeValue(12, refA);
    writeValue(13, refB);
    writeValue(14, phi_odo);
  }
  else {
    setVoltageMotorA(0.0);
    setVoltageMotorB(0.0);
  }

  // Send useful outputs to QRC
  writeValue(0,_xhat(0));
  writeValue(1,_xhat(1)) ;
  writeValue(2,_xhat(2));
  writeValue(3, spA);
  writeValue(4, spB);
  writeValue(5, getFrontDistance());
  writeValue(6, _nu(1));   // innovation of the LATERAL sensor (the front sensor sees the front wall)
  writeValue(7, getSideDistance());
  writeValue(8, getPositionMotorA());
  writeValue(9, getPositionMotorB());
  writeValue(10, getIMUGyroZ());   // yaw rate of the IMU gyro [rad/s] (heading ground truth: integrate offline, bias from the still period; was DEBUG P(y,y))
  writeValue(11, _S(1,1));      // DEBUG: innovation covariance of the lateral sensor
}


void Robot::resetKalmanFilter() {

  // // UNCOMMENT AND MODIFY LINES BELOW TO IMPLEMENT THE RESET OF THE KALMAN FILTER
  // // Initialize state covariance matrix
  _Phat.Fill(0);      // Initialize the covariance matrix
  _Phat(0,0) = 1e-2;  // Fill the initial covariance matrix, you can change this according to your experiments
  _Phat(1,1) = 2.5e-5;   // (5 mm)^2: the world frame IS the start pose, only the hand placement is uncertain
  _Phat(2,2) = 2.5e-3;   // (0.05 rad = 3 deg)^2

// // Initialize state estimate
  // World frame = start pose of the robot (walls below are computed from the first readings with this assumption)
  _xhat(0) = 0.0;
  _xhat(1) = 0.0;
  _xhat(2) = 0.0;

  // Initialize walls equations parameters
  _weq1[0] = 1;
  _weq1[1] = 0;
  _weq1[2] = NAN;   // set after N_INIT_WALL samples (see control()): average of the calibrated front reading + alpha (0.080 m, ruler)
  _weq2[0] = 0;
  _weq2[1] = 1;
  _weq2[2] = NAN;   // average of the calibrated lateral reading + beta (0.065 m, lateral offset of the lateral sensor from the axle centre line, ruler)
  _initDone = false; _initCount = 0; _initNF = 0; _initNS = 0; _initSumF = 0.0; _initSumS = 0.0;

  _prevPosA = getPositionMotorA();
  _prevPosB = getPositionMotorB();

  // Reset innovation and its covariance matrix
  _S.Fill(0);
  _nu.Fill(0);

}

bool Robot::moveEnabled() {
  return _button_states[0];       // The control is enabled if the state of button 0 is true
}

bool Robot::StateEstimationEnabled() {
  return _button_states[1];
}

void Robot::button0callback() {
  if(toggleButton(0)) {           // Switches the state of button 0 and checks if the new state is true
    _phi0 = R_WHEEL*(getPositionMotorB() - getPositionMotorA())/L_EFF;
    trajectory.reset();           // restart the reference from sample 0
    trajectory.start();
    for(int k=0; k<2; k++) { errorA[k]=0; errorB[k]=0; controlA[k]=0; controlB[k]=0; }
    message("Move enabled.");    // Display a message in the status bar of QRoboticsCenter
  }
  else {
    trajectory.reset();
    message("Control disabled.");
  }
}

void Robot::button1callback() {
  if(toggleButton(1)){
      resetKalmanFilter();            // Reset the state estimator
      message("Kalman filter reset and enabled.");
  }
  else
  {
    message("Kalman filter disabled.");
  }
}
