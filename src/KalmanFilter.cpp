#include "KalmanFilter.h"
#include <cmath>
#include <iostream>

KalmanFilter::KalmanFilter() {
    // Initialize 9-state filter
    // States: [px, py, vx, vy, yaw, ba_x, ba_y, bg_z, speed]
    // We'll use 8 states (removing redundant speed, compute from vx,vy)
    
    const int STATE_SIZE = 8;
    
    x = Eigen::VectorXd::Zero(STATE_SIZE);
    P = Eigen::MatrixXd::Identity(STATE_SIZE, STATE_SIZE);
    Q = Eigen::MatrixXd::Identity(STATE_SIZE, STATE_SIZE);
    R_gps = Eigen::MatrixXd::Identity(2, 2);
    
    // Initial covariance - how uncertain we are about initial state
    P(0, 0) = 10.0;    // position x (m²)
    P(1, 1) = 10.0;    // position y (m²)
    P(2, 2) = 1.0;     // velocity x (m/s)²
    P(3, 3) = 1.0;     // velocity y (m/s)²
    P(4, 4) = 0.5;     // yaw (rad²) ~30 degrees uncertainty
    P(5, 5) = 0.5;     // accel bias x - we have rough estimate
    P(6, 6) = 0.5;     // accel bias y
    P(7, 7) = 0.01;    // gyro bias z - we have rough estimate
    
    // Process noise - how much state changes unexpectedly per second
    // These get multiplied by dt in predict()
    Q(0, 0) = 0.1;     // position noise (integration error)
    Q(1, 1) = 0.1;     // position noise
    Q(2, 2) = 2.0;     // velocity noise (accelerometer noise)
    Q(3, 3) = 2.0;     // velocity noise
    Q(4, 4) = 0.05;    // yaw noise (gyro noise)
    Q(5, 5) = 0.001;   // accel bias random walk (slow drift)
    Q(6, 6) = 0.001;   // accel bias random walk
    Q(7, 7) = 0.0001;  // gyro bias random walk (very slow drift)
    
    // GPS measurement noise
    R_gps(0, 0) = 16.0;  // ~4m standard deviation
    R_gps(1, 1) = 16.0;
}

void KalmanFilter::init(double start_x, double start_y, double start_yaw) {
    x(0) = start_x;
    x(1) = start_y;
    x(2) = 0.0;  // vx
    x(3) = 0.0;  // vy
    x(4) = start_yaw;
    x(5) = 0.0;  // accel bias x (will be estimated)
    x(6) = 0.0;  // accel bias y
    x(7) = 0.0;  // gyro bias z
}

void KalmanFilter::initWithBiases(double start_x, double start_y, double start_yaw,
                                   double accel_bias_x, double accel_bias_y, double gyro_bias_z) {
    x(0) = start_x;
    x(1) = start_y;
    x(2) = 0.0;
    x(3) = 0.0;
    x(4) = start_yaw;
    x(5) = accel_bias_x;
    x(6) = accel_bias_y;
    x(7) = gyro_bias_z;
    
    // Since we initialized with known biases, reduce their uncertainty
    P(5, 5) = 0.1;
    P(6, 6) = 0.1;
    P(7, 7) = 0.001;
}

void KalmanFilter::predict(double accel_x, double accel_y, double gyro_z, double dt) {
    if (dt <= 0 || dt > 1.0) return;  // Sanity check
    
    // Extract current state
    double px = x(0);
    double py = x(1);
    double vx = x(2);
    double vy = x(3);
    double yaw = x(4);
    double ba_x = x(5);
    double ba_y = x(6);
    double bg_z = x(7);
    
    // Apply bias correction to IMU measurements
    double accel_x_corrected = accel_x - ba_x;
    double accel_y_corrected = accel_y - ba_y;
    double gyro_z_corrected = gyro_z - bg_z;
    
    // Transform body-frame acceleration to global frame
    // Body X (forward) -> Global
    // Body Y (left) -> Global
    double cos_yaw = std::cos(yaw);
    double sin_yaw = std::sin(yaw);
    
    double ax_global = accel_x_corrected * cos_yaw - accel_y_corrected * sin_yaw;
    double ay_global = accel_x_corrected * sin_yaw + accel_y_corrected * cos_yaw;
    
    // State prediction (simple kinematic model)
    // Position update
    x(0) = px + vx * dt + 0.5 * ax_global * dt * dt;
    x(1) = py + vy * dt + 0.5 * ay_global * dt * dt;
    
    // Velocity update
    x(2) = vx + ax_global * dt;
    x(3) = vy + ay_global * dt;
    
    // Heading update
    x(4) = yaw + gyro_z_corrected * dt;
    x(4) = normalizeAngle(x(4));
    
    // Biases evolve as random walk (no change in prediction, just uncertainty grows)
    // x(5), x(6), x(7) stay the same
    
    // Jacobian of state transition (linearized)
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(8, 8);
    
    // Position depends on velocity
    F(0, 2) = dt;  // dpx/dvx
    F(1, 3) = dt;  // dpy/dvy
    
    // Position depends on yaw (through acceleration rotation)
    F(0, 4) = (-accel_x_corrected * sin_yaw - accel_y_corrected * cos_yaw) * dt * dt * 0.5;
    F(1, 4) = ( accel_x_corrected * cos_yaw - accel_y_corrected * sin_yaw) * dt * dt * 0.5;
    
    // Velocity depends on yaw
    F(2, 4) = (-accel_x_corrected * sin_yaw - accel_y_corrected * cos_yaw) * dt;
    F(3, 4) = ( accel_x_corrected * cos_yaw - accel_y_corrected * sin_yaw) * dt;
    
    // Velocity depends on accel biases
    F(2, 5) = -cos_yaw * dt;  // dvx/dba_x
    F(2, 6) =  sin_yaw * dt;  // dvx/dba_y
    F(3, 5) = -sin_yaw * dt;  // dvy/dba_x
    F(3, 6) = -cos_yaw * dt;  // dvy/dba_y
    
    // Yaw depends on gyro bias
    F(4, 7) = -dt;  // dyaw/dbg_z
    
    // Process noise scaled by dt
    Eigen::MatrixXd Q_scaled = Q * dt;
    
    // Covariance prediction
    P = F * P * F.transpose() + Q_scaled;
}

void KalmanFilter::updateGPS(double gps_x, double gps_y) {
    // Measurement matrix: GPS measures position directly
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, 8);
    H(0, 0) = 1.0;  // Measure px
    H(1, 1) = 1.0;  // Measure py
    
    // Measurement
    Eigen::Vector2d z(gps_x, gps_y);
    
    // Innovation (measurement residual)
    Eigen::Vector2d y = z - H * x;
    
    // Innovation covariance
    Eigen::MatrixXd S = H * P * H.transpose() + R_gps;
    
    // Kalman gain
    Eigen::MatrixXd K = P * H.transpose() * S.inverse();
    
    // State update
    x = x + K * y;
    x(4) = normalizeAngle(x(4));
    
    // Covariance update (Joseph form for numerical stability)
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(8, 8);
    Eigen::MatrixXd IKH = I - K * H;
    P = IKH * P * IKH.transpose() + K * R_gps * K.transpose();
}

void KalmanFilter::updateGPS(double gps_x, double gps_y, double gps_cov) {
    // Use provided covariance
    Eigen::MatrixXd R_dynamic(2, 2);
    R_dynamic << gps_cov, 0,
                 0, gps_cov;
    
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, 8);
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;
    
    Eigen::Vector2d z(gps_x, gps_y);
    Eigen::Vector2d y = z - H * x;
    
    Eigen::MatrixXd S = H * P * H.transpose() + R_dynamic;
    Eigen::MatrixXd K = P * H.transpose() * S.inverse();
    
    x = x + K * y;
    x(4) = normalizeAngle(x(4));
    
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(8, 8);
    P = (I - K * H) * P;
}

void KalmanFilter::updateHeading(double measured_yaw, double variance) {
    // Direct heading measurement (from quaternion)
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 8);
    H(0, 4) = 1.0;  // Measure yaw directly
    
    Eigen::MatrixXd R_heading(1, 1);
    R_heading << variance;
    
    Eigen::VectorXd z(1);
    z << measured_yaw;
    
    // Innovation with angle wrapping
    Eigen::VectorXd y = z - H * x;
    y(0) = normalizeAngle(y(0));
    
    Eigen::MatrixXd S = H * P * H.transpose() + R_heading;
    Eigen::MatrixXd K = P * H.transpose() * S.inverse();
    
    x = x + K * y;
    x(4) = normalizeAngle(x(4));
    
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(8, 8);
    P = (I - K * H) * P;
}

void KalmanFilter::updateNHC() {
    // Non-Holonomic Constraint: Lateral velocity should be zero
    // In body frame: v_lateral = -vx*sin(yaw) + vy*cos(yaw) = 0
    
    double yaw = x(4);
    double sin_yaw = std::sin(yaw);
    double cos_yaw = std::cos(yaw);
    
    // Measurement: expected lateral velocity is 0
    Eigen::VectorXd z(1);
    z << 0.0;
    
    // Measurement matrix
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 8);
    H(0, 2) = -sin_yaw;  // d(v_lat)/d(vx)
    H(0, 3) =  cos_yaw;  // d(v_lat)/d(vy)
    
    // Small measurement noise (we're confident car doesn't slip much)
    Eigen::MatrixXd R_nhc(1, 1);
    R_nhc << 0.1;  // Allow some slip
    
    // Current lateral velocity
    double v_lateral = -x(2) * sin_yaw + x(3) * cos_yaw;
    
    Eigen::VectorXd y(1);
    y << (0.0 - v_lateral);
    
    Eigen::MatrixXd S = H * P * H.transpose() + R_nhc;
    Eigen::MatrixXd K = P * H.transpose() * S.inverse();
    
    x = x + K * y;
    x(4) = normalizeAngle(x(4));
    
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(8, 8);
    P = (I - K * H) * P;
}

void KalmanFilter::updateZUPT() {
    // Zero Velocity Update: When stationary, velocity is zero
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, 8);
    H(0, 2) = 1.0;  // Measure vx
    H(1, 3) = 1.0;  // Measure vy
    
    Eigen::Vector2d z(0.0, 0.0);
    
    // Very confident we're stopped
    Eigen::MatrixXd R_zupt(2, 2);
    R_zupt << 0.01, 0,
              0, 0.01;
    
    Eigen::Vector2d y = z - H * x;
    
    Eigen::MatrixXd S = H * P * H.transpose() + R_zupt;
    Eigen::MatrixXd K = P * H.transpose() * S.inverse();
    
    x = x + K * y;
    
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(8, 8);
    P = (I - K * H) * P;
}

void KalmanFilter::updateCourseFromGPS(double course_yaw, double speed) {
    // Only trust GPS course when moving fast enough
    if (speed < 2.0) return;  // Don't update if moving slowly
    
    // Variance decreases with speed (more accurate at high speed)
    double variance = 0.5 / (speed * speed);  // Smaller variance at high speed
    variance = std::max(variance, 0.01);       // Minimum variance
    variance = std::min(variance, 1.0);        // Maximum variance
    
    updateHeading(course_yaw, variance);
}

double KalmanFilter::normalizeAngle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}