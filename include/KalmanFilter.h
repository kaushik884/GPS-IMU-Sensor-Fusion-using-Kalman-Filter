#ifndef KALMANFILTER_H
#define KALMANFILTER_H

#include <Eigen/Dense>

/**
 * Extended Kalman Filter for GPS-IMU Fusion
 * 
 * State Vector (9 states):
 *   [0] px      - Position X (meters, local frame)
 *   [1] py      - Position Y (meters, local frame)
 *   [2] vx      - Velocity X (m/s, global frame)
 *   [3] vy      - Velocity Y (m/s, global frame)
 *   [4] yaw     - Heading (radians)
 *   [5] ba_x    - Accelerometer X bias (m/s²)
 *   [6] ba_y    - Accelerometer Y bias (m/s²)
 *   [7] bg_z    - Gyroscope Z bias (rad/s)
 *   [8] speed   - Forward speed (m/s, for NHC)
 */
class KalmanFilter {
public:
    // State vector
    Eigen::VectorXd x;
    
    // Covariance matrix
    Eigen::MatrixXd P;
    
    // Process noise
    Eigen::MatrixXd Q;
    
    // GPS measurement noise
    Eigen::MatrixXd R_gps;

    // Constructor
    KalmanFilter();
    
    // Initialize with starting position and heading
    void init(double start_x, double start_y, double start_yaw);
    
    // Initialize with known biases (from stationary calibration)
    void initWithBiases(double start_x, double start_y, double start_yaw,
                        double accel_bias_x, double accel_bias_y, double gyro_bias_z);
    
    // Prediction step using IMU data
    // accel_x, accel_y: body-frame accelerations (m/s²)
    // gyro_z: yaw rate (rad/s)
    // dt: time step (seconds)
    void predict(double accel_x, double accel_y, double gyro_z, double dt);
    
    // GPS position update
    void updateGPS(double gps_x, double gps_y);
    
    // GPS position update with dynamic covariance
    void updateGPS(double gps_x, double gps_y, double gps_cov);
    
    // Heading update from quaternion (direct observation)
    void updateHeading(double measured_yaw, double variance);
    
    // Non-Holonomic Constraint (no lateral slip)
    void updateNHC();
    
    // Zero Velocity Update (when stationary)
    void updateZUPT();
    
    // Course/heading update from GPS velocity vector
    void updateCourseFromGPS(double course_yaw, double speed);
    
    // Getters for convenience
    double getX() const { return x(0); }
    double getY() const { return x(1); }
    double getVx() const { return x(2); }
    double getVy() const { return x(3); }
    double getYaw() const { return x(4); }
    double getSpeed() const { return std::sqrt(x(2)*x(2) + x(3)*x(3)); }
    double getAccelBiasX() const { return x(5); }
    double getAccelBiasY() const { return x(6); }
    double getGyroBiasZ() const { return x(7); }
    
private:
    // Normalize angle to [-pi, pi]
    double normalizeAngle(double angle);
};

#endif