#ifndef TOOLS_H
#define TOOLS_H

#include <cmath>

struct Point {
    double x;
    double y;
};

class Tools {
public:
    /**
     * Convert latitude/longitude to local XY coordinates (meters)
     * Uses equirectangular projection (accurate for small distances)
     */
    static Point llaToLocal(double lat, double lon, double lat0, double lon0) {
        const double EARTH_RADIUS = 6371000.0;  // meters
        const double DEG_TO_RAD = M_PI / 180.0;
        
        Point p;
        p.x = EARTH_RADIUS * (lon - lon0) * DEG_TO_RAD * std::cos(lat0 * DEG_TO_RAD);
        p.y = EARTH_RADIUS * (lat - lat0) * DEG_TO_RAD;
        
        return p;
    }
    
    /**
     * Extract yaw (heading) from quaternion
     * Quaternion format: (w, x, y, z)
     * Returns yaw in radians, range [-pi, pi]
     * 
     * This assumes NED or ENU frame - adjust signs if needed for your IMU
     */
    static double quaternionToYaw(double qw, double qx, double qy, double qz) {
        // Yaw (Z-axis rotation) from quaternion
        // Formula: atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz))
        
        double siny_cosp = 2.0 * (qw * qz + qx * qy);
        double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
        
        return std::atan2(siny_cosp, cosy_cosp);
    }
    
    /**
     * Extract roll, pitch, yaw from quaternion
     * Returns angles in radians
     */
    static void quaternionToEuler(double qw, double qx, double qy, double qz,
                                   double& roll, double& pitch, double& yaw) {
        // Roll (X-axis rotation)
        double sinr_cosp = 2.0 * (qw * qx + qy * qz);
        double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
        roll = std::atan2(sinr_cosp, cosr_cosp);
        
        // Pitch (Y-axis rotation)
        double sinp = 2.0 * (qw * qy - qz * qx);
        if (std::abs(sinp) >= 1)
            pitch = std::copysign(M_PI / 2, sinp);  // Gimbal lock
        else
            pitch = std::asin(sinp);
        
        // Yaw (Z-axis rotation)
        double siny_cosp = 2.0 * (qw * qz + qx * qy);
        double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
        yaw = std::atan2(siny_cosp, cosy_cosp);
    }
    
    /**
     * Remove gravity from accelerometer reading using quaternion orientation
     * Returns gravity-free acceleration in body frame
     * 
     * gravity_magnitude: typically 9.81 m/s²
     */
    static void removeGravity(double ax, double ay, double az,
                               double qw, double qx, double qy, double qz,
                               double gravity_magnitude,
                               double& ax_out, double& ay_out, double& az_out) {
        // Gravity vector in world frame (assuming Z-up)
        double gx_world = 0.0;
        double gy_world = 0.0;
        double gz_world = gravity_magnitude;
        
        // Rotate gravity to body frame using quaternion
        // v' = q * v * q^(-1)
        // For efficiency, we use the rotation matrix form
        
        // Rotation matrix from quaternion (world to body)
        double R00 = 1 - 2*(qy*qy + qz*qz);
        double R01 = 2*(qx*qy + qw*qz);
        double R02 = 2*(qx*qz - qw*qy);
        
        double R10 = 2*(qx*qy - qw*qz);
        double R11 = 1 - 2*(qx*qx + qz*qz);
        double R12 = 2*(qy*qz + qw*qx);
        
        double R20 = 2*(qx*qz + qw*qy);
        double R21 = 2*(qy*qz - qw*qx);
        double R22 = 1 - 2*(qx*qx + qy*qy);
        
        // Gravity in body frame
        double gx_body = R00*gx_world + R01*gy_world + R02*gz_world;
        double gy_body = R10*gx_world + R11*gy_world + R12*gz_world;
        double gz_body = R20*gx_world + R21*gy_world + R22*gz_world;
        
        // Remove gravity
        ax_out = ax - gx_body;
        ay_out = ay - gy_body;
        az_out = az - gz_body;
    }
    
    /**
     * Check if the vehicle is stationary based on IMU readings
     */
    static bool isStationary(double accel_mag, double gyro_mag,
                              double accel_thresh = 0.3,
                              double gyro_thresh = 0.05) {
        const double GRAVITY = 9.81;
        bool accelStatic = std::abs(accel_mag - GRAVITY) < accel_thresh;
        bool gyroStatic = gyro_mag < gyro_thresh;
        return accelStatic && gyroStatic;
    }
    
    /**
     * Normalize angle to [-pi, pi]
     */
    static double normalizeAngle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }
};

#endif