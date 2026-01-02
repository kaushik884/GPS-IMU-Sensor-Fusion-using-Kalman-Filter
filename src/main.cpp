#include <iostream>
#include <fstream>
#include <vector>
#include <iomanip>
#include <cmath>

#include "DataLoader.h"
#include "KalmanFilter.h"
#include "Tools.h"

// =============================================================================
// IMU BIASES - From your Python notebook analysis (first 170s stationary data)
// =============================================================================
const double ACCEL_BIAS_X = -0.543;     // m/s² (THIS IS THE BIG ONE!)
const double ACCEL_BIAS_Y =  0.034;     // m/s²
const double ACCEL_BIAS_Z =  0.283;     // m/s²
const double GYRO_BIAS_X  = -0.00153;   // rad/s
const double GYRO_BIAS_Y  = -0.00750;   // rad/s
const double GYRO_BIAS_Z  = -0.0358;    // rad/s (THIS IS THE BIG ONE!)

const double GRAVITY = 9.81;

// =============================================================================
// STATIONARY DETECTION THRESHOLDS
// =============================================================================
const double ACCEL_STATIONARY_THRESH = 0.5;  // m/s² deviation from gravity
const double GYRO_STATIONARY_THRESH = 0.08;  // rad/s

bool isStationary(double accel_x, double accel_y, double accel_z, 
                  double gyro_x, double gyro_y, double gyro_z) {
    double accel_mag = std::sqrt(accel_x*accel_x + accel_y*accel_y + accel_z*accel_z);
    double gyro_mag = std::sqrt(gyro_x*gyro_x + gyro_y*gyro_y + gyro_z*gyro_z);
    
    bool accelStatic = std::abs(accel_mag - GRAVITY) < ACCEL_STATIONARY_THRESH;
    bool gyroStatic = gyro_mag < GYRO_STATIONARY_THRESH;
    
    return accelStatic && gyroStatic;
}

int main() {
    std::cout << "=== GPS-IMU Kalman Filter Fusion ===" << std::endl;
    std::cout << "Using biases from stationary calibration:" << std::endl;
    std::cout << "  Accel X bias: " << ACCEL_BIAS_X << " m/s²" << std::endl;
    std::cout << "  Accel Y bias: " << ACCEL_BIAS_Y << " m/s²" << std::endl;
    std::cout << "  Gyro Z bias:  " << GYRO_BIAS_Z << " rad/s" << std::endl;
    std::cout << std::endl;

    // =========================================================================
    // 1. LOAD DATA
    // =========================================================================
    std::cout << "Loading sensor data..." << std::endl;
    
    // UPDATE THESE PATHS to match your system
    std::vector<IMUData> imuLog = DataLoader::loadIMU("/home/kaushik/Coding/Kalman Filter/data/imu_tunnel.csv");
    std::vector<GPSData> gpsLog = DataLoader::loadGPS("/home/kaushik/Coding/Kalman Filter/data/gps_tunnel.csv");

    if (imuLog.empty()) {
        std::cerr << "Error: Could not load IMU data!" << std::endl;
        return -1;
    }
    if (gpsLog.empty()) {
        std::cerr << "Error: Could not load GPS data!" << std::endl;
        return -1;
    }
    
    std::cout << "Loaded " << imuLog.size() << " IMU samples" << std::endl;
    std::cout << "Loaded " << gpsLog.size() << " GPS samples" << std::endl;

    // =========================================================================
    // 2. SETUP COORDINATE ORIGIN
    // =========================================================================
    double lat0 = gpsLog[0].latitude;
    double lon0 = gpsLog[0].longitude;
    std::cout << "Origin: (" << std::fixed << std::setprecision(6) 
              << lat0 << ", " << lon0 << ")" << std::endl;

    // =========================================================================
    // 3. INITIALIZE KALMAN FILTER
    // =========================================================================
    KalmanFilter kf;
    bool is_initialized = false;
    
    // =========================================================================
    // 4. OPEN OUTPUT FILE
    // =========================================================================
    std::ofstream resultFile("fused_output.csv");
    resultFile << "timestamp,x,y,vx,vy,yaw,speed,accel_bias_x,accel_bias_y,gyro_bias_z,gps_available\n";
    
    // =========================================================================
    // 5. MAIN FUSION LOOP
    // =========================================================================
    size_t gpsIdx = 0;
    double lastTimestamp = imuLog[0].timestamp;
    double lastGpsTime = 0;
    int imuCount = 0;
    int gpsUpdateCount = 0;
    int zuptCount = 0;
    int nhcCount = 0;
    
    std::cout << "\nStarting sensor fusion..." << std::endl;
    
    for (const auto& imu : imuLog) {
        imuCount++;
        
        // Calculate dt
        double dt = imu.timestamp - lastTimestamp;
        if (dt <= 0 || dt > 1.0) {
            lastTimestamp = imu.timestamp;
            continue;  // Skip bad timestamps
        }
        lastTimestamp = imu.timestamp;
        
        // =====================================================================
        // PHASE 1: INITIALIZATION (Wait for motion + GPS)
        // =====================================================================
        if (!is_initialized) {
            // Advance GPS index to current time
            while (gpsIdx < gpsLog.size() && gpsLog[gpsIdx].timestamp <= imu.timestamp) {
                Point currentPos = Tools::llaToLocal(gpsLog[gpsIdx].latitude, 
                                                      gpsLog[gpsIdx].longitude, 
                                                      lat0, lon0);
                
                double dist = std::sqrt(currentPos.x * currentPos.x + currentPos.y * currentPos.y);
                
                // Initialize when we've moved 3+ meters
                if (dist > 3.0) {
                    // Get initial heading from quaternion
                    double initYaw = Tools::quaternionToYaw(imu.quat_w, imu.quat_x, 
                                                            imu.quat_y, imu.quat_z);
                    
                    // Alternative: heading from GPS motion vector
                    // double initYaw = std::atan2(currentPos.y, currentPos.x);
                    
                    std::cout << "Initializing filter:" << std::endl;
                    std::cout << "  Position: (" << currentPos.x << ", " << currentPos.y << ")" << std::endl;
                    std::cout << "  Heading: " << initYaw * 180.0 / M_PI << " degrees" << std::endl;
                    
                    // Initialize with known biases from calibration
                    kf.initWithBiases(currentPos.x, currentPos.y, initYaw,
                                      ACCEL_BIAS_X, ACCEL_BIAS_Y, GYRO_BIAS_Z);
                    
                    is_initialized = true;
                    lastGpsTime = gpsLog[gpsIdx].timestamp;
                }
                gpsIdx++;
            }
            continue;  // Don't process until initialized
        }
        
        // =====================================================================
        // PHASE 2: PREDICTION STEP
        // =====================================================================
        
        // Get yaw from quaternion (this is key - use IMU's orientation filter!)
        double quat_yaw = Tools::quaternionToYaw(imu.quat_w, imu.quat_x, 
                                                  imu.quat_y, imu.quat_z);
        
        // Remove gravity from accelerometer using quaternion orientation
        double ax_nograv, ay_nograv, az_nograv;
        Tools::removeGravity(imu.accel_x, imu.accel_y, imu.accel_z,
                             imu.quat_w, imu.quat_x, imu.quat_y, imu.quat_z,
                             GRAVITY,
                             ax_nograv, ay_nograv, az_nograv);
        
        // Apply static bias corrections (on top of gravity removal)
        double accel_x_corrected = ax_nograv - ACCEL_BIAS_X;
        double accel_y_corrected = ay_nograv - ACCEL_BIAS_Y;
        double gyro_z_corrected = imu.gyro_z - GYRO_BIAS_Z;
        
        // Predict step: propagate state using corrected IMU
        kf.predict(accel_x_corrected, accel_y_corrected, gyro_z_corrected, dt);
        
        // =====================================================================
        // PHASE 3: HEADING UPDATE FROM QUATERNION
        // =====================================================================
        // The quaternion from the IMU's onboard filter is more accurate than
        // pure gyro integration, especially during GPS outages
        double heading_variance = 0.01;  // Trust the quaternion reasonably well
        kf.updateHeading(quat_yaw, heading_variance);
        
        // =====================================================================
        // PHASE 4: CONSTRAINT UPDATES
        // =====================================================================
        double speed = kf.getSpeed();
        
        // Check if stationary
        bool stationary = isStationary(imu.accel_x, imu.accel_y, imu.accel_z,
                                        imu.gyro_x, imu.gyro_y, imu.gyro_z);
        
        if (stationary || speed < 0.5) {
            // Zero Velocity Update
            kf.updateZUPT();
            zuptCount++;
        } else {
            // Non-Holonomic Constraint (car can't move sideways)
            kf.updateNHC();
            nhcCount++;
        }
        
        // =====================================================================
        // PHASE 5: GPS UPDATE (when available)
        // =====================================================================
        bool gpsAvailable = false;
        
        while (gpsIdx < gpsLog.size() && gpsLog[gpsIdx].timestamp <= imu.timestamp) {
            Point localGPS = Tools::llaToLocal(gpsLog[gpsIdx].latitude, 
                                                gpsLog[gpsIdx].longitude, 
                                                lat0, lon0);
            
            // Position update
            kf.updateGPS(localGPS.x, localGPS.y);
            gpsAvailable = true;
            gpsUpdateCount++;
            
            // Course update from GPS (if moving fast enough)
            if (gpsIdx > 0) {
                Point prevGPS = Tools::llaToLocal(gpsLog[gpsIdx-1].latitude, 
                                                   gpsLog[gpsIdx-1].longitude, 
                                                   lat0, lon0);
                double dx = localGPS.x - prevGPS.x;
                double dy = localGPS.y - prevGPS.y;
                double gps_dist = std::sqrt(dx*dx + dy*dy);
                double gps_dt = gpsLog[gpsIdx].timestamp - gpsLog[gpsIdx-1].timestamp;
                
                if (gps_dist > 0.5 && gps_dt > 0) {
                    double gps_speed = gps_dist / gps_dt;
                    double course_yaw = std::atan2(dy, dx);
                    kf.updateCourseFromGPS(course_yaw, gps_speed);
                }
            }
            
            lastGpsTime = gpsLog[gpsIdx].timestamp;
            gpsIdx++;
        }
        
        // =====================================================================
        // PHASE 6: LOGGING
        // =====================================================================
        // Log every 10th sample to reduce file size
        if (imuCount % 10 == 0) {
            resultFile << std::fixed << std::setprecision(6)
                       << imu.timestamp << ","
                       << kf.getX() << ","
                       << kf.getY() << ","
                       << kf.getVx() << ","
                       << kf.getVy() << ","
                       << kf.getYaw() << ","
                       << kf.getSpeed() << ","
                       << kf.getAccelBiasX() << ","
                       << kf.getAccelBiasY() << ","
                       << kf.getGyroBiasZ() << ","
                       << (gpsAvailable ? 1 : 0) << "\n";
        }
        
        // Progress indicator
        if (imuCount % 50000 == 0) {
            double timeSinceGPS = imu.timestamp - lastGpsTime;
            std::cout << "  Processed " << imuCount << " samples, "
                      << "speed=" << std::fixed << std::setprecision(1) << speed << " m/s, "
                      << "time since GPS=" << timeSinceGPS << "s" << std::endl;
        }
    }
    
    // =========================================================================
    // 6. SUMMARY
    // =========================================================================
    resultFile.close();
    
    std::cout << "\n=== Summary ===" << std::endl;
    std::cout << "Total IMU samples:  " << imuCount << std::endl;
    std::cout << "GPS updates:        " << gpsUpdateCount << std::endl;
    std::cout << "ZUPT updates:       " << zuptCount << std::endl;
    std::cout << "NHC updates:        " << nhcCount << std::endl;
    std::cout << "\nFinal estimated biases:" << std::endl;
    std::cout << "  Accel X bias: " << kf.getAccelBiasX() << " m/s²" << std::endl;
    std::cout << "  Accel Y bias: " << kf.getAccelBiasY() << " m/s²" << std::endl;
    std::cout << "  Gyro Z bias:  " << kf.getGyroBiasZ() << " rad/s" << std::endl;
    std::cout << "\nResults saved to fused_output.csv" << std::endl;

    return 0;
}