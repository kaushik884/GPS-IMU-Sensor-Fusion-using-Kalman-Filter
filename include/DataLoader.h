#ifndef DATALOADER_H
#define DATALOADER_H

#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>

struct IMUData {
    double timestamp;
    
    // Raw accelerometer (m/s²)
    double accel_x;
    double accel_y;
    double accel_z;
    
    // Raw gyroscope (rad/s)
    double gyro_x;
    double gyro_y;
    double gyro_z;
    
    // Quaternion orientation (from IMU's onboard filter)
    double quat_w;
    double quat_x;
    double quat_y;
    double quat_z;
};

struct GPSData {
    double timestamp;
    double latitude;
    double longitude;
    double altitude;
};

class DataLoader {
public:
    static std::vector<IMUData> loadIMU(const std::string& filename);
    static std::vector<GPSData> loadGPS(const std::string& filename);
};

#endif