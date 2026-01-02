#include "DataLoader.h"

std::vector<IMUData> DataLoader::loadIMU(const std::string& filename) {
    std::vector<IMUData> data;
    std::ifstream file(filename);

    if (!file.is_open()) {
        std::cerr << "Error: Could not open file " << filename << std::endl;
        return data;
    }

    std::string line;
    // Skip the header row
    std::getline(file, line);

    while (std::getline(file, line)) {
        std::stringstream ss(line);
        std::string val;
        std::vector<std::string> row;

        // Split by comma
        while (std::getline(ss, val, ',')) {
            row.push_back(val);
        }

        // Expected CSV columns (adjust indices based on your actual CSV):
        // 0: timestamp
        // 1: acc_x, 2: acc_y, 3: acc_z
        // 4: gyro_x, 5: gyro_y, 6: gyro_z
        // 7: quat_w, 8: quat_x, 9: quat_y, 10: quat_z
        
        if (row.size() >= 11) {
            try {
                IMUData d;
                d.timestamp = std::stod(row[0]);
                
                // Accelerometer
                d.accel_x = std::stod(row[1]);
                d.accel_y = std::stod(row[2]);
                d.accel_z = std::stod(row[3]);
                
                // Gyroscope
                d.gyro_x = std::stod(row[4]);
                d.gyro_y = std::stod(row[5]);
                d.gyro_z = std::stod(row[6]);
                
                // Quaternion (w, x, y, z)
                d.quat_w = std::stod(row[7]);
                d.quat_x = std::stod(row[8]);
                d.quat_y = std::stod(row[9]);
                d.quat_z = std::stod(row[10]);

                data.push_back(d);
            } catch (const std::exception& e) {
                std::cerr << "Warning: Skipping malformed IMU line" << std::endl;
            }
        }
    }
    
    std::cout << "Loaded " << data.size() << " IMU measurements." << std::endl;
    return data;
}

std::vector<GPSData> DataLoader::loadGPS(const std::string& filename) {
    std::vector<GPSData> data;
    std::ifstream file(filename);

    if (!file.is_open()) {
        std::cerr << "Error: Could not open " << filename << std::endl;
        return data;
    }

    std::string line;
    int lineNum = 0;
    
    // Skip header
    if (std::getline(file, line)) {
        lineNum++; 
    }

    while (std::getline(file, line)) {
        lineNum++;
        std::stringstream ss(line);
        std::string val;
        std::vector<std::string> row;

        while (std::getline(ss, val, ',')) {
            row.push_back(val);
        }

        // Columns: 0=time, 1=lat, 2=lon, 3=alt
        if (row.size() >= 4) { 
            try {
                if (row[0].empty() || row[1].empty() || row[2].empty()) continue;

                GPSData d;
                d.timestamp = std::stod(row[0]);
                d.latitude  = std::stod(row[1]);
                d.longitude = std::stod(row[2]);
                d.altitude  = std::stod(row[3]);

                data.push_back(d);

            } catch (const std::invalid_argument& e) {
                std::cerr << "Skipping Line " << lineNum << ": Invalid Number Format." << std::endl;
            } catch (const std::out_of_range& e) {
                std::cerr << "Skipping Line " << lineNum << ": Number out of range." << std::endl;
            }
        }
    }
    std::cout << "Successfully loaded " << data.size() << " GPS points." << std::endl;
    return data;
}