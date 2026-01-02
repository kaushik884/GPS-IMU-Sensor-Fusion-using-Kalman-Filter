#include <vector>

struct IMUMeasurement {
    double timestamp; // time_sec + time_nanosec/1e9
    double ax, ay, az; // Accelerometer
    double gx, gy, gz; // Gyroscope
    double mx, my, mz; // Magnetometer (Raw)
};

struct GPSMeasurement {
    double timestamp;
    double lat, lon, alt;
};