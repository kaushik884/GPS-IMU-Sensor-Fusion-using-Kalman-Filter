#include <Eigen/Dense>
#include <cmath>

struct MagCalibration {
    // 1. Hard Iron Bias (Combined x_offset + x0)
    Eigen::Vector2d bias;

    // 2. Soft Iron Matrix
    Eigen::Matrix2d soft_iron_matrix;

    // This function sets up the matrix using your Python values
    void setup(double x_off, double x0, double y_off, double y0, 
               double a, double b, double theta) {
        
        // Total Bias
        bias << (x_off + x0), (y_off + y0);

        // Rotation Matrix (using theta)
        Eigen::Matrix2d R;
        R << cos(theta), -sin(theta),
             sin(theta),  cos(theta);

        // Scaling Matrix (Scale the 'b' axis to match 'a')
        Eigen::Matrix2d S;
        S << 1.0, 0.0,
             0.0, a / b;

        // Combined Soft Iron Matrix = R * S * R.inverse()
        soft_iron_matrix = R * S * R.inverse();
    }

    // This is the function you call for every IMU reading
    Eigen::Vector2d apply(double raw_x, double raw_y) {
        Eigen::Vector2d raw(raw_x, raw_y);
        
        // Formula: Corrected = Matrix * (Raw - Bias)
        return soft_iron_matrix * (raw - bias);
    }
};