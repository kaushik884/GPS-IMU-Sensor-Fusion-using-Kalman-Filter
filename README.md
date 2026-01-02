# GPS-IMU Sensor Fusion using Extended Kalman Filter

A C++ implementation of an Extended Kalman Filter (EKF) for fusing GPS and IMU data to estimate vehicle position, velocity, and heading. Designed to handle extended GPS outages (e.g., tunnels) using IMU dead-reckoning with bias estimation.

## Features

- **8-state EKF**: Position (x,y), velocity (vx,vy), heading, and sensor biases (accel_x, accel_y, gyro_z)
- **Quaternion-based heading**: Uses IMU's onboard orientation filter for robust heading estimates
- **Automatic bias estimation**: Filter estimates and corrects for IMU biases online
- **Constraint updates**: 
  - ZUPT (Zero Velocity Update) when stationary
  - NHC (Non-Holonomic Constraint) to prevent lateral drift
- **GPS course updates**: Uses GPS velocity vector to correct heading when moving

## Project Structure

```
kalman_filter/
├── main.cpp           # Main fusion loop
├── KalmanFilter.h/cpp # EKF implementation
├── DataLoader.h/cpp   # CSV data loading
├── Tools.h            # Coordinate conversion & quaternion utilities
├── Calibration.h      # Magnetometer calibration (optional)
├── CMakeLists.txt     # Build configuration
├── plot_results.py    # Python visualization script
└── README.md
```

## Dependencies

- **C++17** compiler (g++ or clang++)
- **Eigen3** linear algebra library
- **Python 3** with numpy, pandas, matplotlib (for plotting)

### Install Dependencies (Ubuntu)

```bash
sudo apt update
sudo apt install build-essential cmake libeigen3-dev
pip install numpy pandas matplotlib
```

## Building

```bash
mkdir build && cd build
cmake ..
make
```

## Data Format

### IMU CSV (`imu_tunnel.csv`)
```
timestamp,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z,quat_w,quat_x,quat_y,quat_z
```

### GPS CSV (`gps_tunnel.csv`)
```
timestamp,lat,lon,alt
```

## Running

1. **Update data paths** in `main.cpp` (lines 54-55) to point to your CSV files

2. **Run the filter**:
   ```bash
   ./build/gps_imu_fusion
   ```

3. **Visualize results**:
   ```bash
   python plot_results.py
   ```

## Output

- `fused_output.csv`: Filtered trajectory with columns:
  ```
  timestamp,x,y,vx,vy,yaw,speed,accel_bias_x,accel_bias_y,gyro_bias_z,gps_available
  ```

- Generated plots:
  - `trajectory_comparison.png`: GPS vs IMU vs Fused trajectories
  - `tunnel_highlighted.png`: Trajectory with GPS outage section marked
  - `state_evolution.png`: Speed, heading, and bias estimates over time

## Tuning

Key parameters to adjust in `KalmanFilter.cpp`:

| Parameter | Location | Description |
|-----------|----------|-------------|
| `Q` matrix | Constructor | Process noise - increase for noisier IMU |
| `R_gps` | Constructor | GPS measurement noise - increase for poor GPS |
| `P` initial | Constructor | Initial state uncertainty |

Bias values in `main.cpp` (calibrate from stationary data using the correction.py file):
```cpp
const double ACCEL_BIAS_X = -0.543;  // m/s²
const double GYRO_BIAS_Z = -0.0358;  // rad/s
```

## License

MIT