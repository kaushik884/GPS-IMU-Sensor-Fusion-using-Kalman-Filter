import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import leastsq

# Load the CSV file
file_path = 'imu_data_circles.csv'  # Replace with your file path
data = pd.read_csv(file_path)

# Combine time_sec and time_nanosec into a single time column
data['time'] = data['time_sec'] + data['time_nanosec'] / 1e9

# Ignore the first 30 time_sec and last 30 time_sec
start_time = 1729525384
end_time = 1729525422
data = data[(data['time_sec'] > start_time) & (data['time_sec'] < end_time)]

# Extract magnetometer data and convert to numpy arrays
magnetic_x = data['mag_x'].to_numpy()
magnetic_y = data['mag_y'].to_numpy()

# Hard-iron calibration
x_offset = (magnetic_x.min() + magnetic_x.max()) / 2.0
y_offset = (magnetic_y.min() + magnetic_y.max()) / 2.0
print(f"Hard-Iron Offsets: x_offset = {x_offset}, y_offset = {y_offset}")
calibrated_x = magnetic_x - x_offset
calibrated_y = magnetic_y - y_offset

# Define ellipse fit function for soft-iron calibration
def ellipse_fit(params, x, y):
    x0, y0, a, b, theta = params
    cos_theta, sin_theta = np.cos(theta), np.sin(theta)
    x_trans = cos_theta * (x - x0) + sin_theta * (y - y0)
    y_trans = -sin_theta * (x - x0) + cos_theta * (y - y0)
    return (x_trans / a) ** 2 + (y_trans / b) ** 2 - 1

# Initial guess for ellipse parameters
initial_guess = [0, 0, np.std(calibrated_x), np.std(calibrated_y), 0]

# Perform least-squares ellipse fitting
params, _ = leastsq(ellipse_fit, initial_guess, args=(calibrated_x, calibrated_y))
x0, y0, a, b, theta = params

# Construct rotation matrix
cos_theta, sin_theta = np.cos(theta), np.sin(theta)
R = np.array([[cos_theta, -sin_theta], [sin_theta, cos_theta]])
print(f"Soft-Iron Parameters: x0 = {x0}, y0 = {y0}, a = {a}, b = {b}, theta = {theta}")