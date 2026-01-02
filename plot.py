import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# --- 1. Load Data ---
# Fused data from C++
fused_df = pd.read_csv('data/fused_output.csv')
# Raw GPS data
gps_df = pd.read_csv('data/gps_tunnel.csv')
# Raw IMU data (to calculate pure dead reckoning)
imu_df = pd.read_csv('data/imu_tunnel.csv')

# --- 2. Convert GPS LLA to Local Meters ---
lat0, lon0 = gps_df['lat'].iloc[0], gps_df['lon'].iloc[0]
gps_x = (gps_df['lon'] - lon0) * np.cos(np.radians(lat0)) * 111319.0
gps_y = (gps_df['lat'] - lat0) * 111000.0

# --- 3. Calculate IMU-Only Trajectory (Dead Reckoning) ---
# Biases from your calibration
ACCEL_BIAS_X = -0.543
GYRO_BIAS_Z = -0.0358

imu_x, imu_y = [0], [0]
vx, vy = 0, 0
yaw = fused_df['yaw'].iloc[0]  # Use initial yaw from KF for fair comparison
last_t = imu_df['timestamp'].iloc[0]

for i in range(1, len(imu_df)):
    t = imu_df['timestamp'].iloc[i]
    dt = t - last_t
    if dt <= 0 or dt > 1.0:
        last_t = t
        continue
    last_t = t
    
    # Apply bias correction
    accel_x = imu_df['acc_x'].iloc[i] - ACCEL_BIAS_X
    gyro_z = imu_df['gyro_z'].iloc[i] - GYRO_BIAS_Z
    
    # Update heading
    yaw += gyro_z * dt
    
    # Update velocity (body frame accel to global)
    ax_global = accel_x * np.cos(yaw)
    ay_global = accel_x * np.sin(yaw)
    vx += ax_global * dt
    vy += ay_global * dt
    
    # Update position
    imu_x.append(imu_x[-1] + vx * dt)
    imu_y.append(imu_y[-1] + vy * dt)

# --- 4. Plotting ---
fig, ax = plt.subplots(1, 3, figsize=(18, 6))

# Plot 1: GPS Only
ax[0].scatter(gps_x, gps_y, color='red', s=5, label='GPS Points')
ax[0].set_xlabel('X (meters)')
ax[0].set_ylabel('Y (meters)')
ax[0].set_title("GPS Only (Sparse/Jittery)")
ax[0].axis('equal')
ax[0].grid(True, alpha=0.3)
ax[0].legend()

# Plot 2: IMU Only (Dead Reckoning)
ax[1].plot(imu_x, imu_y, color='orange', linewidth=1, label='Dead Reckoning')
ax[1].scatter(imu_x[0], imu_y[0], color='green', s=100, marker='o', label='Start', zorder=5)
ax[1].scatter(imu_x[-1], imu_y[-1], color='red', s=100, marker='x', label='End', zorder=5)
ax[1].set_xlabel('X (meters)')
ax[1].set_ylabel('Y (meters)')
ax[1].set_title("IMU Only (Drifts Over Time)")
ax[1].axis('equal')
ax[1].grid(True, alpha=0.3)
ax[1].legend()

# Plot 3: Kalman Filter Fusion
ax[2].plot(fused_df['x'], fused_df['y'], color='blue', linewidth=1.5, label='Kalman Filter')
ax[2].scatter(gps_x, gps_y, color='red', s=2, alpha=0.3, label='GPS Reference')
ax[2].scatter(fused_df['x'].iloc[0], fused_df['y'].iloc[0], color='green', s=100, marker='o', label='Start', zorder=5)
ax[2].scatter(fused_df['x'].iloc[-1], fused_df['y'].iloc[-1], color='purple', s=100, marker='x', label='End', zorder=5)
ax[2].set_xlabel('X (meters)')
ax[2].set_ylabel('Y (meters)')
ax[2].set_title("Fused Kalman Filter (Best of Both)")
ax[2].axis('equal')
ax[2].grid(True, alpha=0.3)
ax[2].legend()

plt.tight_layout()
plt.savefig('trajectory_comparison.png', dpi=150)
plt.show()

# --- 5. Additional Analysis Plot: Tunnel Section ---
# Find tunnel region (where GPS is missing for extended period)
gps_times = gps_df['timestamp'].values
time_gaps = np.diff(gps_times)
tunnel_idx = np.argmax(time_gaps)
tunnel_start = gps_times[tunnel_idx]
tunnel_end = gps_times[tunnel_idx + 1]

print(f"\nTunnel detected:")
print(f"  Start time: {tunnel_start:.2f}")
print(f"  End time: {tunnel_end:.2f}")
print(f"  Duration: {tunnel_end - tunnel_start:.1f} seconds")

# Extract tunnel section from fused data
tunnel_mask = (fused_df['timestamp'] >= tunnel_start) & (fused_df['timestamp'] <= tunnel_end)
tunnel_data = fused_df[tunnel_mask]

# Plot tunnel section highlighted
fig2, ax2 = plt.subplots(figsize=(10, 8))

# Full trajectory
ax2.plot(fused_df['x'], fused_df['y'], color='blue', linewidth=1, alpha=0.5, label='Full Trajectory')
ax2.scatter(gps_x, gps_y, color='red', s=3, alpha=0.5, label='GPS Points')

# Tunnel section highlighted
if len(tunnel_data) > 0:
    ax2.plot(tunnel_data['x'], tunnel_data['y'], color='green', linewidth=3, label=f'Tunnel ({tunnel_end - tunnel_start:.0f}s)')

ax2.set_xlabel('X (meters)')
ax2.set_ylabel('Y (meters)')
ax2.set_title('Trajectory with Tunnel Section Highlighted')
ax2.axis('equal')
ax2.grid(True, alpha=0.3)
ax2.legend()

plt.tight_layout()
plt.savefig('tunnel_highlighted.png', dpi=150)
plt.show()

# --- 6. Velocity and Bias Evolution Plot ---
fig3, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=True)

time_rel = fused_df['timestamp'] - fused_df['timestamp'].iloc[0]

# Speed over time
axes[0].plot(time_rel, fused_df['speed'], color='blue', linewidth=0.5)
axes[0].axvspan(tunnel_start - fused_df['timestamp'].iloc[0], 
                tunnel_end - fused_df['timestamp'].iloc[0], 
                color='yellow', alpha=0.3, label='Tunnel')
axes[0].set_ylabel('Speed (m/s)')
axes[0].set_title('Estimated Speed Over Time')
axes[0].grid(True, alpha=0.3)
axes[0].legend()

# Heading over time
axes[1].plot(time_rel, np.degrees(fused_df['yaw']), color='green', linewidth=0.5)
axes[1].axvspan(tunnel_start - fused_df['timestamp'].iloc[0], 
                tunnel_end - fused_df['timestamp'].iloc[0], 
                color='yellow', alpha=0.3, label='Tunnel')
axes[1].set_ylabel('Heading (degrees)')
axes[1].set_title('Estimated Heading Over Time')
axes[1].grid(True, alpha=0.3)

# Bias evolution
axes[2].plot(time_rel, fused_df['accel_bias_x'], label='Accel X Bias', linewidth=0.5)
axes[2].plot(time_rel, fused_df['gyro_bias_z'], label='Gyro Z Bias', linewidth=0.5)
axes[2].axvspan(tunnel_start - fused_df['timestamp'].iloc[0], 
                tunnel_end - fused_df['timestamp'].iloc[0], 
                color='yellow', alpha=0.3, label='Tunnel')
axes[2].axhline(ACCEL_BIAS_X, color='blue', linestyle='--', alpha=0.5, label=f'Initial Accel Bias ({ACCEL_BIAS_X})')
axes[2].axhline(GYRO_BIAS_Z, color='orange', linestyle='--', alpha=0.5, label=f'Initial Gyro Bias ({GYRO_BIAS_Z})')
axes[2].set_xlabel('Time (seconds)')
axes[2].set_ylabel('Bias Value')
axes[2].set_title('Estimated Biases Over Time')
axes[2].grid(True, alpha=0.3)
axes[2].legend(loc='upper right')

plt.tight_layout()
plt.savefig('state_evolution.png', dpi=150)
plt.show()

print("\nPlots saved:")
print("  - trajectory_comparison.png")
print("  - tunnel_highlighted.png")
print("  - state_evolution.png")