#!/usr/bin/env python3

import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import sys
import os

def calculate_rmse(gt, est):
    """Calculate RMSE between ground truth and estimate"""
    valid_mask = ~np.isnan(est)
    if np.sum(valid_mask) == 0:
        return np.nan
    return np.sqrt(np.mean((gt[valid_mask] - est[valid_mask])**2))

def normalize_angle(angle):
    """Normalize angle to [-pi, pi]"""
    return np.arctan2(np.sin(angle), np.cos(angle))

def plot_ekf_performance(csv_file):
    """Plot EKF performance comparison"""

    # Read data
    if not os.path.exists(csv_file):
        print(f"Error: File {csv_file} not found!")
        return

    df = pd.read_csv(csv_file)
    print(f"Loaded {len(df)} data points from {csv_file}")

    # Extract numpy arrays first (pandas compatibility)
    time = df['time'].values
    gt_x = df['gt_x'].values
    gt_y = df['gt_y'].values
    gt_theta = normalize_angle(df['gt_theta'].values)

    odom_x = df['odom_x'].values
    odom_y = df['odom_y'].values
    odom_theta = normalize_angle(df['odom_theta'].values)

    ekf_x = df['ekf_x'].values
    ekf_y = df['ekf_y'].values
    ekf_theta = normalize_angle(df['ekf_theta'].values)

    # RMSE calculations
    odom_rmse_x = calculate_rmse(gt_x, odom_x)
    odom_rmse_y = calculate_rmse(gt_y, odom_y)
    odom_rmse_theta = calculate_rmse(gt_theta, odom_theta)
    odom_rmse_pos = np.sqrt(odom_rmse_x**2 + odom_rmse_y**2)

    ekf_rmse_x = calculate_rmse(gt_x, ekf_x)
    ekf_rmse_y = calculate_rmse(gt_y, ekf_y)
    ekf_rmse_theta = calculate_rmse(gt_theta, ekf_theta)
    ekf_rmse_pos = np.sqrt(ekf_rmse_x**2 + ekf_rmse_y**2)

    print("\n" + "="*60)
    print("EKF PERFORMANCE ANALYSIS")
    print("="*60)
    print(f"\nWheel Odometry (Dead Reckoning) RMSE:")
    print(f"  Position (X-Y): {odom_rmse_pos:.4f} m")
    print(f"  X: {odom_rmse_x:.4f} m")
    print(f"  Y: {odom_rmse_y:.4f} m")
    print(f"  Theta: {odom_rmse_theta:.4f} rad ({np.rad2deg(odom_rmse_theta):.2f}°)")

    print(f"\nEKF Fusion RMSE:")
    print(f"  Position (X-Y): {ekf_rmse_pos:.4f} m")
    print(f"  X: {ekf_rmse_x:.4f} m")
    print(f"  Y: {ekf_rmse_y:.4f} m")
    print(f"  Theta: {ekf_rmse_theta:.4f} rad ({np.rad2deg(ekf_rmse_theta):.2f}°)")

    if not np.isnan(ekf_rmse_pos) and not np.isnan(odom_rmse_pos):
        improvement_pos = (1 - ekf_rmse_pos / odom_rmse_pos) * 100
        improvement_theta = (1 - ekf_rmse_theta / odom_rmse_theta) * 100
        print(f"\nImprovement over Wheel Odometry:")
        print(f"  Position: {improvement_pos:.1f}%")
        print(f"  Orientation: {improvement_theta:.1f}%")

    print("="*60 + "\n")

    # Create figure with subplots
    fig = plt.figure(figsize=(16, 10))

    # 1. Trajectory plot (X-Y)
    ax1 = plt.subplot(2, 3, 1)
    ax1.plot(gt_x, gt_y, 'k-', linewidth=2, label='Ground Truth', zorder=3)
    ax1.plot(odom_x, odom_y, 'r--', linewidth=1.5, alpha=0.7, label='Wheel Odometry', zorder=2)
    ax1.plot(ekf_x, ekf_y, 'b-', linewidth=1.5, alpha=0.8, label='EKF Fusion', zorder=1)
    ax1.plot(0, 0, 'go', markersize=10, label='Start')
    ax1.set_xlabel('X [m]', fontsize=12)
    ax1.set_ylabel('Y [m]', fontsize=12)
    ax1.set_title('Trajectory Comparison (Circle)', fontsize=14, fontweight='bold')
    ax1.legend(fontsize=10)
    ax1.grid(True, alpha=0.3)
    ax1.axis('equal')

    # 2. X position over time
    ax2 = plt.subplot(2, 3, 2)
    ax2.plot(time, gt_x, 'k-', linewidth=2, label='GT')
    ax2.plot(time, odom_x, 'r--', linewidth=1.5, alpha=0.7, label='Odom')
    ax2.plot(time, ekf_x, 'b-', linewidth=1.5, alpha=0.8, label='EKF')
    ax2.set_xlabel('Time [s]', fontsize=12)
    ax2.set_ylabel('X Position [m]', fontsize=12)
    ax2.set_title('X Position vs Time', fontsize=14, fontweight='bold')
    ax2.legend(fontsize=10)
    ax2.grid(True, alpha=0.3)

    # 3. Y position over time
    ax3 = plt.subplot(2, 3, 3)
    ax3.plot(time, gt_y, 'k-', linewidth=2, label='GT')
    ax3.plot(time, odom_y, 'r--', linewidth=1.5, alpha=0.7, label='Odom')
    ax3.plot(time, ekf_y, 'b-', linewidth=1.5, alpha=0.8, label='EKF')
    ax3.set_xlabel('Time [s]', fontsize=12)
    ax3.set_ylabel('Y Position [m]', fontsize=12)
    ax3.set_title('Y Position vs Time', fontsize=14, fontweight='bold')
    ax3.legend(fontsize=10)
    ax3.grid(True, alpha=0.3)

    # 4. Theta over time
    ax4 = plt.subplot(2, 3, 4)
    ax4.plot(time, np.rad2deg(gt_theta), 'k-', linewidth=2, label='GT')
    ax4.plot(time, np.rad2deg(odom_theta), 'r--', linewidth=1.5, alpha=0.7, label='Odom')
    ax4.plot(time, np.rad2deg(ekf_theta), 'b-', linewidth=1.5, alpha=0.8, label='EKF')
    ax4.set_xlabel('Time [s]', fontsize=12)
    ax4.set_ylabel('Orientation [deg]', fontsize=12)
    ax4.set_title('Orientation vs Time', fontsize=14, fontweight='bold')
    ax4.legend(fontsize=10)
    ax4.grid(True, alpha=0.3)

    # 5. Position error over time
    ax5 = plt.subplot(2, 3, 5)
    odom_pos_error = np.sqrt((gt_x - odom_x)**2 + (gt_y - odom_y)**2)
    ekf_pos_error = np.sqrt((gt_x - ekf_x)**2 + (gt_y - ekf_y)**2)
    ax5.plot(time, odom_pos_error, 'r--', linewidth=1.5, alpha=0.7, label='Odom Error')
    ax5.plot(time, ekf_pos_error, 'b-', linewidth=1.5, alpha=0.8, label='EKF Error')
    ax5.set_xlabel('Time [s]', fontsize=12)
    ax5.set_ylabel('Position Error [m]', fontsize=12)
    ax5.set_title('Position Error vs Time', fontsize=14, fontweight='bold')
    ax5.legend(fontsize=10)
    ax5.grid(True, alpha=0.3)

    # 6. Angular error over time
    ax6 = plt.subplot(2, 3, 6)
    odom_theta_error = np.abs(normalize_angle(gt_theta - odom_theta))
    ekf_theta_error = np.abs(normalize_angle(gt_theta - ekf_theta))
    ax6.plot(time, np.rad2deg(odom_theta_error), 'r--', linewidth=1.5, alpha=0.7, label='Odom Error')
    ax6.plot(time, np.rad2deg(ekf_theta_error), 'b-', linewidth=1.5, alpha=0.8, label='EKF Error')
    ax6.set_xlabel('Time [s]', fontsize=12)
    ax6.set_ylabel('Orientation Error [deg]', fontsize=12)
    ax6.set_title('Orientation Error vs Time', fontsize=14, fontweight='bold')
    ax6.legend(fontsize=10)
    ax6.grid(True, alpha=0.3)

    plt.tight_layout()

    # Save figure
    output_png = csv_file.replace('.csv', '_plot.png')
    plt.savefig(output_png, dpi=300, bbox_inches='tight')
    print(f"Plot saved to: {output_png}")

    plt.show()

if __name__ == '__main__':
    if len(sys.argv) > 1:
        csv_file = sys.argv[1]
    else:
        csv_file = 'ekf_performance.csv'

    plot_ekf_performance(csv_file)
