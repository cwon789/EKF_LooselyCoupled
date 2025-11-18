#!/usr/bin/env python3
"""
Plot comparison between Ground Truth, Odometry-only, and Fused estimates
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import numpy as np
import matplotlib
matplotlib.use('Agg')  # Use non-interactive backend
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
from collections import deque
import threading
import math


class TrajectoryCollector(Node):
    def __init__(self):
        super().__init__('trajectory_collector')

        # Data storage
        self.gt_data = deque(maxlen=10000)  # (time, x, y, theta)
        self.odom_data = deque(maxlen=10000)
        self.fusion_data = deque(maxlen=10000)

        # Odometry integration state
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        self.last_odom_time = None

        # Subscribers
        self.gt_sub = self.create_subscription(
            PoseStamped,
            '/pose',
            self.gt_callback,
            10)

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10)

        self.fusion_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/inekf_pose',
            self.fusion_callback,
            10)

        self.get_logger().info('Trajectory collector started')
        self.get_logger().info('Collecting data from:')
        self.get_logger().info('  - Ground Truth: /pose')
        self.get_logger().info('  - Odometry: /odom')
        self.get_logger().info('  - Fusion: /inekf_pose')

    def quaternion_to_yaw(self, quat):
        """Convert quaternion to yaw angle"""
        # Using simple formula for yaw from quaternion
        siny_cosp = 2 * (quat.w * quat.z + quat.x * quat.y)
        cosy_cosp = 1 - 2 * (quat.y * quat.y + quat.z * quat.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return yaw

    def gt_callback(self, msg):
        """Ground truth pose callback"""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x = msg.pose.position.x
        y = msg.pose.position.y
        theta = self.quaternion_to_yaw(msg.pose.orientation)

        self.gt_data.append((t, x, y, theta))

    def odom_callback(self, msg):
        """Odometry callback - integrate to get position"""
        current_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Initialize on first message - wait for GT to set initial pose
        if self.last_odom_time is None:
            # Wait for first GT measurement to initialize position
            if len(self.gt_data) > 0:
                # Initialize odometry position to first GT position
                gt_first = self.gt_data[0]
                self.odom_x = gt_first[1]
                self.odom_y = gt_first[2]
                self.odom_theta = gt_first[3]
                self.last_odom_time = current_time
                self.get_logger().info(f'Odometry initialized to GT: x={self.odom_x:.3f}, y={self.odom_y:.3f}, theta={self.odom_theta:.3f}')
            return

        # Dead reckoning integration
        dt = current_time - self.last_odom_time
        if dt > 0 and dt < 1.0:
            v = msg.twist.twist.linear.x
            w = msg.twist.twist.angular.z

            # Simple integration (could use more accurate methods)
            if abs(w) < 1e-6:
                # Straight line motion
                self.odom_x += v * np.cos(self.odom_theta) * dt
                self.odom_y += v * np.sin(self.odom_theta) * dt
            else:
                # Circular arc motion
                self.odom_x += (v / w) * (np.sin(self.odom_theta + w * dt) - np.sin(self.odom_theta))
                self.odom_y += (v / w) * (-np.cos(self.odom_theta + w * dt) + np.cos(self.odom_theta))

            self.odom_theta += w * dt
            self.odom_theta = np.arctan2(np.sin(self.odom_theta), np.cos(self.odom_theta))

            self.odom_data.append((current_time, self.odom_x, self.odom_y, self.odom_theta))

        self.last_odom_time = current_time

    def fusion_callback(self, msg):
        """Fused estimate callback"""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        theta = self.quaternion_to_yaw(msg.pose.pose.orientation)

        self.fusion_data.append((t, x, y, theta))

    def get_data_arrays(self):
        """Convert deques to numpy arrays"""
        gt = np.array(list(self.gt_data)) if len(self.gt_data) > 0 else np.zeros((0, 4))
        odom = np.array(list(self.odom_data)) if len(self.odom_data) > 0 else np.zeros((0, 4))
        fusion = np.array(list(self.fusion_data)) if len(self.fusion_data) > 0 else np.zeros((0, 4))

        return gt, odom, fusion


def plot_trajectories(gt, odom, fusion, save_path=None):
    """Plot trajectory comparison"""
    fig = plt.figure(figsize=(16, 10))

    # Main trajectory plot (larger)
    ax1 = plt.subplot2grid((2, 3), (0, 0), colspan=2, rowspan=2)

    if len(gt) > 0:
        ax1.plot(gt[:, 1], gt[:, 2], 'g-', linewidth=3, label='Ground Truth', alpha=0.9)
        # Mark start and end
        ax1.plot(gt[0, 1], gt[0, 2], 'go', markersize=12, label='Start', markeredgecolor='darkgreen', markeredgewidth=2)
        ax1.plot(gt[-1, 1], gt[-1, 2], 'gs', markersize=12, label='End', markeredgecolor='darkgreen', markeredgewidth=2)

    if len(odom) > 0:
        ax1.plot(odom[:, 1], odom[:, 2], 'r--', linewidth=2, label='Odometry Only', alpha=0.7)

    if len(fusion) > 0:
        ax1.plot(fusion[:, 1], fusion[:, 2], 'b-', linewidth=2, label='Fused (InEKF)', alpha=0.8)

    ax1.set_xlabel('X [m]', fontsize=14)
    ax1.set_ylabel('Y [m]', fontsize=14)
    ax1.set_title('2D Trajectory Comparison', fontsize=16, fontweight='bold')
    ax1.legend(fontsize=11, loc='best')
    ax1.grid(True, alpha=0.3, linestyle='--')
    ax1.axis('equal')

    # Compute time arrays
    if len(gt) > 0:
        t_gt = gt[:, 0] - gt[0, 0]
    if len(odom) > 0:
        t_odom = odom[:, 0] - (gt[0, 0] if len(gt) > 0 else odom[0, 0])
    if len(fusion) > 0:
        t_fusion = fusion[:, 0] - (gt[0, 0] if len(gt) > 0 else fusion[0, 0])

    # Plot 2: Position Error over Time
    ax2 = plt.subplot2grid((2, 3), (0, 2))

    if len(gt) > 0 and len(odom) > 0:
        # Compute position error for odometry
        odom_interp_x = np.interp(t_gt, t_odom, odom[:, 1])
        odom_interp_y = np.interp(t_gt, t_odom, odom[:, 2])
        odom_error = np.sqrt((gt[:, 1] - odom_interp_x)**2 + (gt[:, 2] - odom_interp_y)**2)
        ax2.plot(t_gt, odom_error, 'r-', linewidth=2, label='Odometry Only', alpha=0.7)

    if len(gt) > 0 and len(fusion) > 0:
        # Compute position error for fusion
        fusion_interp_x = np.interp(t_gt, t_fusion, fusion[:, 1])
        fusion_interp_y = np.interp(t_gt, t_fusion, fusion[:, 2])
        fusion_error = np.sqrt((gt[:, 1] - fusion_interp_x)**2 + (gt[:, 2] - fusion_interp_y)**2)
        ax2.plot(t_gt, fusion_error, 'b-', linewidth=2, label='Fused (InEKF)', alpha=0.8)

    ax2.set_xlabel('Time [s]', fontsize=12)
    ax2.set_ylabel('Position Error [m]', fontsize=12)
    ax2.set_title('Position Error vs Time', fontsize=13, fontweight='bold')
    ax2.legend(fontsize=10)
    ax2.grid(True, alpha=0.3)

    # Plot 3: Orientation Error over Time
    ax3 = plt.subplot2grid((2, 3), (1, 2))

    if len(gt) > 0 and len(odom) > 0:
        odom_interp_theta = np.interp(t_gt, t_odom, odom[:, 3])
        odom_angle_error = np.abs(np.rad2deg(gt[:, 3] - odom_interp_theta))
        # Handle angle wrapping
        odom_angle_error = np.minimum(odom_angle_error, 360 - odom_angle_error)
        ax3.plot(t_gt, odom_angle_error, 'r-', linewidth=2, label='Odometry Only', alpha=0.7)

    if len(gt) > 0 and len(fusion) > 0:
        fusion_interp_theta = np.interp(t_gt, t_fusion, fusion[:, 3])
        fusion_angle_error = np.abs(np.rad2deg(gt[:, 3] - fusion_interp_theta))
        fusion_angle_error = np.minimum(fusion_angle_error, 360 - fusion_angle_error)
        ax3.plot(t_gt, fusion_angle_error, 'b-', linewidth=2, label='Fused (InEKF)', alpha=0.8)

    ax3.set_xlabel('Time [s]', fontsize=12)
    ax3.set_ylabel('Angle Error [deg]', fontsize=12)
    ax3.set_title('Orientation Error vs Time', fontsize=13, fontweight='bold')
    ax3.legend(fontsize=10)
    ax3.grid(True, alpha=0.3)

    plt.tight_layout()

    if save_path:
        plt.savefig(save_path, dpi=300, bbox_inches='tight')
        print(f"Plot saved to: {save_path}")

    # Don't call plt.show() since we're using Agg backend
    plt.close()


def compute_errors(gt, odom, fusion):
    """Compute RMSE and print statistics"""
    print("\n" + "="*60)
    print("TRAJECTORY COMPARISON STATISTICS")
    print("="*60)

    if len(gt) == 0:
        print("No ground truth data available")
        return

    # Interpolate to common time points (use GT as reference)
    t_gt = gt[:, 0]

    def interpolate_to_gt(data, gt_times):
        if len(data) == 0:
            return None
        t_data = data[:, 0]
        x_interp = np.interp(gt_times, t_data, data[:, 1])
        y_interp = np.interp(gt_times, t_data, data[:, 2])
        theta_interp = np.interp(gt_times, t_data, data[:, 3])
        return np.column_stack([x_interp, y_interp, theta_interp])

    gt_xyz = gt[:, 1:4]

    # Compute errors for odometry
    if len(odom) > 0:
        odom_interp = interpolate_to_gt(odom, t_gt)
        odom_errors = gt_xyz - odom_interp
        odom_pos_error = np.sqrt(odom_errors[:, 0]**2 + odom_errors[:, 1]**2)
        odom_angle_error = np.abs(np.rad2deg(odom_errors[:, 2]))

        print("\nOdometry-Only Performance:")
        print(f"  Position RMSE: {np.sqrt(np.mean(odom_pos_error**2)):.4f} m")
        print(f"  Position Max Error: {np.max(odom_pos_error):.4f} m")
        print(f"  Angle RMSE: {np.sqrt(np.mean(odom_angle_error**2)):.4f} deg")
        print(f"  Angle Max Error: {np.max(odom_angle_error):.4f} deg")

    # Compute errors for fusion
    if len(fusion) > 0:
        fusion_interp = interpolate_to_gt(fusion, t_gt)
        fusion_errors = gt_xyz - fusion_interp
        fusion_pos_error = np.sqrt(fusion_errors[:, 0]**2 + fusion_errors[:, 1]**2)
        fusion_angle_error = np.abs(np.rad2deg(fusion_errors[:, 2]))

        print("\nFused Estimate (InEKF) Performance:")
        print(f"  Position RMSE: {np.sqrt(np.mean(fusion_pos_error**2)):.4f} m")
        print(f"  Position Max Error: {np.max(fusion_pos_error):.4f} m")
        print(f"  Angle RMSE: {np.sqrt(np.mean(fusion_angle_error**2)):.4f} deg")
        print(f"  Angle Max Error: {np.max(fusion_angle_error):.4f} deg")

        # Improvement
        if len(odom) > 0:
            pos_improvement = (1 - np.sqrt(np.mean(fusion_pos_error**2)) /
                             np.sqrt(np.mean(odom_pos_error**2))) * 100
            angle_improvement = (1 - np.sqrt(np.mean(fusion_angle_error**2)) /
                               np.sqrt(np.mean(odom_angle_error**2))) * 100

            print("\nImprovement over Odometry-Only:")
            print(f"  Position: {pos_improvement:.1f}%")
            print(f"  Angle: {angle_improvement:.1f}%")

    print("="*60 + "\n")


def main(args=None):
    rclpy.init(args=args)

    collector = TrajectoryCollector()

    print("\n" + "="*60)
    print("TRAJECTORY COMPARISON TOOL")
    print("="*60)
    print("\nCollecting data for 30 seconds...")
    print("Press Ctrl+C to stop early and plot results\n")

    # Spin in a separate thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(collector,), daemon=True)
    spin_thread.start()

    try:
        # Collect for 30 seconds
        import time
        time.sleep(30)
    except KeyboardInterrupt:
        print("\nData collection stopped by user")

    print("\nData collection complete!")
    print(f"  Ground Truth points: {len(collector.gt_data)}")
    print(f"  Odometry points: {len(collector.odom_data)}")
    print(f"  Fusion points: {len(collector.fusion_data)}")

    # Get data
    gt, odom, fusion = collector.get_data_arrays()

    # Compute errors
    compute_errors(gt, odom, fusion)

    # Plot
    print("\nGenerating plots...")
    plot_trajectories(gt, odom, fusion, save_path='/home/jay/catkin_1014/trajectory_comparison.png')

    # Cleanup
    collector.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
