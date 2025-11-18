#!/bin/bash

# Monte Carlo Simulation for EKF Performance Evaluation
# Runs multiple trials with different random seeds and computes statistics

NUM_TRIALS=20
SIM_DURATION=60.0

echo "=========================================="
echo "Monte Carlo EKF Performance Evaluation"
echo "=========================================="
echo "Number of trials: $NUM_TRIALS"
echo "Duration per trial: ${SIM_DURATION}s"
echo ""

# Source ROS2
source install/setup.bash

# Arrays to store results
declare -a ekf_pos_rmse
declare -a ekf_theta_rmse
declare -a odom_pos_rmse
declare -a odom_theta_rmse

# Create results directory
RESULTS_DIR="monte_carlo_results"
mkdir -p $RESULTS_DIR

echo "Running Monte Carlo simulation..."
for i in $(seq 1 $NUM_TRIALS); do
    echo "  Trial $i/$NUM_TRIALS..."

    # Run simulation
    timeout 70 ros2 launch MRDVS_fusion circular_motion_test.launch.py \
        sim_duration:=$SIM_DURATION \
        output_file:="${RESULTS_DIR}/trial_${i}.csv" > /dev/null 2>&1

    # Wait for completion
    sleep 0.5

    # Extract RMSE values
    if [ -f "${RESULTS_DIR}/trial_${i}.csv" ]; then
        result=$(MPLBACKEND=Agg python3 /home/jay/catkin_1014/src/MRDVS_fusion/scripts/plot_ekf_performance.py "${RESULTS_DIR}/trial_${i}.csv" 2>&1)

        ekf_pos=$(echo "$result" | grep "EKF Fusion RMSE:" -A1 | grep "Position" | awk '{print $3}')
        ekf_theta=$(echo "$result" | grep "EKF Fusion RMSE:" -A4 | grep "Theta:" | awk '{print $2}')
        odom_pos=$(echo "$result" | grep "Wheel Odometry" -A1 | grep "Position" | awk '{print $3}')
        odom_theta=$(echo "$result" | grep "Wheel Odometry" -A4 | grep "Theta:" | awk '{print $2}')

        ekf_pos_rmse[$i]=$ekf_pos
        ekf_theta_rmse[$i]=$ekf_theta
        odom_pos_rmse[$i]=$odom_pos
        odom_theta_rmse[$i]=$odom_theta

        echo "    Odom: Pos=${odom_pos}m, Theta=${odom_theta}rad | EKF: Pos=${ekf_pos}m, Theta=${ekf_theta}rad"

        # Clean up plot file
        rm -f "${RESULTS_DIR}/trial_${i}_plot.png"
    fi
done

echo ""
echo "=========================================="
echo "MONTE CARLO RESULTS - STATISTICS"
echo "=========================================="

# Calculate statistics using Python
python3 << EOF
import numpy as np

# Load data
ekf_pos = np.array([${ekf_pos_rmse[@]}], dtype=float)
ekf_theta = np.array([${ekf_theta_rmse[@]}], dtype=float)
odom_pos = np.array([${odom_pos_rmse[@]}], dtype=float)
odom_theta = np.array([${odom_theta_rmse[@]}], dtype=float)

# Remove NaN values
ekf_pos = ekf_pos[~np.isnan(ekf_pos)]
ekf_theta = ekf_theta[~np.isnan(ekf_theta)]
odom_pos = odom_pos[~np.isnan(odom_pos)]
odom_theta = odom_theta[~np.isnan(odom_theta)]

print("\nWheel Odometry RMSE:")
print(f"  Position: {np.mean(odom_pos):.4f} ± {np.std(odom_pos):.4f} m")
print(f"  Orientation: {np.mean(odom_theta):.4f} ± {np.std(odom_theta):.4f} rad ({np.rad2deg(np.mean(odom_theta)):.2f}°)")

print("\nEKF Fusion RMSE:")
print(f"  Position: {np.mean(ekf_pos):.4f} ± {np.std(ekf_pos):.4f} m")
print(f"  Orientation: {np.mean(ekf_theta):.4f} ± {np.std(ekf_theta):.4f} rad ({np.rad2deg(np.mean(ekf_theta)):.2f}°)")

# Calculate improvement
pos_improvement = (1 - np.mean(ekf_pos) / np.mean(odom_pos)) * 100
theta_improvement = (1 - np.mean(ekf_theta) / np.mean(odom_theta)) * 100

print("\nAverage Improvement:")
print(f"  Position: {pos_improvement:.1f}%")
print(f"  Orientation: {theta_improvement:.1f}%")

print("\nStatistical Significance (95% confidence):")
from scipy import stats

# T-test for position
t_stat_pos, p_val_pos = stats.ttest_rel(odom_pos, ekf_pos)
print(f"  Position: t={t_stat_pos:.3f}, p={p_val_pos:.4f}", end="")
if p_val_pos < 0.05:
    print(" (SIGNIFICANT)")
else:
    print(" (not significant)")

# T-test for orientation
t_stat_theta, p_val_theta = stats.ttest_rel(odom_theta, ekf_theta)
print(f"  Orientation: t={t_stat_theta:.3f}, p={p_val_theta:.4f}", end="")
if p_val_theta < 0.05:
    print(" (SIGNIFICANT)")
else:
    print(" (not significant)")

print("\nSuccess Rate:")
pos_success = np.sum(ekf_pos < odom_pos) / len(ekf_pos) * 100
theta_success = np.sum(ekf_theta < odom_theta) / len(ekf_theta) * 100
print(f"  Position: {pos_success:.1f}% ({int(np.sum(ekf_pos < odom_pos))}/{len(ekf_pos)} trials)")
print(f"  Orientation: {theta_success:.1f}% ({int(np.sum(ekf_theta < odom_theta))}/{len(ekf_theta)} trials)")

# Save detailed results
with open('${RESULTS_DIR}/statistics.txt', 'w') as f:
    f.write("Monte Carlo Simulation Results\n")
    f.write("="*60 + "\n\n")
    f.write(f"Number of trials: {len(ekf_pos)}\n")
    f.write(f"Simulation duration: ${SIM_DURATION}s per trial\n\n")

    f.write("Wheel Odometry RMSE:\n")
    f.write(f"  Position: {np.mean(odom_pos):.4f} ± {np.std(odom_pos):.4f} m\n")
    f.write(f"  Orientation: {np.mean(odom_theta):.4f} ± {np.std(odom_theta):.4f} rad\n\n")

    f.write("EKF Fusion RMSE:\n")
    f.write(f"  Position: {np.mean(ekf_pos):.4f} ± {np.std(ekf_pos):.4f} m\n")
    f.write(f"  Orientation: {np.mean(ekf_theta):.4f} ± {np.std(ekf_theta):.4f} rad\n\n")

    f.write("Average Improvement:\n")
    f.write(f"  Position: {pos_improvement:.1f}%\n")
    f.write(f"  Orientation: {theta_improvement:.1f}%\n\n")

    f.write("Statistical Significance:\n")
    f.write(f"  Position: p={p_val_pos:.4f}\n")
    f.write(f"  Orientation: p={p_val_theta:.4f}\n")

print(f"\nDetailed results saved to: ${RESULTS_DIR}/statistics.txt")
EOF

echo "=========================================="
echo ""
echo "Monte Carlo simulation completed!"
echo "Results directory: $RESULTS_DIR"
