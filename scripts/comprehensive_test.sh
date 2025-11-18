#!/bin/bash

# Comprehensive EKF/InEKF Performance Test
# Runs multiple trials and computes average performance

NUM_TRIALS=5
SIM_DURATION=30.0

echo "=========================================="
echo "EKF/InEKF Comprehensive Performance Test"
echo "=========================================="
echo "Trials: $NUM_TRIALS"
echo "Duration per trial: ${SIM_DURATION}s"
echo ""

# Source ROS2
source install/setup.bash

# Arrays to store results
declare -a ekf_pos_rmse
declare -a ekf_theta_rmse
declare -a odom_pos_rmse
declare -a odom_theta_rmse

echo "Running EKF tests..."
for i in $(seq 1 $NUM_TRIALS); do
    echo "  Trial $i/$NUM_TRIALS..."

    # Clean previous results
    rm -f ekf_performance.csv ekf_performance_plot.png

    # Run simulation
    timeout 35 ros2 launch MRDVS_fusion circular_motion_test.launch.py \
        sim_duration:=$SIM_DURATION \
        output_file:="ekf_trial_${i}.csv" > /dev/null 2>&1

    # Wait for completion
    sleep 1

    # Extract RMSE values
    if [ -f "ekf_trial_${i}.csv" ]; then
        result=$(python3 /home/jay/catkin_1014/src/MRDVS_fusion/scripts/plot_ekf_performance.py "ekf_trial_${i}.csv" 2>&1 | grep -A15 "EKF PERFORMANCE")

        ekf_pos=$(echo "$result" | grep "EKF Fusion RMSE:" -A1 | grep "Position" | awk '{print $3}')
        ekf_theta=$(echo "$result" | grep "EKF Fusion RMSE:" -A4 | grep "Theta:" | awk '{print $2}')
        odom_pos=$(echo "$result" | grep "Wheel Odometry" -A1 | grep "Position" | awk '{print $3}')
        odom_theta=$(echo "$result" | grep "Wheel Odometry" -A4 | grep "Theta:" | awk '{print $2}')

        ekf_pos_rmse[$i]=$ekf_pos
        ekf_theta_rmse[$i]=$ekf_theta
        odom_pos_rmse[$i]=$odom_pos
        odom_theta_rmse[$i]=$odom_theta

        echo "    EKF Pos: ${ekf_pos}m, Theta: ${ekf_theta}rad"
        echo "    Odom Pos: ${odom_pos}m, Theta: ${odom_theta}rad"
    fi
done

echo ""
echo "=========================================="
echo "SUMMARY - EKF Performance (Average)"
echo "=========================================="

# Calculate averages
ekf_pos_avg=$(echo "${ekf_pos_rmse[@]}" | tr ' ' '\n' | awk '{s+=$1; n++} END {if(n>0) print s/n; else print 0}')
ekf_theta_avg=$(echo "${ekf_theta_rmse[@]}" | tr ' ' '\n' | awk '{s+=$1; n++} END {if(n>0) print s/n; else print 0}')
odom_pos_avg=$(echo "${odom_pos_rmse[@]}" | tr ' ' '\n' | awk '{s+=$1; n++} END {if(n>0) print s/n; else print 0}')
odom_theta_avg=$(echo "${odom_theta_rmse[@]}" | tr ' ' '\n' | awk '{s+=$1; n++} END {if(n>0) print s/n; else print 0}')

echo "Wheel Odometry RMSE:"
echo "  Position: ${odom_pos_avg} m"
echo "  Orientation: ${odom_theta_avg} rad"
echo ""
echo "EKF Fusion RMSE:"
echo "  Position: ${ekf_pos_avg} m"
echo "  Orientation: ${ekf_theta_avg} rad"
echo ""

# Calculate improvement
improvement_pos=$(echo "$ekf_pos_avg $odom_pos_avg" | awk '{printf "%.1f", (1 - $1/$2)*100}')
improvement_theta=$(echo "$ekf_theta_avg $odom_theta_avg" | awk '{printf "%.1f", (1 - $1/$2)*100}')

echo "Improvement:"
echo "  Position: ${improvement_pos}%"
echo "  Orientation: ${improvement_theta}%"
echo "=========================================="

# Clean up trial files
rm -f ekf_trial_*.csv ekf_trial_*.png

echo ""
echo "Test completed!"
