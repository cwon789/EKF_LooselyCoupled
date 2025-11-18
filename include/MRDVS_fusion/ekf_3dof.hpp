#ifndef EKF_3DOF_HPP
#define EKF_3DOF_HPP

#include <Eigen/Dense>
#include <cmath>
#include <vector>
#include <rclcpp/rclcpp.hpp>

namespace mrdvs_fusion {

/**
 * @brief Odometry data with timestamp
 */
struct OdometryData {
    rclcpp::Time timestamp;
    double v;      // Linear velocity
    double w;      // Angular velocity
};

/**
 * @brief 3-DOF Extended Kalman Filter for pose estimation (x, y, theta)
 */
class EKF3DOF {
public:
    EKF3DOF();

    /**
     * @brief Initialize the filter with initial state and covariance
     * @param x Initial x position
     * @param y Initial y position
     * @param theta Initial orientation
     * @param P_init Initial covariance matrix
     */
    void initialize(double x, double y, double theta, const Eigen::Matrix3d& P_init);

    /**
     * @brief Prediction step using odometry
     * @param v Linear velocity
     * @param w Angular velocity
     * @param dt Time step
     */
    void predict(double v, double w, double dt);

    /**
     * @brief Predict to target time using odometry queue
     * @param target_time Target timestamp
     * @param odom_queue Queue of odometry data
     */
    void predictTo(const rclcpp::Time& target_time,
                   const std::vector<OdometryData>& odom_queue);

    /**
     * @brief Measurement update using pose measurement
     * @param z_x Measured x position
     * @param z_y Measured y position
     * @param z_theta Measured orientation
     */
    void update(double z_x, double z_y, double z_theta);

    /**
     * @brief Get last update time
     */
    rclcpp::Time getLastTime() const { return last_time_; }

    /**
     * @brief Set last update time
     */
    void setLastTime(const rclcpp::Time& time) { last_time_ = time; }

    /**
     * @brief Get current state estimate
     * @return State vector [x, y, theta]
     */
    Eigen::Vector3d getState() const { return x_; }

    /**
     * @brief Get current covariance
     * @return Covariance matrix
     */
    Eigen::Matrix3d getCovariance() const { return P_; }

    /**
     * @brief Set process noise covariance
     */
    void setProcessNoise(const Eigen::Matrix3d& Q) { Q_ = Q; }

    /**
     * @brief Set measurement noise covariance
     */
    void setMeasurementNoise(const Eigen::Matrix3d& R) { R_ = R; }

    /**
     * @brief Check if filter is initialized
     */
    bool isInitialized() const { return initialized_; }

    /**
     * @brief Enable/disable First-Estimates Jacobian
     */
    void setUseFEJ(bool use_fej) { use_fej_ = use_fej; }

    /**
     * @brief Set chi-square threshold for outlier rejection
     */
    void setChiSquareThreshold(double threshold) { chi2_threshold_ = threshold; }

private:
    // State vector: [x, y, theta]
    Eigen::Vector3d x_;

    // Covariance matrix (error state)
    Eigen::Matrix3d P_;

    // Process noise covariance
    Eigen::Matrix3d Q_;

    // Measurement noise covariance
    Eigen::Matrix3d R_;

    // Initialization flag
    bool initialized_;

    // Last update time
    rclcpp::Time last_time_;

    // First-Estimates Jacobian (FEJ) - for observability consistency
    bool use_fej_;
    Eigen::Vector3d x_fej_;  // State at which Jacobian is linearized

    // Chi-square test threshold for outlier rejection
    double chi2_threshold_;

    /**
     * @brief Normalize angle to [-pi, pi]
     */
    double normalizeAngle(double angle) const;

    /**
     * @brief Perform chi-square test for outlier detection
     * @param innovation Innovation vector
     * @param innovation_cov Innovation covariance
     * @return true if measurement is valid
     */
    bool chiSquareTest(const Eigen::Vector3d& innovation,
                       const Eigen::Matrix3d& innovation_cov) const;
};

} // namespace mrdvs_fusion

#endif // EKF_3DOF_HPP
