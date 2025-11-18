#ifndef INEKF_SE2_HPP
#define INEKF_SE2_HPP

#include <Eigen/Dense>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include "se2_utils.hpp"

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
 * @brief Invariant Extended Kalman Filter on SE(2)
 *
 * State: X ∈ SE(2) (pose as 3x3 matrix)
 * Error state: δξ ∈ se(2) (3D tangent vector)
 * Covariance: P ∈ R^{3x3} (on tangent space)
 */
class InEKF_SE2 {
public:
    InEKF_SE2();

    /**
     * @brief Initialize with pose
     */
    void initialize(double x, double y, double theta, const Eigen::Matrix3d& P_init);

    /**
     * @brief Prediction step (right-invariant)
     */
    void predict(double v, double w, double dt);

    /**
     * @brief Predict to target time using odometry queue
     */
    void predictTo(const rclcpp::Time& target_time,
                   const std::vector<OdometryData>& odom_queue);

    /**
     * @brief Measurement update (pose measurement)
     */
    void update(double z_x, double z_y, double z_theta);

    /**
     * @brief Get current state as (x, y, theta)
     */
    Eigen::Vector3d getState() const {
        return SE2::toXYTheta(X_);
    }

    /**
     * @brief Get current covariance
     */
    Eigen::Matrix3d getCovariance() const { return P_; }

    /**
     * @brief Set process noise
     */
    void setProcessNoise(const Eigen::Matrix3d& Q) { Q_ = Q; }

    /**
     * @brief Set measurement noise
     */
    void setMeasurementNoise(const Eigen::Matrix3d& R) { R_ = R; }

    /**
     * @brief Check if initialized
     */
    bool isInitialized() const { return initialized_; }

    /**
     * @brief Get last update time
     */
    rclcpp::Time getLastTime() const { return last_time_; }

    /**
     * @brief Set chi-square threshold
     */
    void setChiSquareThreshold(double threshold) { chi2_threshold_ = threshold; }

private:
    // State: SE(2) matrix
    Eigen::Matrix3d X_;

    // Covariance of error state (on tangent space)
    Eigen::Matrix3d P_;

    // Process noise covariance (on tangent space)
    Eigen::Matrix3d Q_;

    // Measurement noise covariance
    Eigen::Matrix3d R_;

    // Initialization flag
    bool initialized_;

    // Last update time
    rclcpp::Time last_time_;

    // Chi-square threshold
    double chi2_threshold_;

    /**
     * @brief Chi-square test for outlier rejection
     */
    bool chiSquareTest(const Eigen::Vector3d& innovation,
                       const Eigen::Matrix3d& innovation_cov) const;
};

} // namespace mrdvs_fusion

#endif // INEKF_SE2_HPP
