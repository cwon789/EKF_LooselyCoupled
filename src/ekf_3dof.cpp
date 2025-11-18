#include "MRDVS_fusion/ekf_3dof.hpp"

namespace mrdvs_fusion {

EKF3DOF::EKF3DOF() : initialized_(false), last_time_(0, 0, RCL_ROS_TIME),
                     use_fej_(true), chi2_threshold_(7.815) {
    // Initialize state to zero
    x_ = Eigen::Vector3d::Zero();
    x_fej_ = Eigen::Vector3d::Zero();

    // Initialize covariance to identity
    P_ = Eigen::Matrix3d::Identity();

    // Default process noise
    Q_ = Eigen::Matrix3d::Identity() * 0.01;

    // Default measurement noise
    R_ = Eigen::Matrix3d::Identity() * 0.1;
}

void EKF3DOF::initialize(double x, double y, double theta, const Eigen::Matrix3d& P_init) {
    x_ << x, y, theta;
    x_fej_ = x_;  // Initialize FEJ linearization point
    P_ = P_init;
    initialized_ = true;
}

void EKF3DOF::predict(double v, double w, double dt) {
    if (!initialized_) {
        return;
    }

    // Get current state
    double x = x_(0);
    double y = x_(1);
    double theta = x_(2);

    // Motion model (constant velocity model with angular velocity)
    // x_k+1 = x_k + v * cos(theta) * dt
    // y_k+1 = y_k + v * sin(theta) * dt
    // theta_k+1 = theta_k + w * dt

    Eigen::Vector3d x_pred;
    if (std::abs(w) < 1e-6) {
        // Straight line motion
        x_pred(0) = x + v * cos(theta) * dt;
        x_pred(1) = y + v * sin(theta) * dt;
        x_pred(2) = theta;
    } else {
        // Curved motion
        x_pred(0) = x + v * cos(theta) * dt;
        x_pred(1) = y + v * sin(theta) * dt;
        x_pred(2) = theta + w * dt;
    }

    // Normalize angle
    x_pred(2) = normalizeAngle(x_pred(2));

    // Jacobian of motion model with respect to state
    // Use First-Estimates Jacobian (FEJ) for consistency if enabled
    double theta_for_jacobian = use_fej_ ? x_fej_(2) : theta;

    Eigen::Matrix3d F;
    F << 1.0, 0.0, -v * sin(theta_for_jacobian) * dt,
         0.0, 1.0,  v * cos(theta_for_jacobian) * dt,
         0.0, 0.0,  1.0;

    // Predict covariance (Error-State formulation)
    P_ = F * P_ * F.transpose() + Q_;

    // Update state
    x_ = x_pred;
}

void EKF3DOF::predictTo(const rclcpp::Time& target_time,
                        const std::vector<OdometryData>& odom_queue) {
    if (!initialized_ || odom_queue.empty()) {
        return;
    }

    // Process odometry data between last_time_ and target_time
    for (const auto& odom : odom_queue) {
        if (odom.timestamp > last_time_ && odom.timestamp <= target_time) {
            // Calculate dt
            double dt = (odom.timestamp - last_time_).seconds();
            if (dt > 0 && dt < 1.0) {
                // Predict using this odometry
                predict(odom.v, odom.w, dt);
                last_time_ = odom.timestamp;
            }
        }
    }

    // If last processed odometry is before target_time, do final prediction
    if (!odom_queue.empty() && last_time_ < target_time) {
        // Find the last odometry before or at target_time
        const OdometryData* last_odom = nullptr;
        for (auto it = odom_queue.rbegin(); it != odom_queue.rend(); ++it) {
            if (it->timestamp <= target_time) {
                last_odom = &(*it);
                break;
            }
        }

        // Use last available odometry to predict to target_time
        if (last_odom) {
            double dt = (target_time - last_time_).seconds();
            if (dt > 0 && dt < 1.0) {
                predict(last_odom->v, last_odom->w, dt);
                last_time_ = target_time;
            }
        }
    }
}

void EKF3DOF::update(double z_x, double z_y, double z_theta) {
    if (!initialized_) {
        // Initialize with first measurement
        initialize(z_x, z_y, z_theta, Eigen::Matrix3d::Identity() * 1.0);
        return;
    }

    // Measurement vector
    Eigen::Vector3d z;
    z << z_x, z_y, z_theta;

    // Measurement model: H = I (direct observation)
    Eigen::Matrix3d H = Eigen::Matrix3d::Identity();

    // Innovation (measurement residual)
    Eigen::Vector3d y = z - H * x_;

    // Normalize angle difference
    y(2) = normalizeAngle(y(2));

    // Innovation covariance
    Eigen::Matrix3d S = H * P_ * H.transpose() + R_;

    // Chi-square test for outlier rejection
    if (!chiSquareTest(y, S)) {
        // Measurement rejected as outlier
        return;
    }

    // Kalman gain
    Eigen::Matrix3d K = P_ * H.transpose() * S.inverse();

    // Update state
    x_ = x_ + K * y;

    // Normalize angle
    x_(2) = normalizeAngle(x_(2));

    // Update covariance (Joseph form for numerical stability)
    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d I_KH = I - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R_ * K.transpose();

    // Update FEJ linearization point after successful measurement update
    if (use_fej_) {
        x_fej_ = x_;
    }
}

double EKF3DOF::normalizeAngle(double angle) const {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

bool EKF3DOF::chiSquareTest(const Eigen::Vector3d& innovation,
                            const Eigen::Matrix3d& innovation_cov) const {
    // Mahalanobis distance squared
    double mahalanobis_sq = innovation.transpose() * innovation_cov.inverse() * innovation;

    // Chi-square test: for 3-DOF, threshold at 95% confidence is 7.815
    // Reject measurement if Mahalanobis distance is too large
    return mahalanobis_sq < chi2_threshold_;
}

} // namespace mrdvs_fusion
