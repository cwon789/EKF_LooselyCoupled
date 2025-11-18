#include "MRDVS_fusion/inekf_se2.hpp"

namespace mrdvs_fusion {

InEKF_SE2::InEKF_SE2()
    : initialized_(false),
      last_time_(0, 0, RCL_ROS_TIME),
      chi2_threshold_(7.815) {
    // Initialize state to identity
    X_ = Eigen::Matrix3d::Identity();

    // Initialize covariance
    P_ = Eigen::Matrix3d::Identity();

    // Default process noise
    Q_ = Eigen::Matrix3d::Identity() * 0.01;

    // Default measurement noise
    R_ = Eigen::Matrix3d::Identity() * 0.1;
}

void InEKF_SE2::initialize(double x, double y, double theta,
                           const Eigen::Matrix3d& P_init) {
    X_ = SE2::fromXYTheta(x, y, theta);
    P_ = P_init;
    initialized_ = true;
}

void InEKF_SE2::predict(double v, double w, double dt) {
    if (!initialized_) {
        return;
    }

    if (dt <= 0 || dt > 1.0) {
        return;
    }

    // Right-invariant prediction
    // State propagation: X_{k+1} = X_k * exp(u * dt)
    // where u = [v, 0, w]^T in body frame

    Eigen::Vector3d u;
    u << v, 0.0, w;  // Body velocity

    // Propagate state on SE(2) manifold
    Eigen::Matrix3d U = SE2::exp(u * dt);
    X_ = X_ * U;

    // Propagate covariance (right-invariant)
    // P_{k+1} = Ad_U * P_k * Ad_U^T + Q * dt
    Eigen::Matrix3d Ad_U = SE2::Adjoint(U);
    P_ = Ad_U * P_ * Ad_U.transpose() + Q_ * dt;
}

void InEKF_SE2::predictTo(const rclcpp::Time& target_time,
                          const std::vector<OdometryData>& odom_queue) {
    if (!initialized_ || odom_queue.empty()) {
        return;
    }

    // Process odometry data between last_time_ and target_time
    for (const auto& odom : odom_queue) {
        if (odom.timestamp > last_time_ && odom.timestamp <= target_time) {
            double dt = (odom.timestamp - last_time_).seconds();
            if (dt > 0 && dt < 1.0) {
                predict(odom.v, odom.w, dt);
                last_time_ = odom.timestamp;
            }
        }
    }

    // Final prediction to target time if needed
    if (!odom_queue.empty() && last_time_ < target_time) {
        const OdometryData* last_odom = nullptr;
        for (auto it = odom_queue.rbegin(); it != odom_queue.rend(); ++it) {
            if (it->timestamp <= target_time) {
                last_odom = &(*it);
                break;
            }
        }

        if (last_odom) {
            double dt = (target_time - last_time_).seconds();
            if (dt > 0 && dt < 1.0) {
                predict(last_odom->v, last_odom->w, dt);
                last_time_ = target_time;
            }
        }
    }
}

void InEKF_SE2::update(double z_x, double z_y, double z_theta) {
    if (!initialized_) {
        // Initialize with first measurement
        initialize(z_x, z_y, z_theta, Eigen::Matrix3d::Identity() * 1.0);
        // Note: last_time_ will be updated in fusion node
        return;
    }

    // Measurement as SE(2) element
    Eigen::Matrix3d Z = SE2::fromXYTheta(z_x, z_y, z_theta);

    // Right-invariant innovation
    // η = log(Z^{-1} * X_predicted)
    Eigen::Matrix3d Z_inv = SE2::inverse(Z);
    Eigen::Matrix3d innovation_matrix = Z_inv * X_;
    Eigen::Vector3d eta = SE2::log(innovation_matrix);

    // Measurement Jacobian (right-invariant, H = I)
    Eigen::Matrix3d H = Eigen::Matrix3d::Identity();

    // Innovation covariance
    Eigen::Matrix3d S = H * P_ * H.transpose() + R_;

    // Chi-square test for outlier rejection
    if (!chiSquareTest(eta, S)) {
        // Measurement rejected as outlier
        return;
    }

    // Kalman gain
    Eigen::Matrix3d K = P_ * H.transpose() * S.inverse();

    // State update (right-invariant)
    // δξ = K * η
    Eigen::Vector3d delta_xi = K * eta;

    // X_{k+1} = X_k * exp(δξ)
    X_ = X_ * SE2::exp(delta_xi);

    // Covariance update (Joseph form)
    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d I_KH = I - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R_ * K.transpose();
}

bool InEKF_SE2::chiSquareTest(const Eigen::Vector3d& innovation,
                              const Eigen::Matrix3d& innovation_cov) const {
    // Mahalanobis distance squared
    double mahalanobis_sq = innovation.transpose() * innovation_cov.inverse() * innovation;

    // Chi-square test: reject if distance is too large
    return mahalanobis_sq < chi2_threshold_;
}

} // namespace mrdvs_fusion
