#ifndef SE2_UTILS_HPP
#define SE2_UTILS_HPP

#include <Eigen/Dense>
#include <cmath>

namespace mrdvs_fusion {

/**
 * @brief SE(2) Lie group utilities for 2D pose representation
 *
 * SE(2) = Special Euclidean Group in 2D
 * Representation: T = [R  t]  where R ∈ SO(2), t ∈ R^2
 *                     [0  1]
 */
class SE2 {
public:
    /**
     * @brief Construct SE(2) element from x, y, theta
     */
    static Eigen::Matrix3d fromXYTheta(double x, double y, double theta) {
        Eigen::Matrix3d T = Eigen::Matrix3d::Identity();
        double c = cos(theta);
        double s = sin(theta);

        T(0, 0) = c;
        T(0, 1) = -s;
        T(0, 2) = x;
        T(1, 0) = s;
        T(1, 1) = c;
        T(1, 2) = y;

        return T;
    }

    /**
     * @brief Extract (x, y, theta) from SE(2) matrix
     */
    static Eigen::Vector3d toXYTheta(const Eigen::Matrix3d& T) {
        Eigen::Vector3d xyt;
        xyt(0) = T(0, 2);  // x
        xyt(1) = T(1, 2);  // y
        xyt(2) = atan2(T(1, 0), T(0, 0));  // theta
        return xyt;
    }

    /**
     * @brief Logarithm map: SE(2) -> se(2) (3D vector)
     * Returns tangent vector [v_x, v_y, omega]
     */
    static Eigen::Vector3d log(const Eigen::Matrix3d& T) {
        double theta = atan2(T(1, 0), T(0, 0));
        Eigen::Vector2d t(T(0, 2), T(1, 2));

        Eigen::Vector3d xi;

        if (std::abs(theta) < 1e-6) {
            // Small angle approximation
            xi.head<2>() = t;
        } else {
            // General case: V^{-1} * t
            double s = sin(theta);
            double c = cos(theta);
            Eigen::Matrix2d V_inv;
            V_inv << s, -(1 - c),
                     (1 - c), s;
            V_inv /= theta;

            xi.head<2>() = V_inv * t;
        }

        xi(2) = theta;
        return xi;
    }

    /**
     * @brief Exponential map: se(2) (3D vector) -> SE(2)
     * Input: tangent vector [v_x, v_y, omega]
     */
    static Eigen::Matrix3d exp(const Eigen::Vector3d& xi) {
        double omega = xi(2);
        Eigen::Vector2d v = xi.head<2>();

        Eigen::Matrix3d T = Eigen::Matrix3d::Identity();

        if (std::abs(omega) < 1e-6) {
            // Small angle approximation
            T(0, 2) = v(0);
            T(1, 2) = v(1);
        } else {
            // General case
            double s = sin(omega);
            double c = cos(omega);

            // Rotation part
            T(0, 0) = c;
            T(0, 1) = -s;
            T(1, 0) = s;
            T(1, 1) = c;

            // Translation part: V * v
            Eigen::Matrix2d V;
            V << s, -(1 - c),
                 (1 - c), s;
            V /= omega;

            Eigen::Vector2d t = V * v;
            T(0, 2) = t(0);
            T(1, 2) = t(1);
        }

        return T;
    }

    /**
     * @brief Adjoint matrix for SE(2)
     * Ad_T transforms tangent vectors between frames
     */
    static Eigen::Matrix3d Adjoint(const Eigen::Matrix3d& T) {
        Eigen::Matrix3d Ad = Eigen::Matrix3d::Zero();

        double c = T(0, 0);
        double s = T(1, 0);
        double x = T(0, 2);
        double y = T(1, 2);

        // Top-left 2x2: Rotation matrix
        Ad(0, 0) = c;
        Ad(0, 1) = -s;
        Ad(1, 0) = s;
        Ad(1, 1) = c;

        // Top-right column
        Ad(0, 2) = y;
        Ad(1, 2) = -x;

        // Bottom-right
        Ad(2, 2) = 1.0;

        return Ad;
    }

    /**
     * @brief Hat operator: R^3 -> se(2) matrix
     */
    static Eigen::Matrix3d hat(const Eigen::Vector3d& xi) {
        Eigen::Matrix3d xi_hat = Eigen::Matrix3d::Zero();

        xi_hat(0, 1) = -xi(2);  // -omega
        xi_hat(1, 0) = xi(2);   // omega
        xi_hat(0, 2) = xi(0);   // v_x
        xi_hat(1, 2) = xi(1);   // v_y

        return xi_hat;
    }

    /**
     * @brief Inverse of SE(2) element
     */
    static Eigen::Matrix3d inverse(const Eigen::Matrix3d& T) {
        Eigen::Matrix3d T_inv = Eigen::Matrix3d::Identity();

        // R^T
        T_inv(0, 0) = T(0, 0);
        T_inv(0, 1) = T(1, 0);
        T_inv(1, 0) = T(0, 1);
        T_inv(1, 1) = T(1, 1);

        // -R^T * t
        T_inv(0, 2) = -T_inv(0, 0) * T(0, 2) - T_inv(0, 1) * T(1, 2);
        T_inv(1, 2) = -T_inv(1, 0) * T(0, 2) - T_inv(1, 1) * T(1, 2);

        return T_inv;
    }
};

} // namespace mrdvs_fusion

#endif // SE2_UTILS_HPP
