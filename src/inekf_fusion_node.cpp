#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <deque>

#include "MRDVS_fusion/inekf_se2.hpp"

namespace mrdvs_fusion {

class InEKFFusionNode : public rclcpp::Node {
public:
    InEKFFusionNode() : Node("inekf_fusion_node"), last_odom_time_(0, 0, RCL_ROS_TIME) {
        // Declare parameters
        this->declare_parameter("odom_topic", "/odom");
        this->declare_parameter("pose_topic", "/pose");
        this->declare_parameter("output_topic", "/inekf_pose");
        this->declare_parameter("process_noise_x", 0.01);
        this->declare_parameter("process_noise_y", 0.01);
        this->declare_parameter("process_noise_theta", 0.01);
        this->declare_parameter("measurement_noise_x", 0.1);
        this->declare_parameter("measurement_noise_y", 0.1);
        this->declare_parameter("measurement_noise_theta", 0.1);
        this->declare_parameter("max_odom_queue_size", 100);
        this->declare_parameter("chi_square_threshold", 7.815);

        // Get parameters
        std::string odom_topic = this->get_parameter("odom_topic").as_string();
        std::string pose_topic = this->get_parameter("pose_topic").as_string();
        std::string output_topic = this->get_parameter("output_topic").as_string();

        double pn_x = this->get_parameter("process_noise_x").as_double();
        double pn_y = this->get_parameter("process_noise_y").as_double();
        double pn_theta = this->get_parameter("process_noise_theta").as_double();

        double mn_x = this->get_parameter("measurement_noise_x").as_double();
        double mn_y = this->get_parameter("measurement_noise_y").as_double();
        double mn_theta = this->get_parameter("measurement_noise_theta").as_double();

        max_odom_queue_size_ = this->get_parameter("max_odom_queue_size").as_int();
        double chi2_threshold = this->get_parameter("chi_square_threshold").as_double();

        // Initialize InEKF
        inekf_ = std::make_unique<InEKF_SE2>();

        // Set noise covariances
        Eigen::Matrix3d Q;
        Q << pn_x, 0, 0,
             0, pn_y, 0,
             0, 0, pn_theta;
        inekf_->setProcessNoise(Q);

        Eigen::Matrix3d R;
        R << mn_x, 0, 0,
             0, mn_y, 0,
             0, 0, mn_theta;
        inekf_->setMeasurementNoise(R);

        // Set chi-square threshold
        inekf_->setChiSquareThreshold(chi2_threshold);

        // Create subscribers
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, 10,
            std::bind(&InEKFFusionNode::odomCallback, this, std::placeholders::_1));

        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            pose_topic, 10,
            std::bind(&InEKFFusionNode::poseCallback, this, std::placeholders::_1));

        // Create publisher
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            output_topic, 10);

        RCLCPP_INFO(this->get_logger(), "InEKF Fusion Node (SE2) initialized");
        RCLCPP_INFO(this->get_logger(), "Subscribing to odometry: %s", odom_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "Subscribing to pose: %s", pose_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "Publishing to: %s", output_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "Right-Invariant EKF on SE(2) manifold, Chi2=%.3f", chi2_threshold);
    }

private:
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // Store odometry in queue
        OdometryData odom_data;
        odom_data.timestamp = msg->header.stamp;
        odom_data.v = msg->twist.twist.linear.x;
        odom_data.w = msg->twist.twist.angular.z;

        odom_queue_.push_back(odom_data);

        // Limit queue size
        while (odom_queue_.size() > static_cast<size_t>(max_odom_queue_size_)) {
            odom_queue_.pop_front();
        }

        // Propagate state with current odometry and publish
        if (inekf_->isInitialized()) {
            if (last_odom_time_.nanoseconds() > 0) {
                rclcpp::Time current_time = msg->header.stamp;
                double dt = (current_time - last_odom_time_).seconds();
                if (dt > 0 && dt < 1.0) {
                    inekf_->predict(odom_data.v, odom_data.w, dt);
                    publishState();
                }
            }
            last_odom_time_ = rclcpp::Time(msg->header.stamp);
        }
    }

    void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        rclcpp::Time measurement_time = msg->header.stamp;

        // Extract position
        double x = msg->pose.position.x;
        double y = msg->pose.position.y;

        // Extract orientation (convert quaternion to yaw)
        tf2::Quaternion q(
            msg->pose.orientation.x,
            msg->pose.orientation.y,
            msg->pose.orientation.z,
            msg->pose.orientation.w
        );

        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);

        // Measurement update
        bool was_initialized = inekf_->isInitialized();
        inekf_->update(x, y, yaw);

        // Update last time after measurement (especially for first initialization)
        if (!was_initialized && inekf_->isInitialized()) {
            // First initialization - set last_odom_time to measurement time
            last_odom_time_ = measurement_time;
            RCLCPP_INFO(this->get_logger(), "InEKF initialized at x=%.3f, y=%.3f, theta=%.3f",
                        x, y, yaw);
        }

        RCLCPP_DEBUG(this->get_logger(), "Measurement update: x=%.3f, y=%.3f, theta=%.3f",
                     x, y, yaw);

        // Publish after measurement update
        publishState();

        // Clean up old odometry data
        while (!odom_queue_.empty() && odom_queue_.front().timestamp < measurement_time) {
            odom_queue_.pop_front();
        }
    }

    void publishState() {
        if (!inekf_->isInitialized()) {
            return;
        }

        // Get state and covariance
        Eigen::Vector3d state = inekf_->getState();
        Eigen::Matrix3d cov = inekf_->getCovariance();

        // Create message
        auto msg = geometry_msgs::msg::PoseWithCovarianceStamped();
        msg.header.stamp = this->now();
        msg.header.frame_id = "map";

        // Set position
        msg.pose.pose.position.x = state(0);
        msg.pose.pose.position.y = state(1);
        msg.pose.pose.position.z = 0.0;

        // Set orientation (yaw to quaternion)
        tf2::Quaternion q;
        q.setRPY(0, 0, state(2));
        msg.pose.pose.orientation.x = q.x();
        msg.pose.pose.orientation.y = q.y();
        msg.pose.pose.orientation.z = q.z();
        msg.pose.pose.orientation.w = q.w();

        // Set covariance (6x6 matrix, fill 3-DOF part)
        for (int i = 0; i < 36; i++) {
            msg.pose.covariance[i] = 0.0;
        }
        msg.pose.covariance[0] = cov(0, 0);   // x-x
        msg.pose.covariance[1] = cov(0, 1);   // x-y
        msg.pose.covariance[5] = cov(0, 2);   // x-theta
        msg.pose.covariance[6] = cov(1, 0);   // y-x
        msg.pose.covariance[7] = cov(1, 1);   // y-y
        msg.pose.covariance[11] = cov(1, 2);  // y-theta
        msg.pose.covariance[30] = cov(2, 0);  // theta-x
        msg.pose.covariance[31] = cov(2, 1);  // theta-y
        msg.pose.covariance[35] = cov(2, 2);  // theta-theta

        // Publish
        pose_pub_->publish(msg);
    }

    std::unique_ptr<InEKF_SE2> inekf_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;

    std::deque<OdometryData> odom_queue_;
    int max_odom_queue_size_;
    rclcpp::Time last_odom_time_;
};

} // namespace mrdvs_fusion

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<mrdvs_fusion::InEKFFusionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
