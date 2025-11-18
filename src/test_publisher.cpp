#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <cmath>

class TestPublisher : public rclcpp::Node {
public:
    TestPublisher() : Node("test_publisher"), t_(0.0) {
        // Publishers
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/pose", 10);

        // Timers
        odom_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),  // 20 Hz odometry
            std::bind(&TestPublisher::publishOdometry, this));

        pose_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(500),  // 2 Hz pose (intermittent)
            std::bind(&TestPublisher::publishPose, this));

        RCLCPP_INFO(this->get_logger(), "Test Publisher started");
        RCLCPP_INFO(this->get_logger(), "Simulating circular motion: v=0.5 m/s, w=0.3 rad/s");
    }

private:
    void publishOdometry() {
        auto msg = nav_msgs::msg::Odometry();
        msg.header.stamp = this->now();
        msg.header.frame_id = "odom";

        // Constant velocity motion (circular)
        msg.twist.twist.linear.x = 0.5;   // 0.5 m/s forward
        msg.twist.twist.linear.y = 0.0;
        msg.twist.twist.angular.z = 0.3;  // 0.3 rad/s rotation

        odom_pub_->publish(msg);

        // Update time
        t_ += 0.05;
    }

    void publishPose() {
        auto msg = geometry_msgs::msg::PoseStamped();
        msg.header.stamp = this->now();
        msg.header.frame_id = "map";

        // Ground truth pose for circular motion
        // x(t) = (v/w) * sin(w*t)
        // y(t) = (v/w) * (1 - cos(w*t))
        // theta(t) = w*t

        double v = 0.5;
        double w = 0.3;
        double R = v / w;  // radius

        double x = R * std::sin(w * t_);
        double y = R * (1.0 - std::cos(w * t_));
        double theta = w * t_;

        // Add some noise to simulate real measurements
        x += noise() * 0.05;
        y += noise() * 0.05;
        theta += noise() * 0.02;

        msg.pose.position.x = x;
        msg.pose.position.y = y;
        msg.pose.position.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0, 0, theta);
        msg.pose.orientation.x = q.x();
        msg.pose.orientation.y = q.y();
        msg.pose.orientation.z = q.z();
        msg.pose.orientation.w = q.w();

        pose_pub_->publish(msg);

        RCLCPP_INFO(this->get_logger(),
                    "Pose: x=%.3f, y=%.3f, theta=%.3f", x, y, theta);
    }

    double noise() {
        return ((double)rand() / RAND_MAX - 0.5) * 2.0;
    }

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::TimerBase::SharedPtr odom_timer_;
    rclcpp::TimerBase::SharedPtr pose_timer_;
    double t_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TestPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
