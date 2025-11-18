#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <fstream>
#include <cmath>
#include <random>

class CircularMotionSimulator : public rclcpp::Node {
public:
    CircularMotionSimulator() : Node("circular_motion_simulator"), t_(0.0) {
        // Parameters
        this->declare_parameter("linear_velocity", 0.5);
        this->declare_parameter("angular_velocity", 0.3);
        this->declare_parameter("odom_noise_linear", 0.05);
        this->declare_parameter("odom_noise_angular", 0.02);
        this->declare_parameter("pose_noise_xy", 0.1);
        this->declare_parameter("pose_noise_theta", 0.05);
        this->declare_parameter("simulation_duration", 30.0);
        this->declare_parameter("output_file", "ekf_performance.csv");

        v_ = this->get_parameter("linear_velocity").as_double();
        w_ = this->get_parameter("angular_velocity").as_double();
        odom_noise_linear_ = this->get_parameter("odom_noise_linear").as_double();
        odom_noise_angular_ = this->get_parameter("odom_noise_angular").as_double();
        pose_noise_xy_ = this->get_parameter("pose_noise_xy").as_double();
        pose_noise_theta_ = this->get_parameter("pose_noise_theta").as_double();
        sim_duration_ = this->get_parameter("simulation_duration").as_double();
        output_file_ = this->get_parameter("output_file").as_string();

        R_ = v_ / w_;  // Circle radius

        // Random number generator
        gen_ = std::mt19937(std::random_device{}());
        noise_dist_ = std::normal_distribution<double>(0.0, 1.0);

        // Publishers
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/pose", 10);
        gt_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/ground_truth", 10);

        // Subscriber for EKF output
        ekf_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/ekf_pose", 10,
            std::bind(&CircularMotionSimulator::ekfCallback, this, std::placeholders::_1));

        // Open output file
        log_file_.open(output_file_);
        log_file_ << "time,gt_x,gt_y,gt_theta,odom_x,odom_y,odom_theta,ekf_x,ekf_y,ekf_theta\n";

        // Initialize odometry-only estimate
        odom_x_ = 0.0;
        odom_y_ = 0.0;
        odom_theta_ = 0.0;

        // Add systematic bias to odometry (realistic drift model)
        odom_scale_bias_ = 1.0 + noise_dist_(gen_) * 0.02;  // 2% scale error
        odom_angular_bias_ = noise_dist_(gen_) * 0.005;     // 0.005 rad/s constant bias

        // Timers
        odom_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),  // 20 Hz odometry
            std::bind(&CircularMotionSimulator::publishOdometry, this));

        pose_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(500),  // 2 Hz pose measurements
            std::bind(&CircularMotionSimulator::publishPose, this));

        gt_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),  // 20 Hz ground truth
            std::bind(&CircularMotionSimulator::publishGroundTruth, this));

        log_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),  // 10 Hz logging
            std::bind(&CircularMotionSimulator::logData, this));

        RCLCPP_INFO(this->get_logger(), "Circular Motion Simulator started");
        RCLCPP_INFO(this->get_logger(), "Circle radius: %.3f m", R_);
        RCLCPP_INFO(this->get_logger(), "Linear velocity: %.3f m/s", v_);
        RCLCPP_INFO(this->get_logger(), "Angular velocity: %.3f rad/s", w_);
        RCLCPP_INFO(this->get_logger(), "Simulation duration: %.1f s", sim_duration_);
        RCLCPP_INFO(this->get_logger(), "Output file: %s", output_file_.c_str());
    }

    ~CircularMotionSimulator() {
        if (log_file_.is_open()) {
            log_file_.close();
        }
        RCLCPP_INFO(this->get_logger(), "Simulation completed. Data saved to %s", output_file_.c_str());
    }

private:
    void publishOdometry() {
        if (t_ > sim_duration_) {
            rclcpp::shutdown();
            return;
        }

        auto msg = nav_msgs::msg::Odometry();
        msg.header.stamp = this->now();
        msg.header.frame_id = "odom";

        // Add noise AND systematic bias to velocity commands
        double v_noisy = v_ * odom_scale_bias_ + noise_dist_(gen_) * odom_noise_linear_;
        double w_noisy = w_ + odom_angular_bias_ + noise_dist_(gen_) * odom_noise_angular_;

        msg.twist.twist.linear.x = v_noisy;
        msg.twist.twist.linear.y = 0.0;
        msg.twist.twist.angular.z = w_noisy;

        // Update odometry-only dead reckoning (with biased measurements)
        double dt = 0.05;
        odom_x_ += v_noisy * std::cos(odom_theta_) * dt;
        odom_y_ += v_noisy * std::sin(odom_theta_) * dt;
        odom_theta_ += w_noisy * dt;

        // Normalize angle
        while (odom_theta_ > M_PI) odom_theta_ -= 2.0 * M_PI;
        while (odom_theta_ < -M_PI) odom_theta_ += 2.0 * M_PI;

        odom_pub_->publish(msg);

        t_ += dt;
    }

    void publishPose() {
        if (t_ > sim_duration_) return;

        auto msg = geometry_msgs::msg::PoseStamped();
        msg.header.stamp = this->now();
        msg.header.frame_id = "map";

        // Ground truth pose
        double x_gt = R_ * std::sin(w_ * t_);
        double y_gt = R_ * (1.0 - std::cos(w_ * t_));
        double theta_gt = w_ * t_;

        // Add measurement noise
        double x = x_gt + noise_dist_(gen_) * pose_noise_xy_;
        double y = y_gt + noise_dist_(gen_) * pose_noise_xy_;
        double theta = theta_gt + noise_dist_(gen_) * pose_noise_theta_;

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
    }

    void publishGroundTruth() {
        if (t_ > sim_duration_) return;

        auto msg = geometry_msgs::msg::PoseStamped();
        msg.header.stamp = this->now();
        msg.header.frame_id = "map";

        // Pure ground truth (no noise)
        double x_gt = R_ * std::sin(w_ * t_);
        double y_gt = R_ * (1.0 - std::cos(w_ * t_));
        double theta_gt = w_ * t_;

        msg.pose.position.x = x_gt;
        msg.pose.position.y = y_gt;
        msg.pose.position.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0, 0, theta_gt);
        msg.pose.orientation.x = q.x();
        msg.pose.orientation.y = q.y();
        msg.pose.orientation.z = q.z();
        msg.pose.orientation.w = q.w();

        gt_pub_->publish(msg);
    }

    void ekfCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        ekf_x_ = msg->pose.pose.position.x;
        ekf_y_ = msg->pose.pose.position.y;

        // Extract yaw from quaternion
        tf2::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, ekf_theta_);

        ekf_received_ = true;
    }

    void logData() {
        if (t_ > sim_duration_) return;

        // Ground truth
        double x_gt = R_ * std::sin(w_ * t_);
        double y_gt = R_ * (1.0 - std::cos(w_ * t_));
        double theta_gt = w_ * t_;

        // Normalize angles
        while (theta_gt > M_PI) theta_gt -= 2.0 * M_PI;
        while (theta_gt < -M_PI) theta_gt += 2.0 * M_PI;

        // Log to file
        log_file_ << t_ << ","
                  << x_gt << "," << y_gt << "," << theta_gt << ","
                  << odom_x_ << "," << odom_y_ << "," << odom_theta_ << ",";

        if (ekf_received_) {
            log_file_ << ekf_x_ << "," << ekf_y_ << "," << ekf_theta_;
        } else {
            log_file_ << "nan,nan,nan";
        }

        log_file_ << "\n";
    }

    // Publishers and subscribers
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr gt_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr ekf_sub_;

    // Timers
    rclcpp::TimerBase::SharedPtr odom_timer_;
    rclcpp::TimerBase::SharedPtr pose_timer_;
    rclcpp::TimerBase::SharedPtr gt_timer_;
    rclcpp::TimerBase::SharedPtr log_timer_;

    // Parameters
    double v_, w_, R_;
    double odom_noise_linear_, odom_noise_angular_;
    double pose_noise_xy_, pose_noise_theta_;
    double sim_duration_;
    std::string output_file_;

    // State variables
    double t_;
    double odom_x_, odom_y_, odom_theta_;
    double ekf_x_, ekf_y_, ekf_theta_;
    bool ekf_received_ = false;

    // Odometry bias parameters (realistic drift model)
    double odom_scale_bias_;     // Scale factor error (e.g., wheel diameter error)
    double odom_angular_bias_;   // Constant angular bias

    // Random number generation
    std::mt19937 gen_;
    std::normal_distribution<double> noise_dist_;

    // Logging
    std::ofstream log_file_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CircularMotionSimulator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
