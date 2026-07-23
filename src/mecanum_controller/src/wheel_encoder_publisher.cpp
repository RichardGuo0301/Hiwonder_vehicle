#include <memory>
#include <string>
#include <vector>
#include <thread>
#include <chrono>
#include <gpiod.hpp>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"

class WheelEncoderPublisher : public rclcpp::Node
{
public:
    WheelEncoderPublisher() : Node("wheel_encoder_publisher")
    {
        ticks_per_rev_ = 990.0;  // 11 ticks per rev; 90:1 gear reduction
        wheel_radius_ = 0.097 / 2.0; // website gives .097, maybe reduce for possible compression
        L_sum_ = 0.104 + 0.098; // measured

        joint_names_ = {"front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel"};
        pin_assignments_ = {4, 2, 25, 3}; 
        
        for (int i = 0; i < 4; ++i) {
            pulse_counts_[i] = 0;
            last_pulse_counts_[i] = 0;
        }

        joint_positions_ = {0.0, 0.0, 0.0, 0.0};
        joint_velocities_ = {0.0, 0.0, 0.0, 0.0};
        current_directions_ = {1, 1, 1, 1}; // direction memory: 1 = forward, -1 = backward


        joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, std::bind(&WheelEncoderPublisher::cmdVelCallback, this, std::placeholders::_1));

        pub_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50), std::bind(&WheelEncoderPublisher::publishSensorData, this));
            //20 hz

        try {
            chip_ = gpiod::chip("0");
            for (size_t i = 0; i < pin_assignments_.size(); ++i) { //spawning independent thread for each encoder
                worker_threads_.push_back(std::thread(&WheelEncoderPublisher::monitorPin, this, i));
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize GPIO chip: %s", e.what());
        }

        last_time_ = this->get_clock()->now();
        RCLCPP_INFO(this->get_logger(), "Encoder Publisher Started");
    }

    ~WheelEncoderPublisher()
    {
        keep_running_ = false;
        for (auto& th : worker_threads_) {
            if (th.joinable()) th.join();
        }
    }

private:
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        double v_x = msg->linear.x;
        double v_y = msg->linear.y;
        double w_z = msg->angular.z;

        // inverse kinematics wheel velocities (same as in mecanum motor node)
        double fl_target = (v_x + v_y + L_sum_ * w_z) / wheel_radius_;
        double fr_target = (v_x - v_y - L_sum_ * w_z) / wheel_radius_;
        double rl_target = (v_x + v_y - L_sum_ * w_z) / wheel_radius_; 
        double rr_target = (v_x - v_y + L_sum_ * w_z) / wheel_radius_; 

        double targets[4] = {fl_target, fr_target, rl_target, rr_target};

        for(int i = 0; i < 4; ++i) {
            // tracking direction only updated if motor is actively driven (cmdvel)
            if (std::abs(targets[i]) > 0.01) {
                current_directions_[i] = (targets[i] >= 0) ? 1 : -1;
            }
            // applying last known active direction until the vehicle stops (account for coasting)
        }
    }

    void monitorPin(size_t wheel_index)
    {
        unsigned int pin_num = pin_assignments_[wheel_index];
        gpiod::line line = chip_.get_line(pin_num);
        
        gpiod::line_request config;
        config.consumer = "encoder_tracker_" + std::to_string(pin_num);
        config.request_type = gpiod::line_request::EVENT_RISING_EDGE;
        config.flags = gpiod::line_request::FLAG_BIAS_PULL_UP;
        line.request(config);

        while (keep_running_ && rclcpp::ok()) {
            if (line.event_wait(std::chrono::milliseconds(10))) {
                line.event_read(); 
                pulse_counts_[wheel_index] += (1 * current_directions_[wheel_index]);
            }
        }
    }

    void publishSensorData()
    {
        auto now = this->get_clock()->now();
        double dt = (now - last_time_).seconds();
        if (dt <= 0.0) return;

        sensor_msgs::msg::JointState js_msg;
        js_msg.header.stamp = now;

        for (size_t i = 0; i < joint_names_.size(); ++i) {
            long long current_ticks = pulse_counts_[i];
            long long delta_ticks = current_ticks - last_pulse_counts_[i];
            last_pulse_counts_[i] = current_ticks;

            joint_positions_[i] = (static_cast<double>(current_ticks) / ticks_per_rev_) * 2.0 * M_PI;
            joint_velocities_[i] = ((static_cast<double>(delta_ticks) / ticks_per_rev_) * 2.0 * M_PI) / dt;

            js_msg.name.push_back(joint_names_[i]);
            js_msg.position.push_back(joint_positions_[i]);
            js_msg.velocity.push_back(joint_velocities_[i]);
        }
        joint_state_pub_->publish(js_msg);

        double v1 = joint_velocities_[0] * wheel_radius_; 
        double v2 = joint_velocities_[1] * wheel_radius_; 
        double v3 = joint_velocities_[2] * wheel_radius_; 
        double v4 = joint_velocities_[3] * wheel_radius_; 

        double vx = (v1 + v2 + v3 + v4) / 4.0;
        double vy = (v1 - v2 + v3 - v4) / 4.0;
        double wz = (v1 - v2 - v3 + v4) / (4.0 * L_sum_);

        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link";
        
        odom_msg.twist.twist.linear.x = vx;
        odom_msg.twist.twist.linear.y = vy;
        odom_msg.twist.twist.angular.z = wz;
        
        double angular_velocity_magnitude = std::abs(wz);

        // encoders more prone to slipping when slipping fast, incraese covariances
        if (angular_velocity_magnitude > 0.5) { // rad/s threshold
            odom_msg.twist.covariance[0]  = 0.25;  
            odom_msg.twist.covariance[7]  = 0.25;
            odom_msg.twist.covariance[35] = 0.10;
        } else {
            odom_msg.twist.covariance[0]  = 0.02;  
            odom_msg.twist.covariance[7]  = 0.02;  
            odom_msg.twist.covariance[35] = 0.04;  
        }
        // these variances were created somewhat arbitrarily for ekf to also pay attention to imu data

        odom_pub_->publish(odom_msg);
        last_time_ = now;
    }

    double ticks_per_rev_;
    double wheel_radius_;
    double L_sum_;
    std::vector<std::string> joint_names_;
    std::vector<unsigned int> pin_assignments_;

    std::atomic<long long> pulse_counts_[4];
    long long last_pulse_counts_[4];
    std::vector<double> joint_positions_;
    std::vector<double> joint_velocities_;
    std::vector<int> current_directions_;

    gpiod::chip chip_;
    std::vector<std::thread> worker_threads_;
    std::atomic<bool> keep_running_{true};

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::TimerBase::SharedPtr pub_timer_;
    rclcpp::Time last_time_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WheelEncoderPublisher>());
    rclcpp::shutdown();
    return 0;
}