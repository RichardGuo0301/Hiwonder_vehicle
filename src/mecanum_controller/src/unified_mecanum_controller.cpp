#include <memory>
#include <string>
#include <vector>
#include <thread>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <atomic>
#include <gpiod.hpp>
#include <lgpio.h>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

class UnifiedMecanumController : public rclcpp::Node
{
public:
    UnifiedMecanumController() : Node("unified_mecanum_controller")
    {
        ticks_per_rev_ = 990.0; // 11 ticks per rev (website), 90:1 reduction
        wheel_radius_ = 0.097 / 2.0; // diameter given on website
        L_sum_ = 0.104 + 0.098; // manually measured

        // motion parameters
        this->declare_parameter("max_wheel_omega", 36.0);
        this->declare_parameter("max_acceleration", 50.0); 
        this->declare_parameter("kp", std::vector<double>{4.3, 4.3, 4.3, 4.3});
        this->declare_parameter("ki", std::vector<double>{1.4, 1.3, 1.7, 1.25});
        this->declare_parameter("kd", std::vector<double>{0.035, 0.03, 0.037, 0.03});

        max_wheel_omega_ = this->get_parameter("max_wheel_omega").as_double();
        max_acceleration_ = this->get_parameter("max_acceleration").as_double();
        kp_ = this->get_parameter("kp").as_double_array();
        ki_ = this->get_parameter("ki").as_double_array();
        kd_ = this->get_parameter("kd").as_double_array();

        // live pid/parameter tuning with command line
        param_callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&UnifiedMecanumController::parametersCallback, this, std::placeholders::_1));

        // pin assignments
        joint_names_ = {"front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel"};
        encoder_pins_ = {2, 4, 25, 3}; 
        dir_in1_ = {20, 19, 5,  23};
        dir_in2_ = {16, 26, 6,  24};
        en_pins_ = {21, 12, 13, 22}; 

        for (int i = 0; i < 4; ++i) {
            pulse_counts_[i].store(0);
            last_pulse_counts_[i] = 0;
            actual_directions_[i].store(1); 
            target_speeds_[i] = 0.0;
            ramped_target_speeds_[i] = 0.0; 
            error_integrals_[i] = 0.0;
            last_error_[i] = 0.0;
        }

        joint_positions_ = {0.0, 0.0, 0.0, 0.0};
        joint_velocities_ = {0.0, 0.0, 0.0, 0.0};

        lg_handle_ = lgGpiochipOpen(0);

        for (size_t i = 0; i < 4; ++i) {
            lgGpioClaimOutput(lg_handle_, 0, dir_in1_[i], 0);
            lgGpioClaimOutput(lg_handle_, 0, dir_in2_[i], 0);
            lgGpioClaimOutput(lg_handle_, 0, en_pins_[i], 0);
            lgTxPwm(lg_handle_, en_pins_[i], 200, 0, 0, 0); 
        }

        try {
            gpiod_chip_ = gpiod::chip("0");
            for (size_t i = 0; i < encoder_pins_.size(); ++i) {
                worker_threads_.push_back(std::thread(&UnifiedMecanumController::monitorEncoderPin, this, i));
            }
        } catch (const std::exception& e) {
            RCLCPP_FATAL(this->get_logger(), "Failed to initialize gpiod chip: %s", e.what());
            throw;
        }


        // ros2 communication
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, std::bind(&UnifiedMecanumController::cmdVelCallback, this, std::placeholders::_1));

        joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

        last_time_ = this->get_clock()->now();
        control_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50), std::bind(&UnifiedMecanumController::controlAndPublishLoop, this));

        RCLCPP_INFO(this->get_logger(), "Motor Controller and Odometry started");
    }

    ~UnifiedMecanumController()
    {
        keep_running_ = false;
        for (auto& th : worker_threads_) {
            if (th.joinable()) th.join();
        }
        stopMotors();
        lgGpiochipClose(lg_handle_);
    }

private:
    rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter> &parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        result.reason = "success";

        std::lock_guard<std::mutex> lock(param_mutex_);
        for (const auto &param : parameters) {
            if (param.get_name() == "kp") {
                kp_ = param.as_double_array();
                RCLCPP_INFO(this->get_logger(), "Live update: kp modified.");
            } else if (param.get_name() == "ki") {
                ki_ = param.as_double_array();
                RCLCPP_INFO(this->get_logger(), "Live update: ki modified.");
            } else if (param.get_name() == "kd") {
                kd_ = param.as_double_array();
                RCLCPP_INFO(this->get_logger(), "Live update: kd modified.");
            } else if (param.get_name() == "max_wheel_omega") {
                max_wheel_omega_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "Live update: max_wheel_omega modified.");
            } else if (param.get_name() == "max_acceleration") {
                max_acceleration_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "Live update: max_acceleration modified.");
            }
        }
        return result;
    }

    void stopMotors()
    {
        for (size_t i = 0; i < 4; ++i) {
            lgGpioWrite(lg_handle_, dir_in1_[i], 0);
            lgGpioWrite(lg_handle_, dir_in2_[i], 0);
            lgTxPwm(lg_handle_, en_pins_[i], 200, 0, 0, 0);
        }
    }

    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        double v_x = msg->linear.x;
        double v_y = msg->linear.y;
        double w_z = msg->angular.z;

        std::lock_guard<std::mutex> lock(vel_mutex_);
        target_speeds_[0] = (v_x + v_y + L_sum_ * w_z) / wheel_radius_; 
        target_speeds_[1] = (v_x - v_y - L_sum_ * w_z) / wheel_radius_; 
        target_speeds_[2] = (v_x + v_y - L_sum_ * w_z) / wheel_radius_; 
        target_speeds_[3] = (v_x - v_y + L_sum_ * w_z) / wheel_radius_; 
    }

    void monitorEncoderPin(size_t wheel_index)
    {
        unsigned int pin_num = encoder_pins_[wheel_index];
        gpiod::line line = gpiod_chip_.get_line(pin_num);
        
        gpiod::line_request config;
        config.consumer = "encoder_track_" + std::to_string(pin_num);
        config.request_type = gpiod::line_request::EVENT_RISING_EDGE;
        config.flags = gpiod::line_request::FLAG_BIAS_PULL_UP;
        line.request(config);

        while (keep_running_ && rclcpp::ok()) {
            if (line.event_wait(std::chrono::milliseconds(10))) {
                line.event_read(); 
                pulse_counts_[wheel_index] += (1 * actual_directions_[wheel_index].load());
            }
            std::this_thread::yield();
        }
    }

    void controlAndPublishLoop()
    {
        auto now = this->get_clock()->now();
        double dt = (now - last_time_).seconds();
        if (dt <= 0.0 || dt > 0.2) {
            last_time_ = now;
            return;
        }

        double current_targets[4];
        {
            std::lock_guard<std::mutex> lock(vel_mutex_);
            for (size_t i = 0; i < 4; ++i) {
                current_targets[i] = target_speeds_[i];
            }
        }

        // safely grab latest parameters for this control cycle
        std::vector<double> current_kp, current_ki, current_kd;
        double current_omega;
        double current_max_accel;
        {
            std::lock_guard<std::mutex> lock(param_mutex_);
            current_kp = kp_;
            current_ki = ki_;
            current_kd = kd_;
            current_omega = max_wheel_omega_;
            current_max_accel = max_acceleration_;
        }

        sensor_msgs::msg::JointState js_msg;
        js_msg.header.stamp = now;

        for (size_t i = 0; i < 4; ++i) {
            long long current_ticks = pulse_counts_[i].load();
            long long delta_ticks = current_ticks - last_pulse_counts_[i];
            last_pulse_counts_[i] = current_ticks;

            joint_positions_[i] = (static_cast<double>(current_ticks) / ticks_per_rev_) * 2.0 * M_PI;
            joint_velocities_[i] = ((static_cast<double>(delta_ticks) / ticks_per_rev_) * 2.0 * M_PI) / dt;

            js_msg.name.push_back(joint_names_[i]);
            js_msg.position.push_back(joint_positions_[i]);
            js_msg.velocity.push_back(joint_velocities_[i]);

            // smooth out  target velocity jump
            double raw_target = current_targets[i];
            double max_step = current_max_accel * dt;

            if (raw_target > ramped_target_speeds_[i]) {
                ramped_target_speeds_[i] = std::min(raw_target, ramped_target_speeds_[i] + max_step);
            } else if (raw_target < ramped_target_speeds_[i]) {
                ramped_target_speeds_[i] = std::max(raw_target, ramped_target_speeds_[i] - max_step);
            }

            // use the newly smoothed target for control calculations
            double target = ramped_target_speeds_[i]; 
            double measured = joint_velocities_[i];

            if (target > 0.01) {
                actual_directions_[i].store(1);
            } else if (target < -0.01) {
                actual_directions_[i].store(-1);
            }

            if (std::abs(target) < 0.02) {
                error_integrals_[i] = 0.0; 
                lgGpioWrite(lg_handle_, dir_in1_[i], 1); 
                lgGpioWrite(lg_handle_, dir_in2_[i], 1); 
                lgTxPwm(lg_handle_, en_pins_[i], 200, 100.0, 0, 0);
                continue; 
            }

            double error = target - measured;
            error_integrals_[i] += error * dt;
            error_integrals_[i] = std::max(-50.0, std::min(50.0, error_integrals_[i]));

            double derivative = (error - last_error_[i]) / dt;
            last_error_[i] = error;

            double feedforward = (target / current_omega) * 100.0;
            
            double duty_output = feedforward + (current_kp[i] * error) + (current_ki[i] * error_integrals_[i]) + (current_kd[i] * derivative);

            double duty = std::abs(duty_output);
            duty = std::max(0.0, std::min(100.0, duty)); 

            bool forward = (duty_output >= 0); 

            if (i == 0 || i == 2 || i == 3) { 
                lgGpioWrite(lg_handle_, dir_in1_[i], forward ? 0 : 1);
                lgGpioWrite(lg_handle_, dir_in2_[i], forward ? 1 : 0);
            } else { 
                lgGpioWrite(lg_handle_, dir_in1_[i], forward ? 1 : 0);
                lgGpioWrite(lg_handle_, dir_in2_[i], forward ? 0 : 1);
            }

            lgTxPwm(lg_handle_, en_pins_[i], 200, duty, 0, 0);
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
        
        if (std::abs(wz) > 0.5) { 
            odom_msg.twist.covariance[0]  = 0.25;  
            odom_msg.twist.covariance[7]  = 0.25;
            odom_msg.twist.covariance[35] = 0.10;
        } else {
            odom_msg.twist.covariance[0]  = 0.02;  
            odom_msg.twist.covariance[7]  = 0.02;  
            odom_msg.twist.covariance[35] = 0.04;  
        }

        odom_pub_->publish(odom_msg);
        
        /*
        // Monitor individual wheel performance every 50ms
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 50,
            "\n"
            "FL -> Target: %6.2f | Actual: %6.2f (rad/s)\n"
            "FR -> Target: %6.2f | Actual: %6.2f (rad/s)\n"
            "RL -> Target: %6.2f | Actual: %6.2f (rad/s)\n"
            "RR -> Target: %6.2f | Actual: %6.2f (rad/s) ---",
            ramped_target_speeds_[0], joint_velocities_[0], 
            ramped_target_speeds_[1], joint_velocities_[1],
            ramped_target_speeds_[2], joint_velocities_[2],
            ramped_target_speeds_[3], joint_velocities_[3]
        );
        */
        last_time_ = now;
    }

    double ticks_per_rev_;
    double wheel_radius_;
    double L_sum_;
    
    // Parameter backing variables
    double max_wheel_omega_;
    double max_acceleration_;
    std::vector<double> kp_;
    std::vector<double> ki_;
    std::vector<double> kd_;

    std::vector<std::string> joint_names_;
    std::vector<unsigned int> encoder_pins_;
    std::vector<unsigned int> dir_in1_;
    std::vector<unsigned int> dir_in2_;
    std::vector<unsigned int> en_pins_;

    std::atomic<long long> pulse_counts_[4];
    long long last_pulse_counts_[4];
    std::atomic<int> actual_directions_[4];
    
    std::vector<double> joint_positions_;
    std::vector<double> joint_velocities_;
    double target_speeds_[4];
    double ramped_target_speeds_[4]; // Variable to hold the smoothed target
    double error_integrals_[4];
    double last_error_[4];

    std::mutex vel_mutex_;
    std::mutex param_mutex_; // Mutex for safe parameter live-updates
    int lg_handle_;
    gpiod::chip gpiod_chip_;
    std::vector<std::thread> worker_threads_;
    std::atomic<bool> keep_running_{true};

    OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::Time last_time_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<UnifiedMecanumController>();
    
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    
    rclcpp::shutdown();
    return 0;
}