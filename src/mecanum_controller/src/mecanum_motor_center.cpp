#include <memory>
#include <algorithm>
#include <cmath>
#include <vector>
#include <lgpio.h>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

class MecanumMotorCenter : public rclcpp::Node
{
public:
    MecanumMotorCenter() : Node("mecanum_motor_node")
    {
        wheel_radius_ = 0.097 / 2.0; // website says 0.097mm diameter, maybe should reduce it for possible compression
        L_sum_ = 0.104 + 0.098; // measured from robot
        max_wheel_omega = 11.52; // 110 rated rpm to rev per sec 

        // Pin Allocations:
        // Layout in order: IN1, IN2 for FR, BL, BR
        dir_pins_ = {20, 16, 19, 26, 5, 6, 23, 24};
        en_pins_  = {21, 12, 13, 22}; // FL_EN, FR_EN, BL_EN, BR_EN

        // Open local GPIO handle using lgpio (Device 0)
        lg_handle_ = lgGpiochipOpen(0);
        if (lg_handle_ < 0) {
            RCLCPP_FATAL(this->get_logger(), "Failed to open lgpio Chip 0. Code: %d", lg_handle_);
            return;
        }

        // Initialize Direction lines as Standard Outputs
        for (unsigned int pin : dir_pins_) {
            if (lgGpioClaimOutput(lg_handle_, 0, pin, 0) < 0) {
                RCLCPP_ERROR(this->get_logger(), "Failed to claim direction pin: %d", pin);
            }
        }

        for (unsigned int pin : en_pins_) {
            if (lgGpioClaimOutput(lg_handle_, 0, pin, 0) < 0) {
                RCLCPP_ERROR(this->get_logger(), "Failed to claim enable pin: %d", pin);
            }
            if (lgTxPwm(lg_handle_, pin, 200, 0, 0, 0) < 0) {
                RCLCPP_ERROR(this->get_logger(), "Failed to initialize PWM on pin: %d", pin);
            }
        }

        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, std::bind(&MecanumMotorCenter::cmdVelCallback, this, std::placeholders::_1));

        

        RCLCPP_INFO(this->get_logger(), "Mecanum Motor Node Running.");
    }

    ~MecanumMotorCenter()
    {
        stopMotors();
        lgGpiochipClose(lg_handle_);
    }

private:
    void stopMotors()
    {
        for (unsigned int pin : dir_pins_) {
            lgGpioWrite(lg_handle_, pin, 0);
        }
        // force all background hardware PWM channels to zero speed
        for (unsigned int pin : en_pins_) {
            lgTxPwm(lg_handle_, pin, 200, 0, 0, 0);
        }
    }

    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        double v_x = msg->linear.x;
        double v_y = msg->linear.y;
        double w_z = msg->angular.z;

        // mecanum inverse kinematics map
        double fl_speed = (v_x + v_y + L_sum_ * w_z) / wheel_radius_;
        double fr_speed = (v_x - v_y - L_sum_ * w_z) / wheel_radius_;
        double bl_speed = (v_x + v_y - L_sum_ * w_z) / wheel_radius_;
        double br_speed = (v_x - v_y + L_sum_ * w_z) / wheel_radius_;

        double fl_duty = 0.0;
        double fr_duty = 0.0;
        double bl_duty = 0.0;
        double br_duty = 0.0;

        // FRONT LEFT WHEEL
        if (std::abs(fl_speed) < 0.02) {
            fl_duty = 100.0; //max braking force
            lgGpioWrite(lg_handle_, 20, 1); 
            lgGpioWrite(lg_handle_, 16, 1); 
        } else { // speed scaling 
            fl_duty = std::min(100.0, (std::abs(fl_speed) / max_wheel_omega) * 100.0);
            lgGpioWrite(lg_handle_, 20, (fl_speed >= 0) ? 0 : 1); 
            lgGpioWrite(lg_handle_, 16, (fl_speed >= 0) ? 1 : 0); 
        }

        // FRONT RIGHT WHEEL
        if (std::abs(fr_speed) < 0.02) {
            fr_duty = 100.0;
            lgGpioWrite(lg_handle_, 19, 1); 
            lgGpioWrite(lg_handle_, 26, 1); 
        } else {
            fr_duty = std::min(100.0, (std::abs(fr_speed) / max_wheel_omega) * 100.0);
            lgGpioWrite(lg_handle_, 19, (fr_speed >= 0) ? 1 : 0); 
            lgGpioWrite(lg_handle_, 26, (fr_speed >= 0) ? 0 : 1); 
        }

        // BACK LEFT WHEEL
        if (std::abs(bl_speed) < 0.02) {
            bl_duty = 100.0;
            lgGpioWrite(lg_handle_, 5,  1); 
            lgGpioWrite(lg_handle_, 6,  1); 
        } else {
            bl_duty = std::min(100.0, (std::abs(bl_speed) / max_wheel_omega) * 100.0);
            lgGpioWrite(lg_handle_, 5,  (bl_speed >= 0) ? 0 : 1); 
            lgGpioWrite(lg_handle_, 6,  (bl_speed >= 0) ? 1 : 0); 
        }

        // BACK RIGHT WHEEL
        if (std::abs(br_speed) < 0.02) {
            br_duty = 100.0;
            lgGpioWrite(lg_handle_, 23, 1); 
            lgGpioWrite(lg_handle_, 24, 1); 
        } else {
            br_duty = std::min(100.0, (std::abs(br_speed) / max_wheel_omega) * 100.0);
            lgGpioWrite(lg_handle_, 23, (br_speed >= 0) ? 0 : 1); 
            lgGpioWrite(lg_handle_, 24, (br_speed >= 0) ? 1 : 0); 
        }

        // latch output PWM commands
        lgTxPwm(lg_handle_, 21, 200, fl_duty, 0, 0); 
        lgTxPwm(lg_handle_, 12, 200, fr_duty, 0, 0); 
        lgTxPwm(lg_handle_, 13, 200, bl_duty, 0, 0); 
        lgTxPwm(lg_handle_, 22, 200, br_duty, 0, 0);

        //RCLCPP_INFO(this->get_logger(), 
        //    "Duties -> FL:%.1f%% (R:%d) | FR:%.1f%% (R:%d) | BL:%.1f%% (R:%d) | BR:%.1f%% (R:%d)", 
        //    fl_duty, r_fl, fr_duty, r_fr, bl_duty, r_bl, br_duty, r_br);
    }

    int lg_handle_;
    std::vector<unsigned int> dir_pins_;
    std::vector<unsigned int> en_pins_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;

    double wheel_radius_;
    double L_sum_;
    double max_wheel_omega;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MecanumMotorCenter>());
    rclcpp::shutdown();
    return 0;
}