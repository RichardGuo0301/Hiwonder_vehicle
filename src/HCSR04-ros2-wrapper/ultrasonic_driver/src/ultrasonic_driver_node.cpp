#include <memory>
#include <string>
#include <thread>
#include <chrono>
#include <atomic>
#include "rclcpp/rclcpp.hpp"
#include "libHCSR04/libHCSR04.h"
#include "sensor_msgs/msg/range.hpp"

using namespace std::chrono_literals;

// Group 1: Front, Back Left, Back Right
// Group 2: Back, Front Right, Front Left
enum class GroupState { GROUP_1, GROUP_2 };

class UltrasonicHCSR04Wrapper : public rclcpp::Node
{
public:
    UltrasonicHCSR04Wrapper() : Node("ultrasonic_driver_node"), current_group_(GroupState::GROUP_1)
    {
        this->declare_parameter("minimum_range", 2);
        this->declare_parameter("maximum_range", 400);
        this->declare_parameter("field_of_view", 15.0);
        
        // wiringpi IDs
        // Triggers
        this->declare_parameter("trigger_g1", 10); // Physical 24
        this->declare_parameter("trigger_g2", 11); // Physical 26
        
        // Echoes (Group 1)
        this->declare_parameter("echo_ff", 16);
        this->declare_parameter("echo_bl", 15);
        this->declare_parameter("echo_br", 31); 
        
        // Echoes (Group 2)
        this->declare_parameter("echo_bb", 30);
        this->declare_parameter("echo_fl", 14);
        this->declare_parameter("echo_fr", 1);

        int trig_g1, trig_g2;
        int echo_ff, echo_bl, echo_br;
        int echo_bb, echo_fl, echo_fr;

        this->get_parameter("minimum_range", min_range_);
        this->get_parameter("maximum_range", max_range_);
        this->get_parameter("field_of_view", fov_);
        
        this->get_parameter("trigger_g1", trig_g1);
        this->get_parameter("trigger_g2", trig_g2);
        
        this->get_parameter("echo_ff", echo_ff);
        this->get_parameter("echo_bl", echo_bl);
        this->get_parameter("echo_br", echo_br);
        
        this->get_parameter("echo_bb", echo_bb);
        this->get_parameter("echo_fl", echo_fl);
        this->get_parameter("echo_fr", echo_fr);

        // Group 1 Initialization
        sonar_ff_ = std::make_unique<HCSR04>(trig_g1, echo_ff);
        sonar_bl_ = std::make_unique<HCSR04>(trig_g1, echo_bl);
        sonar_br_ = std::make_unique<HCSR04>(trig_g1, echo_br);

        // Group 2 Initialization
        sonar_bb_ = std::make_unique<HCSR04>(trig_g2, echo_bb);
        sonar_fl_ = std::make_unique<HCSR04>(trig_g2, echo_fl);
        sonar_fr_ = std::make_unique<HCSR04>(trig_g2, echo_fr);

        // Publishers
        pub_ff_ = this->create_publisher<sensor_msgs::msg::Range>("/distance/ff", 10);
        pub_bl_ = this->create_publisher<sensor_msgs::msg::Range>("/distance/bl", 10);
        pub_br_ = this->create_publisher<sensor_msgs::msg::Range>("/distance/br", 10);
        
        pub_bb_ = this->create_publisher<sensor_msgs::msg::Range>("/distance/bb", 10);
        pub_fl_ = this->create_publisher<sensor_msgs::msg::Range>("/distance/fl", 10);
        pub_fr_ = this->create_publisher<sensor_msgs::msg::Range>("/distance/fr", 10);

        thread_running_ = true;
        worker_thread_ = std::thread(&UltrasonicHCSR04Wrapper::sensorLoop, this);
    }

    ~UltrasonicHCSR04Wrapper()
    {
        thread_running_ = false;
        if (worker_thread_.joinable()) {
            worker_thread_.join();
        }
    }

private:
    void sensorLoop()
    {
        const unsigned long timeout_us = 25000; 
        const std::chrono::milliseconds inter_sensor_delay = 40ms; 
        while (rclcpp::ok() && thread_running_) {
            switch (current_group_) {
            case GroupState::GROUP_1:
                pingAndPublish(sonar_ff_, pub_ff_, "ultrasonic_ff_link", timeout_us);
                std::this_thread::sleep_for(inter_sensor_delay);

                pingAndPublish(sonar_bl_, pub_bl_, "ultrasonic_bl_link", timeout_us);
                std::this_thread::sleep_for(inter_sensor_delay); 

                pingAndPublish(sonar_br_, pub_br_, "ultrasonic_br_link", timeout_us);
                std::this_thread::sleep_for(inter_sensor_delay); 

                current_group_ = GroupState::GROUP_2; 
                break;
                
            case GroupState::GROUP_2:
                pingAndPublish(sonar_bb_, pub_bb_, "ultrasonic_bb_link", timeout_us);
                std::this_thread::sleep_for(inter_sensor_delay); 

                pingAndPublish(sonar_fl_, pub_fl_, "ultrasonic_fl_link", timeout_us);
                std::this_thread::sleep_for(inter_sensor_delay); 

                pingAndPublish(sonar_fr_, pub_fr_, "ultrasonic_fr_link", timeout_us);
                std::this_thread::sleep_for(inter_sensor_delay); 

                current_group_ = GroupState::GROUP_1;
                break;
            }
        }
    }

    void pingAndPublish(const std::unique_ptr<HCSR04>& sonar, rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr pub, const std::string& frame_id, unsigned long timeout)
    {
        if (!sonar || !rclcpp::ok()) return;

        double distance = sonar->distance(timeout); 
        
        if (distance < 0.0) return; 

        auto msg = sensor_msgs::msg::Range();
        msg.header.stamp = this->now();
        msg.header.frame_id = frame_id;
        msg.radiation_type = 0;
        msg.field_of_view = fov_ * 0.0174532925199433; // deg to rad
        msg.min_range = static_cast<float>(min_range_) / 100.0f; // cm to m
        msg.max_range = static_cast<float>(max_range_) / 100.0f; // cm to m

        // Clamp values
        distance = (distance < min_range_) ? min_range_ : distance;
        distance = (distance > max_range_) ? max_range_ : distance;
        
        msg.range = distance / 100.0;  // cm to m

        pub->publish(msg);
    }
    // Sonar Objects
    std::unique_ptr<HCSR04> sonar_ff_, sonar_bl_, sonar_br_;
    std::unique_ptr<HCSR04> sonar_bb_, sonar_fl_, sonar_fr_;
    
    // Publishers
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr pub_ff_, pub_bl_, pub_br_;
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr pub_bb_, pub_fl_, pub_fr_;
    
    std::thread worker_thread_;
    std::atomic<bool> thread_running_;

    int min_range_;
    int max_range_;
    double fov_;
    GroupState current_group_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UltrasonicHCSR04Wrapper>()); 
    rclcpp::shutdown();
    return 0;
}