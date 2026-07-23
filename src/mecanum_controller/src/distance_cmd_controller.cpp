#include <cmath>
#include <vector>
#include <mutex>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_srvs/srv/trigger.hpp"

class DistanceCmdController : public rclcpp::Node
{
public:
    DistanceCmdController() : Node("distance_cmd_controller")
    {
        // initializing 6 default distances
        dist_ff_ = 10.0;
        dist_fl_ = 10.0;
        dist_bl_ = 10.0;
        dist_bb_ = 10.0;
        dist_br_ = 10.0;
        dist_fr_ = 10.0;

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        ff_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
            "/distance/ff", 10, [this](const sensor_msgs::msg::Range::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(dist_mutex_);
                dist_ff_ = msg->range;
            });

        fl_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
            "/distance/fl", 10, [this](const sensor_msgs::msg::Range::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(dist_mutex_);
                dist_fl_ = msg->range;
            });

        bl_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
            "/distance/bl", 10, [this](const sensor_msgs::msg::Range::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(dist_mutex_);
                dist_bl_ = msg->range;
            });

        bb_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
            "/distance/bb", 10, [this](const sensor_msgs::msg::Range::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(dist_mutex_);
                dist_bb_ = msg->range;
            });

        br_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
            "/distance/br", 10, [this](const sensor_msgs::msg::Range::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(dist_mutex_);
                dist_br_ = msg->range;
            });

        fr_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
            "/distance/fr", 10, [this](const sensor_msgs::msg::Range::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(dist_mutex_);
                dist_fr_ = msg->range;
            });

        eject_service_ = this->create_service<std_srvs::srv::Trigger>(
            "/eject", 
            std::bind(&DistanceCmdController::handleEjectCmd, this, std::placeholders::_1, std::placeholders::_2)
        );

        RCLCPP_INFO(this->get_logger(), "Distance Eject Started.");
    }

private:
    void handleEjectCmd(const std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request; 
        
        double threshold = 0.25;    // blocked distance (m)
        double escape_speed = 0.25; // escape speed 

        double current_distances[6];
        {
            std::lock_guard<std::mutex> lock(dist_mutex_); //CCW
            current_distances[0] = dist_ff_;
            current_distances[1] = dist_fl_;
            current_distances[2] = dist_bl_;
            current_distances[3] = dist_bb_;
            current_distances[4] = dist_br_;
            current_distances[5] = dist_fr_;
        }

        //looking for 3 consecutive free 
        bool found_escape = false;
        for (int i = 0; i < 6; i++) {
            int idx0 = i;
            int idx1 = (i + 1) % 6;
            int idx2 = (i + 2) % 6;

            if (current_distances[idx0] >= threshold && current_distances[idx1] >= threshold && current_distances[idx2] >= threshold) 
            {
                found_escape = true;
                break;
            }
        }

        if (!found_escape) {
            response->success = false;
            response->message = "Fewer than 3 consecutive free sides, not moving";
            RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
            return;
        }

        double v_x = 0.0;
        double v_y = 0.0;
        int blocked_count = 0;

        // computing eject vector
        if (current_distances[0] < threshold) {
            v_x += -1.0; 
            v_y += 0.0;
            blocked_count++;
        }
        if (current_distances[1] < threshold) {
            v_x += std::cos(-120.0 * M_PI / 180.0);
            v_y += std::sin(-120.0 * M_PI / 180.0);
            blocked_count++;
        }
        if (current_distances[2] < threshold) {
            v_x += std::cos(-60.0 * M_PI / 180.0);
            v_y += std::sin(-60.0 * M_PI / 180.0);
            blocked_count++;
        }
        if (current_distances[3] < threshold) {
            v_x += 1.0;
            v_y += 0.0;
            blocked_count++;
        }
        if (current_distances[4] < threshold) {
            v_x += std::cos(60.0 * M_PI / 180.0);
            v_y += std::sin(60.0 * M_PI / 180.0);
            blocked_count++;
        }
        if (current_distances[5] < threshold) {
            v_x += std::cos(120.0 * M_PI / 180.0);
            v_y += std::sin(120.0 * M_PI / 180.0);
            blocked_count++;
        }

        if (blocked_count == 0) {
            response->success = false;
            response->message = "No sides are within 25 cm, not moving";
            RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
            return;
        }

        double magnitude = std::sqrt(v_x * v_x + v_y * v_y);
        geometry_msgs::msg::Twist cmd_msg;
        
        if (magnitude > 0.0) {
            cmd_msg.linear.x = (v_x / magnitude) * escape_speed;
            cmd_msg.linear.y = (v_y / magnitude) * escape_speed;
            cmd_msg.angular.z = 0.0;
        }

        cmd_vel_pub_->publish(cmd_msg);

        //move for 1 sec
        stop_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(2000), 
            [this]() {
                geometry_msgs::msg::Twist stop_msg;
                cmd_vel_pub_->publish(stop_msg);
                stop_timer_->cancel(); 
            });

        response->success = true;
    }

    double dist_ff_, dist_fl_, dist_bl_, dist_bb_, dist_br_, dist_fr_;
    std::mutex dist_mutex_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr ff_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr fl_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr bl_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr bb_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr br_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr fr_sub_;
    
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr eject_service_;
    rclcpp::TimerBase::SharedPtr stop_timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DistanceCmdController>());
    rclcpp::shutdown();
    return 0;
}