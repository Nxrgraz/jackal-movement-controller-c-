#include <iostream>
#include <chrono>
#include <memory>
#include <string>
#include <cmath>
#include <algorithm>
#include <vector>


#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

class degrees: public rclcpp::Node{
    public:
    degrees():
    Node("degrees"),
    start(true), start_yaw(0.0), rotation(0.0){
        publisher = this->create_publisher<geometry_msgs::msg::Twist>("/jackal_velocity_controller/cmd_vel_unstamped", 10);
        subscriber = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 10, [this](nav_msgs::msg::Odometry::UniquePtr msg){
            this-> callback(std::move(msg));
        });
        timer = this->create_wall_timer(100ms, [this](){
            this->rotate();
        });
    

    }
    private:
    void callback(nav_msgs::msg::Odometry::UniquePtr msg){
        double current_x = msg->pose.pose.orientation.x;
        double current_y = msg->pose.pose.orientation.y;
        double current_z = msg->pose.pose.orientation.z;
        double current_w = msg->pose.pose.orientation.w;
        double current_yaw = std::atan2(
      2.0 * (current_w * current_z + current_x * current_y),
      1.0 - 2.0 * (current_y * current_y + current_z * current_z)
    );
        if (start){
            start_yaw = current_yaw;
            start=false;
        }
        else{
            rotation = current_yaw - start_yaw;
        }
    }
    void rotate(){
        auto msg=geometry_msgs::msg::Twist();
        double error1 = 0 - rotation;
        double error2 = 1.57 - rotation;
        double error3 = 3.14 - rotation;
        double error4 = -1.57 - rotation;
        double error5 = -3.14 - rotation;
        std::vector<double> targets = {
    error1,
    error2,
    error3,
    error4,
    error5
};
        double closest_error = *std::min_element(
        targets.begin(),
        targets.end(),
        [](double a, double b)
    {
        return std::abs(a) < std::abs(b);
    }
);


       if (std::abs(closest_error) < 0.087){
            msg.angular.z = 0.0;
        }
        else if(closest_error>0.0){
            msg.angular.z=0.2;
        }
        else {
            msg.angular.z = -0.2;
        }
        publisher->publish(msg);

    }
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscriber;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher;
    rclcpp::TimerBase::SharedPtr timer;


    bool start;
    double start_yaw;
    double rotation;


};



int main(int argc, char*argv[]){

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<degrees>());
    rclcpp::shutdown();
    return 0;
}