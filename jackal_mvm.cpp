#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

class MoveJackal : public rclcpp::Node
{
public:
  MoveJackal()
  : Node("one_cm"),
    has_start_(false),
    start_x_(0.0),
    start_y_(0.0),
    start_z_(0.0),
    distance_(0.0)
  {
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      [this](nav_msgs::msg::Odometry::UniquePtr msg) {
        this->odom_callback(std::move(msg));
      });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "/jackal_velocity_controller/cmd_vel_unstamped", 10);

    timer_ = this->create_wall_timer(100ms, [this]() {
      this->runner();
    });
  }

private:
  void odom_callback(nav_msgs::msg::Odometry::UniquePtr msg)
  {
    double current_x = msg->pose.pose.position.x;
    double current_y = msg->pose.pose.position.y;
    double current_z = msg->pose.pose.position.z;

    if (!has_start_) {
      start_x_ = current_x;
      start_y_ = current_y;
      start_z_ = current_z;
      has_start_ = true;
    } else {
      distance_ = std::sqrt(
        std::pow(current_x - start_x_, 2) +
        std::pow(current_y - start_y_, 2) +
        std::pow(current_z - start_z_, 2)
      );
    }
  }

  void runner()
  {
    auto message = geometry_msgs::msg::Twist();

    if (distance_ < 0.01) {
      message.linear.x = 0.02;
    } else {
      message.linear.x = 0.0;
    }

    cmd_pub_->publish(message);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool has_start_;
  double start_x_;
  double start_y_;
  double start_z_;
  double distance_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MoveJackal>());
  rclcpp::shutdown();
  return 0;
}