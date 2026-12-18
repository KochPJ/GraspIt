#pragma once

#include <memory>
#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

namespace robot_controller
{

class CemTwistNode : public rclcpp::Node
{
public:
  CemTwistNode();
  ~CemTwistNode() = default;

private:
  void spacenavCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  void cemTwistCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  void controlLoop();

  geometry_msgs::msg::TwistStamped createZeroTwist() const;
  bool isSpaceNavActive() const;
  bool isCemTwistFresh() const;
  geometry_msgs::msg::TwistStamped applySafetyLimits(const geometry_msgs::msg::TwistStamped& twist);
  void publishTwist(const geometry_msgs::msg::TwistStamped& twist);

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr spacenav_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cem_twist_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr servo_twist_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  geometry_msgs::msg::TwistStamped spacenav_twist_;
  geometry_msgs::msg::TwistStamped cem_twist_;
  rclcpp::Time last_spacenav_time_;
  rclcpp::Time last_cem_twist_time_;
  bool cem_twist_received_;

  double spacenav_active_threshold_;
  double spacenav_timeout_;
  double cem_timeout_;
  double max_linear_twist_;
  double max_angular_twist_;
  double control_frequency_;

  std::string base_frame_;
  std::string spacenav_topic_;
  std::string cem_topic_;
  std::string servo_topic_;
};

}  // namespace robot_controller
