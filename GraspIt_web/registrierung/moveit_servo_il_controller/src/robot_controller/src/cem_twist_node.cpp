#include "robot_controller/cem_twist_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

namespace robot_controller
{

CemTwistNode::CemTwistNode(): Node("cem_twist_node"),
  cem_twist_received_(false),
  spacenav_active_threshold_(0.01),
  spacenav_timeout_(0.1),
  cem_timeout_(0.5),
  max_linear_twist_(0.7),
  max_angular_twist_(0.7),
  control_frequency_(100.0),
  base_frame_("base"),
  spacenav_topic_("/spacenav/twist_stamped"),
  cem_topic_("/servo_node/delta_twist_cmds_cem"),
  servo_topic_("/servo_node/delta_twist_cmds")
{
  RCLCPP_INFO(this->get_logger(), "Initializing CEM Twist Node...");

  spacenav_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
    spacenav_topic_,
    10,
    std::bind(&CemTwistNode::spacenavCallback, this, std::placeholders::_1)
  );

  cem_twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
    cem_topic_,
    10,
    std::bind(&CemTwistNode::cemTwistCallback, this, std::placeholders::_1)
  );

  servo_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    servo_topic_,
    10
  );

  spacenav_twist_ = createZeroTwist();
  cem_twist_ = createZeroTwist();
  last_spacenav_time_ = this->now();
  last_cem_twist_time_ = this->now();

  auto timer_period = std::chrono::duration<double>(1.0 / control_frequency_);
  control_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
    std::bind(&CemTwistNode::controlLoop, this)
  );

  RCLCPP_INFO(this->get_logger(), "CEM Twist Node initialized.");
  RCLCPP_INFO(this->get_logger(), "Publishing to servo topic: %s", servo_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "Listening to SpaceNav: %s | CEM twists: %s",
    spacenav_topic_.c_str(), cem_topic_.c_str());
}

void CemTwistNode::spacenavCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  spacenav_twist_ = *msg;
  last_spacenav_time_ = this->now();
}

void CemTwistNode::cemTwistCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  cem_twist_ = *msg;
  last_cem_twist_time_ = this->now();
  cem_twist_received_ = true;
}

geometry_msgs::msg::TwistStamped CemTwistNode::createZeroTwist() const
{
  geometry_msgs::msg::TwistStamped zero_twist;
  zero_twist.twist.linear.x = 0.0;
  zero_twist.twist.linear.y = 0.0;
  zero_twist.twist.linear.z = 0.0;
  zero_twist.twist.angular.x = 0.0;
  zero_twist.twist.angular.y = 0.0;
  zero_twist.twist.angular.z = 0.0;
  return zero_twist;
}

bool CemTwistNode::isSpaceNavActive() const
{
  auto dt = (this->now() - last_spacenav_time_).seconds();
  if (dt > spacenav_timeout_) {
    return false;
  }

  return (
    std::abs(spacenav_twist_.twist.linear.x) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.linear.y) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.linear.z) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.angular.x) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.angular.y) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.angular.z) > spacenav_active_threshold_
  );
}

bool CemTwistNode::isCemTwistFresh() const
{
  if (!cem_twist_received_) {
    return false;
  }

  auto dt = (this->now() - last_cem_twist_time_).seconds();
  return dt <= cem_timeout_;
}

geometry_msgs::msg::TwistStamped CemTwistNode::applySafetyLimits(
  const geometry_msgs::msg::TwistStamped& twist)
{
  geometry_msgs::msg::TwistStamped limited_twist = twist;

  limited_twist.twist.linear.x = std::clamp(
    twist.twist.linear.x,
    -max_linear_twist_,
    max_linear_twist_
  );
  limited_twist.twist.linear.y = std::clamp(
    twist.twist.linear.y,
    -max_linear_twist_,
    max_linear_twist_
  );
  limited_twist.twist.linear.z = std::clamp(
    twist.twist.linear.z,
    -max_linear_twist_,
    max_linear_twist_
  );

  limited_twist.twist.angular.x = std::clamp(
    twist.twist.angular.x,
    -max_angular_twist_,
    max_angular_twist_
  );
  limited_twist.twist.angular.y = std::clamp(
    twist.twist.angular.y,
    -max_angular_twist_,
    max_angular_twist_
  );
  limited_twist.twist.angular.z = std::clamp(
    twist.twist.angular.z,
    -max_angular_twist_,
    max_angular_twist_
  );

  if (twist.twist.linear.x != limited_twist.twist.linear.x ||
      twist.twist.linear.y != limited_twist.twist.linear.y ||
      twist.twist.linear.z != limited_twist.twist.linear.z ||
      twist.twist.angular.x != limited_twist.twist.angular.x ||
      twist.twist.angular.y != limited_twist.twist.angular.y ||
      twist.twist.angular.z != limited_twist.twist.angular.z) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      3000,
      "Twist command exceeded safety limits and was clamped"
    );
  }

  return limited_twist;
}

void CemTwistNode::publishTwist(const geometry_msgs::msg::TwistStamped& twist)
{
  geometry_msgs::msg::TwistStamped stamped_twist = twist;
  stamped_twist.header.stamp = this->now();
  stamped_twist.header.frame_id = base_frame_;

  servo_twist_pub_->publish(stamped_twist);
}

void CemTwistNode::controlLoop()
{
  geometry_msgs::msg::TwistStamped cmd_twist = createZeroTwist();
  std::string mode = "IDLE";

  if (isSpaceNavActive()) {
    mode = "MANUAL";
    cmd_twist = spacenav_twist_;
  } else if (isCemTwistFresh()) {
    mode = "CEM";
    cmd_twist = cem_twist_;
  }

  cmd_twist = applySafetyLimits(cmd_twist);
  publishTwist(cmd_twist);

  RCLCPP_INFO_THROTTLE(
    this->get_logger(),
    *this->get_clock(),
    2000,
    "Mode: %s | Cmd twist -> servo: [%.3f, %.3f, %.3f] | [%.3f, %.3f, %.3f]",
    mode.c_str(),
    cmd_twist.twist.linear.x,
    cmd_twist.twist.linear.y,
    cmd_twist.twist.linear.z,
    cmd_twist.twist.angular.x,
    cmd_twist.twist.angular.y,
    cmd_twist.twist.angular.z
  );
}

}  // namespace robot_controller
