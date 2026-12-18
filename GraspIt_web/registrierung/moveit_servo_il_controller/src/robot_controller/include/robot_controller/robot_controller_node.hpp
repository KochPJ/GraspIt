#include <memory>
#include <string>
#include <vector>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/bool.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "robot_controller/pose_spline.hpp"

namespace robot_controller
{

class RobotControllerNode : public rclcpp::Node
{
public:
  RobotControllerNode();
  ~RobotControllerNode() = default;

private:

  // Per-source tracking state. Two instances, never one shared: the two topics
  // feed different splines, and a shared phase would be a bug waiting for the
  // first /trajectory_source_flag toggle. The code path is shared; the state is
  // not.
  struct TrajectoryTracker
  {
    PoseSpline spline;
    double s = 0.0;          // spline phase, in waypoint-index units
    bool dirty = false;      // a new message is waiting to be splined
    bool resync = true;      // force a full re-acquire on the next cycle
    bool ff_gated = true;    // hold feedforward until back on the path
  };

  // Callback Functions
  void trajectoryCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg);
  void ilMoveToPoseTrajectoryCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg);
  void modeFlagCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void spacenavCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  void tcpPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  void controlLoop();

  // Control Functions
  geometry_msgs::msg::Pose getCurrentPose(bool& valid);
  geometry_msgs::msg::Pose getCurrentPoseFromTF(bool& valid);
  geometry_msgs::msg::Pose getCurrentPoseFromTopic(bool& valid); // method to receive positions from a topic instead of TF
  bool isSpaceNavActive();
  bool isTrajectoryStale();
  bool isILMoveToPoseTrajectoryStale();
  geometry_msgs::msg::TwistStamped calculateTrajectoryTwist(
    const geometry_msgs::msg::Pose& current_pose,
    const geometry_msgs::msg::PoseArray& trajectory,
    TrajectoryTracker& tracker);
  void markTrackersOffPath();
  geometry_msgs::msg::TwistStamped applyAxisAlignment(
    const geometry_msgs::msg::TwistStamped& twist,
    const geometry_msgs::msg::Pose& current_pose);
  geometry_msgs::msg::TwistStamped applyAxisConstraints(
    const geometry_msgs::msg::TwistStamped& twist,
    const geometry_msgs::msg::Pose& current_pose);
  geometry_msgs::msg::TwistStamped calculateAlignmentCorrection(
    const geometry_msgs::msg::Pose& current_pose);
  geometry_msgs::msg::TwistStamped applySafetyLimits(const geometry_msgs::msg::TwistStamped& twist);
  void publishTwist(const geometry_msgs::msg::TwistStamped& twist);
  geometry_msgs::msg::TwistStamped scaleSpaceNavTwist(const geometry_msgs::msg::TwistStamped& twist);

  // Utility Functions
  geometry_msgs::msg::TwistStamped createZeroTwist();
  geometry_msgs::msg::Pose makeIdentityPose();
  double calculateDistance(const geometry_msgs::msg::Pose& pose1, const geometry_msgs::msg::Pose& pose2);

  // Parameter Handlers
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // Subscribers
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr trajectory_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr il_move_to_pose_trajectory_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mode_flag_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr spacenav_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pose_sub_; 

  // Publisher
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr servo_twist_pub_;

  // Timer for control loop
  rclcpp::TimerBase::SharedPtr control_timer_;

  // TF2 for coordinate transformations
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // --- State Variables (Not in initializer list) ---
  
  // Pose as published to the tcp pose topic
  geometry_msgs::msg::PoseStamped::SharedPtr latest_tcp_pose_;
  std::mutex tcp_pose_mutex_;

  // Current trajectory from Diffusion Policy
  geometry_msgs::msg::PoseArray current_trajectory_;

  // Current trajectory from move-to-pose IL controller
  geometry_msgs::msg::PoseArray il_move_to_pose_trajectory_;

  // Spline + phase state for each of the two sources above.
  TrajectoryTracker dp_tracker_;
  TrajectoryTracker il_tracker_;

  // Latest SpaceNav command
  geometry_msgs::msg::TwistStamped spacenav_twist_;
  
  // Timestamps for timeout detection
  rclcpp::Time last_trajectory_time_;
  rclcpp::Time last_il_move_to_pose_trajectory_time_;
  rclcpp::Time last_spacenav_time_;

  // Feature Flags
  bool enable_coordinate_constraints_; // Enable/disable z-coordinate and orientation constraints for the end-effector


  // --- Configuration Parameters (Ordered to match constructor initializer list) ---

  // Trajectory State
  bool trajectory_received_;
  bool il_move_to_pose_trajectory_received_;

  // Control Mode
  bool use_diffusion_policy_;              // true = diffusion_policy, false = il_controller_move

  // Spacenav Limits
  double max_linear_twist_from_spacemouse_;    // Maximum linear velocity (m/s)
  double max_angular_twist_from_spacemouse_;   // Maximum angular velocity (rad/s)

  // Spacenav Scaling
  double spacenav_translation_scaling_factor_;  // scales linear input
  double spacenav_rotation_scaling_factor_;     // scales angular input

  // Control Gains
  // These no longer carry the speed - the spline's derivative does. They only
  // close the residual tracking error, so kp is a convergence time constant
  // (tau = 1/kp) rather than a speed knob.
  double kp_linear_;         // Proportional gain for position control
  double kp_angular_;        // Proportional gain for orientation control

  // Spline Tracking
  double trajectory_dt_;           // seconds per waypoint index (contract value)
  double lookahead_index_;         // reference lead, in waypoint-index units
  double feedforward_scale_;       // bring-up gate; 1.0 = full feedforward
  double max_tracking_error_m_;    // caps the linear feedback term
  double max_tracking_error_rad_;  // caps the angular feedback term
  double projection_window_idx_;   // max phase advance per cycle
  double acquire_window_idx_;      // forward bracket when re-seating on a new chunk
  double max_path_speed_;          // caps the linear feedforward
  double max_path_rate_;           // caps the angular feedforward

  // Thresholds & Timeouts
  double spacenav_active_threshold_;  // Threshold for detecting active SpaceNav
  double spacenav_timeout_;           // Timeout for SpaceNav data (seconds)
  double trajectory_timeout_;         // Timeout for trajectory data (seconds)

  // Alignment to the z-axis
  double kp_alignment_;      // P-gain for alignment correction
  double z_alignment_threshold_;     // below this Z, EE is nudged toward aligned orientation

  // Frames
  std::string base_frame_;   // Base coordinate frame
  std::string ee_frame_;     // End-effector coordinate frame

  // Pose Source
  bool use_topic_position_; // true = use Topic, false = TF2
  std::string tcp_pose_topic_; // the topic from which the tcp_pose is received
  double max_pose_age_; // max age the Pose from the topic

  // Control Loop
  double control_frequency_;  // Hz

  // ROS Topics
  std::string trajectory_topic_;
  std::string il_move_to_pose_trajectory_topic_;
  std::string mode_flag_topic_;
  std::string spacenav_topic_;
  std::string servo_topic_;

  // Z Axis Constraints
  double z_height_threshold_;
  double z_braking_distance_; // distance from z_height_threshold_ at which to start braking in m
};

}  // namespace robot_controller