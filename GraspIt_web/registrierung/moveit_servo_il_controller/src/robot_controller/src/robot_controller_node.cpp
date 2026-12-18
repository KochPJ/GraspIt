#include "robot_controller/robot_controller_node.hpp"

#include <tuple>

namespace robot_controller
{
// Constructor
RobotControllerNode::RobotControllerNode(): Node("robot_controller_node"),
// Trajectory State
trajectory_received_(false),
il_move_to_pose_trajectory_received_(false),
// Control Mode 
use_diffusion_policy_(true), // dp
// Spacenav Limits 
// Servo runs with command_in_type "unitless" and silently drops any command with a component
// outside [-1, 1], so the final output must stay within that range.
max_linear_twist_from_spacemouse_(1.0), //caps the final allowed output
max_angular_twist_from_spacemouse_(1.0),
// Spacenav Scaling
spacenav_translation_scaling_factor_(0.8), //scaling changes the input amount. Is clamped in the scaleSpaceNavTwist function
spacenav_rotation_scaling_factor_(1.0),
// Control Gains
// Down from 20 / 7.5: the spline derivative now supplies the speed, so these
// only close the residual error. kp = 20 is tau = 50 ms, which sits on top of
// the loop's own lag (pose age up to max_pose_age_, plus servo and RTDE) - an
// oscillator. Start conservative and raise during bring-up.
kp_linear_(2.0),
kp_angular_(2.0),
// Spline Tracking
trajectory_dt_(0.1),             // both live producers step at 100 ms
lookahead_index_(1.0),           // ~100 ms of latency compensation
feedforward_scale_(1.0),
max_tracking_error_m_(0.05),     // dataset q99 displacement per 100 ms step
max_tracking_error_rad_(0.3),    // dataset q99 was ~0.23 rad per step
projection_window_idx_(1.0),     // 100x the physical per-tick phase advance
acquire_window_idx_(8.0),        // covers the ~300-500 ms inference latency
max_path_speed_(0.5),            // dataset q99 was 0.05 m per 100 ms step
max_path_rate_(2.0),             // dataset q99 was ~0.23 rad per step
// Thresholds & Timeouts
spacenav_active_threshold_(0.05),
spacenav_timeout_(1.5),
trajectory_timeout_(0.5),
// Alignment to the z-axis 
kp_alignment_(4.0),
z_alignment_threshold_(0.01), // TCP z (m) below which the EE is nudged upright; live parameter z_alignment_threshold
// Frames 
base_frame_("base"),
ee_frame_("tool0"),
// Pose Source 
use_topic_position_(true), // true = use given tcp_pose_topic_ as source for pose, false = TF2
tcp_pose_topic_("/tcp_pose_broadcaster/pose"), // This needs to publish the pose of the end-effector in the base frame. It must be a PoseStamped message.
max_pose_age_(0.05),
// Control Loop
control_frequency_(100.0),
// ROS Topics
trajectory_topic_("/diffusion_policy/trajectory"),
il_move_to_pose_trajectory_topic_("/il_controller_move"),
mode_flag_topic_("/trajectory_source_flag"),
spacenav_topic_("/spacenav/twist_stamped"),
servo_topic_("/servo_node/delta_twist_cmds"),
// Z Axis Constraints 
z_height_threshold_(-0.044),   // height at which to stop descending 
z_braking_distance_(0.005)     // Slow down during the final 0.5 cm
{
  RCLCPP_INFO(this->get_logger(), "Initializing Robot Controller Node...");

  // Initialize parameters
  enable_coordinate_constraints_ = this->declare_parameter("enable_coordinate_constraints", true);

  // Tracking parameters. These get changed repeatedly between hardware runs, so
  // they are live-settable rather than constructor constants.
  kp_linear_              = this->declare_parameter("kp_linear", kp_linear_);
  kp_angular_             = this->declare_parameter("kp_angular", kp_angular_);
  trajectory_dt_          = this->declare_parameter("trajectory_dt", trajectory_dt_);
  lookahead_index_        = this->declare_parameter("lookahead_index", lookahead_index_);
  feedforward_scale_      = this->declare_parameter("feedforward_scale", feedforward_scale_);
  max_tracking_error_m_   = this->declare_parameter("max_tracking_error_m", max_tracking_error_m_);
  max_tracking_error_rad_ = this->declare_parameter("max_tracking_error_rad", max_tracking_error_rad_);
  projection_window_idx_  = this->declare_parameter("projection_window_idx", projection_window_idx_);
  acquire_window_idx_     = this->declare_parameter("acquire_window_idx", acquire_window_idx_);
  max_path_speed_         = this->declare_parameter("max_path_speed", max_path_speed_);
  max_path_rate_          = this->declare_parameter("max_path_rate", max_path_rate_);
  // Below this TCP height (m, base frame) the EE is turned upright - in every mode, IDLE
  // included, so a pose that ur_mover parks lower than this gets straightened as soon as the arm
  // is handed back to servo. Live-settable so it can be lowered for grasps near the table; a
  // value under z_height_threshold_ switches the alignment off without touching the z floor.
  z_alignment_threshold_  = this->declare_parameter("z_alignment_threshold", z_alignment_threshold_);

  // Runtime parameter updates. Every value is range-checked: a bad
  // trajectory_dt rescales every commanded velocity instantly, so a fat-fingered
  // entry is a hardware event, not a typo.
  //
  // trajectory_dt tops out at 10 s/index rather than the producers' 0.1 so a
  // sparse hand-written trajectory can be walked slowly for a bring-up test:
  // raising dt is the one knob that slows a fixed set of waypoints without
  // touching the waypoints themselves. Note it also stretches the meaning of
  // lookahead_index, which is in INDEX units - at dt = 5 a lead of 1.0 is five
  // seconds ahead. Scale the lead down with it.
  param_cb_handle_ = this->add_on_set_parameters_callback(
  [this](const std::vector<rclcpp::Parameter>& params) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    // Range-checked doubles: name -> {destination, min, max}.
    const std::vector<std::tuple<std::string, double*, double, double>> numeric = {
      {"kp_linear",              &kp_linear_,              0.0,   50.0},
      {"kp_angular",             &kp_angular_,             0.0,   50.0},
      {"trajectory_dt",          &trajectory_dt_,          1e-3,  10.0},
      {"lookahead_index",        &lookahead_index_,        0.0,   20.0},
      {"feedforward_scale",      &feedforward_scale_,      0.0,    1.0},
      {"max_tracking_error_m",   &max_tracking_error_m_,   1e-3,   1.0},
      {"max_tracking_error_rad", &max_tracking_error_rad_, 1e-3,   3.14},
      {"projection_window_idx",  &projection_window_idx_,  1e-2,  50.0},
      {"acquire_window_idx",     &acquire_window_idx_,     0.0,   50.0},
      {"max_path_speed",         &max_path_speed_,         1e-3,   3.0},
      {"max_path_rate",          &max_path_rate_,          1e-3,  10.0},
      {"z_alignment_threshold",  &z_alignment_threshold_,  -0.10,   0.30},
    };

    for (const auto& p : params) {
      if (p.get_name() == "enable_coordinate_constraints") {
        enable_coordinate_constraints_ = p.as_bool();
        RCLCPP_WARN(this->get_logger(), "Coordinate constraints -> %s",
                    enable_coordinate_constraints_ ? "ENABLED" : "DISABLED");
        continue;
      }

      for (const auto& [name, dest, lo, hi] : numeric) {
        if (p.get_name() != name) {
          continue;
        }
        const double v = p.as_double();
        if (!(v >= lo && v <= hi)) {
          result.successful = false;
          result.reason = name + " must be in [" + std::to_string(lo) + ", " +
                          std::to_string(hi) + "], got " + std::to_string(v);
          RCLCPP_ERROR(this->get_logger(), "Rejected parameter: %s", result.reason.c_str());
          return result;
        }
        *dest = v;
        RCLCPP_WARN(this->get_logger(), "%s -> %.4f", name.c_str(), v);
        break;
      }
    }
    return result;
  });

  // Initialize TF2
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Create subscribers
  trajectory_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
    trajectory_topic_,
    10,
    std::bind(&RobotControllerNode::trajectoryCallback, this, std::placeholders::_1)
  );

  il_move_to_pose_trajectory_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
    il_move_to_pose_trajectory_topic_,
    10,
    std::bind(&RobotControllerNode::ilMoveToPoseTrajectoryCallback, this, std::placeholders::_1)
  );

  mode_flag_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    mode_flag_topic_,
    10,
    std::bind(&RobotControllerNode::modeFlagCallback, this, std::placeholders::_1)
  );

  spacenav_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
    spacenav_topic_,
    10,
    std::bind(&RobotControllerNode::spacenavCallback, this, std::placeholders::_1)
  );

  // only create the pose subscriber if the flag is set
  if (use_topic_position_) {
    tcp_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      tcp_pose_topic_,
      10,
      std::bind(&RobotControllerNode::tcpPoseCallback, this, std::placeholders::_1)
    );
  }

  // Create publisher
  servo_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    servo_topic_,
    10
  );

  // Initialize state
  spacenav_twist_ = createZeroTwist();
  last_trajectory_time_ = this->now();
  last_il_move_to_pose_trajectory_time_ = this->now();
  last_spacenav_time_ = this->now();

  // Create control loop timer
  auto timer_period = std::chrono::duration<double>(1.0 / control_frequency_);
  control_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
    std::bind(&RobotControllerNode::controlLoop, this)
  );

  RCLCPP_INFO(this->get_logger(), "Robot Controller Node initialized successfully!");
  RCLCPP_INFO(this->get_logger(), "Control frequency: %.1f Hz", control_frequency_);
  RCLCPP_INFO(this->get_logger(), "Base frame: %s", base_frame_.c_str());
  RCLCPP_INFO(this->get_logger(), "End-effector frame: %s", ee_frame_.c_str());
  RCLCPP_INFO(this->get_logger(), "Max linear twist: %.2f units", max_linear_twist_from_spacemouse_);
  RCLCPP_INFO(this->get_logger(), "Max angular twist: %.2f units", max_angular_twist_from_spacemouse_);
  // Log RESOLVED values, not the defaults: the failure mode of a parameter set
  // this size is a mistyped name silently leaving the default in place, and this
  // banner is the only thing that catches it.
  RCLCPP_INFO(this->get_logger(),
    "Spline tracking | dt=%.3f s/idx | lead=%.2f idx | ff_scale=%.2f | "
    "kp_lin=%.2f | kp_ang=%.2f",
    trajectory_dt_, lookahead_index_, feedforward_scale_, kp_linear_, kp_angular_);
  RCLCPP_INFO(this->get_logger(),
    "               | max_err=%.3f m / %.3f rad | max_ff=%.2f m/s / %.2f rad/s "
    "| proj_window=%.2f | acquire=%.2f idx",
    max_tracking_error_m_, max_tracking_error_rad_,
    max_path_speed_, max_path_rate_,
    projection_window_idx_, acquire_window_idx_);
  RCLCPP_WARN(this->get_logger(),
    "trajectory_dt is a CONTRACT value: it must equal the producer's seconds per "
    "waypoint (100 ms for both current producers). A wrong value rescales every "
    "commanded velocity with no error anywhere.");
  RCLCPP_INFO(this->get_logger(), "Diffusion Policy trajectory topic: %s", trajectory_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "IL Controller Move to Pose trajectory topic: %s", il_move_to_pose_trajectory_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "Mode flag topic: %s (true=diffusion, false=IL)", mode_flag_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "Waiting for trajectory and SpaceNav inputs...");
  RCLCPP_INFO(this->get_logger(), "Pose source: %s", use_topic_position_ ? tcp_pose_topic_.c_str() : "TF2 lookupTransform");
  RCLCPP_INFO(this->get_logger(), "Coordinate constraints: %s", enable_coordinate_constraints_ ? "ENABLED" : "DISABLED");
  RCLCPP_INFO(this->get_logger(), "Upright alignment below TCP z = %.4f m (z floor %.4f m)",
    z_alignment_threshold_, z_height_threshold_);
}

// Callback Functions

void RobotControllerNode::trajectoryCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg)
{
  if (msg->poses.empty()) {
    RCLCPP_WARN(this->get_logger(), "Received empty trajectory, ignoring");
    return;
  }

  // The callback only stores; the spline is rebuilt in controlLoop(). That keeps
  // the tangent work off the subscriber path and makes "new chunk" a single
  // event synchronised with the control step, so the spline can never be
  // swapped out from under an evaluation.
  current_trajectory_ = *msg;
  trajectory_received_ = true;
  last_trajectory_time_ = this->now();
  dp_tracker_.dirty = true;
}

void RobotControllerNode::ilMoveToPoseTrajectoryCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg)
{
  if (msg->poses.empty()) {
    RCLCPP_WARN(this->get_logger(), "Received empty Move to Pose trajectory, ignoring");
    return;
  }

  il_move_to_pose_trajectory_ = *msg;
  il_move_to_pose_trajectory_received_ = true;
  last_il_move_to_pose_trajectory_time_ = this->now();
  il_tracker_.dirty = true;
}

void RobotControllerNode::modeFlagCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (use_diffusion_policy_ != msg->data) {
    RCLCPP_INFO(this->get_logger(), "Switching trajectory source to: %s",
                msg->data ? "Diffusion Policy" : "IL Controller");
    // The arm has been moving under the other source, so the incoming tracker's
    // phase means nothing. Re-acquire from scratch.
    markTrackersOffPath();
  }
  use_diffusion_policy_ = msg->data;
}

void RobotControllerNode::spacenavCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  spacenav_twist_ = *msg;
  last_spacenav_time_ = this->now();
}

void RobotControllerNode::tcpPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(tcp_pose_mutex_);
  latest_tcp_pose_ = msg;
}

// Utility Functions

geometry_msgs::msg::TwistStamped RobotControllerNode::scaleSpaceNavTwist(
  const geometry_msgs::msg::TwistStamped& twist)
{
  geometry_msgs::msg::TwistStamped scaled_twist = twist;

  // Clamp factors to [0, 1] for safety
  double translation_factor = std::clamp(spacenav_translation_scaling_factor_, 0.0, 1.0);
  double rotation_factor    = std::clamp(spacenav_rotation_scaling_factor_, 0.0, 5.0);

  // Scale translational part
  scaled_twist.twist.linear.x *= translation_factor;
  scaled_twist.twist.linear.y *= translation_factor;
  scaled_twist.twist.linear.z *= translation_factor;

  // Scale rotational part
  scaled_twist.twist.angular.x *= rotation_factor;
  scaled_twist.twist.angular.y *= rotation_factor;
  scaled_twist.twist.angular.z *= rotation_factor;

  return scaled_twist;
}

geometry_msgs::msg::TwistStamped RobotControllerNode::createZeroTwist()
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

geometry_msgs::msg::Pose RobotControllerNode::makeIdentityPose()
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = 0.0;
  pose.position.y = 0.0;
  pose.position.z = 0.0;
  pose.orientation.w = 1.0;
  pose.orientation.x = 0.0;
  pose.orientation.y = 0.0;
  pose.orientation.z = 0.0;
  return pose;
}

double RobotControllerNode::calculateDistance(
  const geometry_msgs::msg::Pose& pose1,
  const geometry_msgs::msg::Pose& pose2)
{
  double dx = pose2.position.x - pose1.position.x;
  double dy = pose2.position.y - pose1.position.y;
  double dz = pose2.position.z - pose1.position.z;
  
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// State Functions

bool RobotControllerNode::isSpaceNavActive()
{
  // Check timeout
  auto dt = (this->now() - last_spacenav_time_).seconds();
  if (dt > spacenav_timeout_) {
    return false;
  }

  // Check if any component exceeds threshold
  bool active = (
    std::abs(spacenav_twist_.twist.linear.x) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.linear.y) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.linear.z) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.angular.x) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.angular.y) > spacenav_active_threshold_ ||
    std::abs(spacenav_twist_.twist.angular.z) > spacenav_active_threshold_
  );

  return active;
}

bool RobotControllerNode::isTrajectoryStale()
{
  if (!trajectory_received_) {
    return true;
  }

  auto dt = (this->now() - last_trajectory_time_).seconds();
  return dt > trajectory_timeout_;
}

bool RobotControllerNode::isILMoveToPoseTrajectoryStale()
{
  if (!il_move_to_pose_trajectory_received_) {
    return true;
  }

  auto dt = (this->now() - last_il_move_to_pose_trajectory_time_).seconds();
  return dt > trajectory_timeout_;
}

geometry_msgs::msg::Pose RobotControllerNode::getCurrentPose(bool& valid)
{
  return use_topic_position_ ? getCurrentPoseFromTopic(valid) : getCurrentPoseFromTF(valid);
}

geometry_msgs::msg::Pose RobotControllerNode::getCurrentPoseFromTopic(bool& valid)
{
  // Default: signal failure. Callers must NOT use the returned pose when
  // valid == false (it is an identity placeholder and must never be fed to
  // the P-controller, which would otherwise command a full-speed twist
  // toward the trajectory target from a phantom origin).
  valid = false;

  geometry_msgs::msg::PoseStamped::SharedPtr msg;
  {
    std::lock_guard<std::mutex> lk(tcp_pose_mutex_);
    msg = latest_tcp_pose_;
  }

  if (!msg) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "No TCP pose received yet from topic %s - holding zero twist",
      tcp_pose_topic_.c_str()
    );
    return makeIdentityPose();
  }

  const double age = (this->now() - rclcpp::Time(msg->header.stamp)).seconds();

  if (age > max_pose_age_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "TCP pose from topic %s is stale (%.3f s > %.3f s) - holding zero twist",
      tcp_pose_topic_.c_str(),
      age,
      max_pose_age_
    );
    return makeIdentityPose();
  }

  valid = true;
  return msg->pose;
}

geometry_msgs::msg::Pose RobotControllerNode::getCurrentPoseFromTF(bool& valid)
{
  // Default: signal failure. Callers must NOT use the returned pose when
  // valid == false.
  valid = false;

  geometry_msgs::msg::Pose current_pose = makeIdentityPose();

  try {
    // Look up the transform from base to end-effector at the latest available time
    geometry_msgs::msg::TransformStamped transform_stamped =
      tf_buffer_->lookupTransform(
        base_frame_,
        ee_frame_,
        tf2::TimePointZero
      );

    // Convert transform to pose
    current_pose.position.x = transform_stamped.transform.translation.x;
    current_pose.position.y = transform_stamped.transform.translation.y;
    current_pose.position.z = transform_stamped.transform.translation.z;
    current_pose.orientation = transform_stamped.transform.rotation;

    valid = true;

  } catch (const tf2::TransformException& ex) {
    RCLCPP_WARN_THROTTLE( // Log warning if TF lookup fails
      this->get_logger(),
      *this->get_clock(),
      1000,
      "Could not get transform from %s to %s: %s - holding zero twist",
      base_frame_.c_str(),
      ee_frame_.c_str(),
      ex.what()
    );
  }

  return current_pose;
}

// Control Functions

void RobotControllerNode::markTrackersOffPath()
{
  // Forward-only monotone phase can never recover on its own from an arm that
  // moved BACKWARD along the path - which is exactly what a SpaceMouse nudge
  // does. Any exit from the trajectory branch therefore forces a full
  // re-acquire, and re-gates the feedforward until we are back on the path.
  dp_tracker_.resync = true;
  dp_tracker_.ff_gated = true;
  il_tracker_.resync = true;
  il_tracker_.ff_gated = true;
}

geometry_msgs::msg::TwistStamped RobotControllerNode::calculateTrajectoryTwist(
    const geometry_msgs::msg::Pose& current_pose,
    const geometry_msgs::msg::PoseArray& trajectory,
    TrajectoryTracker& tracker)
{
  if (trajectory.poses.empty()) {
    return createZeroTwist();
  }

  // --- Rebuild the spline if a new chunk arrived ---------------------------
  bool rebuilt = false;
  if (tracker.dirty) {
    tracker.dirty = false;
    rebuilt = tracker.spline.rebuild(trajectory);
    if (!rebuilt) {
      // Non-finite pose somewhere in the array. policy_client gates its own
      // output on this; inferenz.py does not. One NaN control point poisons
      // every tangent within two indices and would reach the arm.
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Trajectory contains a non-finite pose - rejected, holding zero twist"
      );
      return createZeroTwist();
    }
  }

  if (tracker.spline.empty()) {
    return createZeroTwist();
  }

  const tf2::Vector3 p_cur(
    current_pose.position.x, current_pose.position.y, current_pose.position.z);
  const double s_max = tracker.spline.maxIndex();

  // --- Phase: where are we on the curve? -----------------------------------
  // Steady state is a narrow forward window, so the phase is monotone by
  // construction. Two events widen it:
  //   - a fresh chunk: bounded forward acquire over [0, acquire_window_idx_].
  //     Seeding s = 0 would command the arm back toward a pose it left 3-5
  //     waypoints ago (the chunk is anchored at its own observation, which is
  //     300-500 ms stale on arrival) - a backward lurch at chunk rate. An
  //     unbounded search would let a doubling-back path jump the phase forward,
  //     which the feedback term turns straight into a lunge.
  //   - a resync after an override: full [0, s_max], feedforward gated off.
  double lo = tracker.s;
  double hi = std::min(tracker.s + projection_window_idx_, s_max);
  if (tracker.resync) {
    lo = 0.0;
    hi = s_max;
  } else if (rebuilt) {
    lo = 0.0;
    hi = std::min(acquire_window_idx_, s_max);
  }

  const ProjectionResult proj = projectOntoSpline(tracker.spline, p_cur, lo, hi);
  tracker.s = proj.s;
  tracker.resync = false;

  // Recovery from an arbitrary pose must be feedback-only: hold the feedforward
  // off until the arm is actually back on the path.
  if (tracker.ff_gated && proj.distance <= max_tracking_error_m_) {
    tracker.ff_gated = false;
  }

  // --- Feedforward: the policy's own intended velocity ----------------------
  // Taper it out over the final `lead` of the path. Clamping s_ref alone would
  // leave the feedforward at the last segment's full path speed with zero
  // feedback to oppose it, so a stalled chunk stream means the arm drives past
  // the end of the trajectory until trajectory_timeout_ fires 0.5 s later.
  const double lead = std::max(lookahead_index_, 1.0);
  double w_end = std::clamp((s_max - tracker.s) / lead, 0.0, 1.0);
  w_end = w_end * w_end * (3.0 - 2.0 * w_end);  // smoothstep

  const double ff = tracker.ff_gated ? 0.0 : feedforward_scale_ * w_end;
  const double per_second = ff / trajectory_dt_;

  // The lookahead applies to the FEEDFORWARD only. We command a velocity, so
  // latency compensation belongs on the velocity term: evaluating the
  // derivative slightly ahead anticipates a turn, which is what the lead is
  // for.
  //
  // It must NOT be applied to the feedback reference. Aiming the POSITION
  // reference ahead is pure-pursuit thinking - correct when position error is
  // the only drive, wrong here. Under projection-driven phase it leaves a
  // permanent offset of lead*dt*v ahead of the arm, which the P term converts
  // into a systematic overspeed of exactly kp*lead*dt (measured: +20% at
  // kp=2, lead=1.0, dt=0.1; +40% at kp=4). A wall clock would absorb that -
  // running fast would consume the trajectory and the reference would wait -
  // but the projection phase follows the arm, so the offset never closes.
  const double s_ff = std::min(tracker.s + lookahead_index_, s_max);
  // Cap the feedforward magnitude. A single outlier waypoint produces a
  // legitimately large analytic derivative, and nothing else bounds it short of
  // the teleop clamp three orders of magnitude away. policy_client clamps
  // per-step displacement upstream (_clamp_path); inferenz.py does not. Measured
  // on the bench: one waypoint thrown 0.5 m off a 0.05 m/s path drove the
  // command to 0.144 m/s. These sit at the dataset's q99, so they bound an
  // outlier without clipping real motion - if one fires in normal operation it
  // is a fault signal, not a speed limit doing its job.
  const tf2::Vector3 v_ff_raw = tracker.spline.velocityAt(s_ff) * per_second;
  const tf2::Vector3 w_ff_raw = tracker.spline.angularVelocityAt(s_ff) * per_second;
  const tf2::Vector3 v_ff = clampNorm(v_ff_raw, max_path_speed_);
  const tf2::Vector3 w_ff = clampNorm(w_ff_raw, max_path_rate_);

  // Say so when it engages. These sit at the dataset's q99, so a clamp here
  // means the incoming chunk asked for motion faster than any demonstration -
  // that is a fault signal about the producer, not a limit doing routine work.
  if (v_ff_raw.length() > max_path_speed_ || w_ff_raw.length() > max_path_rate_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Feedforward clamped: %.3f m/s -> %.3f, %.3f rad/s -> %.3f. The trajectory "
      "asks for motion beyond anything demonstrated - check the producer.",
      v_ff_raw.length(), v_ff.length(), w_ff_raw.length(), w_ff.length()
    );
  }

  // --- Feedback: close the residual, with the ERROR capped -----------------
  // Referenced at the projection point, so the error vector is perpendicular to
  // the path: the feedback corrects cross-track deviation only and contributes
  // no along-track speed. All forward motion comes from the feedforward.
  //
  // Capping the error (not the output) bounds the feedback contribution at
  // kp * max_tracking_error by construction, independent of any downstream
  // clamp. That is the anti-lunge guarantee.
  const tf2::Vector3 p_ref = tracker.spline.positionAt(tracker.s);
  const tf2::Quaternion q_ref = tracker.spline.orientationAt(tracker.s);

  tf2::Quaternion q_cur;
  tf2::fromMsg(current_pose.orientation, q_cur);

  const tf2::Vector3 e_p = clampNorm(p_ref - p_cur, max_tracking_error_m_);
  const tf2::Vector3 e_r =
    clampNorm(quaternionToAxisAngle(q_ref * q_cur.inverse()), max_tracking_error_rad_);

  const tf2::Vector3 v_fb = e_p * kp_linear_;
  const tf2::Vector3 w_fb = e_r * kp_angular_;

  geometry_msgs::msg::TwistStamped twist;
  twist.twist.linear.x = v_ff.x() + v_fb.x();
  twist.twist.linear.y = v_ff.y() + v_fb.y();
  twist.twist.linear.z = v_ff.z() + v_fb.z();
  twist.twist.angular.x = w_ff.x() + w_fb.x();
  twist.twist.angular.y = w_ff.y() + w_fb.y();
  twist.twist.angular.z = w_ff.z() + w_fb.z();

  // The ff/fb split is the primary tuning diagnostic: once feedforward is on,
  // the feedback term should shrink markedly. If it does not, either the
  // projection or trajectory_dt is wrong.
  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 1000,
    "s %.2f/%.0f | err %.4f m | ff %.3f m/s %.3f rad/s | fb %.3f m/s %.3f rad/s "
    "| taper %.2f%s%s",
    tracker.s, s_max, proj.distance,
    v_ff.length(), w_ff.length(), v_fb.length(), w_fb.length(), w_end,
    tracker.ff_gated ? " | FF GATED" : "",
    proj.ill_conditioned ? " | path stationary" : ""
  );

  return twist;
}

geometry_msgs::msg::TwistStamped RobotControllerNode::calculateAlignmentCorrection(
  const geometry_msgs::msg::Pose& current_pose)
{
  tf2::Quaternion q_current;
  tf2::fromMsg(current_pose.orientation, q_current);

  // Current tool Z axis expressed in world frame
  tf2::Matrix3x3 rot(q_current.normalized());
  tf2::Vector3 tool_z = rot.getColumn(2);

  const tf2::Vector3 target_z(0.0, 0.0, 1.0);

  // Rotation axis ⊥ to both vectors; magnitude = sin(angle between them)
  tf2::Vector3 cross = tool_z.cross(target_z);
  double sin_angle = cross.length();
  double angle = std::atan2(sin_angle, tool_z.dot(target_z));

  geometry_msgs::msg::TwistStamped correction = createZeroTwist();
  if (sin_angle > 1e-2) {
    tf2::Vector3 axis = cross / sin_angle;
    correction.twist.angular.x = kp_alignment_ * angle * axis.x();
    correction.twist.angular.y = kp_alignment_ * angle * axis.y();
    correction.twist.angular.z = kp_alignment_ * angle * axis.z();
  }
  return correction;
}

geometry_msgs::msg::TwistStamped RobotControllerNode::applyAxisConstraints(
  const geometry_msgs::msg::TwistStamped& twist,
  const geometry_msgs::msg::Pose& current_pose)
{
  // Apply Z-axis constraints to prevent the end-effector from going below z_height_threshold_. 
  // z_braking_distance_ describes the distance above the threshold where we start to slow down the downward motion.
  geometry_msgs::msg::TwistStamped limited_twist = twist;

  // Upward or horizontal motion is always allowed.
  if (limited_twist.twist.linear.z >= 0.0) {
    return limited_twist;
  }

  const double distance_to_limit =
    current_pose.position.z - z_height_threshold_;

  // At or below the configured floor: block further downward motion.
  if (distance_to_limit <= 0.0) {
    limited_twist.twist.linear.z = 0.0;
    return limited_twist;
  }

  // More than 1 cm above the floor: leave the command unchanged.
  if (distance_to_limit >= z_braking_distance_) {
    return limited_twist;
  }

  // Smoothly scale downward velocity from 1.0 at 1 cm to 0.0 at the floor.
  const double t = distance_to_limit / z_braking_distance_;
  const double slowdown_scale = t * t * (3.0 - 2.0 * t);  // smoothstep

  RCLCPP_WARN_THROTTLE(
    this->get_logger(),
    *this->get_clock(),
    500,
    "Z-braking: z=%.4f | distance_to_limit=%.4f | vz %.4f -> %.4f",
    current_pose.position.z,
    distance_to_limit,
    limited_twist.twist.linear.z,
    limited_twist.twist.linear.z * slowdown_scale
  );

  limited_twist.twist.linear.z *= slowdown_scale;

  return limited_twist;
}

geometry_msgs::msg::TwistStamped RobotControllerNode::applyAxisAlignment(
  const geometry_msgs::msg::TwistStamped& twist,
  const geometry_msgs::msg::Pose& current_pose)
{
  // Apply alignment correction to the twist command if the end-effector is below the z_alignment_threshold_.
  geometry_msgs::msg::TwistStamped limited_twist = twist;

  if (current_pose.position.z < z_alignment_threshold_) {
    auto alignment = calculateAlignmentCorrection(current_pose);
    limited_twist.twist.angular.x = -alignment.twist.angular.x;
    limited_twist.twist.angular.y = -alignment.twist.angular.y;
    // limited_twist.twist.angular.z += alignment.twist.angular.z; // not needed, as this is the rotation around the z-axis, which is not constrained
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Alignment active (z=%.3f < %.3f) | ang correction: [%.3f, %.3f, %.3f]",
      current_pose.position.z, z_alignment_threshold_,
      alignment.twist.angular.x, alignment.twist.angular.y, alignment.twist.angular.z
    );
  }

  return limited_twist;
}

geometry_msgs::msg::TwistStamped RobotControllerNode::applySafetyLimits(
  const geometry_msgs::msg::TwistStamped& twist)
{
  geometry_msgs::msg::TwistStamped limited_twist = twist;

  // Clamp linear velocities
  limited_twist.twist.linear.x = std::clamp(
    twist.twist.linear.x,
    -max_linear_twist_from_spacemouse_,
    max_linear_twist_from_spacemouse_
  );
  limited_twist.twist.linear.y = std::clamp(
    twist.twist.linear.y,
    -max_linear_twist_from_spacemouse_,
    max_linear_twist_from_spacemouse_
  );
  limited_twist.twist.linear.z = std::clamp(
    twist.twist.linear.z,
    -max_linear_twist_from_spacemouse_,
    max_linear_twist_from_spacemouse_
  );

  // Clamp angular velocities
  limited_twist.twist.angular.x = std::clamp(
    twist.twist.angular.x,
    -max_angular_twist_from_spacemouse_,
    max_angular_twist_from_spacemouse_  );
  limited_twist.twist.angular.y = std::clamp(
    twist.twist.angular.y,
    -max_angular_twist_from_spacemouse_,
    max_angular_twist_from_spacemouse_  );
  limited_twist.twist.angular.z = std::clamp(
    twist.twist.angular.z,
    -max_angular_twist_from_spacemouse_,
    max_angular_twist_from_spacemouse_  );

  // Log if any component was clamped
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

void RobotControllerNode::publishTwist(const geometry_msgs::msg::TwistStamped& twist)
{
  geometry_msgs::msg::TwistStamped stamped_twist = twist;
  stamped_twist.header.stamp = this->now();
  stamped_twist.header.frame_id = base_frame_;

  servo_twist_pub_->publish(stamped_twist);
}

// Main Control Loop

void RobotControllerNode::controlLoop()
{
  // Get current end-effector pose. If the pose source is unavailable/stale,
  // `pose_valid` is false and we MUST NOT feed the placeholder pose into the
  // P-controller - doing so would command a full-speed twist toward the
  // trajectory target from a phantom origin.
  bool pose_valid = false;
  geometry_msgs::msg::Pose current_pose = getCurrentPose(pose_valid);

  // Determine control mode and generate twist command
  geometry_msgs::msg::TwistStamped cmd_twist;
  std::string mode = "IDLE";

  if (!pose_valid) {
    // Safety failsafe: hold zero twist until a fresh pose is available again.
    // Nothing below may call into the spline or the projection on this path -
    // current_pose is an identity placeholder, and feeding it to the projection
    // would pick an essentially arbitrary phase which the monotone invariant
    // would then lock in. A bad pose here becomes persistent state, not just one
    // bad twist.
    mode = "POSE LOST";
    cmd_twist = createZeroTwist();
    markTrackersOffPath();
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "Current EE pose unavailable/stale - publishing zero twist (failsafe)"
    );
  }
  else if (isSpaceNavActive()) {
    // The human is authoritative: do not project, do not advance the phase, do
    // not rebuild.
    mode = "MANUAL";
    cmd_twist = scaleSpaceNavTwist(spacenav_twist_);
    markTrackersOffPath();
  }
  else {
    // Select trajectory based on flag
    bool dp_available = trajectory_received_ && !isTrajectoryStale();
    bool ilmove_to_pose_available = il_move_to_pose_trajectory_received_ && !isILMoveToPoseTrajectoryStale();

    if (use_diffusion_policy_) {
      // Flag says use diffusion policy
      if (dp_available) {
        mode = "DP Executing";
        cmd_twist = calculateTrajectoryTwist(current_pose, current_trajectory_, dp_tracker_);
      } else  {
        mode = "IDLE";
        cmd_twist = createZeroTwist();
        markTrackersOffPath();
      }
    } else {
      // Flag says use IL controller
      if (ilmove_to_pose_available) {
        mode = "MoveToPose";
        cmd_twist = calculateTrajectoryTwist(current_pose, il_move_to_pose_trajectory_, il_tracker_);
      } else {
        mode = "IDLE";
        cmd_twist = createZeroTwist();
        markTrackersOffPath();
      }
    }
  }

  // Apply constraints
  if (enable_coordinate_constraints_ && pose_valid) {
    cmd_twist = applyAxisAlignment(cmd_twist, current_pose);
    cmd_twist = applyAxisConstraints(cmd_twist, current_pose);
  }
  
  cmd_twist = applySafetyLimits(cmd_twist);

  // Publish command to servo
  publishTwist(cmd_twist);

  // Log status
  RCLCPP_INFO_THROTTLE(
    this->get_logger(),
    *this->get_clock(),
    2000,  // Every 2 seconds
    "Mode: %s | Current position and Orientation : [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f] | Cmd. twist to servo node: [%.3f, %.3f, %.3f]",
    mode.c_str(),
    current_pose.position.x,
    current_pose.position.y,
    current_pose.position.z,
    current_pose.orientation.x,
    current_pose.orientation.y,
    current_pose.orientation.z,
    current_pose.orientation.w,
    cmd_twist.twist.linear.x,
    cmd_twist.twist.linear.y,
    cmd_twist.twist.linear.z
  );
}

}  // namespace robot_controller
