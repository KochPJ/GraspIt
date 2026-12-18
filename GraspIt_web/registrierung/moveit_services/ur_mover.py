#!/usr/bin/env python3
"""
ur_mover.py

Thin client for the `move_group` node running in the move_group container.
Does NOT create its own MoveIt planning stack - no moveit_py, no
MoveItConfigsBuilder, no scipy, no numpy, no tf_transformations.

Provides two services:
    /move_joints    (ur_move_interfaces/srv/MoveJoints)
    /move_to_pose   (ur_move_interfaces/srv/MoveToPose)
    /get_tcp_pose   (std_srvs/srv/Trigger)  - reports the current TCP pose in
                                              pendant units, for verification
    /set_freedrive  (std_srvs/srv/SetBool)  - hand-guiding on/off, see FREEDRIVE


FRAMES AND TCP
--------------
Poses handed to /move_to_pose are interpreted as:

    * expressed in the `pose_frame` parameter (default "base").
      "base" is the teach pendant's Base frame, so pendant numbers can be used
      verbatim. ur_description publishes base_link->base as a 180 deg rotation
      about Z, and _resolve_goal() applies it via TF - no hand-rolled sign
      flipping anywhere.

      DO NOT set pose_frame:=base_link and then feed it pendant numbers. When
      pose_frame == base_frame the TF step is skipped entirely, so pendant
      coordinates get taken at face value and every goal comes out with X and Y
      mirrored and the tool rotated 180 deg about Z. The node warns loudly at
      startup if it comes up in that configuration.

    * describing the TCP, not the flange. `tcp_xyz` / `tcp_rotvec` hold the
      flange(ee_link) -> TCP transform, i.e. the pendant's
      Installation -> General -> TCP entry. The node converts the requested TCP
      pose into an ee_link goal before handing it to MoveIt, because
      PositionConstraint.link_name must name a link that exists in the URDF.

Orientation input is roll/pitch/yaw in radians, extrinsic XYZ - the exact
convention `ros2 run tf2_ros tf2_echo` prints. The pendant shows a rotation
VECTOR instead, so convert on the client side (main.py's ur_pendant_to_ros
does this, or use the helpers here).

The most reliable way to record a new waypoint is to jog there, call
/get_tcp_pose, and paste the mm + rotvec numbers it prints straight into the
client. That round-trips through this node's own conventions and takes the
pendant's frame/TCP settings out of the loop.


PLANNERS
--------
PTP and LIN come from the Pilz pipeline and resolve IK ONCE, seeded from the
current robot state. That makes them deterministic.

OMPL (RRTConnect) samples IK solutions at random. A pose goal only constrains
where the TCP ends up, not which of the up-to-eight arm configurations gets
there, so OMPL will happily plan a full arm reconfiguration to satisfy a 2 mm
Cartesian request - and pick a different one on each run. Prefer PTP/LIN for
pose goals; keep OMPL for cluttered scenes where its collision avoidance earns
its keep.

Pilz requires, under `robot_description_planning`:
    * joint_limits with has_acceleration_limits + max_acceleration  (PTP, LIN)
    * cartesian_limits                                             (LIN only)
Missing cartesian_limits makes LIN fail with error code 0 (UNDEFINED) in a few
hundred ms. Check with:
    ros2 param get /move_group \
        robot_description_planning.cartesian_limits.max_trans_vel
A value of `nan` means the parameters were declared but never populated.


CONTROLLER ARBITRATION
----------------------
The spacemouse and planned motion cannot run at the same time. Both need the
six joint position interfaces, and ros2_control only lets one controller
claim them.

    moveit_servo (spacemouse)  ->  publishes to the TOPIC interface of
                                   scaled_joint_trajectory_controller
    planned motion (this node) ->  sends action goals to
                                   passthrough_trajectory_controller

Note: scaled_joint_trajectory_controller's ACTION interface is broken in this
driver build - it reports "Goal reached, success!" within milliseconds without
executing anything. Its TOPIC interface works fine, which is why servo is
unaffected. Do not route planned motion through it.

The jog controller is the DEFAULT. This node borrows the arm only for the
duration of a planned move:

    pause servo -> switch to trajectory controller -> execute
                -> switch back to jog controller -> unpause servo

The restore runs in a finally block, so the spacemouse comes back even if
planning or execution fails.

Set auto_switch_controllers:=false to disable all of this (useful when
debugging, or if you manage controllers yourself).


SOFTWARE STOP
-------------
/stop_motion halts the arm MID-MOVE by deactivating the trajectory controller - not by cancelling
the MoveGroup goal. On Humble, move_group's move-action cancel callback only logs "Received request
to cancel goal" and accepts; it never preempts the execution, so a cancelled goal runs to the end.
passthrough_trajectory_controller aborts the trajectory on the robot when it is deactivated
(on_deactivate sets its abort command interface); MoveIt then reports the goal as aborted and the
move returns failed. The jog controller is activated in the same switch and holds the position.
Not a safety function - the pendant e-stop is.


FREEDRIVE
---------
/set_freedrive true puts the arm in hand-guiding mode through the driver's
freedrive_mode_controller (spawned inactive by ur_control.launch.py):

    stop servo -> deactivate jog/trajectory controller, activate freedrive
               -> publish True on ~/enable_freedrive_mode at freedrive_keepalive_hz

The robot hardware refuses freedrive while a joint controller is active, hence
the swap. The controller drops freedrive by itself when the keepalive stops for
its inactive_timeout (1 s), so a crashed ur_mover cannot leave the arm limp.
/set_freedrive false publishes False, swaps back to the jog controller and
STARTS servo again (start, not unpause - servo must pick up the pose the arm was
pushed to, not the one it was left at). Both directions are idempotent; false
also cleans up a freedrive controller left active by an earlier run.

While freedrive is on or switching, /move_joints and /move_to_pose are refused,
and freedrive cannot be switched on while a move is running. The state is
latched on /ur_mover/freedrive (std_msgs/Bool).
"""

import math
import threading
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from geometry_msgs.msg import Pose, Quaternion
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

from controller_manager_msgs.srv import ListControllers, SwitchController

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PositionConstraint,
)

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from ur_move_interfaces.srv import MoveJoints, MoveToPose


# Upper bound for the controller switch that stops the arm. Kept short: a stop that is still
# waiting on controller_manager after this long should say so, not look like it worked.
STOP_SWITCH_TIMEOUT_S = 3.0

JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# mode string -> (pipeline_id, planner_id)
#
# Always name the pipeline explicitly. An empty pipeline_id means "move_group's
# default pipeline", which is the FIRST entry in planning_pipelines.pipeline_names
# - that is pilz here, and pilz does not know RRTConnectkConfigDefault.
#
#   PTP  - Pilz point-to-point. Joint-space, IK seeded from the current state.
#          Deterministic. The sane default for pose goals.
#   LIN  - Pilz straight-line Cartesian. Needs cartesian_limits (see docstring).
#          Rejects degenerate/zero-length paths, so it is not a drop-in for a
#          "go to where I already am" request.
#   OMPL - RRTConnect. Randomised: samples IK, so the arm configuration it picks
#          varies run to run. Use for obstacle avoidance, not for repeatability.
PLANNERS = {
    "PTP": ("pilz_industrial_motion_planner", "PTP"),
    "LIN": ("pilz_industrial_motion_planner", "LIN"),
    "OMPL": ("ompl", "RRTConnectkConfigDefault"),
}
DEFAULT_MODE = "PTP"


# --------------------------------------------------------------------------
# math helpers (stdlib only)
#
# Quaternions are (x, y, z, w). A "transform" is the tuple (rotation 3x3,
# translation 3) and maps points from the child frame into the parent frame.
# --------------------------------------------------------------------------

Vec3 = List[float]
Mat3 = List[List[float]]
Transform = Tuple[Mat3, Vec3]


def identity_transform() -> Transform:
    return ([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0, 0.0, 0.0])


def quat_from_euler(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Extrinsic XYZ (roll, pitch, yaw) in radians -> (x, y, z, w).

    Same convention as tf2's Quaternion::setRPY and tf2_echo's "RPY" output,
    i.e. R = Rz(yaw) * Ry(pitch) * Rx(roll).
    """
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quat_multiply(a, b):
    """Hamilton product. Inputs/outputs are (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_normalize(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (x / n, y / n, z / n, w / n)


def mat_from_rotvec(rv: Vec3) -> Mat3:
    """UR-style rotation vector (axis * angle, radians) -> 3x3 (Rodrigues)."""
    rx, ry, rz = float(rv[0]), float(rv[1]), float(rv[2])
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta < 1e-12:
        return identity_transform()[0]
    kx, ky, kz = rx / theta, ry / theta, rz / theta
    c, s, v = math.cos(theta), math.sin(theta), 1.0 - math.cos(theta)
    return [
        [kx * kx * v + c,      kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, ky * ky * v + c,      ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c],
    ]


def mat_from_quat(q) -> Mat3:
    x, y, z, w = quat_normalize(q)
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ]


def quat_from_mat(m: Mat3):
    """Shepperd's method - numerically safe for all rotations."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s,
                (m[1][0] - m[0][1]) / s, 0.25 * s)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        return (0.25 * s, (m[0][1] + m[1][0]) / s,
                (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        return ((m[0][1] + m[1][0]) / s, 0.25 * s,
                (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
    return ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s,
            0.25 * s, (m[1][0] - m[0][1]) / s)


def rotvec_from_mat(m: Mat3) -> Vec3:
    """3x3 -> UR-style rotation vector, via the quaternion (no trace clamping)."""
    x, y, z, w = quat_normalize(quat_from_mat(m))
    if w < 0.0:                       # shortest rotation
        x, y, z, w = -x, -y, -z, -w
    s = math.sqrt(x * x + y * y + z * z)
    if s < 1e-12:
        return [0.0, 0.0, 0.0]
    theta = 2.0 * math.atan2(s, w)
    return [x / s * theta, y / s * theta, z / s * theta]


def rpy_from_mat(m: Mat3) -> Vec3:
    """3x3 -> extrinsic XYZ roll/pitch/yaw (inverse of quat_from_euler)."""
    sy = math.sqrt(m[0][0] * m[0][0] + m[1][0] * m[1][0])
    if sy > 1e-9:
        return [math.atan2(m[2][1], m[2][2]),
                math.atan2(-m[2][0], sy),
                math.atan2(m[1][0], m[0][0])]
    return [math.atan2(-m[1][2], m[1][1]), math.atan2(-m[2][0], sy), 0.0]


def rotvec_to_rpy(rv: Vec3) -> Vec3:
    return rpy_from_mat(mat_from_rotvec(rv))


def tf_mul(a: Transform, b: Transform) -> Transform:
    (ra, pa), (rb, pb) = a, b
    r = [[sum(ra[i][k] * rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    p = [pa[i] + sum(ra[i][k] * pb[k] for k in range(3)) for i in range(3)]
    return (r, p)


def tf_inv(a: Transform) -> Transform:
    r, p = a
    rt = [[r[j][i] for j in range(3)] for i in range(3)]
    return (rt, [-sum(rt[i][k] * p[k] for k in range(3)) for i in range(3)])


def pose_to_tf(pose: Pose) -> Transform:
    q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
    return (mat_from_quat(q), [pose.position.x, pose.position.y, pose.position.z])


def tf_to_pose(t: Transform) -> Pose:
    r, p = t
    qx, qy, qz, qw = quat_normalize(quat_from_mat(r))
    pose = Pose()
    pose.position.x = float(p[0])
    pose.position.y = float(p[1])
    pose.position.z = float(p[2])
    pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
    return pose


# --------------------------------------------------------------------------


class URMover(Node):
    def __init__(self):
        super().__init__("ur_mover")

        self.declare_parameter("group_name", "ur_manipulator")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ee_link", "tool0")
        self.declare_parameter("velocity_scaling", 0.1)
        self.declare_parameter("acceleration_scaling", 0.1)
        self.declare_parameter("planning_time", 10.0)
        self.declare_parameter("planning_attempts", 10)
        self.declare_parameter("goal_timeout", 120.0)

        # --- pose interpretation ---------------------------------------------
        # pose_frame : frame the incoming x/y/z/rpy are expressed in. Defaults to
        #              "base", the teach pendant's Base frame, so pendant numbers
        #              work as-is. Setting this to base_frame (base_link) makes
        #              _resolve_goal() skip the TF step - only correct if the
        #              caller is genuinely sending base_link coordinates.
        # tcp_*      : ee_link -> TCP, i.e. the pendant's Installation TCP entry.
        #              tcp_rotvec is a UR rotation vector in RADIANS (divide the
        #              pendant's degrees by 57.29578 if it shows degrees).
        self.declare_parameter("pose_frame", "base")
        self.declare_parameter("tcp_xyz", [0.0, 0.0, 0.0])
        self.declare_parameter("tcp_rotvec", [0.0, 0.0, 0.0])
        self.declare_parameter("goal_position_tolerance", 0.001)
        self.declare_parameter("goal_orientation_tolerance", 0.01)

        # controller arbitration
        self.declare_parameter("auto_switch_controllers", True)
        self.declare_parameter("pause_servo", True)
        # Services used to take servo out of the loop around a planned move, and to bring it
        # back. On Humble, unpause_servo resumes with servo's smoothing filter still holding
        # the pre-move joint positions, so its first commands drive the arm back to where it
        # was before the move. start_servo re-initialises from the current joint state; use
        # stop_servo/start_servo where that snap-back shows up.
        self.declare_parameter("servo_pause_service", "/servo_node/pause_servo")
        self.declare_parameter("servo_resume_service", "/servo_node/unpause_servo")
        self.declare_parameter("jog_controller", "scaled_joint_trajectory_controller")
        self.declare_parameter("trajectory_controller", "passthrough_trajectory_controller")
        self.declare_parameter("switch_timeout", 10.0)
        # freedrive (see FREEDRIVE above)
        self.declare_parameter("freedrive_controller", "freedrive_mode_controller")
        self.declare_parameter("freedrive_keepalive_hz", 10.0)

        self.group_name = self.get_parameter("group_name").value
        self.base_frame = self.get_parameter("base_frame").value
        self.ee_link = self.get_parameter("ee_link").value
        self.pose_frame = self.get_parameter("pose_frame").value
        self.jog_controller = self.get_parameter("jog_controller").value
        self.traj_controller = self.get_parameter("trajectory_controller").value
        self.freedrive_controller = self.get_parameter("freedrive_controller").value

        self.cb_group = ReentrantCallbackGroup()

        # --- software stop -----------------------------------------------------
        # /stop_motion cancels the goal in flight and LATCHES: every further goal is refused until
        # /resume_motion. Latching is the point - a stop can land while a /move_to_pose request is
        # still in transit or the controller switch is still running, and a flag scoped to one
        # goal would miss it and let that move execute. NOT a safety function; the pendant e-stop
        # is.
        self._halt_lock = threading.Lock()
        self._halted = False
        self._goal_handle = None
        # Transient-local, so a subscriber that starts later (data_acquisition's api_server after
        # a restart) still learns the robot is halted.
        self._halted_pub = self.create_publisher(
            Bool, "/ur_mover/halted",
            QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self._publish_halted()

        # --- freedrive (see FREEDRIVE above) -------------------------------------
        # "off" | "switching" | "on". Anything but "off" refuses moves; only "on" sends the
        # keepalive. _active_moves counts moves past their freedrive check, so freedrive cannot
        # be switched on underneath one.
        self._freedrive_lock = threading.Lock()
        self._freedrive_state = "off"
        self._active_moves = 0
        self._freedrive_pub = self.create_publisher(
            Bool, f"/{self.freedrive_controller}/enable_freedrive_mode", 10)
        # Transient-local like /ur_mover/halted, so the GUI learns the state after a restart.
        self._freedrive_state_pub = self.create_publisher(
            Bool, "/ur_mover/freedrive",
            QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self._publish_freedrive()
        # The controller's inactive_timeout is 1 s; below 2 Hz freedrive would flicker off.
        keepalive_hz = max(2.0, float(self.get_parameter("freedrive_keepalive_hz").value))
        self.create_timer(1.0 / keepalive_hz, self._freedrive_keepalive,
                          callback_group=self.cb_group)

        # --- current joint state ---------------------------------------------
        self._joint_positions: Dict[str, float] = {}
        self.create_subscription(
            JointState, "/joint_states", self._joint_state_cb, 10,
            callback_group=self.cb_group,
        )

        # --- tf, for reading the current EE pose ------------------------------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- controller_manager -----------------------------------------------
        self._switch_cli = self.create_client(
            SwitchController, "/controller_manager/switch_controller",
            callback_group=self.cb_group,
        )
        self._list_cli = self.create_client(
            ListControllers, "/controller_manager/list_controllers",
            callback_group=self.cb_group,
        )

        # --- servo pause/unpause (optional) ------------------------------------
        self._pause_cli = self.create_client(
            Trigger, self.get_parameter("servo_pause_service").value,
            callback_group=self.cb_group,
        )
        self._unpause_cli = self.create_client(
            Trigger, self.get_parameter("servo_resume_service").value,
            callback_group=self.cb_group,
        )

        # --- MoveIt ------------------------------------------------------------
        self._move_client = ActionClient(
            self, MoveGroup, "/move_action", callback_group=self.cb_group
        )
        self.get_logger().info("Waiting for /move_action ...")
        if not self._move_client.wait_for_server(timeout_sec=60.0):
            raise RuntimeError("/move_action not available. Is move_group running?")
        self.get_logger().info("Connected to /move_action.")

        # --- services ----------------------------------------------------------
        self.create_service(
            MoveJoints, "move_joints", self.move_joints_cb, callback_group=self.cb_group
        )
        self.create_service(
            MoveToPose, "move_to_pose", self.move_to_pose_cb, callback_group=self.cb_group
        )
        self.create_service(
            Trigger, "get_tcp_pose", self.get_tcp_pose_cb, callback_group=self.cb_group
        )
        # Same reentrant group as move_to_pose, so a stop is served while a move is blocking.
        self.create_service(
            Trigger, "stop_motion", self.stop_motion_cb, callback_group=self.cb_group
        )
        self.create_service(
            Trigger, "resume_motion", self.resume_motion_cb, callback_group=self.cb_group
        )
        self.create_service(
            SetBool, "set_freedrive", self.set_freedrive_cb, callback_group=self.cb_group
        )

        if self.get_parameter("auto_switch_controllers").value:
            self.get_logger().info(
                f"Controller arbitration ON: jog='{self.jog_controller}' is the "
                f"default, borrowing '{self.traj_controller}' per motion."
            )
        else:
            self.get_logger().warn(
                "Controller arbitration OFF - you must manage controllers yourself."
            )

        tcp_xyz, tcp_rv = self._tcp_params()
        self.get_logger().info(
            f"ur_mover ready (group={self.group_name}, ee_link={self.ee_link}, "
            f"base_frame={self.base_frame}, pose_frame={self.pose_frame})."
        )

        # pose_frame == base_frame disables the TF step in _resolve_goal(). That
        # is legitimate for callers sending true base_link coordinates, but it is
        # also exactly what silently mirrors X/Y when someone feeds in pendant
        # numbers. Say so once, at startup, rather than letting it be discovered
        # by watching the arm go to the wrong place.
        if self.pose_frame == self.base_frame:
            self.get_logger().warn(
                f"pose_frame == base_frame ('{self.pose_frame}'): incoming poses "
                "are used verbatim, with NO frame conversion. If you are sending "
                "teach pendant (Base frame) coordinates, set pose_frame:=base - "
                "otherwise X and Y will be mirrored."
            )
        self.get_logger().info(
            "TCP offset {}->TCP: xyz=({:.4f}, {:.4f}, {:.4f}) m  "
            "rotvec=({:.4f}, {:.4f}, {:.4f}) rad".format(
                self.ee_link, tcp_xyz[0], tcp_xyz[1], tcp_xyz[2],
                tcp_rv[0], tcp_rv[1], tcp_rv[2],
            )
        )

    # ----------------------------------------------------------------------
    # state
    # ----------------------------------------------------------------------

    def _joint_state_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    def current_joints(self, timeout: float = 5.0) -> Optional[List[float]]:
        deadline = time.time() + timeout
        while time.time() < deadline:
            if all(n in self._joint_positions for n in JOINT_NAMES):
                return [self._joint_positions[n] for n in JOINT_NAMES]
            time.sleep(0.05)
        self.get_logger().error("Timed out waiting for /joint_states.")
        return None

    def _lookup(self, target: str, source: str, timeout: float = 5.0) -> Optional[Transform]:
        """tf lookup returning a Transform tuple, or None on failure."""
        deadline = time.time() + timeout
        last_err = None
        while time.time() < deadline:
            try:
                t = self.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
                q = (t.transform.rotation.x, t.transform.rotation.y,
                     t.transform.rotation.z, t.transform.rotation.w)
                return (mat_from_quat(q),
                        [t.transform.translation.x,
                         t.transform.translation.y,
                         t.transform.translation.z])
            except TransformException as e:
                last_err = e
                time.sleep(0.1)
        self.get_logger().error(f"tf lookup {target}->{source} failed: {last_err}")
        return None

    def current_pose(self, timeout: float = 5.0) -> Optional[Pose]:
        """Pose of ee_link in base_frame (raw flange pose, no TCP offset)."""
        t = self._lookup(self.base_frame, self.ee_link, timeout)
        return None if t is None else tf_to_pose(t)

    # ----------------------------------------------------------------------
    # TCP / frame handling
    # ----------------------------------------------------------------------

    def _tcp_params(self) -> Tuple[Vec3, Vec3]:
        xyz = [float(v) for v in self.get_parameter("tcp_xyz").value]
        rv = [float(v) for v in self.get_parameter("tcp_rotvec").value]
        if len(xyz) != 3 or len(rv) != 3:
            self.get_logger().error(
                "tcp_xyz / tcp_rotvec must have 3 elements - ignoring TCP offset"
            )
            return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        return xyz, rv

    def _tcp_transform(self) -> Transform:
        """ee_link -> TCP."""
        xyz, rv = self._tcp_params()
        return (mat_from_rotvec(rv), xyz)

    def current_tcp_pose(self, timeout: float = 5.0) -> Optional[Pose]:
        """Pose of the TCP expressed in pose_frame."""
        t = self._lookup(self.pose_frame, self.ee_link, timeout)
        if t is None:
            return None
        return tf_to_pose(tf_mul(t, self._tcp_transform()))

    def _resolve_goal(self, tcp_goal: Pose) -> Optional[Pose]:
        """TCP pose in pose_frame -> ee_link pose in base_frame."""
        t_goal = pose_to_tf(tcp_goal)

        if self.pose_frame != self.base_frame:
            t_base_pf = self._lookup(self.base_frame, self.pose_frame)
            if t_base_pf is None:
                return None
            t_goal = tf_mul(t_base_pf, t_goal)

        return tf_to_pose(tf_mul(t_goal, tf_inv(self._tcp_transform())))

    # ----------------------------------------------------------------------
    # futures
    # ----------------------------------------------------------------------

    def _await(self, future, timeout: float):
        """Wait on a future without blocking the executor.

        Safe because every callback lives in a ReentrantCallbackGroup and the
        node is spun by a MultiThreadedExecutor.
        """
        deadline = time.time() + timeout
        while not future.done():
            if time.time() > deadline:
                return None
            time.sleep(0.02)
        return future.result()

    # ----------------------------------------------------------------------
    # controller arbitration
    # ----------------------------------------------------------------------

    def active_controllers(self) -> List[str]:
        if not self._list_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/controller_manager/list_controllers unavailable")
            return []
        res = self._await(self._list_cli.call_async(ListControllers.Request()), 5.0)
        if res is None:
            return []
        return [c.name for c in res.controller if c.state == "active"]

    def _switch(self, activate: List[str], deactivate: List[str],
                timeout: Optional[float] = None) -> bool:
        """Ask controller_manager to swap controllers. Returns True on success."""
        if timeout is None:
            timeout = float(self.get_parameter("switch_timeout").value)

        if not self._switch_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/controller_manager/switch_controller unavailable")
            return False

        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = SwitchController.Request.STRICT
        req.activate_asap = True

        res = self._await(self._switch_cli.call_async(req), timeout)
        if res is None:
            self.get_logger().error("switch_controller timed out")
            return False
        if not res.ok:
            self.get_logger().error(
                f"switch_controller refused: activate={activate} deactivate={deactivate}"
            )
        return res.ok

    def _servo(self, client, what: str):
        """Best-effort servo pause/unpause. Never fatal."""
        if not self.get_parameter("pause_servo").value:
            return
        if not client.service_is_ready():
            self.get_logger().debug(f"servo {what} service not available, skipping")
            return
        res = self._await(client.call_async(Trigger.Request()), 5.0)
        if res is None:
            self.get_logger().warn(f"servo {what} timed out")
        else:
            self.get_logger().debug(f"servo {what}: {res.success}")

    def _acquire_arm(self) -> bool:
        """Take the arm from the spacemouse for a planned motion."""
        if not self.get_parameter("auto_switch_controllers").value:
            return True

        active = self.active_controllers()
        if self.traj_controller in active:
            self.get_logger().debug(f"'{self.traj_controller}' already active")
            return True

        self._servo(self._pause_cli, "pause")

        # The freedrive controller is only active here when a previous ur_mover was killed in
        # freedrive; the hardware refuses the trajectory controller beside it.
        deactivate = [c for c in (self.jog_controller, self.freedrive_controller) if c in active]
        ok = self._switch([self.traj_controller], deactivate)
        if not ok:
            # don't leave servo paused if we failed to take the arm
            self._servo(self._unpause_cli, "unpause")
        return ok

    def _release_arm(self):
        """Give the arm back to the spacemouse. Best effort - never raises."""
        if not self.get_parameter("auto_switch_controllers").value:
            return
        try:
            active = self.active_controllers()
            deactivate = [self.traj_controller] if self.traj_controller in active else []
            if self.jog_controller not in active:
                self._switch([self.jog_controller], deactivate)
            elif deactivate:
                self._switch([], deactivate)
        except Exception as e:
            self.get_logger().error(f"failed to restore jog controller: {e}")
        finally:
            self._servo(self._unpause_cli, "unpause")

    # ----------------------------------------------------------------------
    # goal construction
    # ----------------------------------------------------------------------

    def _build_request(self, mode: str) -> MoveGroup.Goal:
        pipeline, planner = PLANNERS.get(
            (mode or DEFAULT_MODE).upper(), PLANNERS[DEFAULT_MODE]
        )

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = self.group_name
        req.pipeline_id = pipeline
        req.planner_id = planner
        req.num_planning_attempts = int(self.get_parameter("planning_attempts").value)
        req.allowed_planning_time = float(self.get_parameter("planning_time").value)
        req.max_velocity_scaling_factor = float(
            self.get_parameter("velocity_scaling").value
        )
        req.max_acceleration_scaling_factor = float(
            self.get_parameter("acceleration_scaling").value
        )
        req.start_state.is_diff = True

        goal.planning_options.plan_only = False
        goal.planning_options.replan = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        return goal

    @staticmethod
    def _joint_constraints(positions: List[float], tol: float = 0.01) -> Constraints:
        c = Constraints()
        for name, pos in zip(JOINT_NAMES, positions):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = tol
            jc.tolerance_below = tol
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        return c

    def _pose_constraints(
        self,
        pose: Pose,
        pos_tol: Optional[float] = None,
        ori_tol: Optional[float] = None,
    ) -> Constraints:
        """Build constraints for `pose`, which must be the ee_link pose in base_frame.

        link_name must be a link of the robot model - a bare tf frame (e.g. one
        published by static_transform_publisher) is rejected by MoveIt.
        """
        if pos_tol is None:
            pos_tol = float(self.get_parameter("goal_position_tolerance").value)
        if ori_tol is None:
            ori_tol = float(self.get_parameter("goal_orientation_tolerance").value)

        c = Constraints()

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [float(pos_tol)]

        region = BoundingVolume()
        region.primitives.append(sphere)
        region.primitive_poses.append(pose)

        pc = PositionConstraint()
        pc.header.frame_id = self.base_frame
        pc.link_name = self.ee_link
        pc.constraint_region = region
        pc.weight = 1.0
        c.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = self.base_frame
        oc.link_name = self.ee_link
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = float(ori_tol)
        oc.absolute_y_axis_tolerance = float(ori_tol)
        oc.absolute_z_axis_tolerance = float(ori_tol)
        oc.weight = 1.0
        c.orientation_constraints.append(oc)

        return c

    # ----------------------------------------------------------------------
    # execution
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # software stop
    # ----------------------------------------------------------------------

    def _is_halted(self) -> bool:
        with self._halt_lock:
            return self._halted

    def _publish_halted(self):
        with self._halt_lock:
            halted = self._halted
        self._halted_pub.publish(Bool(data=halted))

    def _abort_trajectory(self) -> Tuple[bool, str]:
        """Stop the arm now: deactivate the trajectory controller (see SOFTWARE STOP above)."""
        active = self.active_controllers()
        if self.traj_controller not in active:
            # Between moves, or still switching TO it - _send re-checks the latch after the switch.
            return True, f"no trajectory running ('{self.traj_controller}' not active)"
        activate = []
        if (self.get_parameter("auto_switch_controllers").value
                and self.jog_controller not in active):
            # Straight to the jog controller, which holds the position it is activated at.
            activate = [self.jog_controller]
        if self._switch(activate, [self.traj_controller], timeout=STOP_SWITCH_TIMEOUT_S):
            return True, f"deactivated '{self.traj_controller}' - trajectory aborted on the robot"
        return False, f"could NOT deactivate '{self.traj_controller}' - the arm may still be moving"

    def stop_motion_cb(self, request, response):
        with self._halt_lock:
            self._halted = True
            handle = self._goal_handle
        self._publish_halted()
        if handle is not None:
            # Harmless, and right on a MoveIt that honours it - but on Humble it stops nothing, so
            # the stop does not rely on it.
            handle.cancel_goal_async()
        ok, what = self._abort_trajectory()
        response.success = ok
        response.message = f"halted; {what}"
        log = self.get_logger().warn if ok else self.get_logger().error
        log(f"stop_motion: {response.message}")
        return response

    def resume_motion_cb(self, request, response):
        with self._halt_lock:
            was_halted = self._halted
            self._halted = False
        self._publish_halted()
        response.success = True
        response.message = "resumed" if was_halted else "was not halted"
        self.get_logger().info(f"resume_motion: {response.message}")
        return response

    # ----------------------------------------------------------------------
    # freedrive
    # ----------------------------------------------------------------------

    def _publish_freedrive(self):
        with self._freedrive_lock:
            on = self._freedrive_state == "on"
        self._freedrive_state_pub.publish(Bool(data=on))

    def _freedrive_keepalive(self):
        with self._freedrive_lock:
            on = self._freedrive_state == "on"
        if on:
            self._freedrive_pub.publish(Bool(data=True))

    def _enable_freedrive(self) -> Tuple[bool, str]:
        with self._freedrive_lock:
            if self._freedrive_state == "on":
                return True, "freedrive already on"
            if self._freedrive_state == "switching":
                return False, "freedrive is being switched - try again"
            if self._active_moves:
                return False, "a move is running - freedrive refused"
            self._freedrive_state = "switching"

        on = False
        try:
            self._servo(self._pause_cli, "pause")
            active = self.active_controllers()
            deactivate = [c for c in (self.jog_controller, self.traj_controller) if c in active]
            activate = [] if self.freedrive_controller in active else [self.freedrive_controller]
            # STRICT: a refused switch changes nothing, so the jog controller is still active.
            if (activate or deactivate) and not self._switch(activate, deactivate):
                return False, f"could not switch to '{self.freedrive_controller}'"
            on = True
            return True, "freedrive on"
        finally:
            with self._freedrive_lock:
                self._freedrive_state = "on" if on else "off"
            if on:
                self._freedrive_pub.publish(Bool(data=True))
            else:
                self._servo(self._unpause_cli, "unpause")

    def _disable_freedrive(self) -> Tuple[bool, str]:
        with self._freedrive_lock:
            if self._freedrive_state == "switching":
                return False, "freedrive is being switched - try again"
            was_on = self._freedrive_state == "on"
            # Stops the keepalive; moves stay refused until the jog controller is back.
            self._freedrive_state = "switching"

        activate = []
        try:
            # Leave freedrive now rather than after the controller's 1 s timeout.
            self._freedrive_pub.publish(Bool(data=False))
            active = self.active_controllers()
            deactivate = [self.freedrive_controller] if self.freedrive_controller in active else []
            if (self.get_parameter("auto_switch_controllers").value
                    and self.jog_controller not in active):
                activate = [self.jog_controller]
            if (activate or deactivate) and not self._switch(activate, deactivate):
                return False, (f"freedrive off, but could not switch back to "
                               f"'{self.jog_controller}' - the SpaceMouse may not respond")
            return True, "freedrive off" if was_on or deactivate else "freedrive was not on"
        finally:
            if was_on or activate:
                self._servo(self._unpause_cli, "unpause")
            with self._freedrive_lock:
                self._freedrive_state = "off"

    def set_freedrive_cb(self, request, response):
        if request.data:
            response.success, response.message = self._enable_freedrive()
        else:
            response.success, response.message = self._disable_freedrive()
        self._publish_freedrive()
        log = self.get_logger().info if response.success else self.get_logger().error
        log(f"set_freedrive({request.data}): {response.message}")
        return response

    def _send(self, goal: MoveGroup.Goal) -> Tuple[bool, str]:
        with self._freedrive_lock:
            if self._freedrive_state != "off":
                return False, "freedrive is on - switch it off first"
            self._active_moves += 1
        try:
            return self._send_goal(goal)
        finally:
            with self._freedrive_lock:
                self._active_moves -= 1

    def _send_goal(self, goal: MoveGroup.Goal) -> Tuple[bool, str]:
        timeout = float(self.get_parameter("goal_timeout").value)
        halted_msg = "motion halted by stop_motion - call resume_motion first"

        if self._is_halted():
            return False, halted_msg

        if not self._acquire_arm():
            return False, "could not switch to the trajectory controller"

        try:
            # The controller switch can take seconds; a stop that landed meanwhile must win.
            if self._is_halted():
                return False, halted_msg

            send_future = self._move_client.send_goal_async(goal)
            handle = self._await(send_future, timeout)
            if handle is None:
                return False, "timed out submitting goal to move_group"
            if not handle.accepted:
                return False, "move_group rejected the goal"

            with self._halt_lock:
                self._goal_handle = handle
                halted = self._halted
            if halted:
                # The stop arrived while the goal was being submitted, before there was a handle
                # for stop_motion to cancel. Cancel it now rather than let it run.
                handle.cancel_goal_async()

            result_wrapper = self._await(handle.get_result_async(), timeout)
            if result_wrapper is None:
                return False, "timed out waiting for motion to finish"

            code = result_wrapper.result.error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                return True, "ok"
            if self._is_halted():
                return False, f"{halted_msg} (MoveIt error code {code})"
            return False, f"MoveIt error code {code}"
        finally:
            with self._halt_lock:
                self._goal_handle = None
            self._release_arm()

    # ----------------------------------------------------------------------
    # services
    # ----------------------------------------------------------------------

    def move_joints_cb(self, request, response):
        target = [request.j1, request.j2, request.j3, request.j4, request.j5, request.j6]

        if request.relative:
            current = self.current_joints()
            if current is None:
                response.success = False
                response.message = "no joint state available"
                return response
            target = [c + t for c, t in zip(current, target)]

        mode = (request.mode or DEFAULT_MODE).upper()
        if mode == "LIN":
            # LIN describes a Cartesian straight line; it is meaningless for a
            # joint-space goal.
            self.get_logger().warn(
                f"LIN requested for a joint goal - falling back to {DEFAULT_MODE}."
            )
            mode = DEFAULT_MODE
        elif mode not in PLANNERS:
            self.get_logger().warn(
                f"unknown mode '{mode}' - falling back to {DEFAULT_MODE}."
            )
            mode = DEFAULT_MODE

        goal = self._build_request(mode)
        goal.request.goal_constraints.append(self._joint_constraints(target))

        self.get_logger().info(
            f"move_joints [{mode}] -> " + ", ".join(f"{v:.4f}" for v in target)
        )
        response.success, response.message = self._send(goal)
        self.get_logger().info(f"move_joints result: {response.message}")
        return response

    def move_to_pose_cb(self, request, response):
        """x/y/z/rpy describe the TCP, expressed in pose_frame.

        relative=True adds the position offsets along the pose_frame axes and
        post-multiplies the orientation, so a relative rotation happens about
        the TCP's own axes.
        """
        tcp_goal = Pose()

        if request.relative:
            current = self.current_tcp_pose()
            if current is None:
                response.success = False
                response.message = "could not read current TCP pose from tf"
                return response

            tcp_goal.position.x = current.position.x + request.x
            tcp_goal.position.y = current.position.y + request.y
            tcp_goal.position.z = current.position.z + request.z

            q_cur = (current.orientation.x, current.orientation.y,
                     current.orientation.z, current.orientation.w)
            q_rel = quat_from_euler(request.roll, request.pitch, request.yaw)
            qx, qy, qz, qw = quat_normalize(quat_multiply(q_cur, q_rel))
        else:
            tcp_goal.position.x = request.x
            tcp_goal.position.y = request.y
            tcp_goal.position.z = request.z
            qx, qy, qz, qw = quat_from_euler(request.roll, request.pitch, request.yaw)

        tcp_goal.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)

        link_goal = self._resolve_goal(tcp_goal)
        if link_goal is None:
            response.success = False
            response.message = (
                f"could not transform goal from '{self.pose_frame}' to "
                f"'{self.base_frame}'"
            )
            return response

        mode = (request.mode or DEFAULT_MODE).upper()
        if mode not in PLANNERS:
            self.get_logger().warn(
                f"unknown mode '{mode}' - falling back to {DEFAULT_MODE}."
            )
            mode = DEFAULT_MODE

        goal = self._build_request(mode)
        goal.request.goal_constraints.append(self._pose_constraints(link_goal))

        tcp_rv = rotvec_from_mat(pose_to_tf(tcp_goal)[0])
        self.get_logger().info(
            f"move_to_pose [{mode}] relative={bool(request.relative)}\n"
            f"  TCP goal in {self.pose_frame}: "
            f"xyz=({tcp_goal.position.x * 1000.0:.1f}, "
            f"{tcp_goal.position.y * 1000.0:.1f}, "
            f"{tcp_goal.position.z * 1000.0:.1f}) mm  "
            f"rotvec=({tcp_rv[0]:.4f}, {tcp_rv[1]:.4f}, {tcp_rv[2]:.4f})\n"
            f"  {self.ee_link} goal in {self.base_frame}: "
            f"xyz=({link_goal.position.x:.4f}, {link_goal.position.y:.4f}, "
            f"{link_goal.position.z:.4f}) "
            f"quat=({link_goal.orientation.x:.4f}, {link_goal.orientation.y:.4f}, "
            f"{link_goal.orientation.z:.4f}, {link_goal.orientation.w:.4f})"
        )
        response.success, response.message = self._send(goal)
        self.get_logger().info(f"move_to_pose result: {response.message}")
        return response

    def get_tcp_pose_cb(self, request, response):
        """Report the current TCP pose in pendant units, for verification."""
        pose = self.current_tcp_pose()
        if pose is None:
            response.success = False
            response.message = "tf lookup failed"
            return response

        t = pose_to_tf(pose)
        rv = rotvec_from_mat(t[0])
        rpy = rpy_from_mat(t[0])
        response.success = True
        response.message = (
            f"TCP in {self.pose_frame}: "
            f"xyz=[{t[1][0] * 1000.0:.1f}, {t[1][1] * 1000.0:.1f}, "
            f"{t[1][2] * 1000.0:.1f}] mm  "
            f"rotvec=[{rv[0]:.4f}, {rv[1]:.4f}, {rv[2]:.4f}] rad  "
            f"rpy=[{rpy[0]:.4f}, {rpy[1]:.4f}, {rpy[2]:.4f}] rad"
        )
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = URMover()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()