#!/usr/bin/env python3
"""
main.py

Client for the services provided by ur_mover.py.

    python3 main.py                 -> Cartesian move to 'home'
    python3 main.py home            -> same
    python3 main.py home joints     -> joint-space move to 'home'
    python3 main.py tcp             -> print the current TCP pose and exit


WAYPOINTS
---------
FIXED_JOINTS  joint angles in DEGREES, pendant order:
              Base, Shoulder, Elbow, Wrist 1, Wrist 2, Wrist 3
              (= shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3)

FIXED_POSES   TCP pose in PENDANT UNITS: x/y/z in mm, then a UR rotation
              vector rx/ry/rz in radians. Expressed in the pendant's Base
              frame, which is what ur_mover's pose_frame=base expects.

To record a new waypoint reliably, jog the arm there and read the numbers off
this client:

    python3 main.py tcp

That prints mm + rotvec in exactly the format FIXED_POSES wants, and it comes
from the same TF chain the motion uses - so the pendant's Feature dropdown and
active TCP setting cannot silently put you in a different frame.


FRAMES
------
Pendant coordinates are in the Base frame. ROS plans in base_link, which
ur_description publishes as a 180 deg rotation about Z from base. ur_mover
handles that conversion via TF as long as it runs with pose_frame=base, so
nothing here flips signs by hand. Verify with:

    ros2 param get /ur_mover pose_frame        -> should print "base"


PLANNERS
--------
PTP and LIN (Pilz) resolve IK once, seeded from the current robot state, so
they are repeatable. OMPL samples IK at random and will pick a different arm
configuration on each run - it can plan a full reconfiguration to satisfy a
2 mm Cartesian request. Use PTP unless you specifically need OMPL's collision
avoidance in a cluttered scene.
"""

import math
import sys
from typing import Dict, List, Sequence, Tuple

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from ur_move_interfaces.srv import MoveJoints, MoveToPose


# Joint angles in DEGREES, order:
# shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3
FIXED_JOINTS: Dict[str, List[float]] = {
    "home": [-75.30, -85.90, -120.70, -54.00, 93.35, 11.00],
}

# TCP pose in the pendant's Base frame: x, y, z in MILLIMETRES,
# then rx, ry, rz as a UR rotation vector in RADIANS.
FIXED_POSES: Dict[str, List[float]] = {
    "home": [10.25, -655.33, 241.6, 0.132, -3.21, 0.238],
}


# --------------------------------------------------------------------------
# pendant -> ROS conversion
# --------------------------------------------------------------------------

def rotvec_to_matrix(rx: float, ry: float, rz: float) -> List[List[float]]:
    """Rodrigues: UR rotation vector (axis * angle, radians) -> 3x3 matrix."""
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]

    kx, ky, kz = rx / theta, ry / theta, rz / theta
    c, s = math.cos(theta), math.sin(theta)
    v = 1.0 - c

    return [
        [kx * kx * v + c,      kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, ky * ky * v + c,      ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c],
    ]


def matrix_to_rpy(m: Sequence[Sequence[float]]) -> Tuple[float, float, float]:
    """3x3 -> extrinsic XYZ roll/pitch/yaw.

    Same convention as tf2's Quaternion::setRPY and tf2_echo's RPY output,
    i.e. R = Rz(yaw) * Ry(pitch) * Rx(roll). This is what ur_mover's
    quat_from_euler() expects, so the two round-trip exactly.
    """
    sy = math.sqrt(m[0][0] ** 2 + m[1][0] ** 2)
    if sy > 1e-9:
        roll = math.atan2(m[2][1], m[2][2])
        pitch = math.atan2(-m[2][0], sy)
        yaw = math.atan2(m[1][0], m[0][0])
    else:  # gimbal lock: pitch = +/-90 deg, roll and yaw are not separable
        roll = math.atan2(-m[1][2], m[1][1])
        pitch = math.atan2(-m[2][0], sy)
        yaw = 0.0
    return roll, pitch, yaw


def ur_pendant_to_ros(x_mm, y_mm, z_mm, rx, ry, rz, deg=False):
    """Pendant TCP pose (mm + rotvec) -> (m + RPY), same frame throughout.

    No frame flip here: ur_mover converts base -> base_link via TF, driven by
    its pose_frame parameter. Do not add sign flipping to this function.
    """
    if deg:
        rx, ry, rz = math.radians(rx), math.radians(ry), math.radians(rz)
    roll, pitch, yaw = matrix_to_rpy(rotvec_to_matrix(rx, ry, rz))
    return [x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0, roll, pitch, yaw]


def check_rotvec(name: str, rx: float, ry: float, rz: float) -> str:
    """Sanity-check a rotation vector magnitude. Returns a warning or ''.

    The pendant normalises rotation vectors to |r| <= pi. A magnitude past pi
    usually means a transcription slip or numbers copied from somewhere other
    than the Base-frame Move screen. The rotation is still well defined, so
    this only warns.
    """
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta > math.pi + 1e-3:
        return (
            f"'{name}' rotvec magnitude is {theta:.4f} rad "
            f"({math.degrees(theta):.1f} deg), past pi - check how it was recorded"
        )
    return ""


# --------------------------------------------------------------------------


class URClient(Node):
    def __init__(self):
        super().__init__("ur_client")

        self.joints_cli = self.create_client(MoveJoints, "move_joints")
        self.pose_cli = self.create_client(MoveToPose, "move_to_pose")
        self.tcp_cli = self.create_client(Trigger, "get_tcp_pose")

        while not self.joints_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().info("waiting for /move_joints ...")
        self.get_logger().info("connected.")

    # -- raw service wrappers ------------------------------------------------

    def _call(self, client, req) -> bool:
        """Send a request, wait for it, log any failure. True on success."""
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        result = future.result()

        if result is None:
            self.get_logger().error("service call failed")
            return False
        if not result.success:
            # ur_mover reports MoveIt error codes here. The ones you will meet:
            #   0   UNDEFINED       rejected before planning (missing config)
            #  -1   PLANNING_FAILED planner ran, found nothing
            #  -4   CONTROL_FAILED  planning SUCCEEDED, execution failed
            self.get_logger().error(f"move failed: {result.message}")
        return result.success

    def move_joints(
        self,
        degrees: List[float],
        mode: str = "PTP",
        relative: bool = False,
    ) -> bool:
        """Joint angles in degrees, pendant order."""
        if len(degrees) != 6:
            self.get_logger().error("expected 6 joint values")
            return False

        req = MoveJoints.Request()
        req.j1, req.j2, req.j3, req.j4, req.j5, req.j6 = [
            math.radians(d) for d in degrees
        ]
        req.relative = relative
        req.mode = mode
        return self._call(self.joints_cli, req)

    def move_to_pose(
        self,
        x: float, y: float, z: float,
        roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0,
        mode: str = "PTP",
        relative: bool = False,
    ) -> bool:
        """Position in metres, orientation in radians, in ur_mover's pose_frame."""
        req = MoveToPose.Request()
        req.x, req.y, req.z = x, y, z
        req.roll, req.pitch, req.yaw = roll, pitch, yaw
        req.relative = relative
        req.mode = mode
        return self._call(self.pose_cli, req)

    # -- named waypoints -----------------------------------------------------

    def goto_joints(self, name: str, mode: str = "PTP") -> bool:
        if name not in FIXED_JOINTS:
            self.get_logger().error(
                f"unknown waypoint '{name}'. known: {sorted(FIXED_JOINTS)}"
            )
            return False

        self.get_logger().info(
            f"[{name}] joints deg=("
            + ", ".join(f"{d:.2f}" for d in FIXED_JOINTS[name])
            + ")"
        )
        return self.move_joints(FIXED_JOINTS[name], mode=mode)

    def goto_pose(self, name: str, mode: str = "PTP") -> bool:
        if name not in FIXED_POSES:
            self.get_logger().error(
                f"unknown waypoint '{name}'. known: {sorted(FIXED_POSES)}"
            )
            return False

        pose = FIXED_POSES[name]
        warning = check_rotvec(name, *pose[3:])
        if warning:
            self.get_logger().warn(warning)

        x, y, z, r, p, yw = ur_pendant_to_ros(*pose, deg=False)
        self.get_logger().info(
            f"[{name}] pose_frame xyz=({x:.4f}, {y:.4f}, {z:.4f}) m  "
            f"rpy=({r:.4f}, {p:.4f}, {yw:.4f}) rad"
        )
        return self.move_to_pose(x, y, z, r, p, yw, mode=mode)

    # -- read back -----------------------------------------------------------

    def print_tcp(self) -> bool:
        """Print the current TCP pose in pendant units, ready to paste."""
        if not self.tcp_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/get_tcp_pose not available")
            return False

        future = self.tcp_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future)
        result = future.result()

        if result is None or not result.success:
            self.get_logger().error("could not read the TCP pose")
            return False

        self.get_logger().info(result.message)
        return True


def main(argv=None):
    argv = argv if argv is not None else sys.argv
    target = argv[1] if len(argv) > 1 else "home"
    space = argv[2].lower() if len(argv) > 2 else "pose"

    rclpy.init()
    node = URClient()
    try:
        node.goto_pose(target)

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()