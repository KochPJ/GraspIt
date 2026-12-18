#!/usr/bin/env python3
"""Publish a hand-written 3-waypoint trajectory for a hardware bring-up test.

Poses are given the way the UR pendant shows them: millimetres plus a rotation
vector in radians. They are converted to a PoseArray in the `base` frame, which
is the frame /tcp_pose_broadcaster/pose reports in.

--- Speed ---

The waypoints are ~130 mm apart, so at the producers' trajectory_dt of 0.1 s
they mean 1.3 m/s. Slow the run down by raising trajectory_dt on the controller
instead of adding waypoints:

    ros2 param set /robot_controller_node trajectory_dt 5.0

That makes each waypoint interval five seconds, i.e. ~26 mm/s average.

TWO THINGS THAT BITE at a large dt:

  * lookahead_index is in INDEX units, so a lead of 1.0 at dt=5 is five seconds
    ahead - most of the path. Scale it down to ~0.1 s worth (0.02).
  * Speed is NOT constant. Uniform Catmull-Rom over an uneven corner gives
    |dp/ds| varying 2.5x on this path, so the peak is 2.5x the average: 33 mm/s
    at dt=5. Size max_path_speed against the PEAK, not the average.

--- Why a static republish is fine here ---

Every republish marks the trajectory dirty and re-seats the phase with a bounded
forward acquire over [0, acquire_window_idx]. That default (4.0) exceeds this
path's max index (2.0), so the re-seat is a full re-projection onto the whole
spline - which is the correct behaviour for a static path, and is why this does
not need the sliding window the real producers use.

It relies on the arm tracking well: the two legs of the V pass within 33 mm of
each other, so a tracking error over ~16 mm could let the re-projection pick the
wrong leg. --check reports the live error so you can see it.

--- Direction ---

--reverse runs the waypoints last-to-first. These are teach points, so the arm
is usually parked on the LAST one; reversing starts the path where the arm
already stands. Otherwise it has to cover ~130 mm to reach the first waypoint,
and the controller would do that as a straight line that cuts across the corner
of the V rather than following either leg.

--- Safety ---

--check publishes NOTHING. It reports where the arm is relative to the path.
Run it first.

When publishing, the node refuses to start if the arm is further from the first
waypoint than --max-start-dist (default 30 mm). If it is, jog there with the
SpaceMouse first. The controller would otherwise close that gap itself, in a
straight line, at up to kp_linear * max_tracking_error_m - which is a real
motion through whatever happens to be in the way.

The SpaceMouse overrides this at any time: it takes priority in the controller's
control loop, and moving it makes the controller drop the trajectory branch.
"""

import argparse
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from rclpy.node import Node

# x, y, z (mm), rx, ry, rz (rad) - as read off the pendant.
WAYPOINTS_MM_RV = [
    (28.6, -587.4, 89.5, -2.108, 2.289, 0.081),
    (102.9, -692.0, 91.6, -2.097, 2.315, 0.018),
    (158.2, -574.2, 93.2, -2.040, 2.370, -0.004),
]


def rotvec_to_quat(rv):
    """Plain axis-angle -> xyzw. NOT the Q_REF-referenced conversion in
    openpi_interface.obs_format: that one is for the policy's action encoding.
    These are raw TCP poses."""
    rv = np.asarray(rv, dtype=float)
    theta = float(np.linalg.norm(rv))
    if theta < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    axis = rv / theta
    return np.array([*(axis * math.sin(theta / 2.0)), math.cos(theta / 2.0)])


class TestTrajectoryPub(Node):
    def __init__(self, args):
        super().__init__("publish_test_trajectory")
        self.a = args
        self.tcp = None
        self.started = False
        self.n = 0

        wps = list(WAYPOINTS_MM_RV)
        if args.reverse:
            wps.reverse()
        self.pts = [np.array(w[:3]) / 1000.0 for w in wps]
        self.quats = [rotvec_to_quat(w[3:]) for w in wps]

        self.pub = self.create_publisher(PoseArray, args.topic, 1)
        self.create_subscription(PoseStamped, args.tcp_topic, self._on_tcp, 10)
        self.create_timer(1.0 / args.rate, self._tick)

        self.get_logger().info(
            f"{'CHECK ONLY - nothing will be published' if args.check else 'ARMED'} | "
            f"topic={args.topic} frame={args.frame} rate={args.rate} Hz"
        )
        for i, (p, q) in enumerate(zip(self.pts, self.quats)):
            self.get_logger().info(
                f"  WP{i+1}  p=[{p[0]:+.4f} {p[1]:+.4f} {p[2]:+.4f}] m  "
                f"q=[{q[0]:+.5f} {q[1]:+.5f} {q[2]:+.5f} {q[3]:+.5f}]"
            )

    def _on_tcp(self, msg):
        if msg.header.frame_id != self.a.frame:
            self.get_logger().error(
                f"TCP pose is in '{msg.header.frame_id}' but this publishes in "
                f"'{self.a.frame}'. On a UR those differ by 180 deg about Z, which "
                f"negates X and Y. Refusing to publish.",
                throttle_duration_sec=5.0,
            )
            self.tcp = None
            return
        p, o = msg.pose.position, msg.pose.orientation
        self.tcp = (np.array([p.x, p.y, p.z]),
                    np.array([o.x, o.y, o.z, o.w]))

    def _dist_to_path(self, p):
        """Distance to the polyline through the waypoints (close enough to the
        spline for a go/no-go gate)."""
        best = float("inf")
        for a, b in zip(self.pts[:-1], self.pts[1:]):
            ab = b - a
            t = float(np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0))
            best = min(best, float(np.linalg.norm(p - (a + t * ab))))
        return best

    def _tick(self):
        if self.tcp is None:
            self.get_logger().warn("waiting for a valid TCP pose...",
                                   throttle_duration_sec=2.0)
            return

        p, q = self.tcp
        d_start = float(np.linalg.norm(p - self.pts[0]))
        d_path = self._dist_to_path(p)
        ang = 2.0 * math.acos(min(1.0, abs(float(np.dot(q, self.quats[0])))))

        if self.a.check:
            self.get_logger().info(
                f"TCP [{p[0]*1000:+7.1f} {p[1]*1000:+7.1f} {p[2]*1000:+7.1f}] mm | "
                f"to WP1: {d_start*1000:6.1f} mm, {math.degrees(ang):5.1f} deg | "
                f"to path: {d_path*1000:6.1f} mm"
                + ("  <- within start gate" if d_start <= self.a.max_start_dist
                   else f"  <- OUTSIDE {self.a.max_start_dist*1000:.0f} mm gate, jog closer"),
                throttle_duration_sec=1.0,
            )
            return

        if not self.started:
            if d_start > self.a.max_start_dist:
                self.get_logger().error(
                    f"arm is {d_start*1000:.1f} mm from WP1, gate is "
                    f"{self.a.max_start_dist*1000:.0f} mm. Jog closer with the "
                    f"SpaceMouse, or re-run with --max-start-dist. Publishing nothing.",
                    throttle_duration_sec=2.0,
                )
                return
            self.get_logger().warn(
                f"START: {d_start*1000:.1f} mm from WP1, orientation off by "
                f"{math.degrees(ang):.1f} deg. Publishing."
            )
            self.started = True

        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.a.frame
        for pt, qt in zip(self.pts, self.quats):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, pt)
            pose.orientation.x, pose.orientation.y = float(qt[0]), float(qt[1])
            pose.orientation.z, pose.orientation.w = float(qt[2]), float(qt[3])
            msg.poses.append(pose)
        self.pub.publish(msg)

        self.n += 1
        if self.n % self.a.rate == 0:
            self.get_logger().info(
                f"publishing | TCP to path {d_path*1000:5.1f} mm | to WP3 "
                f"{float(np.linalg.norm(p - self.pts[-1]))*1000:6.1f} mm"
            )


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true",
                    help="report the arm's position relative to the path, publish nothing")
    ap.add_argument("--reverse", action="store_true",
                    help="run the waypoints last-to-first. These look like teach "
                         "points and the arm tends to be parked on the LAST one, so "
                         "reversing starts the path where the arm already is and "
                         "avoids a straight-line move across the corner of the V.")
    ap.add_argument("--topic", default="/diffusion_policy/trajectory")
    ap.add_argument("--tcp-topic", default="/tcp_pose_broadcaster/pose")
    ap.add_argument("--frame", default="base")
    ap.add_argument("--rate", type=int, default=10,
                    help="Hz; must stay above 1/trajectory_timeout_ (2 Hz) or the "
                         "controller zeroes out")
    ap.add_argument("--max-start-dist", type=float, default=0.030,
                    help="metres; refuse to publish if the arm is further from WP1")
    args = ap.parse_args()

    rclpy.init()
    node = TestTrajectoryPub(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
