#!/usr/bin/env python3
"""Synthetic PoseArray publisher for bench-testing robot_controller_node.

No rosbag in this repo records a PoseArray on any topic, so there is nothing to
replay against. This stands in for the real producers instead.

The property that matters is CHUNK OVERLAP. Both real producers re-infer every
~400 ms and each chunk spans 1.0-1.6 s, so consecutive chunks always overlap and
each one is anchored at a pose that is already stale on arrival. A publisher
that re-emits a fixed array tests none of that - not the re-acquire, not the
chunk-boundary continuity. So this walks a phase clock forward by one chunk
period on every publish.

Waypoint j of a chunk issued at phase T represents the pose at T + (j+1)*dt.
That is the converter's next-state-as-action convention, and the controller's
trajectory_dt must equal dt or every commanded velocity is rescaled.

Usage (inside the il_controller container, after sourcing the workspace):

    ros2 run --prefix 'python3' ... # not installed; just run it directly:
    python3 src/robot_controller/scripts/fake_trajectory_pub.py --mode line

Run it with the servo node DOWN, or with /trajectory_source_flag false, unless
you actually intend the arm to move. Watch the result with:

    ros2 topic echo /servo_node/delta_twist_cmds

--- What each mode is for -----------------------------------------------------

  line     Constant speed along +x. THE headline check: with --speed 0.5 the
           published twist must read 0.5 m/s on x and be FLAT, including at the
           first and last waypoint. This single test validates the one-sided
           endpoint tangents, trajectory_dt and the analytic derivative at once.
  circle   Direction rotates smoothly, |v| stays constant. Curvature + lateral
           tracking.
  rotate   Position held, orientation turning at a constant rate. Isolates the
           angular feedforward; check s=0 and the end of the chunk specifically,
           since that is where a central-difference span bug would hide. Note
           this path is STATIONARY in position, so the projection cannot advance
           the phase - the controller flags it and the orientation only tracks
           via chunk refresh. Use `screw` for the realistic case.
  screw    Translating and rotating together. The phase advances normally, so
           this is the end-to-end check on the angular feedforward.
  corner   Sharp L. Exercises interpolating-spline overshoot.
  dwell    A line with identical waypoints in the middle. Feedforward must decay
           to zero there rather than the phase misbehaving.
  outlier  A line with one waypoint thrown 0.5 m off. Must be absorbed by the
           controller, not by the arm.
  single   A one-pose chunk, i.e. what /il_controller_move would mean. Must
           become a pure pose hold.
  signflip A rotation with every other quaternion negated. Same rotation, so the
           output must be identical to `rotate`.
"""

import argparse
import math

import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from rclpy.node import Node


def quat_about_z(angle):
    return (0.0, 0.0, math.sin(angle / 2.0), math.cos(angle / 2.0))


class FakeTrajectoryPub(Node):
    def __init__(self, args):
        super().__init__("fake_trajectory_pub")
        self.a = args
        self.phase = 0.0
        self.chunk = 0
        self.origin = [args.x, args.y, args.z]
        self.tcp = None

        self.pub = self.create_publisher(PoseArray, args.topic, 1)
        if args.anchor:
            self.create_subscription(PoseStamped, args.tcp_topic, self._on_tcp, 10)
            self.get_logger().info(f"anchoring chunks on {args.tcp_topic}")

        self.create_timer(args.chunk_period, self._tick)
        self.get_logger().warn(
            f"mode={args.mode} topic={args.topic} n={args.n} dt={args.dt}s "
            f"chunk_period={args.chunk_period}s speed={args.speed}m/s -- the "
            f"controller's trajectory_dt MUST equal {args.dt}"
        )

    def _on_tcp(self, msg):
        p = msg.pose.position
        self.tcp = [p.x, p.y, p.z]

    def _sample(self, t, j):
        """Pose at absolute path time t; j is the waypoint index within the chunk."""
        o = self.tcp if (self.a.anchor and self.tcp) else self.origin
        m = self.a.mode
        v = self.a.speed
        q = (0.0, 0.0, 0.0, 1.0)

        if m == "line" or m == "outlier" or m == "single":
            p = [o[0] + v * t, o[1], o[2]]
            if m == "outlier" and j == self.a.n // 2:
                p[1] += 0.5
        elif m == "circle":
            r = self.a.radius
            w = v / r
            p = [o[0] + r * math.cos(w * t), o[1] + r * math.sin(w * t), o[2]]
        elif m == "corner":
            leg = self.a.n * self.a.dt / 2.0
            p = ([o[0] + v * t, o[1], o[2]] if t < leg
                 else [o[0] + v * leg, o[1] + v * (t - leg), o[2]])
        elif m == "dwell":
            # Freeze the path for one third of the chunk, in the middle.
            span = self.a.n * self.a.dt
            lo, hi = span / 3.0, 2.0 * span / 3.0
            te = t if t < lo else (lo if t < hi else t - (hi - lo))
            p = [o[0] + v * te, o[1], o[2]]
        elif m == "screw":
            # Translating AND rotating. The realistic case, and the only way to
            # check the angular feedforward end to end: a pure rotation has no
            # position span, so the projection cannot advance the phase.
            p = [o[0] + v * t, o[1], o[2]]
            q = quat_about_z(self.a.rate * t)
        elif m in ("rotate", "signflip"):
            p = list(o)
            q = quat_about_z(self.a.rate * t)
            if m == "signflip" and j % 2 == 1:
                q = tuple(-c for c in q)
        else:
            raise ValueError(f"unknown mode {m}")

        return p, q

    def _tick(self):
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.a.frame

        n = 1 if self.a.mode == "single" else self.a.n
        for j in range(n):
            # Waypoint j is the pose at phase + (j+1)*dt - the converter's
            # next-state-as-action convention.
            p, q = self._sample(self.phase + (j + 1) * self.a.dt, j)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, p)
            pose.orientation.x, pose.orientation.y = float(q[0]), float(q[1])
            pose.orientation.z, pose.orientation.w = float(q[2]), float(q[3])
            msg.poses.append(pose)

        self.pub.publish(msg)
        self.phase += self.a.chunk_period
        self.chunk += 1
        if self.chunk % 10 == 1:
            expect = self.a.speed if self.a.mode in ("line", "circle") else float("nan")
            self.get_logger().info(
                f"[{self.chunk}] phase {self.phase:.2f}s, {n} poses"
                + (f", expect |v| ~ {expect:.3f} m/s" if expect == expect else "")
            )


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--mode", default="line",
                   choices=["line", "circle", "rotate", "screw", "corner",
                            "dwell", "outlier", "single", "signflip"])
    p.add_argument("--topic", default="/diffusion_policy/trajectory")
    p.add_argument("--tcp-topic", default="/tcp_pose_broadcaster/pose")
    p.add_argument("--frame", default="base",
                   help="must match the controller's base_frame_")
    p.add_argument("--n", type=int, default=10, help="waypoints per chunk")
    p.add_argument("--dt", type=float, default=0.1, help="seconds per waypoint")
    p.add_argument("--chunk-period", type=float, default=0.4,
                   help="republish interval; real producers sit at 0.35-0.5 s")
    p.add_argument("--speed", type=float, default=0.05, help="path speed, m/s")
    p.add_argument("--rate", type=float, default=0.5, help="rad/s, rotate modes")
    p.add_argument("--radius", type=float, default=0.1, help="m, circle mode")
    p.add_argument("--anchor", action="store_true",
                   help="anchor each chunk at the live TCP pose")
    p.add_argument("-x", type=float, default=0.4)
    p.add_argument("-y", type=float, default=0.0)
    p.add_argument("-z", type=float, default=0.3)
    args = p.parse_args()

    rclpy.init()
    node = FakeTrajectoryPub(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
