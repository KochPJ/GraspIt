#!/usr/bin/env python3
"""Closes the control loop in software: twist in, TCP pose out.

robot_controller_node needs a fresh /tcp_pose_broadcaster/pose or it holds zero
twist as a failsafe, so a trajectory publisher alone tests nothing. This
subscribes to the commanded twist, integrates it kinematically, and publishes
the result back as the TCP pose.

That makes the whole tracker exercisable with no arm, no servo node and no
MoveIt - which is the only safe way to bring up a change that alters what the
controller commands. It is a perfect integrator: no joint limits, no dynamics,
no latency beyond one publish period. It proves the tracker converges and at
what speed; it says nothing about how the real arm responds.

Publishes at 100 Hz because the controller rejects a pose older than
max_pose_age_ (0.05 s) and falls back to zero twist.

Run it on an ISOLATED ROS_DOMAIN_ID, never the cell's.
"""

import argparse
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_normalize(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q) if n > 1e-12 else (0.0, 0.0, 0.0, 1.0)


class FakeTcpIntegrator(Node):
    def __init__(self, args):
        super().__init__("fake_tcp_integrator")
        self.a = args
        self.p = [args.x, args.y, args.z]
        self.q = (0.0, 0.0, 0.0, 1.0)
        self.tw = None
        self.n = 0

        self.pub = self.create_publisher(PoseStamped, args.pose_topic, 10)
        self.create_subscription(TwistStamped, args.twist_topic, self._on_twist, 10)

        self.period = 1.0 / args.rate
        self.create_timer(self.period, self._tick)
        self.get_logger().warn(
            f"integrating {args.twist_topic} -> {args.pose_topic} at {args.rate} Hz, "
            f"start [{self.p[0]:.3f} {self.p[1]:.3f} {self.p[2]:.3f}]"
        )

    def _on_twist(self, msg):
        self.tw = msg.twist

    def _tick(self):
        if self.tw is not None:
            dt = self.period
            self.p[0] += self.tw.linear.x * dt
            self.p[1] += self.tw.linear.y * dt
            self.p[2] += self.tw.linear.z * dt

            # Spatial (left) angular velocity, matching the controller's
            # q_err = q_desired * q_current.inverse() convention.
            w = (self.tw.angular.x * dt, self.tw.angular.y * dt, self.tw.angular.z * dt)
            theta = math.sqrt(sum(c * c for c in w))
            if theta > 1e-12:
                s = math.sin(theta / 2.0) / theta
                dq = (w[0] * s, w[1] * s, w[2] * s, math.cos(theta / 2.0))
                self.q = quat_normalize(quat_mul(dq, self.q))

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.a.frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.p
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = self.q
        self.pub.publish(msg)

        self.n += 1
        if self.n % (5 * self.a.rate) == 0 and self.tw is not None:
            v = math.sqrt(self.tw.linear.x ** 2 + self.tw.linear.y ** 2 + self.tw.linear.z ** 2)
            self.get_logger().info(
                f"p=[{self.p[0]:.4f} {self.p[1]:.4f} {self.p[2]:.4f}] |v|={v:.4f} m/s"
            )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--twist-topic", default="/servo_node/delta_twist_cmds")
    p.add_argument("--pose-topic", default="/tcp_pose_broadcaster/pose")
    p.add_argument("--frame", default="base")
    p.add_argument("--rate", type=int, default=100)
    p.add_argument("-x", type=float, default=0.4)
    p.add_argument("-y", type=float, default=0.0)
    p.add_argument("-z", type=float, default=0.3)
    args = p.parse_args()

    rclpy.init()
    node = FakeTcpIntegrator(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
