#!/usr/bin/env python3
"""
tcp_calibrate.py

Work out the ee_link -> TCP transform (the pendant's Installation TCP entry)
from a teach-pendant reading plus tf, without moving the robot.

Usage - stand still at a pose, read the pendant, then:

    ./tcp_calibrate.py 4 -603 393 1.691 -2.258 0.490

Arguments are exactly what the pendant shows: X Y Z in mm, then RX RY RZ as a
rotation vector in radians.

Repeat at 2-3 well-separated poses. If the printed tcp_xyz / tcp_rotvec agree
across poses, they are real and can go straight into ur_mover's parameters. If
they do not agree, the readings are inconsistent - the usual cause is the Move
screen's Feature dropdown being set to something other than Base, or the
pendant and tf not being sampled at the same instant.

Self-contained on purpose: no numpy, no scipy, no tf_transformations.
"""

import math
import sys
import time

import rclpy
from rclpy.node import Node

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


# --------------------------------------------------------------------------
# math (same conventions as ur_mover.py)
# --------------------------------------------------------------------------

def mat_from_rotvec(rv):
    rx, ry, rz = rv
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    kx, ky, kz = rx / theta, ry / theta, rz / theta
    c, s, v = math.cos(theta), math.sin(theta), 1.0 - math.cos(theta)
    return [
        [kx * kx * v + c,      kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, ky * ky * v + c,      ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c],
    ]


def quat_normalize(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (x / n, y / n, z / n, w / n)


def mat_from_quat(q):
    x, y, z, w = quat_normalize(q)
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ]


def quat_from_mat(m):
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


def rotvec_from_mat(m):
    x, y, z, w = quat_normalize(quat_from_mat(m))
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    s = math.sqrt(x * x + y * y + z * z)
    if s < 1e-12:
        return [0.0, 0.0, 0.0]
    theta = 2.0 * math.atan2(s, w)
    return [x / s * theta, y / s * theta, z / s * theta]


def rpy_from_mat(m):
    sy = math.sqrt(m[0][0] ** 2 + m[1][0] ** 2)
    if sy > 1e-9:
        return [math.atan2(m[2][1], m[2][2]),
                math.atan2(-m[2][0], sy),
                math.atan2(m[1][0], m[0][0])]
    return [math.atan2(-m[1][2], m[1][1]), math.atan2(-m[2][0], sy), 0.0]


def tf_mul(a, b):
    (ra, pa), (rb, pb) = a, b
    r = [[sum(ra[i][k] * rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    p = [pa[i] + sum(ra[i][k] * pb[k] for k in range(3)) for i in range(3)]
    return (r, p)


def tf_inv(a):
    r, p = a
    rt = [[r[j][i] for j in range(3)] for i in range(3)]
    return (rt, [-sum(rt[i][k] * p[k] for k in range(3)) for i in range(3)])


# --------------------------------------------------------------------------


class TcpCalibrate(Node):
    def __init__(self):
        super().__init__("tcp_calibrate")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ee_link", "tool0")
        self.declare_parameter("pendant_frame", "base")
        self.base_frame = self.get_parameter("base_frame").value
        self.ee_link = self.get_parameter("ee_link").value
        self.pendant_frame = self.get_parameter("pendant_frame").value

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def lookup(self, target, source, timeout=10.0):
        deadline = time.time() + timeout
        last = None
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                t = self.buffer.lookup_transform(target, source, rclpy.time.Time())
                q = (t.transform.rotation.x, t.transform.rotation.y,
                     t.transform.rotation.z, t.transform.rotation.w)
                return (mat_from_quat(q),
                        [t.transform.translation.x,
                         t.transform.translation.y,
                         t.transform.translation.z])
            except TransformException as e:
                last = e
        raise RuntimeError(f"tf lookup {target}->{source} failed: {last}")


def main():
    argv = [a for a in sys.argv[1:] if a != "--ros-args"]
    nums = []
    for a in argv:
        try:
            nums.append(float(a))
        except ValueError:
            pass
    if len(nums) < 6:
        print(__doc__)
        print("error: need 6 numbers: X_mm Y_mm Z_mm RX RY RZ")
        return 1

    x_mm, y_mm, z_mm, rx, ry, rz = nums[:6]

    rclpy.init()
    node = TcpCalibrate()
    try:
        t_base_flange = node.lookup(node.base_frame, node.ee_link)
        t_base_pendant = node.lookup(node.base_frame, node.pendant_frame)

        # pendant reading as a transform in the pendant frame
        t_pendant_tcp = (mat_from_rotvec([rx, ry, rz]),
                         [x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0])

        # TCP expressed in base_frame
        t_base_tcp = tf_mul(t_base_pendant, t_pendant_tcp)

        # what we want: flange -> TCP
        t_flange_tcp = tf_mul(tf_inv(t_base_flange), t_base_tcp)

        r, p = t_flange_tcp
        rv = rotvec_from_mat(r)
        rpy = rpy_from_mat(r)
        angle = math.sqrt(sum(v * v for v in rv))

        print()
        print(f"pendant frame            : {node.pendant_frame}")
        print(f"flange link              : {node.ee_link}")
        print(f"planning frame           : {node.base_frame}")
        print()
        print("implied {} -> TCP".format(node.ee_link))
        print("  tcp_xyz    (m)   : [{:.5f}, {:.5f}, {:.5f}]".format(*p))
        print("  tcp_xyz    (mm)  : [{:.2f}, {:.2f}, {:.2f}]".format(
            p[0] * 1000.0, p[1] * 1000.0, p[2] * 1000.0))
        print("  tcp_rotvec (rad) : [{:.5f}, {:.5f}, {:.5f}]".format(*rv))
        print("  tcp_rpy    (rad) : [{:.5f}, {:.5f}, {:.5f}]".format(*rpy))
        print("  rotation magnitude: {:.5f} rad = {:.2f} deg".format(
            angle, math.degrees(angle)))
        print()
        if angle < math.radians(1.0):
            print("-> rotation is negligible, use tcp_rotvec:=[0.0, 0.0, 0.0]")
        else:
            print("-> non-trivial rotation. Repeat at another pose; only trust it")
            print("   if the numbers match to within a degree or so.")
        print()
        print("ros2 run <pkg> ur_mover.py --ros-args \\")
        print("  -p pose_frame:={} \\".format(node.pendant_frame))
        print("  -p tcp_xyz:=\"[{:.5f}, {:.5f}, {:.5f}]\" \\".format(*p))
        print("  -p tcp_rotvec:=\"[{:.5f}, {:.5f}, {:.5f}]\"".format(*rv))
        print()
    except RuntimeError as e:
        print(f"error: {e}")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())