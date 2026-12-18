#!/usr/bin/env python3
"""The calibrated camera poses on /tf_static, from calib_data/camera_calibration.json.

One transform per camera, parent_frame -> child_frame as the file has them: the flange cameras in
tool0, the static one in base. The child frames are the frame_id of the cameras' images. The recorder
writes /tf_static into every bag, and with it the calibration in force.

The file is looked at every few seconds: a new calibration is sent without a restart. A file that
cannot be read leaves the poses sent before as they are.

Runs as it is (docker-compose.yml, camera_tf), no colcon. The realsense container cannot send this
itself: its image has no tf2_msgs.
"""
import json
import math
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

POLL_S = 2.0
# A quaternion further from length 1 than this is a broken file, not rounding.
QUAT_TOLERANCE = 1e-3


def load_transforms(path: Path):
    """[(parent, child, translation m, quaternion xyzw)] - raises ValueError/KeyError/OSError."""
    cameras = json.loads(path.read_text())['cameras']
    result = []
    for name, camera in cameras.items():
        t = [float(v) for v in camera['translation_m']]
        q = [float(v) for v in camera['quat_xyzw']]
        norm = math.sqrt(sum(v * v for v in q))
        if len(t) != 3 or len(q) != 4 or not all(map(math.isfinite, t + q)) \
                or abs(norm - 1.0) > QUAT_TOLERANCE:
            raise ValueError(f'{name}: translation_m / quat_xyzw is not a pose')
        result.append((camera['parent_frame'], camera['child_frame'], t, [v / norm for v in q]))
    if not result:
        raise ValueError('no cameras in it')
    return result


class CameraTf(Node):
    def __init__(self, path: Path):
        super().__init__('camera_tf')
        self.path = path
        self.seen = None        # the file's mtime last looked at, also if it was unreadable
        self.broadcaster = StaticTransformBroadcaster(self)
        self.check()
        self.create_timer(POLL_S, self.check)

    def check(self):
        try:
            mtime = self.path.stat().st_mtime_ns
        except OSError:
            mtime = 0
        if mtime == self.seen:
            return
        self.seen = mtime
        try:
            transforms = load_transforms(self.path)
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
            self.get_logger().error(f'{self.path}: {type(e).__name__}: {e} - poses not updated')
            return
        stamp = self.get_clock().now().to_msg()
        messages = []
        for parent, child, t, q in transforms:
            m = TransformStamped()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, parent, child
            m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = t
            r = m.transform.rotation
            r.x, r.y, r.z, r.w = q
            messages.append(m)
            self.get_logger().info(f'{parent} -> {child}: {[round(v * 1000, 1) for v in t]} mm')
        self.broadcaster.sendTransform(messages)


def main():
    rclpy.init()
    node = CameraTf(Path(sys.argv[1]))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
