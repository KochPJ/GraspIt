#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import numpy as np
import pyrealsense2 as rs
import time
import threading
import queue

DEFAULT_CONFIG_PATH = 'src/config.yaml'

class RealSenseRGBDRawNode(Node):
    def __init__(self):
        super().__init__('rs_rgbd_raw_publisher')

        # Parameter und YAML
        self.declare_parameter('config_path', DEFAULT_CONFIG_PATH)
        config_path = self.get_parameter('config_path').get_parameter_value().string_value
        cfg = self.load_config(config_path)

        ns = cfg.get('camera', {}).get('namespace', 'robi1')
        cam = cfg.get('camera', {}).get('camera_name', 'rsd405')
        color_profile = cfg.get('rgb_camera', {}).get('color_profile', '848,480,30')
        depth_profile = cfg.get('depth_module', {}).get('depth_profile', '848,480,30')

        self.width, self.height, self.fps = self.parse_profile(color_profile)
        d_w, d_h, d_fps = self.parse_profile(depth_profile)
        self.width = int(self.width); self.height = int(self.height); self.fps = int(self.fps)

        self.serial = cfg.get('camera', {}).get('serial', None)

        # Topics
        self.topic_color = f'/{ns}/{cam}/color/image_raw'
        self.topic_depth = f'/{ns}/{cam}/depth/image_raw'
        self.topic_color_info = f'/{ns}/{cam}/color/camera_info'
        self.topic_depth_info = f'/{ns}/{cam}/depth/camera_info'

        # QoS
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=3  # etwas kleiner, reduziert Backpressure
        )
        self.pub_color = self.create_publisher(Image, self.topic_color, sensor_qos)
        self.pub_depth = self.create_publisher(Image, self.topic_depth, sensor_qos)
        self.pub_color_info = self.create_publisher(CameraInfo, self.topic_color_info, 10)
        self.pub_depth_info = self.create_publisher(CameraInfo, self.topic_depth_info, 10)

        self.bridge = CvBridge()

        # RealSense init
        self.pipeline = rs.pipeline()
        self.config = rs.config()

        if self.serial:
            self.get_logger().info(f'Trying to connect to RealSense with serial {self.serial}')
            self.config.enable_device(self.serial)
        else:
            ctx = rs.context()
            devices = ctx.query_devices()
            if len(devices) == 0:
                raise RuntimeError('No RealSense devices found')
            dev = devices[0]
            self.serial = dev.get_info(rs.camera_info.serial_number)
            self.get_logger().info(f'Using discovered RealSense serial {self.serial}')
            self.config.enable_device(self.serial)

        self.config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        self.config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)

        self.profile = self.pipeline.start(self.config)
        self.align = rs.align(rs.stream.color)

        self.color_intrinsics, self.depth_intrinsics = self._get_intrinsics()
        self.color_frame_id = f'{cam}_color_optical_frame'
        self.depth_frame_id = self.color_frame_id  # aligned

        self.color_info_msg = self._make_camera_info(self.color_intrinsics, self.color_frame_id)
        self.depth_info_msg = self._make_camera_info(self.depth_intrinsics, self.depth_frame_id)

        # Queues und Threads
        self.q_frames = queue.Queue(maxsize=2)
        self.q_msgs = queue.Queue(maxsize=2)
        self.stop_event = threading.Event()

        self.t_capture = threading.Thread(target=self._capture_loop, name='rs_capture', daemon=True)
        self.t_convert = threading.Thread(target=self._convert_loop, name='rs_convert', daemon=True)
        self.t_capture.start()
        self.t_convert.start()

        # Timer bleibt, aber macht nur noch Publish
        self.timer = self.create_timer(1.0 / self.fps, self._publish_timer)

        # optionale, gedrosselte Performance-Logs
        self.last_perf_log = time.time()

        self.get_logger().info(f'Publishing raw RGB+aligned depth at {self.width}x{self.height}@{self.fps} from serial {self.serial}')
        self.get_logger().info(f'Color topic: {self.topic_color}, Depth topic: {self.topic_depth}')

    # YAML bleibt
    def load_config(self, path):
        if not os.path.exists(path):
            self.get_logger().warn(f'Config file not found at {path}, using defaults')
            return {}
        try:
            with open(path, 'r') as f:
                cfg = yaml.safe_load(f)
            return cfg if cfg else {}
        except Exception as e:
            self.get_logger().warn(f'Failed to load config: {e}, using defaults')
            return {}

    def parse_profile(self, profile_str):
        try:
            w, h, fps = profile_str.split(',')
            return int(w), int(h), int(fps)
        except Exception:
            return 848, 480, 30

    def _get_intrinsics(self):
        color_stream = self.profile.get_stream(rs.stream.color).as_video_stream_profile()
        depth_stream = self.profile.get_stream(rs.stream.depth).as_video_stream_profile()
        return color_stream.get_intrinsics(), depth_stream.get_intrinsics()

    def _make_camera_info(self, intr, frame_id):
        msg = CameraInfo()
        msg.width = intr.width
        msg.height = intr.height
        msg.distortion_model = 'plumb_bob'
        msg.d = list(intr.coeffs)
        msg.k = [intr.fx, 0.0, intr.ppx, 0.0, intr.fy, intr.ppy, 0.0, 0.0, 1.0]
        msg.r = [1.0,0.0,0.0, 0.0,1.0,0.0, 0.0,0.0,1.0]
        msg.p = [intr.fx,0.0,intr.ppx,0.0, 0.0,intr.fy,intr.ppy,0.0, 0.0,0.0,1.0,0.0]
        msg.header.frame_id = frame_id
        return msg

    # Neuer Capture-Thread
    def _capture_loop(self):
        interval = 1.0 / self.fps
        while not self.stop_event.is_set():
            t0 = time.time()
            try:
                frames = self.pipeline.wait_for_frames(timeout_ms=int(1000 / self.fps))
                frames = self.align.process(frames)
                depth_frame = frames.get_depth_frame()
                color_frame = frames.get_color_frame()
                if not depth_frame or not color_frame:
                    continue
                self._queue_put_drop_old(self.q_frames, (depth_frame, color_frame))
            except Exception as e:
                self.get_logger().warn(f'Frame wait/capture failed: {e}')
            dt = time.time() - t0
            if dt < interval:
                time.sleep(interval - dt)

    # Neuer Convert-Thread
    def _convert_loop(self):
        while not self.stop_event.is_set():
            try:
                depth_frame, color_frame = self.q_frames.get(timeout=0.1)
            except queue.Empty:
                continue
            # numpy Views (keine Kopie)
            depth_image = np.asanyarray(depth_frame.get_data())   # uint16
            color_image = np.asanyarray(color_frame.get_data())   # uint8 BGR
            # zu ROS Messages (macht Kopie, unvermeidbar)
            try:
                color_msg = self.bridge.cv2_to_imgmsg(color_image, encoding='bgr8')
                depth_msg = self.bridge.cv2_to_imgmsg(depth_image, encoding='16UC1')
            except Exception as e:
                self.get_logger().warn(f'CvBridge failed: {e}')
                continue
            self._queue_put_drop_old(self.q_msgs, (color_msg, depth_msg))

    # Bestehender Timer, jetzt nur Publish
    def _publish_timer(self):
        try:
            color_msg, depth_msg = self.q_msgs.get_nowait()
        except queue.Empty:
            return

        stamp = self.get_clock().now().to_msg()
        color_msg.header.stamp = stamp
        depth_msg.header.stamp = stamp
        color_msg.header.frame_id = self.color_frame_id
        depth_msg.header.frame_id = self.depth_frame_id

        self.pub_color.publish(color_msg)
        self.pub_depth.publish(depth_msg)

        # CameraInfo mit gleichem Stamp
        ci = self.color_info_msg
        di = self.depth_info_msg
        ci.header.stamp = stamp
        di.header.stamp = stamp
        ci.header.frame_id = self.color_frame_id
        di.header.frame_id = self.depth_frame_id
        self.pub_color_info.publish(ci)
        self.pub_depth_info.publish(di)

        # Gedrosseltes Logging
        now = time.time()
        if now - self.last_perf_log > 2.0:
            self.last_perf_log = now
            # Optional: kurze Info, ohne Mittelwert-Listen
            self.get_logger().debug('Published frame batch')

    def _queue_put_drop_old(self, q, item):
        try:
            q.put_nowait(item)
        except queue.Full:
            try:
                q.get_nowait()
            except queue.Empty:
                pass
            try:
                q.put_nowait(item)
            except queue.Full:
                pass

    def destroy_node(self):
        self.stop_event.set()
        try:
            self.pipeline.stop()
        except Exception:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = RealSenseRGBDRawNode()
    try:
        rclpy.spin(node)  # Timer bleibt aktiv
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()