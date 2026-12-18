#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
# from cv_bridge import CvBridge
import numpy as np
import pyrealsense2 as rs
import time
import cv2
from cam_info_pub import CameraInfoPublisher
import threading, queue
from rclpy.executors import MultiThreadedExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
DEFAULT_CONFIG_PATH = 'src/config.yaml'

class FrameBroadcaster:
    def __init__(self):
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._latest = None
        self._seq = 0
        self._closed = False

    def update(self, jpeg_bytes: bytes):
        with self._cond:
            self._latest = jpeg_bytes
            self._seq += 1
            self._cond.notify_all()

    def frames(self):
        last = -1
        while True:
            with self._cond:
                if self._closed:
                    break
                if self._seq == last:
                    self._cond.wait(timeout=1.0)
                    if self._closed:
                        break
                frame = self._latest
                last = self._seq
            if frame is None:
                continue
            yield frame

    def close(self):
        with self._cond:
            self._closed = True
            self._cond.notify_all()

class _MJPEGHandler(BaseHTTPRequestHandler):
    broadcaster = None
    page_title = "Live Stream"

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            html = f"""<!doctype html>
<html><head><title>{self.page_title}</title></head>
<body style="margin:0;background:#111;color:#ddd;">
<div style="display:flex;align-items:center;justify-content:center;height:100vh;">
    <img src="/stream" style="max-width:100%;max-height:100%;"/>
</div>
</body></html>"""
            self.wfile.write(html.encode("utf-8"))
            return

        if self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Age", "0")
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                for frame in self.broadcaster.frames():
                    self.wfile.write(b"--frame\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception:
                pass
            return

        self.send_error(404, "Not Found")

    def log_message(self, fmt, *args):
        # silence default HTTP server logs
        return

class MJPEGServer:
    def __init__(self, host="0.0.0.0", port=8000, page_title="Live Stream"):
        self.broadcaster = FrameBroadcaster()
        handler = type("MJPEGHandler", (_MJPEGHandler,), {})
        handler.broadcaster = self.broadcaster
        handler.page_title = page_title
        self._httpd = ThreadingHTTPServer((host, port), handler)
        self._thread = threading.Thread(target=self._httpd.serve_forever, name="mjpeg_http", daemon=True)
        self._thread.start()

    def update(self, jpeg_bytes: bytes):
        self.broadcaster.update(jpeg_bytes)

    def close(self):
        try:
            self._httpd.shutdown()
        except Exception:
            pass
        self.broadcaster.close()




class RealSenseRGBDRawNode(Node):
    def __init__(self, stream_cam=True):
        super().__init__('rs_rgbd_raw_publisher')

        # Parameters to override config path if needed
        self.declare_parameter('config_path', DEFAULT_CONFIG_PATH)
        config_path = self.get_parameter('config_path').get_parameter_value().string_value

        self.stream_cam = stream_cam

        cfg = self.load_config(config_path)

        ns = cfg.get('camera', {}).get('namespace', 'robi1')
        cam = cfg.get('camera', {}).get('camera_name', 'rsd405')
        # Profiles (width,height,fps)
        color_profile = cfg.get('rgb_camera', {}).get('color_profile', '848,480,30')
        depth_profile = cfg.get('depth_module', {}).get('depth_profile', '848,480,30')

        self.color_compression_rate = int(cfg.get('rgb_camera', {}).get('color_compression_rate', '95'))

        self.width, self.height, self.fps = self.parse_profile(color_profile)
        d_w, d_h, d_fps = self.parse_profile(depth_profile)
        # Ensure depth matches color for alignment
        self.width = int(self.width)
        self.height = int(self.height)
        self.fps = int(self.fps)

        print("width, hight", (self.width,self.height))

        # Centered crop applied to color/depth after alignment, before publish
        self.crop_size = 448
        self.crop_x0 = (self.width - self.crop_size) // 2
        self.crop_y0 = (self.height - self.crop_size) // 2

        # Optional serial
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
            depth=5
        )

        self.pub_color = self.create_publisher(CompressedImage, self.topic_color, sensor_qos)
        self.pub_depth = self.create_publisher(CompressedImage, self.topic_depth, sensor_qos)
        self.pub_color_info = self.create_publisher(CameraInfo, self.topic_color_info, 10)
        self.pub_depth_info = self.create_publisher(CameraInfo, self.topic_depth_info, 10)

        # self.bridge = CvBridge()

        # RealSense setup with optional serial
        self.pipeline = rs.pipeline()
        self.config = rs.config()

        if self.serial:
            self.get_logger().info(f'Trying to connect to RealSense with serial {self.serial}')
            self.config.enable_device(self.serial)
        else:
            # Discover devices; if none found, raise
            ctx = rs.context()
            devices = ctx.query_devices()
            if len(devices) == 0:
                raise RuntimeError('No RealSense devices found')
            # Optionally pick first; or choose based on product line
            dev = devices[0]
            self.serial = dev.get_info(rs.camera_info.serial_number)
            self.get_logger().info(f'Using discovered RealSense serial {self.serial}')
            self.config.enable_device(self.serial)

        # Enable streams
        self.config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        self.config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)

        # Start pipeline
        self.profile = self.pipeline.start(self.config)

        self.depth_sensor = self.profile.get_device().first_depth_sensor()


        # Enable alignment (depth -> color)
        self.align = rs.align(rs.stream.color)

        # Intrinsics and frame_ids
        self.color_intrinsics, self.depth_intrinsics = self._get_intrinsics()
        # Use camera_name in frame_id
        self.color_frame_id = f'{cam}_color_optical_frame'
        self.depth_frame_id = self.color_frame_id  # aligned to color

        # CameraInfo messages
        self.color_info_msg = self._make_camera_info(self.color_intrinsics, self.color_frame_id)
        self.depth_info_msg = self._make_camera_info(self.depth_intrinsics, self.depth_frame_id)

        # Timer
        self.timer = self.create_timer(1.0 / self.fps, self._capture_and_publish)
        self.times =[] 
        self.times_get =[] 
        self.times_align =[] 

        self.times_depth =[] 
        self.times_img =[] 
        self.times_np =[] 

        self.get_logger().info(f'Publishing raw RGB+aligned depth at {self.width}x{self.height}@{self.fps} from serial {self.serial}')
        self.get_logger().info(f'Color topic: {self.topic_color}, Depth topic: {self.topic_depth}')

        # web stream queue (1-slot, drop-old) + server + feeder thread
        if self.stream_cam:

            self.get_logger().info(f' publish Web stream') 

            print('!!!!!!!!!!!!!!!!!!!!')
            print('publish Web stream')
            print('!!!!!!!!!!!!!!!!!!!!')
            self.q_web = queue.Queue(maxsize=1)
            self.web = MJPEGServer(host="0.0.0.0", port=8000, page_title=f"{cam} RGB MJPEG")
            self._web_feeder_thread = threading.Thread(target=self._web_feeder, name="web_feeder", daemon=True)
            self._web_feeder_thread.start()
        else:
            self.get_logger().info(f' No Web stream') 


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

    def _web_feeder(self):
        while rclpy.ok():
            try:
                jpeg_bytes = self.q_web.get(timeout=0.5)
            except queue.Empty:
                continue
            if jpeg_bytes is None:
                break
            self.web.update(jpeg_bytes)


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
        # Expected "width,height,fps"
        try:
            w, h, fps = profile_str.split(',')
            return int(w), int(h), int(fps)
        except Exception:
            # Fallback to 848,480,30
            return 848, 480, 30

    def _get_intrinsics(self):
        color_stream = self.profile.get_stream(rs.stream.color).as_video_stream_profile()
        depth_stream = self.profile.get_stream(rs.stream.depth).as_video_stream_profile()
        color_intr = color_stream.get_intrinsics()
        depth_intr = depth_stream.get_intrinsics()
        return color_intr, depth_intr

    def _make_camera_info(self, intr, frame_id):
        # Principal point shifted to account for the centered crop applied
        # to the published image; focal length is unaffected by cropping.
        cx = intr.ppx - self.crop_x0
        cy = intr.ppy - self.crop_y0
        msg = CameraInfo()
        msg.width = self.crop_size
        msg.height = self.crop_size
        msg.distortion_model = 'plumb_bob'
        # intr.coeffs may have length up to 5
        msg.d = list(intr.coeffs)
        msg.k = [
            intr.fx, 0.0,       cx,
            0.0,       intr.fy, cy,
            0.0,       0.0,     1.0
        ]
        msg.r = [1.0,0.0,0.0,
                 0.0,1.0,0.0,
                 0.0,0.0,1.0]
        msg.p = [
            intr.fx, 0.0,       cx, 0.0,
            0.0,     intr.fy,   cy, 0.0,
            0.0,     0.0,       1.0,      0.0
        ]
        msg.header.frame_id = frame_id
        return msg

    def _capture_and_publish(self):
        t = time.time()
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=int(1000 / self.fps))
        except Exception as e:
            self.get_logger().warn(f'Frame wait failed: {e}')
            return
        self.times_get.append(time.time()-t)
        if len(self.times_get) > self.fps*5:
            mean = np.mean(self.times_get)
            self.times_get = self.times_get[int(self.fps):]
            self.get_logger().info(f' Get with fps={1/mean} and time eps={mean}') 
          
        frames = self.align.process(frames)

        self.times_align.append(time.time()-t)
        if len(self.times_align) > self.fps*5:
            mean = np.mean(self.times_align)
            self.times_align = self.times_align[int(self.fps):]
            self.get_logger().info(f' Align with fps={1/mean} and time eps={mean}') 

        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()
        if not depth_frame or not color_frame:
            return

        depth_image = np.asanyarray(depth_frame.get_data()) * self.depth_sensor.get_depth_scale() * 1000
        depth_image = np.array(depth_image, dtype=np.uint16)
        depth_image[depth_image>5000] = 0
        depth_image[depth_image<50] = 0
        color_image = np.asanyarray(color_frame.get_data())     # uint8 BGR

        # Centered crop to self.crop_size x self.crop_size
        y0, x0, cs = self.crop_y0, self.crop_x0, self.crop_size
        depth_image = depth_image[y0:y0 + cs, x0:x0 + cs]
        color_image = color_image[y0:y0 + cs, x0:x0 + cs]

        self.times_np.append(time.time()-t)
        if len(self.times_np) > self.fps*5:
            mean = np.mean(self.times_np)
            self.times_np = self.times_np[int(self.fps):]
            self.get_logger().info(f' NP with fps={1/mean} and time eps={mean}') 
            print(depth_image.shape, np.mean(depth_image[depth_image != 0]), self.depth_sensor.get_depth_scale())

        # Use ROS time now to synchronize both
        stamp = self.get_clock().now().to_msg()

        # Prepare and publish depth (aligned to color)
        #depth_msg = self.bridge.cv2_to_imgmsg(depth_image, encoding='16UC1')
        ok_png, buf_png = cv2.imencode('.png', depth_image)
        depth_msg = CompressedImage()
        depth_msg.format = 'png'
        depth_msg.data = buf_png.tobytes()
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = self.depth_frame_id
        self.pub_depth.publish(depth_msg)
        #depth_msg = Image()
        #depth_msg.header.stamp = stamp
        #depth_msg.header.frame_id = self.depth_frame_id
        #depth_msg.height = self.height
        #depth_msg.width = self.width
        #depth_msg.encoding = '16UC1'
        #depth_msg.is_bigendian = 0
        #depth_msg.step = self.width * 2
        #depth_msg.data = bytes(depth_frame.get_data())
        #self.pub_depth.publish(depth_msg)
        

        self.times_depth.append(time.time()-t)
        if len(self.times_depth) > self.fps*5:
            mean = np.mean(self.times_depth)
            self.times_depth = self.times_depth[int(self.fps):]
            self.get_logger().info(f' Depth with fps={1/mean} and time eps={mean}') 

        # Qualität 80–95 je nach Bandbreite/Qualitätsbedarf
        ok_jpg, buf_jpg = cv2.imencode('.jpg', color_image, [cv2.IMWRITE_JPEG_QUALITY, self.color_compression_rate])
            
        color_msg = CompressedImage()
        color_msg.format = 'jpeg'
        color_msg.data = buf_jpg.tobytes()

        if ok_jpg and self.stream_cam:
            #print('adding que')
            #self.get_logger().info(f' adding queue') 
            self._queue_put_drop_old(self.q_web, color_msg.data)

        # Prepare and publish color
        #color_msg = self.bridge.cv2_to_imgmsg(color_image, encoding='bgr8')
        color_msg.header.stamp = stamp
        color_msg.header.frame_id = self.color_frame_id
        self.pub_color.publish(color_msg)
        #color_msg = Image()
        #color_msg.header.stamp = stamp
        #color_msg.header.frame_id = self.color_frame_id
        #color_msg.height = self.height
        #color_msg.width = self.width
        #color_msg.encoding = 'rgb8'         # stelle den Stream in RealSense auf rs.format.rgb8
        #color_msg.is_bigendian = 0
        #color_msg.step = self.width * 3
        #color_msg.data = bytes(color_frame.get_data())  # direkten Buffer übernehmen
        #self.pub_color.publish(color_msg)

        self.times_img.append(time.time()-t)
        if len(self.times_img) > self.fps*5:
            mean = np.mean(self.times_img)
            self.times_img = self.times_img[int(self.fps):]
            self.get_logger().info(f' Image with fps={1/mean} and time eps={mean}') 

        # CameraInfo with same stamp
        ci = self.color_info_msg
        di = self.depth_info_msg
        ci.header.stamp = stamp
        di.header.stamp = stamp
        ci.header.frame_id = self.color_frame_id
        di.header.frame_id = self.depth_frame_id
        # oct 27, use seperate publisher instead that takes calibrated values that we did instead of factory calib
        #self.pub_color_info.publish(ci)
        #self.pub_depth_info.publish(di)
        self.times.append(time.time()-t)
        if len(self.times) > self.fps*5:
            mean = np.mean(self.times)
            self.times = self.times[int(self.fps):]
            self.get_logger().info(f'Published Frame with fps={1/mean} and time eps={mean}')   

    def destroy_node(self):
        # stop web feeder and server
        try:
            self._queue_put_drop_old(self.q_web, None)  # signal feeder to stop
        except Exception:
            pass
        try:
            self.web.close()
        except Exception:
            pass
        
        # stop camera
        try:
            self.pipeline.stop()
        except Exception:
            pass
        super().destroy_node()



def main(args=None):
    rclpy.init(args=args)
    exec = MultiThreadedExecutor()
    node = RealSenseRGBDRawNode()
    cam_info = CameraInfoPublisher()
    exec.add_node(node)
    exec.add_node(cam_info)
    try:
        #rclpy.spin(node)
        exec.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
