#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Multi-camera RealSense publisher using multiprocessing.
Each camera runs in its own process, identified by serial number,
and publishes to isolated ROS topics with its own MJPEG stream port.

Usage (two cameras):
    ros2 run <pkg> rs_rgbd_multi \
        --ros-args \
        -p cameras:='[{serial: "123456789", ns: "robi1", cam: "front", port: 8000},
                      {serial: "987654321", ns: "robi1", cam: "rear",  port: 8001}]' \
        -p config_path:=src/config.yaml

Or edit CAMERA_CONFIGS at the bottom of this file directly.

Cameras come and go: a camera that is not plugged in when this starts, or that is
unplugged later, is (re)started as soon as it is there again - no container restart
(CameraSupervisor). The container needs the host's /dev bound in live for that, not
only /dev/bus/usb: librealsense uses the kernel's /dev/video* and /dev/media* nodes,
and a newly plugged camera gets new ones.

Two extras for the calibration-capture tab, both configured by environment and
both independent of the camera's crop:

    PREVIEW_WIDTH=640   also publish the FULL sensor frame, scaled to this width,
                        on /<ns>/<cam>/preview/image_raw/compressed - so a live view
                        shows what a snapshot will contain. 0 or unset: off.
    SNAPSHOT_DIR=/path  serve /<ns>/<cam>/snapshot (std_srvs/Trigger): wait for a
                        fresh frame, write it uncropped and lossless (color PNG,
                        aligned raw z16 depth PNG) into this directory, and answer
                        with a JSON message naming the files plus the intrinsics.
                        Unset: no service.
"""
import json

import os
import sys
import yaml
import time
import queue
import threading
import multiprocessing as mp

import cv2
import numpy as np
import pyrealsense2 as rs
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import CompressedImage, CameraInfo
from std_srvs.srv import Trigger
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    from cam_info_pub import CameraInfoPublisher
except ImportError:
    CameraInfoPublisher = None  # optional ? only needed in main process

DEFAULT_CONFIG_PATH = 'src/config.yaml'

# A snapshot skips this many frames after the request: the frame waiting in the pipeline
# when the call arrives may have been exposed before it, i.e. while the arm was still
# settling. Two frames are ~130 ms at 15 fps.
SNAPSHOT_SKIP_FRAMES = 2
SNAPSHOT_TIMEOUT_S = 5.0
PREVIEW_JPEG_QUALITY = 80

# A camera that sends no frame for this long counts as gone (unplugged, or hung): its process
# ends, and the main process starts it again once the camera is there (CameraSupervisor).
CAMERA_LOST_S = 5.0
# How a camera process ends when it cannot go on - the supervisor says which in the log.
EXIT_START_FAILED = 2
EXIT_CAMERA_LOST = 3


# ---------------------------------------------------------------------------
# MJPEG server (unchanged from original)
# ---------------------------------------------------------------------------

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
            return
        self.send_error(404, "Not Found")

    def log_message(self, fmt, *args):
        return  # silence HTTP logs


class MJPEGServer:
    def __init__(self, host="0.0.0.0", port=8000, page_title="Live Stream"):
        self.broadcaster = FrameBroadcaster()
        handler = type("MJPEGHandler", (_MJPEGHandler,), {})
        handler.broadcaster = self.broadcaster
        handler.page_title = page_title
        self._httpd = ThreadingHTTPServer((host, port), handler)
        self._thread = threading.Thread(
            target=self._httpd.serve_forever, name="mjpeg_http", daemon=True
        )
        self._thread.start()

    def update(self, jpeg_bytes: bytes):
        self.broadcaster.update(jpeg_bytes)

    def close(self):
        try:
            self._httpd.shutdown()
        except Exception:
            pass
        self.broadcaster.close()


# ---------------------------------------------------------------------------
# Per-camera ROS node
# ---------------------------------------------------------------------------

class RealSenseRGBDRawNode(Node):
    """
    Single-camera publisher node.  All camera identity and framing comes from
    `cam_cfg`:
        {
            'serial':      '123456789',      # required
            'ns':          'robi1',
            'cam':         'rsd405',
            'port':        8000,             # MJPEG HTTP port (0 = disabled)
            'crop_region': '0,0,448,448',    # x0,y0,w,h; omit for the full frame
            'crop_size':   448,              # centered NxN, ignored if crop_region set
            'resize':      '224,224',        # w,h applied after the crop
        }
    The framing keys are all optional; see _resolve_crop for their precedence.
    Global settings (resolution, fps, compression) are loaded from config.yaml.
    """

    def __init__(self, cam_cfg: dict, global_cfg: dict):
        serial = cam_cfg['serial']
        ns     = cam_cfg.get('ns',  'robi1')
        cam    = cam_cfg.get('cam', 'rsd405')
        port   = int(cam_cfg.get('port', 8000))

        # node name must be unique per process ? serial makes it so
        super().__init__(f'rs_rgbd_{serial}')

        color_profile = (
            cam_cfg.get('color_profile') or
            global_cfg.get('rgb_camera', {}).get('color_profile', '848,480,30')
        )
        depth_profile = (
            cam_cfg.get('depth_profile') or
            global_cfg.get('depth_module', {}).get('depth_profile', '848,480,30')
        )
        self.color_compression_rate = int(
            global_cfg.get('rgb_camera', {}).get('color_compression_rate', '95')
        )

        color_w, color_h, color_fps = self._parse_profile(color_profile)
        depth_w, depth_h, depth_fps = self._parse_profile(depth_profile)

        self.width, self.height, self.fps = color_w, color_h, color_fps
        self.frame_timeout_ms = max(200, int(4000 / self.fps))

        # Topics — unique per ns/cam pair. These publish CompressedImage, so the
        # names must carry the image_transport `/compressed` suffix: consumers
        # (data_acquisition's api_server, rosbag replay, rqt) resolve the base
        # name `.../image_raw` as sensor_msgs/Image and will not bind to a
        # CompressedImage publisher sitting on it.
        self.topic_color      = f'/{ns}/{cam}/color/image_raw/compressed'
        self.topic_depth      = f'/{ns}/{cam}/depth/image_raw/compressed'
        self.topic_color_info = f'/{ns}/{cam}/color/camera_info'
        self.topic_depth_info = f'/{ns}/{cam}/depth/camera_info'

        # Per-camera output geometry. A wrist camera and an overhead camera rarely
        # want the same window out of the same 1280x720 sensor, so the crop is part
        # of cam_cfg rather than one constant shared by every camera:
        #
        #   'crop_region': 'x0,y0,w,h'   explicit window, or 'full' for no crop
        #   'crop_size':   N             centered NxN window (shorthand)
        #   'resize':      'w,h'         applied after the crop; omit for none
        #
        # With neither crop key set the full sensor frame is published. There is
        # deliberately no implicit default crop: a camera that is silently handed a
        # centered 448x448 window it never asked for is a bug that shows up as a
        # mysteriously narrow field of view, far from this file.
        self.crop_x0, self.crop_y0, self.crop_w, self.crop_h = self._resolve_crop(
            cam_cfg, self.width, self.height, self.get_logger(), serial)
        self.resize = self._parse_size(cam_cfg.get('resize'), 'resize')

        # What actually goes on the wire, after crop and optional resize. Used for
        # the CameraInfo geometry and the startup log line.
        if self.resize is not None:
            self.out_w, self.out_h = self.resize
        else:
            self.out_w, self.out_h = self.crop_w, self.crop_h


        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.pub_color      = self.create_publisher(CompressedImage, self.topic_color,      sensor_qos)
        self.pub_depth      = self.create_publisher(CompressedImage, self.topic_depth,      sensor_qos)
        self.pub_color_info = self.create_publisher(CameraInfo,      self.topic_color_info, 10)
        self.pub_depth_info = self.create_publisher(CameraInfo,      self.topic_depth_info, 10)

        # RealSense pipeline, locked to the given serial
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, color_w, color_h, rs.format.bgr8, color_fps)
        cfg.enable_stream(rs.stream.depth, depth_w, depth_h, rs.format.z16,  depth_fps)
        self.profile      = self.pipeline.start(cfg)
        self.depth_sensor = self.profile.get_device().first_depth_sensor()
        self.align        = rs.align(rs.stream.color)
        self._serial      = serial
        # The last frame that arrived (time.monotonic): CAMERA_LOST_S without one ends this process.
        self._last_frame  = time.monotonic()

        self.color_intrinsics, _  = self._get_intrinsics()
        self.color_frame_id = f'{cam}_color_optical_frame'
        self.depth_frame_id = self.color_frame_id  # aligned ? same frame

        self.color_info_msg = self._make_camera_info(self.color_intrinsics, self.color_frame_id)
        # The colour camera's as well: the depth published is aligned to it (self.align).
        self.depth_info_msg = self._make_camera_info(self.color_intrinsics, self.depth_frame_id)

        # MJPEG web stream
        self.stream_cam = port > 0
        if self.stream_cam:
            self.q_web = queue.Queue(maxsize=1)
            self.web   = MJPEGServer(host="0.0.0.0", port=port, page_title=f"{cam} RGB MJPEG")
            self._web_feeder_thread = threading.Thread(
                target=self._web_feeder, name=f"web_feeder_{serial}", daemon=True
            )
            self._web_feeder_thread.start()
            self.get_logger().info(f'[{serial}] MJPEG stream at http://0.0.0.0:{port}/')

        # Timing diagnostics
        self._times: list[float] = []

        self.timer = self.create_timer(1.0 / self.fps, self._capture_and_publish)

        # Full-frame preview (see the module docstring).
        self.preview_width = int(os.environ.get('PREVIEW_WIDTH', '0') or 0)
        self.pub_preview = None
        if self.preview_width > 0:
            self.topic_preview = f'/{ns}/{cam}/preview/image_raw/compressed'
            self.pub_preview = self.create_publisher(
                CompressedImage, self.topic_preview, sensor_qos)
            self.get_logger().info(
                f'[{serial}] Full-frame preview on {self.topic_preview} '
                f'({self.preview_width} px wide)')

        # Snapshot service (see the module docstring). Its own callback group: the callback
        # waits for _capture_and_publish to hand it a frame, which in the node's default
        # (mutually exclusive) group would never run.
        self.snapshot_dir = os.environ.get('SNAPSHOT_DIR', '').strip()
        self._snapshot_request = None
        self._cam_name = cam
        if self.snapshot_dir:
            self.create_service(
                Trigger, f'/{ns}/{cam}/snapshot', self._snapshot_cb,
                callback_group=MutuallyExclusiveCallbackGroup())
            self.get_logger().info(
                f'[{serial}] Snapshot service /{ns}/{cam}/snapshot -> {self.snapshot_dir}')

        # Spell out the whole geometry chain: with per-camera crops, "which camera
        # is publishing what size" is the first thing you need from the log.
        geom = (f'{self.width}x{self.height} '
                f'-> crop {self.crop_x0},{self.crop_y0} {self.crop_w}x{self.crop_h}')
        if self.resize is not None:
            geom += f' -> resize {self.out_w}x{self.out_h}'
        self.get_logger().info(
            f'[{serial}] Publishing {self.topic_color} + {self.topic_depth} '
            f'at {geom} @{self.fps}fps'
        )

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _parse_profile(profile_str):
        try:
            w, h, fps = profile_str.split(',')
            print(f"parsed into {w}, {h}, {fps}")
            return int(w), int(h), int(fps)
        except Exception:
            return 848, 480, 30

    @staticmethod
    def _parse_size(value, key):
        """'w,h' (or [w, h]) -> (w, h); None/'' -> None.

        A malformed value raises instead of falling back to a default: unlike the
        resolution profiles, there is no sane guess for what the operator meant,
        and silently publishing a differently-sized image than the config asks for
        is the kind of thing that is only noticed much later, in a trained policy.
        """
        if value is None or value == '':
            return None
        try:
            parts = value.split(',') if isinstance(value, str) else list(value)
            w, h = (int(str(p).strip()) for p in parts)
        except Exception:
            raise ValueError(f"{key} must be 'w,h', got {value!r}")
        if w <= 0 or h <= 0:
            raise ValueError(f'{key} must be positive, got {w}x{h}')
        return w, h

    @staticmethod
    def _resolve_crop(cam_cfg, frame_w, frame_h, logger=None, serial=''):
        """Work out the (x0, y0, w, h) crop window for one camera.

        Precedence: explicit 'crop_region', then the 'crop_size' shorthand, then
        no crop at all. A window that does not fit the frame is
        clamped and warned about rather than raising - unlike a typo'd string, an
        oversized crop still has an obvious intended meaning ("as much as you can
        give me"), and killing the camera process over it is worse than framing it
        slightly differently.
        """
        region = cam_cfg.get('crop_region')

        if region is not None and str(region).strip().lower() in ('full', 'none'):
            return 0, 0, frame_w, frame_h

        if region is not None:
            try:
                parts = region.split(',') if isinstance(region, str) else list(region)
                x0, y0, w, h = (int(str(p).strip()) for p in parts)
            except Exception:
                raise ValueError(
                    f"crop_region must be 'x0,y0,w,h' or 'full', got {region!r}")
            if w <= 0 or h <= 0:
                raise ValueError(f'crop_region width/height must be positive, got {w}x{h}')
        else:
            size = int(cam_cfg.get('crop_size', 0))
            if size <= 0:
                return 0, 0, frame_w, frame_h
            w = h = size
            x0 = (frame_w - w) // 2
            y0 = (frame_h - h) // 2

        # Clamp into the frame. Order matters: shrink w/h to what is available
        # first, then pull the origin back so the window cannot start off-frame.
        cx0 = max(0, min(x0, frame_w - 1))
        cy0 = max(0, min(y0, frame_h - 1))
        cw  = min(w, frame_w - cx0)
        ch  = min(h, frame_h - cy0)

        if (cx0, cy0, cw, ch) != (x0, y0, w, h) and logger is not None:
            logger.warn(
                f'[{serial}] crop {x0},{y0},{w}x{h} does not fit {frame_w}x{frame_h}; '
                f'clamped to {cx0},{cy0},{cw}x{ch}')
        return cx0, cy0, cw, ch

    def _get_intrinsics(self):
        color_stream = self.profile.get_stream(rs.stream.color).as_video_stream_profile()
        depth_stream = self.profile.get_stream(rs.stream.depth).as_video_stream_profile()
        return color_stream.get_intrinsics(), depth_stream.get_intrinsics()

    def _make_camera_info(self, intr, frame_id) -> CameraInfo:
        """Factory intrinsics transformed to describe the image actually published.

        The raw intrinsics describe the full sensor frame, but every consumer sees
        the cropped (and possibly resized) image. Cropping shifts the principal
        point by the crop origin and leaves the focal length alone; scaling
        multiplies both. Publishing the untransformed intrinsics next to a 448x448
        crop of a 1280x720 frame would put the principal point outside the image.
        """
        sx = self.out_w / float(self.crop_w)
        sy = self.out_h / float(self.crop_h)

        fx = intr.fx * sx
        fy = intr.fy * sy
        cx = (intr.ppx - self.crop_x0) * sx
        cy = (intr.ppy - self.crop_y0) * sy

        msg = CameraInfo()
        msg.width  = self.out_w
        msg.height = self.out_h
        msg.distortion_model = 'plumb_bob'
        msg.d = list(intr.coeffs)
        msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        msg.header.frame_id = frame_id
        return msg

    @staticmethod
    def _queue_put_drop_old(q, item):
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

    # ------------------------------------------------------------------
    # Web feeder thread
    # ------------------------------------------------------------------

    def _web_feeder(self):
        while rclpy.ok():
            try:
                jpeg_bytes = self.q_web.get(timeout=0.5)
            except queue.Empty:
                continue
            if jpeg_bytes is None:
                break
            self.web.update(jpeg_bytes)

    # ------------------------------------------------------------------
    # Main capture callback
    # ------------------------------------------------------------------

    def _capture_and_publish(self):
        t0 = time.time()
        try:
            # Budget several frame periods, not one. The timeout used to be
            # exactly 1000/fps (66 ms at 15 fps) - i.e. the timer fired and gave
            # the pipeline the length of a single frame interval to produce a
            # frame it had only just started on. Any USB jitter, and three D405s
            # sharing a bus produce plenty, blew the deadline, which is what
            # filled the log with "Frame didn't arrive within 66".
            frames = self.pipeline.wait_for_frames(timeout_ms=self.frame_timeout_ms)
        except Exception as e:
            self.get_logger().warn(f'Frame wait failed: {e}')
            silent = time.monotonic() - self._last_frame
            if silent > CAMERA_LOST_S:
                # Unplugged (or hung): this pipeline never gets it back - a replugged camera is a
                # new device. End the process; the supervisor starts a new one once it is there.
                self.get_logger().error(
                    f'[{self._serial}] no frame for {silent:.0f} s - camera gone? '
                    'Ending this camera process; it starts again once the camera is back.')
                os._exit(EXIT_CAMERA_LOST)
            return
        self._last_frame = time.monotonic()

        frames      = self.align.process(frames)
        stamp = self.get_clock().now().to_msg()
        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()
        
        if not depth_frame or not color_frame:
            return

        if self._snapshot_request is not None:
            self._serve_snapshot(color_frame, depth_frame, stamp)

        # Depth ? uint16 mm, clipped
        depth_image = (
            np.asanyarray(depth_frame.get_data())
            * self.depth_sensor.get_depth_scale()
            * 1000
        ).astype(np.uint16)
        depth_image[depth_image > 5000] = 0
        depth_image[depth_image < 50]   = 0

        color_image = np.asanyarray(color_frame.get_data())  # uint8 BGR

        if self.pub_preview is not None:
            self._publish_preview(color_image, stamp)

        x0, y0, cw, ch = self.crop_x0, self.crop_y0, self.crop_w, self.crop_h
        depth_image = depth_image[y0:y0 + ch, x0:x0 + cw]
        color_image = color_image[y0:y0 + ch, x0:x0 + cw]

        if self.resize is not None:
            # INTER_AREA for color when shrinking (proper averaging, no aliasing),
            # INTER_LINEAR when growing. Depth must use INTER_NEAREST either way:
            # interpolating uint16 millimetres invents surfaces that do not exist
            # at depth discontinuities, and blends the 0 "no reading" sentinel into
            # neighbouring pixels as if it were a real distance.
            color_interp = cv2.INTER_AREA if (self.out_w < cw or self.out_h < ch) \
                else cv2.INTER_LINEAR
            depth_image = cv2.resize(
                depth_image, (self.out_w, self.out_h), interpolation=cv2.INTER_NEAREST)
            color_image = cv2.resize(
                color_image, (self.out_w, self.out_h), interpolation=color_interp)


        # --- Depth (PNG) ---
        ok_png, buf_png = cv2.imencode('.png', depth_image)
        if ok_png:
            depth_msg             = CompressedImage()
            depth_msg.format      = 'png'
            depth_msg.data        = buf_png.tobytes()
            depth_msg.header.stamp    = stamp
            depth_msg.header.frame_id = self.depth_frame_id
            self.pub_depth.publish(depth_msg)

        # --- Color (JPEG) ---
        ok_jpg, buf_jpg = cv2.imencode(
            '.jpg', color_image, [cv2.IMWRITE_JPEG_QUALITY, self.color_compression_rate]
        )
        if ok_jpg:
            jpeg_bytes = buf_jpg.tobytes()

            if self.stream_cam:
                self._queue_put_drop_old(self.q_web, jpeg_bytes)

            color_msg             = CompressedImage()
            color_msg.format      = 'jpeg'
            color_msg.data        = jpeg_bytes
            color_msg.header.stamp    = stamp
            color_msg.header.frame_id = self.color_frame_id
            self.pub_color.publish(color_msg)

        # --- CameraInfo ---
        ci = self.color_info_msg
        di = self.depth_info_msg
        ci.header.stamp = di.header.stamp = stamp
        ci.header.frame_id = self.color_frame_id
        di.header.frame_id = self.depth_frame_id
        # Factory intrinsics, for the recordings (bags).
        self.pub_color_info.publish(ci)
        self.pub_depth_info.publish(di)

        # Timing log every 5 s
        self._times.append(time.time() - t0)
        if len(self._times) > self.fps * 5:
            mean = float(np.mean(self._times))
            self._times = self._times[int(self.fps):]
            self.get_logger().info(
                f'Frame loop fps={1/mean:.1f}  dt={mean*1000:.1f} ms'
            )

    # ------------------------------------------------------------------
    # Full-frame preview and snapshot (calibration capture)
    # ------------------------------------------------------------------

    def _publish_preview(self, color_image, stamp):
        h, w = color_image.shape[:2]
        if w > self.preview_width:
            size = (self.preview_width, max(1, round(h * self.preview_width / w)))
            color_image = cv2.resize(color_image, size, interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(
            '.jpg', color_image, [cv2.IMWRITE_JPEG_QUALITY, PREVIEW_JPEG_QUALITY])
        if not ok:
            return
        msg = CompressedImage()
        msg.format = 'jpeg'
        msg.data = buf.tobytes()
        msg.header.stamp = stamp
        msg.header.frame_id = self.color_frame_id
        self.pub_preview.publish(msg)

    def _serve_snapshot(self, color_frame, depth_frame, stamp):
        """Capture loop side: hand the waiting snapshot request a fresh, uncropped frame pair."""
        pending = self._snapshot_request
        if pending is None or pending['done'].is_set():
            return
        if pending['skip'] > 0:
            pending['skip'] -= 1
            return
        # Copies: the frame buffers belong to librealsense and get recycled.
        pending['color'] = np.asanyarray(color_frame.get_data()).copy()
        pending['depth'] = np.asanyarray(depth_frame.get_data()).copy()
        pending['stamp'] = stamp.sec + stamp.nanosec * 1e-9
        pending['done'].set()

    def _own_like_mount(self, path):
        """The container runs as root; give what it writes to whoever owns the bind mount."""
        try:
            st = os.stat(os.path.dirname(os.path.abspath(self.snapshot_dir)))
            os.chown(path, st.st_uid, st.st_gid)
        except OSError:
            pass

    def _snapshot_cb(self, request, response):
        pending = {'skip': SNAPSHOT_SKIP_FRAMES, 'done': threading.Event()}
        self._snapshot_request = pending
        try:
            got = pending['done'].wait(SNAPSHOT_TIMEOUT_S)
        finally:
            self._snapshot_request = None
        if not got:
            response.success = False
            response.message = f'no frame within {SNAPSHOT_TIMEOUT_S:.0f} s'
            return response

        base = os.path.join(self.snapshot_dir, f'{self._cam_name}_{time.time_ns()}')
        color_path, depth_path = base + '_color.png', base + '_depth.png'
        try:
            os.makedirs(self.snapshot_dir, exist_ok=True)
            self._own_like_mount(self.snapshot_dir)
            for path, image in ((color_path, pending['color']), (depth_path, pending['depth'])):
                if not cv2.imwrite(path, image):
                    raise OSError(f'cv2.imwrite failed for {path}')
                self._own_like_mount(path)
        except OSError as e:
            response.success = False
            response.message = f'could not write snapshot: {e}'
            return response

        intr = self.color_intrinsics
        response.success = True
        response.message = json.dumps({
            'color': color_path,
            'depth': depth_path,
            'stamp': pending['stamp'],
            'width': intr.width,
            'height': intr.height,
            'frame_id': self.color_frame_id,
            # Raw z16, aligned to color: metres = value * depth_scale_m.
            'depth_scale_m': float(self.depth_sensor.get_depth_scale()),
            'intrinsics': {
                'fx': intr.fx, 'fy': intr.fy, 'ppx': intr.ppx, 'ppy': intr.ppy,
                'model': str(intr.model), 'coeffs': list(intr.coeffs),
            },
        })
        return response

    # ------------------------------------------------------------------
    # Cleanup
    # ------------------------------------------------------------------

    def destroy_node(self):
        if self.stream_cam:
            try:
                self._queue_put_drop_old(self.q_web, None)
            except Exception:
                pass
            try:
                self.web.close()
            except Exception:
                pass
        try:
            self.pipeline.stop()
        except Exception:
            pass
        super().destroy_node()


# ---------------------------------------------------------------------------
# Per-process entry point
# ---------------------------------------------------------------------------

def _run_camera_process(cam_cfg: dict, global_cfg: dict, ros_args: list[str]):
    """
    Each camera runs rclpy independently in its own OS process.
    This avoids GIL contention and keeps RealSense USB context isolated.
    """
    rclpy.init(args=ros_args)
    executor = MultiThreadedExecutor()
    try:
        node = RealSenseRGBDRawNode(cam_cfg, global_cfg)
    except Exception as e:
        # Mostly "No device connected": the supervisor tries again (one line, no traceback).
        print(f"[{cam_cfg['serial']}] camera could not be started: {e}", flush=True)
        rclpy.shutdown()
        sys.exit(EXIT_START_FAILED)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---------------------------------------------------------------------------
# Config loading (done in the main process before forking)
# ---------------------------------------------------------------------------

def _load_global_config(path: str) -> dict:
    if not os.path.exists(path):
        print(f'[WARN] Config not found at {path}, using defaults', flush=True)
        return {}
    try:
        with open(path) as f:
            cfg = yaml.safe_load(f)
        return cfg if cfg else {}
    except Exception as e:
        print(f'[WARN] Failed to load config: {e}', flush=True)
        return {}


# ---------------------------------------------------------------------------
# Supervisor - keeps one process running per plugged-in camera
# ---------------------------------------------------------------------------

def _connected_serials():
    """The serials librealsense sees now, or None where it cannot tell (then: just try).

    A short-lived context of its own: it only enumerates, it opens no camera.
    """
    try:
        return {d.get_info(rs.camera_info.serial_number) for d in rs.context().query_devices()}
    except Exception as e:
        print(f'[WARN] Cannot list the cameras: {e}', flush=True)
        return None


def _reset_camera(serial) -> bool:
    """hardware_reset() the camera with this serial, if it is plugged in: it drops off the bus and
    comes back a few seconds later, as if replugged. For a camera that is there but sends no
    frames - a pipeline started on it again stays silent until then (seen with the D435)."""
    try:
        for dev in rs.context().query_devices():
            if dev.get_info(rs.camera_info.serial_number) == serial:
                dev.hardware_reset()
                return True
    except Exception as e:
        print(f'[{serial}] [WARN] hardware reset failed: {e}', flush=True)
    return False


class CameraSupervisor:
    """Starts each configured camera's process once the camera is plugged in, and again after
    it ended - the camera was missing at its start (EXIT_START_FAILED), was unplugged or hung
    (EXIT_CAMERA_LOST; a hung one, still plugged in, gets a hardware reset first), or the
    process crashed.

    A process that ends soon after its start waits longer each time before the next one
    (RETRY_S doubling up to RETRY_MAX_S), so a camera that is there but cannot be started (its
    port taken, a profile it does not offer) does not fill the log.
    """

    POLL_S = 2.0         # how often a missing camera is looked for
    STAGGER_S = 2.0      # between two starts, as before: cameras sharing a bus start one by one
    RESET_WAIT_S = 8.0   # after a hardware reset: the camera is off the bus for a few seconds
    RETRY_S = 5.0
    RETRY_MAX_S = 60.0
    STABLE_S = 30.0      # a process that ran this long counts as having worked: retry soon

    def __init__(self, camera_configs, global_cfg, ros_args):
        self._configs = camera_configs
        self._global_cfg = global_cfg
        self._ros_args = ros_args
        self._procs = {}       # serial -> (mp.Process, start time)
        self._not_before = {}  # serial -> monotonic time of the next try
        self._retry = {}       # serial -> next wait after a short-lived process
        self._missing = set()  # serials reported as not plugged in (said once, not every poll)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, name='camera_supervisor', daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=10)
        with self._lock:
            procs = [p for p, _ in self._procs.values()]
        for p in procs:
            if p.is_alive():
                p.terminate()
        for p in procs:
            p.join(timeout=5)
            if p.is_alive():
                p.kill()

    def _run(self):
        while not self._stop.is_set():
            try:
                self._check()
            except Exception as e:  # the supervisor itself must not die
                print(f'[WARN] Camera supervisor: {e}', flush=True)
            self._stop.wait(self.POLL_S)

    def _check(self):
        now = time.monotonic()
        due = []
        for cfg in self._configs:
            serial = cfg['serial']
            entry = self._procs.get(serial)
            if entry is not None:
                proc, started = entry
                if proc.is_alive():
                    continue
                self._ended(serial, proc, now - started)
            if now >= self._not_before.get(serial, 0.0):
                due.append(cfg)
        if not due:
            return
        connected = _connected_serials()
        for cfg in due:
            if self._stop.is_set():
                return
            serial = cfg['serial']
            if connected is not None and serial not in connected:
                if serial not in self._missing:
                    self._missing.add(serial)
                    print(f'[{serial}] not plugged in - starts as soon as it is there', flush=True)
                continue
            if serial in self._missing:
                self._missing.discard(serial)
                print(f'[{serial}] plugged in - starting', flush=True)
            proc = mp.Process(
                target=_run_camera_process,
                args=(cfg, self._global_cfg, self._ros_args),
                name=f'cam_{serial}',
                daemon=False,   # non-daemon so cleanup runs on Ctrl-C
            )
            proc.start()
            with self._lock:
                self._procs[serial] = (proc, time.monotonic())
            self._stop.wait(self.STAGGER_S)

    def _ended(self, serial, proc, ran_s):
        proc.join(timeout=1)
        with self._lock:
            del self._procs[serial]
        code = proc.exitcode
        why = {EXIT_START_FAILED: 'could not be started',
               EXIT_CAMERA_LOST: 'sent no more frames'}.get(code, f'process ended (exit {code})')
        if ran_s >= self.STABLE_S:
            wait = self.RETRY_S
            self._retry.pop(serial, None)
        else:
            wait = self._retry.get(serial, self.RETRY_S)
            self._retry[serial] = min(wait * 2, self.RETRY_MAX_S)
        # Silent but still plugged in: hung - reset it, or the next process gets no frames either.
        # (Unplugged, it is not found here, and replugging powers it up afresh anyway.)
        if code == EXIT_CAMERA_LOST and _reset_camera(serial):
            why += ' while still plugged in - hardware reset'
            wait = max(wait, self.RESET_WAIT_S)
        self._not_before[serial] = time.monotonic() + wait
        if code == EXIT_START_FAILED and serial in self._missing:
            return  # still not there: said so already
        print(f'[{serial}] {why} - next try in {wait:.0f} s', flush=True)


# ---------------------------------------------------------------------------
# Main ? starts one process per camera
# ---------------------------------------------------------------------------

# ?? Edit these two lists to match your hardware ??????????????????????????????
#
# Each dict defines one camera:
#   serial       ? RealSense serial number (string)
#   ns           ? ROS namespace
#   cam          ? camera name (used in topic and frame_id)
#   port         ? MJPEG HTTP port (set to 0 to disable the web stream)
#   crop_region  ? 'x0,y0,w,h' window out of the sensor frame. Optional: omit it
#                  (and crop_size) to publish the full frame uncropped. 'full' is
#                  accepted too, for saying so explicitly.
#   crop_size    ? N for a centered NxN window. Ignored when crop_region is set.
#   resize       ? 'w,h' applied after the crop. Optional; omit to publish the
#                  crop at its native size.
#
# The crop/resize keys are per camera on purpose - an overhead camera and a wrist
# camera see completely different scenes and rarely want the same window. Both the
# ROS topics and the MJPEG preview show the same cropped/resized image, and the
# CameraInfo intrinsics are transformed to match it.
#
# CAMERA_CONFIGS = [
#     {'serial': '419122270994', 'ns': 'robi1', 'cam': 'cam_419122270994', 'port': 8000},
#     {'serial': '230422272543', 'ns': 'robi1', 'cam': 'cam_230422272543',  'port': 8001},
# ]
#
# ns/cam are NOT free-form: together they form the topic name that
# data_acquisition subscribes to. Keep them in sync with DEFAULT_CAMERA_TOPICS in
# ros_ws/src/data_acquisition/data_acquisition/api_server.py, which expects
# /flange_camera/cam{45,33,01}/color/image_raw/compressed - cam<NN> being the last
# two digits of the serial. They used to be ns=robi1, cam=cam_<full serial>, which
# no consumer in this repo was listening for.

#DONT TOUCH THIS !!!!
# crop xywh
# resize wh
# MJPEG ports are 81xx, not 80xx (changed 2026-12-04): NVIDIA Omniverse Nucleus on this PC
# holds 8001 (thumbnails) and 8002 (tagging), and a camera whose port is taken crashes as a whole.
CAMERA_CONFIGS = [
    {'serial': '419122270994', 'ns': 'flange_camera', 'cam': 'cam_419122270994', 'port': 8101,
     'color_profile': '1280,720,15', 'depth_profile': '1280,720,15',
     'crop_region': '480,50,448,448'},
    # No crop keys: publishes the full 1280x720 frame.
    # {'serial': '135222070433', 'ns': 'top_camera', 'cam': 'cam_135222070433', 'port': 8002,
    #  'color_profile': '1280,720,15', 'depth_profile': '1280,720,15','crop_region': '0,0,1280,720', 'resize': '224,224'},
    # {'serial': '147122071536', 'ns': 'side_camera', 'cam': 'cam_147122071536', 'port': 8003,
    #       'color_profile': '1280,720,15', 'depth_profile': '1280,720,15','crop_region': '0,0,1280,720', 'resize': '224,224' },
    {'serial': '260322271196', 'ns': 'flange_camera', 'cam': 'cam_260322271196', 'port': 8104,
     'color_profile': '1280,720,15', 'depth_profile': '1280,720,15',
     'crop_region': '450,200,448,448'},
    # D435 overhead, added 2026-12-03. No crop keys: publishes the full 1280x720 frame.
    {'serial': '025222070412', 'ns': 'top_camera', 'cam': 'cam_025222070412', 'port': 8102,
     'color_profile': '1280,720,15', 'depth_profile': '1280,720,15'},
]

# Alireza Anomaly config
# CAMERA_CONFIGS = [
#     {'serial': '230422272745', 'ns': 'flange_camera', 'cam': 'cam_230422272745', 'port': 8001,
#      'color_profile': '1280,720,15', 'depth_profile': '1280,720,15',
#      'crop_region': '480,50,448,448'},
#     # No crop keys: publishes the full 1280x720 frame.
#     {'serial': '135222070433', 'ns': 'top_camera', 'cam': 'cam_135222070433', 'port': 8002,
#      'color_profile': '1280,720,15', 'depth_profile': '1280,720,15','crop_region': '320,240,1280,720'},
#     {'serial': '147122071536', 'ns': 'side_camera', 'cam': 'cam_147122071536', 'port': 8003,
#           'color_profile': '1280,720,15', 'depth_profile': '1280,720,15','crop_region': '0,0,1280,720', 'resize': '224,224' },
#     {'serial': '260322270301', 'ns': 'flange_camera', 'cam': 'cam_260322270301', 'port': 8004,
#      'color_profile': '1280,720,15', 'depth_profile': '1280,720,15',
#      'crop_region': '450,200,448,448'},
# ]


def main(args=None):
    # Parse config_path from CLI before handing argv to rclpy
    config_path = DEFAULT_CONFIG_PATH
    ros_args = sys.argv[1:] if args is None else list(args)
    for i, a in enumerate(ros_args):
        if a == '--ros-args':
            break
        if a.startswith('config_path:='):
            config_path = a.split(':=', 1)[1]

    global_cfg = _load_global_config(config_path)

    # Optionally override camera list from YAML
    yaml_cameras = global_cfg.get('cameras', None)
    camera_configs = yaml_cameras if yaml_cameras else CAMERA_CONFIGS

    if not camera_configs:
        print('[ERROR] No cameras configured. Edit CAMERA_CONFIGS or add a "cameras:" list to config.yaml.')
        sys.exit(1)

    print(f'Starting {len(camera_configs)} camera process(es):', flush=True)
    for c in camera_configs:
        print(f"  serial={c['serial']}  ns={c.get('ns','robi1')}  "
              f"cam={c.get('cam','rsd405')}  port={c.get('port',8000)}", flush=True)

    # One process per camera, kept running by the supervisor's thread.
    mp.set_start_method('spawn', force=True)   # 'spawn' is safest with USB/RealSense
    supervisor = CameraSupervisor(camera_configs, global_cfg, ros_args)
    supervisor.start()

    # Optionally run CameraInfoPublisher in the main process
    try:
        if CameraInfoPublisher is not None:
            rclpy.init(args=ros_args)
            cam_info_node = CameraInfoPublisher()
            executor = MultiThreadedExecutor()
            executor.add_node(cam_info_node)
            try:
                executor.spin()
            finally:
                cam_info_node.destroy_node()
                rclpy.shutdown()
        else:
            while True:
                time.sleep(3600)
    except KeyboardInterrupt:
        pass

    # Graceful shutdown
    print('\nShutting down camera processes?', flush=True)
    supervisor.stop()
    print('Done.', flush=True)


if __name__ == '__main__':
    main()
