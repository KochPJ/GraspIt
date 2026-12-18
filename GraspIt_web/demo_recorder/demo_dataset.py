"""One demonstration as a ROS 2 bag, in the form Demo-Aufnahme (Real) records them on the real cell:

    bag_<YYYYMMDD_HHMMSS>/      UTC, as the recorder service names them
        metadata.yaml, bag_<...>_0.db3     the bag (ros_bag.py)
        grasp.json                         which grasp it is

The real cell's topics, types, encodings and frames:

    <camera>/color/image_raw/compressed    CompressedImage  JPEG, quality 95
    <camera>/depth/image_raw/compressed    CompressedImage  16 bit PNG, mm, 0 without a reading
    <camera>/color/camera_info, <camera>/depth/camera_info   CameraInfo, both the same
    /joint_states                          JointState       the arm's joints
    /tcp_pose_broadcaster/pose             PoseStamped      the TCP in `base`
    /robotiq_gripper/position              Float32          0 .. 255 (gripper_position)
    /Robotiq2FGripperRobotInputMsg         Robotiq2FGripperRobotInput
    /tf                                    TFMessage        base -> tool0_controller; the arm's links
    /tf_static                             TFMessage        once: the fixed frames, the cameras
    /recording_stage                       String           no messages: no stages in the simulation

<camera> is the real camera's, as its file in cameras/ names it ("topic"; real_camera.ros_topics).
`base` is the UR controller's: base_link turned by 180 degrees about z. tool0_controller is tool0
moved along its z to the TCP, not turned with the gripper, as the pendant's TCP is set. The TCP is
the simulated gripper's, between its fingertips (tcp_offset, 145 mm - the real one's is at 151.8).

Beyond that, below /sim, what only a simulation knows:

    /sim/joint_target                      JointState       where the arm was sent in that step
    /sim/tcp_target                        PoseStamped      the TCP that puts it at, in `base`
    /sim/finger_joints                     JointState       the gripper's finger joints
    /sim/object_pose                       PoseStamped      the object grasped, in `base`
    /sim<camera>/target_mask/compressed    CompressedImage  PNG, 255 on the object grasped

The images come at --record_hz, everything else at every physics step (60 Hz, the real arm's joints
at 500 Hz), all stamped with the simulation's time from the episode's start, which is the time of
recording: an image and the state it shows have the same stamp. A step's state is what the robot had
before that step's target was applied. The image's depth is 0 outside DEPTH_RANGE_MM, as the real
cameras' node leaves it out. The images have no lens distortion (camera_info: d is 0), the joints
no effort.

grasp.json has the keys of a real recording's (registrierung: calib_api._bag_info), null for what a
simulation has not, and under "sim" the episode's description (scene, setup, object, graspsim's
grasp, the cameras - the first one is the main camera -, settings, with --textures each object's).

Episodes until 2026-12-16 (versions 1 to 3) were HDF5 files: demo_hdf5.py still reads them.

numpy and Pillow; nothing of Isaac Sim and no ROS.
"""

from __future__ import annotations

import datetime
import io
import json
import math
import os
import shutil
from typing import Dict, List, NamedTuple, Optional, Sequence, Tuple

import numpy as np
from PIL import Image

import demo_plan
import ros_bag

FORMAT = "graspit-demo"
VERSION = demo_plan.EPISODE_VERSION
GRASP_JSON = "grasp.json"
GRASP_JSON_SCHEMA = 1

JOINT_STATES = "/joint_states"
TCP_POSE = "/tcp_pose_broadcaster/pose"
GRIPPER_POSITION = "/robotiq_gripper/position"
GRIPPER_STATUS = "/Robotiq2FGripperRobotInputMsg"
TF = "/tf"
TF_STATIC = "/tf_static"
STAGE = "/recording_stage"
JOINT_TARGET = "/sim/joint_target"
TCP_TARGET = "/sim/tcp_target"
FINGER_JOINTS = "/sim/finger_joints"
OBJECT_POSE = "/sim/object_pose"
_TOPICS = {
    JOINT_STATES: "sensor_msgs/msg/JointState",
    TCP_POSE: "geometry_msgs/msg/PoseStamped",
    GRIPPER_POSITION: "std_msgs/msg/Float32",
    GRIPPER_STATUS: "robotiq_hand_e_gripper_interfaces/msg/Robotiq2FGripperRobotInput",
    TF: "tf2_msgs/msg/TFMessage",
    TF_STATIC: "tf2_msgs/msg/TFMessage",
    STAGE: "std_msgs/msg/String",
    JOINT_TARGET: "sensor_msgs/msg/JointState",
    TCP_TARGET: "geometry_msgs/msg/PoseStamped",
    FINGER_JOINTS: "sensor_msgs/msg/JointState",
    OBJECT_POSE: "geometry_msgs/msg/PoseStamped",
}
_IMAGE = "sensor_msgs/msg/CompressedImage"
_CAMERA_INFO = "sensor_msgs/msg/CameraInfo"
TCP_FRAME = "tool0_controller"

# As the real cameras' node has it (realsense: main_multicam.py)
JPEG_QUALITY = 95
DEPTH_RANGE_MM = (50, 5000)
# PNG's compression, 0 .. 9: higher ones take longer than a recorded step's rendering
PNG_LEVEL = 3

# The Hand-E's position: 3 fully open, 230 closed. Measured on 2026-12-16 against the same grasps
# in the simulation: 73 at 33.7 mm between the fingertips (here 34.6), 213 at 3.2 mm (here 3.7).
POSITION_OPEN = 3
POSITION_CLOSED = 230
# Robotiq's gOBJ: still moving, stopped by an object while closing, at the position asked for
MOVING, CLOSED_ON_OBJECT, AT_POSITION = 0, 2, 3
# Slower than this the fingers stand still [m/s]
FINGERS_STILL = 0.002


# ---- depth --------------------------------------------------------------------------------------

def depth_mm(depth: np.ndarray) -> np.ndarray:
    """Depth [m] as uint16 millimetres, 0 where nothing was hit or outside DEPTH_RANGE_MM."""
    mm = np.where(np.isfinite(depth) & (depth > 0), np.round(depth * 1000.0), 0.0)
    near, far = DEPTH_RANGE_MM
    mm[(mm < near) | (mm > far)] = 0
    return mm.astype(np.uint16)


# Depth in colour - the page's camera preview and its episode view alike: a turbo-like ramp from
# near (red) to far (blue). Its scale ends at most at DEPTH_SCALE_LIMIT times a fixed camera's
# distance to its target, on the hand (no target) at HAND_DEPTH_LIMIT [m]: it covers the scene,
# not the ground out to the horizon.
DEPTH_RAMP = np.array(
    [[122, 4, 3], [229, 74, 21], [251, 185, 56], [164, 252, 60], [26, 228, 182], [62, 155, 254], [48, 18, 59]],
    dtype=np.float32,
)
DEPTH_SCALE_LIMIT = 2.0
HAND_DEPTH_LIMIT = 1.5


def depth_colors(depth: np.ndarray, near: float, far: float, log: bool = False) -> np.ndarray:
    """Depth [m] colour-coded from `near` to `far` (beyond them their colour) - with `log` on a
    logarithmic scale, which spreads a hand camera's near centimetres as well as the metres
    behind - (..., 3) uint8; nothing hit (not finite, or 0) black."""
    valid = np.isfinite(depth) & (depth > 0)
    out = np.zeros((*depth.shape, 3), dtype=np.uint8)
    if log:
        near = max(near, 1e-3)
        t = np.log(np.clip(depth[valid], near, max(far, near * 1.01)) / near) / np.log(max(far, near * 1.01) / near)
    else:
        t = np.clip((depth[valid] - near) / max(far - near, 1e-6), 0.0, 1.0)
    t = t * (len(DEPTH_RAMP) - 1)
    out[valid] = np.stack(
        [np.interp(t, np.arange(len(DEPTH_RAMP)), DEPTH_RAMP[:, c]) for c in range(3)], axis=-1
    ).astype(np.uint8)
    return out


# ---- poses: 4x4 matrices here, position and quaternion in the messages ---------------------------

def matrix(position: Sequence[float], wxyz: Sequence[float]) -> np.ndarray:
    """A pose as a 4x4 matrix."""
    w, x, y, z = np.asarray(wxyz, dtype=float) / np.linalg.norm(wxyz)
    out = np.eye(4)
    out[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    out[:3, 3] = position
    return out


def quaternion(rotation: np.ndarray) -> np.ndarray:
    """A rotation matrix as w, x, y, z (w >= 0)."""
    m = np.asarray(rotation, dtype=float)[:3, :3]
    # The largest of the four first: the others divided by it stay accurate
    squares = np.array([
        1 + m[0, 0] + m[1, 1] + m[2, 2], 1 + m[0, 0] - m[1, 1] - m[2, 2],
        1 - m[0, 0] + m[1, 1] - m[2, 2], 1 - m[0, 0] - m[1, 1] + m[2, 2],
    ])
    k = int(np.argmax(squares))
    q = [
        [squares[0], m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]],
        [m[2, 1] - m[1, 2], squares[1], m[0, 1] + m[1, 0], m[0, 2] + m[2, 0]],
        [m[0, 2] - m[2, 0], m[0, 1] + m[1, 0], squares[2], m[1, 2] + m[2, 1]],
        [m[1, 0] - m[0, 1], m[0, 2] + m[2, 0], m[1, 2] + m[2, 1], squares[3]],
    ][k]
    q = np.array(q) / (2 * math.sqrt(squares[k]))
    return -q if q[0] < 0 else q


def about_z(degrees: float) -> np.ndarray:
    a = math.radians(degrees)
    out = np.eye(4)
    out[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return out


def rotvec_pose(pose: np.ndarray) -> List[float]:
    """x, y, z, rx, ry, rz - as the pendant and grasp.json have poses."""
    w, *v = quaternion(pose)
    sine = float(np.linalg.norm(v))
    angle = 2 * math.atan2(sine, w)
    factor = angle / sine if sine > 1e-12 else 2.0
    return [round(float(p), 6) for p in (*pose[:3, 3], *(c * factor for c in v))]


def _vector(position) -> dict:
    return dict(zip("xyz", (float(v) for v in position)))


def _quaternion(rotation) -> dict:
    return dict(zip("wxyz", (float(v) for v in quaternion(rotation))))


def _pose_matrix(position: dict, orientation: dict) -> np.ndarray:
    return matrix([position[k] for k in "xyz"], [orientation[k] for k in "wxyz"])


def _row(pose: np.ndarray) -> np.ndarray:
    """x, y, z, qw, qx, qy, qz - as the page takes poses."""
    return np.concatenate([pose[:3, 3], quaternion(pose)])


# ---- writing ------------------------------------------------------------------------------------

class CameraFrame(NamedTuple):
    """One camera's frame of a recorded step: its name, colour image, depth [m] and the target
    object's mask."""
    name: str
    rgb: np.ndarray
    depth: np.ndarray
    mask: np.ndarray


class CameraTopic(NamedTuple):
    """Where a camera's images go and what its camera_info says."""
    name: str
    topic: str
    frame_id: str
    resolution: Tuple[int, int]
    intrinsics: np.ndarray


# A transform: the frame it is in, the frame it places, its pose there (4x4)
Transform = Tuple[str, str, np.ndarray]


class State(NamedTuple):
    """The robot and the object at a physics step, and what the robot was told in it. Poses are
    4x4, in the frame `base`."""
    joint_positions: Sequence[float]      # the arm's, in EpisodeWriter's `joints`' order
    joint_velocities: Sequence[float]
    links: List[Transform]                # the arm's links, each in the one before it
    tcp: np.ndarray
    finger_positions: Sequence[float]     # in `fingers`' order
    finger_velocities: Sequence[float]
    gripper_width: float                  # between the fingertips [m]
    object_pose: np.ndarray
    joint_target: Sequence[float]
    tcp_target: np.ndarray
    closed: bool                          # told to close


def gripper_position(width: float, open_width: float) -> int:
    """The Hand-E's position at `width` between its fingertips, `open_width` fully open."""
    share = 1.0 - min(max(width / open_width, 0.0), 1.0)
    return round(POSITION_OPEN + share * (POSITION_CLOSED - POSITION_OPEN))


def gripper_status(state: State, open_width: float) -> dict:
    """The status the Hand-E's driver would report."""
    if not state.closed:
        detected = AT_POSITION
    elif (max(abs(float(v)) for v in state.finger_velocities) > FINGERS_STILL
          or state.gripper_width > open_width - 0.001):
        # Still closing - or told to just now, the fingers not under way yet
        detected = MOVING
    else:
        detected = CLOSED_ON_OBJECT if state.gripper_width > 0.0005 else AT_POSITION
    return {"g_act": 1, "g_gto": 1, "g_sta": 3, "g_obj": detected, "g_flt": 0,
            "g_pr": 255 if state.closed else 0, "g_po": gripper_position(state.gripper_width, open_width),
            "g_cu": 0}


def _png(image: np.ndarray) -> bytes:
    buffer = io.BytesIO()
    Image.fromarray(image).save(buffer, format="PNG", compress_level=PNG_LEVEL)
    return buffer.getvalue()


def _jpeg(image: np.ndarray) -> bytes:
    buffer = io.BytesIO()
    Image.fromarray(image).save(buffer, format="JPEG", quality=JPEG_QUALITY)
    return buffer.getvalue()


def mask_topic(topic: str) -> str:
    return f"/sim{topic}/target_mask/compressed"


class EpisodeWriter:
    """Writes one episode into a hidden folder of `directory`, step by step; save() gives it its
    name (self.name), discard() removes it - a failed demonstration leaves nothing behind.

    `base`: the frame of the poses. `joints`, `fingers`: the joints' names, the arm's in
    /joint_states' order. `static`: the transforms that stay (/tf_static), the cameras' included.
    `open_width`: between the fingertips of the open gripper [m]."""

    def __init__(self, directory: str, cameras: List[CameraTopic], base: str, joints: Sequence[str],
                 fingers: Sequence[str], static: List[Transform], open_width: float):
        started = datetime.datetime.now(datetime.timezone.utc)
        self.directory = directory
        self.name = demo_plan.bag_name(directory, started)
        self.tmp = os.path.join(directory, demo_plan.unfinished_name(self.name))
        self.start = int(started.timestamp() * 1e6) * 1000
        self.recorded_at = started.strftime("%Y-%m-%dT%H:%M:%S")
        self.cameras = {camera.name: camera for camera in cameras}
        self.base = base
        self.joints = list(joints)
        self.fingers = list(fingers)
        self.open_width = open_width
        # Recorded steps: those with images
        self.steps = 0
        self.bag = ros_bag.Writer(self.tmp, self.name)
        for camera in cameras:
            for kind in ("color", "depth"):
                self.bag.topic(f"{camera.topic}/{kind}/image_raw/compressed", _IMAGE)
                self.bag.topic(f"{camera.topic}/{kind}/camera_info", _CAMERA_INFO)
            self.bag.topic(mask_topic(camera.topic), _IMAGE)
        for topic, kind in _TOPICS.items():
            self.bag.topic(topic, kind)
        self.bag.write(TF_STATIC, self.start, self._transforms(self.start, static))

    def _header(self, stamp: int, frame_id: str) -> dict:
        return {"stamp": {"sec": stamp // 10**9, "nanosec": stamp % 10**9}, "frame_id": frame_id}

    def _transforms(self, stamp: int, transforms: List[Transform]) -> dict:
        return {"transforms": [
            {"header": self._header(stamp, parent), "child_frame_id": child,
             "transform": {"translation": _vector(pose[:3, 3]), "rotation": _quaternion(pose)}}
            for parent, child, pose in transforms
        ]}

    def _pose(self, stamp: int, pose: np.ndarray) -> dict:
        return {"header": self._header(stamp, self.base),
                "pose": {"position": _vector(pose[:3, 3]), "orientation": _quaternion(pose)}}

    def _joints(self, stamp: int, names: List[str], positions, velocities=()) -> dict:
        # The real driver's frame_id. No effort: an empty list, as the message defines it
        return {"header": self._header(stamp, "base_link"), "name": names,
                "position": [float(v) for v in positions], "velocity": [float(v) for v in velocities],
                "effort": []}

    def _stamp(self, time: float) -> int:
        return self.start + round(time * 1e9)

    def state(self, time: float, state: State) -> None:
        """A physics step, `time` seconds into the episode."""
        stamp = self._stamp(time)
        write = self.bag.write
        write(JOINT_STATES, stamp, self._joints(stamp, self.joints, state.joint_positions, state.joint_velocities))
        write(TCP_POSE, stamp, self._pose(stamp, state.tcp))
        write(TF, stamp, self._transforms(stamp, [(self.base, TCP_FRAME, state.tcp)]))
        write(TF, stamp, self._transforms(stamp, state.links))
        status = gripper_status(state, self.open_width)
        write(GRIPPER_STATUS, stamp, status)
        write(GRIPPER_POSITION, stamp, {"data": float(status["g_po"])})
        write(JOINT_TARGET, stamp, self._joints(stamp, self.joints, state.joint_target))
        write(TCP_TARGET, stamp, self._pose(stamp, state.tcp_target))
        write(FINGER_JOINTS, stamp, self._joints(stamp, self.fingers, state.finger_positions, state.finger_velocities))
        write(OBJECT_POSE, stamp, self._pose(stamp, state.object_pose))

    def images(self, time: float, frames: List[CameraFrame]) -> None:
        """A recorded step: every camera's frame, of the same physics step as a state()."""
        if [frame.name for frame in frames] != list(self.cameras):
            raise ValueError(f"Kameras {[f.name for f in frames]} statt {list(self.cameras)}")
        stamp = self._stamp(time)
        for frame in frames:
            camera = self.cameras[frame.name]
            header = self._header(stamp, camera.frame_id)
            for topic, kind, data in (
                (f"{camera.topic}/color/image_raw/compressed", "jpeg", _jpeg(frame.rgb)),
                (f"{camera.topic}/depth/image_raw/compressed", "png", _png(depth_mm(frame.depth))),
                (mask_topic(camera.topic), "png", _png(frame.mask.astype(np.uint8) * 255)),
            ):
                self.bag.write(topic, stamp, {"header": header, "format": kind, "data": data})
            info = self._camera_info(header, camera)
            self.bag.write(f"{camera.topic}/color/camera_info", stamp, info)
            self.bag.write(f"{camera.topic}/depth/camera_info", stamp, info)
        self.steps += 1

    @staticmethod
    def _camera_info(header: dict, camera: CameraTopic) -> dict:
        k = np.asarray(camera.intrinsics, dtype=float)
        width, height = camera.resolution
        return {
            "header": header, "height": height, "width": width, "distortion_model": "plumb_bob",
            "d": [0.0] * 5, "k": k.ravel().tolist(), "r": np.eye(3).ravel().tolist(),
            "p": np.hstack([k, np.zeros((3, 1))]).ravel().tolist(), "binning_x": 0, "binning_y": 0,
            "roi": {"x_offset": 0, "y_offset": 0, "height": 0, "width": 0, "do_rectify": False},
        }

    def save(self, grasp: dict, meta: dict) -> None:
        """The episode finished: grasp.json with `grasp` (grasp_info) and, under "sim", `meta`."""
        info = {**grasp, "recorded_at": self.recorded_at, "sim": {"format": FORMAT, "version": VERSION, **meta}}
        self.bag.close()
        with open(os.path.join(self.tmp, GRASP_JSON), "w") as f:
            json.dump(info, f, indent=2)
        for name in os.listdir(self.tmp):
            demo_plan.chown(os.path.join(self.tmp, name))
        demo_plan.chown(self.tmp)
        os.rename(self.tmp, os.path.join(self.directory, self.name))

    def discard(self) -> None:
        try:
            self.bag.abandon()
        finally:
            shutil.rmtree(self.tmp, ignore_errors=True)


def grasp_info(meta: dict, flange: np.ndarray, tcp_offset: Sequence[float], tcp_yaw: float) -> dict:
    """grasp.json's keys as a real recording has them: the grasp `flange` (4x4, in `base`) drives to
    and its TCP, there turned with the gripper - y is the direction the fingers close."""
    turned = about_z(tcp_yaw)
    turned[:3, 3] = tcp_offset
    files = meta.get("graspsim_files") or {}
    return {
        "schema": GRASP_JSON_SCHEMA,
        "task": meta.get("setup"),
        "file": os.path.join(files.get("directory") or "", files.get("dataset") or ""),
        "object": meta.get("object_index"),
        "name": meta.get("object"),
        # Its rank in the pendant export (--grasp_order pendant)
        "rank": meta.get("pendant_rank"),
        "result": "gegriffen",
        "tcp_pose": rotvec_pose(flange @ turned),
        "flange_pose": rotvec_pose(flange),
        "tcp_override": rotvec_pose(turned),
        # The real arm's travel plane above the objects
        "clearance_m": None,
        "plane_flange_z_m": None,
    }


# ---- reading ------------------------------------------------------------------------------------

class Episode:
    """A recorded episode, read only (a context manager): its description (meta), and its values
    and images by recorded step, poses in the robot's base frame (base_link) as x, y, z, qw, qx, qy,
    qz. PermissionError for a bag that is not one of these."""

    def __init__(self, path: str):
        try:
            with open(os.path.join(path, GRASP_JSON)) as f:
                self.meta = json.load(f).get("sim") or {}
        except (OSError, ValueError, AttributeError):
            self.meta = {}
        if self.meta.get("format") != FORMAT:
            raise PermissionError(f"{path} ist keine Episode des demo_recorders.")
        self.version = int(self.meta.get("version", 0))
        self._topics = {c["name"]: c for c in self.meta["cameras"]}
        self.cameras = list(self._topics)
        self.bag = ros_bag.Reader(path)
        self.stamps = self.bag.stamps(f"{self._camera('')['topic']}/color/image_raw/compressed")
        self.steps = len(self.stamps)
        self._static = self._entries(self.bag.messages(TF_STATIC))
        self._trees: Dict[int, Dict[str, Tuple[str, np.ndarray]]] = {}

    def __enter__(self) -> "Episode":
        return self

    def __exit__(self, *_exc) -> None:
        self.bag.db.close()

    def _camera(self, name: str) -> dict:
        """A camera's description - without a name the main camera's."""
        if not name:
            return self._topics[self.cameras[0]]
        if name not in self._topics:
            raise ValueError(f"Kamera {name} gibt es in der Episode nicht ({', '.join(self.cameras)})")
        return self._topics[name]

    def _at(self, topic: str, step: int) -> dict:
        """A topic's message of a recorded step."""
        return self.bag.at(topic, self.stamps[step])[0]

    # -- images

    def size(self, camera: str = "") -> Tuple[int, int]:
        """(height, width) of a camera's images."""
        width, height = self._camera(camera)["resolution"]
        return height, width

    def _image(self, topic: str, step: int) -> bytes:
        if not 0 <= step < self.steps:
            raise ValueError(f"Schritt {step} gibt es nicht (0 bis {self.steps - 1}).")
        return self._at(topic, step)["data"]

    def jpeg(self, step: int, camera: str = "") -> bytes:
        """The colour image as it was recorded."""
        return self._image(f"{self._camera(camera)['topic']}/color/image_raw/compressed", step)

    def rgb(self, step: int, camera: str = "") -> np.ndarray:
        return np.asarray(Image.open(io.BytesIO(self.jpeg(step, camera))).convert("RGB"))

    def depth(self, step: int, camera: str = "") -> np.ndarray:
        """In mm, 0 without a reading."""
        data = self._image(f"{self._camera(camera)['topic']}/depth/image_raw/compressed", step)
        return np.asarray(Image.open(io.BytesIO(data))).astype(np.uint16)

    def mask(self, step: int, camera: str = "") -> np.ndarray:
        data = self._image(mask_topic(self._camera(camera)["topic"]), step)
        return np.asarray(Image.open(io.BytesIO(data))) > 0

    # -- poses

    @staticmethod
    def _entries(messages) -> Dict[str, Tuple[str, np.ndarray]]:
        """The transforms of /tf messages: frame -> (the frame it is in, its pose there)."""
        return {
            t["child_frame_id"]: (t["header"]["frame_id"],
                                  _pose_matrix(t["transform"]["translation"], t["transform"]["rotation"]))
            for _stamp, message in messages for t in message["transforms"]
        }

    def _place(self, step: int, frame: str) -> np.ndarray:
        """A frame's pose in the robot's base frame."""
        root = self.meta["ros"]["root"]
        if step not in self._trees:
            stamp = self.stamps[step]
            moving = self._entries((stamp, message) for message in self.bag.at(TF, stamp))
            self._trees[step] = {**self._static, **moving}
        tree = self._trees[step]
        pose = np.eye(4)
        while frame != root:
            frame, local = tree[frame]
            pose = local @ pose
        return pose

    def camera_pose(self, step: int, camera: str = "") -> np.ndarray:
        """A camera's optical frame (OpenCV axes)."""
        return _row(self._place(step, self._camera(camera)["frame_id"]))

    def camera_poses(self, camera: str = "") -> np.ndarray:
        """(T, 7): camera_pose at every recorded step."""
        return np.stack([self.camera_pose(step, camera) for step in range(self.steps)])

    # -- values

    def _last_before_next(self, topic: str) -> List[dict]:
        """Per recorded step the topic's last message before the next recorded step (for the last
        one, the episode's): the action of step t is the target the arm has at step t+1."""
        out, step = [None] * self.steps, 0
        for stamp, message in self.bag.messages(topic):
            while step + 1 < self.steps and stamp >= self.stamps[step + 1]:
                step += 1
            out[step] = message
        return out

    def _at_steps(self, topic: str) -> List[dict]:
        return [self._at(topic, step) for step in range(self.steps)]

    def values(self) -> Dict[str, np.ndarray]:
        """The episode's values by recorded step:

            time (T,) seconds; obs/joint_pos, obs/joint_vel (T, J) meta's joint_names, fingers too;
            obs/gripper_width (T,) [m]; obs/tcp_pose (T, 7), its y the direction the fingers close;
            obs/object_pose, obs/camera_pose (T, 7), the main camera's; action/joint_pos (T, A)
            meta's arm_joint_names, action/tcp_pose (T, 7), action/gripper (T,) 0 open, 1 close"""
        meta = self.meta
        names, arm, fingers = meta["joint_names"], meta["arm_joint_names"], meta["finger_joint_names"]
        turn = about_z(meta["tcp_yaw"])
        base = self._place(0, meta["ros"]["base"])

        def joints(message: dict, key: str) -> Dict[str, float]:
            return dict(zip(message["name"], message[key]))

        def pose(message: dict) -> np.ndarray:
            return base @ _pose_matrix(message["pose"]["position"], message["pose"]["orientation"])

        states = list(zip(self._at_steps(JOINT_STATES), self._at_steps(FINGER_JOINTS)))
        both = {key: [{**joints(a, key), **joints(f, key)} for a, f in states] for key in ("position", "velocity")}
        targets = [joints(m, "position") for m in self._last_before_next(JOINT_TARGET)]
        return {
            "time": np.array([(stamp - self.stamps[0]) / 1e9 for stamp in self.stamps]),
            "obs/joint_pos": np.array([[row[n] for n in names] for row in both["position"]]),
            "obs/joint_vel": np.array([[row[n] for n in names] for row in both["velocity"]]),
            "obs/gripper_width": np.array(
                [meta["gripper_width_zero"] + sum(row[n] for n in fingers) for row in both["position"]]),
            "obs/tcp_pose": np.stack([_row(self._place(t, TCP_FRAME) @ turn) for t in range(self.steps)]),
            "obs/object_pose": np.stack([_row(pose(m)) for m in self._at_steps(OBJECT_POSE)]),
            "obs/camera_pose": self.camera_poses(),
            "action/joint_pos": np.array([[row[n] for n in arm] for row in targets]),
            "action/tcp_pose": np.stack([_row(pose(m) @ turn) for m in self._last_before_next(TCP_TARGET)]),
            "action/gripper": np.array(
                [int(m["g_pr"] > 0) for m in self._last_before_next(GRIPPER_STATUS)], dtype=np.uint8),
        }
