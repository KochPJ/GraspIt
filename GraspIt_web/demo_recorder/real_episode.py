"""The real cell's bags (Demo-Aufnahme (Real), written by the recorder service) for the page's episode
view: read only, with demo_dataset.Episode's methods, its frames and its units.

    <REAL_DEMOS_DIR>/<task>/bag_<YYYYMMDD_HHMMSS>[_fehlgriff | _abgebrochen]/
        metadata.yaml, bag_<...>_0.db3     the bag, its topics as in demo_dataset.py
        grasp.json                         which grasp it is - only with predefined grasp poses

What differs from a simulated episode:

- The cameras run on their own clocks. A step is a colour image of the main camera; every other image
  and value is the one nearest to it by the stamp in the message's header, when the image was taken and
  the pose was true - the messages themselves came up to 70 ms later. Only the gripper's status (10 Hz)
  has no header: its last one that had come.
- Where a camera on the hand was follows from the TCP (500 Hz), not from the arm's links in /tf (20 Hz):
  how far the TCP is from the flange - the pendant's TCP - is the same all along a bag and comes from
  one message that has both.
- The calibration is the bag's own (/tf_static, /camera_info, since 2026-12-11). Without it a camera has
  images but no pose, and no point cloud.
- Nothing measures the objects. They stand where the registration put them (_Scene), the one grasped
  moves with the TCP for as long as the gripper reports holding it: an assumption, not a recording.
- No target mask and no commanded joint positions.

numpy and Pillow; nothing of Isaac Sim and no ROS.
"""

from __future__ import annotations

import io
import json
import math
import os
import re
from bisect import bisect_right
from functools import lru_cache
from typing import Dict, List, NamedTuple, Optional, Sequence, Tuple

import numpy as np
from PIL import Image

import demo_dataset
import pendant_export
import real_camera
import robot_specs
import ros_bag
from demo_dataset import about_z, matrix

ROBOT = "ur5e"
ROS = robot_specs.ROBOTS[ROBOT].ros
TOOL = "tool0"
WRIST = ROS.links[-1]
ARM = tuple(name for name in robot_specs.ROBOTS[ROBOT].joint_names if name in ROS.joints)
IMAGE = "sensor_msgs/msg/CompressedImage"
COLOR = "/color/image_raw/compressed"
DEPTH = "/depth/image_raw/compressed"
# The fixed frames every UR has, for bags without /tf_static: `base` and base_link_inertia are base_link
# turned by 180 degrees about z, tool0 is wrist_3_link
_UR_FRAMES = {
    ROS.base: (ROS.root, about_z(180.0)),
    ROS.links[0]: (ROS.root, about_z(180.0)),
    TOOL: (WRIST, np.eye(4)),
}
# How the Hand-E is mounted on the real robot: its fingers close along tool0's x (grasp.json has it too)
FINGER_YAW = 90.0
# Messages belong together when their stamps are this close [ns]
SAME = 1_000_000
# A camera's image this far from the step shows another moment [ns]: none rather than that one
FAR = 500_000_000


class _Camera(NamedTuple):
    topic: str
    frame_id: str
    # Its images nearest to each step, as rows of the bag: None without one
    color: List[Optional[int]]
    depth: List[Optional[int]]
    size: Tuple[int, int]
    intrinsics: Optional[List[List[float]]]
    distortion: List[float]
    # (T, 4, 4) in base_link, None where the bag does not say
    poses: Optional[np.ndarray]


class _Bag(NamedTuple):
    """What is in a bag, by step."""
    stamps: List[int]
    cameras: Dict[str, _Camera]
    # (T, 4, 4) tool0_controller in base_link
    tcp: Optional[np.ndarray]
    # Flange to TCP [m], as the pendant had it
    tcp_offset: Optional[List[float]]
    joints: Optional[List[dict]]
    gripper: Optional[List[dict]]
    stages: List[dict]


# ---- the bag ------------------------------------------------------------------------------------

def _nearest(sent: Sequence[Tuple[int, int]], stamps: Sequence[int], limit: int) -> List[Optional[int]]:
    """For each stamp the row nearest to it (ros_bag.Reader.sent), None farther off than `limit`."""
    times = np.array([stamp for stamp, _row in sent], dtype=np.int64)
    out = []
    for stamp in stamps:
        i = int(np.argmin(np.abs(times - stamp))) if len(times) else -1
        out.append(sent[i][1] if i >= 0 and abs(int(times[i]) - stamp) <= limit else None)
    return out


def _filled(bag: ros_bag.Reader, kind: str) -> List[str]:
    """The bag's topics of that type that have messages."""
    return sorted(
        name for name, (number, type_) in bag.topics.items()
        if type_ == kind and bag.db.execute("SELECT 1 FROM messages WHERE topic_id = ? LIMIT 1", (number,)).fetchone())


def _known_cameras() -> Dict[str, real_camera.RealCamera]:
    """The files in cameras/ by the real camera's topic."""
    known = {}
    for file in real_camera.available():
        try:
            camera = real_camera.load(file)
        except ValueError:
            continue
        if camera.topic:
            known.setdefault(camera.topic, camera)
    return known


def _camera_topics(bag: ros_bag.Reader) -> List[str]:
    """Where the cameras' topics begin, the main camera first: those on the hand before the others, as
    their files in cameras/ are ordered, the unknown ones by name."""
    known = _known_cameras()
    topics = [name[:-len(COLOR)] for name in _filled(bag, IMAGE) if name.endswith(COLOR)]
    return sorted(topics, key=lambda topic: (
        not topic.startswith("/flange_camera/"), topic not in known, known[topic].file if topic in known else topic))


def _tcp(bag: ros_bag.Reader) -> Tuple[List[Tuple[int, int]], str]:
    """The TCP's messages (ros_bag.Reader.sent) and their topic: the pose broadcaster's, else /tf's."""
    if demo_dataset.TCP_POSE in bag.topics:
        sent = bag.sent(demo_dataset.TCP_POSE)
        if sent:
            return sent, demo_dataset.TCP_POSE
    if demo_dataset.TF in bag.topics:
        return bag.sent(demo_dataset.TF, demo_dataset.TCP_FRAME.encode()), demo_dataset.TF
    return [], ""


def _tcp_pose(bag: ros_bag.Reader, topic: str, row: int, base: np.ndarray) -> Optional[np.ndarray]:
    """The TCP in base_link."""
    message = bag.row(topic, row)
    if topic == demo_dataset.TCP_POSE:
        return base @ demo_dataset._pose_matrix(message["pose"]["position"], message["pose"]["orientation"])
    entry = demo_dataset.Episode._entries([(0, message)]).get(demo_dataset.TCP_FRAME)
    return base @ entry[1] if entry else None


def _climb(tree: Dict[str, Tuple[str, np.ndarray]], frame: str) -> Tuple[str, np.ndarray]:
    """The last frame above `frame` in the tree, and the frame's pose in it."""
    pose, seen = np.eye(4), set()
    while frame in tree and frame not in seen:
        seen.add(frame)
        if frame == ROS.root:      # its parent is `world`
            break
        frame, local = tree[frame]
        pose = local @ pose
    return frame, pose


def _tcp_in_wrist(bag: ros_bag.Reader, tree: dict, sent: list, topic: str, base: np.ndarray) -> Optional[np.ndarray]:
    """The TCP in the last link's frame, from the first /tf message with all of the arm's links and the
    TCP's message of the same moment."""
    if demo_dataset.TF not in bag.topics or not sent:
        return None
    times = np.array([stamp for stamp, _row in sent], dtype=np.int64)
    for stamp, row in bag.sent(demo_dataset.TF, WRIST.encode()):
        links = {**tree, **demo_dataset.Episode._entries([(0, bag.row(demo_dataset.TF, row))])}
        root, wrist = _climb(links, WRIST)
        i = int(np.argmin(np.abs(times - stamp)))
        if root != ROS.root or abs(int(times[i]) - stamp) > SAME:
            continue
        tcp = _tcp_pose(bag, topic, sent[i][1], base)
        if tcp is not None:
            return np.linalg.inv(wrist) @ tcp
    return None


def _gripper(bag: ros_bag.Reader, stamps: List[int]) -> Optional[List[dict]]:
    """Per step the gripper's last status that had come, as {position 0..255, closed, holding}. It holds
    something from where the fingers stopped on it until they are told to open or close all the way: in
    between they may move on, the object giving way."""
    if demo_dataset.GRIPPER_STATUS in bag.topics:
        states, holding = [], False
        for stamp, m in bag.messages(demo_dataset.GRIPPER_STATUS):
            closed = m["g_pr"] > 0
            holding = closed and (m["g_obj"] == demo_dataset.CLOSED_ON_OBJECT
                                  or holding and m["g_obj"] != demo_dataset.AT_POSITION)
            states.append((stamp, {"position": m["g_po"], "closed": closed, "holding": holding}))
    elif demo_dataset.GRIPPER_POSITION in bag.topics:
        states = [(stamp, {"position": m["data"], "closed": False, "holding": False})
                  for stamp, m in bag.messages(demo_dataset.GRIPPER_POSITION)]
    else:
        states = []
    if not states:
        return None
    came = [stamp for stamp, _state in states]
    return [states[max(0, bisect_right(came, stamp) - 1)][1] for stamp in stamps]


def _stages(bag: ros_bag.Reader, stamps: List[int]) -> List[dict]:
    """The stages clicked while it was recorded: [{time, stage}], the time by the steps' clock."""
    if demo_dataset.STAGE not in bag.topics:
        return []
    return [{"time": round((stamp - stamps[0]) / 1e9, 3), "stage": message["data"]}
            for stamp, message in bag.messages(demo_dataset.STAGE)]


@lru_cache(maxsize=32)
def _read(path: str, _version: int) -> _Bag:
    """A bag's contents by step. Kept: every image asked for needs to know its row."""
    with ros_bag.Reader(path) as bag:
        topics = _camera_topics(bag)
        if not topics:
            raise ValueError(f"In {os.path.basename(path)} ist kein Farbbild (…{COLOR}) – nichts zu zeigen.")
        color = {topic: bag.sent(topic + COLOR) for topic in topics}
        stamps = [stamp for stamp, _row in color[topics[0]]]

        tree = dict(_UR_FRAMES)
        if demo_dataset.TF_STATIC in bag.topics:
            tree.update(demo_dataset.Episode._entries(bag.messages(demo_dataset.TF_STATIC)))
        base = _climb(tree, ROS.base)[1]
        sent, tcp_topic = _tcp(bag)
        tcp = None
        if sent:
            poses = [_tcp_pose(bag, tcp_topic, row, base) for row in _nearest(sent, stamps, FAR) if row is not None]
            if len(poses) == len(stamps) and all(pose is not None for pose in poses):
                tcp = np.stack(poses)
        in_wrist = _tcp_in_wrist(bag, tree, sent, tcp_topic, base) if tcp is not None else None
        in_tool = np.linalg.inv(_climb(tree, TOOL)[1]) @ in_wrist if in_wrist is not None else None

        cameras = {}
        infos = set(_filled(bag, "sensor_msgs/msg/CameraInfo"))
        for topic in topics:
            first = bag.row(topic + COLOR, color[topic][0][1])
            frame_id = first["header"]["frame_id"]
            with Image.open(io.BytesIO(first["data"])) as image:
                width, height = image.size
            # Only where its pose is known: in the arm's last link or standing still
            root, local = _climb(tree, frame_id)
            if frame_id not in tree:
                poses = None
            elif root == ROS.root:
                poses = np.repeat(local[None], len(stamps), axis=0)
            elif root == WRIST and in_wrist is not None:
                poses = tcp @ (np.linalg.inv(in_wrist) @ local)
            else:
                poses = None
            info = next((bag.row(name, bag.sent(name)[0][1])
                         for name in (f"{topic}/color/camera_info", f"{topic}/depth/camera_info") if name in infos), None)
            usable = info is not None and (info["width"], info["height"]) == (width, height) and info["k"][0] > 0
            depth = bag.sent(topic + DEPTH) if topic + DEPTH in bag.topics else []
            cameras[topic.rsplit("/", 1)[-1]] = _Camera(
                topic=topic, frame_id=frame_id, size=(height, width),
                color=_nearest(color[topic], stamps, FAR), depth=_nearest(depth, stamps, FAR) if depth else [],
                intrinsics=np.reshape(info["k"], (3, 3)).tolist() if usable else None,
                distortion=list(info["d"]) if usable else [], poses=poses)

        joints = None
        if demo_dataset.JOINT_STATES in bag.topics:
            rows = _nearest(bag.sent(demo_dataset.JOINT_STATES), stamps, FAR)
            if all(row is not None for row in rows):
                joints = [bag.row(demo_dataset.JOINT_STATES, row) for row in rows]
        return _Bag(stamps, cameras, tcp, in_tool[:3, 3].round(5).tolist() if in_tool is not None else None, joints,
                    _gripper(bag, stamps), _stages(bag, stamps))


def gripper_width(position: float) -> float:
    """Between the Hand-E's fingertips at that position [m]: demo_dataset.gripper_position, turned round."""
    open_, closed = demo_dataset.POSITION_OPEN, demo_dataset.POSITION_CLOSED
    share = min(max((position - open_) / (closed - open_), 0.0), 1.0)
    return (1.0 - share) * robot_specs.ROBOTS[ROBOT].gripper_width_zero


# ---- the registered scene -----------------------------------------------------------------------

class _Scene(NamedTuple):
    """The registered scene a grasp came from: the pendant export names it (pendant_export.py). As it is
    drawn, the scene.yaml's frame is moved by `shift` in x and y so that the robot's base is at 0, 0."""
    path: str
    setup: str
    definition: dict
    shift: Tuple[float, float]
    table_z: float
    # Object -> its pose in the scene.yaml, and where it lay on the real table, in the same frame
    objects: Dict[str, Tuple[np.ndarray, np.ndarray]]


def _scene(grasp: dict, roots: Sequence[str]) -> Optional[_Scene]:
    """The scene of grasp.json's "file": the pendant export in one of `roots` (the registration's data, the
    share). None where it, its scene or its registration is not there any more.

    The registration has the objects' x, y and rotation on the real table, but puts them a few millimetres
    too low; so their heights are the simulation's, where they lie on the table, and the table is the plane
    the robot stands on (pendant_export.py: height from the simulation)."""
    file = grasp.get("file")
    if not isinstance(file, str) or not file:
        return None
    for root in roots:
        path = os.path.realpath(os.path.join(root, file))
        if os.path.commonpath([path, os.path.realpath(root)]) == os.path.realpath(root) and os.path.isfile(path):
            break
    else:
        return None
    try:
        with open(path) as f:
            export = json.load(f)
        directory, setup = export["scene"], export.get("setup") or ""
        to_base, registered = pendant_export.registration(directory)
        content = pendant_export.load_yaml(os.path.join(directory, "scene.yaml"))
        record_file = os.path.join(directory, "setups", setup, "setup.json")
        record = {}
        if setup and os.path.isfile(record_file):
            with open(record_file) as f:
                record = json.load(f)
        table_z = pendant_export.sim_table_z(record)
        objects = {}
        for key, entry in content.items():
            if not key.startswith("object") or not isinstance(entry, dict):
                continue
            placed = (registered.get(entry.get("name")) or {}).get("T_pre")
            if placed is None:
                continue
            in_scene = matrix(entry["position"], entry["orientation"])
            # w, x, y, z in spite of its key (pendant_export.py)
            real = matrix(placed["translation"], placed["quat_xyzw"])
            real[2, 3] = in_scene[2, 3]
            objects[entry["name"]] = (in_scene, real)
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return None
    if table_z is None:
        return None
    return _Scene(directory, setup, record.get("setup") or {}, (float(to_base[0, 3]), float(to_base[1, 3])), table_z,
                  objects)


# ---- the episode --------------------------------------------------------------------------------

def read_grasp(path: str) -> dict:
    """The bag's grasp.json, {} without one."""
    try:
        with open(os.path.join(path, demo_dataset.GRASP_JSON)) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def recorded_at(path: str) -> Optional[str]:
    """When the bag was begun, by its name (the recorder's local time)."""
    found = re.match(r"bag_(\d{4})(\d\d)(\d\d)_(\d\d)(\d\d)(\d\d)", os.path.basename(path))
    return "{}-{}-{}T{}:{}:{}".format(*found.groups()) if found else None


def _finger_yaw(grasp: dict) -> float:
    """The gripper's turn about its approach axis [deg]: the TCP grasp.json's poses are for."""
    tcp = grasp.get("tcp_override")
    if isinstance(tcp, list) and len(tcp) == 6:
        return round(math.degrees(float(tcp[5])), 1)
    return FINGER_YAW


class Episode:
    """A bag of the real cell, read only (a context manager) - as demo_dataset.Episode. `roots`: where the
    pendant exports grasp.json names are."""

    # Pixel (0, 0) is its own centre, as OpenCV and librealsense count (in the simulation's images its corner)
    PIXEL_CENTRE = 0.0

    def __init__(self, path: str, roots: Sequence[str] = ()):
        self.path = path
        self.roots = roots
        self.version = 0
        self._bag = _read(path, os.stat(ros_bag.database(path)).st_mtime_ns)
        self.cameras = list(self._bag.cameras)
        self.steps = len(self._bag.stamps)
        self.bag = ros_bag.Reader(path)

    def __enter__(self) -> "Episode":
        return self

    def __exit__(self, *_exc) -> None:
        self.bag.db.close()

    def _camera(self, name: str) -> _Camera:
        if name and name not in self._bag.cameras:
            raise ValueError(f"Kamera {name} gibt es in der Episode nicht ({', '.join(self.cameras)})")
        return self._bag.cameras[name or self.cameras[0]]

    # -- images

    def frames(self, camera: str = "") -> List[str]:
        """The kinds of images the camera has."""
        return ["rgb", "depth"] if self._camera(camera).depth else ["rgb"]

    def size(self, camera: str = "") -> Tuple[int, int]:
        return self._camera(camera).size

    def _image(self, topic: str, rows: List[Optional[int]], step: int) -> Optional[bytes]:
        if not 0 <= step < self.steps:
            raise ValueError(f"Schritt {step} gibt es nicht (0 bis {self.steps - 1}).")
        row = rows[step] if rows else None
        return None if row is None else self.bag.row(topic, row)["data"]

    def jpeg(self, step: int, camera: str = "") -> bytes:
        found = self._camera(camera)
        data = self._image(found.topic + COLOR, found.color, step)
        if data is not None:
            return data
        buffer = io.BytesIO()
        Image.new("RGB", (found.size[1], found.size[0])).save(buffer, format="JPEG")
        return buffer.getvalue()

    def rgb(self, step: int, camera: str = "") -> np.ndarray:
        return np.asarray(Image.open(io.BytesIO(self.jpeg(step, camera))).convert("RGB"))

    def depth(self, step: int, camera: str = "") -> np.ndarray:
        """In mm, 0 without a reading."""
        found = self._camera(camera)
        data = self._image(found.topic + DEPTH, found.depth, step)
        if data is None:
            return np.zeros(found.size, dtype=np.uint16)
        return np.asarray(Image.open(io.BytesIO(data))).astype(np.uint16)

    def mask(self, step: int, camera: str = "") -> np.ndarray:
        """Nobody marked the target in a real image: nowhere."""
        return np.zeros(self._camera(camera).size, dtype=bool)

    # -- poses

    def camera_pose(self, step: int, camera: str = "") -> np.ndarray:
        poses = self._camera(camera).poses
        if poses is None:
            raise ValueError("Wo die Kamera war, steht nicht in diesem Bag (keine Kalibrierung in /tf_static, "
                             "oder /tf fehlt).")
        return demo_dataset._row(poses[step])

    def camera_poses(self, camera: str = "") -> Optional[np.ndarray]:
        poses = self._camera(camera).poses
        return None if poses is None else np.stack([demo_dataset._row(pose) for pose in poses])

    # -- values

    def scene(self) -> Optional[_Scene]:
        if not hasattr(self, "_scene"):
            self._grasp = read_grasp(self.path)
            self._scene = _scene(self._grasp, self.roots)
        return self._scene

    @property
    def meta(self) -> dict:
        """The description, with a simulated episode's keys where it has the same."""
        scene, grasp, bag = self.scene(), self._grasp, self._bag
        spec = robot_specs.ROBOTS[ROBOT]
        known = _known_cameras()
        yaw = _finger_yaw(grasp)
        # Only how the fingers are mounted, without the setup the grasp was planned for
        definition = (scene.definition if scene else None) or {"finger_axis": "x" if abs(yaw) == 90 else "y"}
        cameras = []
        for name, camera in bag.cameras.items():
            real = known.get(camera.topic)
            cameras.append({
                "name": name, "view": "hand" if camera.topic.startswith("/flange_camera/") else "fixed",
                "resolution": [camera.size[1], camera.size[0]], "intrinsics": camera.intrinsics,
                "distortion": camera.distortion, "topic": camera.topic, "frame_id": camera.frame_id,
                "real_camera": real.info() if real else None,
            })
        steps = np.diff(bag.stamps)
        return {
            "format": "real",
            "robot": ROBOT,
            "task": grasp.get("task"),
            "object": grasp.get("name"),
            "object_index": grasp.get("object"),
            "rank": grasp.get("rank"),
            "result": grasp.get("result"),
            "grasp_file": grasp.get("file"),
            "recorded_at": recorded_at(self.path) or grasp.get("recorded_at"),
            "duration": round((bag.stamps[-1] - bag.stamps[0]) / 1e9, 3),
            "record_hz": round(1e9 / float(np.median(steps)), 1) if len(steps) else None,
            "joint_names": list(spec.joint_names),
            "arm_joint_names": list(ARM),
            "tcp_offset": bag.tcp_offset,
            "tcp_yaw": yaw,
            "stages": bag.stages,
            "cameras": cameras,
            "setup": scene.setup if scene else None,
            "setup_definition": definition,
            "scene": scene.path if scene else None,
            "scene_offset": list(scene.shift) if scene else [0.0, 0.0],
            # The robot stands on the table, turned as the registration's frame has the controller's `base`
            "base": {"position": [0.0, 0.0, scene.table_z if scene else 0.0], "orientation": [0.0, 0.0, 0.0, 1.0]},
            "object_poses": {name: {"scene": demo_dataset._row(in_scene).round(6).tolist(),
                                    "real": demo_dataset._row(real).round(6).tolist()}
                             for name, (in_scene, real) in scene.objects.items()} if scene else {},
        }

    def _object(self) -> Optional[np.ndarray]:
        """(T, 4, 4) the object grasped in base_link: as registered, and with the TCP while the gripper
        holds it. None where nothing says where it lay."""
        scene, bag = self.scene(), self._bag
        if scene is None or bag.tcp is None or self._grasp.get("name") not in scene.objects:
            return None
        to_base = np.linalg.inv(matrix([0, 0, scene.table_z], [0, 0, 0, 1]))
        to_base = to_base @ matrix([*scene.shift, 0], [1, 0, 0, 0])
        pose = to_base @ scene.objects[self._grasp["name"]][1]
        out, held = [], None
        for step in range(self.steps):
            if bag.gripper and bag.gripper[step]["holding"]:
                if held is None:
                    held = np.linalg.inv(bag.tcp[step]) @ pose
                pose = bag.tcp[step] @ held
            else:
                held = None
            out.append(pose)
        return np.stack(out)

    def values(self) -> Dict[str, np.ndarray]:
        """As demo_dataset.Episode.values, without what the bag does not have."""
        bag, spec = self._bag, robot_specs.ROBOTS[ROBOT]
        rows = lambda poses: np.stack([demo_dataset._row(pose) for pose in poses])
        out = {"time": np.array([(stamp - bag.stamps[0]) / 1e9 for stamp in bag.stamps])}
        widths = np.array([gripper_width(g["position"]) for g in bag.gripper]) if bag.gripper else None
        if bag.joints:
            # Both fingers move alike, from the width they leave between them
            sliders = (widths - spec.gripper_width_zero) / 2 if widths is not None else np.zeros(self.steps)
            for key, of in (("obs/joint_pos", "position"), ("obs/joint_vel", "velocity")):
                by_name = [dict(zip(message["name"], message[of])) for message in bag.joints]
                fingers = sliders if of == "position" else np.zeros(self.steps)
                out[key] = np.array([[*(row.get(name, 0.0) for name in ARM), finger, finger]
                                     for row, finger in zip(by_name, fingers)])
        if widths is not None:
            out["obs/gripper_width"] = widths
            out["action/gripper"] = np.array([int(g["closed"]) for g in bag.gripper], dtype=np.uint8)
        if bag.tcp is not None:
            self.scene()
            out["obs/tcp_pose"] = rows(bag.tcp @ about_z(_finger_yaw(self._grasp)))
        held = self._object()
        if held is not None:
            out["obs/object_pose"] = rows(held)
        main = self.camera_poses()
        if main is not None:
            out["obs/camera_pose"] = main
        return out
