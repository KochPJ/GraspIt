"""Setups ("Aufstellungen"): a robot, where it stands at the table and the joint positions it
starts from - one JSON file each, shared by the demo recorder and graspsim.

The page writes them from the demo recorder's placement view (demo_recorder/api). graspsim plans
and tests the grasps of each scene for one (graspsim.py --setup), the demo recorder builds its
scene with one (demo_setup.py --setup): robot and scene stand to each other the same way in both,
and the robot starts from the same joints, so graspsim's joint trajectories fit the demo.

    {"name": "ur5e_ecke", "robot": "ur5e",
     "robot_yaw": 135.0, "table_anchor": "xmax_ymin", "table_offset": [-0.12, 0.12],
     "home": {"shoulder_pan_joint": -2.815, "...": 0.0}}

robot_yaw, table_anchor, table_offset as in placement.py - the offset always given, since only
the demo recorder knows a robot's own distance from the edges (its robot_specs.py). home: every
joint of the robot's articulation, by name.

finger_axis (the UR5e's alone, whose Hand-E is mounted on its flange): along which axis of the
flange (tool0) the fingers close - "y" as always (left out of the file), or "x": the gripper
mounted turned 90° about its approach axis (z). The grasp poses stay as sampled (fingers along
their y): graspsim plans the flange turned back by as much (robot.py: RobotSpec.tcp_yaw), its
TCP - and with it the recorded grasp poses, the slip and the demo's tcp_pose - turns with the
gripper, so that its y stays the closing direction.

finger_extension (the UR5e's alone as well): the Hand-E's fingers that much longer [mm] - a gripper
variant (fingers.py), left out of the file where it is 0. Isaac Sim, cuRobo's spheres and the TCP
take the stretched fingers; graspsim plans with the variant's own grasps (grasp_files.for_robot)
where the grasp sampler made them, else with the Hand-E's.

camera / cameras: the cameras on the robot's hand - files in cameras/: one as "camera", several
(up to MAX_CAMERAS, each once) as "cameras", left out of the file where there is none. graspsim
plans around them and what holds them (camera_mount.py); the demo recorder records with them, all
or the ones it is told to (demo_setup.py --cameras). The files are read each time the setup is:
to_dict() has their numbers, so a new calibration there counts as another setup, whose scenes
graspsim plans anew (output_made_for). The setup's file itself holds just the names. One camera
stays "camera", as before there could be several: what graspsim made for such a setup still
counts for it.

fixed_cameras: cameras that stand still next to the robot - for now perhaps in the simulation
alone, a camera the real robot may get one day. Each one (FixedCamera) has a name (its images' in
an episode), a file in cameras/ whose intrinsics it takes (its hand_eye means nothing here) and
where it stands: its optical frame (OpenCV: x right, y down, z along the view) from the robot's
origin (base_link on the table top) along the world's axes, in metres - so it goes with the robot
to whatever table a scene has, but does not turn with the robot's yaw (robot_yaw): where the robot
looks, the camera stays (the page turns a camera file's calibrated pose in base_link, or in the
UR controller's "base" - base_link turned by 180° about z - by the robot's yaw). Each
scene moves and turns it at random by up to "scatter" {"position" [m], "angle" [deg]} - calibration
errors, or a camera set up anew. Left out of the file where there is none:

    "fixed_cameras": [{"name": "overview", "file": "realsense_1280x720.json",
                       "position": [1.1, 0.1, 0.7], "orientation_xyzw": [x, y, z, w],
                       "scatter": {"position": 0.02, "angle": 3.0}}]

Only the demo recorder takes them (demo_setup.py --cameras); graspsim neither plans around them nor
counts them as part of the setup: to_dict() - what its output is made for (output_made_for) - leaves
them out, describe() has them. A fixed camera changed or added does not make graspsim plan anew.
A copy of a setup under another name with fixed cameras added takes what graspsim made for the
original where it has nothing of its own (alike_output_dirs: grasp_results.find and the demo
recorder) - graspsim itself still plans the copy's scenes anew when it is run for it.

approach: a straight approach [m] - the last that far of each trajectory along the grasp's approach
axis, the gripper's orientation held (controller.py); ways in more than 5 mm off the axis or
turning by more than 3° are dropped. Left out of the file where it is 0 - direct: cuRobo straight
to the grasp pose, the way in as it comes. approach_mode, how (left out where it is "two_plans"):
  "two_plans": each grasp planned to its pre-grasp - the grasp pose moved back that far along its
    approach axis - and from there in on a second plan, cuRobo holding orientation and axis: the
    arm stops at the pre-grasp, and cuRobo times the short way in slowly (about 4 cm/s for 5 cm).
    approach_speed [m/s] (left out where it is 0, cuRobo's timing): the way in retimed to move the
    TCP at that mean speed as graspsim and the demo recorder play it, one waypoint per physics
    step - as fast as the joints' limits let it at most; the way stays the same.
  "one_plan": one plan to the grasp with cuRobo's grasp approach metric
    (PoseCostMetric.create_grasp_approach_metric): no stop, the way in at the plan's own speed, one
    MotionGen (half the GPU memory) - but the hold being a cost, fewer ways in pass the check
    (2026-11-10, 5 cm: 54 % of the grasps against 88 % with two plans).
The demo recorder plays the trajectories as they are.

What graspsim writes for a setup goes next to each scene's scene.yaml, into setups/<name>/
(output_dir), with the setup it was made for (OUTPUT_SETUP_FILENAME). Output there for an earlier
version of the setup (or another start variance) is moved into setups/<name>/earlier/ before
graspsim writes new output (set_aside_earlier).

graspsim's and demo_recorder's (which imports it from here). Standard library only: their APIs read
it without Isaac Sim.
"""

from __future__ import annotations

import json
import math
import os
import re
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import camera_mount
import fingers
import partial_output
import placement

# setups/ next to graspsim/ (the containers: /setups), or GRASPIT_SETUPS_DIR.
SETUPS_DIR = Path(
    os.environ.get("GRASPIT_SETUPS_DIR", Path(__file__).resolve().parents[1] / "setups")
)
ROBOTS = ("franka", "ur5e")
# finger_axis: along which axis of the flange the fingers close, and how far that turns the gripper
# about its approach axis [deg]. "y" first: the default.
FINGER_AXES = {"y": 0.0, "x": 90.0}
# The robots whose gripper is mounted on the flange - the Franka's hand is its own
TURNABLE_GRIPPER = ("ur5e",)
NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")
# The longest straight approach a setup takes [m]
APPROACH_MAX = 0.3
# How a setup plans its straight approach (approach_mode)
APPROACH_MODES = ("two_plans", "one_plan")
# The fastest straight way in a setup asks for [m/s] (approach_speed)
APPROACH_SPEED_MAX = 0.5
# The most cameras on the hand a setup takes (cameras): each one rendered at every recorded step
MAX_CAMERAS = 4
# The most fixed cameras a setup takes (fixed_cameras)
MAX_FIXED_CAMERAS = 4
# The largest random scatter of a fixed camera per scene: position [m], angle [deg]
SCATTER_POSITION_MAX = 0.2
SCATTER_ANGLE_MAX = 30.0

# Per scene, next to its scene.yaml: setups/<name>/, with the setup graspsim used beside its output.
OUTPUT_DIR = "setups"
OUTPUT_SETUP_FILENAME = "setup.json"
# There: output made for an earlier version of the setup, moved aside (set_aside_earlier)
EARLIER_DIR = "earlier"


def _cameras(data: dict) -> Tuple[camera_mount.CameraMount, ...]:
    """A setup file's cameras: "camera" (one) or "cameras" (a list), each a file in cameras/ (or
    as to_dict() has it), read from the file as it is now."""
    if data.get("camera") and data.get("cameras"):
        raise ValueError("camera oder cameras, nicht beides")
    names = data.get("cameras")
    if names is None:
        names = [data["camera"]] if data.get("camera") else []
    if not isinstance(names, (list, tuple)):
        raise ValueError(f"cameras {names!r}: eine Liste von Dateien in cameras/")
    mounts = tuple(mount for mount in (camera_mount.load(name) for name in names) if mount is not None)
    if len(mounts) > MAX_CAMERAS:
        raise ValueError(f"cameras: höchstens {MAX_CAMERAS} Kameras an der Hand, nicht {len(mounts)}")
    files = [mount.file for mount in mounts]
    twice = sorted({file for file in files if files.count(file) > 1})
    if twice:
        raise ValueError(f"cameras: {', '.join(twice)} doppelt - jede Kamera nur einmal")
    return mounts


def _number(value, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{what} muss eine Zahl sein, nicht {value!r}")
    return float(value)


def _numbers(value, count: int, what: str) -> Tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or len(value) != count:
        raise ValueError(f"{what}: {count} Zahlen erwartet, nicht {value!r}")
    return tuple(_number(v, what) for v in value)


@dataclass(frozen=True)
class FixedCamera:
    """A camera standing still next to the robot (module docstring: fixed_cameras)."""
    # Its name in an episode, unique among the setup's cameras
    name: str
    # The file in cameras/ whose intrinsics it has
    file: str
    # Its optical frame (OpenCV axes) from the robot's origin along the world's axes [m] - not
    # turned with the robot's yaw
    position: Tuple[float, float, float]
    orientation_xyzw: Tuple[float, float, float, float]
    # Each scene moved by up to this much [m] and turned by up to this much [deg], at random
    scatter_position: float = 0.0
    scatter_angle: float = 0.0

    @staticmethod
    def from_dict(data, index: int = 0) -> "FixedCamera":
        what = f"fixed_cameras[{index}]"
        if not isinstance(data, dict):
            raise ValueError(f"{what}: ein Objekt mit name, file, position, orientation_xyzw")
        name = data.get("name")
        if not isinstance(name, str) or not NAME_RE.match(name):
            raise ValueError(f"{what}: name {name!r} - Buchstaben, Ziffern, _ . - (höchstens 64)")
        file = data.get("file")
        if not isinstance(file, str) or not file.endswith(".json"):
            raise ValueError(f"{what} ({name}): file - eine Kameradatei (.json) in cameras/")
        position = _numbers(data.get("position"), 3, f"{what} ({name}): position [x, y, z]")
        quat = _numbers(data.get("orientation_xyzw"), 4, f"{what} ({name}): orientation_xyzw [x, y, z, w]")
        norm = math.sqrt(sum(v * v for v in quat))
        if abs(norm - 1.0) > 0.01:
            raise ValueError(f"{what} ({name}): orientation_xyzw muss ein Einheitsquaternion sein")
        scatter = data.get("scatter") or {}
        if not isinstance(scatter, dict):
            raise ValueError(f"{what} ({name}): scatter {{position [m], angle [°]}}")
        scatter_position = _number(scatter.get("position", 0), f"{what} ({name}): scatter.position")
        scatter_angle = _number(scatter.get("angle", 0), f"{what} ({name}): scatter.angle")
        if not 0 <= scatter_position <= SCATTER_POSITION_MAX:
            raise ValueError(f"{what} ({name}): scatter.position {scatter_position:g} - 0 bis {SCATTER_POSITION_MAX:g} m")
        if not 0 <= scatter_angle <= SCATTER_ANGLE_MAX:
            raise ValueError(f"{what} ({name}): scatter.angle {scatter_angle:g} - 0 bis {SCATTER_ANGLE_MAX:g}°")
        return FixedCamera(name, Path(file).name, position, tuple(v / norm for v in quat),
                           scatter_position, scatter_angle)

    def to_dict(self) -> dict:
        data = {"name": self.name, "file": self.file, "position": list(self.position),
                "orientation_xyzw": list(self.orientation_xyzw)}
        if self.scatter_position or self.scatter_angle:
            data["scatter"] = {"position": self.scatter_position, "angle": self.scatter_angle}
        return data


def _fixed_cameras(data: dict, hand: Tuple[camera_mount.CameraMount, ...]) -> Tuple[FixedCamera, ...]:
    """A setup file's fixed cameras, their names unique among all its cameras."""
    entries = data.get("fixed_cameras") or []
    if not isinstance(entries, (list, tuple)):
        raise ValueError("fixed_cameras: eine Liste von Kameras")
    if len(entries) > MAX_FIXED_CAMERAS:
        raise ValueError(f"fixed_cameras: höchstens {MAX_FIXED_CAMERAS}, nicht {len(entries)}")
    fixed = tuple(FixedCamera.from_dict(entry, i) for i, entry in enumerate(entries))
    names = [mount.name for mount in hand] + [camera.name for camera in fixed]
    twice = sorted({name for name in names if names.count(name) > 1})
    if twice:
        raise ValueError(f"Kameranamen doppelt: {', '.join(twice)} - jede Kamera braucht ihren eigenen Namen")
    return fixed


@dataclass(frozen=True)
class Setup:
    name: str
    robot: str
    # Working direction [deg], from +x towards +y
    robot_yaw: float
    # placement.ANCHORS or placement.AUTO
    table_anchor: str
    # The robot's base from the anchor point, along x and y [m]
    table_offset: Tuple[float, float]
    # Start joint positions by joint name
    home: Dict[str, float]
    # Along which axis of the flange the fingers close (FINGER_AXES)
    finger_axis: str = "y"
    # How much longer the fingers are [mm] (fingers.py): a variant of the gripper
    finger_extension: int = 0
    # The cameras on the hand (camera_mount.py), as their files have them now
    cameras: Tuple[camera_mount.CameraMount, ...] = ()
    # The last this much of each trajectory straight in along the grasp's approach axis [m]; 0: none
    approach: float = 0.0
    # How (APPROACH_MODES): to a pre-grasp and in on a second plan, or one plan
    approach_mode: str = "two_plans"
    # two_plans: the way in retimed to this mean TCP speed [m/s]; 0: as cuRobo times it
    approach_speed: float = 0.0
    # The cameras standing still next to the robot (FixedCamera) - not graspsim's: not in to_dict()
    fixed_cameras: Tuple[FixedCamera, ...] = ()

    @staticmethod
    def from_dict(data: dict, name: Optional[str] = None) -> "Setup":
        """From a setup file's content; ValueError says what is wrong with it."""
        if not isinstance(data, dict):
            raise ValueError("Eine Aufstellung ist ein JSON-Objekt")
        name = data.get("name") or name
        if not isinstance(name, str) or not NAME_RE.match(name):
            raise ValueError(
                f"Name {name!r}: Buchstaben, Ziffern, _ . - (höchstens 64, nicht mit . oder - am Anfang)"
            )
        robot = data.get("robot")
        if robot not in ROBOTS:
            raise ValueError(f"robot {robot!r}: einer von {', '.join(ROBOTS)}")
        anchor = data.get("table_anchor", placement.AUTO)
        if anchor != placement.AUTO and anchor not in placement.ANCHORS:
            raise ValueError(
                f"table_anchor {anchor!r}: {placement.AUTO} oder {', '.join(placement.ANCHORS)}"
            )
        offset = data.get("table_offset")
        if not isinstance(offset, (list, tuple)) or len(offset) != 2:
            raise ValueError(f"table_offset {offset!r}: [dx, dy] in Metern")
        home = data.get("home")
        if not isinstance(home, dict) or not home:
            raise ValueError("home: die Startstellung aller Gelenke, {Gelenk: Wert}")
        finger_axis = data.get("finger_axis", "y")
        if finger_axis not in FINGER_AXES:
            raise ValueError(f"finger_axis {finger_axis!r}: {' oder '.join(FINGER_AXES)}")
        if finger_axis != "y" and robot not in TURNABLE_GRIPPER:
            raise ValueError(f"finger_axis {finger_axis!r}: beim {robot} sitzt die Hand fest, nur y")
        finger_extension = fingers.check(data.get("finger_extension", 0), robot)
        approach = _number(data.get("approach", 0), "approach")
        if not 0 <= approach <= APPROACH_MAX:
            raise ValueError(f"approach {approach:g}: 0 (keine) bis {APPROACH_MAX:g} m gerade Anfahrt")
        approach_mode = data.get("approach_mode", "two_plans")
        if approach_mode not in APPROACH_MODES:
            raise ValueError(f"approach_mode {approach_mode!r}: {' oder '.join(APPROACH_MODES)}")
        approach_speed = _number(data.get("approach_speed", 0), "approach_speed")
        if not 0 <= approach_speed <= APPROACH_SPEED_MAX:
            raise ValueError(f"approach_speed {approach_speed:g}: 0 (wie cuRobo plant) bis {APPROACH_SPEED_MAX:g} m/s")
        if not approach:
            # Direct: neither means anything
            approach_mode, approach_speed = "two_plans", 0.0
        elif approach_speed and approach_mode != "two_plans":
            raise ValueError("approach_speed: nur mit approach_mode two_plans (zwei Bahnen)")
        cameras = _cameras(data)
        return Setup(
            name=name,
            robot=robot,
            robot_yaw=_number(data.get("robot_yaw"), "robot_yaw"),
            table_anchor=anchor,
            table_offset=(_number(offset[0], "table_offset"), _number(offset[1], "table_offset")),
            home={str(k): _number(v, f"home.{k}") for k, v in home.items()},
            finger_axis=finger_axis,
            finger_extension=finger_extension,
            cameras=cameras,
            approach=approach,
            approach_mode=approach_mode,
            approach_speed=approach_speed,
            fixed_cameras=_fixed_cameras(data, cameras),
        )

    def to_dict(self) -> dict:
        data = {
            "name": self.name,
            "robot": self.robot,
            "robot_yaw": self.robot_yaw,
            "table_anchor": self.table_anchor,
            "table_offset": list(self.table_offset),
            "home": dict(self.home),
        }
        # Only where it is not the default: output made for a setup before there was finger_axis
        # (its setup.json, output_made_for) still counts for it
        if self.finger_axis != "y":
            data["finger_axis"] = self.finger_axis
        if self.finger_extension:
            data["finger_extension"] = self.finger_extension
        # One as "camera", as before there could be several (module docstring)
        if len(self.cameras) == 1:
            data["camera"] = self.cameras[0].to_dict()
        elif self.cameras:
            data["cameras"] = [camera.to_dict() for camera in self.cameras]
        if self.approach:
            data["approach"] = self.approach
        if self.approach_mode != "two_plans":
            data["approach_mode"] = self.approach_mode
        if self.approach_speed:
            data["approach_speed"] = self.approach_speed
        return data

    def describe(self) -> dict:
        """The whole setup: to_dict() and the fixed cameras, which only the demo recorder takes -
        for the pages, the episodes and the setup's file. graspsim's output is made for to_dict()."""
        data = self.to_dict()
        if self.fixed_cameras:
            data["fixed_cameras"] = [camera.to_dict() for camera in self.fixed_cameras]
        return data

    @property
    def gripper_yaw(self) -> float:
        """How far the gripper is mounted turned about its approach axis [deg] (finger_axis)."""
        return FINGER_AXES[self.finger_axis]

    @property
    def where(self) -> placement.Placement:
        """Where the robot stands at the table."""
        return placement.Placement.resolve(
            self.robot_yaw, self.table_anchor, self.table_offset, inset=0.0
        )

    def home_positions(self, joint_names: Sequence[str]) -> List[float]:
        """The start positions in the order of `joint_names` (an articulation's dof_names)."""
        missing = [name for name in joint_names if name not in self.home]
        if missing:
            raise ValueError(
                f"Aufstellung {self.name}: home ohne {', '.join(missing)} - "
                f"es hat {', '.join(self.home)}"
            )
        return [self.home[name] for name in joint_names]


def path_of(setup: str) -> Path:
    """A setup's file: a name in SETUPS_DIR, or a path (with / or ending in .json)."""
    if "/" in setup or setup.endswith(".json"):
        return Path(setup)
    if not NAME_RE.match(setup):
        raise ValueError(f"Keine Aufstellung: {setup!r}")
    return SETUPS_DIR / f"{setup}.json"


def load(setup: str) -> Setup:
    path = path_of(setup)
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError:
        raise ValueError(f"Aufstellung {setup} gibt es nicht ({path})") from None
    except (OSError, ValueError) as e:
        raise ValueError(f"Aufstellung {path} nicht lesbar: {e}") from None
    try:
        return Setup.from_dict(data, name=path.stem)
    except ValueError as e:
        raise ValueError(f"Aufstellung {path}: {e}") from None


def available() -> List[dict]:
    """Every setup file in SETUPS_DIR, by name: its content, or {name, error}."""
    found = []
    try:
        paths = sorted(SETUPS_DIR.glob("*.json"))
    except OSError:
        return []
    for path in paths:
        try:
            found.append(load(str(path)).describe())
        except ValueError as e:
            found.append({"name": path.stem, "error": str(e)})
    return found


def save(setup: Setup, owner: Optional[Tuple[int, int]] = None) -> Path:
    """Written beside and renamed, so nobody reads half a file; `owner`: (uid, gid) it gets."""
    SETUPS_DIR.mkdir(parents=True, exist_ok=True)
    path = SETUPS_DIR / f"{setup.name}.json"
    fd, tmp = tempfile.mkstemp(dir=SETUPS_DIR, suffix=".tmp")
    data = setup.describe()
    # Their numbers stay in their own files, which a new calibration changes (camera_mount.py)
    if len(setup.cameras) == 1:
        data["camera"] = setup.cameras[0].file
    elif setup.cameras:
        data["cameras"] = [camera.file for camera in setup.cameras]
    with os.fdopen(fd, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")
    os.chmod(tmp, 0o664)
    if owner is not None:
        try:
            os.chown(tmp, *owner)
        except OSError:
            pass
    os.replace(tmp, path)
    return path


def output_dir(scene_dir: str, setup: Setup) -> str:
    """Where graspsim's output for a setup goes, next to a scene's scene.yaml."""
    return os.path.join(scene_dir, OUTPUT_DIR, setup.name)


def output_done(
    scene_dir: str, setup: Setup, filename: str, start_variance: Optional[dict] = None
) -> bool:
    """Whether a scene has graspsim's `filename` for exactly this setup and start variance."""
    directory = output_dir(scene_dir, setup)
    return os.path.isfile(os.path.join(directory, filename)) and output_made_for(
        directory, setup, start_variance
    )


def plans_alike(recorded, setup: Setup) -> bool:
    """Whether output made for the setup `recorded` (a setup.json's "setup") was planned as for
    `setup`, whatever either is called: the same in all graspsim plans with - a copy with only fixed
    cameras added (to_dict leaves them out) plans as the original did."""
    if not isinstance(recorded, dict):
        return False
    mine = {key: value for key, value in setup.to_dict().items() if key != "name"}
    return {key: value for key, value in recorded.items() if key != "name"} == mine


def alike_output_dirs(scene_dir: str, setup: Setup) -> List[str]:
    """The output directories (output_dir) of the other setups in a scene whose output was made for
    one that plans as `setup` does (plans_alike), by their names."""
    parent = os.path.join(scene_dir, OUTPUT_DIR)
    try:
        names = sorted(os.listdir(parent))
    except OSError:
        return []
    found = []
    for name in names:
        if name == setup.name:
            continue
        directory = os.path.join(parent, name)
        try:
            with open(os.path.join(directory, OUTPUT_SETUP_FILENAME)) as f:
                record = json.load(f)
        except (OSError, ValueError):
            continue
        if isinstance(record, dict) and plans_alike(record.get("setup"), setup):
            found.append(directory)
    return found


def output_made_for(
    directory: str, setup: Setup, start_variance: Optional[dict] = None
) -> bool:
    """Whether the output in `directory` (output_dir) was made for exactly this setup - not for
    an earlier version of a setup file with the same name - and with this start variance
    (graspsim.py: start_variance; None: without one). Which grasps each file there was made from
    it says itself (grasp_files.made_from_file)."""
    try:
        with open(os.path.join(directory, OUTPUT_SETUP_FILENAME)) as f:
            record = json.load(f)
        return record.get("setup") == setup.to_dict() and record.get("start_variance") == start_variance
    except (OSError, ValueError, AttributeError):
        return False


def set_aside_earlier(
    directory: str, setup: Setup, start_variance: Optional[dict] = None
) -> Optional[str]:
    """Before graspsim writes its output for this setup and start variance into `directory`
    (output_dir): what is there for an earlier version of the setup or another start variance
    moved into earlier/<when its setup.json was written>/, that setup.json with it. The new
    setup.json makes all output in the directory count for this version (output_made_for) - the
    earlier output as well, had it stayed. A stopped run's directory (partial_output) made for
    this version stays. Returns where the output went, or None where nothing was moved."""
    if output_made_for(directory, setup, start_variance):
        return None
    try:
        names = sorted(os.listdir(directory))
    except OSError:
        return None
    names = [
        name for name in names
        if name != EARLIER_DIR and not _partial_for(directory, name, setup, start_variance)
    ]
    if not names:
        return None
    paths = [os.path.join(directory, name) for name in names]
    record = os.path.join(directory, OUTPUT_SETUP_FILENAME)
    when = os.path.getmtime(record) if os.path.isfile(record) else max(map(os.path.getmtime, paths))
    target = base = os.path.join(
        directory, EARLIER_DIR, time.strftime("%Y-%m-%d_%H-%M-%S", time.localtime(when))
    )
    n = 1
    while os.path.exists(target):
        n += 1
        target = f"{base}_{n}"
    os.makedirs(target)
    # Whoever may change the output directory may move it back
    for created in (os.path.dirname(target), target):
        _like(directory, created)
    for name, path in zip(names, paths):
        os.rename(path, os.path.join(target, name))
    return target


def _partial_for(directory: str, name: str, setup: Setup, start_variance: Optional[dict]) -> bool:
    """Whether `name` in `directory` is a stopped run's directory (partial_output) for this setup
    and start variance."""
    if not name.endswith(partial_output.SUFFIX):
        return False
    key = partial_output.key(os.path.join(directory, name[: -len(partial_output.SUFFIX)]))
    return (
        key is not None
        and key.get("setup") == setup.to_dict()
        and key.get("start_variance") == start_variance
    )


def _like(model: str, path: str) -> None:
    """`path` with the owner and permissions of `model` - as far as it may (graspsim: root)."""
    stat = os.stat(model)
    for change in (lambda: os.chown(path, stat.st_uid, stat.st_gid),
                   lambda: os.chmod(path, stat.st_mode & 0o7777)):
        try:
            change()
        except OSError:
            pass
