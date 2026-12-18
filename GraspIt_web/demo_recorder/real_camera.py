"""The real camera the scene camera stands in for: its intrinsics, as pyrealsense2 gives them,
and where it is mounted on the robot's hand - or where it stands next to the robot.

A file in cameras/ (or any path, relative to demo_recorder/) holds them as JSON - rs.intrinsics
with its fields width, height, fx, fy, ppx, ppy, model and coeffs, either at the top or under
"intrinsics" - and, for a camera on the wrist, its hand-eye calibration under "hand_eye":

    {"intrinsics": {"width": 1280, "height": 720, "fx": 652.5, "fy": 650.6, "ppx": 631.1,
                    "ppy": 359.0, "model": "distortion.inverse_brown_conrady", "coeffs": [...]},
     "hand_eye": {"position": [x, y, z], "orientation_xyzw": [x, y, z, w]}}

The hand-eye transform is the camera's optical frame (OpenCV: x right, y down, z forward) in the
robot's flange frame (UR: tool0, Franka: panda_link8; z out of the flange), in metres.

A camera standing next to the robot may have its calibrated pose under "fixed_pose": its optical
frame in one of FIXED_POSE_FRAMES - "ur_base" (the UR controller's base: base_link turned by 180°
about z), "base_link" (the robot's base frame, as the URDF and the episodes have it) or "world"
(a setup's own: the robot's origin along the world's axes, setups.FixedCamera):

    "fixed_pose": {"frame": "ur_base", "position": [x, y, z], "orientation_xyzw": [x, y, z, w]}

The demo recorder does not read it from here: the robot config page copies it into a setup's
fixed camera when that one is given the file (turned by the robot's yaw into the setup's frame).

"topic" is where the real camera's node publishes - the episodes have its images there (ros_topics):

    "topic": "/flange_camera/cam_419122270994"

The scene camera takes the resolution, fx and the principal point from it - the principal point
by shifting its lens (scene_camera.py: the aperture offset), so that it has the real camera's K.
What Isaac Sim's pinhole camera cannot do - fy != fx, lens distortion - the real images make up for:
camera.json has both K matrices and the coefficients for that (README). With the hand-eye
calibration it can sit where the real one does (view "hand": a setup's cameras on the hand). A
setup's fixed camera (setups.FixedCamera, view FIXED_VIEW) takes a file's lens alone; where it
stands its setup says.

Standard library only: the API reads demo_setup.py's options without Isaac Sim.
"""

import json
import math
import re
from pathlib import Path
from typing import Dict, List, NamedTuple, Optional, Tuple

DEMO_DIR = Path(__file__).resolve().parent
CAMERAS_DIR = DEMO_DIR / "cameras"

# The scene camera's resolution without a real camera: the scene_sampler's.
DEFAULT_RESOLUTION = (640, 480)
# The frames a file's fixed_pose may be in (module docstring) - the robot config page's (fixedCamera.js:
# POSE_FRAMES)
FIXED_POSE_FRAMES = ("world", "base_link", "ur_base")


class HandEye(NamedTuple):
    position: Tuple[float, float, float]
    orientation_xyzw: Tuple[float, float, float, float]

    def orientation_wxyz(self) -> Tuple[float, float, float, float]:
        """As Isaac Sim takes quaternions: scalar first."""
        x, y, z, w = self.orientation_xyzw
        return w, x, y, z


class RealCamera(NamedTuple):
    file: str
    width: int
    height: int
    fx: float
    fy: float
    ppx: float
    ppy: float
    model: str
    coeffs: List[float]
    hand_eye: Optional[HandEye]
    # Housing and holder as graspsim plans around them (graspsim/camera_mount.py), as in the file
    collision: Optional[dict] = None
    # A camera next to the robot: its calibrated pose {frame, position, orientation_xyzw}
    fixed_pose: Optional[dict] = None
    # The real camera's topics begin with this ("/flange_camera/cam_419122270994")
    topic: Optional[str] = None

    def matrix(self) -> List[List[float]]:
        """K at the camera's own resolution."""
        return [[self.fx, 0.0, self.ppx], [0.0, self.fy, self.ppy], [0.0, 0.0, 1.0]]

    def info(self) -> dict:
        return {
            "file": self.file,
            "resolution": [self.width, self.height],
            "intrinsics": [[round(v, 3) for v in row] for row in self.matrix()],
            "model": self.model,
            "coeffs": self.coeffs,
            "hand_eye": self.hand_eye._asdict() if self.hand_eye else None,
            "collision": self.collision,
            "fixed_pose": self.fixed_pose,
        }


def load(path: str) -> RealCamera:
    """The real camera of an intrinsics file. ValueError for a file that is not there or not one."""
    full = Path(path) if Path(path).is_absolute() else DEMO_DIR / path
    try:
        data = json.loads(full.read_text())
    except OSError:
        raise ValueError(f"Intrinsics-Datei {path} gibt es nicht (relativ zu demo_recorder/ oder absolut)") from None
    except json.JSONDecodeError as e:
        raise ValueError(f"{path} ist kein JSON: {e}") from None
    return from_data(path, data)


def from_data(path: str, data) -> RealCamera:
    """The real camera of an intrinsics file's content (`path`: what it is called). ValueError
    says what is wrong with it."""
    hand_eye = _hand_eye(path, data.get("hand_eye")) if isinstance(data, dict) else None
    collision = data.get("collision") if isinstance(data, dict) and isinstance(data.get("collision"), dict) else None
    fixed_pose = _fixed_pose(path, data.get("fixed_pose")) if isinstance(data, dict) else None
    topic = _topic(path, data.get("topic")) if isinstance(data, dict) else None
    if isinstance(data, dict) and isinstance(data.get("intrinsics"), dict):
        data = data["intrinsics"]
    if not isinstance(data, dict):
        raise ValueError(f"{path}: erwartet ein Objekt mit width, height, fx, fy, ppx, ppy")

    missing = [key for key in ("width", "height", "fx", "fy", "ppx", "ppy") if key not in data]
    if missing:
        raise ValueError(f"{path}: es fehlt {', '.join(missing)} (die Intrinsics gelten nur für ihre Auflösung)")
    try:
        width, height = int(data["width"]), int(data["height"])
        fx, fy, ppx, ppy = (float(data[key]) for key in ("fx", "fy", "ppx", "ppy"))
        coeffs = [float(c) for c in data.get("coeffs", [])]
    except (TypeError, ValueError):
        raise ValueError(f"{path}: width, height, fx, fy, ppx, ppy und coeffs müssen Zahlen sein") from None
    if width < 16 or height < 16 or fx <= 0 or fy <= 0:
        raise ValueError(f"{path}: Auflösung oder Brennweite ungültig")
    return RealCamera(str(path), width, height, fx, fy, ppx, ppy, str(data.get("model", "")), coeffs, hand_eye,
                      collision, fixed_pose, topic)


def _pose(path: str, key: str, data) -> HandEye:
    """position and orientation_xyzw (normalized) of the file's `key`."""
    try:
        position = tuple(float(v) for v in data["position"])
        quat = tuple(float(v) for v in data["orientation_xyzw"])
    except (KeyError, TypeError, ValueError):
        raise ValueError(f"{path}: {key} braucht position [x, y, z] und orientation_xyzw [x, y, z, w]") from None
    norm = math.sqrt(sum(v * v for v in quat))
    if len(position) != 3 or len(quat) != 4 or abs(norm - 1.0) > 0.01:
        raise ValueError(f"{path}: {key} braucht position [x, y, z] und ein Einheitsquaternion orientation_xyzw")
    return HandEye(position, tuple(v / norm for v in quat))


_TOPIC_RE = re.compile(r"^(/[A-Za-z_][A-Za-z0-9_]*)+$")


def _topic(path: str, topic) -> Optional[str]:
    if topic is None:
        return None
    if not isinstance(topic, str) or not _TOPIC_RE.match(topic):
        raise ValueError(f"{path}: topic {topic!r} - ein ROS-Name wie /flange_camera/cam_419122270994")
    return topic


def _hand_eye(path: str, data) -> Optional[HandEye]:
    return None if data is None else _pose(path, "hand_eye", data)


def _fixed_pose(path: str, data) -> Optional[dict]:
    """A file's fixed_pose (module docstring) as {frame, position, orientation_xyzw}."""
    if data is None:
        return None
    frame = data.get("frame") if isinstance(data, dict) else None
    if frame not in FIXED_POSE_FRAMES:
        raise ValueError(f"{path}: fixed_pose.frame {frame!r} - einer von {', '.join(FIXED_POSE_FRAMES)}")
    pose = _pose(path, "fixed_pose", data)
    return {"frame": frame, "position": list(pose.position), "orientation_xyzw": list(pose.orientation_xyzw)}


# A scene camera's resolution may be 16..4096 pixels each way
RESOLUTION_RANGE = (16, 4096)
_RESOLUTION_RE = re.compile(r"^\s*(\d+)\s*[x×]\s*(\d+)\s*$", re.IGNORECASE)


class Resolutions(NamedTuple):
    """demo_setup.py --resolution: one for every camera (`default`, None: each its own file's)
    and, by a camera's name, one for some of them (`by_name`)."""
    default: Optional[Tuple[int, int]] = None
    by_name: Dict[str, Tuple[int, int]] = {}

    def of(self, name: str) -> Optional[Tuple[int, int]]:
        """The resolution asked for the camera `name` - None: its own file's."""
        return self.by_name.get(name, self.default)


def parse_resolution(text: str) -> Tuple[int, int]:
    """"640x480" -> (640, 480). ValueError for anything else, or one out of RESOLUTION_RANGE."""
    match = _RESOLUTION_RE.match(text or "")
    if not match:
        raise ValueError(f"'{text}' ist keine Auflösung wie 640x480")
    width, height = int(match.group(1)), int(match.group(2))
    low, high = RESOLUTION_RANGE
    if not (low <= width <= high and low <= height <= high):
        raise ValueError(f"Auflösung {text.strip()} außerhalb von {low}..{high}")
    return width, height


def parse_resolutions(text: str) -> Resolutions:
    """--resolution: comma-separated, "WIDTHxHEIGHT" for every camera and "<name>=WIDTHxHEIGHT"
    for the camera of that name (its file's name with or without .json on the hand, its name for a
    fixed one - as --cameras names them) - "640x360", "cam94=224x224,fixed_1=640x360" or both
    together: the named ones theirs, the others the one without a name. Empty: each camera its own
    file's. ValueError says what is wrong (argparse puts the option before it)."""
    default = None
    by_name: Dict[str, Tuple[int, int]] = {}
    for part in (text or "").split(","):
        part = part.strip()
        if not part:
            continue
        name, sep, value = part.rpartition("=")
        if not sep:
            if default is not None:
                raise ValueError(f"zweimal eine für alle Kameras ({part})")
            default = parse_resolution(value)
            continue
        name = Path(name.strip()).stem
        if not name:
            raise ValueError(f"{part}: vor dem = fehlt der Name der Kamera")
        if name in by_name:
            raise ValueError(f"die Kamera {name} zweimal")
        try:
            by_name[name] = parse_resolution(value)
        except ValueError as e:
            raise ValueError(f"{name}: {e}") from None
    return Resolutions(default, by_name)


def asked_resolution(resolutions: Optional[Resolutions], name: str) -> Optional[Tuple[int, int]]:
    """The resolution --resolution asks of the camera `name` - None: its own file's."""
    return resolutions.of(name) if resolutions else None


def check_resolutions(resolutions: Optional[Resolutions], setup) -> None:
    """ValueError for a camera named in --resolution that the setup has not (setups.Setup or None)."""
    if not resolutions or not resolutions.by_name:
        return
    names = setup_camera_names(setup) + fixed_camera_names(setup)
    unknown = [name for name in resolutions.by_name if name not in names]
    if unknown:
        raise ValueError(
            f"--resolution {', '.join(unknown)}: "
            + (f"die Aufstellung hat die Kameras {', '.join(names)}" if names else "keine Kamera der Aufstellung"))


def render_resolution(real: Optional[RealCamera], resolution: Optional[Tuple[int, int]]) -> Tuple[int, int]:
    """The scene camera's resolution: the one asked for, else the real camera's (without one, the
    scene_sampler's). Any aspect ratio: the scene camera sees the middle of the real camera's
    picture that has it (render_fx)."""
    if real is None:
        return resolution or DEFAULT_RESOLUTION
    return resolution or (real.width, real.height)


def render_fx(real: RealCamera, resolution: Tuple[int, int]) -> float:
    """The scene camera's fx at `resolution`: the largest middle part of the real camera's picture
    with its aspect ratio, scaled to it - the real camera's own one whole, a square one from
    1280x720 its middle 720x720 (the field of view 58° x 58° instead of 89° x 58°). The real
    images' remap onto the scene camera's K cuts out the same part (README)."""
    width, height = resolution
    return real.fx * max(width / real.width, height / real.height)


def render_principal_point(real: RealCamera, resolution: Tuple[int, int]) -> Tuple[float, float]:
    """The scene camera's principal point at `resolution`, in the same part of the real camera's
    picture as render_fx: the real one moved with that part's middle and scaled with it."""
    width, height = resolution
    scale = max(width / real.width, height / real.height)
    return width / 2 + (real.ppx - real.width / 2) * scale, height / 2 + (real.ppy - real.height / 2) * scale


def check_hand(real: RealCamera, name: str) -> None:
    """A camera on the hand needs the real camera's hand-eye calibration."""
    if real.hand_eye is None:
        raise ValueError(
            f"Die Kamera {name} an der Hand braucht die Hand-Eye-Kalibrierung der echten Kamera "
            "(hand_eye in ihrer Datei)")


# --cameras: every camera of the setup
ALL_CAMERAS = "all"
# A setup's camera standing still next to the robot (setups.FixedCamera) - its Recorded.view
FIXED_VIEW = "fixed"


# A setup's camera on the robot's hand (setups.Setup.cameras) - its Recorded.view
HAND_VIEW = "hand"


class Recorded(NamedTuple):
    """A camera a demo records with: its name (the images' in an episode, unique among them), the
    real camera whose lens it has, and where it is: HAND_VIEW - where its hand-eye calibration
    puts it on the flange - or FIXED_VIEW - then `fixed`, the setup's setups.FixedCamera, says
    where."""
    name: str
    real: RealCamera
    view: str
    fixed: Optional[object] = None


def setup_camera_names(setup) -> List[str]:
    """The names of a setup's cameras on the hand (setups.Setup.cameras), in its order."""
    return [mount.name for mount in setup.cameras] if setup is not None else []


def fixed_camera_names(setup) -> List[str]:
    """The names of a setup's fixed cameras (setups.Setup.fixed_cameras), in its order."""
    return [camera.name for camera in getattr(setup, "fixed_cameras", ())] if setup is not None else []


def chosen_names(text: str, setup) -> List[str]:
    """--cameras: which of the setup's cameras - all, or names (with or without .json),
    comma-separated: of those on the hand, then of the fixed ones, in the setup's order. ValueError
    for a name the setup has not."""
    names = setup_camera_names(setup) + fixed_camera_names(setup)
    text = (text or ALL_CAMERAS).strip()
    if text == ALL_CAMERAS:
        return names
    wanted = [Path(part.strip()).stem for part in text.split(",") if part.strip()]
    unknown = [name for name in wanted if name not in names]
    if unknown:
        raise ValueError(
            f"--cameras {', '.join(unknown)}: die Aufstellung hat "
            + (f"die Kameras {', '.join(names)}" if names else "keine eigene Kamera"))
    if not wanted:
        raise ValueError(f"--cameras: {ALL_CAMERAS} oder Namen der Kameras der Aufstellung")
    return [name for name in names if name in wanted]


def recorded(setup, cameras: str) -> List[Recorded]:
    """The cameras a demo records with (demo_setup.py: --setup, --cameras): the setup's chosen
    ones - those on the hand first, each with its own file's lens and hand-eye calibration, then
    the fixed ones, each with its own file's lens and the pose the setup gives it. None without a
    setup or for a setup without a camera (a recording needs one: demo_setup.check_setup).
    ValueError for what cannot be recorded."""
    if setup is None:
        return []
    chosen = chosen_names(cameras, setup)
    result = []
    files = {mount.name: mount.file for mount in setup.cameras}
    for name in setup_camera_names(setup):
        if name in chosen:
            real = load(str(Path("cameras") / files[name]))
            check_hand(real, name)
            result.append(Recorded(name, real, HAND_VIEW))
    for camera in getattr(setup, "fixed_cameras", ()):
        if camera.name in chosen:
            result.append(Recorded(camera.name, load(str(Path("cameras") / camera.file)), FIXED_VIEW, camera))
    return result


def ros_topics(cameras) -> Dict[str, str]:
    """Where each camera's images are in an episode (Recorded or SceneCamera, by name): the real
    camera's topics, as its file has them ("topic"), and for a file without or a second camera with
    the same file /flange_camera/<name> on the hand, /top_camera/<name> next to the robot."""
    topics: Dict[str, str] = {}
    for camera in cameras:
        topic = camera.real.topic if camera.real else None
        if topic is None or topic in topics.values():
            name = re.sub(r"[^A-Za-z0-9_]", "_", camera.name)
            name = f"cam_{name}" if name[:1].isdigit() else name
            topic = f"/{'flange' if camera.view == HAND_VIEW else 'top'}_camera/{name}"
        topics[camera.name] = topic
    return topics


def available() -> List[str]:
    """The camera files in cameras/, relative to demo_recorder/ (as load() takes them)."""
    return sorted(str(path.relative_to(DEMO_DIR)) for path in CAMERAS_DIR.glob("*.json"))
