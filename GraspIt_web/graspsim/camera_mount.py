"""The camera on the robot's hand, for the motion planner: the collision spheres that keep it - and
what holds it - clear of everything.

cuRobo plans with the spheres of its robot config, and those know the robot and its gripper only:
a camera on the flange (scene_camera.py, view hand) would fly straight through the objects
and see nothing. So a setup (setups.Setup.camera) names its camera, a file in cameras/
(demo_recorder/cameras, or GRASPIT_CAMERAS_DIR) - the file the demo recorder reads as well
(real_camera.py), which holds where the camera is and, for the planner, what it is:

    {"hand_eye": {"position": [x, y, z], "orientation_xyzw": [x, y, z, w]},
     "collision": {"body_size": [0.042, 0.042, 0.023],  # the housing along the optical frame's axes
                   "body_center": [0.0, 0.0, -0.0078],  # its centre in the optical frame
                   "mount_width": 0.04,                 # what holds it, across
                   "margin": 0.01}}                     # kept clear around all of it

All in metres; hand_eye is the optical frame (OpenCV: x right, y down, z forward) in the flange's.

Everything else follows from those numbers wherever the camera is put (spheres):

    housing     a box grown by the margin, divided into cells, each inside one sphere: the whole
                box is covered, whatever the spheres stick out beyond it
    holder      a straight row of spheres from the box to the gripper's nearest sphere, covering a
                rod of mount_width across grown by the margin, so that there is no gap between
                the two - none where the box reaches the gripper anyway

The spheres go on a link of their own (LINK), fixed to the flange (extra_links in cuRobo's robot
config, apply): the frame of hand_eye, so a camera's numbers go in as they are; turning or
stretching the gripper (controller.py) leaves them alone, since the camera stays where it is on the
flange; and whether they may touch the links next to them is a matter of those links alone, not of
all that is on the gripper's link - cuRobo checks them against everything but LINKS[robot].ignore.

A setup may have several cameras on the hand (setups.Setup.cameras): the spheres of all of them
go on LINK, each with a holder of its own to the gripper - fixed to the flange, they never move
against each other.

A setup's cameras count as part of the setup: to_dict() has the numbers, so another calibration in
a file means another setup, and graspsim plans its scenes anew (setups.output_made_for) - what
was planned for the cameras as they were then does not count any more.

Standard library only: the APIs read it without Isaac Sim.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, NamedTuple, Optional, Sequence, Tuple

CAMERAS_DIR = Path(
    os.environ.get("GRASPIT_CAMERAS_DIR", Path(__file__).resolve().parents[1] / "demo_recorder" / "cameras")
)
# The link the spheres go on
LINK = "camera_mount"
# Across the housing's thickness one cell; along its other axes cells of at most this share of it.
CELL_SHARE = 0.6
# The holder's spheres stand this share of the rod's radius apart.
ROW_SHARE = 1.0
# Numbers written to cuRobo's config: centres to this many decimals, radii rounded up by as much -
# a sphere never covers less than was worked out for it [m]
DECIMALS = 5
_RADIUS_ROUNDING = 2 * 10 ** -DECIMALS

Vector = Tuple[float, float, float]


class RobotLinks(NamedTuple):
    # cuRobo's link with the frame of the flange, which hand_eye is relative to - demo_recorder/
    # robot_specs.py's flange, as it stands in cuRobo's URDF. The UR5e's wrist_3_link has the frame
    # of Isaac Sim's tool0: the tool0 of cuRobo's URDF is 0.145 m further out (robot.py: UR5E_SPEC).
    parent: str
    # cuRobo's link with the spheres of the gripper's body, and how far its frame is turned about
    # the flange's z [deg]
    gripper: str
    gripper_yaw: float
    # Links fixed to the flange, or moving with the gripper right beside the holder: the camera's
    # spheres are not checked against them. Any other, as any link of the arm, is checked.
    ignore: Tuple[str, ...]


LINKS: Dict[str, RobotLinks] = {
    "franka": RobotLinks(
        "panda_link8", "panda_hand", -45.0,
        ("panda_link7", "panda_hand", "panda_leftfinger", "panda_rightfinger", "attached_object"),
    ),
    "ur5e": RobotLinks("wrist_3_link", "wrist_3_link", 0.0, ("wrist_3_link",)),
}


def _numbers(value, count: int, what: str) -> Tuple[float, ...]:
    try:
        numbers = tuple(float(v) for v in value)
    except (TypeError, ValueError):
        numbers = ()
    if len(numbers) != count or not all(math.isfinite(v) for v in numbers):
        raise ValueError(f"{what}: {count} Zahlen erwartet, nicht {value!r}")
    return numbers


def _length(value, what: str) -> float:
    (number,) = _numbers([value], 1, what)
    if number < 0:
        raise ValueError(f"{what}: {number:g} ist negativ")
    return number


@dataclass(frozen=True)
class CameraMount:
    # Its file's name in CAMERAS_DIR
    file: str
    # The optical frame in the flange's
    position: Vector
    orientation_xyzw: Tuple[float, float, float, float]
    # The housing along the optical frame's axes and its centre there [m]
    body_size: Vector
    body_center: Vector
    # What holds it, across [m]
    mount_width: float
    # Kept clear around housing and holder [m]
    margin: float

    @property
    def name(self) -> str:
        """Its file's name without .json: what the demo recorder calls its images."""
        return Path(self.file).stem

    def to_dict(self) -> dict:
        """Every number of it: a setup with other ones is another setup (module docstring)."""
        return {
            "file": self.file,
            "position": list(self.position),
            "orientation_xyzw": list(self.orientation_xyzw),
            "body_size": list(self.body_size),
            "body_center": list(self.body_center),
            "mount_width": self.mount_width,
            "margin": self.margin,
        }

    def to_flange(self, point: Sequence[float]) -> Vector:
        """A point of the optical frame in the flange's."""
        x, y, z = _rotate(self.orientation_xyzw, point)
        return x + self.position[0], y + self.position[1], z + self.position[2]

    def from_flange(self, point: Sequence[float]) -> Vector:
        """A point of the flange's frame in the optical frame."""
        x, y, z, w = self.orientation_xyzw
        return _rotate((-x, -y, -z, w), [p - q for p, q in zip(point, self.position)])


def _rotate(quaternion: Sequence[float], vector: Sequence[float]) -> Vector:
    """`vector` turned by a unit quaternion (x, y, z, w)."""
    x, y, z, w = quaternion
    vx, vy, vz = vector
    # t = 2 q x v; v' = v + w t + q x t
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def parse(file: str, data) -> CameraMount:
    """A camera file's content as a CameraMount; ValueError says what is wrong with it."""
    if not isinstance(data, dict) or not isinstance(data.get("hand_eye"), dict):
        raise ValueError(f"Kamera {file}: ohne hand_eye - die Kamera sitzt nicht an der Hand")
    collision = data.get("collision")
    if not isinstance(collision, dict):
        raise ValueError(f"Kamera {file}: ohne collision - Gehäuse und Halterung sind nicht angegeben (camera_mount.py)")
    hand_eye = data["hand_eye"]
    what = f"Kamera {file}"
    quaternion = _numbers(hand_eye.get("orientation_xyzw"), 4, f"{what}: hand_eye.orientation_xyzw")
    norm = math.sqrt(sum(v * v for v in quaternion))
    if abs(norm - 1.0) > 0.01:
        raise ValueError(f"{what}: hand_eye.orientation_xyzw ist kein Einheitsquaternion")
    size = _numbers(collision.get("body_size"), 3, f"{what}: collision.body_size")
    if min(size) <= 0:
        raise ValueError(f"{what}: collision.body_size muss in allen Richtungen größer als 0 sein")
    return CameraMount(
        file=file,
        position=_numbers(hand_eye.get("position"), 3, f"{what}: hand_eye.position"),
        orientation_xyzw=tuple(v / norm for v in quaternion),
        body_size=size,
        body_center=_numbers(collision.get("body_center", (0.0, 0.0, 0.0)), 3, f"{what}: collision.body_center"),
        mount_width=_length(collision.get("mount_width", 0.0), f"{what}: collision.mount_width"),
        margin=_length(collision.get("margin", 0.0), f"{what}: collision.margin"),
    )


def load(camera) -> Optional[CameraMount]:
    """A setup's `camera`: a file's name (with or without cameras/ before it), as to_dict() has it
    or empty - None - read from the file as it is now. ValueError says what is wrong with it."""
    if isinstance(camera, dict):
        camera = camera.get("file")
    if not camera:
        return None
    if not isinstance(camera, str):
        raise ValueError(f"camera {camera!r}: der Name einer Datei in cameras/")
    name = Path(camera).name
    path = CAMERAS_DIR / name
    try:
        data = json.loads(path.read_text())
    except OSError:
        raise ValueError(f"Kamera {name} gibt es nicht ({CAMERAS_DIR})") from None
    except json.JSONDecodeError as e:
        raise ValueError(f"Kamera {name} ist kein JSON: {e}") from None
    return parse(name, data)


def available() -> List[str]:
    """The cameras a setup can name: the files in CAMERAS_DIR that have what the planner needs."""
    names = []
    try:
        paths = sorted(CAMERAS_DIR.glob("*.json"))
    except OSError:
        return names
    for path in paths:
        try:
            load(path.name)
        except ValueError:
            continue
        names.append(path.name)
    return names


def turned(spheres: Sequence[dict], yaw: float) -> List[dict]:
    """Collision spheres as cuRobo's config has them, in the frame `yaw` degrees further about z -
    without the placeholders of radius 0 or less."""
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    result = []
    for sphere in spheres:
        x, y, z = (float(v) for v in sphere["center"])
        if float(sphere["radius"]) > 0:
            result.append({"center": [c * x - s * y, s * x + c * y, z], "radius": float(sphere["radius"])})
    return result


def _sphere(center: Sequence[float], radius: float) -> dict:
    return {
        "center": [round(float(v), DECIMALS) for v in center],
        "radius": round(radius + _RADIUS_ROUNDING, DECIMALS),
    }


def body_spheres(mount: CameraMount) -> List[dict]:
    """Spheres in the flange's frame, each around one cell of the housing grown by the margin."""
    size = [s + 2 * mount.margin for s in mount.body_size]
    thinnest = min(size)
    counts = [1 if s <= thinnest else math.ceil(s / (CELL_SHARE * thinnest)) for s in size]
    cell = [s / n for s, n in zip(size, counts)]
    radius = math.sqrt(sum((c / 2) ** 2 for c in cell))
    spheres = []
    for i in range(counts[0]):
        for j in range(counts[1]):
            for k in range(counts[2]):
                offset = [(n + 0.5) * c - s / 2 for n, c, s in zip((i, j, k), cell, size)]
                center = [o + c for o, c in zip(offset, mount.body_center)]
                spheres.append(_sphere(mount.to_flange(center), radius))
    return spheres


def _nearest_on_body(mount: CameraMount, point: Sequence[float]) -> Vector:
    """The point of the housing grown by the margin that is nearest `point` - both in the flange's
    frame."""
    local = mount.from_flange(point)
    half = [s / 2 + mount.margin for s in mount.body_size]
    clamped = [
        min(max(p - c, -h), h) + c for p, c, h in zip(local, mount.body_center, half)
    ]
    return mount.to_flange(clamped)


def holder_spheres(mount: CameraMount, gripper: Sequence[dict]) -> List[dict]:
    """A row of spheres, in the flange's frame, from the housing to the nearest of the gripper's
    spheres (`gripper`: in the flange's frame): together they cover a rod of mount_width across,
    grown by the margin. None where the housing reaches the gripper, or without a mount_width."""
    if not mount.mount_width or not gripper:
        return []
    rod = mount.mount_width / 2 + mount.margin
    best = None
    for sphere in gripper:
        start = _nearest_on_body(mount, sphere["center"])
        distance = math.dist(start, sphere["center"])
        gap = distance - sphere["radius"]
        if best is None or gap < best[0]:
            best = gap, start, sphere["center"], distance
    gap, start, target, distance = best
    if gap <= 0:
        return []
    step = ROW_SHARE * rod
    count = max(1, math.ceil(gap / step))
    # With spheres step apart each covers the rod up to half a step along it
    spacing = gap / count
    radius = math.sqrt(rod ** 2 + (spacing / 2) ** 2)
    return [
        _sphere([s + (t - s) * (gap * i / count) / distance for s, t in zip(start, target)], radius)
        for i in range(count + 1)
    ]


def spheres(mount: CameraMount, gripper: Sequence[dict]) -> List[dict]:
    """All of the camera's spheres, in the flange's frame. `gripper`: the spheres of the gripper's
    body in the same frame (turned)."""
    return body_spheres(mount) + holder_spheres(mount, gripper)


def gripper_spheres(raw: Sequence[dict], robot: str, tcp_yaw: float = 0.0) -> List[dict]:
    """The spheres of the gripper's link as the config has them (`raw`), in the flange's frame -
    a gripper mounted turned by `tcp_yaw` [deg] turned with it (RobotSpec.tcp_yaw). The page's
    preview and the planner come to the same spheres this way."""
    return turned(raw, LINKS[robot].gripper_yaw + tcp_yaw)


def apply(robot_cfg: dict, mounts: Sequence[CameraMount], robot: str, tcp_yaw: float = 0.0) -> List[dict]:
    """Adds the cameras to cuRobo's robot config: LINK, fixed to the flange, with the spheres of
    all of them. `robot_cfg`: with kinematics.collision_spheres read, a dict by link (not yet
    stretched or turned, controller.py: it leaves LINK alone either way). Returns the spheres."""
    if robot not in LINKS:
        raise ValueError(f"Kamera an {robot}: nur an {', '.join(LINKS)}")
    links = LINKS[robot]
    kinematics = robot_cfg["kinematics"]
    by_link = kinematics.get("collision_spheres")
    if not isinstance(by_link, dict) or links.gripper not in by_link:
        raise ValueError(f"Kollisionssphären von {links.gripper} nicht in der Config: die Kamera braucht sie dort")
    gripper = gripper_spheres(by_link[links.gripper], robot, tcp_yaw)
    added = [sphere for mount in mounts for sphere in spheres(mount, gripper)]
    by_link[LINK] = added
    kinematics["extra_links"] = {
        **(kinematics.get("extra_links") or {}),
        LINK: {
            "parent_link_name": links.parent,
            "link_name": LINK,
            "joint_name": f"{LINK}_joint",
            "joint_type": "FIXED",
            "fixed_transform": [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        },
    }
    names = list(kinematics["collision_link_names"])
    kinematics["collision_link_names"] = names + [LINK]
    # Both ways round: which of them cuRobo looks at depends on the order of the links
    ignore = {key: list(value) for key, value in (kinematics.get("self_collision_ignore") or {}).items()}
    near = [link for link in links.ignore if link in names]
    ignore[LINK] = near
    for link in near:
        ignore.setdefault(link, []).append(LINK)
    kinematics["self_collision_ignore"] = ignore
    kinematics["self_collision_buffer"] = {**(kinematics.get("self_collision_buffer") or {}), LINK: 0.0}
    return added
