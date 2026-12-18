import re

import numpy as np
import trimesh

# Constants
DEFAULT_GRIPPER_COLOR = [0, 0, 255]
MARKER_RADIUS = 0.001
AXIS_SCALE = 0.07

# The grippers grasps can be sampled for (main.py --gripper). Each:
#   mesh           what the grasps are checked against for collisions - convex pieces, in a frame
#                  with the approach along z and the fingers opening along y
#   width          how far apart the fingers are open: contacts farther apart are no grasp
#   total_length   from the mesh's frame along z to the grasp point between the fingers, plus
#                  MARKER_RADIUS (which the placement takes off again)
#   base_height, finger_length   the simplified model (custom=True)
GRIPPERS = {
    "franka": {
        "label": "Franka Hand",
        "mesh": "gripper/franka_gripper_conv.stl",
        "width": 0.08,  # 80mm
        "total_length": 0.127 - 0.009 - 0.009 - 0.0045,
        "base_height": 0.0659999996,
        "finger_length": 0.05,
    },
    # The Robotiq Hand-E as GraspSim and the demo recorder mount it on the UR5e
    # (graspsim/robot.py: UR5E_SPEC), made by tools/hand_e_collision.py: its frame is UR's tool0,
    # the fingers 50 mm apart - open as GraspSim starts them - and the grasp point is the UR5e's
    # TCP, 0.145 m out (UR5E_SPEC.tcp_offset).
    "hand_e": {
        "label": "Robotiq Hand-E",
        "mesh": "gripper/hand_e_conv.stl",
        "width": 0.05,  # 50mm
        "total_length": 0.145 + MARKER_RADIUS,
        "base_height": 0.105,
        "finger_length": 0.04,
    },
}
DEFAULT_GRIPPER = "franka"

# Gripper variants (graspsim/fingers.py, whose numbers these are): the Hand-E with its fingers
# --finger_extension mm longer (or shorter), as a setup of the page's "Roboter am Tisch" has them.
# Stretched is what sticks out of the housing, along the approach (z, in tool0's frame - the mesh's):
# every z beyond FINGER_BASE goes to FINGER_BASE + (z - FINGER_BASE) * scale, the fingertips
# FINGER_TIP out by the extension, the grasp point between the pads with them. A variant is a
# gripper of its own: "hand_e_finger20mm", its grasps grasps_hand_e_finger20mm.hdf5.
FINGER_GRIPPER = "hand_e"
FINGER_BASE = 0.10475
FINGER_TIP = 0.15175
MIN_FINGER_EXTENSION = -20
MAX_FINGER_EXTENSION = 100
_VARIANT = re.compile(r"^" + FINGER_GRIPPER + r"_finger(-?[1-9][0-9]*)mm$")


def finger_scale(extension: int) -> float:
    return (FINGER_TIP - FINGER_BASE + extension / 1000.0) / (FINGER_TIP - FINGER_BASE)


def stretch(z, extension: int):
    """Where a point (array) at `z` along the approach goes with the fingers `extension` mm longer."""
    if not extension:
        return z
    return np.where(z > FINGER_BASE, FINGER_BASE + (z - FINGER_BASE) * finger_scale(extension), z)


def check_extension(gripper: str, extension: int) -> int:
    """--finger_extension for `gripper`; ValueError says what is wrong with it."""
    if not MIN_FINGER_EXTENSION <= extension <= MAX_FINGER_EXTENSION:
        raise ValueError(f"--finger_extension {extension}: von {MIN_FINGER_EXTENSION} bis {MAX_FINGER_EXTENSION} mm")
    if extension and gripper != FINGER_GRIPPER:
        raise ValueError(f"--finger_extension: nur für den {GRIPPERS[FINGER_GRIPPER]['label']} ({FINGER_GRIPPER}), "
                         f"nicht für {gripper}")
    return extension


def variant_key(gripper: str, extension: int = 0) -> str:
    """The gripper with its fingers `extension` mm longer: hand_e_finger20mm (0: the gripper itself)."""
    return f"{gripper}_finger{extension}mm" if extension else gripper


def parse_key(key: str):
    """(gripper, finger extension) of a gripper or variant key; ValueError for anything else."""
    if key in GRIPPERS:
        return key, 0
    match = _VARIANT.match(key or "")
    if match:
        return FINGER_GRIPPER, check_extension(FINGER_GRIPPER, int(match[1]))
    raise ValueError(f"Greifer {key!r} gibt es nicht - {', '.join(GRIPPERS)}, oder {FINGER_GRIPPER}_finger<mm>mm")


def grasp_filename(key: str) -> str:
    """The grasps file of a gripper or variant beside a scene.yaml: grasps.hdf5 (the Franka's, as
    always), grasps_hand_e.hdf5, grasps_hand_e_finger20mm.hdf5."""
    gripper, _extension = parse_key(key)
    return "grasps.hdf5" if gripper == DEFAULT_GRIPPER else f"grasps_{key}.hdf5"


def gripper_label(key: str) -> str:
    gripper, extension = parse_key(key)
    return GRIPPERS[gripper]["label"] + (f", Finger {extension:+d} mm" if extension else "")

# The Franka's, as before there was a choice
DEFAULT_GRIPPER_PATH = GRIPPERS[DEFAULT_GRIPPER]["mesh"]
GRIPPER_WIDTH = GRIPPERS[DEFAULT_GRIPPER]["width"]


class Gripper:
    """Represents a gripper (GRIPPERS: the Franka Hand, the Robotiq Hand-E) as a mesh for
    collision checking."""

    def __init__(self, custom: bool = False, gripper_path: str = None, kind: str = DEFAULT_GRIPPER):
        """
        Initializes the gripper.

        Args:
            custom: If True, a simplified cylinder-based gripper is created.
                    If False, the STL mesh is loaded.
            gripper_path: Path to the gripper STL file (only used when custom=False) - by
                    default the one of `kind`.
            kind: Which gripper (a key of GRIPPERS), or a variant of it with longer fingers
                    (variant_key: hand_e_finger20mm) - its mesh, grasp point and simplified
                    fingers stretched (stretch).
        """
        gripper, extension = parse_key(kind)
        spec = GRIPPERS[gripper]
        self.kind = kind
        self.finger_extension = extension
        self.name = "gripper"
        self.color = DEFAULT_GRIPPER_COLOR
        self.width = spec["width"]
        self.marker_radius = MARKER_RADIUS
        self.base_height = spec["base_height"]
        self.finger_length = float(stretch(spec["base_height"] + spec["finger_length"], extension)) - spec["base_height"]

        if custom:
            self.marker = trimesh.util.concatenate(self._create_custom_gripper())
            self.magnitude = np.linalg.norm(
                self.marker.center_mass - self.get_grasp_center_point()
            )
            base_length = np.linalg.norm(np.subtract(self._base1[0], self._base1[1]))
            finger_length = np.linalg.norm(np.subtract(self._left[0], self._left[1]))
            self.gripper_total_length = base_length + finger_length
        else:
            self.marker = trimesh.load(gripper_path or spec["mesh"])
            self.gripper_total_length = spec["total_length"]
            if extension:
                vertices = self.marker.vertices.copy()
                vertices[:, 2] = stretch(vertices[:, 2], extension)
                self.marker.vertices = vertices
                # The grasp point between the pads, less the marker radius the placement takes off
                self.gripper_total_length = (
                    float(stretch(spec["total_length"] - MARKER_RADIUS, extension)) + MARKER_RADIUS
                )

        self.marker.visual.face_colors = self.color
        self.axis = trimesh.creation.axis(origin_color=[1.0, 0, 0])
        self.axis.apply_scale(AXIS_SCALE)

    def _create_custom_gripper(self) -> list:
        """
        Creates a simplified gripper from cylinders.

        Returns:
            List of trimesh cylinders (base1, base2, right finger, left finger).
        """
        y_offset = self.width / 2 + self.marker_radius

        self._left = [
            [0, y_offset, self.base_height],
            [0, y_offset, self.base_height + self.finger_length],
        ]
        self._right = [
            [0, -y_offset, self.base_height],
            [0, -y_offset, self.base_height + self.finger_length],
        ]
        self._base1 = [
            [0, 0, 0],
            [0, 0, self.base_height],
        ]
        self._base2 = [
            [0, -y_offset, self.base_height],
            [0, y_offset, self.base_height],
        ]

        cfl = trimesh.creation.cylinder(radius=self.marker_radius, segment=self._left)
        cfr = trimesh.creation.cylinder(radius=self.marker_radius, segment=self._right)
        cb1 = trimesh.creation.cylinder(radius=self.marker_radius, segment=self._base1)
        cb2 = trimesh.creation.cylinder(radius=self.marker_radius, segment=self._base2)

        return [cb1, cb2, cfr, cfl]

    def get_grasp_center_point(self) -> np.ndarray:
        """
        Computes the center point of the grasp area.

        Returns:
            Center point between the fingertips and finger bases.
        """
        points = [
            self._right[1],
            self._left[1],
            self._right[0],
            self._left[0],
        ]
        center_point = np.mean(points, axis=0)
        return center_point

    def transform(self, matrix: np.ndarray) -> None:
        """
        Applies a transformation matrix to the gripper and its axis.

        Args:
            matrix: 4x4 homogeneous transformation matrix.
        """
        self.marker.apply_transform(matrix)
        self.axis.apply_transform(matrix)
