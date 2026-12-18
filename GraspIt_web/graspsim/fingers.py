"""Gripper variants: the UR5e's Robotiq Hand-E with longer (or shorter) fingers - a setup's
finger_extension (setups.Setup), in whole millimetres; 0 is the Hand-E as it comes.

A variant stretches what of the fingers sticks out of the housing along the approach axis, so that
the fingertips move out by the extension: in tool0's frame (UR's flange, z the approach) every z
beyond FINGER_BASE moves to FINGER_BASE + (z - FINGER_BASE) * scale, the rest stays (stretch). The
same mapping goes wherever the fingers are:

    Isaac Sim       graspsim and the demo recorder stretch the finger meshes of the Hand-E USD, their
                    colliders with them (robot.py: stretch_finger_prims)
    TCP             UR5E_SPEC.tcp_offset - the point between the finger pads the grasp poses are for -
                    stretched as well (RobotSpec.with_fingers): it stays where it was on the pads
    cuRobo          the finger spheres on wrist_3_link (controller.py: _stretch_finger_spheres)
    grasp sampler   its Hand-E mesh and grasp point (grasp_sampler/sampler/gripper.py, which repeats
                    the numbers here) - grasps for a variant go into their own file (grasp_file)
    page            the Hand-E of the 3D views (web/src/lib/handE.js, the same numbers)

Standard library only: the APIs read it without Isaac Sim.
"""

from typing import Optional

# In tool0's frame [m]: where the fingers come out of the housing (its front, the finger rail's
# cover: 0.0131 m along the Hand-E's own y beyond its base_link, which UR5E_SPEC.gripper_offset
# puts 0.09165 m out), and their tips (0.0601 m along its y) - measured in the Isaac Sim asset.
FINGER_BASE = 0.10475
FINGER_TIP = 0.15175
FINGER_LENGTH = FINGER_TIP - FINGER_BASE
# How far a setup may change them [mm]: shorter by 20 mm leaves 27 mm out of the housing.
MIN_EXTENSION = -20
MAX_EXTENSION = 100
# The robots whose gripper has these fingers: the UR5e's Hand-E (setups.TURNABLE_GRIPPER as well)
ROBOTS = ("ur5e",)
GRIPPER = "hand_e"


def check(value, robot: Optional[str] = None) -> int:
    """A finger extension as a setup takes it [mm]; ValueError says what is wrong with it."""
    if isinstance(value, float) and value.is_integer():
        value = int(value)
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"finger_extension {value!r}: ganze Millimeter")
    if not MIN_EXTENSION <= value <= MAX_EXTENSION:
        raise ValueError(f"finger_extension {value} mm: von {MIN_EXTENSION} bis {MAX_EXTENSION} mm")
    if value and robot is not None and robot not in ROBOTS:
        raise ValueError(f"finger_extension: nur beim {', '.join(ROBOTS)} (Robotiq Hand-E), nicht beim {robot}")
    return value


def scale(extension: int) -> float:
    """How much longer the part beyond FINGER_BASE gets."""
    return (FINGER_LENGTH + extension / 1000.0) / FINGER_LENGTH


def stretch(z: float, extension: int) -> float:
    """Where a point at `z` along tool0's z goes with the fingers `extension` mm longer."""
    if not extension or z <= FINGER_BASE:
        return z
    return FINGER_BASE + (z - FINGER_BASE) * scale(extension)


def key(extension: int) -> str:
    """The variant's name, as the grasp sampler's --gripper and grasp files have it: hand_e,
    hand_e_finger20mm, hand_e_finger-10mm."""
    return GRIPPER if not extension else f"{GRIPPER}_finger{extension}mm"


def grasp_file(extension: int) -> str:
    """The grasp sampler's file of the variant beside a scene.yaml (grasp_sampler/sampler/sampler.py)."""
    return f"grasps_{key(extension)}.hdf5"


def label(extension: int) -> str:
    return "Robotiq Hand-E" + (f", Finger {extension:+d} mm" if extension else "")
