"""Where a setup's fixed camera (graspsim/setups.py: FixedCamera) stands in a scene: its pose from
the robot's origin (base_link on the table top) along the world's axes - the robot's yaw does not
turn it - moved and turned at random by up to its scatter, then in the world.

The scatter is drawn once per scene and camera - the same for the same --seed, scene (by its name)
and camera name, built to look at or recorded: the position uniformly within a ball of radius
scatter_position, the orientation turned about a uniformly random axis by an angle uniformly
between 0 and scatter_angle (about the camera's own centre). Every episode has the pose the camera
had in /tf_static, in the robot's `base` as the other poses there; its description (grasp.json) has
the pose as given and scattered, and the offset.

numpy only: tested without Isaac Sim.
"""

from __future__ import annotations

import hashlib
import math
import os
from typing import NamedTuple, Optional, Sequence

import numpy as np

# Where the optical axis is taken to end when it does not come down to the table top [m]
LOOK_DISTANCE = 1.0
# What a fixed camera's pose is given in, as the episodes' meta names it: from the robot's origin
# (base_link on the table top) along the world's axes - not turned with the robot's yaw
FRAME = "robot_origin_world_axes"


class Placed(NamedTuple):
    """A fixed camera where a scene has it: its optical frame (OpenCV axes) in the world -
    position and orientation (w, x, y, z), as Isaac Sim takes them - the point its optical axis
    meets the table top at (or LOOK_DISTANCE along it), and, for the episodes, `relative`: the pose
    from the robot's origin along the world's axes it was given, the one it got and the scatter
    between them."""
    position: np.ndarray
    orientation_wxyz: np.ndarray
    target: np.ndarray
    relative: dict


def scatter_rng(seed: int, scene_dir: str, name: str) -> np.random.Generator:
    """The scatter of camera `name` in a scene: the same for the same seed, scene (by its
    directory's name) and camera - another camera added does not change it."""
    key = f"{seed}:{os.path.basename(os.path.normpath(scene_dir))}:{name}"
    return np.random.default_rng(int.from_bytes(hashlib.sha256(key.encode()).digest()[:8], "little"))


def quat_multiply(a: Sequence[float], b: Sequence[float]) -> np.ndarray:
    """a * b, both (x, y, z, w): b turned, then a."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def quat_matrix(q: Sequence[float]) -> np.ndarray:
    """The rotation matrix of (x, y, z, w)."""
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _unit(rng: np.random.Generator) -> np.ndarray:
    """A direction, uniformly on the sphere."""
    v = rng.normal(size=3)
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else np.array([0.0, 0.0, 1.0])


def scattered(camera, rng: Optional[np.random.Generator]):
    """(position, orientation (x, y, z, w), offset [m, x y z], turn [deg]) of `camera` from the
    robot's origin along the world's axes, scattered by `rng` (None: as given)."""
    position = np.asarray(camera.position, dtype=float)
    orientation = np.asarray(camera.orientation_xyzw, dtype=float)
    offset, turn = np.zeros(3), 0.0
    if rng is not None and camera.scatter_position > 0:
        offset = _unit(rng) * camera.scatter_position * rng.random() ** (1 / 3)
    if rng is not None and camera.scatter_angle > 0:
        turn = camera.scatter_angle * rng.random()
        half = math.radians(turn) / 2
        orientation = quat_multiply([*(_unit(rng) * math.sin(half)), math.cos(half)], orientation)
    return position + offset, orientation / np.linalg.norm(orientation), offset, turn


def place(camera, rng: Optional[np.random.Generator], base: Sequence[float]) -> Placed:
    """`camera` (setups.FixedCamera) in the world of a scene whose robot base stands at `base`
    (x, y, z: on the table top) - from there along the world's axes, whichever way the robot
    looks - scattered by `rng`."""
    position, world, offset, turn = scattered(camera, rng)
    world_position = np.asarray(base, dtype=float) + position
    # Where the optical axis (z) comes down to the table top - the base's height
    axis = quat_matrix(world)[:, 2]
    drop = world_position[2] - float(base[2])
    distance = drop / -axis[2] if axis[2] < -0.05 and drop > 0 else LOOK_DISTANCE
    target = world_position + axis * min(distance, 10.0)
    return Placed(
        position=world_position,
        orientation_wxyz=np.array([world[3], world[0], world[1], world[2]]),
        target=target,
        relative={
            "frame": FRAME,
            "given": camera.to_dict(),
            "position": [round(float(v), 5) for v in position],
            "orientation_xyzw": [round(float(v), 6) for v in world],
            "offset": [round(float(v), 5) for v in offset],
            "turn_deg": round(float(turn), 3),
        },
    )
