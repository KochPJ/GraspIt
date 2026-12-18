"""Where the robot stands at the table - geometry on the table top, without Isaac Sim.

The robot stands on the table top at the height of its surface. What can be set is which way it
looks - its working direction, the yaw of its base x axis - and where on the table it stands: at an
anchor point of the table top (a corner, the middle of an edge, or the centre) plus an offset from
that point (Placement.spot). All of it is relative to the table's edges, so one setting fits every
table, whatever its size and height. A setup file (setups.py) holds one such placement.

The demo recorder keeps the robot at the world origin and moves the whole scene - table and
objects as the scene.yaml has them - until that spot is there (Placement.scene_shift); graspsim
puts the robot onto the spot instead. Robot and scene stand to each other the same way, so the
joint trajectories graspsim plans fit the demo.

By default (demo recorder) the robot looks towards -x and +y and stands on the corner behind it
(largest x, smallest y), a little inside both edges (its base_inset), working diagonally across
the table. The objects stay where the scene puts them, whether the robot reaches them or not.

graspsim's and demo_recorder's (which imports it from here). Standard library only: their APIs read
it without Isaac Sim. The page draws the same placement (web/src/lib/placement.js).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

# The robot's base (x, y): always the origin.
BASE = (0.0, 0.0)
# Its working direction by default [deg, from +x towards +y]: towards -x and +y.
DEFAULT_YAW_DEG = 135.0

# The anchor points of the table top: -1, 0, +1 for its smallest x, its middle, its largest x -
# and the same for y.
ANCHORS = {
    "xmax_ymin": (1, -1),
    "xmax": (1, 0),
    "xmax_ymax": (1, 1),
    "ymax": (0, 1),
    "xmin_ymax": (-1, 1),
    "xmin": (-1, 0),
    "xmin_ymin": (-1, -1),
    "ymin": (0, -1),
    "center": (0, 0),
}
# The anchor behind the robot, whichever way it looks (auto_anchor).
AUTO = "auto"


@dataclass(frozen=True)
class TableTop:
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    # Height of the surface
    z: float

    @staticmethod
    def from_aabb(aabb: Sequence[float]) -> "TableTop":
        """From a world-space bounding box (x_min, y_min, z_min, x_max, y_max, z_max)."""
        return TableTop(*(float(aabb[i]) for i in (0, 1, 3, 4, 5)))

    @property
    def center(self) -> Tuple[float, float]:
        return (self.x_min + self.x_max) / 2, (self.y_min + self.y_max) / 2

    @property
    def size(self) -> Tuple[float, float]:
        return self.x_max - self.x_min, self.y_max - self.y_min

    def point(self, anchor: str) -> Tuple[float, float]:
        """An anchor point of the surface (ANCHORS), in x and y."""
        (cx, cy), (sx, sy), (ax, ay) = self.center, self.size, ANCHORS[anchor]
        return cx + ax * sx / 2, cy + ay * sy / 2


def auto_anchor(yaw_deg: float) -> str:
    """The corner or edge behind the robot: its working direction turned round, to the nearest
    45° - looking towards -x and +y it stands on the corner of the largest x and smallest y. In
    degrees, so that the page (placement.js) rounds a yaw of exactly 22.5° the same way."""
    sector = math.floor((yaw_deg + 180.0) / 45.0 + 0.5) % 8
    angle = sector * math.pi / 4
    key = (round(math.cos(angle)), round(math.sin(angle)))
    return next(name for name, value in ANCHORS.items() if value == key)


def default_offset(anchor: str, inset: float) -> Tuple[float, float]:
    """The robot `inset` inside each edge its anchor lies on: its base fully on the table."""
    ax, ay = ANCHORS[anchor]
    # + 0.0: along an edge's middle 0.0, not -0.0
    return -ax * inset + 0.0, -ay * inset + 0.0


@dataclass(frozen=True)
class Placement:
    # Working direction [rad], from +x towards +y
    yaw: float
    # The table's anchor point the robot stands at (ANCHORS)
    anchor: str
    # The robot's base from that point, along x and y [m]
    offset: Tuple[float, float]

    @staticmethod
    def resolve(
        yaw_deg: float, anchor: str, offset: Optional[Sequence[float]], inset: float
    ) -> "Placement":
        """From demo_setup.py's options: anchor "auto" is the one behind the robot, no offset
        the robot's own `inset` inside the anchor's edges."""
        if anchor == AUTO:
            anchor = auto_anchor(yaw_deg)
        if offset is None:
            offset = default_offset(anchor, inset)
        return Placement(math.radians(yaw_deg), anchor, (float(offset[0]), float(offset[1])))

    @property
    def forward(self) -> Tuple[float, float]:
        """The working direction as a unit vector in x and y."""
        return math.cos(self.yaw), math.sin(self.yaw)

    def spot(self, table: TableTop) -> Tuple[float, float]:
        """Where on the table the robot's base stands, in the scene's x and y: the table's anchor
        point plus the offset."""
        px, py = table.point(self.anchor)
        return px + self.offset[0], py + self.offset[1]

    def scene_shift(self, table: TableTop) -> Tuple[float, float]:
        """The (dx, dy) the scene moves by so that the robot's spot comes to BASE."""
        sx, sy = self.spot(table)
        return BASE[0] - sx, BASE[1] - sy
