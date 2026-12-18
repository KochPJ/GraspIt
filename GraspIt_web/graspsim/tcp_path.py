"""Where the TCP goes along a trajectory - from its joints, by the arms' Denavit-Hartenberg
parameters - and how far it bends away from the straight line to the grasp (arc).

cuRobo plans in joint space: a straight line there is a curve for the TCP (the base turning swings
it round on a circle, shoulder and elbow on arcs), and the joints do not all keep pace. The demo
recorder takes the trajectories whose TCP goes straighter (demo_plan.choose_grasps, --max_arc).

The frames are the arms' own, not graspsim's world: only the TCP's way matters here, which the
base's place and turn leave as it is. Standard library only: the APIs read it without Isaac Sim.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

Vector = Tuple[float, float, float]


@dataclass(frozen=True)
class Arm:
    # Per arm joint (a [m], d [m], alpha [rad]); modified: Craig's convention (the Franka's
    # documentation), else the classic one (Universal Robots')
    dh: Tuple[Tuple[float, float, float], ...]
    modified: bool
    # The point graspsim plans with (cuRobo's ee_link) along the last frame's z [m]: the Franka's
    # right_gripper 0.207 m beyond panda_link7 (franka_panda.urdf: the flange 0.107, the hand 0.1);
    # the UR5e's wrist_3_link is the last frame itself.
    ee: float
    # The TCP beyond it along z without a setup that says otherwise (RobotSpec.tcp_offset) [m]
    tcp: float


ARMS = {
    # UR5e, Universal Robots' nominal DH parameters; the last frame is wrist_3_link/tool0, z out of
    # the flange
    "ur5e": Arm(
        dh=((0.0, 0.1625, math.pi / 2), (-0.425, 0.0, 0.0), (-0.3922, 0.0, 0.0),
            (0.0, 0.1333, math.pi / 2), (0.0, 0.0997, -math.pi / 2), (0.0, 0.0996, 0.0)),
        modified=False, ee=0.0, tcp=0.145,
    ),
    # Franka Panda, Franka's DH parameters; the last frame is panda_link7
    "franka": Arm(
        dh=((0.0, 0.333, 0.0), (0.0, 0.0, -math.pi / 2), (0.0, 0.316, math.pi / 2),
            (0.0825, 0.0, math.pi / 2), (-0.0825, 0.384, -math.pi / 2), (0.0, 0.0, math.pi / 2),
            (0.088, 0.0, math.pi / 2)),
        modified=True, ee=0.207, tcp=0.0,
    ),
}


def tcp_position(arm: Arm, joints: Sequence[float], tcp: float) -> Vector:
    """The TCP for the arm joints `joints` (the articulation's first ones), `tcp` [m] beyond the
    ee point along its z."""
    # Rotation (rows) and position of the frame so far
    r = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    p = [0.0, 0.0, 0.0]
    for (a, d, alpha), q in zip(arm.dh, joints):
        ct, st = math.cos(q), math.sin(q)
        ca, sa = math.cos(alpha), math.sin(alpha)
        if arm.modified:
            # Rx(alpha) Tx(a) Rz(q) Tz(d)
            step = ((ct, -st, 0.0), (st * ca, ct * ca, -sa), (st * sa, ct * sa, ca))
            offset = (a, -sa * d, ca * d)
        else:
            # Rz(q) Tz(d) Tx(a) Rx(alpha)
            step = ((ct, -st * ca, st * sa), (st, ct * ca, -ct * sa), (0.0, sa, ca))
            offset = (a * ct, a * st, d)
        p = [p[i] + r[i][0] * offset[0] + r[i][1] * offset[1] + r[i][2] * offset[2] for i in range(3)]
        r = [[r[i][0] * step[0][k] + r[i][1] * step[1][k] + r[i][2] * step[2][k] for k in range(3)]
             for i in range(3)]
    reach = arm.ee + tcp
    return (p[0] + r[0][2] * reach, p[1] + r[1][2] * reach, p[2] + r[2][2] * reach)


def arc(points: Sequence[Vector]) -> float:
    """How far a path bends away from the straight line from its first point to its last [m]:
    the largest distance of a point from that line (0 for a straight path)."""
    if len(points) < 3:
        return 0.0
    first, last = points[0], points[-1]
    chord = [last[i] - first[i] for i in range(3)]
    length = math.sqrt(sum(c * c for c in chord))
    furthest = 0.0
    for point in points[1:-1]:
        rel = [point[i] - first[i] for i in range(3)]
        if length < 1e-9:
            distance = math.sqrt(sum(v * v for v in rel))
        else:
            along = sum(rel[i] * chord[i] for i in range(3)) / length
            distance = math.sqrt(max(sum(v * v for v in rel) - along * along, 0.0))
        furthest = max(furthest, distance)
    return furthest


# Without numpy, of a trajectory's waypoints (cuRobo's 0.01 s apart) every this many: the arc comes
# out within a few millimetres (median 0.2 mm), at a fifth of the time.
STRIDE = 5


def trajectory_arcs(robot: Optional[str], trajectories: List[List[List[Optional[float]]]],
                    tcp: Optional[float]) -> List[Optional[float]]:
    """trajectory_arc of each of `trajectories` - with numpy all of them at once and from every
    waypoint (a scene's in some 20 ms instead of half a second: the demo recorder's scene list
    reads every scene's trajectories), else one by one."""
    arm = ARMS.get(robot or "")
    if arm is None:
        return [None] * len(trajectories)
    try:
        import numpy as np
    except ImportError:
        return [trajectory_arc(robot, waypoints, tcp) for waypoints in trajectories]
    n = len(arm.dh)
    rows: List[Sequence[float]] = []
    spans = []
    for index, waypoints in enumerate(trajectories):
        joints = [w[:n] for w in waypoints]
        if not joints or any(len(q) < n or None in q for q in joints):
            continue
        spans.append((index, len(rows), len(rows) + len(joints)))
        rows.extend(joints)
    arcs: List[Optional[float]] = [None] * len(trajectories)
    if not rows:
        return arcs
    q = np.array(rows, dtype=float)
    # tcp_position for all rows at once
    r = np.broadcast_to(np.eye(3), (len(q), 3, 3)).copy()
    p = np.zeros((len(q), 3))
    for j, (a, d, alpha) in enumerate(arm.dh):
        ct, st = np.cos(q[:, j]), np.sin(q[:, j])
        ca, sa = math.cos(alpha), math.sin(alpha)
        step = np.zeros((len(q), 3, 3))
        if arm.modified:
            step[:, 0, 0], step[:, 0, 1] = ct, -st
            step[:, 1, 0], step[:, 1, 1], step[:, 1, 2] = st * ca, ct * ca, -sa
            step[:, 2, 0], step[:, 2, 1], step[:, 2, 2] = st * sa, ct * sa, ca
            offset = np.tile([a, -sa * d, ca * d], (len(q), 1))
        else:
            step[:, 0, 0], step[:, 0, 1], step[:, 0, 2] = ct, -st * ca, st * sa
            step[:, 1, 0], step[:, 1, 1], step[:, 1, 2] = st, ct * ca, -ct * sa
            step[:, 2, 1], step[:, 2, 2] = sa, ca
            offset = np.stack([a * ct, a * st, np.full(len(q), d)], axis=1)
        p = p + np.einsum("nij,nj->ni", r, offset)
        r = r @ step
    points = p + r[:, :, 2] * (arm.ee + (arm.tcp if tcp is None else tcp))
    for index, first, last in spans:
        path = points[first:last]
        if len(path) < 3:
            arcs[index] = 0.0
            continue
        chord = path[-1] - path[0]
        length = float(np.linalg.norm(chord))
        rel = path - path[0]
        if length < 1e-9:
            arcs[index] = float(np.linalg.norm(rel, axis=1).max())
            continue
        along = rel @ (chord / length)
        arcs[index] = float(np.sqrt(np.maximum((rel * rel).sum(axis=1) - along * along, 0.0)).max())
    return arcs


def trajectory_arc(robot: Optional[str], waypoints: List[List[Optional[float]]], tcp: Optional[float]) -> Optional[float]:
    """The TCP's arc (arc) along a trajectory's waypoints (each its joints, None where it leaves
    one out), from every STRIDE-th; None for an arm not in ARMS or waypoints without its joints.
    `tcp`: the TCP beyond the ee point [m], None: the arm's own."""
    arm = ARMS.get(robot or "")
    if arm is None:
        return None
    n = len(arm.dh)
    chosen = waypoints[::STRIDE]
    if waypoints and chosen[-1] is not waypoints[-1]:
        chosen.append(waypoints[-1])
    points = []
    for joints in chosen:
        q = joints[:n]
        if len(q) < n or any(v is None for v in q):
            return None
        points.append(tcp_position(arm, q, arm.tcp if tcp is None else tcp))
    return arc(points)
