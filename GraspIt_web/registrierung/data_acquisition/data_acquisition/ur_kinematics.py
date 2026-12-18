"""UR5e forward kinematics, and an IK along a straight line that keeps the arm's configuration.

Why this exists: Pilz (LIN and PTP pose goals) checks a pose goal with MoveIt's KDL solver, seeded
with the start state and given 5 ms. From some arm states KDL does not converge at all - from the
state above Tasse_1 on 2026-11-27 not even for a 5 mm step - so the pick and place transfer to the
drop point failed with MoveIt error -31 although the goal is well within reach. The transfer is
therefore sent as a JOINT goal (/move_joints, no IK on the MoveIt side), and this module finds it:
it follows the straight line from the current flange pose to the goal in small steps, each solved
from the previous one, so the result is in the arm's current configuration (no elbow or shoulder
flip) - the same answer a Cartesian path would end in.

Pure Python, no ROS. Frame 0 is 'base' (pendant Base), frame 6 'tool0' (the flange). Nominal UR5e
DH parameters; they matched TF on this arm to 0.1 mm.
"""

import math
from typing import List, Sequence, Tuple

from data_acquisition.calib_session import CalibError
from data_acquisition.grasp_targets import _mul, _transpose, mat_from_rotvec, rotvec_from_mat

UR5E_D = (0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996)
UR5E_A = (0.0, -0.425, -0.3922, 0.0, 0.0, 0.0)
UR5E_ALPHA = (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0)
# Joint limits (rad): +-2 pi, the elbow +-pi.
JOINT_LIMITS = (2 * math.pi, 2 * math.pi, math.pi, 2 * math.pi, 2 * math.pi, 2 * math.pi)

# The straight-line walk: at most this far / this much turn per solved step.
STEP_M = 0.01
STEP_RAD = math.radians(3.0)
IK_TOLERANCE = 1e-7      # m, rad
IK_ITERATIONS = 50
DAMPING = 1e-4           # lambda^2 of the damped least squares
# Pilz PTP moves all joints in sync, i.e. along a straight line in joint space. That line may not
# take the TCP lower than where it starts by more than this.
MAX_DIP_M = 0.01
PATH_SAMPLES = 40

Mat = List[List[float]]
Vec = List[float]


def _frames(q: Sequence[float]) -> Tuple[List[Tuple[Vec, Vec]], Mat, Vec]:
    """Each joint's axis and origin in base, and the flange pose (rotation, position)."""
    r = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    p = [0.0, 0.0, 0.0]
    joints = []
    for i in range(6):
        joints.append(([r[0][2], r[1][2], r[2][2]], list(p)))
        ct, st = math.cos(q[i]), math.sin(q[i])
        ca, sa = math.cos(UR5E_ALPHA[i]), math.sin(UR5E_ALPHA[i])
        local = [[ct, -st * ca, st * sa], [st, ct * ca, -ct * sa], [0.0, sa, ca]]
        offset = [UR5E_A[i] * ct, UR5E_A[i] * st, UR5E_D[i]]
        p = [p[k] + sum(r[k][m] * offset[m] for m in range(3)) for k in range(3)]
        r = _mul(r, local)
    return joints, r, p


def fk(q: Sequence[float]) -> Tuple[Mat, Vec]:
    """Flange pose in base for joint angles q (rad, shoulder_pan .. wrist_3)."""
    _, r, p = _frames(q)
    return r, p


def tcp_z(q: Sequence[float], tcp_offset_z: float) -> float:
    """Height of a TCP that sits tcp_offset_z along the flange's Z."""
    r, p = fk(q)
    return p[2] + r[2][2] * tcp_offset_z


def _solve(a: Mat, b: Vec) -> Vec:
    """a x = b, Gaussian elimination with partial pivoting."""
    n = len(b)
    m = [list(row) + [b[i]] for i, row in enumerate(a)]
    for c in range(n):
        pivot = max(range(c, n), key=lambda row: abs(m[row][c]))
        m[c], m[pivot] = m[pivot], m[c]
        for row in range(n):
            if row != c and m[row][c] != 0.0:
                f = m[row][c] / m[c][c]
                m[row] = [x - f * y for x, y in zip(m[row], m[c])]
    return [m[i][n] / m[i][i] for i in range(n)]


def _converge(q: Sequence[float], r_goal: Mat, p_goal: Vec):
    """Damped least squares from q onto the flange pose; None if it does not converge."""
    q = list(q)
    for _ in range(IK_ITERATIONS):
        joints, r, p = _frames(q)
        error = [p_goal[k] - p[k] for k in range(3)] + rotvec_from_mat(_mul(r_goal, _transpose(r)))
        if max(abs(e) for e in error) < IK_TOLERANCE:
            return q
        # Geometric Jacobian, one column per joint: (z x (p - o), z).
        columns = []
        for z, o in joints:
            d = [p[k] - o[k] for k in range(3)]
            columns.append([z[1] * d[2] - z[2] * d[1], z[2] * d[0] - z[0] * d[2],
                            z[0] * d[1] - z[1] * d[0]] + z)
        jjt = [[sum(col[i] * col[j] for col in columns) + (DAMPING if i == j else 0.0)
                for j in range(6)] for i in range(6)]
        y = _solve(jjt, error)
        q = [q[k] + sum(columns[k][i] * y[i] for i in range(6)) for k in range(6)]
    return None


def line_ik(q_start: Sequence[float], flange_goal: Sequence[float]) -> List[float]:
    """Joint angles for flange_goal ([x, y, z, rx, ry, rz] in base), reached by walking the
    straight line (and the shortest turn) from the flange pose at q_start."""
    r0, p0 = fk(q_start)
    r_goal, p_goal = mat_from_rotvec(flange_goal[3:]), [float(v) for v in flange_goal[:3]]
    turn = rotvec_from_mat(_mul(_transpose(r0), r_goal))       # in the flange's own frame
    distance = math.dist(p0, p_goal)
    angle = math.sqrt(sum(v * v for v in turn))
    steps = max(1, math.ceil(distance / STEP_M), math.ceil(angle / STEP_RAD))
    q = list(q_start)
    for k in range(1, steps + 1):
        t = k / steps
        point = [p0[i] + (p_goal[i] - p0[i]) * t for i in range(3)]
        q_next = _converge(q, _mul(r0, mat_from_rotvec([v * t for v in turn])), point)
        if q_next is None:
            raise CalibError(f'Keine Gelenklösung auf dem Weg zur Ablage (bei {t * 100:.0f} %).')
        q = q_next
    for value, limit in zip(q, JOINT_LIMITS):
        if abs(value) > limit:
            raise CalibError('Ablage nur über eine Gelenkgrenze erreichbar.')
    return q


def joint_move_tcp_z(q_start: Sequence[float], q_goal: Sequence[float],
                     tcp_offset_z: float) -> Tuple[float, float]:
    """Lowest and highest TCP height along the joint-space line q_start -> q_goal."""
    heights = [tcp_z([a + (b - a) * k / PATH_SAMPLES for a, b in zip(q_start, q_goal)],
                     tcp_offset_z) for k in range(PATH_SAMPLES + 1)]
    return min(heights), max(heights)


def plan_joint_transfer(q_start: Sequence[float], flange_goal: Sequence[float],
                        tcp_offset_z: float) -> List[float]:
    """The joint goal for a move to flange_goal that keeps the configuration and does not take
    the TCP more than MAX_DIP_M below its start on the way."""
    q_goal = line_ik(q_start, flange_goal)
    start = tcp_z(q_start, tcp_offset_z)
    lowest, _ = joint_move_tcp_z(q_start, q_goal, tcp_offset_z)
    if lowest < start - MAX_DIP_M:
        raise CalibError('Gelenkfahrt zur Ablage würde den TCP um '
                         f'{(start - lowest) * 100:.1f} cm absenken - abgebrochen.')
    return q_goal
