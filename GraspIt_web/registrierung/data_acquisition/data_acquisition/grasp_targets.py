#!/usr/bin/env python3
"""Grasp poses from a pendant dataset, and the moves that bring the gripper onto one.

A pendant dataset (`pendant_dataset*.json`, written next to a capture run) lists per object the
grasps that passed simulation, each as a TCP pose and a flange (tool0) pose in the UR controller's
Base frame - pendant units: metres and a rotation vector in radians. The two differ by the
dataset's TCP (`tcp_p`, a full pendant TCP p[x, y, z, rx, ry, rz]; older files only give
`tcp_offset`, a pure Z shift). It may rotate too: a TCP turned 90 deg about the approach axis
says the fingers close along the flange's X instead of its Y.

By default the dataset's FLANGE pose is what is driven to, so whatever its TCP says - distance and
finger direction - comes along unchanged. With an operator-set TCP the dataset's TCP POSE (the
grasp point and the finger direction) is the target instead and the flange is worked out from it:
flange = tcp_pose * tcp^-1 (`grasp_flange`).

Either way the flange pose is then re-expressed with ur_mover's own TCP (UR_TCP_Z_M, no rotation -
tcp_rotvec is 0 in ur_mover.yaml) before it is sent, and ur_mover takes that TCP off again, so the
flange lands where intended whatever ur_mover's TCP is.

A move onto a grasp is three legs, the usual MoveJ/MoveL pattern:

    hoch     LIN, straight up from wherever the arm is to the travel plane (skipped if above it)
    ueber    PTP to the grasp's orientation and X/Y, on the travel plane
    runter   LIN, straight down onto the grasp

The travel plane is the highest grasp in the whole dataset plus a clearance, not just the current
and the next grasp: crossing at the higher of those two could still drag the fingers through a
taller object standing in between.

No rclpy and no FastAPI in here, so it runs under plain pytest (test/test_grasp_targets.py).
"""
import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

from data_acquisition.calib_session import CalibError

DATASET_GLOB = 'pendant_dataset*.json'
# Folders find_datasets does not look into: GraspSim moves a scene's superseded results (with
# their pendant exports) into earlier/<stamp>/, and those grasps belong to an older registration.
SKIP_DIRS = ('earlier',)

# Clearance above the highest grasp the travel plane gets, and the range the GUI may ask for.
DEFAULT_CLEARANCE_M = 0.10
MIN_CLEARANCE_M = 0.02
MAX_CLEARANCE_M = 0.30

# Range an operator-set TCP may have: flange -> TCP along tool Z, and sideways.
MIN_TCP_Z_M = 0.05
MAX_TCP_Z_M = 0.35
MAX_TCP_XY_M = 0.10

# A rise smaller than this is not sent as its own leg: LIN rejects zero-length segments.
Z_EPSILON_M = 0.0005

# Pick and place: the one point every object is put down at - where the grasp point goes, as base
# x/y (pendant Base), at the travel plane; the grasp's orientation is kept. The default is the
# spot the operator showed with the arm on 2026-11-27.
DEFAULT_DROP_XY_M = (0.340, -0.221)
# Horizontal distance from the base axis a drop point may have (UR5e reach 850 mm, and not
# straight above the base).
MIN_DROP_REACH_M = 0.15
MAX_DROP_REACH_M = 0.80
# A sideways move shorter than this is left out: the grasp is already above the drop point.
XY_EPSILON_M = 0.001
# The rank pick and place takes from each object.
PICK_RANK = 1

STEP_LABELS = {
    'hoch': 'senkrecht hochfahren',
    'ueber': 'über die Greifpose fahren',
    'runter': 'senkrecht runter auf die Greifpose',
    'oeffnen': 'Greifer öffnen',
    'greifen': 'greifen',
    'anheben': 'mit Objekt senkrecht hochfahren',
    'ablage': 'zur Ablage fahren',
    'loslassen': 'loslassen',
}


# --- dataset files ---------------------------------------------------------------------------

def find_datasets(root: Path, prefix: str = '') -> List[Dict]:
    """Every pendant dataset under `root` (not in SKIP_DIRS), newest first, named by its path
    relative to root - behind `prefix/` if one is given, for a second root (the caller resolves
    such a name against that root again, without the prefix)."""
    root = Path(root)
    found = []
    for path in root.glob(f'**/{DATASET_GLOB}'):
        if not path.is_file():
            continue
        relative = path.relative_to(root)
        if any(part in SKIP_DIRS for part in relative.parts[:-1]):
            continue
        name = f'{prefix}/{relative.as_posix()}' if prefix else relative.as_posix()
        entry = {'name': name, 'modified': path.stat().st_mtime}
        try:
            entry['objects'] = len(load_dataset(path)['objects'])
        except CalibError as e:
            entry['error'] = str(e)
        found.append(entry)
    found.sort(key=lambda e: e['modified'], reverse=True)
    return found


def resolve_dataset(root: Path, name: str) -> Path:
    """`name` as find_datasets returned it -> its path, refusing anything outside root."""
    root = Path(root).resolve()
    path = (root / str(name or '')).resolve()
    if root not in path.parents or not path.match(DATASET_GLOB) or not path.is_file():
        raise CalibError(f'Keine Greifposen-Datei: {name}')
    return path


def _pose6(value, what: str) -> List[float]:
    if not isinstance(value, (list, tuple)) or len(value) != 6:
        raise CalibError(f'{what}: erwartet [x, y, z, rx, ry, rz].')
    try:
        pose = [float(v) for v in value]
    except (TypeError, ValueError):
        raise CalibError(f'{what}: keine Zahlen.')
    if not all(math.isfinite(v) for v in pose):
        raise CalibError(f'{what}: enthält NaN/inf.')
    return pose


def load_dataset(path: Path) -> Dict:
    """Read and check a pendant dataset; returns only what driving to a grasp needs."""
    try:
        raw = json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError, ValueError) as e:
        raise CalibError(f'{Path(path).name} nicht lesbar: {e}')
    if not isinstance(raw, dict) or not isinstance(raw.get('objects'), list):
        raise CalibError(f'{Path(path).name}: keine Objektliste.')

    objects = []
    for o_pos, obj in enumerate(raw['objects']):
        name = str(obj.get('name') or f'Objekt {o_pos}')
        grasps = []
        for g_pos, grasp in enumerate(obj.get('grasps') or []):
            where = f'{name}, Greifpose {g_pos}'
            grasps.append({
                'rank': int(grasp.get('rank', g_pos + 1)),
                'tests_passed': grasp.get('tests_passed'),
                'slip_mm': grasp.get('slip_mm'),
                'slip_deg': grasp.get('slip_deg'),
                'flange': _pose6(grasp.get('flange'), f'{where}, flange'),
                'tcp': _pose6(grasp.get('tcp'), f'{where}, tcp'),
            })
        ranks = [g['rank'] for g in grasps]
        if len(set(ranks)) != len(ranks):
            raise CalibError(f'{name}: Rang doppelt vergeben.')
        objects.append({'index': int(obj.get('index', o_pos)), 'name': name, 'grasps': grasps})

    indices = [o['index'] for o in objects]
    if len(set(indices)) != len(indices):
        raise CalibError(f'{Path(path).name}: Objektindex doppelt vergeben.')
    return {
        'created': raw.get('created'),
        'frame': raw.get('frame'),
        'tcp': dataset_tcp(raw),
        'note': raw.get('note'),
        'objects': objects,
    }


def dataset_tcp(raw: Dict) -> Optional[List[float]]:
    """The dataset's TCP as [x, y, z, rx, ry, rz]: `tcp_p` (the pendant string, with rotation),
    else `tcp_offset` (position only), else None."""
    text = raw.get('tcp_p')
    if isinstance(text, str) and text.strip().startswith('p[') and text.strip().endswith(']'):
        try:
            return _pose6(text.strip()[2:-1].split(','), 'tcp_p')
        except CalibError:
            pass
    offset = raw.get('tcp_offset')
    if isinstance(offset, (list, tuple)) and len(offset) == 3:
        try:
            return [float(v) for v in offset] + [0.0, 0.0, 0.0]
        except (TypeError, ValueError):
            return None
    return None


def find_grasp(dataset: Dict, object_index: int, rank: int) -> Dict:
    for obj in dataset['objects']:
        if obj['index'] == object_index:
            for grasp in obj['grasps']:
                if grasp['rank'] == rank:
                    return {'object': obj['index'], 'name': obj['name'], **grasp}
            raise CalibError(f'{obj["name"]} hat keine Greifpose mit Rang {rank}.')
    raise CalibError(f'Kein Objekt mit Index {object_index}.')


def grasp_flange(grasp: Dict, tcp: Optional[Sequence[float]] = None) -> List[float]:
    """Where the flange goes for a grasp: the dataset's own flange pose, or - with an
    operator-set TCP - the dataset's TCP pose with that TCP taken off."""
    if tcp is None:
        return list(grasp['flange'])
    return flange_from_tcp(grasp['tcp'], tcp)


def highest_flange_z(dataset: Dict, tcp: Optional[Sequence[float]] = None) -> float:
    heights = [grasp_flange(g, tcp)[2] for o in dataset['objects'] for g in o['grasps']]
    if not heights:
        raise CalibError('Die Datei enthält keine Greifposen.')
    return max(heights)


def check_tcp(tcp: Optional[Sequence[float]]) -> Optional[List[float]]:
    """An operator-set TCP [x, y, z, rx, ry, rz] (m, rad), or None for the dataset's flange."""
    if tcp is None:
        return None
    tcp = _pose6(tcp, 'TCP')
    if not (MIN_TCP_Z_M <= tcp[2] <= MAX_TCP_Z_M):
        raise CalibError(f'TCP z muss zwischen {MIN_TCP_Z_M * 1000:.0f} und '
                         f'{MAX_TCP_Z_M * 1000:.0f} mm liegen.')
    if abs(tcp[0]) > MAX_TCP_XY_M or abs(tcp[1]) > MAX_TCP_XY_M:
        raise CalibError(f'TCP x/y dürfen höchstens {MAX_TCP_XY_M * 1000:.0f} mm betragen.')
    return tcp


def check_drop(x_m: float, y_m: float) -> Tuple[float, float]:
    """A drop point (base x, y in m) within reach."""
    x_m, y_m = float(x_m), float(y_m)
    if not (math.isfinite(x_m) and math.isfinite(y_m)):
        raise CalibError('Ablage x/y müssen Zahlen sein.')
    reach = math.hypot(x_m, y_m)
    if not (MIN_DROP_REACH_M <= reach <= MAX_DROP_REACH_M):
        raise CalibError(f'Ablage liegt {reach * 100:.0f} cm von der Roboterachse - erlaubt sind '
                         f'{MIN_DROP_REACH_M * 100:.0f} bis {MAX_DROP_REACH_M * 100:.0f} cm.')
    return x_m, y_m


def pick_grasps(dataset: Dict, rank: int = PICK_RANK) -> List[Dict]:
    """Every object's grasp of `rank`, in file order - objects without one are left out."""
    picks = []
    for obj in dataset['objects']:
        for grasp in obj['grasps']:
            if grasp['rank'] == rank:
                picks.append({'object': obj['index'], 'name': obj['name'], **grasp})
                break
    if not picks:
        raise CalibError(f'Kein Objekt hat eine Greifpose mit Rang {rank}.')
    return picks


def check_clearance(clearance_m: float) -> float:
    clearance_m = float(clearance_m)
    if not (MIN_CLEARANCE_M <= clearance_m <= MAX_CLEARANCE_M):
        raise CalibError(f'Sicherheitshöhe muss zwischen {MIN_CLEARANCE_M * 100:.0f} und '
                         f'{MAX_CLEARANCE_M * 100:.0f} cm liegen.')
    return clearance_m


# --- geometry ---------------------------------------------------------------------------------
# Poses are [x, y, z, rx, ry, rz]: metres and a UR rotation vector. Matrices are row lists.

def mat_from_rotvec(rotvec: Sequence[float]) -> List[List[float]]:
    """Rotation vector (axis * angle) -> 3x3 (Rodrigues)."""
    rx, ry, rz = (float(v) for v in rotvec)
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    kx, ky, kz = rx / theta, ry / theta, rz / theta
    c, s, v = math.cos(theta), math.sin(theta), 1.0 - math.cos(theta)
    return [
        [kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c],
    ]


def rotvec_from_mat(m: Sequence[Sequence[float]]) -> List[float]:
    """3x3 -> rotation vector, via the quaternion (Shepperd), so angles near 180 deg - every
    downward-pointing grasp is one - stay exact."""
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        w, x = 0.25 * s, (m[2][1] - m[1][2]) / s
        y, z = (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = 2.0 * math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2])
        w, x = (m[2][1] - m[1][2]) / s, 0.25 * s
        y, z = (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = 2.0 * math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2])
        w, x = (m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s
        y, z = 0.25 * s, (m[1][2] + m[2][1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1])
        w, x = (m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s
        y, z = (m[1][2] + m[2][1]) / s, 0.25 * s
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    norm = math.sqrt(x * x + y * y + z * z)
    if norm < 1e-12:
        return [0.0, 0.0, 0.0]
    angle = 2.0 * math.atan2(norm, w)
    return [x / norm * angle, y / norm * angle, z / norm * angle]


def _mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _apply(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def _transpose(m):
    return [[m[j][i] for j in range(3)] for i in range(3)]


def tcp_from_flange(flange: Sequence[float], tcp: Sequence[float]) -> List[float]:
    """Flange pose * TCP -> TCP pose."""
    r_flange = mat_from_rotvec(flange[3:])
    shift = _apply(r_flange, tcp[:3])
    return ([flange[i] + shift[i] for i in range(3)]
            + rotvec_from_mat(_mul(r_flange, mat_from_rotvec(tcp[3:]))))


def flange_from_tcp(tcp_pose: Sequence[float], tcp: Sequence[float]) -> List[float]:
    """TCP pose * TCP^-1 -> flange pose."""
    r_flange = _mul(mat_from_rotvec(tcp_pose[3:]), _transpose(mat_from_rotvec(tcp[3:])))
    shift = _apply(r_flange, tcp[:3])
    return [tcp_pose[i] - shift[i] for i in range(3)] + rotvec_from_mat(r_flange)


def pendant_waypoint(pose: Sequence[float]) -> Dict:
    """[x, y, z (m), rx, ry, rz (rad)] -> api_server's waypoint form (mm + rotation vector)."""
    return {'x_mm': pose[0] * 1000.0, 'y_mm': pose[1] * 1000.0, 'z_mm': pose[2] * 1000.0,
            'rx_rad': pose[3], 'ry_rad': pose[4], 'rz_rad': pose[5]}


def plan_legs(current_flange_z: float, target_flange: Optional[Sequence[float]],
              plane_z: float, mover_tcp: Sequence[float]) -> List[Dict]:
    """The legs that take the arm from its current height onto `target_flange`.

    plane_z is the travel plane as a FLANGE height. Every grasp is below it (it is the highest
    grasp plus a clearance), so `runter` always has a length. target_flange=None only rises (the
    GUI's "Hochfahren"). mover_tcp is ur_mover's TCP: absolute poses are sent as that TCP's pose.
    """
    legs = []
    rise = plane_z - float(current_flange_z)
    if rise > Z_EPSILON_M:
        # Relative, along base Z, orientation kept: straight up from wherever the tool is.
        legs.append({'step': 'hoch', 'mode': 'LIN', 'relative_z': rise})
    if target_flange is None:
        return legs
    if target_flange[2] >= plane_z - Z_EPSILON_M:
        raise CalibError('Greifpose liegt nicht unter der Sicherheitsebene.')
    above = list(target_flange)
    above[2] = plane_z
    legs.append({'step': 'ueber', 'mode': 'PTP', 'pose': tcp_from_flange(above, mover_tcp)})
    legs.append({'step': 'runter', 'mode': 'LIN',
                 'pose': tcp_from_flange(target_flange, mover_tcp)})
    return legs


def plan_grasp_lift(grasp: Dict, plane_z: float, mover_tcp: Sequence[float],
                    tcp: Optional[Sequence[float]] = None) -> List[Dict]:
    """One object, starting on the travel plane: ueber, runter, greifen, anheben.

    anheben is LIN straight up to the plane as an absolute pose, so the orientation is the grasp's
    even if something turned the tool down there. A rise to the plane first ('hoch') is not part of
    it: that depends on where the arm is when the object comes up, see plan_legs(z, None, ...).
    Steps carry 'object'/'name'/'rank'; greifen 'gripper': 'pick' instead of a pose.
    """
    tag = {'object': grasp['object'], 'name': grasp['name'], 'rank': grasp['rank']}
    flange = grasp_flange(grasp, tcp)
    # Planned from the plane itself, so this is ueber + runter and never a rise.
    steps = [dict(leg, **tag) for leg in plan_legs(plane_z, flange, plane_z, mover_tcp)]
    above = list(flange)
    above[2] = plane_z
    steps.append(dict(tag, step='greifen', gripper='pick'))
    steps.append(dict(tag, step='anheben', mode='LIN', pose=tcp_from_flange(above, mover_tcp)))
    return steps


def check_grasp_run(config) -> Dict:
    """A recording task's grasp run as stored in tasks.json: {file, clearance_m, tcp}.

    tcp is None (the file's own flange poses) or an operator TCP, as check_tcp. Whether the file
    still exists is checked when the run starts, not here: it may be moved in between anyway.
    """
    if not isinstance(config, dict):
        raise CalibError('Greifposen-Lauf: erwartet {file, clearance_m, tcp}.')
    file = str(config.get('file') or '').strip()
    if not file or not Path(file).match(DATASET_GLOB):
        raise CalibError('Greifposen-Lauf: keine Greifposen-Datei gewählt.')
    return {
        'file': file,
        'clearance_m': check_clearance(config.get('clearance_m', DEFAULT_CLEARANCE_M)),
        'tcp': check_tcp(config.get('tcp')),
    }


def plan_pick_and_place(current_flange_z: float, grasps: Sequence[Dict], plane_z: float,
                        mover_tcp: Sequence[float], drop_xy: Sequence[float],
                        tcp: Optional[Sequence[float]] = None) -> List[Dict]:
    """Every object in turn: onto its grasp, grip, up, across to the drop point, release.

    Opens the gripper first, before anything descends. Per object: [hoch] ueber runter (as
    plan_legs), greifen, anheben (LIN straight up to the plane - an absolute pose, so the
    orientation is the grasp's even if something turned the tool down there), ablage (to the pose
    on the plane with the grasp point above drop_xy, orientation kept; mode JOINT: the caller turns
    it into a joint goal at run time, see ur_kinematics - left out when it already is there) and
    loslassen - at the plane, nothing is lowered first. All objects go to the same point. The next
    object starts from there.

    Steps carry 'name'/'object' of their object; gripper steps 'gripper' ('pick'/'place') instead
    of a pose.
    """
    steps = [{'step': 'oeffnen', 'gripper': 'place'}]
    flange_z = float(current_flange_z)
    for grasp in grasps:
        tag = {'object': grasp['object'], 'name': grasp['name'], 'rank': grasp['rank']}
        steps += [dict(leg, **tag) for leg in plan_legs(flange_z, None, plane_z, mover_tcp)]
        steps += plan_grasp_lift(grasp, plane_z, mover_tcp, tcp)
        above = grasp_flange(grasp, tcp)
        above[2] = plane_z
        # The grasp point (the dataset's TCP pose) is what lands above drop_xy; the flange moves by
        # the same amount, so with any TCP the object ends up there.
        shift_x = float(drop_xy[0]) - grasp['tcp'][0]
        shift_y = float(drop_xy[1]) - grasp['tcp'][1]
        if math.hypot(shift_x, shift_y) > XY_EPSILON_M:
            drop = list(above)
            drop[0] += shift_x
            drop[1] += shift_y
            steps.append(dict(tag, step='ablage', mode='JOINT',
                              pose=tcp_from_flange(drop, mover_tcp)))
        steps.append(dict(tag, step='loslassen', gripper='place'))
        flange_z = plane_z
    return steps


def lowest_tcp_z(grasps: Sequence[Dict], mover_tcp: Sequence[float],
                 tcp: Optional[Sequence[float]] = None) -> Tuple[float, Dict]:
    """The lowest point the robot's TCP (mover_tcp) reaches over these grasps, and that grasp."""
    heights = [(tcp_from_flange(grasp_flange(g, tcp), mover_tcp)[2], g) for g in grasps]
    return min(heights, key=lambda h: h[0])
