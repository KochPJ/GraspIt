#!/usr/bin/env python3
"""Routes for the calibration-capture tab, under /api/calib.

Replaces the Streamlit app of graspit/robot_cali: live camera, Freedrive on/off, record a
trajectory of joint poses by hand-guiding the arm, and drive through a range of it taking a
full-resolution photo at every pose - or, with `photos: false`, only drive there (no photo, no
capture folder, no snapshot service needed). Mounted only when DATA_ACQUIS_CALIB is on; needs the
robot profile.

Also drives onto grasp poses from a pendant dataset (`pendant_dataset*.json` anywhere under
DATA_ACQUIS_CALIB_DIR, see grasp_targets): straight up to a travel plane, across, straight down.
The gripper is not touched - it only goes there.

And runs the acquisition tab's grasp recordings (/grasps/record): for a recording task that names
a grasp file, "Start Recording" takes every object's rank-1 grasp in turn - one bag per object,
from standing above it until it has been lifted - and after each one waits for the
operator to open the jaws (GUI or SpaceMouse) and take the object, then RELEASE_WAIT_S more.

Nothing here talks to hardware directly - it uses what the stack already runs:
    /move_joints                    ur_mover (moveit_services), PTP, like "Drive to Start"
    /move_to_pose                   ur_mover, PTP/LIN - grasp poses only
    /set_freedrive, /ur_mover/freedrive
                                    ur_mover; it owns the controller switching
    DATA_ACQUIS_CALIB_SNAPSHOT      the realsense container's snapshot service: one uncropped,
                                    lossless colour + depth frame per call
    /joint_states, TF base->tool0 (flange) and base->tool0_controller (pendant TCP)

`attach(node)` has to be called with the ApiServerNode before it spins. Moves share the node's
`moving`/`halted` flags, so the GUI's Stopp button halts a replay like any other move, and the
acquisition tab cannot start a move while a replay drives.

Files, under DATA_ACQUIS_CALIB_DIR (/calib_data, bind-mounted from the host):
    trajectories/<name>.json                    robot_cali's format, see calib_session
    captures/<YYYYmmdd_HHMMSS>_<trajectory>/    one folder per replay run:
        trajectory.json                         the trajectory the run drove
        cam_1__replay_007.png                   colour, full sensor frame, lossless
        depth_1__replay_007.png                 raw z16, aligned to colour; scale in 0007.json
        0007.json                               flange and TCP pose, joints, intrinsics
        metadata.json                           the objects picked in "Objekte wählen", in
                                                label.py's format (see calib_objects)
        pendant_dataset.<test set>.json         GraspSim's pendant export of the scene this run
                                                was registered as, copied here (/grasps/to_capture)
The object catalog for metadata.json is DATA_ACQUIS_CALIB_LABELS (/labels, the host's
CALIB_LABELS_DIR - by default registrierung/labels - read-only): <label>/<label>.jpg, one image per object.
The image names are robot_cali's, so its calib_util reads a run folder as it is. Unlike robot_cali,
`flange` in 0007.json really is the flange (tool0): robot_cali wrote tool0_controller under that
name, which is the pendant's TCP, not the flange, whenever a TCP is set there.
"""
import json
import math
import os
import re
import shutil
import threading
import time
from datetime import datetime
from pathlib import Path, PurePosixPath
from typing import Dict, List, Optional, Tuple

import rclpy
from data_acquisition.bag_library import roots_from_env
from data_acquisition.calib_objects import (
    build_metadata,
    catalog_image,
    duplicate_labels,
    METADATA_NAME,
    scan_catalog,
    thumbnail_jpeg,
)
from data_acquisition.calib_session import (
    CAPTURE_DIR,
    capture_image_path,
    CalibError,
    ensure_dir,
    IDLE,
    JOINT_NAMES,
    joint_vector,
    list_captures,
    list_trajectories,
    load_trajectory,
    own_like,
    ReplayRunner,
    RUNNING,
    TRAJECTORY_DIR,
    trajectory_document,
    trajectory_filename,
    validate_range,
    write_json_atomic,
)
from data_acquisition.grasp_targets import (
    check_clearance,
    check_drop,
    check_grasp_run,
    check_tcp,
    DEFAULT_CLEARANCE_M,
    DEFAULT_DROP_XY_M,
    find_datasets,
    find_grasp,
    flange_from_tcp,
    grasp_flange,
    highest_flange_z,
    load_dataset,
    lowest_tcp_z,
    pendant_waypoint,
    PICK_RANK,
    pick_grasps,
    plan_grasp_lift,
    plan_legs,
    plan_pick_and_place,
    resolve_dataset,
    STEP_LABELS,
)
from data_acquisition.registration import (
    capture_of_real_scene,
    copy_into_capture,
    real_scene_index,
)
from data_acquisition.robot_profile import MoveJoints, MoveToPose
from data_acquisition.ur_kinematics import plan_joint_transfer
from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse, Response
from pydantic import BaseModel
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformException

CALIB_DIR = Path(os.environ.get('DATA_ACQUIS_CALIB_DIR', '') or '/calib_data')
# Grasp files besides calib_data's: GraspSim's pendant exports (graspsim/pendant_export.py), which
# it writes next to its results for the scenes the registration made -
# real_scenes/scene_<k>/setups/<setup>/pendant_dataset*.json. Offered and stored (tasks.json) as
# "real_scenes/<path below it>", so a calib_data folder of that name would be hidden behind it.
GRASPSIM_EXPORTS = Path(os.environ.get('DATA_ACQUIS_REG_REAL_SCENES', '') or '/share/real_scenes')
GRASPSIM_PREFIX = 'real_scenes'
# The stream the tab shows first, a name from DATA_ACQUIS_CAMERAS. Ideally the camera's full-frame
# preview, so the live view shows what a photo will contain.
CAMERA = os.environ.get('DATA_ACQUIS_CALIB_CAMERA', '').strip()
SNAPSHOT_SERVICE = os.environ.get('DATA_ACQUIS_CALIB_SNAPSHOT', '').strip()
# The object images "Objekte wählen" offers, and who metadata.json names as having labelled a run.
LABELS_DIR = Path(os.environ.get('DATA_ACQUIS_CALIB_LABELS', '') or '/labels')
LABELER = os.environ.get('DATA_ACQUIS_CALIB_LABELER', '').strip()
# Pause between arriving at a pose and taking its photo.
SETTLE_S = float(os.environ.get('DATA_ACQUIS_CALIB_SETTLE_S', '') or 0.5)

BASE_FRAME = 'base'
FLANGE_FRAME = 'tool0'
TCP_FRAME = 'tool0_controller'

# ur_mover's own goal_timeout is 120 s; give it room to report its failure itself.
MOVE_TIMEOUT_S = 150.0
# Servo stop/start plus a controller switch (ur_mover allows that 10 s).
FREEDRIVE_TIMEOUT_S = 25.0
SNAPSHOT_TIMEOUT_S = 10.0
# Joint states older than this are not the arm's current pose.
JOINTS_STALE_S = 1.0

# The teleop controller (moveit_servo_il_controller) turns the gripper upright whenever the TCP is
# below z_alignment_threshold - also right after a grasp move here, once ur_mover hands the arm
# back to servo. The GUI reads and sets that height live; range as the controller enforces it.
IL_CONTROLLER = os.environ.get('DATA_ACQUIS_IL_CONTROLLER', '').strip() or '/robot_controller_node'
ALIGN_PARAM = 'z_alignment_threshold'
ALIGN_MIN_M = -0.10
ALIGN_MAX_M = 0.30
PARAM_TIMEOUT_S = 2.0
# Pick and place refuses to start unless every grasp's TCP stays this far above that height.
ALIGN_MARGIN_M = 0.002
# Robotiq status gOBJ after closing: stopped on an object / reached the closed position.
GRIPPER_OBJECT_CLOSING = 2
GRIPPER_AT_POSITION = 3

LATCHED_QOS = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

router = APIRouter(prefix='/api/calib', tags=['calib'])

_node = None
_lock = threading.Lock()
_joints: Dict[str, float] = {}
_joints_at = 0.0
_freedrive: Optional[bool] = None       # None until ur_mover has said
_freedrive_busy = False
_poses: List[Dict] = []
_trajectory_name: Optional[str] = None
_dirty = False
_run_dir: Optional[Path] = None
_message = ''
_clients: Dict[str, object] = {}
# Driving onto a grasp pose: one move sequence at a time, on its own thread, polled via /state.
_grasp: Dict = {'state': IDLE, 'step': '', 'message': '', 'target': None, 'at': None,
                'record': None}
_grasp_thread: Optional[threading.Thread] = None
# Grasp recordings: the GUI's "Greifer öffnen" while the run waits, and "Lauf beenden".
_record_release = threading.Event()
_record_finish = threading.Event()
# Catalog thumbnails, key -> (mtime_ns, size, jpeg): decoding a 12 MP photo takes a while.
_thumbs: Dict[str, Tuple[int, int, bytes]] = {}
_thumbs_lock = threading.Lock()


class FreedriveIn(BaseModel):
    active: bool


class SaveIn(BaseModel):
    name: str
    overwrite: bool = False


class LoadIn(BaseModel):
    name: str


class GraspToCaptureIn(BaseModel):
    # The JSON graspsim's pendant export wrote, as its response names it:
    # /share/real_scenes/scene_<k>/setups/<setup>/pendant_dataset.<test set>.json
    path: str


class GraspGotoIn(BaseModel):
    file: str
    object: int             # the object's `index` in the dataset
    rank: int
    clearance_m: float = DEFAULT_CLEARANCE_M
    # An operator-set TCP [x, y, z, rx, ry, rz] (m, rad): the dataset's TCP pose is driven to
    # with it. None: the dataset's own flange poses, its TCP and finger direction included.
    tcp: Optional[List[float]] = None


class GraspLiftIn(BaseModel):
    file: str
    clearance_m: float = DEFAULT_CLEARANCE_M
    tcp: Optional[List[float]] = None   # the travel plane depends on it - same value as goto


class AlignmentIn(BaseModel):
    threshold_m: float


class GraspPickAllIn(BaseModel):
    file: str
    clearance_m: float = DEFAULT_CLEARANCE_M
    tcp: Optional[List[float]] = None
    # The point every object's grasp point is put down at (base x/y), at the travel plane.
    drop_x_m: float = DEFAULT_DROP_XY_M[0]
    drop_y_m: float = DEFAULT_DROP_XY_M[1]


class LabelsIn(BaseModel):
    """The run's objects for metadata.json: catalog keys as /objects lists them."""

    objects: List[str] = []
    suggested: List[str] = []           # the random suggestion shown at the time
    suggest_range: Optional[List[int]] = None   # its [min, max]; None: no suggestion offered
    notes: str = ''


class RangeIn(BaseModel):
    start: int
    end: int
    # False: drive to the poses only - no photos and no captures/<run>/ folder.
    photos: bool = True
    # With photos: written as captures/<run>/metadata.json. None: no metadata.json.
    labels: Optional[LabelsIn] = None


def attach(node) -> None:
    """Subscribe to joint states and the freedrive state, and create the service clients."""
    global _node
    _node = node
    node.create_subscription(JointState, '/joint_states', _on_joints, 10)
    node.create_subscription(Bool, '/ur_mover/freedrive', _on_freedrive, LATCHED_QOS)
    _clients['freedrive'] = node.create_client(SetBool, '/set_freedrive')
    _clients['il_get'] = node.create_client(GetParameters, f'{IL_CONTROLLER}/get_parameters')
    _clients['il_set'] = node.create_client(SetParameters, f'{IL_CONTROLLER}/set_parameters')
    if SNAPSHOT_SERVICE:
        _clients['snapshot'] = node.create_client(Trigger, SNAPSHOT_SERVICE)
    else:
        node.get_logger().warn(
            'Calibration tab: DATA_ACQUIS_CALIB_SNAPSHOT is not set - replays cannot take photos')
    if MoveJoints is None:
        node.get_logger().warn(
            'Calibration tab: the robot profile is off (DATA_ACQUIS_ROBOT=0) - nothing can move')


def _on_joints(msg: JointState) -> None:
    global _joints_at
    with _lock:
        for name, position in zip(msg.name, msg.position):
            _joints[name] = float(position)
        _joints_at = time.monotonic()


def _on_freedrive(msg: Bool) -> None:
    global _freedrive
    with _lock:
        _freedrive = bool(msg.data)


def _set_message(text: str) -> str:
    global _message
    with _lock:
        _message = text
    return text


def _current_joints() -> Optional[List[float]]:
    with _lock:
        if time.monotonic() - _joints_at > JOINTS_STALE_S:
            return None
        try:
            return [_joints[name] for name in JOINT_NAMES]
        except KeyError:
            return None


def _lookup(child: str) -> Optional[Dict]:
    try:
        tf = _node.tf_buffer.lookup_transform(BASE_FRAME, child, rclpy.time.Time())
    except TransformException:
        return None
    t, r = tf.transform.translation, tf.transform.rotation
    return {'position_m': [t.x, t.y, t.z], 'quat_xyzw': [r.x, r.y, r.z, r.w]}


def _xyzq(pose: Dict) -> Dict:
    """TF pose -> robot_cali's {"x", "y", "z", "q1".."q4"} (quaternion x, y, z, w)."""
    (x, y, z), (qx, qy, qz, qw) = pose['position_m'], pose['quat_xyzw']
    return {'x': x, 'y': y, 'z': z, 'q1': qx, 'q2': qy, 'q3': qz, 'q4': qw}


def _call(client, request, timeout: float):
    future = client.call_async(request)
    deadline = time.time() + timeout
    while not future.done():
        if time.time() > deadline:
            return None
        time.sleep(0.02)
    return future.result()


def _ready(name: str) -> bool:
    client = _clients.get(name)
    return client is not None and client.service_is_ready()


def _move_ready() -> bool:
    return MoveJoints is not None and _node.move_joints_client.service_is_ready()


# --- the two callables the replay runner drives ----------------------------------------------


def _move(joints: List[float]):
    n = _node
    with n.lock:
        if n.halted:
            return False, 'Roboter ist gestoppt - oben rechts "Weiter" drücken.'
        if n.moving:
            return False, 'Der Roboter fährt bereits.'
        n.moving = True
    try:
        if not _move_ready():
            return False, '/move_joints ist nicht verfügbar.'
        request = MoveJoints.Request()
        (request.j1, request.j2, request.j3, request.j4, request.j5, request.j6) = joints
        request.relative = False
        request.mode = 'PTP'
        result = _call(n.move_joints_client, request, MOVE_TIMEOUT_S)
        if result is None:
            return False, 'Zeitüberschreitung bei /move_joints.'
        message = result.message or ('ok' if result.success else 'fehlgeschlagen')
        return bool(result.success), message
    finally:
        with n.lock:
            n.moving = False


def _capture(index: int, target_joints: List[float]):
    with _lock:
        run_dir = _run_dir
    joints = _current_joints()
    flange, tcp = _lookup(FLANGE_FRAME), _lookup(TCP_FRAME)
    if joints is None or flange is None:
        return False, 'Keine aktuellen Gelenk- oder TF-Daten.'
    if not _ready('snapshot'):
        return False, f'{SNAPSHOT_SERVICE or "Schnappschuss-Dienst"} ist nicht verfügbar.'

    result = _call(_clients['snapshot'], Trigger.Request(), SNAPSHOT_TIMEOUT_S)
    if result is None:
        return False, 'Zeitüberschreitung beim Schnappschuss.'
    if not result.success:
        return False, result.message
    try:
        shot = json.loads(result.message)
        color = f'cam_1__replay_{index:03d}.png'
        depth = f'depth_1__replay_{index:03d}.png'
        for source, name in ((shot['color'], color), (shot['depth'], depth)):
            shutil.move(source, run_dir / name)
            own_like(run_dir / name, CALIB_DIR)
    except (ValueError, KeyError, OSError) as e:
        return False, f'Schnappschuss nicht übernommen: {e}'

    record = {
        'index': index,
        'flange': {'frame': f'{BASE_FRAME} -> {FLANGE_FRAME}', **flange},
        'tcp': ({'frame': f'{BASE_FRAME} -> {TCP_FRAME}', **tcp} if tcp else None),
        'joint_names': JOINT_NAMES,
        'joints': joints,
        'target_joints': list(target_joints),
        'image': {
            'color': color,
            'depth': depth,
            'stamp': shot.get('stamp'),
            'width': shot.get('width'),
            'height': shot.get('height'),
            'frame_id': shot.get('frame_id'),
            'depth_scale_m': shot.get('depth_scale_m'),
            'intrinsics': shot.get('intrinsics'),
        },
    }
    try:
        write_json_atomic(run_dir / f'{index:04d}.json', record, CALIB_DIR)
    except (OSError, TypeError, ValueError) as e:
        return False, f'Pose-JSON nicht geschrieben: {e}'
    return True, f'{color} gespeichert.'


runner = ReplayRunner(_move, _capture, settle_s=SETTLE_S)


# --- routes ----------------------------------------------------------------------------------


def _conflict(text: str):
    raise HTTPException(status_code=409, detail=text)


def _grasp_running() -> bool:
    with _lock:
        return _grasp['state'] == RUNNING


def _refuse_while_running():
    if runner.running or _grasp_running():
        _conflict('Während der Fahrt nicht möglich.')


@router.get('/state')
def get_state():
    n = _node
    tcp = _lookup(TCP_FRAME)
    with _lock:
        trajectory = {'name': _trajectory_name, 'count': len(_poses), 'dirty': _dirty}
        freedrive = {'active': _freedrive, 'busy': _freedrive_busy}
        run_dir = str(_run_dir) if _run_dir else None
        message = _message
        grasp = dict(_grasp)
    with n.lock:
        moving, halted = n.moving, n.halted
    return {
        'camera': CAMERA or (next(iter(n.camera_topics), None)),
        'snapshot_service': SNAPSHOT_SERVICE,
        'ready': {
            'move': _move_ready(),
            'freedrive': _ready('freedrive'),
            'snapshot': _ready('snapshot'),
            'joints': _current_joints() is not None,
        },
        'freedrive': freedrive,
        'tcp': ({'x': tcp['position_m'][0], 'y': tcp['position_m'][1], 'z': tcp['position_m'][2]}
                if tcp else None),
        'trajectory': trajectory,
        'replay': {**runner.snapshot(), 'run_dir': run_dir},
        'grasp': grasp,
        'message': message,
        'moving': moving,
        'halted': halted,
    }


@router.post('/freedrive')
def set_freedrive(body: FreedriveIn):
    global _freedrive, _freedrive_busy
    if body.active:
        _refuse_while_running()
        with _node.lock:
            if _node.moving:
                _conflict('Der Roboter fährt gerade.')
    if not _ready('freedrive'):
        raise HTTPException(status_code=503,
                            detail='/set_freedrive (ur_mover) ist nicht verfügbar.')
    with _lock:
        if _freedrive_busy:
            _conflict('Freedrive wird gerade umgeschaltet.')
        _freedrive_busy = True
    try:
        result = _call(_clients['freedrive'], SetBool.Request(data=body.active),
                       FREEDRIVE_TIMEOUT_S)
    finally:
        with _lock:
            _freedrive_busy = False
    if result is None:
        raise HTTPException(status_code=504, detail='Zeitüberschreitung bei /set_freedrive.')
    if not result.success:
        _conflict(f'Freedrive: {result.message}')
    with _lock:
        # /ur_mover/freedrive confirms it; this only saves the GUI a poll's worth of lag.
        _freedrive = body.active
        if body.active:
            _grasp['at'] = None         # moved by hand: no longer known to be at a grasp
    _set_message('Freedrive an - Roboter von Hand bewegen.' if body.active else 'Freedrive aus.')
    return get_state()


@router.post('/poses')
def record_pose():
    global _dirty
    _refuse_while_running()
    joints = _current_joints()
    if joints is None:
        _conflict('Keine aktuellen Gelenkdaten (/joint_states).')
    tcp, flange = _lookup(TCP_FRAME), _lookup(FLANGE_FRAME)
    with _lock:
        entry = {'index': len(_poses), 'joint_names': JOINT_NAMES, 'joints': joints}
        if tcp:
            entry['tcp'] = _xyzq(tcp)
        if flange:
            entry['flange'] = _xyzq(flange)
        _poses.append(entry)
        _dirty = True
        count = len(_poses)
    note = '' if tcp and flange else ' (ohne TCP/Flansch - TF fehlt)'
    _set_message(f'Pose {count - 1} gespeichert{note}.')
    return get_state()


@router.delete('/poses')
def clear_poses():
    global _trajectory_name, _dirty
    _refuse_while_running()
    with _lock:
        _poses.clear()
        _trajectory_name = None
        _dirty = False
    runner.reset()
    _set_message('Neue, leere Trajektorie.')
    return get_state()


@router.get('/trajectories')
def get_trajectories():
    return {'trajectories': list_trajectories(CALIB_DIR / TRAJECTORY_DIR)}


@router.get('/captures')
def get_captures():
    """Run folders with photos, newest first - for laying a photo over the live view."""
    return {'captures': list_captures(CALIB_DIR / CAPTURE_DIR)}


@router.get('/captures/{run}/image/{index}')
def get_capture_image(run: str, index: int):
    """One run's colour photo of pose `index`, as stored (full sensor frame, PNG)."""
    try:
        path = capture_image_path(CALIB_DIR / CAPTURE_DIR, run, index)
    except CalibError as e:
        raise HTTPException(status_code=404, detail=str(e))
    return FileResponse(path, media_type='image/png')


@router.get('/objects')
def get_objects():
    """The object catalog for "Objekte wählen": [{key, label}], sorted by label."""
    objects = scan_catalog(LABELS_DIR)
    return {
        'root': str(LABELS_DIR),
        'available': LABELS_DIR.is_dir(),
        'objects': objects,
        'duplicates': duplicate_labels(objects),
    }


@router.get('/objects/thumb')
def get_object_thumb(key: str):
    """A small JPEG of one catalog image, cached until the file changes."""
    try:
        path = catalog_image(LABELS_DIR, key)
        st = path.stat()
        with _thumbs_lock:
            cached = _thumbs.get(key)
        if cached and cached[:2] == (st.st_mtime_ns, st.st_size):
            data = cached[2]
        else:
            data = thumbnail_jpeg(path)
            with _thumbs_lock:
                _thumbs[key] = (st.st_mtime_ns, st.st_size, data)
    except (CalibError, OSError) as e:
        raise HTTPException(status_code=404, detail=str(e))
    return Response(content=data, media_type='image/jpeg',
                    headers={'Cache-Control': 'max-age=3600'})


@router.post('/trajectory/save')
def save_trajectory(body: SaveIn):
    global _trajectory_name, _dirty
    try:
        filename = trajectory_filename(body.name)
    except CalibError as e:
        _conflict(str(e))
    with _lock:
        poses = list(_poses)
    if not poses:
        _conflict('Keine Posen vorhanden.')
    path = CALIB_DIR / TRAJECTORY_DIR / filename
    if path.exists() and not body.overwrite:
        # Not an error: the GUI asks, then sends overwrite=true.
        return {'saved': False, 'exists': True, 'name': filename}
    try:
        ensure_dir(path.parent, CALIB_DIR)
        write_json_atomic(path, trajectory_document(poses), CALIB_DIR)
    except (OSError, TypeError, ValueError) as e:
        _conflict(f'Trajektorie konnte nicht gespeichert werden: {e}')
    with _lock:
        _trajectory_name = filename
        _dirty = False
    _set_message(f'{len(poses)} Posen gespeichert in {filename}.')
    return {'saved': True, 'exists': False, 'name': filename}


@router.post('/trajectory/load')
def load_trajectory_file(body: LoadIn):
    global _trajectory_name, _dirty
    _refuse_while_running()
    try:
        filename = trajectory_filename(body.name)
        poses = load_trajectory(CALIB_DIR / TRAJECTORY_DIR / filename)
    except CalibError as e:
        _conflict(str(e))
    with _lock:
        _poses[:] = poses
        _trajectory_name = filename
        _dirty = False
    runner.reset()
    _set_message(f'{len(poses)} Posen aus {filename} geladen.')
    return get_state()


def _check_can_drive(photos: bool = True):
    with _lock:
        at_grasp = _grasp['at']
    if at_grasp:
        # A PTP from down there to a calibration pose may sweep the gripper through the objects.
        _conflict(f'Greifer steht noch an {at_grasp["name"]} - erst „Hochfahren“.')
    if not _move_ready():
        raise HTTPException(status_code=503, detail='/move_joints (ur_mover) ist nicht verfügbar.')
    if photos and not SNAPSHOT_SERVICE:
        raise HTTPException(status_code=503,
                            detail='DATA_ACQUIS_CALIB_SNAPSHOT ist nicht gesetzt.')
    if photos and not _ready('snapshot'):
        raise HTTPException(status_code=503, detail=f'{SNAPSHOT_SERVICE} ist nicht verfügbar.')
    with _lock:
        freedrive = _freedrive
    if freedrive:
        _conflict('Bitte zuerst Freedrive ausschalten.')
    with _node.lock:
        if _node.halted:
            _conflict('Roboter ist gestoppt - oben rechts "Weiter" drücken.')
        if _node.moving:
            _conflict('Der Roboter fährt gerade.')


@router.post('/replay/start')
def start_replay(body: RangeIn):
    global _run_dir
    _refuse_while_running()
    _check_can_drive(body.photos)
    with _lock:
        poses = list(_poses)
        stem = Path(_trajectory_name).stem if _trajectory_name else 'ungespeichert'
    try:
        start, end = validate_range(len(poses), body.start, body.end)
        for i in range(start, end + 1):
            joint_vector(poses[i].get('joints'), f'Pose {i}')
        run_dir = metadata = None
        if body.photos:
            run_dir = CALIB_DIR / CAPTURE_DIR / f"{datetime.now():%Y%m%d_%H%M%S}_{stem}"
            if body.labels is not None:
                # Checked before the folder exists: an unknown object starts nothing.
                metadata = build_metadata(
                    run_dir.name, scan_catalog(LABELS_DIR), body.labels.objects,
                    body.labels.suggested, body.labels.suggest_range, body.labels.notes,
                    labeled_by=LABELER, catalog_root=str(LABELS_DIR))
            ensure_dir(run_dir.parent, CALIB_DIR)
            ensure_dir(run_dir, CALIB_DIR)
            write_json_atomic(run_dir / 'trajectory.json', trajectory_document(poses),
                              CALIB_DIR)
            if metadata is not None:
                write_json_atomic(run_dir / METADATA_NAME, metadata, CALIB_DIR)
        with _lock:
            _run_dir = run_dir
        message = runner.start(poses, start, end, photos=body.photos)
    except CalibError as e:
        _conflict(str(e))
    except OSError as e:
        _conflict(f'Aufnahmeordner konnte nicht angelegt werden: {e}')
    if metadata is not None:
        message += f' {METADATA_NAME}: {metadata["object_count"]} Objekte.'
    _set_message(message)
    return get_state()


@router.post('/replay/resume')
def resume_replay():
    _refuse_while_running()
    _check_can_drive(runner.snapshot()['photos'])
    try:
        message = runner.resume()
    except CalibError as e:
        _conflict(str(e))
    _set_message(message)
    return get_state()


@router.post('/replay/pause')
def pause_replay():
    if runner.pause():
        _set_message('Pause angefordert - die aktuelle Pose wird noch angefahren'
                     + (' und fotografiert.' if runner.snapshot()['photos'] else '.'))
    return get_state()


# --- grasp poses: drive onto one, without gripping --------------------------------------------

GRASP_FAILED = 'failed'


def _move_to_pose_ready() -> bool:
    return MoveToPose is not None and _node.move_to_pose_client.service_is_ready()


def _grasp_update(**fields) -> None:
    with _lock:
        _grasp.update(fields)


def _grasp_file_path(name: str) -> Path:
    """A grasp file's name as get_grasp_files gave it -> its path (GRASPSIM_PREFIX: GraspSim's)."""
    head, _, rest = str(name or '').partition('/')
    if head == GRASPSIM_PREFIX and rest:
        return resolve_dataset(GRASPSIM_EXPORTS, rest)
    return resolve_dataset(CALIB_DIR, name)


def _load_grasp_file(name: str) -> Dict:
    try:
        return load_dataset(_grasp_file_path(name))
    except CalibError as e:
        _conflict(str(e))


def _move_leg(leg: Dict):
    """One leg via ur_mover's /move_to_pose. Same moving/halted handshake as _move, so the GUI's
    Stopp halts it and nothing else starts a move meanwhile."""
    n = _node
    request = MoveToPose.Request()
    if 'relative_z' in leg:
        # Straight up along base Z from wherever the TCP is, orientation kept.
        request.x, request.y, request.z = 0.0, 0.0, float(leg['relative_z'])
        request.roll = request.pitch = request.yaw = 0.0
        request.relative = True
    else:
        target = leg['target']
        request.x, request.y, request.z = target['x'], target['y'], target['z']
        request.roll, request.pitch, request.yaw = target['roll'], target['pitch'], target['yaw']
        request.relative = False
    request.mode = leg['mode']

    with n.lock:
        if n.halted:
            return False, 'Roboter ist gestoppt - oben rechts "Weiter" drücken.'
        if n.moving:
            return False, 'Der Roboter fährt bereits.'
        n.moving = True
    try:
        if not _move_to_pose_ready():
            return False, '/move_to_pose ist nicht verfügbar.'
        result = _call(n.move_to_pose_client, request, MOVE_TIMEOUT_S)
        if result is None:
            return False, 'Zeitüberschreitung bei /move_to_pose.'
        message = result.message or ('ok' if result.success else 'fehlgeschlagen')
        return bool(result.success), message
    finally:
        with n.lock:
            n.moving = False


def _grasp_worker(legs: List[Dict], target: Optional[Dict]) -> None:
    total = len(legs)
    try:
        for number, leg in enumerate(legs, 1):
            label = STEP_LABELS[leg['step']]
            _grasp_update(step=f'{number}/{total} {label}', message=f'{label} …')
            ok, message = _move_leg(leg)
            if not ok:
                _grasp_update(state=GRASP_FAILED, step='',
                              message=f'Abgebrochen bei „{label}“: {message}')
                return
        if target is None:
            done = 'Auf Sicherheitsebene.'
        else:
            done = f'Angekommen: {target["name"]}, Rang {target["rank"]} (nicht gegriffen).'
        _grasp_update(state=IDLE, step='', message=done, at=target)
    except Exception as e:  # noqa: BLE001 - the GUI must not show "running" forever
        _grasp_update(state=GRASP_FAILED, step='', message=f'Abgebrochen: {e}')


def _mover_tcp() -> List[float]:
    # ur_mover's TCP: UR_TCP_Z_M along tool Z, no rotation (tcp_rotvec 0 in ur_mover.yaml).
    return [0.0, 0.0, _node.tool_z_offset, 0.0, 0.0, 0.0]


def _grasp_preflight() -> float:
    """What every grasp sequence checks before it starts. Returns the flange height now."""
    _refuse_while_running()
    if not _move_to_pose_ready():
        raise HTTPException(status_code=503,
                            detail='/move_to_pose (ur_mover) ist nicht verfügbar.')
    with _lock:
        freedrive = _freedrive
    if freedrive:
        _conflict('Bitte zuerst Freedrive ausschalten.')
    with _node.lock:
        if _node.halted:
            _conflict('Roboter ist gestoppt - oben rechts "Weiter" drücken.')
        if _node.moving:
            _conflict('Der Roboter fährt gerade.')
    # TF keeps answering with the last pose after the joint states stop, so freshness is judged
    # by the joint states - an old flange height would plan the rise from the wrong place.
    flange = _lookup(FLANGE_FRAME)
    if _current_joints() is None or flange is None:
        _conflict('Keine aktuellen Gelenkdaten / Flanschpose - läuft der UR-Treiber?')
    return flange['position_m'][2]


def _convert_steps(steps: List[Dict]) -> None:
    """Every absolute pose through the RPY conversion up front: one that cannot be expressed is
    refused before the arm moves at all, not after it has risen."""
    for step in steps:
        # A JOINT step becomes a joint goal at run time (_joint_transfer), not an RPY pose.
        if 'pose' in step and step.get('mode') != 'JOINT':
            try:
                step['target'] = _node.convert_waypoint(pendant_waypoint(step['pose']))['target']
            except ValueError as e:
                who = f' ({step["name"]}, {STEP_LABELS[step["step"]]})' if 'name' in step else ''
                _conflict(f'Pose nicht anfahrbar{who}: {e}')


def _launch_grasp(worker, args, summary: Optional[Dict], at: Optional[Dict],
                  record: Optional[Dict] = None) -> None:
    global _grasp_thread
    with _lock:
        if _grasp['state'] == RUNNING:
            _conflict('Während der Fahrt nicht möglich.')
        _grasp.update(state=RUNNING, step='', message='Fahrt startet …', target=summary,
                      record=record)
        if at:
            _grasp['at'] = at
        _grasp_thread = threading.Thread(target=worker, args=args, name='calib_grasp',
                                         daemon=True)
        _grasp_thread.start()


def _start_grasp_run(file: str, clearance_m: float, tcp: Optional[List[float]],
                     target: Optional[Dict]) -> Dict:
    flange_z = _grasp_preflight()
    try:
        clearance_m = check_clearance(clearance_m)
        tcp = check_tcp(tcp)
        plane_z = highest_flange_z(_load_grasp_file(file), tcp) + clearance_m
        legs = plan_legs(flange_z, grasp_flange(target, tcp) if target else None,
                         plane_z, _mover_tcp())
    except CalibError as e:
        _conflict(str(e))
    _convert_steps(legs)
    if not legs:
        _grasp_update(state=IDLE, step='', message='Schon auf Sicherheitsebene.', at=None)
        return get_state()

    summary = {k: target[k] for k in ('object', 'name', 'rank')} if target else None
    # `at` from the start, not on arrival: a run stopped on the way down leaves the gripper among
    # the objects too, and only a completed "Hochfahren" clears it.
    _launch_grasp(_grasp_worker, (legs, summary), summary, summary)
    tcp_text = (f'TCP z {tcp[2] * 1000.0:.2f} mm, rz {math.degrees(tcp[5]):.1f}°'
                if tcp is not None else 'Flanschposen der Datei')
    _set_message(f'Greifpose anfahren ({tcp_text}): Sicherheitsebene Flansch z = '
                 f'{plane_z * 1000.0:.0f} mm.')
    return get_state()


def _gripper_ready() -> bool:
    return (_node.gripper_command_client.service_is_ready()
            and _node.gripper_status_client.service_is_ready())


def _gripper_step(action: str):
    """Open ('place') or close ('pick') the Robotiq via the backend's own gripper code, under the
    same moving/halted handshake as a move. Returns (ok, message, status after it) - the status's
    gOBJ says whether closing stopped on an object."""
    n = _node
    with n.lock:
        if n.halted:
            return False, 'Roboter ist gestoppt - oben rechts "Weiter" drücken.', None
        if n.moving:
            return False, 'Der Roboter fährt bereits.', None
        n.moving = True
    try:
        result = n._set_gripper(action)
        if not result['success']:
            return False, result['message'], None
        return True, result['message'], n._poll_gripper_status(timeout=2.0, until=lambda s: True)
    finally:
        with n.lock:
            n.moving = False


def _joint_transfer(step: Dict):
    """A pose step sent as a joint goal: solved here from the current joints along the straight
    line (ur_kinematics), because MoveIt's KDL check refuses some of these reachable goals."""
    joints = _current_joints()
    if joints is None:
        return False, 'Keine aktuellen Gelenkdaten.'
    try:
        goal = plan_joint_transfer(joints, flange_from_tcp(step['pose'], _mover_tcp()),
                                   _node.tool_z_offset)
    except CalibError as e:
        return False, str(e)
    return _move(goal)


def _pick_summary(held: List[str], empty: List[str], unknown: List[str]) -> str:
    parts = []
    if held:
        parts.append('Gegriffen: ' + ', '.join(held) + '.')
    if empty:
        parts.append('Nichts gegriffen (Greifer ganz zu): ' + ', '.join(empty) + '.')
    if unknown:
        parts.append('Greiferstatus unbekannt: ' + ', '.join(unknown) + '.')
    return ' '.join(parts)


def _pick_worker(steps: List[Dict], objects: int) -> None:
    total = len(steps)
    held, empty, unknown = [], [], []
    try:
        for number, step in enumerate(steps, 1):
            label = STEP_LABELS[step['step']]
            who = f'{step["name"]}: ' if 'name' in step else ''
            _grasp_update(step=f'{number}/{total} {who}{label}', message=f'{who}{label} …')
            summary = ({k: step[k] for k in ('object', 'name', 'rank')}
                       if 'name' in step else None)
            if step['step'] == 'runter':
                # Down among the objects from here until "anheben" has finished.
                _grasp_update(at=summary, target=summary)
            if 'gripper' in step:
                ok, message, status = _gripper_step(step['gripper'])
            elif step.get('mode') == 'JOINT':
                (ok, message), status = _joint_transfer(step), None
            else:
                (ok, message), status = _move_leg(step), None
            if not ok:
                _grasp_update(state=GRASP_FAILED, step='', message=(
                    f'Abgebrochen bei {who}„{label}“: {message}. '
                    + _pick_summary(held, empty, unknown)).strip())
                return
            if step['step'] == 'greifen':
                g_obj = getattr(status, 'g_obj', None)
                if g_obj == GRIPPER_OBJECT_CLOSING:
                    held.append(step['name'])
                elif g_obj == GRIPPER_AT_POSITION:
                    empty.append(step['name'])
                else:
                    unknown.append(step['name'])
            elif step['step'] == 'anheben':
                _grasp_update(at=None)
        _grasp_update(state=IDLE, step='', at=None, message=(
            f'Fertig: alle {objects} Objekte durchlaufen. '
            + _pick_summary(held, empty, unknown)).strip())
    except Exception as e:  # noqa: BLE001 - the GUI must not show "running" forever
        _grasp_update(state=GRASP_FAILED, step='', message=f'Abgebrochen: {e}')


def _check_alignment_clear(low_z: float, grasp: Dict) -> None:
    """Refuse when the teleop controller would turn the gripper upright down at a grasp: it does
    so below its z_alignment_threshold whenever ur_mover hands the arm back - here between
    arriving and closing, which would twist the object in the jaws."""
    info = _alignment()
    threshold = info['threshold_m']
    if threshold is None or info['constraints'] is False:
        return
    if low_z < threshold + ALIGN_MARGIN_M:
        _conflict(
            f'Aufricht-Grenze {threshold * 1000:.0f} mm liegt nicht unter dem tiefsten '
            f'Greifpunkt ({grasp["name"]}: TCP z {low_z * 1000:.0f} mm) - der Teleop-Regler '
            'würde den Greifer beim Greifen senkrecht drehen. Erst die Aufricht-Grenze unter '
            f'{(low_z - ALIGN_MARGIN_M) * 1000:.0f} mm setzen, z. B. -50 mm.')


@router.get('/grasps/files')
def get_grasp_files():
    """calib_data's grasp files and GraspSim's exports (source 'graspsim'), newest first."""
    files = [{**f, 'source': 'calib_data'} for f in find_datasets(CALIB_DIR)]
    if GRASPSIM_EXPORTS.is_dir():
        files += [{**f, 'source': 'graspsim'} for f in find_datasets(GRASPSIM_EXPORTS, GRASPSIM_PREFIX)]
    files.sort(key=lambda f: f['modified'], reverse=True)
    return {'files': files}


@router.post('/grasps/to_capture')
def copy_grasps_to_capture(body: GraspToCaptureIn):
    """GraspSim's pendant export of a registered scene (real_scenes/scene_<k>) into the capture
    that was registered as it (its registration.json), next to its photos - replacing an earlier
    copy of the same name. Returns {run, name}: name as /grasps/files lists it."""
    try:
        relative = Path(body.path).relative_to(GRASPSIM_EXPORTS)
    except ValueError:
        _conflict(f'{body.path} liegt nicht unter {GRASPSIM_EXPORTS} - nur der Export einer '
                  'registrierten Szene gehört zu einer Aufnahme.')
    try:
        source = resolve_dataset(GRASPSIM_EXPORTS, relative.as_posix())
        load_dataset(source)
    except CalibError as e:
        _conflict(str(e))
    scene = source.relative_to(GRASPSIM_EXPORTS.resolve()).parts[0]
    index = real_scene_index(scene)
    if index is None:
        _conflict(f'{scene} ist keine registrierte Szene (scene_<k>).')
    run_dir = capture_of_real_scene(CALIB_DIR / CAPTURE_DIR, index)
    if run_dir is None:
        raise HTTPException(
            status_code=404,
            detail=f'Keine Aufnahme unter {CAPTURE_DIR}/ wurde als scene_{index} registriert '
                   '(registration.json: real_scene_index).')
    try:
        target = copy_into_capture(source, run_dir, CALIB_DIR)
    except OSError as e:
        raise HTTPException(status_code=500, detail=f'Kopieren fehlgeschlagen: {e}') from None
    return {'run': run_dir.name, 'name': target.relative_to(CALIB_DIR).as_posix()}


@router.get('/grasps')
def get_grasps(file: str):
    """The objects and their grasps, for the pickers. Poses included so the GUI can show them."""
    dataset = _load_grasp_file(file)
    return {
        'file': file,
        'created': dataset['created'],
        'tcp': dataset['tcp'],
        'note': dataset['note'],
        'highest_flange_z': highest_flange_z(dataset) if any(
            o['grasps'] for o in dataset['objects']) else None,
        'tool_z_offset': _node.tool_z_offset,
        'objects': dataset['objects'],
    }


@router.post('/grasps/goto')
def goto_grasp(body: GraspGotoIn):
    """Straight up to the travel plane, across to above the grasp, straight down onto it."""
    try:
        target = find_grasp(_load_grasp_file(body.file), body.object, body.rank)
    except CalibError as e:
        _conflict(str(e))
    return _start_grasp_run(body.file, body.clearance_m, body.tcp, target)


@router.post('/grasps/lift')
def lift_from_grasp(body: GraspLiftIn):
    """Only the straight rise to the travel plane - to leave a grasp before anything else moves."""
    return _start_grasp_run(body.file, body.clearance_m, body.tcp, None)


@router.post('/grasps/pick_all')
def pick_all(body: GraspPickAllIn):
    """Every object's rank-1 grasp in file order: onto it, grip, up, across to the drop point,
    release - see plan_pick_and_place."""
    flange_z = _grasp_preflight()
    if not _gripper_ready():
        raise HTTPException(status_code=503,
                            detail='Greifer (Robotiq2FGripperRobot*Srv) ist nicht verfügbar.')
    if not _move_ready():
        raise HTTPException(status_code=503, detail='/move_joints (ur_mover) ist nicht verfügbar.')
    mover_tcp = _mover_tcp()
    try:
        dataset = _load_grasp_file(body.file)
        clearance_m = check_clearance(body.clearance_m)
        tcp = check_tcp(body.tcp)
        drop = check_drop(body.drop_x_m, body.drop_y_m)
        grasps = pick_grasps(dataset, PICK_RANK)
        plane_z = highest_flange_z(dataset, tcp) + clearance_m
        steps = plan_pick_and_place(flange_z, grasps, plane_z, mover_tcp, drop, tcp)
        low_z, low = lowest_tcp_z(grasps, mover_tcp, tcp)
    except CalibError as e:
        _conflict(str(e))
    _check_alignment_clear(low_z, low)
    _convert_steps(steps)
    _launch_grasp(_pick_worker, (steps, len(grasps)), None, None)
    picked = {g['object'] for g in grasps}
    skipped = [o['name'] for o in dataset['objects'] if o['index'] not in picked]
    _set_message(
        f'Greifen + ablegen: {len(grasps)} Objekte (Rang {PICK_RANK}), Ablage x = '
        f'{drop[0] * 100:.1f} cm, y = {drop[1] * 100:.1f} cm, Sicherheitsebene Flansch z = '
        f'{plane_z * 1000.0:.0f} mm.'
        + (f' Ohne Rang {PICK_RANK}: {", ".join(skipped)}.' if skipped else ''))
    return get_state()


@router.post('/gripper/open')
def open_gripper():
    """Open the jaws - e.g. to let go of an object after a pick and place was stopped."""
    _refuse_while_running()
    if not _gripper_ready():
        raise HTTPException(status_code=503,
                            detail='Greifer (Robotiq2FGripperRobot*Srv) ist nicht verfügbar.')
    ok, message, _ = _gripper_step('place')
    if not ok:
        _conflict(f'Greifer öffnen: {message}')
    _set_message('Greifer geöffnet.')
    return get_state()


@router.post('/start_position')
def drive_to_start_position():
    """The arm's fixed start position (api_server's START_POSITION_JOINTS_DEG), as "Demo-Aufnahme
    (Real)" drives it: one PTP over the joints. Refused while a replay or grasp run drives - also
    between two of its moves - and, like a replay, while the gripper is still down at a grasp."""
    _refuse_while_running()
    _check_can_drive(photos=False)
    _set_message('Fahre zur Startposition …')
    try:
        result = _node.drive_to_start_position()
    except RuntimeError as e:
        _set_message('Fahrt zur Startposition nicht gestartet.')
        _conflict(str(e))
    except TimeoutError:
        _set_message('Fahrt zur Startposition: keine Antwort.')
        raise HTTPException(
            status_code=504,
            detail='Zeitüberschreitung bei /move_joints - Roboter prüfen, bevor ein neuer '
                   'Befehl kommt.') from None
    if not result['success']:
        _set_message('Fahrt zur Startposition abgebrochen.')
        _conflict(f'Startposition: {result["message"]}')
    _set_message('Arm steht in der Startposition.')
    return get_state()


@router.post('/gripper/close')
def close_gripper():
    """Close the jaws by hand, where the arm stands - says whether they stopped on an object."""
    _refuse_while_running()
    if not _gripper_ready():
        raise HTTPException(status_code=503,
                            detail='Greifer (Robotiq2FGripperRobot*Srv) ist nicht verfügbar.')
    ok, message, status = _gripper_step('pick')
    if not ok:
        _conflict(f'Greifer schließen: {message}')
    g_obj = getattr(status, 'g_obj', None)
    if g_obj == GRIPPER_OBJECT_CLOSING:
        _set_message('Greifer geschlossen - hält ein Objekt.')
    elif g_obj == GRIPPER_AT_POSITION:
        _set_message('Greifer geschlossen - ganz zu, nichts dazwischen.')
    else:
        _set_message('Greifer geschlossen.')
    return get_state()


# --- grasp recordings: the acquisition tab's "Start Recording" for a task with a grasp run ----
#
# Per object (rank 1, file order), not recorded: back on the travel plane, jaws open, across to
# above the object. Then start a recording, RECORD_PRE_ROLL_S standing still, runter/greifen/
# anheben, and stop it the moment the object is up - the operator taking it off is not in the bag. Then wait until the jaws are open (the GUI's button, or the
# SpaceMouse's open button, which robotiq_gripper's spacenav node handles on its own - only the
# gripper status tells this code about it), RELEASE_WAIT_S more, next object.
#
# Every bag gets GRASP_JSON beside its metadata.yaml (object, rank, result). A grasp that closed on
# nothing has its folder renamed bag_<stamp>_fehlgriff, one cut short by Stopp or an error
# bag_<stamp>_abgebrochen - visible in the annotation tab and to anything that globs bag_*.

# The recording runs this long before the arm heads down, so a bag starts with it standing still
# above the object.
RECORD_PRE_ROLL_S = 0.5
# After the jaws are open, before the arm heads for the next object.
RELEASE_WAIT_S = 3.0
# gPO at or below which the jaws count as open - api_server's own test for "already open".
GRIPPER_OPEN_PO = 13
RELEASE_POLL_S = 0.25
RECORDER_START_TIMEOUT_S = 10.0
# recorder_node joins its writer thread for up to 30 s before it answers.
RECORDER_STOP_TIMEOUT_S = 35.0
GRASP_JSON = 'grasp.json'
GRASP_JSON_SCHEMA = 1
BAG_MARKS = {'fehlgriff': '_fehlgriff', 'abgebrochen': '_abgebrochen'}
# recorder_node's answer to start_recording names the bag it opened.
RECORDER_STARTED = re.compile(r'Started recording to (\S+)')
RESULT_LABELS = {'gegriffen': 'gegriffen', 'fehlgriff': 'Fehlgriff (nichts gegriffen)',
                 'unbekannt': 'Greiferstatus unbekannt', 'abgebrochen': 'abgebrochen'}


class _RunStopped(Exception):
    """Ends a grasp recording run; the text is what the GUI shows."""


def _record_update(**fields) -> None:
    # A fresh dict every time: get_state() hands out a shallow copy of _grasp, which the JSON
    # encoder may still be walking when the worker changes something.
    with _lock:
        if _grasp.get('record') is not None:
            _grasp['record'] = {**_grasp['record'], **fields}


def _record_halted() -> bool:
    with _node.lock:
        return _node.halted


def _run_step(step: Dict, number: int, total: int):
    """One step of an object's sequence; raises _RunStopped if it fails. Returns the gripper
    status after a gripper step."""
    label = STEP_LABELS[step['step']]
    who = f'{step["name"]}: ' if 'name' in step else ''
    _grasp_update(step=f'Objekt {number}/{total} - {who}{label}', message=f'{who}{label} …')
    if 'gripper' in step:
        ok, message, status = _gripper_step(step['gripper'])
    else:
        (ok, message), status = _move_leg(step), None
    if not ok:
        raise _RunStopped(f'Abgebrochen bei {who}„{label}“: {message}')
    return status


def _grip_result(status) -> str:
    g_obj = getattr(status, 'g_obj', None)
    if g_obj == GRIPPER_OBJECT_CLOSING:
        return 'gegriffen'
    if g_obj == GRIPPER_AT_POSITION:
        return 'fehlgriff'
    return 'unbekannt'


def _start_recording() -> Optional[str]:
    """Start a bag via recorder_node; returns the path it reported (its own container's path)."""
    n = _node
    if n.recording:
        raise _RunStopped('Es läuft schon eine Aufnahme - Lauf beendet.')
    if not n.start_rec_client.service_is_ready():
        raise _RunStopped('start_recording (Recorder) ist nicht verfügbar.')
    result = _call(n.start_rec_client, Trigger.Request(), RECORDER_START_TIMEOUT_S)
    if result is None:
        raise _RunStopped('Zeitüberschreitung bei start_recording.')
    if not result.success:
        raise _RunStopped(f'Aufnahme startet nicht: {result.message}')
    match = RECORDER_STARTED.search(result.message or '')
    return match.group(1) if match else None


def _stop_recording() -> Tuple[bool, str]:
    n = _node
    if not n.stop_rec_client.service_is_ready():
        return False, 'stop_recording (Recorder) ist nicht verfügbar.'
    result = _call(n.stop_rec_client, Trigger.Request(), RECORDER_STOP_TIMEOUT_S)
    if result is None:
        return False, 'Zeitüberschreitung bei stop_recording.'
    return bool(result.success), result.message or ''


def _local_bag_dir(reported: Optional[str]) -> Optional[Path]:
    """The recorder's bag path as this container sees it: recorder_node writes to its own
    bag_output_dir, which is mounted here as one of the annotation tab's bag roots."""
    if not reported:
        return None
    bag = PurePosixPath(reported)
    for root in roots_from_env():
        base = Path(root.path)
        for candidate in (base / bag.parent.name / bag.name, base / bag.name):
            if (candidate / 'metadata.yaml').is_file():
                return candidate
    return None


def _file_bag(reported: Optional[str], info: Dict, mark: Optional[str]) -> str:
    """Write GRASP_JSON into the bag and rename it if `mark`. Returns the bag's name as it ends
    up, or a note why it could not be marked."""
    bag = _local_bag_dir(reported)
    if bag is None:
        return f'{PurePosixPath(reported).name if reported else "?"} (Ordner nicht gefunden)'
    try:
        write_json_atomic(bag / GRASP_JSON, info, bag.parent)
        if mark:
            marked = bag.with_name(bag.name + BAG_MARKS[mark])
            os.rename(bag, marked)
            bag = marked
    except OSError as e:
        _node.get_logger().error(f'Grasp recording: could not file {bag}: {e}')
        return f'{bag.name} (nicht markiert: {e})'
    return bag.name


def _bag_info(task: str, config: Dict, entry: Dict, plane_z: float, result: str) -> Dict:
    grasp = entry['grasp']
    return {
        'schema': GRASP_JSON_SCHEMA,
        'task': task,
        'file': config['file'],
        'object': grasp['object'],
        'name': grasp['name'],
        'rank': grasp['rank'],
        'result': result,
        'tcp_pose': grasp['tcp'],
        'flange_pose': grasp_flange(grasp, config['tcp']),
        'tcp_override': config['tcp'],
        'clearance_m': config['clearance_m'],
        'plane_flange_z_m': plane_z,
        'recorded_at': datetime.now().isoformat(timespec='seconds'),
    }


def _sleep_unless_halted(seconds: float, what: str) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if _record_halted():
            raise _RunStopped(f'Gestoppt {what}.')
        time.sleep(0.05)


def _wait_for_release(name: str) -> None:
    """Until the jaws are open: opened here on the GUI's request, or by anything else (the
    SpaceMouse) - only the gripper status shows that."""
    _record_update(phase='warten')
    _grasp_update(step='', message=f'{name} ist oben - Greifer öffnen (hier oder '
                                   'SpaceMouse-Taste) und Objekt abnehmen.')
    unreadable = False
    while True:
        if _record_halted():
            raise _RunStopped(f'Gestoppt beim Warten auf das Abnehmen von {name}.')
        if _record_release.is_set():
            _record_release.clear()
            _grasp_update(message='Greifer öffnet …')
            ok, message, _ = _gripper_step('place')
            if not ok:
                _grasp_update(message=f'Greifer öffnen: {message}')
        status = _node._poll_gripper_status(timeout=1.0, until=lambda s: True)
        if status is not None and status.g_po <= GRIPPER_OPEN_PO:
            return
        if (status is None) != unreadable:
            unreadable = status is None
            _grasp_update(message=(
                'Greiferstatus nicht lesbar - wartet weiter auf das Öffnen.' if unreadable else
                f'{name} ist oben - Greifer öffnen (hier oder SpaceMouse-Taste) und Objekt '
                'abnehmen.'))
        time.sleep(RELEASE_POLL_S)


def _record_worker(task: str, config: Dict, objects: List[Dict], plane_z: float) -> None:
    total = len(objects)
    results: List[Dict] = []
    reported = None             # the open recording's bag path, while one is open
    recording = False
    current: Optional[Dict] = None

    def finish_bag(result: str, mark: Optional[str]) -> None:
        bag = _file_bag(reported, _bag_info(task, config, current, plane_z, result), mark)
        results.append({**current['summary'], 'result': result, 'bag': bag})
        _record_update(results=list(results))
        _node.get_logger().info(f'Grasp recording {current["summary"]["name"]}: {result} -> {bag}')

    try:
        for number, entry in enumerate(objects, 1):
            if _record_finish.is_set():
                break
            current, summary = entry, entry['summary']
            _record_update(number=number, name=summary['name'], phase='vorbereiten')
            _grasp_update(target=summary)

            # Not recorded: back up on the plane - the SpaceMouse may have moved the arm while the
            # run waited - jaws open, and across to above the object.
            flange = _lookup(FLANGE_FRAME)
            if _current_joints() is None or flange is None:
                raise _RunStopped('Keine aktuellen Gelenkdaten / Flanschpose - läuft der '
                                  'UR-Treiber?')
            for leg in plan_legs(flange['position_m'][2], None, plane_z, _mover_tcp()):
                _run_step(dict(leg, **summary), number, total)
            _run_step(dict(summary, step='oeffnen', gripper='place'), number, total)
            recorded = []
            for step in entry['steps']:
                if step['step'] == 'ueber':
                    _run_step(step, number, total)
                else:
                    recorded.append(step)

            # Recorded: from standing above the object - straight down, grip, straight up.
            _grasp_update(message=f'{summary["name"]}: Aufnahme startet …')
            recording = True
            reported = _start_recording()
            _record_update(phase='aufnahme')
            _sleep_unless_halted(RECORD_PRE_ROLL_S, 'vor dem Runterfahren')
            result = 'unbekannt'
            for step in recorded:
                if step['step'] == 'runter':
                    # Down among the objects from here until "anheben" has finished.
                    _grasp_update(at=summary)
                status = _run_step(step, number, total)
                if step['step'] == 'greifen':
                    result = _grip_result(status)
                elif step['step'] == 'anheben':
                    _grasp_update(at=None)

            ok, message = _stop_recording()
            recording = False
            if not ok:
                raise _RunStopped(f'Aufnahme lässt sich nicht stoppen: {message}')
            finish_bag(result, 'fehlgriff' if result == 'fehlgriff' else None)
            reported = None

            _wait_for_release(summary['name'])
            if number < total and not _record_finish.is_set():
                _record_update(phase='weiter')
                end = time.monotonic() + RELEASE_WAIT_S
                while (left := end - time.monotonic()) > 0 and not _record_finish.is_set():
                    if _record_halted():
                        raise _RunStopped('Gestoppt vor dem nächsten Objekt.')
                    _grasp_update(message=f'Greifer offen - weiter in {math.ceil(left)} s …')
                    time.sleep(0.1)

        done = len(results)
        summary_text = _record_summary(results)
        _record_update(phase='fertig')
        _grasp_update(state=IDLE, step='', target=None, message=(
            (f'Fertig: alle {total} Objekte aufgenommen. ' if done == total else
             f'Beendet nach {done} von {total} Objekten. ') + summary_text).strip())
    except Exception as e:  # noqa: BLE001 - the GUI must not show "running" forever
        text = str(e) if isinstance(e, _RunStopped) else f'Abgebrochen: {e}'
        if not text.endswith(('.', '!', '?')):
            text += '.'
        if recording:
            ok, message = _stop_recording()
            if current is not None and reported:
                finish_bag('abgebrochen', 'abgebrochen')
            if not ok and _node.recording:
                text += f' Aufnahme läuft noch ({message}) - „Stop Recording“ drücken.'
        _record_update(phase='fertig')
        _grasp_update(state=GRASP_FAILED, step='',
                      message=f'{text} {_record_summary(results)}'.strip())


def _record_summary(results: List[Dict]) -> str:
    parts = [f'{r["name"]}: {RESULT_LABELS.get(r["result"], r["result"])}' for r in results]
    return ('Aufnahmen - ' + ', '.join(parts) + '.') if parts else ''


def _record_running() -> Optional[Dict]:
    with _lock:
        if _grasp['state'] == RUNNING and _grasp.get('record') is not None:
            return dict(_grasp['record'])
    return None


def recording_run_active() -> bool:
    """A grasp recording run owns the recorder and the selected task, also between its bags."""
    return _record_running() is not None


@router.post('/grasps/record')
def start_grasp_recording():
    """"Start Recording" for the selected task's grasp run: every object's rank-1 grasp, one bag
    each - see _record_worker. The run's configuration comes from tasks.json, not the request, so
    what runs is what the task says."""
    n = _node
    task = n.current_task_name
    if not task:
        _conflict('Erst eine Task wählen.')
    config = (n.load_tasks().get(task) or {}).get('grasp_run')
    if not config:
        _conflict(f'Task „{task}“ hat keine vordefinierten Greifposen.')
    if n.recording:
        _conflict('Es läuft schon eine Aufnahme - erst „Stop Recording“.')
    if not (n.start_rec_client.service_is_ready() and n.stop_rec_client.service_is_ready()):
        raise HTTPException(status_code=503, detail='Recorder (start/stop_recording) ist nicht '
                                                    'verfügbar.')
    _grasp_preflight()
    if not _gripper_ready():
        raise HTTPException(status_code=503,
                            detail='Greifer (Robotiq2FGripperRobot*Srv) ist nicht verfügbar.')
    mover_tcp = _mover_tcp()
    try:
        config = check_grasp_run(config)
        dataset = _load_grasp_file(config['file'])
        grasps = pick_grasps(dataset, PICK_RANK)
        plane_z = highest_flange_z(dataset, config['tcp']) + config['clearance_m']
        objects = [{
            'grasp': grasp,
            'summary': {k: grasp[k] for k in ('object', 'name', 'rank')},
            'steps': plan_grasp_lift(grasp, plane_z, mover_tcp, config['tcp']),
        } for grasp in grasps]
        low_z, low = lowest_tcp_z(grasps, mover_tcp, config['tcp'])
    except CalibError as e:
        _conflict(str(e))
    _check_alignment_clear(low_z, low)
    for entry in objects:
        _convert_steps(entry['steps'])

    _record_release.clear()
    _record_finish.clear()
    record = {'task': task, 'file': config['file'], 'total': len(objects), 'number': 0,
              'name': None, 'phase': 'vorbereiten', 'results': [], 'finishing': False,
              'wait_s': RELEASE_WAIT_S}
    _launch_grasp(_record_worker, (task, config, objects, plane_z), None, None, record)
    picked = {g['object'] for g in grasps}
    skipped = [o['name'] for o in dataset['objects'] if o['index'] not in picked]
    tcp = config['tcp']
    _set_message(
        f'Greifposen-Aufnahme „{task}“: {len(objects)} Objekte (Rang {PICK_RANK}), '
        + (f'TCP z {tcp[2] * 1000.0:.2f} mm, rz {math.degrees(tcp[5]):.1f}°, ' if tcp else
           'Flanschposen der Datei, ')
        + f'Sicherheitsebene Flansch z = {plane_z * 1000.0:.0f} mm.'
        + (f' Ohne Rang {PICK_RANK}: {", ".join(skipped)}.' if skipped else ''))
    return get_state()


@router.post('/grasps/record/release')
def release_grasp_recording():
    """Open the jaws while the run waits for the object to be taken (the worker does it)."""
    record = _record_running()
    if not record or record.get('phase') != 'warten':
        _conflict('Geht nur, während der Lauf auf das Abnehmen des Objekts wartet.')
    _record_release.set()
    return get_state()


@router.post('/grasps/record/finish')
def finish_grasp_recording():
    """No further object: the current one is still finished - recorded, lifted, taken off."""
    if not _record_running():
        _conflict('Es läuft keine Greifposen-Aufnahme.')
    _record_finish.set()
    _record_update(finishing=True)
    return get_state()


# --- the teleop controller's upright alignment -----------------------------------------------

def _alignment() -> Dict:
    """The height below which the teleop controller turns the gripper upright, as the GUI shows it.

    threshold_m stays None while the controller is down or predates the parameter.
    """
    state = {'node': IL_CONTROLLER, 'min_m': ALIGN_MIN_M, 'max_m': ALIGN_MAX_M,
             'threshold_m': None, 'constraints': None, 'message': ''}
    if not _ready('il_get'):
        return dict(state, message=f'{IL_CONTROLLER} läuft nicht.')
    request = GetParameters.Request(names=[ALIGN_PARAM, 'enable_coordinate_constraints'])
    result = _call(_clients['il_get'], request, PARAM_TIMEOUT_S)
    if result is None:
        return dict(state, message=f'{IL_CONTROLLER} antwortet nicht.')
    # One undeclared name and rclcpp answers with no values at all.
    if len(result.values) != 2 or result.values[0].type != ParameterType.PARAMETER_DOUBLE:
        return dict(state, message=(
            f'{IL_CONTROLLER} kennt „{ALIGN_PARAM}“ noch nicht - '
            'Container moveit_servo_il_controller neu starten.'))
    threshold, constraints = result.values
    return dict(state, threshold_m=threshold.double_value,
                constraints=constraints.bool_value
                if constraints.type == ParameterType.PARAMETER_BOOL else None)


@router.get('/alignment')
def get_alignment():
    return _alignment()


@router.post('/alignment')
def set_alignment(body: AlignmentIn):
    """Sets the height live. It moves nothing by itself - unless the gripper is tilted below it."""
    value = float(body.threshold_m)
    if not (math.isfinite(value) and ALIGN_MIN_M <= value <= ALIGN_MAX_M):
        _conflict(f'Aufricht-Grenze muss zwischen {ALIGN_MIN_M * 1000:.0f} und '
                  f'{ALIGN_MAX_M * 1000:.0f} mm liegen.')
    if not _ready('il_set'):
        _conflict(f'{IL_CONTROLLER} läuft nicht.')
    request = SetParameters.Request(parameters=[Parameter(
        name=ALIGN_PARAM,
        value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value))])
    result = _call(_clients['il_set'], request, PARAM_TIMEOUT_S)
    if result is None or not result.results:
        _conflict(f'{IL_CONTROLLER} antwortet nicht.')
    if not result.results[0].successful:
        _conflict(f'{IL_CONTROLLER} lehnt ab: {result.results[0].reason or "unbekannter Grund"}')
    _node.get_logger().warn(f'{ALIGN_PARAM} -> {value:.4f} m (set from the calibration tab)')
    return _alignment()
