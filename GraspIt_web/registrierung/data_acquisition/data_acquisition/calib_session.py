#!/usr/bin/env python3
"""Trajectory files and the replay loop behind the calibration-capture tab.

Ported from robot_cali's Streamlit controller (graspit/robot_cali/robot_cali/src/controller.py):
record joint poses by hand-guiding the arm, save them as a trajectory, then drive through a range
of them and take a photo at every pose.

No rclpy and no FastAPI in here. calib_api.py hands the robot and the camera in as two
callables, so everything below runs under plain pytest (test/test_calib_session.py).

File format, unchanged from robot_cali so its trajectories load as they are:

    {"created": "<iso>", "poses": [{"index": 0, "joint_names": [...], "joints": [6 x rad],
                                    "tcp": {"x", "y", "z", "q1", "q2", "q3", "q4"}, ...}, ...]}

`tcp` is base -> tool0_controller, the pose the pendant shows (it includes the pendant's TCP).
New recordings add `flange`, base -> tool0, in the same shape.
"""
import copy
import json
import math
import os
import re
import tempfile
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

JOINT_NAMES = [
    'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
    'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
]

TRAJECTORY_DIR = 'trajectories'
CAPTURE_DIR = 'captures'
# The colour photo a replay stores per pose, in captures/<run>/ (the name robot_cali reads).
CAPTURE_IMAGE = 'cam_1__replay_{index:03d}.png'
CAPTURE_IMAGE_RE = re.compile(r'^cam_1__replay_(\d{3,})\.png$')

IDLE, RUNNING, PAUSED = 'idle', 'running', 'paused'


class CalibError(ValueError):
    """A request that cannot be carried out; the message is meant for the operator."""


# --- files ---------------------------------------------------------------------------------


def own_like(path: Path, root: Path) -> None:
    """Give `path` to the owner of `root`.

    The backend runs as root in its container, and `root` is a bind mount owned by the user on
    the host - who should be able to delete what lands there.
    """
    try:
        st = os.stat(root)
        os.chown(path, st.st_uid, st.st_gid)
    except OSError:
        pass


def ensure_dir(path: Path, root: Path) -> Path:
    path.mkdir(parents=True, exist_ok=True)
    own_like(path, root)
    return path


def write_json_atomic(path: Path, data, root: Optional[Path] = None) -> None:
    """Write next to the target, then rename over it: a crash never leaves half a file."""
    tmp = None
    try:
        with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=str(path.parent),
                                         prefix=f'.{path.name}.', suffix='.tmp',
                                         delete=False) as f:
            tmp = Path(f.name)
            json.dump(data, f, indent=2, ensure_ascii=False)
            f.write('\n')
            f.flush()
            os.fsync(f.fileno())
        # NamedTemporaryFile creates 0600, which only root could read back.
        os.chmod(tmp, 0o644)
        os.replace(tmp, path)
        tmp = None
        if root is not None:
            own_like(path, root)
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)


def trajectory_filename(name: str) -> str:
    """Turn an operator-typed name into a plain `<name>.json` - no paths, no dotfiles."""
    name = str(name or '').strip()
    if name.lower().endswith('.json'):
        name = name[:-5]
    if not name:
        raise CalibError('Bitte einen Dateinamen angeben.')
    if '/' in name or '\\' in name or name.startswith('.'):
        raise CalibError('Der Dateiname darf keinen Pfad enthalten und nicht mit "." beginnen.')
    return f'{name}.json'


def joint_vector(value, label: str) -> List[float]:
    try:
        joints = [float(v) for v in value]
    except (TypeError, ValueError):
        raise CalibError(f'{label}: Gelenkwerte sind ungültig.')
    if len(joints) != len(JOINT_NAMES):
        raise CalibError(f'{label}: Es werden genau {len(JOINT_NAMES)} Gelenkwerte erwartet.')
    if not all(math.isfinite(v) for v in joints):
        raise CalibError(f'{label}: Gelenkwerte enthalten NaN oder unendliche Werte.')
    return joints


def parse_trajectory(data) -> List[Dict]:
    """Return the poses of a trajectory document, checked for shape (joints: at replay start)."""
    if not isinstance(data, dict):
        raise CalibError('Die Trajektorien-JSON muss ein Objekt enthalten.')
    poses = data.get('poses')
    if not isinstance(poses, list):
        raise CalibError('In der JSON-Datei fehlt die Liste "poses".')
    for position, pose in enumerate(poses):
        if not isinstance(pose, dict):
            raise CalibError(f'Trajektorienpunkt {position} ist ungültig.')
    return poses


def load_trajectory(path: Path) -> List[Dict]:
    try:
        with path.open('r', encoding='utf-8-sig') as f:
            data = json.load(f)
    except json.JSONDecodeError as e:
        raise CalibError(f'Ungültige JSON-Datei in Zeile {e.lineno}, Spalte {e.colno}: {e.msg}')
    except (OSError, UnicodeError) as e:
        raise CalibError(f'Datei kann nicht gelesen werden: {e}')
    return parse_trajectory(data)


def trajectory_document(poses: List[Dict]) -> Dict:
    return {'created': datetime.now().isoformat(), 'poses': copy.deepcopy(poses)}


def list_trajectories(directory: Path) -> List[Dict]:
    """List the trajectory files in `directory`, newest first; unreadable ones with an error."""
    entries = []
    if not directory.is_dir():
        return entries
    for path in directory.glob('*.json'):
        if path.name.startswith('.'):
            continue
        entry = {'name': path.name, 'modified': path.stat().st_mtime, 'poses': None, 'error': None}
        try:
            entry['poses'] = len(load_trajectory(path))
        except CalibError as e:
            entry['error'] = str(e)
        entries.append(entry)
    entries.sort(key=lambda e: e['modified'], reverse=True)
    return entries


def list_captures(directory: Path) -> List[Dict]:
    """The run folders in `directory` that hold colour photos, newest first.

    [{'name', 'modified', 'images': [pose index, ...]}] - the overlay in the camera view picks
    from these.
    """
    runs = []
    if not directory.is_dir():
        return runs
    for run in directory.iterdir():
        if not run.is_dir() or run.name.startswith('.'):
            continue
        matches = (CAPTURE_IMAGE_RE.match(p.name) for p in run.iterdir())
        images = sorted(int(m.group(1)) for m in matches if m)
        if images:
            runs.append({'name': run.name, 'modified': run.stat().st_mtime, 'images': images})
    runs.sort(key=lambda r: r['modified'], reverse=True)
    return runs


def capture_image_path(directory: Path, run: str, index: int) -> Path:
    """The colour photo of pose `index` in run folder `run` - only directly below `directory`."""
    if not run or run.startswith('.') or '/' in run or '\\' in run:
        raise CalibError(f'Ungültiger Aufnahmeordner: {run!r}')
    if index < 0:
        raise CalibError(f'Ungültiger Index: {index}')
    path = directory / run / CAPTURE_IMAGE.format(index=index)
    if not path.is_file():
        raise CalibError(f'Kein Foto {path.name} in {run}.')
    return path


def validate_range(count: int, start, end) -> Tuple[int, int]:
    """Inclusive, 0-based list indices into a trajectory of `count` poses."""
    if count <= 0:
        raise CalibError('Keine Trajektorie geladen.')
    try:
        start = int(start)
        end = count - 1 if end is None else int(end)
    except (TypeError, ValueError):
        raise CalibError('Start- und Endindex müssen ganze Zahlen sein.')
    for label, value in (('Startindex', start), ('Endindex', end)):
        if not 0 <= value < count:
            raise CalibError(f'Der {label} muss zwischen 0 und {count - 1} liegen.')
    if start > end:
        raise CalibError('Der Startindex darf nicht größer als der Endindex sein.')
    return start, end


# --- replay --------------------------------------------------------------------------------

# move(joints) -> (ok, message). Blocks until the arm has arrived or the move failed.
MoveFn = Callable[[List[float]], Tuple[bool, str]]
# capture(source_index, target_joints) -> (ok, message). Takes the photo and writes its files.
CaptureFn = Callable[[int, List[float]], Tuple[bool, str]]


class ReplayRunner:
    """Drive to each pose of a range in turn and take a photo there.

    pause() takes effect after the pose in progress has been reached and photographed - a move is
    never cut short here (the GUI's Stopp button, ur_mover's /stop_motion, is for that). A failed
    move or photo pauses at that pose, so resume() repeats it rather than leaving a hole.

    start(..., photos=False) only drives: no settle pause, no capture call. Used to bring the arm
    back to a recorded pose, e.g. to put the scene back the way an earlier run photographed it.
    resume() keeps the mode of the run it continues.
    """

    def __init__(self, move: MoveFn, capture: CaptureFn, settle_s: float = 0.5):
        self._move = move
        self._capture = capture
        self._settle_s = settle_s
        self._lock = threading.Lock()
        self._pause = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._state = IDLE
        self._targets: List[List[float]] = []
        self._sources: List[int] = []
        self._next = 0              # position in _targets the next run continues from
        self._done = 0              # poses reached and photographed in this run
        self._photos = True         # False: drive only, no capture call
        self._message = ''

    @property
    def running(self) -> bool:
        with self._lock:
            return self._state == RUNNING

    def snapshot(self) -> Dict:
        with self._lock:
            total = len(self._targets)
            return {
                'state': self._state,
                'current': self._next,
                'total': total,
                'captured': self._done,
                'photos': self._photos,
                'start': self._sources[0] if self._sources else None,
                'end': self._sources[-1] if self._sources else None,
                # The trajectory index the next resume drives to.
                'next_index': self._sources[self._next] if self._next < total else None,
                'message': self._message,
            }

    def start(self, poses: List[Dict], start, end, photos: bool = True) -> str:
        start, end = validate_range(len(poses), start, end)
        targets = [joint_vector(poses[i].get('joints'), f'Pose {i}')
                   for i in range(start, end + 1)]
        with self._lock:
            if self._state == RUNNING:
                raise CalibError('Der Roboter fährt bereits.')
            self._targets = targets
            self._sources = list(range(start, end + 1))
            self._next = 0
            self._done = 0
            self._photos = bool(photos)
        what = 'Abfahren mit Fotos' if photos else 'Nur fahren, ohne Fotos'
        return self._launch(f'{what}: Indizes {start} bis {end} ({len(targets)} Posen).')

    def resume(self) -> str:
        with self._lock:
            if self._state != PAUSED:
                raise CalibError('Es gibt keine pausierte Fahrt.')
            index = self._sources[self._next]
        return self._launch(f'Fahrt wird ab Index {index} fortgesetzt.')

    def pause(self) -> bool:
        with self._lock:
            if self._state != RUNNING:
                return False
        self._pause.set()
        return True

    def reset(self) -> None:
        """Forget a paused or finished run, e.g. when another trajectory is loaded."""
        with self._lock:
            if self._state == RUNNING:
                raise CalibError('Während der Fahrt nicht möglich.')
            self._state = IDLE
            self._targets, self._sources = [], []
            self._next = self._done = 0
            self._photos = True
            self._message = ''

    def join(self, timeout: Optional[float] = None) -> None:
        thread = self._thread
        if thread is not None:
            thread.join(timeout)

    def _launch(self, message: str) -> str:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                raise CalibError('Die vorherige Fahrt wird noch beendet.')
            self._state = RUNNING
            self._message = message
            self._pause.clear()
            self._thread = threading.Thread(target=self._worker, name='calib_replay', daemon=True)
            self._thread.start()
        return message

    def _stop_at(self, position: int, message: str) -> None:
        with self._lock:
            self._next = position
            self._state = PAUSED
            self._message = message

    def _worker(self) -> None:
        with self._lock:
            targets = copy.deepcopy(self._targets)
            sources = list(self._sources)
            position = self._next
            photos = self._photos
        total = len(targets)
        try:
            while position < total:
                index = sources[position]
                if self._pause.is_set():
                    self._stop_at(position, f'Pausiert vor Index {index}.')
                    return

                ok, message = self._move(targets[position])
                if not ok:
                    self._stop_at(position, f'Index {index} nicht angefahren: {message}')
                    return

                if photos:
                    # JointState, TF and the camera need a moment to show the arm standing still.
                    time.sleep(self._settle_s)
                    ok, message = self._capture(index, targets[position])
                    if not ok:
                        self._stop_at(position,
                                      f'Foto bei Index {index} fehlgeschlagen: {message}')
                        return
                else:
                    message = 'angefahren.'

                position += 1
                with self._lock:
                    self._next = position
                    if photos:
                        self._done += 1
                    self._message = f'Index {index}: {message}'

                if self._pause.is_set() and position < total:
                    self._stop_at(position, f'Pausiert nach Index {index}. '
                                            f'Weiter ab Index {sources[position]}.')
                    return

            with self._lock:
                self._state = IDLE
                if photos:
                    self._message = f'Fertig: {total} Posen abgefahren und fotografiert.'
                elif total == 1:
                    self._message = f'Fertig: Index {sources[0]} angefahren (ohne Foto).'
                else:
                    self._message = f'Fertig: {total} Posen abgefahren (ohne Fotos).'
        except Exception as e:  # noqa: BLE001 - a crash must leave a resumable state behind
            self._stop_at(position, f'Abgebrochen bei Position {position}: {e}')
