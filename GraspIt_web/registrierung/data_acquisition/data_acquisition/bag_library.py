#!/usr/bin/env python3
"""Read-side library for recorded rosbags: discovery, metadata, frames, motion, annotations.

Deliberately free of rclpy *module-level* imports, for the same reason scene_store.py is: the
path handling, the annotation schema and the trash logic are the parts that can silently
corrupt or lose an operator's work, and they must be testable with plain `pytest` on any
machine. The functions that genuinely need ROS import it lazily, inside the call.

Four things here are worth understanding before changing them:

1. Bags are read by talking to the rosbag2 SQLite file directly rather than through
   rosbag2_py. SequentialReader cannot seek, and `read_bag()` in bag_to_npy.py deserializes
   the whole bag including every image payload - fine for a one-shot CLI, hopeless for
   scrubbing a timeline. The `messages` table is ordered by timestamp per topic, so one frame
   is one indexed lookup.

2. Annotations are NOT stored beside the bag. An archive root may be mounted read-only, and an
   annotation must still be writable there. They live under DATA_DIR next to tasks.json and
   scene.json, nested by root and task so two tasks may each hold a `bag_20260806_120944`.

3. Stage names belong to the experiment (the task folder), not to a bag. They are defined once
   and every bag of that experiment picks from the same list, so a training set never ends up
   with one bag's "grasp" and another's "Grasp " as different stages.

4. Every task and bag name in a request arrives from a browser. `_safe_child` is the only thing
   standing between that and an arbitrary filesystem read, so all path building goes through it.
"""
from collections import OrderedDict
from datetime import datetime
import math
import os
import re
import shutil
import sqlite3
import threading
from typing import Dict, List, Optional, Tuple

from data_acquisition.scene_store import _atomic_write_json, _read_json
import yaml

# Where annotations live. Same absolute-path reasoning as api_server.DATA_DIR: `ros2 run`
# executes the installed copy under /ros_ws/install, rebuilt on every container start, so a
# __file__-relative path would write into a throwaway directory.
DATA_DIR = os.environ.get(
    'DATA_ACQUIS_DATA_DIR', '').strip() or '/ros_ws/src/data_acquisition/data'
ANNOTATION_DIR = os.path.join(DATA_DIR, 'bag_annotations')
TASKS_FILE = os.path.join(DATA_DIR, 'tasks.json')

# Deleted bags are moved here, under the root they came from. Named with a leading dot so task
# discovery skips it without needing a special case anywhere else.
TRASH_DIRNAME = '.trash'

# A directory is a bag if and only if it holds this. rosbag2 writes it on close, so a bag whose
# recording crashed has none and is correctly not offered for annotation.
METADATA_NAME = 'metadata.yaml'

# The marker topic recorder_node.py force-appends to every recording. Replayed out of the bag to
# seed the stage timeline, so an operator who clicked stages live does not re-enter them.
STAGE_TOPIC = '/recording_stage'

ANNOTATION_SCHEMA = 1
STATUS_VALUES = ('ok', 'needs_review', 'authorized')
MAX_LABEL_LENGTH = 80
MAX_INFO_VALUE_LENGTH = 4000

IMAGE_TYPES = ('sensor_msgs/msg/CompressedImage',)
TF_TYPE = 'tf2_msgs/msg/TFMessage'
GRIPPER_TYPE = 'robotiq_hand_e_gripper_interfaces/msg/Robotiq2FGripperRobotInput'

# --- motion: TCP track and gripper state -----------------------------------------------------
# The frames and the horizons must agree with policylearning's config.yaml (steribot_tf_parent/
# child, pred_horizon, steribot_obs_dt_ms, steribot_action_dt_ms, *_sync_ms). The trajectory this
# tab draws is meant to be the one the policy is trained on; a different frame or step would show
# the operator a plausible-looking trajectory that is not the training target.
TCP_PARENT_FRAME = 'base'
TCP_CHILD_FRAME = 'tool0_controller'
# The tool length, in metres: 0.2047, the robot's own pendant TCP (Installation -> TCP, and
# api_server.TOOL_Z_OFFSET). NOT policylearning's config.yaml value of 0.235, which is wrong.
#
# Note what this is applied to. Measured on a recorded bag with time-synchronised /tf, the arm's
# own chain gives d5 = 119.8 mm and d6 = 116.5 mm (so wrist_3's origin is already the flange), and
# from there to tool0_controller is a further 204.3 mm - i.e. tool0_controller is already the TCP,
# not the flange. Applying this offset on top therefore shifts the drawn path a tool length beyond
# the gripper; it is kept here only so the bag view matches what policylearning trained on. The
# live demo view adds nothing (see demo_api).
TCP_OFFSET_M = (0.0, 0.0, 0.2047)
TRAJECTORY_CONFIG = {
    'obs_horizon': 2,
    'obs_dt_s': 0.1,
    'pred_horizon': 16,
    'action_dt_s': 0.1,
    'tf_max_gap_s': 0.1,
    'gripper_sync_s': 0.12,
}
# The UR controller publishes tool0_controller at up to 500 Hz. The browser interpolates between
# samples for the 100 ms action steps, so 50 Hz loses nothing visible and keeps a minute-long bag
# a few hundred kilobytes instead of megabytes.
MOTION_SAMPLE_S = 0.02
MOTION_CACHE_SIZE = 8
# Robotiq2FGripperRobotInput is eight uint8 fields. CDR puts a 4-byte encapsulation header in
# front and never pads between uint8s, so gPO (7th field) is byte 10. Read directly rather than
# deserialized: the interface package is not needed to read it, and the offset cannot drift
# without the .msg file changing.
GRIPPER_CDR_HEADER = 4
GRIPPER_FIELD_COUNT = 8
GRIPPER_PO_INDEX = 6

# Ungrouped bags: recorder_node.py writes straight into bag_output_dir when no task is selected,
# so a root can hold bag directories directly as well as task subdirectories. They are presented
# as one pseudo-task with an empty id rather than being hidden.
UNGROUPED_ID = ''
UNGROUPED_LABEL = '(ungrouped)'

# --- experiment info (the team's dataset_info_template.txt) -----------------------------------
INFO_FILENAME = 'info.txt'
INFO_HEADER = [
    '# --------------------------------------------------------------',
    '# Naming:  yymmdd_<name>        e.g.  250914_cube_stacking',
    '# Layout:',
    '#   250914_cube_stacking/',
    '#     dataset/    <- recorded data',
    '#     info.txt    <- this file',
    '# Fill every field, use "-" if not applicable.',
    '# --------------------------------------------------------------',
]
INFO_FIELDS = [
    {'key': 'date', 'label': 'date', 'group': 0, 'hint': 'YYYY-MM-DD'},
    {'key': 'recorded_by', 'label': 'recorded by', 'group': 0, 'hint': 'name'},
    {'key': 'type', 'label': 'type', 'group': 0, 'hint': 'manual | scripted | mixed'},
    {'key': 'task', 'label': 'task', 'group': 1, 'hint': 'one line, what is being done'},
    {'key': 'prompt', 'label': 'prompt', 'group': 1,
     'hint': 'language instruction for the policy, exactly as used'},
    {'key': 'objects', 'label': 'objects', 'group': 1,
     'hint': 'objects + relevant properties (size, weight, color)'},
    {'key': 'scene', 'label': 'scene', 'group': 1,
     'hint': 'table/workcell, background, lighting, distractors'},
    {'key': 'variation', 'label': 'variation', 'group': 1,
     'hint': 'what changes between episodes (object pose, clutter, ...)'},
    {'key': 'episodes', 'label': 'episodes', 'group': 2, 'hint': 'total number of recordings'},
    {'key': 'successful', 'label': 'successful', 'group': 2,
     'hint': 'n successful; failures included? yes/no'},
    {'key': 'duration', 'label': 'duration', 'group': 2, 'hint': 'avg per episode / total'},
    {'key': 'size', 'label': 'size', 'group': 3, 'hint': 'on disk'},
    {'key': 'cameras', 'label': 'cameras', 'group': 3,
     'hint': 'name, mount (wrist/top/side), resolution, fps'},
    {'key': 'other_topics', 'label': 'other topics', 'group': 3,
     'hint': 'joint pos/vel, EE pose, gripper state, F/T, depth, audio'},
    {'key': 'issues', 'label': 'issues', 'group': 4,
     'hint': 'bad episode ids, dropped frames, anything odd'},
    {'key': 'notes', 'label': 'notes', 'group': 4, 'hint': ''},
]
INFO_KEYS = tuple(field['key'] for field in INFO_FIELDS)
INFO_LABEL_WIDTH = 17
# Topics that are recording infrastructure, not data a trainer would ask about.
INFO_IGNORED_TOPICS = (STAGE_TOPIC, '/tf_static', '/rosout', '/parameter_events')


class BagLibraryError(Exception):
    """Raised for a bad request: unknown root, escaping path, unsupported storage.

    The API layer turns this into a 400 rather than a 500 - every one of these is something
    the caller asked for that does not exist or is not allowed, not something that broke.
    """


# --- roots ---------------------------------------------------------------------------------

class BagRoot:
    """One browsable directory of bags, as configured in DATA_ACQUIS_BAG_ROOTS."""

    def __init__(self, root_id: str, label: str, path: str):
        """Build a root from its configured id, display label and filesystem path."""
        self.id = root_id
        self.label = label
        self.path = os.path.abspath(path)

    def exists(self) -> bool:
        """Report whether the configured path is actually mounted."""
        return os.path.isdir(self.path)

    def writable(self) -> bool:
        """Report whether this root accepts a delete or an info.txt.

        Probed rather than assumed: an archive is usually bind-mounted :ro, and the UI disables
        those actions instead of letting them fail at the server.
        """
        return os.access(self.path, os.W_OK | os.X_OK)

    def to_dict(self) -> Dict:
        """Serialize this root for the API."""
        return {
            'id': self.id,
            'label': self.label,
            'path': self.path,
            'exists': self.exists(),
            'writable': self.exists() and self.writable(),
        }


def parse_roots(spec: str) -> List[BagRoot]:
    """Parse `id=Label=/path,id2=/path2` into roots, skipping malformed entries.

    A typo in one entry must not take the whole annotation feature down, so a bad entry is
    dropped and the rest still load.
    """
    roots: List[BagRoot] = []
    seen = set()
    for chunk in (spec or '').split(','):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = [p.strip() for p in chunk.split('=')]
        if len(parts) == 2:
            root_id, label, path = parts[0], parts[0], parts[1]
        elif len(parts) >= 3:
            root_id, label, path = parts[0], parts[1], '='.join(parts[2:])
        else:
            continue
        if not root_id or not path or root_id in seen:
            continue
        seen.add(root_id)
        roots.append(BagRoot(root_id, label or root_id, path))
    return roots


def roots_from_env(env_value: Optional[str] = None) -> List[BagRoot]:
    """Build the configured roots from DATA_ACQUIS_BAG_ROOTS."""
    spec = env_value if env_value is not None else os.environ.get('DATA_ACQUIS_BAG_ROOTS', '')
    return parse_roots(spec)


class BagLibrary:
    """Everything the annotation API needs, over a fixed set of roots."""

    def __init__(self, roots: List[BagRoot], annotation_dir: str = ANNOTATION_DIR,
                 tasks_file: str = TASKS_FILE):
        """Build a library over `roots`, storing annotations under `annotation_dir`."""
        self.roots = list(roots)
        self.annotation_dir = annotation_dir
        self.tasks_file = tasks_file
        self._by_id = {r.id: r for r in self.roots}
        # sqlite connections are cached per db file: opening one per frame request would be a
        # syscall storm while scrubbing. check_same_thread=False because uvicorn runs these sync
        # handlers on a threadpool, so consecutive requests for one bag land on other threads.
        self._connections: Dict[str, sqlite3.Connection] = {}
        self._conn_lock = threading.Lock()
        # Extracting the TCP track means deserializing every tool0_controller transform, which
        # takes a moment on a long bag. Kept for the few bags most recently opened, keyed by the
        # db file's mtime so a replaced bag is never served stale.
        self._motion_cache: 'OrderedDict[Tuple[str, float], Dict]' = OrderedDict()
        self._motion_lock = threading.Lock()

    # --- paths ---------------------------------------------------------------------------

    def root(self, root_id: str) -> BagRoot:
        """Look up a configured root, or raise if it is unknown or not mounted."""
        root = self._by_id.get(root_id)
        if root is None:
            raise BagLibraryError(f"Unknown bag root '{root_id}'")
        if not root.exists():
            raise BagLibraryError(f"Bag root '{root_id}' is not mounted at {root.path}")
        return root

    def bag_dir(self, root_id: str, task: str, bag: str) -> str:
        """Resolve one bag's directory, rejecting any name that escapes the root."""
        root = self.root(root_id)
        parts = [p for p in (task or '', bag) if p]
        return _safe_child(root.path, *parts)

    # --- discovery -----------------------------------------------------------------------

    def list_tasks(self, root_id: str) -> List[Dict]:
        """List task folders in a root, plus a pseudo-task for bags sitting directly in it.

        A subdirectory holding no bags at all is skipped: a bag root often sits beside unrelated
        output folders, and listing those as empty tasks makes the picker useless.
        """
        root = self.root(root_id)
        tasks: List[Dict] = []

        ungrouped = _bag_dirs_in(root.path)
        if ungrouped:
            tasks.append(self._task_entry(root_id, UNGROUPED_ID, UNGROUPED_LABEL, ungrouped))

        for name in sorted(os.listdir(root.path)):
            if name.startswith('.'):
                continue
            path = os.path.join(root.path, name)
            if not os.path.isdir(path) or _is_bag_dir(path):
                continue
            bags = _bag_dirs_in(path)
            if not bags:
                continue
            tasks.append(self._task_entry(root_id, name, name, bags))
        return tasks

    def _task_entry(self, root_id: str, task_id: str, label: str, bags: List[str]) -> Dict:
        annotated = sum(
            1 for bag in bags if self.load_annotation(root_id, task_id, bag) is not None)
        record = self.load_task_annotation(root_id, task_id) or {}
        info = record.get('info') or {}
        labels, _ = self.stage_labels(root_id, task_id)
        return {
            'id': task_id,
            'label': label,
            'bag_count': len(bags),
            'annotated_count': annotated,
            'stage_label_count': len(labels),
            'info_filled': sum(1 for key in INFO_KEYS if str(info.get(key) or '').strip()),
            'info_total': len(INFO_KEYS),
        }

    def list_bags(self, root_id: str, task: str) -> List[Dict]:
        """List the bags in one task folder, each with a compact annotation summary."""
        root = self.root(root_id)
        base = _safe_child(root.path, task) if task else root.path
        entries = []
        for bag in _bag_dirs_in(base):
            try:
                summary = self.bag_summary(root_id, task, bag)
            except BagLibraryError as exc:
                # One unreadable bag must not blank the whole list - it is reported in place.
                summary = {'name': bag, 'task': task, 'root': root_id, 'error': str(exc)}
            summary['annotation'] = _annotation_summary(self.load_annotation(root_id, task, bag))
            entries.append(summary)
        return entries

    # --- bag metadata --------------------------------------------------------------------

    def bag_summary(self, root_id: str, task: str, bag: str) -> Dict:
        """Describe a bag from metadata.yaml alone, reading no messages.

        This is what keeps a 200-bag task folder listing instantly: opening each bag's SQLite
        file just to show a duration would make the list cost a noticeable pause per bag.
        """
        path = self.bag_dir(root_id, task, bag)
        info = _read_metadata(path).get('rosbag2_bagfile_information') or {}
        start_ns = int(((info.get('starting_time') or {}).get('nanoseconds_since_epoch')) or 0)
        duration_ns = int(((info.get('duration') or {}).get('nanoseconds')) or 0)
        topics = _topics_from_metadata(info)
        return {
            'name': bag,
            'task': task,
            'root': root_id,
            'start_ns': start_ns,
            'duration_s': duration_ns / 1e9,
            'message_count': int(info.get('message_count') or 0),
            'storage_identifier': info.get('storage_identifier') or '',
            'size_bytes': _dir_size(path),
            'topic_count': len(topics),
            'topics': topics,
            'image_topics': [t['name'] for t in topics if t['type'] in IMAGE_TYPES],
            'has_tf': any(t['type'] == TF_TYPE for t in topics),
            'gripper_topic': next(
                (t['name'] for t in topics if t['type'] == GRIPPER_TYPE), None),
        }

    def bag_detail(self, root_id: str, task: str, bag: str,
                   image_topic: Optional[str] = None) -> Dict:
        """Describe a bag in full: summary, frame index, its own stage markers, annotations."""
        summary = self.bag_summary(root_id, task, bag)
        _require_sqlite(summary)

        path = self.bag_dir(root_id, task, bag)
        topic_ids = self._topic_ids(path)
        t0_ns = self._t0_ns(path)

        topic = image_topic or (summary['image_topics'][0] if summary['image_topics'] else None)
        frames = self.frame_timestamps(root_id, task, bag, topic) if topic else []
        has_stages = STAGE_TOPIC in topic_ids
        labels, source = self.stage_labels(root_id, task)

        summary.update({
            't0_ns': t0_ns,
            'image_topic': topic,
            # Seconds since bag start - the axis the whole UI works in. Sent instead of raw
            # nanoseconds so the browser never does 64-bit arithmetic in a float.
            'frame_times_s': [(ts - t0_ns) / 1e9 for ts in frames] if t0_ns else [],
            'frame_count': len(frames),
            'has_stage_topic': has_stages,
            'stage_markers': self.stage_markers(root_id, task, bag) if has_stages else [],
            'stage_labels': labels,
            'stage_labels_source': source,
            'annotation': self.load_annotation(root_id, task, bag),
        })
        return summary

    # --- sqlite access -------------------------------------------------------------------

    def _connect(self, db_path: str) -> sqlite3.Connection:
        with self._conn_lock:
            conn = self._connections.get(db_path)
            if conn is None:
                conn = sqlite3.connect(
                    f'file:{db_path}?mode=ro', uri=True, check_same_thread=False)
                self._connections[db_path] = conn
            return conn

    def close(self) -> None:
        """Close every cached bag connection."""
        with self._conn_lock:
            for conn in self._connections.values():
                try:
                    conn.close()
                except sqlite3.Error:
                    pass
            self._connections.clear()

    def _db_path(self, bag_path: str) -> str:
        info = _read_metadata(bag_path).get('rosbag2_bagfile_information') or {}
        files = info.get('relative_file_paths') or []
        name = os.path.basename(bag_path)
        if not files:
            raise BagLibraryError(f'{name} lists no storage files')
        # Multi-file bags exist but this project's recorder never splits, so the first file is
        # the whole bag. Refusing is better than silently showing a truncated timeline as if it
        # were complete.
        if len(files) > 1:
            raise BagLibraryError(
                f'{name} is split across {len(files)} files, which is not supported')
        return os.path.join(bag_path, files[0])

    def _topic_ids(self, bag_path: str) -> Dict[str, Tuple[int, str]]:
        conn = self._connect(self._db_path(bag_path))
        rows = conn.execute('SELECT id, name, type FROM topics')
        return {name: (tid, ttype) for tid, name, ttype in rows}

    def _t0_ns(self, bag_path: str) -> int:
        """Return the first message timestamp across all topics.

        This is the anchor every annotation time is relative to. Taken from the data rather than
        metadata.yaml's starting_time so a segment boundary always lines up with a real message.
        """
        conn = self._connect(self._db_path(bag_path))
        row = conn.execute('SELECT MIN(timestamp) FROM messages').fetchone()
        return int(row[0]) if row and row[0] is not None else 0

    def _topic_entry(self, bag_path: str, topic: str) -> Tuple[int, str]:
        entry = self._topic_ids(bag_path).get(topic)
        if entry is None:
            raise BagLibraryError(f"Topic '{topic}' is not in this bag")
        return entry

    def frame_timestamps(self, root_id: str, task: str, bag: str, topic: str) -> List[int]:
        """Return every message timestamp on `topic`, in order - the scrub bar's index."""
        path = self.bag_dir(root_id, task, bag)
        topic_id, _ = self._topic_entry(path, topic)
        conn = self._connect(self._db_path(path))
        rows = conn.execute(
            'SELECT timestamp FROM messages WHERE topic_id = ? ORDER BY timestamp', (topic_id,))
        return [int(r[0]) for r in rows]

    def frame_blob(self, root_id: str, task: str, bag: str, topic: str, index: int) -> bytes:
        """Return one frame's compressed image payload, ready to serve as image/jpeg.

        One indexed lookup rather than loading the topic: this is the call a scrub makes on
        every slider move.
        """
        path = self.bag_dir(root_id, task, bag)
        topic_id, topic_type = self._topic_entry(path, topic)
        if topic_type not in IMAGE_TYPES:
            raise BagLibraryError(f"Topic '{topic}' is {topic_type}, not a compressed image")
        if index < 0:
            raise BagLibraryError('Frame index must not be negative')
        conn = self._connect(self._db_path(path))
        row = conn.execute(
            'SELECT data FROM messages WHERE topic_id = ? ORDER BY timestamp LIMIT 1 OFFSET ?',
            (topic_id, int(index))).fetchone()
        if row is None:
            raise BagLibraryError(f'No frame {index} on {topic}')

        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import CompressedImage
        return bytes(deserialize_message(bytes(row[0]), CompressedImage).data)

    def stage_markers(self, root_id: str, task: str, bag: str) -> List[Dict]:
        """Return the stage clicks recorded while the bag was made, as {t_s, stage}.

        These seed the timeline so an operator who used StagePanel live does not re-enter them.
        """
        path = self.bag_dir(root_id, task, bag)
        if STAGE_TOPIC not in self._topic_ids(path):
            return []
        topic_id, _ = self._topic_entry(path, STAGE_TOPIC)
        t0_ns = self._t0_ns(path)
        conn = self._connect(self._db_path(path))
        rows = conn.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp',
            (topic_id,))

        from rclpy.serialization import deserialize_message
        from std_msgs.msg import String
        markers = []
        for stamp, blob in rows:
            try:
                stage = deserialize_message(bytes(blob), String).data
            except Exception:  # noqa: BLE001 - one bad marker must not lose the rest
                continue
            markers.append({'t_s': (int(stamp) - t0_ns) / 1e9, 'stage': stage})
        return markers

    # --- motion --------------------------------------------------------------------------

    def bag_motion(self, root_id: str, task: str, bag: str) -> Dict:
        """Return the bag's TCP track and gripper state, sampled for the trajectory view.

        The browser builds the observation/future-action window around the playhead from this,
        so scrubbing costs no request per frame. Either track may be unavailable - a bag
        recorded without /tf or the gripper topic still plays - and says why.
        """
        path = self.bag_dir(root_id, task, bag)
        _require_sqlite(self.bag_summary(root_id, task, bag))
        db_path = self._db_path(path)
        key = (db_path, os.path.getmtime(db_path))
        with self._motion_lock:
            cached = self._motion_cache.get(key)
            if cached is not None:
                self._motion_cache.move_to_end(key)
                return cached

        topics = self._topic_ids(path)
        t0_ns = self._t0_ns(path)
        conn = self._connect(db_path)
        result = {
            'tcp': _tcp_track(conn, topics, t0_ns),
            'gripper': _gripper_track(conn, topics, t0_ns),
            'config': dict(TRAJECTORY_CONFIG),
        }
        with self._motion_lock:
            self._motion_cache[key] = result
            while len(self._motion_cache) > MOTION_CACHE_SIZE:
                self._motion_cache.popitem(last=False)
        return result

    # --- annotations ---------------------------------------------------------------------

    def _task_annotation_dir(self, root_id: str, task: str) -> str:
        return os.path.join(self.annotation_dir, _slug(root_id), _slug(task or UNGROUPED_LABEL))

    def _annotation_path(self, root_id: str, task: str, bag: str) -> str:
        return os.path.join(self._task_annotation_dir(root_id, task), f'{_slug(bag)}.json')

    def _task_annotation_path(self, root_id: str, task: str) -> str:
        return os.path.join(self._task_annotation_dir(root_id, task), '_task.json')

    def load_annotation(self, root_id: str, task: str, bag: str) -> Optional[Dict]:
        """Return one bag's stored annotation, or None if it has never been annotated."""
        return _read_json(self._annotation_path(root_id, task, bag), {}) or None

    def load_task_annotation(self, root_id: str, task: str) -> Optional[Dict]:
        """Return an experiment's stored record (stages, info), or None if it has none."""
        return _read_json(self._task_annotation_path(root_id, task), {}) or None

    def stage_labels(self, root_id: str, task: str) -> Tuple[List[str], str]:
        """Return the experiment's stage names and where they came from.

        'experiment' - defined in this tab, and authoritative once they are.
        'recording_task' - not defined here yet, taken from the recording task of the same name
        in tasks.json, i.e. the stages the operator could click while recording these bags.
        'none' - neither exists; bags of this experiment cannot be given stages until some are.
        """
        record = self.load_task_annotation(root_id, task) or {}
        if isinstance(record.get('stage_labels'), list):
            return _clean_labels(record['stage_labels']), 'experiment'
        if task:
            tasks = _read_json(self.tasks_file, {})
            for name, entry in tasks.items():
                if not isinstance(entry, dict):
                    continue
                if name == task or task_dir_name(name) == task:
                    labels = entry.get('stage_labels') or entry.get('phase_labels') or []
                    if labels:
                        return _clean_labels(labels), 'recording_task'
        return [], 'none'

    def save_annotation(self, root_id: str, task: str, bag: str, *, description: str = '',
                        segments: Optional[List[Dict]] = None,
                        status: Optional[str] = None) -> Dict:
        """Validate and store one bag's annotation, returning what was written."""
        if status is not None and status not in STATUS_VALUES:
            raise BagLibraryError(f"status must be one of {', '.join(STATUS_VALUES)}")

        t0_ns = self._t0_ns(self.bag_dir(root_id, task, bag))
        clean = normalize_segments(segments or [], t0_ns)
        labels, _ = self.stage_labels(root_id, task)
        if clean and not labels:
            raise BagLibraryError(
                'This experiment has no stages defined yet - define them before labelling bags')
        unknown = sorted({s['stage'] for s in clean} - set(labels))
        if unknown:
            raise BagLibraryError(
                f"Not one of this experiment's stages: {', '.join(unknown)}")

        payload = {
            'schema': ANNOTATION_SCHEMA,
            'bag_name': bag,
            't0_ns': t0_ns,
            'segments': clean,
            'status': status or ('ok' if clean else 'needs_review'),
            'manually_edited': True,
            'description': description or '',
            'updated_at': datetime.now().isoformat(timespec='seconds'),
        }
        _atomic_write_json(self._annotation_path(root_id, task, bag), payload)
        return payload

    def save_task_annotation(self, root_id: str, task: str, *,
                             stage_labels: Optional[List[str]] = None,
                             info: Optional[Dict] = None) -> Dict:
        """Update an experiment's stage list and/or info, keeping whatever is not passed.

        The returned record carries `bags_with_unknown_stages`: bags already labelled with a
        stage this change removed. They are not rewritten - silently dropping an operator's
        segments is worse than asking them to look - but the GUI says which ones they are.
        """
        self.root(root_id)                      # validates the root exists before writing
        path = self._task_annotation_path(root_id, task)
        record = _read_json(path, {})

        if stage_labels is not None:
            if not isinstance(stage_labels, list):
                raise BagLibraryError('stage_labels must be a list')
            labels = _clean_labels(stage_labels)
            too_long = [label for label in labels if len(label) > MAX_LABEL_LENGTH]
            if too_long:
                raise BagLibraryError(
                    f'Stage names must be at most {MAX_LABEL_LENGTH} characters')
            record['stage_labels'] = labels

        if info is not None:
            if not isinstance(info, dict):
                raise BagLibraryError('info must be an object')
            unknown = sorted(set(info) - set(INFO_KEYS))
            if unknown:
                raise BagLibraryError(f"Unknown info field(s): {', '.join(unknown)}")
            merged = dict(record.get('info') or {})
            for key, value in info.items():
                text = '' if value is None else str(value)
                if len(text) > MAX_INFO_VALUE_LENGTH:
                    raise BagLibraryError(f"'{key}' is too long")
                merged[key] = text
            record['info'] = merged

        record.update({
            'schema': ANNOTATION_SCHEMA,
            'task': task,
            'updated_at': datetime.now().isoformat(timespec='seconds'),
        })
        _atomic_write_json(path, record)

        labels, _ = self.stage_labels(root_id, task)
        return dict(record, bags_with_unknown_stages=self._bags_using_other_stages(
            root_id, task, labels))

    def _bags_using_other_stages(self, root_id: str, task: str, labels: List[str]) -> List[str]:
        directory = self._task_annotation_dir(root_id, task)
        if not os.path.isdir(directory):
            return []
        allowed = set(labels)
        names = []
        for filename in sorted(os.listdir(directory)):
            if filename == '_task.json' or not filename.endswith('.json'):
                continue
            record = _read_json(os.path.join(directory, filename), {})
            if any(s.get('stage') not in allowed for s in record.get('segments') or []):
                names.append(record.get('bag_name') or filename[:-len('.json')])
        return names

    # --- experiment info -----------------------------------------------------------------

    def suggest_task_info(self, root_id: str, task: str) -> Dict[str, str]:
        """Derive the info fields that the recordings themselves can answer.

        Only facts: counts, sizes, durations, topic names and rates, a date. Fields that need a
        person - who, why, what objects, what prompt - are never guessed.
        """
        bags = self.list_bags(root_id, task)
        readable = [b for b in bags if not b.get('error')]
        suggestions: Dict[str, str] = {}

        match = re.match(r'^(\d{2})(\d{2})(\d{2})_', task or '')
        if match:
            suggestions['date'] = f'20{match.group(1)}-{match.group(2)}-{match.group(3)}'
        elif readable:
            first = min(b['start_ns'] for b in readable if b.get('start_ns')) if any(
                b.get('start_ns') for b in readable) else 0
            if first:
                suggestions['date'] = datetime.fromtimestamp(first / 1e9).date().isoformat()

        suggestions['episodes'] = str(len(readable))
        if readable:
            total = sum(b['duration_s'] for b in readable)
            suggestions['duration'] = (
                f'avg {total / len(readable):.1f} s / total {_human_duration(total)}')
        suggestions['size'] = _human_size(sum(b.get('size_bytes') or 0 for b in readable))

        cameras = self._camera_summary(root_id, task, readable)
        if cameras:
            suggestions['cameras'] = cameras
        others = self._topic_rate_summary(readable)
        if others:
            suggestions['other_topics'] = others

        broken = [b['name'] for b in bags if b.get('error')]
        if broken:
            suggestions['issues'] = f"unreadable: {', '.join(broken)}"
        return suggestions

    def _camera_summary(self, root_id: str, task: str, bags: List[Dict]) -> str:
        parts = []
        topics = sorted({t for b in bags for t in b['image_topics']})
        for topic in topics:
            rate = _mean_rate(bags, topic)
            resolution = ''
            owner = next((b for b in bags if topic in b['image_topics']), None)
            if owner is not None:
                resolution = self._frame_resolution(root_id, task, owner['name'], topic)
            details = ', '.join(x for x in (resolution, format_rate(rate, 'fps')) if x)
            parts.append(f'{topic} ({details})' if details else topic)
        return '; '.join(parts)

    def _frame_resolution(self, root_id: str, task: str, bag: str, topic: str) -> str:
        try:
            blob = self.frame_blob(root_id, task, bag, topic, 0)
            import cv2
            import numpy as np
            image = cv2.imdecode(np.frombuffer(blob, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
        except Exception:  # noqa: BLE001 - a missing resolution is not worth failing the form
            return ''
        if image is None:
            return ''
        return f'{image.shape[1]}x{image.shape[0]}'

    @staticmethod
    def _topic_rate_summary(bags: List[Dict]) -> str:
        names = sorted({
            t['name'] for b in bags for t in b['topics']
            if t['type'] not in IMAGE_TYPES and t['name'] not in INFO_IGNORED_TOPICS})
        parts = []
        for name in names:
            rate = format_rate(_mean_rate(bags, name), 'Hz')
            parts.append(f'{name} ({rate})' if rate else name)
        return ', '.join(parts)

    def render_task_info(self, root_id: str, task: str) -> str:
        """Render the experiment's info in the team's info.txt layout."""
        record = self.load_task_annotation(root_id, task) or {}
        return render_info_txt(record.get('info') or {})

    def write_task_info(self, root_id: str, task: str) -> str:
        """Write info.txt into the experiment's own folder, next to its bags."""
        root = self.root(root_id)
        if not task:
            raise BagLibraryError('Ungrouped bags have no experiment folder to write info.txt to')
        if not root.writable():
            raise BagLibraryError(f"Bag root '{root_id}' is read-only")
        folder = _safe_child(root.path, task)
        if not os.path.isdir(folder):
            raise BagLibraryError(f"No experiment folder '{task}'")
        path = os.path.join(folder, INFO_FILENAME)
        tmp = f'{path}.tmp'
        with open(tmp, 'w') as handle:
            handle.write(self.render_task_info(root_id, task))
        os.replace(tmp, path)
        return path

    # --- housekeeping --------------------------------------------------------------------

    def delete_bag(self, root_id: str, task: str, bag: str) -> Dict:
        """Move a bag out of its task folder into <root>/.trash/<task>/.

        A move, not an rmtree: the operator is deciding a run is not worth training on, which is
        a judgement they can get wrong, and the recording itself is unrepeatable. The annotation
        is deliberately left in place so a restored bag comes back with its notes.
        """
        root = self.root(root_id)
        if not root.writable():
            raise BagLibraryError(f"Bag root '{root_id}' is read-only")
        source = self.bag_dir(root_id, task, bag)
        if not _is_bag_dir(source):
            raise BagLibraryError(f"'{bag}' is not a bag directory")

        trash_parts = [TRASH_DIRNAME] + ([task] if task else [])
        trash_task = _safe_child(root.path, *trash_parts)
        os.makedirs(trash_task, exist_ok=True)
        destination = os.path.join(trash_task, bag)
        if os.path.exists(destination):
            # Deleting, restoring and deleting again is a normal thing to do; the second delete
            # must not overwrite the first one's copy.
            destination = f'{destination}__{datetime.now().strftime("%Y%m%d_%H%M%S")}'
        shutil.move(source, destination)
        return {'deleted': bag, 'trashed_to': destination}


# --- helpers -------------------------------------------------------------------------------

def task_dir_name(name: str) -> str:
    """Mirror recorder_node._sanitize_task_dir, which turns a task name into its bag folder.

    Duplicated rather than imported because recorder_node pulls in rclpy and rosbag2_py at
    import time. If that function changes, this one has to change with it, or a recording task's
    stages silently stop being offered for its bags.
    """
    safe = re.sub(r'[^A-Za-z0-9_+-]', '_', name).strip('._')
    return safe or 'task'


def normalize_segments(segments: List[Dict], t0_ns: int) -> List[Dict]:
    """Sort, validate and timestamp stage segments.

    Overlap is rejected rather than tolerated: an overlapping pair means one frame carries two
    stages, and every consumer downstream then has to invent a tie-break. The reference
    implementation this ports from skips this check, and its own notes flag that as worth fixing.
    """
    clean = []
    for raw in segments:
        stage = (raw.get('stage') or '').strip()
        if not stage:
            raise BagLibraryError('Every segment needs a stage name')
        try:
            start = float(raw.get('t_start_s'))
            end = float(raw.get('t_end_s'))
        except (TypeError, ValueError):
            raise BagLibraryError(f"Segment '{stage}' has a non-numeric time")
        if not end > start:
            raise BagLibraryError(f"Segment '{stage}' ends at or before it starts")
        if start < 0:
            raise BagLibraryError(f"Segment '{stage}' starts before the bag does")
        clean.append({
            'stage': stage,
            't_start_s': start,
            't_end_s': end,
            't_start_ns': t0_ns + round(start * 1e9),
            't_end_ns': t0_ns + round(end * 1e9),
            'source': raw.get('source') or 'manual',
        })

    clean.sort(key=lambda s: s['t_start_s'])
    for previous, current in zip(clean, clean[1:]):
        if current['t_start_s'] < previous['t_end_s']:
            raise BagLibraryError(
                f"Segments '{previous['stage']}' and '{current['stage']}' overlap")
    return clean


def render_info_txt(info: Dict) -> str:
    """Render info fields in dataset_info_template.txt's layout, '-' for anything empty.

    A multi-line value (notes, usually) continues on indented lines, so every field still starts
    at the left margin and the file stays greppable by `key:`.
    """
    lines = list(INFO_HEADER) + ['']
    group = INFO_FIELDS[0]['group']
    for field in INFO_FIELDS:
        if field['group'] != group:
            lines.append('')
            group = field['group']
        value_lines = [v.rstrip() for v in str(info.get(field['key']) or '').strip().splitlines()]
        value_lines = [v for v in value_lines if v.strip()] or ['-']
        label = f"{field['label']}:".ljust(INFO_LABEL_WIDTH)
        lines.append(f'{label}{value_lines[0]}')
        lines.extend(' ' * INFO_LABEL_WIDTH + extra for extra in value_lines[1:])
    return '\n'.join(lines) + '\n'


def gripper_closed_01(raw: bytes) -> Optional[float]:
    """Read gPO out of a serialized Robotiq2FGripperRobotInput: 0 fully open, 1 fully closed."""
    if len(raw) < GRIPPER_CDR_HEADER + GRIPPER_FIELD_COUNT:
        return None
    return min(1.0, max(0.0, raw[GRIPPER_CDR_HEADER + GRIPPER_PO_INDEX] / 255.0))


def _tcp_track(conn: sqlite3.Connection, topics: Dict[str, Tuple[int, str]], t0_ns: int) -> Dict:
    tf_ids = [tid for name, (tid, ttype) in topics.items()
              if ttype == TF_TYPE and name != '/tf_static']
    edge = f'{TCP_PARENT_FRAME} -> {TCP_CHILD_FRAME}'
    if not tf_ids:
        return {'available': False, 'reason': 'No /tf recorded in this bag'}

    times: List[float] = []
    positions: List[List[float]] = []
    quaternions: List[List[float]] = []
    needle = TCP_CHILD_FRAME.encode()
    sample_ns = int(MOTION_SAMPLE_S * 1e9)
    last_kept = None
    deserialize = None
    for tf_id in tf_ids:
        rows = conn.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp', (tf_id,))
        for stamp, blob in rows:
            stamp = int(stamp)
            # /tf interleaves the whole kinematic chain. A message that does not even contain the
            # child frame's name cannot hold the edge, and skipping it before deserializing is
            # most of the cost of this loop.
            if needle not in blob:
                continue
            if last_kept is not None and stamp - last_kept < sample_ns:
                continue
            if deserialize is None:
                from rclpy.serialization import deserialize_message
                from tf2_msgs.msg import TFMessage

                def deserialize(data, _fn=deserialize_message, _type=TFMessage):
                    return _fn(data, _type)
            for transform in deserialize(bytes(blob)).transforms:
                if (transform.header.frame_id.lstrip('/') != TCP_PARENT_FRAME
                        or transform.child_frame_id.lstrip('/') != TCP_CHILD_FRAME):
                    continue
                t = transform.transform
                quat = _normalize_quat((t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
                tcp = tcp_from_flange((t.translation.x, t.translation.y, t.translation.z), quat)
                times.append(round((stamp - t0_ns) / 1e9, 4))
                positions.append([round(v, 6) for v in tcp])
                quaternions.append([round(v, 6) for v in quat])
                last_kept = stamp
                break

    if not times:
        return {'available': False, 'reason': f'No {edge} transforms in /tf'}
    return {
        'available': True,
        'frames': edge,
        'tcp_offset_m': list(TCP_OFFSET_M),
        'times_s': times,
        'position_m': positions,
        'quat_xyzw': quaternions,
    }


def _gripper_track(conn: sqlite3.Connection, topics: Dict[str, Tuple[int, str]],
                   t0_ns: int) -> Dict:
    entry = next(((name, tid) for name, (tid, ttype) in topics.items()
                  if ttype == GRIPPER_TYPE), None)
    if entry is None:
        return {'available': False, 'reason': 'No Robotiq gripper status recorded in this bag'}
    name, topic_id = entry
    times: List[float] = []
    values: List[float] = []
    sample_ns = int(MOTION_SAMPLE_S * 1e9)
    last_stamp = None
    rows = conn.execute(
        'SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp', (topic_id,))
    for stamp, blob in rows:
        value = gripper_closed_01(bytes(blob))
        if value is None:
            continue
        stamp = int(stamp)
        # Every change is kept - a close is the moment that matters - and otherwise one sample
        # per MOTION_SAMPLE_S, so a steady gripper does not ship thousands of identical values.
        changed = not values or abs(value - values[-1]) > 1e-9
        if not changed and last_stamp is not None and stamp - last_stamp < sample_ns:
            continue
        times.append(round((stamp - t0_ns) / 1e9, 4))
        values.append(round(value, 4))
        last_stamp = stamp
    if not times:
        return {'available': False, 'reason': f'{name} has no readable messages'}
    return {'available': True, 'topic': name, 'times_s': times, 'closed_01': values}


def tcp_from_flange(position, quat_xyzw) -> Tuple[float, float, float]:
    """Apply TCP_OFFSET_M, given in the flange frame, to a flange pose; return the TCP position.

    The one place the offset is applied - shared by the bag reader and the live demo view, so the
    two can never disagree about where the TCP is.
    """
    offset = _rotate(_normalize_quat(tuple(quat_xyzw)), TCP_OFFSET_M)
    return tuple(float(p) + o for p, o in zip(position, offset))


def _normalize_quat(q: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    norm = math.sqrt(sum(v * v for v in q)) or 1.0
    return tuple(v / norm for v in q)


def _rotate(q: Tuple[float, float, float, float], v: Tuple[float, float, float]):
    """Rotate vector v by unit quaternion q (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def _clean_labels(labels) -> List[str]:
    seen = set()
    clean = []
    for label in labels or []:
        text = str(label).strip()
        if text and text not in seen:
            seen.add(text)
            clean.append(text)
    return clean


def format_rate(rate: float, unit: str) -> str:
    """Format a message rate for info.txt, '' when there is none.

    Slow streams keep two significant digits instead of being rounded to a whole number: the
    CirLog camera delivers a frame every few seconds, and "0 fps" in a dataset description reads
    as "this camera recorded nothing".
    """
    if not rate or rate <= 0:
        return ''
    if rate < 10:
        return f'{rate:.2g} {unit}'
    return f'{rate:.0f} {unit}'


def _mean_rate(bags: List[Dict], topic: str) -> float:
    messages = 0
    seconds = 0.0
    for bag in bags:
        for entry in bag['topics']:
            if entry['name'] == topic:
                messages += entry['message_count']
                seconds += bag['duration_s']
    return messages / seconds if seconds > 0 else 0.0


def _human_duration(seconds: float) -> str:
    if seconds < 120:
        return f'{seconds:.0f} s'
    minutes, rest = divmod(int(round(seconds)), 60)
    if minutes < 120:
        return f'{minutes} min {rest:02d} s'
    hours, minutes = divmod(minutes, 60)
    return f'{hours} h {minutes:02d} min'


def _human_size(size: int) -> str:
    value = float(size)
    for unit in ('B', 'KB', 'MB', 'GB'):
        if value < 1024 or unit == 'GB':
            return f'{value:.0f} {unit}' if unit in ('B', 'KB') else f'{value:.1f} {unit}'
        value /= 1024
    return f'{value:.1f} TB'


def _annotation_summary(annotation: Optional[Dict]) -> Dict:
    """Reduce an annotation to the few fields the bag list shows."""
    if not annotation:
        return {'annotated': False, 'has_description': False, 'segment_count': 0,
                'status': None}
    return {
        'annotated': True,
        'has_description': bool(annotation.get('description')),
        'segment_count': len(annotation.get('segments') or []),
        'status': annotation.get('status'),
    }


def _safe_child(base: str, *parts: str) -> str:
    """Join untrusted names onto base and refuse anything that leaves it.

    Task and bag names come straight from the browser. _sanitize_task_dir in recorder_node.py
    guards the write path only; nothing guards this read path but this function.
    """
    base_abs = os.path.abspath(base)
    for part in parts:
        if not part or part in ('.', '..') or os.path.isabs(part) or os.sep in part:
            raise BagLibraryError(f"Invalid path component '{part}'")
    candidate = os.path.abspath(os.path.join(base_abs, *parts))
    if candidate != base_abs and not candidate.startswith(base_abs + os.sep):
        raise BagLibraryError('Path escapes its bag root')
    return candidate


def _slug(name: str) -> str:
    """Make a filesystem-safe key for the annotation store.

    Not reversible, and not meant to be - a display name always comes from the bag directory
    itself, never from this.
    """
    safe = ''.join(c if (c.isalnum() or c in '_-.+') else '_' for c in (name or ''))
    return safe.strip('._') or 'unnamed'


def _is_bag_dir(path: str) -> bool:
    return os.path.isfile(os.path.join(path, METADATA_NAME))


def _bag_dirs_in(path: str) -> List[str]:
    if not os.path.isdir(path):
        return []
    return sorted(
        name for name in os.listdir(path)
        if not name.startswith('.') and _is_bag_dir(os.path.join(path, name)))


def _read_metadata(bag_path: str) -> Dict:
    meta_path = os.path.join(bag_path, METADATA_NAME)
    try:
        with open(meta_path, 'r') as handle:
            value = yaml.safe_load(handle)
    except FileNotFoundError:
        raise BagLibraryError(f"No {METADATA_NAME} in '{os.path.basename(bag_path)}'")
    except (yaml.YAMLError, OSError) as exc:
        raise BagLibraryError(f'Unreadable {METADATA_NAME}: {exc}')
    return value if isinstance(value, dict) else {}


def _topics_from_metadata(info: Dict) -> List[Dict]:
    topics = []
    for entry in info.get('topics_with_message_count') or []:
        meta = entry.get('topic_metadata') or {}
        topics.append({
            'name': meta.get('name') or '',
            'type': meta.get('type') or '',
            'message_count': int(entry.get('message_count') or 0),
        })
    return sorted(topics, key=lambda t: t['name'])


def _require_sqlite(summary: Dict) -> None:
    storage = summary.get('storage_identifier') or ''
    if storage and storage != 'sqlite3':
        raise BagLibraryError(
            f"'{summary.get('name')}' uses {storage} storage; "
            f'only sqlite3 bags can be played here')


def _dir_size(path: str) -> int:
    total = 0
    for entry in os.scandir(path):
        if entry.is_file():
            total += entry.stat().st_size
    return total
