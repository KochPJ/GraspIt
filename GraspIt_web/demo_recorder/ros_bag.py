"""ROS 2 bags without ROS: writing and reading the rosbag2 folders `ros2 bag record` makes in Humble
(storage sqlite3, metadata version 5) - as the recorder service writes them for Demo-Aufnahme (Real).

    bag_<stamp>/
        metadata.yaml           topics, types and how many messages
        bag_<stamp>_0.db3       SQLite: topics(id, name, type, ...), messages(topic_id, timestamp, data)

A message is its CDR serialization (little endian). Only the message types these bags have are known
(MESSAGES, their fields as their .msg files have them); messages are dicts, byte arrays bytes.
Checked on 2026-12-16 against the real cell's bags: decoded and encoded again, every message has the
same bytes.

Standard library only: Isaac Sim's Python has no ROS.
"""

from __future__ import annotations

import os
import sqlite3
import struct
from typing import Dict, Iterator, List, Optional, Tuple
from urllib.parse import quote

METADATA = "metadata.yaml"
_STORAGE = "sqlite3"
_SERIALIZATION = "cdr"
_DISTRO = "humble"

_HEADER = ("header", "std_msgs/msg/Header")
MESSAGES: Dict[str, Tuple[Tuple[str, str], ...]] = {
    "builtin_interfaces/msg/Time": (("sec", "int32"), ("nanosec", "uint32")),
    "std_msgs/msg/Header": (("stamp", "builtin_interfaces/msg/Time"), ("frame_id", "string")),
    "std_msgs/msg/String": (("data", "string"),),
    "std_msgs/msg/Float32": (("data", "float32"),),
    "geometry_msgs/msg/Vector3": (("x", "float64"), ("y", "float64"), ("z", "float64")),
    "geometry_msgs/msg/Point": (("x", "float64"), ("y", "float64"), ("z", "float64")),
    "geometry_msgs/msg/Quaternion": (("x", "float64"), ("y", "float64"), ("z", "float64"), ("w", "float64")),
    "geometry_msgs/msg/Pose": (("position", "geometry_msgs/msg/Point"),
                               ("orientation", "geometry_msgs/msg/Quaternion")),
    "geometry_msgs/msg/PoseStamped": (_HEADER, ("pose", "geometry_msgs/msg/Pose")),
    "geometry_msgs/msg/Transform": (("translation", "geometry_msgs/msg/Vector3"),
                                    ("rotation", "geometry_msgs/msg/Quaternion")),
    "geometry_msgs/msg/TransformStamped": (_HEADER, ("child_frame_id", "string"),
                                           ("transform", "geometry_msgs/msg/Transform")),
    "tf2_msgs/msg/TFMessage": (("transforms", "geometry_msgs/msg/TransformStamped[]"),),
    "sensor_msgs/msg/JointState": (_HEADER, ("name", "string[]"), ("position", "float64[]"),
                                   ("velocity", "float64[]"), ("effort", "float64[]")),
    "sensor_msgs/msg/CompressedImage": (_HEADER, ("format", "string"), ("data", "uint8[]")),
    "sensor_msgs/msg/RegionOfInterest": (("x_offset", "uint32"), ("y_offset", "uint32"), ("height", "uint32"),
                                         ("width", "uint32"), ("do_rectify", "bool")),
    "sensor_msgs/msg/CameraInfo": (
        _HEADER, ("height", "uint32"), ("width", "uint32"), ("distortion_model", "string"),
        ("d", "float64[]"), ("k", "float64[9]"), ("r", "float64[9]"), ("p", "float64[12]"),
        ("binning_x", "uint32"), ("binning_y", "uint32"), ("roi", "sensor_msgs/msg/RegionOfInterest")),
    "robotiq_hand_e_gripper_interfaces/msg/Robotiq2FGripperRobotInput": tuple(
        (name, "uint8") for name in ("g_act", "g_gto", "g_sta", "g_obj", "g_flt", "g_pr", "g_po", "g_cu")),
}
_PRIMITIVES = {"bool": "?", "uint8": "B", "int32": "i", "uint32": "I", "float32": "f", "float64": "d"}
# The encapsulation header of little endian CDR; alignment counts from behind it
_CDR_LE = b"\x00\x01\x00\x00"


# ---- CDR ----------------------------------------------------------------------------------------

def _split(kind: str) -> Tuple[str, Optional[str]]:
    """A field's type and its array part: None (a single value), "" (a sequence) or its length."""
    if kind.endswith("]"):
        base, _, length = kind[:-1].partition("[")
        return base, length
    return kind, None


class _Encoder:
    def __init__(self):
        self.out = bytearray()

    def _pack(self, code: str, *values) -> None:
        size = struct.calcsize(code)
        self.out += b"\x00" * (-len(self.out) % size)
        self.out += struct.pack(f"<{len(values)}{code}", *values)

    def value(self, kind: str, value) -> None:
        base, length = _split(kind)
        if length is None:
            self._single(base, value)
            return
        if length == "":
            self._pack("I", len(value))
        elif len(value) != int(length):
            raise ValueError(f"{kind}: {len(value)} values")
        if base == "uint8":
            self.out += bytes(value)
        elif base in _PRIMITIVES:
            if len(value):
                self._pack(_PRIMITIVES[base], *value)
        else:
            for item in value:
                self._single(base, item)

    def _single(self, base: str, value) -> None:
        if base in _PRIMITIVES:
            self._pack(_PRIMITIVES[base], value)
        elif base == "string":
            data = value.encode("utf-8") + b"\x00"
            self._pack("I", len(data))
            self.out += data
        else:
            for name, kind in MESSAGES[base]:
                self.value(kind, value[name])


class _Decoder:
    def __init__(self, data: bytes):
        if data[:2] != _CDR_LE[:2]:
            raise ValueError("not little endian CDR")
        self.data = memoryview(data)[4:]
        self.at = 0

    def _unpack(self, code: str, count: int) -> tuple:
        size = struct.calcsize(code)
        self.at += -self.at % size
        values = struct.unpack_from(f"<{count}{code}", self.data, self.at)
        self.at += size * count
        return values

    def value(self, kind: str):
        base, length = _split(kind)
        if length is None:
            return self._single(base)
        count = self._unpack("I", 1)[0] if length == "" else int(length)
        if base == "uint8":
            data = bytes(self.data[self.at:self.at + count])
            self.at += count
            return data
        if base in _PRIMITIVES:
            return list(self._unpack(_PRIMITIVES[base], count)) if count else []
        return [self._single(base) for _ in range(count)]

    def _single(self, base: str):
        if base in _PRIMITIVES:
            return self._unpack(_PRIMITIVES[base], 1)[0]
        if base == "string":
            count = self._unpack("I", 1)[0]
            text = bytes(self.data[self.at:self.at + count - 1]).decode("utf-8")
            self.at += count
            return text
        return {name: self.value(kind) for name, kind in MESSAGES[base]}


def encode(kind: str, message: dict) -> bytes:
    """A message (a dict with its fields) serialized."""
    encoder = _Encoder()
    encoder.value(kind, message)
    # Cyclone DDS fills up to a multiple of 4 bytes
    return _CDR_LE + bytes(encoder.out) + b"\x00" * (-len(encoder.out) % 4)


def decode(kind: str, data: bytes) -> dict:
    """A serialized message as a dict with its fields."""
    return _Decoder(data).value(kind)


# ---- the folder ---------------------------------------------------------------------------------

# As rosbag2's sqlite3 storage creates them (schema version 3)
_TABLES = (
    "CREATE TABLE schema(schema_version INTEGER PRIMARY KEY,ros_distro TEXT NOT NULL)",
    "CREATE TABLE metadata(id INTEGER PRIMARY KEY,metadata_version INTEGER NOT NULL,metadata TEXT NOT NULL)",
    "CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT NOT NULL,type TEXT NOT NULL,"
    "serialization_format TEXT NOT NULL,offered_qos_profiles TEXT NOT NULL)",
    "CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER NOT NULL,timestamp INTEGER NOT NULL, "
    "data BLOB NOT NULL)",
    "CREATE INDEX timestamp_idx ON messages (timestamp ASC)",
)


def is_bag(directory: str) -> bool:
    """Whether a folder is a bag closed as it should be: rosbag2 writes metadata.yaml last."""
    return os.path.isfile(os.path.join(directory, METADATA))


class Writer:
    """A new bag in `directory` (made here, must not exist), its files named after `name`."""

    def __init__(self, directory: str, name: str):
        os.mkdir(directory)
        self.directory = directory
        self.file = f"{name}_0.db3"
        self.db = sqlite3.connect(os.path.join(directory, self.file), isolation_level=None)
        # Nobody reads the bag before it is closed and a broken one is thrown away: no journal
        self.db.execute("PRAGMA journal_mode=OFF")
        self.db.execute("PRAGMA synchronous=OFF")
        for statement in _TABLES:
            self.db.execute(statement)
        self.db.execute("INSERT INTO schema VALUES (3, ?)", (_DISTRO,))
        self.db.execute("BEGIN")
        # name -> [id, type, messages]
        self.topics: Dict[str, list] = {}
        self.first: Optional[int] = None
        self.last: Optional[int] = None

    def topic(self, name: str, kind: str) -> None:
        """A topic of the bag - there without messages too, as rosbag2 has the ones it listened to."""
        if kind not in MESSAGES:
            raise ValueError(f"{kind}: unknown message type")
        if name in self.topics:
            raise ValueError(f"{name} twice")
        self.topics[name] = [len(self.topics) + 1, kind, 0]
        self.db.execute("INSERT INTO topics VALUES (?, ?, ?, ?, '')",
                        (self.topics[name][0], name, kind, _SERIALIZATION))

    def write(self, name: str, stamp: int, message: dict) -> None:
        """A message at `stamp` [ns since the epoch]."""
        entry = self.topics[name]
        self.db.execute("INSERT INTO messages(topic_id, timestamp, data) VALUES (?, ?, ?)",
                        (entry[0], stamp, encode(entry[1], message)))
        entry[2] += 1
        self.first = stamp if self.first is None else min(self.first, stamp)
        self.last = stamp if self.last is None else max(self.last, stamp)

    def close(self) -> None:
        """The database finished and metadata.yaml beside it."""
        self.db.execute("COMMIT")
        self.db.close()
        with open(os.path.join(self.directory, METADATA), "w") as f:
            f.write(self._metadata())

    def abandon(self) -> None:
        """The database closed as it is, for a bag about to be deleted."""
        self.db.close()

    def _metadata(self) -> str:
        first = self.first or 0
        duration = (self.last or 0) - first
        total = sum(count for _id, _kind, count in self.topics.values())
        lines = [
            "rosbag2_bagfile_information:",
            "  version: 5",
            f"  storage_identifier: {_STORAGE}",
            "  duration:",
            f"    nanoseconds: {duration}",
            "  starting_time:",
            f"    nanoseconds_since_epoch: {first}",
            f"  message_count: {total}",
            "  topics_with_message_count:",
        ]
        for name, (_id, kind, count) in self.topics.items():
            lines += [
                "    - topic_metadata:",
                f"        name: {name}",
                f"        type: {kind}",
                f"        serialization_format: {_SERIALIZATION}",
                '        offered_qos_profiles: ""',
                f"      message_count: {count}",
            ]
        lines += [
            '  compression_format: ""',
            '  compression_mode: ""',
            "  relative_file_paths:",
            f"    - {self.file}",
            "  files:",
            f"    - path: {self.file}",
            "      starting_time:",
            f"        nanoseconds_since_epoch: {first}",
            "      duration:",
            f"        nanoseconds: {duration}",
            f"      message_count: {total}",
        ]
        # rosbag2 ends it without a line break
        return "\n".join(lines)


def database(directory: str) -> str:
    """A bag's database file. FileNotFoundError without one (or with several: a split bag)."""
    files = sorted(name for name in os.listdir(directory) if name.endswith(".db3"))
    if len(files) != 1:
        raise FileNotFoundError(f"{directory}: {len(files)} .db3-Dateien statt einer")
    return os.path.join(directory, files[0])


class Reader:
    """A bag, read only (a context manager)."""

    def __init__(self, directory: str):
        self.db = sqlite3.connect(f"file:{quote(database(directory))}?mode=ro&immutable=1", uri=True)
        # name -> (id, type)
        self.topics: Dict[str, Tuple[int, str]] = {
            name: (number, kind) for number, name, kind in self.db.execute("SELECT id, name, type FROM topics")}

    def __enter__(self) -> "Reader":
        return self

    def __exit__(self, *_exc) -> None:
        self.db.close()

    def stamps(self, name: str) -> List[int]:
        """When the topic's messages came [ns], in order."""
        rows = self.db.execute("SELECT timestamp FROM messages WHERE topic_id = ? ORDER BY timestamp, id",
                               (self.topics[name][0],))
        return [stamp for stamp, in rows]

    def messages(self, name: str) -> Iterator[Tuple[int, dict]]:
        """(stamp, message) of the topic, in order."""
        number, kind = self.topics[name]
        rows = self.db.execute("SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp, id",
                               (number,))
        for stamp, data in rows:
            yield stamp, decode(kind, data)

    def sent(self, name: str, containing: bytes = b"") -> List[Tuple[int, int]]:
        """(stamp, row) of the topic's messages, in order - the stamp [ns] in the message's header
        (a TFMessage's: its first transform's), which is when an image was taken or a pose was true,
        not when the message came. `containing`: only messages with these bytes in them. row() reads
        one."""
        number, kind = self.topics[name]
        first, field = MESSAGES[kind][0]
        if (first, field) != _HEADER and kind != "tf2_msgs/msg/TFMessage":
            raise ValueError(f"{name}: {kind} has no header")
        # Behind the encapsulation header; a TFMessage's transforms have their number first
        at = 5 if (first, field) == _HEADER else 9
        rows = self.db.execute(
            f"SELECT substr(data, {at}, 8), id FROM messages WHERE topic_id = ? AND length(data) >= {at + 7} "
            "AND (? = x'' OR instr(data, ?) > 0)", (number, containing, containing))
        out = []
        for stamp, row in rows:
            sec, nanosec = struct.unpack("<iI", stamp)
            out.append((sec * 10**9 + nanosec, row))
        return sorted(out)

    def row(self, name: str, row: int) -> dict:
        """The topic's message in that row (sent)."""
        data, = self.db.execute("SELECT data FROM messages WHERE id = ?", (row,)).fetchone()
        return decode(self.topics[name][1], data)

    def at(self, name: str, stamp: int) -> List[dict]:
        """The topic's messages at `stamp`, as they were written."""
        number, kind = self.topics[name]
        rows = self.db.execute("SELECT data FROM messages WHERE timestamp = ? AND topic_id = ? ORDER BY id",
                               (stamp, number))
        return [decode(kind, data) for data, in rows]
