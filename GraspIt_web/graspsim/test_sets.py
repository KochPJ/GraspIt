"""Test sets ("Testsätze"): the tests graspsim puts a grasp through after closing, in their order -
one JSON file each in test_sets/, made on graspsim's page, or the built-in standard set.

    {"name": "kurz", "tests": [
        {"name": "lift", "type": "lift", "height": 0.2, "shift_direction": "+x",
         "shift_distance": 0.2, "frame": "world", "speed": 1.0},
        {"name": "linear", "type": "linear", "direction": "+y", "frame": "world",
         "amplitude": 0.2, "cycles": 1, "speed": 1.0},
        {"name": "pendulum", "type": "pendulum", "amplitude": 180.0, "speed": 90.0, "periods": 1,
         "robots": {"franka": {"joint": "panda_joint6", "center": 125.0026},
                    "ur5e": {"joint": "wrist_1_joint", "center": null}}},
        {"name": "hold", "type": "hold", "duration": 2.0},
        {"name": "rotate", "type": "rotate", "axis": "z", "angle": 30.0, "frequency": 0.5, "cycles": 1},
        {"name": "shake", "type": "shake", "direction": "+y", "frame": "world", "amplitude": 0.02,
         "frequency": 2.0, "cycles": 3}]}

The tests (grasp_tests.py runs them):

- lift: always the first, and only once - the TCP straight up by `height` [m], then by
  `shift_distance` along `shift_direction` (0: not at all); with the table and the other objects
  still there. After it they are taken away.
- linear: along `direction` to +amplitude [m], then `cycles` times to -amplitude and back.
- pendulum: one joint (per robot: `robots`) swings between two turning points `amplitude` [deg]
  apart, around `center` [deg] (null: where the joint is), at `speed` [deg/s], `periods` times there
  and back - moved into the joint's own range where it would leave it.
- hold: still for `duration` [s].
- rotate: the gripper turned about an axis of the TCP (z: the approach axis, y: along the fingers,
  x: across both) to +-angle [deg] and back, a sine at `frequency` [Hz], `cycles` times.
- shake: along `direction` a sine of +-amplitude [m] at `frequency` [Hz], `cycles` times.

Lift and linear move as Lula's time-optimal trajectories, slowed down by `speed` (1: as fast as
Lula's limits allow, as before there were test sets); rotate and shake follow their sine exactly.
Both sines fade in and out over half a period, so they start and end at rest.

Directions: "+x" ... "-z", in `frame` "world" (the table's: the scene.yaml's axes) or "robot":
+x horizontally away from the robot's base towards the grasp, +y to the left of that, +z up.

A grasp's stage is how many tests it passed (grasp_results.py); each test has a `name` of its own
(lift, linear, linear_2, ...) that the demo recorder's --min_stage names. The standard set is the
tests graspsim always had: its results stay dataset.json; any other set's are
dataset.<name>.json, with the set they were made with beside them (results_file, done).

graspsim's and demo_recorder's. Standard library only: their APIs read it without Isaac Sim.
"""

from __future__ import annotations

import copy
import json
import math
import os
import re
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# test_sets/ next to graspsim/ (the containers: /test_sets), or GRASPIT_TEST_SETS_DIR.
TEST_SETS_DIR = Path(
    os.environ.get("GRASPIT_TEST_SETS_DIR", Path(__file__).resolve().parents[1] / "test_sets")
)
STANDARD = "standard"
# Lower case, digits and dashes: the name goes into the results' file names, where "_max<N>" and
# "_<robot>" follow it (grasp_results.file_name).
NAME_RE = re.compile(r"^[a-z0-9][a-z0-9-]{0,47}$")
TEST_NAME_RE = re.compile(r"^[a-z][a-z0-9_]{0,31}$")

TYPES = ("lift", "linear", "pendulum", "hold", "rotate", "shake")
FRAMES = ("world", "robot")
DIRECTIONS = ("+x", "-x", "+y", "-y", "+z", "-z")
TCP_AXES = ("x", "y", "z")

# The arm joints of each robot (robot.py's articulations), for the pendulum.
ROBOT_JOINTS: Dict[str, Tuple[str, ...]] = {
    "franka": tuple(f"panda_joint{i}" for i in range(1, 8)),
    "ur5e": ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint",
             "wrist_2_joint", "wrist_3_joint"),
}

# Each type's parameters: (kind, default, lowest, highest). kind: float, int, direction, frame,
# axis. The pendulum's joints per robot are checked apart (_pendulum_robots).
PARAMETERS: Dict[str, Dict[str, tuple]] = {
    "lift": {
        "height": ("float", 0.2, 0.01, 0.5),
        "shift_direction": ("direction", "+x", None, None),
        "shift_distance": ("float", 0.2, 0.0, 0.5),
        "frame": ("frame", "world", None, None),
        "speed": ("float", 1.0, 0.05, 1.0),
    },
    "linear": {
        "direction": ("direction", "+y", None, None),
        "frame": ("frame", "world", None, None),
        "amplitude": ("float", 0.2, 0.01, 0.5),
        "cycles": ("int", 1, 1, 20),
        "speed": ("float", 1.0, 0.05, 1.0),
    },
    "pendulum": {
        "amplitude": ("float", 180.0, 1.0, 360.0),
        "speed": ("float", 90.0, 5.0, 360.0),
        "periods": ("int", 1, 1, 10),
    },
    "hold": {
        "duration": ("float", 2.0, 0.1, 30.0),
    },
    "rotate": {
        "axis": ("axis", "z", None, None),
        "angle": ("float", 30.0, 1.0, 180.0),
        "frequency": ("float", 0.5, 0.1, 5.0),
        "cycles": ("int", 1, 1, 20),
    },
    "shake": {
        "direction": ("direction", "+y", None, None),
        "frame": ("frame", "world", None, None),
        "amplitude": ("float", 0.02, 0.001, 0.1),
        "frequency": ("float", 2.0, 0.1, 10.0),
        "cycles": ("int", 3, 1, 50),
    },
}

# The pendulum as graspsim always swung it: the Franka's joint 6 between fixed turning points
# (3.7525 - pi .. 3.7525 rad), the UR5e's wrist_1 by pi around where it is.
PENDULUM_ROBOTS = {
    "franka": {"joint": "panda_joint6", "center": round(math.degrees(3.7525 - math.pi / 2), 4)},
    "ur5e": {"joint": "wrist_1_joint", "center": None},
}

STANDARD_TESTS = [
    {"name": "lift", "type": "lift", "height": 0.2, "shift_direction": "+x", "shift_distance": 0.2,
     "frame": "world", "speed": 1.0},
    {"name": "linear", "type": "linear", "direction": "+y", "frame": "world", "amplitude": 0.2,
     "cycles": 1, "speed": 1.0},
    {"name": "pendulum", "type": "pendulum", "amplitude": 180.0, "speed": 90.0, "periods": 1,
     "robots": copy.deepcopy(PENDULUM_ROBOTS)},
]


def _number(value, kind: str, low, high, what: str):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{what} muss eine Zahl sein, nicht {value!r}")
    if kind == "int":
        if value != int(value):
            raise ValueError(f"{what} muss eine ganze Zahl sein, nicht {value!r}")
        value = int(value)
    else:
        value = float(value)
    if not low <= value <= high:
        raise ValueError(f"{what}: {value:g} liegt nicht zwischen {low:g} und {high:g}")
    return value


def _choice(value, choices, what: str):
    if value not in choices:
        raise ValueError(f"{what} {value!r}: eines von {', '.join(choices)}")
    return value


def _pendulum_robots(value, what: str) -> dict:
    """{robot: {"joint", "center"}} - every robot, the standard's for those left out."""
    if value is None:
        value = {}
    if not isinstance(value, dict):
        raise ValueError(f"{what}: robots muss ein Objekt sein")
    robots = {}
    for robot, joints in ROBOT_JOINTS.items():
        entry = value.get(robot, PENDULUM_ROBOTS[robot])
        if not isinstance(entry, dict):
            raise ValueError(f"{what}: robots.{robot} muss ein Objekt sein")
        joint = _choice(entry.get("joint", PENDULUM_ROBOTS[robot]["joint"]), joints, f"{what}: Gelenk für {robot}")
        center = entry.get("center")
        if center is not None:
            center = _number(center, "float", -720.0, 720.0, f"{what}: Mitte für {robot}")
        robots[robot] = {"joint": joint, "center": center}
    unknown = set(value) - set(ROBOT_JOINTS)
    if unknown:
        raise ValueError(f"{what}: unbekannte Roboter {', '.join(sorted(unknown))}")
    return robots


def check_test(data, index: int) -> dict:
    """One test, its parameters checked and the missing ones filled in."""
    what = f"Test {index + 1}"
    if not isinstance(data, dict):
        raise ValueError(f"{what} ist kein Objekt")
    kind = _choice(data.get("type"), TYPES, f"{what}: Art")
    name = data.get("name")
    if not isinstance(name, str) or not TEST_NAME_RE.match(name):
        raise ValueError(f"{what}: Name {name!r} - Kleinbuchstaben, Ziffern, _ (mit einem Buchstaben vorn)")
    test = {"name": name, "type": kind}
    for key, (param, default, low, high) in PARAMETERS[kind].items():
        value = data.get(key, default)
        label = f"{what} ({name}): {key}"
        if param in ("float", "int"):
            test[key] = _number(value, param, low, high, label)
        else:
            test[key] = _choice(value, {"direction": DIRECTIONS, "frame": FRAMES, "axis": TCP_AXES}[param], label)
    if kind == "pendulum":
        test["robots"] = _pendulum_robots(data.get("robots"), f"{what} ({name})")
    unknown = set(data) - set(test) - {"robots"}
    if unknown:
        raise ValueError(f"{what} ({name}): unbekannte Angaben {', '.join(sorted(unknown))}")
    return test


class TestSet:
    """A name and its tests, checked: lift first and only there, the names unique."""

    def __init__(self, name: str, tests: List[dict]) -> None:
        self.name = name
        self.tests = tests

    @staticmethod
    def from_dict(data, name: Optional[str] = None) -> "TestSet":
        if not isinstance(data, dict):
            raise ValueError("Ein Testsatz ist ein JSON-Objekt")
        name = data.get("name") or name
        if not isinstance(name, str) or not NAME_RE.match(name):
            raise ValueError(
                f"Name {name!r}: Kleinbuchstaben, Ziffern und - (höchstens 48, nicht mit - am Anfang)")
        raw = data.get("tests")
        if not isinstance(raw, list) or not raw:
            raise ValueError("tests: eine Liste mit mindestens dem Heben")
        tests = [check_test(test, i) for i, test in enumerate(raw)]
        if tests[0]["type"] != "lift" or tests[0]["name"] != "lift":
            raise ValueError("Der erste Test ist das Heben (type lift, name lift)")
        if any(test["type"] == "lift" for test in tests[1:]):
            raise ValueError("Es gibt nur ein Heben, als ersten Test")
        names = [test["name"] for test in tests]
        duplicates = sorted({n for n in names if names.count(n) > 1})
        if duplicates:
            raise ValueError(f"Testnamen doppelt: {', '.join(duplicates)}")
        unknown = set(data) - {"name", "tests"}
        if unknown:
            raise ValueError(f"Unbekannte Angaben: {', '.join(sorted(unknown))}")
        return TestSet(name, tests)

    def to_dict(self) -> dict:
        return {"name": self.name, "tests": copy.deepcopy(self.tests)}

    @property
    def names(self) -> List[str]:
        return [test["name"] for test in self.tests]

    @property
    def is_standard(self) -> bool:
        return self.name == STANDARD

    def stage_number(self, name: str) -> int:
        """'lift' -> 1, the second test's name -> 2, ...; ValueError for a name it has not."""
        if name not in self.names:
            raise ValueError(f"Der Testsatz {self.name} hat keinen Test {name!r} ({', '.join(self.names)})")
        return self.names.index(name) + 1

    def __eq__(self, other) -> bool:
        return isinstance(other, TestSet) and self.to_dict() == other.to_dict()


def standard() -> TestSet:
    return TestSet(STANDARD, copy.deepcopy(STANDARD_TESTS))


def path_of(test_set: str) -> Path:
    """A test set's file: a name in TEST_SETS_DIR, or a path (with / or ending in .json)."""
    if "/" in test_set or test_set.endswith(".json"):
        return Path(test_set)
    if not NAME_RE.match(test_set):
        raise ValueError(f"Kein Testsatz: {test_set!r}")
    return TEST_SETS_DIR / f"{test_set}.json"


def load(test_set: str) -> TestSet:
    """A test set by name or path; "standard" (or nothing) is the built-in one."""
    if not test_set or test_set == STANDARD:
        return standard()
    path = path_of(test_set)
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError:
        raise ValueError(f"Testsatz {test_set} gibt es nicht ({path})") from None
    except (OSError, ValueError) as e:
        raise ValueError(f"Testsatz {path} nicht lesbar: {e}") from None
    try:
        loaded = TestSet.from_dict(data, name=path.stem)
    except ValueError as e:
        raise ValueError(f"Testsatz {path}: {e}") from None
    if loaded.is_standard:
        raise ValueError(f"Testsatz {path}: „{STANDARD}“ ist der eingebaute, der Name ist vergeben")
    return loaded


def available() -> List[dict]:
    """The standard set, then every test set file in TEST_SETS_DIR by name: its content, or
    {name, error}."""
    found = [{**standard().to_dict(), "builtin": True}]
    try:
        paths = sorted(TEST_SETS_DIR.glob("*.json"))
    except OSError:
        return found
    for path in paths:
        if path.stem == STANDARD:
            continue
        try:
            found.append(load(str(path)).to_dict())
        except ValueError as e:
            found.append({"name": path.stem, "error": str(e)})
    return found


def save(test_set: TestSet, owner: Optional[Tuple[int, int]] = None) -> Path:
    """Written beside and renamed, so nobody reads half a file; `owner`: (uid, gid) it gets."""
    if test_set.is_standard:
        raise ValueError(f"„{STANDARD}“ ist der eingebaute Testsatz - bitte unter einem anderen Namen speichern")
    TEST_SETS_DIR.mkdir(parents=True, exist_ok=True)
    path = TEST_SETS_DIR / f"{test_set.name}.json"
    write(test_set, path, owner)
    return path


def write(test_set: TestSet, path, owner: Optional[Tuple[int, int]] = None) -> None:
    """`test_set` as JSON at `path`, written beside and renamed."""
    path = Path(path)
    fd, tmp = tempfile.mkstemp(dir=path.parent, suffix=".tmp")
    with os.fdopen(fd, "w") as f:
        json.dump(test_set.to_dict(), f, indent=2)
        f.write("\n")
    os.chmod(tmp, 0o664)
    if owner is not None:
        try:
            os.chown(tmp, *owner)
        except OSError:
            pass
    os.replace(tmp, path)


def spec() -> dict:
    """For the page's editor: the types and their parameters (kind, default, min, max), the
    choices of directions, frames and TCP axes, each robot's arm joints and the standard
    pendulum's joint per robot."""
    return {
        "types": list(TYPES),
        "parameters": {
            kind: {key: {"kind": p[0], "default": p[1], "min": p[2], "max": p[3]} for key, p in params.items()}
            for kind, params in PARAMETERS.items()
        },
        "directions": list(DIRECTIONS),
        "frames": list(FRAMES),
        "tcp_axes": list(TCP_AXES),
        "robot_joints": {robot: list(joints) for robot, joints in ROBOT_JOINTS.items()},
        "pendulum_robots": copy.deepcopy(PENDULUM_ROBOTS),
        "standard": STANDARD,
    }


# ---- results ---------------------------------------------------------------------------------

def dataset_file(name: str) -> str:
    """graspsim's results of a test set: dataset.json for the standard, dataset.<name>.json for
    any other - before "_max<N>" and "_<robot>" (grasp_results.file_name)."""
    return "dataset.json" if not name or name == STANDARD else f"dataset.{name}.json"


def made_with_file(dataset_path: str) -> str:
    """Beside a dataset of another set than the standard: the set it was made with."""
    return dataset_path[: -len(".json")] + ".tests.json"


def made_with(dataset_path: str) -> Optional[TestSet]:
    """The test set a dataset was made with: the standard's (dataset[_max5][_ur5e].json - one dot)
    need no record, any other's is beside it (None without)."""
    if os.path.basename(dataset_path).count(".") == 1:
        return standard()
    try:
        with open(made_with_file(dataset_path)) as f:
            return TestSet.from_dict(json.load(f))
    except (OSError, ValueError):
        return None


def done(dataset_path: str, test_set: TestSet) -> bool:
    """Whether `dataset_path` is there and was made with exactly `test_set` - a set edited since
    is tested anew."""
    if not os.path.isfile(dataset_path):
        return False
    return made_with(dataset_path) == test_set
