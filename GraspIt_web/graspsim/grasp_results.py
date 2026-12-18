"""graspsim's results for a scene and a setup, as the demo recorder and the pages read them: which
trajectories were planned (trajectorys*.json) and how far each grasp got in the grasp test
(dataset*.json) - and how each trajectory moves the arm (motions: the joints, and the TCP's arc
by tcp_path.py), for the demo recorder to take the ones that go straight to their grasp.

dataset.json has, per object and per trajectory that was tested, the TCP's pose at the grasp
("grasp") and, for each grasp that survived lifting, its slip ("slip"): [position, orientation]
x [close, then each test of its test set] x [x, y, z] - per axis in each test the furthest the
object slid [m] (its point that was at the TCP) and turned [deg, Euler angles] in the gripper,
with its sign, along and about the TCP's axes: while closing since it began to close, in the
tests since the lift began ("slip_from": "lift"); null from the test on in which the grasp was
lost (observer.py). A grasp lost while lifting has no slip at all. Datasets made before
2026-12-03 have no "slip_from": their tests' slip is since closing began as well, what closing
did included in every test's - Grasp.slip_with_closing compares both. Datasets made before
2026-10-22 measure it otherwise: the position TCP and object apart in the world, the object's a physics step
late - mostly the test's speed and the turn of the hand, not slip (30-50 mm where the gripper's
own measure has 2-3) -, the orientation as well a step late, and of both only the largest positive
value per axis. How far a grasp got - its stage - follows from that alone: how many tests have
values. Closing is never tested on its own: a grasp that holds nothing shows when lifting.

Which tests those are is the dataset's test set (test_sets.py): the standard's - lift, linear,
pendulum - for dataset.json, which never says; dataset.<set>.json has its own in "tests" (and
beside it, test_sets.made_with_file).

Standard library only: the APIs read it without Isaac Sim.
"""

from __future__ import annotations

import json
import math
import os
import re
import threading
from dataclasses import dataclass, field
from functools import lru_cache
from typing import Dict, List, Optional, Tuple

import grasp_files
import setups
import tcp_path
import test_sets

# The standard set's tests after closing, in their order; a grasp's stage is how many of the tests
# of its dataset it passed (Results.test_set).
STAGES = tuple(test_sets.standard().names)
DATASET = "dataset.json"
TRAJECTORIES = "trajectorys.json"  # graspsim's name (constants.TRAJECTORIES_FILENAME)
# The dataset's "slip_from" (graspsim writes it): its tests' slip is since the lift began
SLIP_FROM = "lift"

def stage_number(name: str) -> int:
    """The standard set's: 'lift' -> 1, 'linear' -> 2, 'pendulum' -> 3."""
    return STAGES.index(name) + 1


def stage_of(slip: list) -> int:
    """How many tests after closing a grasp passed (0 .. its set's tests), from its slip entry."""
    positions = slip[0]
    passed = 0
    for test in range(1, len(positions)):
        values = positions[test]
        if not values or any(v is None for v in values):
            break
        passed = test
    return passed


def _wrapped_degrees(value: float) -> float:
    """An Euler angle of slip in degrees, near 0 (359.5 -> -0.5)."""
    return (value + 180.0) % 360.0 - 180.0


def _furthest(slip: list, slots) -> Tuple[float, float]:
    """The largest slip of a grasp in `slots` (0: closing, then the tests): position [m] and
    orientation [deg] - as magnitudes of graspsim's values per axis, the furthest either way
    (in datasets before 2026-10-22 the largest positive ones, so a slip the other way shows only
    roughly)."""
    position, orientation = 0.0, 0.0
    for test in slots:
        position = max([position, *(abs(v) for v in slip[0][test] if v is not None)])
        orientation = max([orientation, *(abs(_wrapped_degrees(v)) for v in slip[1][test] if v is not None)])
    return position, orientation


def slip_of(slip: list, stage: int, from_lift: bool = False) -> Tuple[float, float]:
    """The largest slip of a grasp in the tests it passed (_furthest): `from_lift` (the dataset's
    "slip_from") since the lift began, else - datasets before 2026-12-03 - since closing began,
    closing's own slot included."""
    return _furthest(slip, range(1, stage + 1) if from_lift else range(stage + 1))


def closing_of(slip: list) -> Tuple[float, float]:
    """How far the object slid and turned while the gripper closed (_furthest)."""
    return _furthest(slip, [0])


@dataclass
class Grasp:
    # Object index (graspsim's: scene_list.scene_objects) and trajectory index in its plan
    obj: int
    trajectory: int
    stage: int
    # The largest slip in the tests it passed [m, deg] (slip_of): since the lift began - with
    # slip_from_lift False (datasets before 2026-12-03) since closing began, closing included
    slip_position: float
    slip_orientation: float
    # The TCP's pose at the grasp in graspsim's world, 4x4 (dataset.json "grasp")
    pose: Optional[list] = None
    # While the gripper closed [m, deg] (closing_of)
    closing_position: float = 0.0
    closing_orientation: float = 0.0
    slip_from_lift: bool = False

    def rank_key(self):
        """The better a grasp, the smaller: furthest stage first, then least slip in the tests."""
        return (-self.stage, self.slip_position, self.slip_orientation, self.trajectory)

    @property
    def slip_with_closing(self) -> Tuple[float, float]:
        """How far the object slid and turned in the gripper altogether, closing included [m, deg]:
        closing's and the tests' added - at most that, the two need not go the same way. Datasets
        before 2026-12-03 measured it as one: their slip_position, slip_orientation."""
        if not self.slip_from_lift:
            return self.slip_position, self.slip_orientation
        return self.slip_position + self.closing_position, self.slip_orientation + self.closing_orientation


@dataclass
class Results:
    """One scene's graspsim output for a setup: a dataset and the trajectories it tested."""
    directory: str
    dataset: str
    trajectories: str
    # The record of the setup graspsim used (setup.json), or None without a setup
    record: Optional[dict]
    data: dict = field(repr=False)
    # The robot graspsim planned with (the setup's, else find's)
    robot: str = "franka"

    @property
    def tcp(self) -> Optional[float]:
        """The TCP beyond the planned ee point along its z [m] as the setup had it (setup.json's
        tcp_offset, with longer fingers), None without a setup: the robot's own (tcp_path.ARMS)."""
        try:
            return float(self.record["tcp_offset"][2])
        except (TypeError, KeyError, IndexError, ValueError):
            return None

    @property
    def slip_from_lift(self) -> bool:
        """Whether the dataset's tests' slip is since the lift began (else since closing began)."""
        return self.data.get("slip_from") == SLIP_FROM

    @property
    def test_set(self) -> test_sets.TestSet:
        """The tests the dataset was made with: its own "tests", else the standard's."""
        try:
            return test_sets.TestSet.from_dict(self.data["tests"])
        except (KeyError, ValueError):
            return test_sets.standard()

    @property
    def grasp_file(self) -> str:
        """The grasps file the dataset was made from (grasp_files)."""
        return grasp_files.made_from(self.data)

    @property
    def dataset_path(self) -> str:
        return os.path.join(self.directory, self.dataset)

    @property
    def trajectories_path(self) -> str:
        return os.path.join(self.directory, self.trajectories)

    def grasps(self) -> Dict[int, List[Grasp]]:
        """Every tested grasp that at least lifted its object, by object."""
        found: Dict[int, List[Grasp]] = {}
        poses = self.data.get("grasp", {})
        from_lift = self.slip_from_lift
        for obj, entries in self.data.get("slip", {}).items():
            for trajectory, slip in entries.items():
                stage = stage_of(slip)
                if stage < 1:
                    continue
                position, orientation = slip_of(slip, stage, from_lift)
                closing_position, closing_orientation = closing_of(slip)
                found.setdefault(int(obj), []).append(Grasp(
                    obj=int(obj),
                    trajectory=int(trajectory),
                    stage=stage,
                    slip_position=position,
                    slip_orientation=orientation,
                    pose=poses.get(obj, {}).get(trajectory),
                    closing_position=closing_position,
                    closing_orientation=closing_orientation,
                    slip_from_lift=from_lift,
                ))
        return found

    def ranked(self, min_stage: int) -> Dict[int, List[Grasp]]:
        """The grasps of each object that passed at least `min_stage` tests, best first; objects
        without one left out."""
        ranked = {}
        for obj, grasps in self.grasps().items():
            good = sorted((g for g in grasps if g.stage >= min_stage), key=Grasp.rank_key)
            if good:
                ranked[obj] = good
        return ranked

    def summary(self) -> dict:
        """For the pages: what was tested and how far it got, over all objects."""
        tested = sum(len(v) for v in self.data.get("grasp", {}).values())
        test_set = self.test_set
        names = test_set.names
        counts = [0] * len(names)
        per_object = {}
        for obj, grasps in self.grasps().items():
            per_object[obj] = [sum(1 for g in grasps if g.stage >= s) for s in range(1, len(names) + 1)]
            for s in range(len(names)):
                counts[s] += per_object[obj][s]
        return {
            "dataset": self.dataset,
            "trajectories": self.trajectories,
            "grasp_file": self.grasp_file,
            "tested": tested,
            # The test set, its tests in their order (name, type)
            "test_set": test_set.name,
            "tests": [{"name": t["name"], "type": t["type"]} for t in test_set.tests],
            # How many grasps passed at least each test, by its name
            "stages": dict(zip(names, counts)),
            # The same per object index
            "objects": {str(k): dict(zip(names, v)) for k, v in sorted(per_object.items())},
        }


def file_name(filename: str, limit: int, robot: Optional[str]) -> str:
    """graspsim's name of a per-scene file: "_max<N>" for a run with --max_trajectories N
    (utils.limited_filename), then without a setup "_<robot>" for any robot but the Franka
    (RobotSpec.output_filename): dataset_max5_ur5e.json."""
    stem, ext = os.path.splitext(filename)
    if limit:
        stem += f"_max{limit}"
    if robot not in (None, "franka"):
        stem += f"_{robot}"
    return stem + ext


def _limits(names, filename: str, robot: Optional[str]) -> List[int]:
    """The limits of the runs whose `filename` is among `names` (0: a full run's)."""
    stem, ext = os.path.splitext(filename)
    suffix = f"_{robot}" if robot not in (None, "franka") else ""
    pattern = re.compile(rf"^{re.escape(stem)}(?:_max(\d+))?{re.escape(suffix + ext)}$")
    return [int(m.group(1) or 0) for m in map(pattern.match, names) if m]


def _pairs(directory: str, robot: Optional[str], dataset: str = DATASET) -> List[Tuple[str, str]]:
    """(dataset, trajectories) file names in `directory` that belong together, best first: a
    full run's, then the largest --max_trajectories run's. A run with a limit saves the
    trajectories it tests as its own, also those picked from a full run's (viewer.py). Until
    2026-12-11 it tested a full run's first N without: the dataset's trajectories are then the
    full run's. `dataset`: the test set's (test_sets.dataset_file)."""
    names = set(_listdir(directory))
    pairs = []
    for limit in sorted(_limits(names, dataset, robot), key=lambda n: (n != 0, -n)):
        own = file_name(TRAJECTORIES, limit, robot)
        full = file_name(TRAJECTORIES, 0, robot)
        partner = own if own in names else full
        if partner in names:
            pairs.append((file_name(dataset, limit, robot), partner))
    return pairs


def trajectory_limits(directory: str, robot: Optional[str]) -> List[int]:
    """The --max_trajectories of the trajectory files in `directory` (0: a full run's)."""
    return _limits(_listdir(directory), TRAJECTORIES, robot)


def trajectory_counts(scene_dir: str, setup: Optional[setups.Setup], robot: str,
                      limit: int = 0) -> Tuple[Optional[str], List[int]]:
    """(file, trajectories per object index) of what a trial run with --max_trajectories `limit`
    loads (viewer.py: _try_load_trajectories): that run's own, a full run's, else the largest
    other one - (None, []) where nothing was planned for the scene (with a setup: for it)."""
    directory, file_robot, problem = _place(scene_dir, setup, robot)
    if problem:
        return None, []
    grasps = _grasps_now(scene_dir, setup, robot)
    limits = trajectory_limits(directory, file_robot)
    for candidate in [limit, 0, *sorted(limits, reverse=True)]:
        if candidate not in limits:
            continue
        name = file_name(TRAJECTORIES, candidate, file_robot)
        path = os.path.join(directory, name)
        if not _made_from(path, grasps):
            continue
        try:
            stat = os.stat(path)
            counts = _counts(path, stat.st_mtime_ns, stat.st_size)
        except (OSError, ValueError, KeyError, TypeError):
            continue
        return name, [min(n, limit) if limit else n for n in counts]
    return None, []


@lru_cache(maxsize=8)
def _counts(path: str, _mtime: int, _size: int) -> Tuple[int, ...]:
    with open(path) as f:
        return tuple(len(plans) for plans in json.load(f)["cmd_plans"])


def _place(scene_dir: str, setup: Optional[setups.Setup], robot: str):
    """(directory, robot for the file names, why not) of graspsim's output for a scene: with a
    setup setups/<name>/, only if made for exactly that setup - else that of another setup that
    plans as it does (setups.alike_output_dirs: only its name and fixed cameras differ), the first
    by name; without one next to the scene.yaml under the robot's name."""
    if setup is None:
        return scene_dir, robot, ""
    directory = setups.output_dir(scene_dir, setup)
    record = _record(directory)
    if record is not None and record.get("setup") == setup.to_dict():
        return directory, None, ""
    alike = setups.alike_output_dirs(scene_dir, setup)
    if alike:
        return alike[0], None, ""
    if record is None:
        return directory, None, "kein GraspSim-Ergebnis für diese Aufstellung"
    return directory, None, "GraspSim-Ergebnis für eine frühere Fassung der Aufstellung"


def _grasps_now(scene_dir: str, setup: Optional[setups.Setup], robot: str) -> str:
    """The grasps file a run takes for the scene now (grasp_files.for_setup - with the setup's
    fingers): output made from another one does not count."""
    return grasp_files.for_setup(scene_dir, setup, robot)


def _made_from(path: str, grasps: str) -> bool:
    try:
        return grasp_files.made_from_file(path) == grasps
    except OSError:
        return False


def find(scene_dir: str, setup: Optional[setups.Setup] = None, robot: str = "franka",
         test_set: str = test_sets.STANDARD) -> Tuple[Optional[Results], str]:
    """graspsim's tested output of a scene (_place) with a test set (its name) as (Results, "")
    or (None, why not). A dataset older than its trajectories was made with trajectories planned
    since and does not fit them, and output made from other grasps than the scene's robot takes
    now (grasp_files) means other grasps: such a pair is passed over."""
    directory, file_robot, problem = _place(scene_dir, setup, robot)
    if problem:
        return None, problem
    record = _record(directory) if setup is not None else None
    grasps = _grasps_now(scene_dir, setup, robot)

    stale = False
    other_grasps = None
    for dataset_name, trajectories_name in _pairs(directory, file_robot, test_sets.dataset_file(test_set)):
        dataset_path = os.path.join(directory, dataset_name)
        trajectories_path = os.path.join(directory, trajectories_name)
        try:
            if os.path.getmtime(dataset_path) < os.path.getmtime(trajectories_path):
                stale = True
                continue
            with open(dataset_path) as f:
                data = json.load(f)
        except (OSError, ValueError):
            continue
        if not isinstance(data, dict):
            continue
        made = grasp_files.made_from(data)
        if made != grasps or not _made_from(trajectories_path, grasps):
            other_grasps = made if made != grasps else grasp_files.made_from_file(trajectories_path)
            continue
        return Results(directory, dataset_name, trajectories_name, record, data,
                       setup.robot if setup is not None else robot), ""
    if other_grasps:
        return None, f"GraspSim-Ergebnis aus {other_grasps} – die Szene hat jetzt {grasps}"
    if stale:
        return None, "Testergebnis älter als die Trajektorien (neu geplant, noch nicht getestet)"
    if planned(scene_dir, setup, robot):
        if test_set != test_sets.STANDARD:
            return None, f"noch nicht mit dem Testsatz {test_set} getestet"
        return None, "nur geplant, noch nicht getestet"
    return None, "kein GraspSim-Ergebnis"


def planned(scene_dir: str, setup: Optional[setups.Setup] = None, robot: str = "franka") -> List[str]:
    """The trajectory files graspsim left for a scene (with a setup: only if made for it), made from
    the grasps it takes now (grasp_files)."""
    directory, file_robot, problem = _place(scene_dir, setup, robot)
    if problem:
        return []
    grasps = _grasps_now(scene_dir, setup, robot)
    names = (file_name(TRAJECTORIES, limit, file_robot) for limit in _limits(_listdir(directory), TRAJECTORIES, file_robot))
    return sorted(name for name in names if _made_from(os.path.join(directory, name), grasps))


def _record(directory: str) -> Optional[dict]:
    try:
        with open(os.path.join(directory, setups.OUTPUT_SETUP_FILENAME)) as f:
            record = json.load(f)
        return record if isinstance(record, dict) else None
    except (OSError, ValueError):
        return None


def _listdir(directory: str) -> List[str]:
    try:
        return os.listdir(directory)
    except OSError:
        return []


@dataclass(frozen=True)
class Motion:
    """How a trajectory moves the arm, from its start (its first waypoint) to the grasp."""
    # graspsim's grasp pose (idx_lists). The sampler stores each grasp twice, as it is and turned by
    # 180° about the approach axis (scene.Scene._load_grasps: poses 2k and 2k+1) - for a parallel
    # gripper the same grasp, the hand only the other way round.
    pose_index: int
    # The joints' way, summed over the joints and the waypoints [rad]
    path: float
    # Per joint in the articulation's order: the furthest it gets from its start [rad]; 0 for the
    # joints a trajectory leaves out (the fingers)
    turns: Tuple[float, ...]
    # How far the TCP bends away from the straight line from its start to the grasp [m]
    # (tcp_path.arc); None for a robot tcp_path does not know
    arc: Optional[float] = None

    @property
    def grasp(self) -> int:
        """The sampler's grasp: the same for a pose and its turned copy."""
        return self.pose_index // 2


def motions(results: Results) -> Dict[int, Dict[int, Motion]]:
    """How the tested trajectories move the arm, by object index and trajectory index; {} if the
    trajectory file cannot be read. A full run's is tens of MB: it is read once while it stays the
    same."""
    try:
        stat = os.stat(results.trajectories_path)
        # One file at a time: a scene list the page gave up on (it asks again whenever the form
        # changes) still goes on reading, and the next one waits for its files instead of reading
        # the same ones beside it.
        with _MOTIONS_LOCK:
            return _motions(results.trajectories_path, stat.st_mtime_ns, stat.st_size, results.robot, results.tcp)
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        return {}


_MOTIONS_LOCK = threading.Lock()


# Every tested scene of a scene directory, for the demo recorder's scene list (demo_plan.overview),
# which goes through all of them each time: scenes_5 has some 70, each file about half a second to
# read. With fewer entries than that the list read every file again (40 s, more than nginx waits).
# A scene's entry is some 170 KB (scenes_5: 11 MB in all).
@lru_cache(maxsize=1024)
def _motions(path: str, _mtime: int, _size: int, robot: str, tcp: Optional[float]) -> Dict[int, Dict[int, Motion]]:
    with open(path) as f:
        data = json.load(f)
    found = [
        (obj, t, [_joints(waypoint) for waypoint in plan], pose)
        for obj, (plans, poses) in enumerate(zip(data["cmd_plans"], data["idx_lists"]))
        for t, (plan, pose) in enumerate(zip(plans, poses)) if plan
    ]
    # The TCP's arcs of all trajectories at once (with numpy a fraction of reading the file)
    arcs = tcp_path.trajectory_arcs(robot, [joints for _, _, joints, _ in found], tcp)
    motions: Dict[int, Dict[int, Motion]] = {obj: {} for obj in range(len(data["cmd_plans"]))}
    for (obj, t, joints, pose), arc in zip(found, arcs):
        motions[obj][t] = _motion(joints, pose, arc)
    return motions


def _joints(waypoint: dict) -> List[Optional[float]]:
    """A waypoint's joint positions, None for the ones it leaves out (NaN in the file)."""
    return [None if v is None or math.isnan(v) else v for v in waypoint["joint_positions"]]


def _motion(joints: List[List[Optional[float]]], pose_index: int, arc: Optional[float] = None) -> Motion:
    """A trajectory's Motion from its waypoints' joints (_joints) and its TCP's arc."""
    start = joints[0]
    turns = [0.0] * len(start)
    path = 0.0
    previous = start
    for current in joints[1:]:
        for j, (q0, before, q) in enumerate(zip(start, previous, current)):
            if q is None or q0 is None or before is None:
                continue
            turns[j] = max(turns[j], abs(q - q0))
            path += abs(q - before)
        previous = current
    return Motion(int(pose_index), path, tuple(turns), arc)


def load_trajectories(results: Results) -> dict:
    """The tested trajectories: {"cmd_plans": per object, per trajectory, its waypoints as
    {"joint_positions": [...], ...} (NaN for the joints it leaves out, the fingers), "idx_lists":
    per object the grasp index of each trajectory, "start_variance": ...} - graspsim's
    trajectorys.json as it is (controller.save_trajectorys)."""
    with open(results.trajectories_path) as f:
        return json.load(f)
