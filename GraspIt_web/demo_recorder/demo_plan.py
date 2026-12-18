"""What a recording does with a scene, before Isaac Sim: which objects and which of graspsim's
grasps, where the episodes go and whether the scene is recorded already.

Per scene graspsim's results for the setup and the test set --tests (graspsim/grasp_results.py,
test_sets.py): of each object the grasps that passed at least --min_stage (a test of that set, or
all of them) and whose trajectory goes straight to the grasp (no joint turning round, the TCP not
bending far from the straight line: --max_joint_turn, --max_arc), of those the ones that slipped least
(--safe_share), the shortest way first (choose_grasps). With --stage_fallback those of one test
less follow, chosen the same way, then of one less again, down to the first test (grasp_tiers).
With --grasp_order pendant instead the grasps graspsim's pendant export lists (pendant_grasps):
furthest test, then least slip, and of those exactly the first --grasps_per_object - no filter, no
spares, so the episodes are the export's ranks 1 to N.
--objects_per_scene picks the objects (0: all of them that have such a grasp; N: N of them at
random, the same ones for the same --seed); of each object up to --grasps_per_object episodes are
recorded, from its first grasp on - one whose demo fails is replaced by the next, so an object
goes down a test only when those of the tests above are too few or fail.

    <output_dir>/<setup>/<scenes directory>/<scene>/bag_<stamp>/   an episode (demo_dataset.py)
                                                     summary.json   what was tried, with what result
    <output_dir>/<setup>/index.json                                 all episodes of the setup

A scene counts as recorded when its summary.json is complete and was made with the same settings
(settings()) - graspsim's results among them: after a new graspsim run it is recorded again. A
recording skips it, with --rerecord it records it again all the same.

Standard library only: the API shows with it what a recording would take from each scene.
"""

from __future__ import annotations

import datetime
import functools
import json
import math
import os
import random
import shutil
import zlib
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import grasp_results
import robot_specs
import scene_list
import setups
import test_sets

SUMMARY = "summary.json"
INDEX = "index.json"
# An episode's folder, as the recorder service names the real cell's bags: BAG_PREFIX and the time
BAG_PREFIX = "bag_"
# Episodes before version 4 were one file each (demo_hdf5.py)
OLD_EPISODE_SUFFIX = ".hdf5"
# The episodes' format (demo_dataset.py): 2 - the action is the target for the next recorded step;
# 3 - the cameras' principal point the real cameras' (scene_camera.py: the lens shifted), each camera
# under obs/cameras/<name>/; 4 - ROS bags, as the real cell's. A scene recorded with an older one is
# recorded again.
EPISODE_VERSION = 4
# Recording rates [Hz] that divide the physics rate (60 Hz): every n-th physics step.
RECORD_RATES = (5, 6, 10, 12, 15, 20, 30, 60)
PHYSICS_HZ = 60
# The texture images of --textures (textures.py)
TEXTURE_SUFFIXES = (".jpg", ".jpeg", ".png")
# --min_stage: every test of the set, whatever the last one is called
ALL_STAGES = "all"
# --grasp_order: choose_grasps' (filtered, safer share, shortest way first), or the pendant export's
# (graspsim/pendant_export.py: furthest test, then least slip - Grasp.rank_key)
PATH_ORDER = "path"
PENDANT_ORDER = "pendant"
GRASP_ORDERS = (PATH_ORDER, PENDANT_ORDER)
# Of an object's grasps the hurdle (--safe_share) keeps at least this many per episode: one whose
# demo fails is replaced by the next
SPARE_FACTOR = 2


def min_stage_number(test_set: test_sets.TestSet, min_stage: str) -> int:
    """How many tests of `test_set` a grasp must have passed for --min_stage: all of them, or up to
    the one it names (ValueError for a test the set has not)."""
    if min_stage == ALL_STAGES:
        return len(test_set.names)
    return test_set.stage_number(min_stage)


def min_stage_text(min_stage: str) -> str:
    return "alle Tests" if min_stage == ALL_STAGES else f"mindestens „{min_stage}“"


def stride(record_hz: int) -> int:
    """Physics steps per recorded frame."""
    return PHYSICS_HZ // record_hz


def scene_output_dir(output_dir: str, setup_name: str, scene_dir: str) -> str:
    """Where a scene's episodes go: below the setup, the scenes directory and the scene by name
    (/share/scenes_3/scene_0 -> <output_dir>/<setup>/scenes_3/scene_0)."""
    scene_dir = os.path.normpath(scene_dir)
    return os.path.join(output_dir, setup_name, os.path.basename(os.path.dirname(scene_dir)),
                        os.path.basename(scene_dir))


def texture_images(directory: str) -> List[str]:
    """The texture images right in `directory` (--textures), sorted; none where it is not there."""
    try:
        mtime = os.stat(directory).st_mtime_ns
    except OSError:
        return []
    return list(_texture_images(directory, mtime))


@functools.lru_cache(maxsize=8)
def _texture_images(directory: str, _mtime: int) -> Tuple[str, ...]:
    # Read again when the directory changes: the page asks for every scene's settings.
    return tuple(sorted(
        os.path.join(directory, name) for name in os.listdir(directory)
        if name.lower().endswith(TEXTURE_SUFFIXES) and not name.startswith(".")
    ))


def grasp_order(args) -> str:
    """--grasp_order, path for an args without it."""
    return getattr(args, "grasp_order", None) or PATH_ORDER


def bag_name(directory: str, started: datetime.datetime) -> str:
    """The folder of an episode begun at `started`, the next free second's in `directory`."""
    while True:
        name = started.strftime(f"{BAG_PREFIX}%Y%m%d_%H%M%S")
        if not os.path.exists(os.path.join(directory, name)):
            return name
        started += datetime.timedelta(seconds=1)


def unfinished_name(name: str) -> str:
    """The folder of an episode while it is written."""
    return f".{name}.tmp"


def is_episode(path: str) -> bool:
    """Whether there is an episode at `path`: a bag's folder, or a file of old."""
    name = os.path.basename(path)
    return (name.startswith(BAG_PREFIX) and os.path.isfile(os.path.join(path, "metadata.yaml"))
            or name.endswith(OLD_EPISODE_SUFFIX) and os.path.isfile(path))


def remove_episode(path: str) -> None:
    """Deletes the episode at `path` (is_episode); nothing where there is none."""
    if not is_episode(path):
        return
    if os.path.isdir(path):
        shutil.rmtree(path)
    else:
        os.remove(path)


def remove_unfinished(directory: str) -> None:
    """Deletes what a recording that was killed left half written in a scene's directory."""
    for name in os.listdir(directory):
        if name.startswith(f".{BAG_PREFIX}") and name.endswith(".tmp"):
            shutil.rmtree(os.path.join(directory, name), ignore_errors=True)


def settings(args, results: grasp_results.Results) -> dict:
    """What an episode of a scene depends on: a scene recorded with other settings is recorded again."""
    # The cameras it records with (demo_setup.check_setup, real_camera.recorded)
    cameras = getattr(args, "recorded_cameras", None) or []
    resolutions = getattr(args, "resolution", None)
    try:
        dataset_mtime = round(os.path.getmtime(results.dataset_path), 3)
    except OSError:
        dataset_mtime = None
    fallback = {"stage_fallback": True} if getattr(args, "stage_fallback", False) else {}
    result = {
        "episode_version": EPISODE_VERSION,
        "min_stage": args.min_stage,
        # How choose_grasps picks them: the safer share by slip, the shortest way first - and with
        # --stage_fallback down a test at a time (only then: scenes recorded before stay recorded);
        # or (--grasp_order pendant) as the pendant export ranks them
        "selection": ({"order": PENDANT_ORDER, **fallback} if grasp_order(args) == PENDANT_ORDER
                      else {"order": PATH_ORDER, "safe_share": args.safe_share, **fallback}),
        "objects_per_scene": args.objects_per_scene,
        "grasps_per_object": args.grasps_per_object,
        "max_joint_turn": args.max_joint_turn,
        "seed": args.seed,
        "record_hz": args.record_hz,
        "lift_height": args.lift_height,
        # The cameras are always the setup's: "hand", as when there was --camera_view (its
        # default) - scenes recorded then stay recorded
        "camera_view": "hand",
        # The first camera's file - as when there was only one (--camera_intrinsics, which a
        # setup's camera on the hand had to match): scenes recorded then stay recorded
        "camera_intrinsics": cameras[0].real.file if cameras and cameras[0].real else None,
        # --resolution: the one for every camera, as when there was only that one
        "resolution": list(resolutions.default) if resolutions and resolutions.default else None,
        "graspsim": {"dataset": results.dataset, "trajectories": results.trajectories,
                     "dataset_mtime": dataset_mtime},
    }
    setup = getattr(args, "setup", None)
    if setup is not None and os.path.basename(os.path.normpath(results.directory)) != setup.name:
        # Only where it is another setup's (grasp_results._place: one that plans alike)
        result["graspsim"]["setup"] = os.path.basename(os.path.normpath(results.directory))
    named = {c.name: list(resolutions.by_name[c.name]) for c in cameras
             if resolutions and c.name in resolutions.by_name}
    if named:
        # Only where a recorded camera has one of its own (--resolution NAME=WxH)
        result["camera_resolutions"] = named
    if len(cameras) > 1:
        # Only with several cameras: each one's images are in the episode
        result["cameras"] = [{"name": c.name, "file": c.real.file if c.real else None} for c in cameras]
    fixed = [c for c in cameras if getattr(c, "fixed", None) is not None]
    if fixed:
        # Only with fixed cameras: where each one stands and its lens (the file's numbers - not
        # graspsim's, whose dataset_mtime tells of the hand cameras' files)
        result["fixed_cameras"] = [
            {**c.fixed.to_dict(), "resolution": [c.real.width, c.real.height],
             "intrinsics": [[round(v, 4) for v in row] for row in c.real.matrix()]}
            for c in fixed
        ]
    if getattr(args, "max_arc", 0):
        # Only with a limit: scenes recorded without one stay recorded while there is none.
        result["max_arc"] = args.max_arc
    if args.light_rig != "stage":
        # Only with a rig: scenes recorded with the stage's own light (before there was a choice)
        # stay recorded with it.
        result["light_rig"] = args.light_rig
    if args.tests != test_sets.STANDARD:
        # Only with another test set: scenes recorded from the standard's results stay recorded.
        result["tests"] = args.tests
    if args.textures:
        # Only with textures: scenes recorded without them stay recorded as long as it is so.
        # Another directory, or other images in it, are other textures.
        result["textures"] = {"directory": args.textures, "images": len(texture_images(args.textures)),
                              "size": args.texture_size}
    return result


@dataclass
class ObjectPlan:
    index: int          # graspsim's object index (scene_list.scene_objects)
    name: str
    file_path: Optional[str]
    # Qualifying ones in the order to record them: those of --min_stage, then (--stage_fallback)
    # those of each test less (grasp_tiers)
    grasps: List[grasp_results.Grasp]


@dataclass
class ScenePlan:
    scene_dir: str
    results: Optional[grasp_results.Results]
    # Why nothing can be recorded ("" if something can)
    problem: str
    objects: List[ObjectPlan]
    # Objects with a qualifying grasp (before --objects_per_scene)
    candidates: int
    # Grasps left out (choose_grasps, all objects and tests): turning too far, the other one of a
    # grasp and its turned copy, those that slipped more than the safer share - and those whose
    # TCP bends further than --max_arc
    turned: int = 0
    partners: int = 0
    unsafe: int = 0
    # How many tests of the set --min_stage asks for (min_stage_number); 0 when there are no results
    stage: int = 0
    curved: int = 0


def _ranks(values: List[float]) -> List[float]:
    """Each value's rank among them, 0 the smallest - equal ones share their mean rank."""
    order = sorted(range(len(values)), key=values.__getitem__)
    ranks = [0.0] * len(values)
    first = 0
    while first < len(order):
        last = first
        while last + 1 < len(order) and values[order[last + 1]] == values[order[first]]:
            last += 1
        for k in range(first, last + 1):
            ranks[order[k]] = (first + last) / 2
        first = last + 1
    return ranks


def slip_ranks(grasps: List[grasp_results.Grasp]) -> Dict[int, float]:
    """Per trajectory how much a grasp slipped against the others: the mean of its ranks in
    position and in orientation slip (0: least in both) - mm and degrees are not compared.
    Closing included (Grasp.slip_with_closing): a grasp that pushes or turns the object as the
    fingers close looks so in the demo as well."""
    positions = _ranks([g.slip_with_closing[0] for g in grasps])
    orientations = _ranks([g.slip_with_closing[1] for g in grasps])
    return {g.trajectory: (p + o) / 2 for g, p, o in zip(grasps, positions, orientations)}


def choose_grasps(grasps: List[grasp_results.Grasp], motions: Dict[int, grasp_results.Motion],
                  watched: List[int], max_turn: float, safe_share: float = 1.0,
                  keep: int = 0, taken: Optional[set] = None,
                  max_arc: float = 0.0) -> Tuple[List[grasp_results.Grasp], int, int, int, int]:
    """Of an object's grasps the ones to record, in the order to record them:
    1. Those a demonstration drives straight to: none that turns a watched joint further than
       `max_turn` [rad] from its start (0: no limit) - the arm going round -, none whose TCP bends
       further than `max_arc` [m] away from the straight line to the grasp (Motion.arc, 0: no
       limit) - cuRobo plans in joint space, a straight line there is a curve for the TCP, and
       the joints do not all keep pace -, and of a grasp and its
       turned copy (Motion.pose_index), which differ by half a turn of the flange, only the one
       with the shorter way; recorded both, they would be the same grasp twice. None of the
       sampler's grasps in `taken` either (Motion.grasp: there from a test further, grasp_tiers);
       the ones left here are added to it.
    2. Of those the ones that hold best: the `safe_share` of them (1: all) that got furthest in
       the tests and slipped least (slip_ranks) - at least `keep` (spares for failed demos).
    3. The shortest way of the joints first (Motion.path: the shortest episodes), then the
       smallest turn of a watched joint, then the least slip.
    (chosen ones in that order, how many turned too far, how many were the other one of a pair,
    how many slipped more, how many bent too far)"""
    turning = [
        g for g in grasps
        if not (max_turn and g.trajectory in motions
                and any(turn > max_turn for j, turn in enumerate(motions[g.trajectory].turns) if j in watched))
    ]

    def bends(g: grasp_results.Grasp) -> bool:
        arc = motions[g.trajectory].arc if g.trajectory in motions else None
        return bool(max_arc) and arc is not None and arc > max_arc

    within = [g for g in turning if not bends(g)]
    taken = set() if taken is None else taken
    shortest: Dict[int, grasp_results.Grasp] = {}
    for g in within:
        motion = motions.get(g.trajectory)
        if motion is None or motion.grasp in taken:
            continue
        best = shortest.get(motion.grasp)
        if best is None or motion.path < motions[best.trajectory].path:
            shortest[motion.grasp] = g
    chosen = [g for g in within if g.trajectory not in motions or shortest.get(motions[g.trajectory].grasp) is g]
    taken.update(shortest)

    slip = slip_ranks(chosen)
    count = len(chosen)
    if safe_share < 1:
        count = max(math.ceil(safe_share * len(chosen)), min(keep, len(chosen)))
    safe = sorted(chosen, key=lambda g: (-g.stage, slip[g.trajectory], g.trajectory))[:count]

    def way(g: grasp_results.Grasp):
        motion = motions.get(g.trajectory)
        if motion is None:
            # Not known how it moves: after those that are
            return (math.inf, math.inf, slip[g.trajectory], g.trajectory)
        return (motion.path, max((motion.turns[j] for j in watched), default=0.0), slip[g.trajectory], g.trajectory)

    return (sorted(safe, key=way), len(grasps) - len(turning), len(within) - len(chosen), len(chosen) - len(safe),
            len(turning) - len(within))


def pendant_grasps(grasps: List[grasp_results.Grasp], count: int) -> List[grasp_results.Grasp]:
    """--grasp_order pendant: of an object's grasps (Results.ranked: those of at least the lowest
    test, best first) the first `count` (0: all), as graspsim's pendant export lists them - its
    rank 1 first. No filter and no spares: a demo that fails is not replaced by rank count + 1, which
    the export does not have."""
    ranked = sorted(grasps, key=grasp_results.Grasp.rank_key)
    return ranked[:count] if count else ranked


def grasp_tiers(grasps: List[grasp_results.Grasp], stage: int, lowest: int) -> List[List[grasp_results.Grasp]]:
    """An object's grasps by how far they got: those of at least `stage` tests, then those of
    exactly one test less, ... down to `lowest` (--stage_fallback: 1; else `stage`, one tier)."""
    tiers = [[g for g in grasps if g.stage >= stage]]
    tiers += [[g for g in grasps if g.stage == s] for s in range(stage - 1, lowest - 1, -1)]
    return tiers


def plan_scene(scene_file: str, setup: setups.Setup, min_stage: str, objects_per_scene: int,
               seed: int, max_joint_turn: float = 0.0, tests: str = test_sets.STANDARD,
               safe_share: float = 1.0, grasps_per_object: int = 0,
               stage_fallback: bool = False, max_arc: float = 0.0, order: str = PATH_ORDER) -> ScenePlan:
    """The objects of a scene to record and their qualifying grasps in the order to record them;
    `max_joint_turn` [deg], `max_arc` [cm] and `safe_share` as choose_grasps takes them, which keeps at least
    SPARE_FACTOR times `grasps_per_object` - for each test with `stage_fallback`: first the grasps
    of `min_stage`, then those of one test less, down to the first (grasp_tiers). A grasp the
    sampler made once goes with the furthest test one of its trajectories got to. `order`
    PENDANT_ORDER: instead the first `grasps_per_object` as the pendant export ranks them
    (pendant_grasps) - of `min_stage`, with `stage_fallback` of any test."""
    scene_dir = os.path.dirname(scene_file)
    results, problem = grasp_results.find(scene_dir, setup, setup.robot, tests)
    if results is None:
        return ScenePlan(scene_dir, None, problem, [], 0)
    try:
        stage = min_stage_number(results.test_set, min_stage)
    except ValueError as e:
        return ScenePlan(scene_dir, results, str(e), [], 0)
    objects = scene_list.scene_objects(scene_file)
    lowest = 1 if stage_fallback else stage
    ranked = results.ranked(lowest)
    pendant = order == PENDANT_ORDER
    motions = grasp_results.motions(results) if ranked and not pendant else {}
    joint_names = robot_specs.ROBOTS[setup.robot].joint_names
    watched = [joint_names.index(name) for name in robot_specs.ROBOTS[setup.robot].turn_joints]
    plans, turned, partners, unsafe, curved = [], 0, 0, 0, 0
    for i, obj in enumerate(objects):
        if i not in ranked:
            continue
        grasps, taken = [], set()
        if pendant:
            grasps = pendant_grasps(ranked[i], grasps_per_object)
        for tier in ([] if pendant else grasp_tiers(ranked[i], stage, lowest)):
            chosen, too_far, others, slipped, bent = choose_grasps(
                tier, motions.get(i, {}), watched, math.radians(max_joint_turn), safe_share,
                SPARE_FACTOR * grasps_per_object, taken, max_arc / 100)
            grasps += chosen
            turned += too_far
            partners += others
            unsafe += slipped
            curved += bent
        if grasps:
            plans.append(ObjectPlan(i, obj.name, obj.file_path, grasps))
    candidates = len(plans)
    if not plans:
        passed = min_stage_text(min_stage)
        if lowest < stage:
            passed = f"auch nur „{results.test_set.names[lowest - 1]}“"
        problem = f"kein Griff hat {passed} bestanden"
        if ranked:
            why = []
            if turned:
                why.append(f"dreht Basis, Ellbogen oder Hand um mehr als {max_joint_turn:g}°")
            if curved:
                why.append(f"fährt mit dem TCP einen Bogen von mehr als {max_arc:g} cm".replace(".", ","))
            problem = f"jeder Griff, der {passed} bestanden hat, {' oder '.join(why) or 'fällt weg'}"
        return ScenePlan(scene_dir, results, problem, [], 0, turned, partners, unsafe, stage, curved)
    if objects_per_scene and objects_per_scene < len(plans):
        rng = random.Random(f"{seed}:{zlib.crc32(os.path.basename(scene_dir).encode())}")
        plans = sorted(rng.sample(plans, objects_per_scene), key=lambda p: p.index)
    return ScenePlan(scene_dir, results, "", plans, candidates, turned, partners, unsafe, stage, curved)


def lower_stages(plan: ScenePlan, grasps_per_object: int) -> Dict[str, str]:
    """The objects whose planned episodes go below --min_stage (--stage_fallback), with the test the
    last of them passed: its first `grasps_per_object` grasps, before any demo fails."""
    lower = {}
    for p in plan.objects:
        low = min(g.stage for g in p.grasps[:grasps_per_object])
        if low < plan.stage:
            lower[p.name] = plan.results.test_set.names[low - 1]
    return lower


def read_summary(directory: str) -> Optional[dict]:
    try:
        with open(os.path.join(directory, SUMMARY)) as f:
            summary = json.load(f)
        return summary if isinstance(summary, dict) else None
    except (OSError, ValueError):
        return None


def recorded(directory: str, scene_settings: dict) -> bool:
    """Whether a scene's episodes were all recorded with these settings."""
    summary = read_summary(directory)
    return bool(summary and summary.get("complete") and summary.get("settings") == scene_settings)


def overview(scene_file: str, setup: Optional[setups.Setup], args) -> dict:
    """For the page's scene list: what a recording with these options would take from a scene,
    and what it recorded already."""
    scene_dir = os.path.dirname(scene_file)
    entry = {
        "name": os.path.basename(scene_dir),
        "path": scene_dir,
        # graspsim's object order: the keys of graspsim's per-object counts
        "object_names": [o.name for o in scene_list.scene_objects(scene_file)],
    }
    if setup is None:
        entry["problem"] = "ohne Aufstellung"
        return entry
    plan = plan_scene(scene_file, setup, args.min_stage, args.objects_per_scene, args.seed,
                      args.max_joint_turn, args.tests, args.safe_share, args.grasps_per_object,
                      getattr(args, "stage_fallback", False), getattr(args, "max_arc", 0.0), grasp_order(args))
    entry["problem"] = plan.problem
    if plan.results is not None:
        entry["graspsim"] = plan.results.summary()
    entry["objects"] = [p.name for p in plan.objects]
    entry["candidates"] = plan.candidates
    # Grasps left out (choose_grasps)
    entry["left_out"] = {"turned": plan.turned, "partners": plan.partners, "unsafe": plan.unsafe,
                         "curved": plan.curved}
    entry["grasps"] = sum(min(len(p.grasps), args.grasps_per_object) for p in plan.objects)
    # Objects that go down a test or more (--stage_fallback): name -> the lowest test planned
    entry["lower"] = lower_stages(plan, args.grasps_per_object)
    directory = scene_output_dir(args.output_dir, setup.name, scene_dir)
    summary = read_summary(directory)
    if summary is not None:
        complete = bool(summary.get("complete"))
        current = plan.results is not None and summary.get("settings") == settings(args, plan.results)
        entry["demos"] = {
            "episodes": len(summary.get("episodes", [])),
            "complete": complete,
            "current": current,
            # Whether a recording with these options skips it: recorded so, and no --rerecord
            "skip": complete and current and not args.rerecord,
        }
    return entry


def scene_summaries(setup_dir: str) -> List[Tuple[str, dict]]:
    """Every scene's summary.json below a setup's output directory: (its directory, summary)."""
    found = []
    for root, _dirs, files in os.walk(setup_dir):
        if SUMMARY in files:
            summary = read_summary(root)
            if summary is not None:
                found.append((root, summary))
    return sorted(found)


def index(setup_dir: str) -> dict:
    """All episodes recorded for a setup, from its scenes' summaries (index.json)."""
    episodes = []
    for directory, summary in scene_summaries(setup_dir):
        for episode in summary.get("episodes", []):
            episodes.append({
                **episode,
                "scene": summary.get("scene"),
                "file": os.path.relpath(os.path.join(directory, episode["file"]), setup_dir),
            })
    return {"setup": os.path.basename(os.path.normpath(setup_dir)), "episodes": episodes}


def owner() -> Optional[Tuple[int, int]]:
    """Who the recorded files belong to (SETUPS_UID, SETUPS_GID - the host user, as for the setups):
    the container runs as root."""
    uid = os.environ.get("SETUPS_UID")
    if not uid:
        return None
    return int(uid), int(os.environ.get("SETUPS_GID", uid))


def chown(path: str) -> None:
    """`path` to owner()."""
    who = owner()
    if who is None:
        return
    try:
        os.chown(path, *who)
    except OSError:
        pass


def makedirs(directory: str, top: str) -> None:
    """`directory` with its parents up to `top`, each belonging to owner()."""
    directory = os.path.normpath(directory)
    top = os.path.normpath(top)
    missing = []
    current = directory
    while not os.path.isdir(current):
        missing.append(current)
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    os.makedirs(directory, exist_ok=True)
    for path in reversed(missing):
        if path == top or path.startswith(top + os.sep):
            chown(path)


def write_json(path: str, data: dict) -> None:
    """Written beside and renamed, so nobody reads half a file."""
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")
    chown(tmp)
    os.replace(tmp, path)


def scene_files(args) -> List[str]:
    """The scene.yaml files of --scene_paths and --indices."""
    return scene_list.find_scenes(args.scene_paths, args.indices)
