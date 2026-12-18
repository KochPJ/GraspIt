"""Which grasps a run with a robot takes for a scene.

The grasp sampler writes one file per gripper beside the scene.yaml (grasp_sampler/sampler/
sampler.py: GRASP_FILENAMES): grasps.hdf5 for the Franka Hand - the one the scene.yaml's
grasp_path names - and grasps_hand_e.hdf5 for the Robotiq Hand-E, the UR5e's gripper. A run takes
its robot's gripper's file where the scene has one, else grasps.hdf5 as always (for_robot).
A setup with longer fingers (fingers.py) takes its variant's file, grasps_hand_e_finger20mm.hdf5,
where the scene has one, else the Hand-E's: with longer fingers those keep the housing farther from
the object than it was sampled with, and the fingers lie within its outline - they only leave out
the deeper grasps the variant's own file has. Shorter fingers bring the housing closer than sampled.

What a run planned and tested says which of them it was made from: FIELD, the first key of
trajectorys*.json and dataset*.json (and in setup.json the last run's); output from before there
was a choice does not say: grasps.hdf5. Each file is checked for itself - one setups/<name>/
holds several runs' output. Once the robot's own file is there - or gone - output made from the
other one no longer counts: the grasp indices in it mean other grasps. A file sampled anew under
the same name is not noticed, as before.

Standard library only: the APIs and the demo recorder read it without Isaac Sim.
"""

import os
import re
from typing import List, Optional

import fingers

STANDARD = "grasps.hdf5"
# Each robot's gripper's file (grasp_sampler: --gripper franka, hand_e)
BY_ROBOT = {"franka": STANDARD, "ur5e": "grasps_hand_e.hdf5"}
FIELD = "grasps"
# FIELD at the start of an output file - graspsim writes it first, so its start is all to read
# (a trajectory file is tens of MB)
_HEAD = re.compile(r'^\s*\{\s*"' + FIELD + r'"\s*:\s*"([^"]+)"')


def candidates(robot: Optional[str], finger_extension: int = 0) -> List[str]:
    """The grasps files a run with `robot` (and its fingers `finger_extension` mm longer) takes,
    the first a scene has - the last, grasps.hdf5, is taken without asking."""
    names = [fingers.grasp_file(finger_extension)] if finger_extension else []
    names.append(BY_ROBOT.get(robot or "franka", STANDARD))
    if names[-1] != STANDARD:
        names.append(STANDARD)
    return names


def for_robot(scene_dir: str, robot: Optional[str], finger_extension: int = 0) -> str:
    """The grasps file (its name) a run with `robot` takes for the scene in `scene_dir` - with a
    setup's longer fingers (finger_extension [mm]) their own where the scene has them."""
    names = candidates(robot, finger_extension)
    return next((name for name in names[:-1] if os.path.isfile(os.path.join(scene_dir, name))), names[-1])


def for_setup(scene_dir: str, setup, robot: Optional[str] = None) -> str:
    """for_robot with a setup's robot and fingers (setups.Setup), else with `robot`."""
    if setup is None:
        return for_robot(scene_dir, robot)
    return for_robot(scene_dir, setup.robot, setup.finger_extension)


def made_from(output: Optional[dict]) -> str:
    """The grasps file an output (its JSON, loaded) was made from."""
    name = (output or {}).get(FIELD) if isinstance(output, dict) else None
    return name or STANDARD


def made_from_file(path: str) -> str:
    """The grasps file the output file at `path` was made from - from its first key, without
    reading the rest. OSError where it cannot be read."""
    with open(path, "rb") as f:
        head = f.read(512).decode("utf-8", errors="replace")
    match = _HEAD.match(head)
    return match.group(1) if match else STANDARD


def path_for(scene_file: str, robot: Optional[str], grasp_path: Optional[str] = None,
             finger_extension: int = 0) -> Optional[str]:
    """The grasps file a run with `robot` reads for a scene.yaml: its gripper's beside it (with
    longer fingers their variant's first, for_robot); else the Franka's - the scene.yaml's
    grasp_path where that is a file (written under another path: another scenes directory, another
    machine - then grasps.hdf5 beside it) - or None."""
    scene_dir = os.path.dirname(os.path.abspath(scene_file))
    name = for_robot(scene_dir, robot, finger_extension)
    if name != STANDARD:
        return os.path.join(scene_dir, name)
    if grasp_path and os.path.isfile(grasp_path):
        return grasp_path
    beside = os.path.join(scene_dir, STANDARD)
    return beside if os.path.isfile(beside) else grasp_path
