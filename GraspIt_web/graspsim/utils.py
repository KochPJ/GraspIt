from omni.isaac.core.utils.nucleus import get_assets_root_path

from curobo.util_file import (
    get_robot_configs_path,
    join_path,
    load_yaml,
)


from pxr import Usd
import omni.usd

from contextlib import contextmanager

import os
from typing import Callable, Optional

from scene_list import find_scenes


def get_current_stage() -> Usd.Stage:
    return omni.usd.get_context().get_stage()

def get_table_usd():
    nucleus_server = get_assets_root_path()
    asset_folder = nucleus_server + "/Isaac/Samples/Examples/FrankaNutBolt/"
    table_usd = asset_folder + "SubUSDs/Shop_Table/Shop_Table.usd"
    return table_usd

def get_robot_cfg(robot_cfg_path: str):
    if robot_cfg_path is None:
        robot_cfg_path = get_robot_configs_path()
        robot_cfg_path = join_path(robot_cfg_path, "franka.yml")
    elif not os.path.isfile(robot_cfg_path):
        # e.g. "ur5e.yml" -> cuRobo's bundled robot config
        robot_cfg_path = join_path(get_robot_configs_path(), robot_cfg_path)

    print(robot_cfg_path)
    robot_cfg = load_yaml(robot_cfg_path)["robot_cfg"]

    return robot_cfg

def limited_filename(filename: str, max_trajectories: int) -> str:
    """The name of a per-scene output file of a run with --max_trajectories, apart from a full
    run's: "dataset.json", 5 -> "dataset_max5.json" (0: no limit, the name as it is)."""
    if not max_trajectories:
        return filename
    stem, ext = os.path.splitext(filename)
    return f"{stem}_max{max_trajectories}{ext}"

def get_scene_paths(base_directory: str, indices: str = "", dataset_filename: Optional[str] = "dataset.json", done: Optional[Callable[[str], bool]] = None) -> list:
    """
    Gibt Pfade zu 'scene.yaml' im base_directory zurück.
    Szenen mit bereits vorhandener `dataset_filename` im selben Ordner werden übersprungen
    (bei `dataset_filename=None` werden alle Szenen zurückgegeben).
    `done` (Ordner einer Szene -> ob sie fertig ist) ersetzt `dataset_filename`, wo eine Datei
    nicht reicht; die ausgegebene Liste sind dann die offenen Szenen.
    Indices: '0-5' (Bereich) oder '1,3,5' (spezifische Indizes).
    """
    # The same order and the same indices as the pages' scene lists (scene_list.py)
    scene_paths = find_scenes(base_directory, indices)

    filtered_scene_paths = []

    for path in scene_paths:
        if done is not None:
            if not done(os.path.dirname(path)):
                filtered_scene_paths.append(path)
            continue
        if dataset_filename is None:
            filtered_scene_paths.append(path)
            continue
        directory = os.path.dirname(path)
        dataset_json_path = os.path.join(directory, dataset_filename)
        if not os.path.exists(dataset_json_path):
            filtered_scene_paths.append(path)

    print("Szenenpfade")
    print(filtered_scene_paths)

    scene_paths = filtered_scene_paths
    return scene_paths
