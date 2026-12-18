"""The scenes of a scene directory, in the order graspsim works through them, and the objects of a
scene.yaml in the order graspsim numbers them.

graspsim.py (utils.get_scene_paths), the demo recorder and the APIs of both list scenes with this,
so the page shows them as the runs take them. Standard library only - the APIs read it without
Isaac Sim and without PyYAML.
"""

from __future__ import annotations

import os
import re
from typing import List, NamedTuple, Optional

SCENE_FILE = "scene.yaml"
# What docker-compose.yml mounts into the share (/share) besides the scene directories: never
# searched for scenes (assets/ alone holds thousands of directories).
NOT_SCENES = ("assets", "textures", "demos")

_RANGE_RE = re.compile(r"^\s*(\d+)\s*-\s*(\d+)\s*$")
_LIST_RE = re.compile(r"^\s*\d+(?:\s*,\s*\d+)*\s*$")


def _number(scene_file: str):
    """The number at the end of a scene's directory name (scene_12 -> 12), as graspsim sorts;
    a name without one after all numbered ones."""
    name = os.path.basename(os.path.dirname(scene_file))
    try:
        return (0, int(name.split("_")[-1]), name)
    except ValueError:
        return (1, 0, name)


def pick(scene_files: List[str], indices: str = "") -> List[str]:
    """`indices`: '' all, 'a-b' those from a up to b (b not included, as a Python slice), 'i,j,k'
    those (an index beyond the list is left out). ValueError for anything else."""
    if not indices or not indices.strip():
        return list(scene_files)
    match = _RANGE_RE.match(indices)
    if match:
        start, end = map(int, match.groups())
        return scene_files[start:end]
    if _LIST_RE.match(indices):
        return [scene_files[i] for i in (int(v) for v in indices.split(",")) if 0 <= i < len(scene_files)]
    raise ValueError("Ungültiges Format. Erlaubt: 'start-end' oder 'i1,i2,...'.")


def find_scenes(base_directory: str, indices: str = "") -> List[str]:
    """The scene.yaml files anywhere below `base_directory`, sorted by the number of their
    directory, then picked by `indices` (pick). Not below a scene directory (its frames, its
    setups/) nor in NOT_SCENES."""
    scene_files = []
    for root, dirs, files in os.walk(base_directory):
        if SCENE_FILE in files:
            scene_files.append(os.path.join(root, SCENE_FILE))
            dirs[:] = []
        else:
            dirs[:] = [d for d in dirs if d not in NOT_SCENES]
    return pick(sorted(scene_files, key=_number), indices)


def _has_scenes(directory: str) -> bool:
    try:
        return any(os.path.isfile(os.path.join(directory, name, SCENE_FILE)) for name in os.listdir(directory))
    except OSError:
        return False


def _natural(path: str):
    return [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", path)]


def scene_dirs(share: str) -> List[str]:
    """The scene directories of a share (SCENES_DIR of .env, /share in the containers): those of
    its subdirectories with scenes right in them (scenes_3/scene_0/scene.yaml), and the share itself
    where they are right in it - NOT_SCENES left out. What the pages offer as scene directory."""
    found = [share] if _has_scenes(share) else []
    try:
        names = sorted(os.listdir(share), key=_natural)
    except OSError:
        return found
    for name in names:
        path = os.path.join(share, name)
        if name not in NOT_SCENES and not name.startswith(".") and os.path.isdir(path) and _has_scenes(path):
            found.append(path)
    return found


class SceneObject(NamedTuple):
    # The scene.yaml's key (object3), the object's name and its file_path
    key: str
    name: str
    file_path: Optional[str]


_TOP_KEY_RE = re.compile(r"^([^\s#][^:]*):\s*(.*?)\s*$")
_FIELD_RE = re.compile(r"^\s+(name|file_path):\s*(.*?)\s*$")


def _unquote(text: str) -> str:
    if len(text) >= 2 and text[0] == text[-1] and text[0] in "'\"":
        return text[1:-1]
    return text


def scene_objects(scene_file: str) -> List[SceneObject]:
    """The objects of a scene.yaml in graspsim's order (scene.py: Scene.from_dict) - the index of
    an object in graspsim's output is its place here: the keys with "object" in their name, in the
    order of the file, and not the table. The scene_sampler writes them as plain blocks
    (key, then indented name, file_path, ...), which is all this reads."""
    blocks = []
    current = None
    with open(scene_file, "r") as f:
        for line in f:
            top = _TOP_KEY_RE.match(line)
            if top:
                current = {"key": top.group(1).strip(), "name": None, "file_path": None}
                blocks.append(current)
                continue
            field = _FIELD_RE.match(line)
            if field and current is not None:
                current[field.group(1)] = _unquote(field.group(2))
    return [
        SceneObject(b["key"], b["name"], b["file_path"])
        for b in blocks
        if "table" not in b["key"] and "object" in b["key"] and b["name"]
    ]
