"""A scene's output as far as a run got with it, object by object - so that a run stopped in the
middle of a scene (a crash, the kernel's OOM killer, the page's stop) does not start the scene from
nothing again: the next run like it goes on after the objects done (viewer.py: the trajectories
while planning, the results while testing).

Beside an output file `<name>` (trajectorys.json, dataset.json, ...) while the scene is not done:
the directory `<name>.partial/` with

    run.json      what the run was (its key: robot, setup, grasps file, start variance, ...) - a
                  run with another key starts the directory anew
    <object>.jsonl  an object done, as JSON lines - written whole or not at all (os.replace)

Once the output file is written the directory goes. Nothing else reads it: grasp_results and
graspsim.py's scene_done only know `<name>`, so a scene stays not done until then.
Standard library only.
"""

from __future__ import annotations

import json
import os
import re
import shutil
from typing import Any, Iterable, Iterator, List, Optional

SUFFIX = ".partial"
KEY_FILE = "run.json"
_OBJECT_RE = re.compile(r"^(\d+)\.jsonl$")


def directory(output_path: str) -> str:
    """The .partial directory of the output file at `output_path`."""
    return output_path + SUFFIX


def _normal(value: Any) -> Any:
    """`value` as it reads back from JSON (tuples as lists, keys as strings)."""
    return json.loads(json.dumps(value))


def resume(output_path: str, key: dict) -> List[int]:
    """The objects a run with this `key` did before it stopped, in order - none where there is no
    .partial directory or another run's, which is then begun anew for this one."""
    path = directory(output_path)
    try:
        with open(os.path.join(path, KEY_FILE)) as f:
            same = json.load(f) == _normal(key)
    except (OSError, ValueError):
        same = False
    if not same:
        if os.path.isdir(path):
            print(f"Begun anew - from another run: {path}")
            shutil.rmtree(path)
        os.makedirs(path)
        _write(os.path.join(path, KEY_FILE), [key])
        return []
    return sorted(int(m.group(1)) for m in map(_OBJECT_RE.match, os.listdir(path)) if m)


def key(output_path: str) -> Optional[dict]:
    """The key of the run whose .partial directory `output_path` has, or None."""
    try:
        with open(os.path.join(directory(output_path), KEY_FILE)) as f:
            value = json.load(f)
    except (OSError, ValueError):
        return None
    return value if isinstance(value, dict) else None


def write(output_path: str, obj: int, lines: Iterable[Any]) -> None:
    """Object `obj` done: `lines`, each one JSON line - one at a time, a large object's
    trajectories need not be in memory as JSON all at once."""
    path = directory(output_path)
    os.makedirs(path, exist_ok=True)
    _write(os.path.join(path, f"{obj}.jsonl"), lines)


def read(output_path: str, obj: int) -> Iterator[Any]:
    """Object `obj`'s lines as write() was given them."""
    with open(os.path.join(directory(output_path), f"{obj}.jsonl")) as f:
        for line in f:
            yield json.loads(line)


def remove(output_path: str) -> None:
    """The output file is written: its .partial directory goes."""
    shutil.rmtree(directory(output_path), ignore_errors=True)


def _write(path: str, lines: Iterable[Any]) -> None:
    """Whole or not at all: into `path`.tmp, which then replaces `path`."""
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        for line in lines:
            f.write(json.dumps(line))
            f.write("\n")
    os.replace(tmp, path)
