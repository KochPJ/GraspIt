"""Where the sampler's code is, and where it works.

Imported first by every other API module. The code (main.py, sampler.py, ...) is this service's
own copy of grasp_sampler, in sampler/. What it finds relative to the working directory -
`gripper/franka_gripper_conv.stl`, a relative `assets/...` in a scene.yaml, `logs/<scene>.log` - is
there: the grasp_sampler service directory itself, in the container /work with the service's
gripper/ and logs/ and ASSETS_DIR as assets/. This process works from there, and so does every
sampler run it starts. The scenes are in the share (SHARE_DIR below), as for graspsim and the demo
recorder.
"""

import hashlib
import os
import re
import sys
import tempfile
from pathlib import Path

# The sampler's code: grasp_sampler/sampler/, or wherever GRASP_SAMPLER_DIR points.
SAMPLER_DIR = Path(
    os.environ.get('GRASP_SAMPLER_DIR', Path(__file__).resolve().parents[1] / 'sampler')
).resolve()

# The sampler's working directory: gripper/, assets/, logs/. GSW_WORK_DIR points
# somewhere else (the container: /work); by default it is the grasp_sampler service directory.
WORK_DIR = Path(os.environ.get('GSW_WORK_DIR', Path(__file__).resolve().parents[1])).resolve()

if not (SAMPLER_DIR / 'main.py').is_file():
    raise RuntimeError(
        f'No main.py in {SAMPLER_DIR} - set GRASP_SAMPLER_DIR to the directory with the sampler code.')
if not (WORK_DIR / 'gripper' / 'franka_gripper_conv.stl').is_file():
    raise RuntimeError(f'No gripper/franka_gripper_conv.stl in {WORK_DIR} - the working directory needs it.')

if str(SAMPLER_DIR) not in sys.path:
    sys.path.insert(0, str(SAMPLER_DIR))
os.chdir(WORK_DIR)

# The share, the same in all three containers (docker-compose.yml): the scene directories
# (SCENES_DIR of .env: scenes_3/scene_0/scene.yaml ...), and in it assets/ (ASSETS_DIR) and
# textures/. The scene_sampler's scene.yaml files name everything there - /share/assets/<id>/<id>.usd,
# /share/scenes_4/scene_0/grasps.hdf5 - and the grasp_path the sampler writes back is a /share path
# as well, the same for graspsim and the demo recorder.
SHARE_DIR = os.environ.get('GSW_SHARE', '/share')
# Where the share's two parts are on the host (SCENES_DIR, ASSETS_DIR of .env): a host path typed
# into the form is taken as the same directory in here (to_sampler_path), and the form's hint names them.
HOST_DIRS = [
    (os.path.normpath(os.environ[name]), container)
    for name, container in (('GSW_ASSETS_HOST_DIR', SHARE_DIR + '/assets'), ('GSW_SCENES_HOST_DIR', SHARE_DIR))
    if os.environ.get(name)
]
# What docker-compose.yml mounts into the share besides the scene directories: no scenes in there
# (graspsim's scene_list.py, which this container does not have, leaves them out alike).
NOT_SCENES = ('assets', 'textures', 'demos')


def to_sampler_path(path: str) -> str:
    """A path from the form as the sampler must see it: a host path under ASSETS_DIR or SCENES_DIR
    becomes the same path under /share. Everything else is taken as it is."""
    if os.path.isabs(path):
        normalized = os.path.normpath(path)
        for host, container in HOST_DIRS:
            if normalized == host or normalized.startswith(host + os.sep):
                return container + normalized[len(host):]
    return path


def visible_roots() -> list[dict]:
    """Where scenes and assets are, for the form's hint: here, and on the host."""
    hosts = {container: host for host, container in HOST_DIRS}
    return [{'path': path, 'host': hosts.get(path, path)} for path in (SHARE_DIR, SHARE_DIR + '/assets')]


def _has_scenes(directory: str) -> bool:
    try:
        return any(os.path.isfile(os.path.join(directory, name, 'scene.yaml')) for name in os.listdir(directory))
    except OSError:
        return False


def _natural(path: str):
    return [int(part) if part.isdigit() else part for part in re.split(r'(\d+)', path)]


def scene_dirs() -> list[str]:
    """The scene directories of the share - those of its subdirectories with scenes right in them
    (scenes_3/scene_0/scene.yaml), and the share itself where they are right in it; NOT_SCENES left
    out. What the form offers as scene directory."""
    found = [SHARE_DIR] if _has_scenes(SHARE_DIR) else []
    try:
        names = sorted(os.listdir(SHARE_DIR), key=_natural)
    except OSError:
        return found
    for name in names:
        path = os.path.join(SHARE_DIR, name)
        if name not in NOT_SCENES and not name.startswith('.') and os.path.isdir(path) and _has_scenes(path):
            found.append(path)
    return found


def default_scenes_dir() -> str:
    """The form's scene directory to begin with: /share/scenes where it has scenes, else the first
    scene directory, else the share itself."""
    found = scene_dirs()
    preferred = os.path.join(SHARE_DIR, 'scenes')
    return preferred if preferred in found else (found[0] if found else SHARE_DIR)


# Grasps found during a run, streamed per scene while it is sampled (run_sampler.py writes,
# scene_data.py reads). One directory per run under LIVE_ROOT, emptied when the next run starts.
# Records are float32: [object index, 4x4 grasp pose column-major] - LIVE_RECORD_FLOATS each.
LIVE_ROOT = Path(tempfile.gettempdir()) / 'grasp_sampler_live'
LIVE_RECORD_FLOATS = 17


def live_grasp_files(live_dir: Path, scene_yaml: str) -> tuple[Path, Path]:
    """The record file of one scene, and the JSON list of object names its indices refer to."""
    stem = hashlib.sha1(os.path.realpath(scene_yaml).encode()).hexdigest()[:16]
    return Path(live_dir) / f'{stem}.bin', Path(live_dir) / f'{stem}.json'
