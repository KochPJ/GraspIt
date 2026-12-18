"""Where the robot configs and cuRobo's assets are, and where the version before each save is kept.

Imported first by every other API module. Robot configs come from two directories:

- cuRobo's own (CUROBO_CONTENT_DIR/configs/robot) - the content directory of the cuRobo whose
  configs are edited, on the host ~/.local/share/ov/pkg/isaac-sim-2023.1.0-hotfix.1/curobo/src/curobo/content.
  The container mounts its configs/robot (written) and assets (only read) under /curobo, the way
  cuRobo's get_robot_configs_path() and get_assets_path() lay them out.
- graspsim's (graspsim/robot_configs/curobo) - where graspsim's franka.yml and its spheres are. That
  config names its sphere directory as external_robot_configs_path "graspsim/robot_configs/curobo",
  which cuRobo reads as /graspsim/robot_configs/curobo - graspsim's container mounts graspsim/ as
  /graspsim. This container mounts the directory at the same place.
"""

import os
from pathlib import Path

CONTENT_DIR = Path(os.environ.get('CUROBO_CONTENT_DIR', '/curobo')).resolve()
# cuRobo's get_robot_configs_path(): the robot configs, and the sphere files they name (spheres/).
CONFIGS_DIR = CONTENT_DIR / 'configs' / 'robot'
# cuRobo's get_assets_path(): the URDFs and meshes of the configs' urdf_path and asset_root_path.
ASSETS_DIR = CONTENT_DIR / 'assets'

# The same directory as the host knows it, for the page to say which file is written. In the
# container CONTENT_DIR is /curobo, the host's path comes from docker-compose.yml.
HOST_CONTENT_DIR = os.environ.get('CUROBO_CONTENT_HOST_DIR') or str(CONTENT_DIR)

GRASPSIM_CONFIGS_DIR = Path(os.environ.get(
    'GRASPSIM_CONFIGS_DIR', Path(__file__).resolve().parents[2] / 'graspsim' / 'robot_configs' / 'curobo',
)).resolve()
# Where graspsim's container has it, as its configs name it; and how the page calls it.
GRASPSIM_CONTAINER_DIR = '/graspsim/robot_configs/curobo'
GRASPSIM_LABEL_DIR = 'graspsim/robot_configs/curobo'

# The directories the robot configs are listed from, by the prefix of their names: "ur5e.yml" is
# cuRobo's, "graspsim:franka.yml" graspsim's.
ROOTS = {'': CONFIGS_DIR, 'graspsim': GRASPSIM_CONFIGS_DIR}

# Every save first copies the file it overwrites to here: robot_spheres/backups/ next to api/.
BACKUP_DIR = Path(
    os.environ.get('SPHERES_BACKUP_DIR', Path(__file__).resolve().parents[1] / 'backups')
).resolve()


def label(path: Path) -> str:
    """A robot config or sphere file the way the page names it: relative to cuRobo's robot config
    directory (spheres/franka_mesh.yml), or below GraspIt_web (graspsim/robot_configs/curobo/...)."""
    if path.is_relative_to(CONFIGS_DIR):
        return path.relative_to(CONFIGS_DIR).as_posix()
    if path.is_relative_to(GRASPSIM_CONFIGS_DIR):
        return Path(GRASPSIM_LABEL_DIR, path.relative_to(GRASPSIM_CONFIGS_DIR)).as_posix()
    return str(path)


def host_path(path: Path) -> str:
    """`path` as it is called on the host - for graspsim's directory relative to GraspIt_web."""
    if path.is_relative_to(CONTENT_DIR):
        return os.path.join(HOST_CONTENT_DIR, str(path.relative_to(CONTENT_DIR)))
    if path.is_relative_to(GRASPSIM_CONFIGS_DIR):
        return f'GraspIt_web/{label(path)}'
    return str(path)


def from_named_path(path: str) -> Path:
    """A path a config names, as this process reaches it: one under the host's content directory
    or under graspsim's container directory is mapped onto its directory here, any other stays."""
    normalized = os.path.normpath(path)
    for named, here in ((os.path.normpath(HOST_CONTENT_DIR), CONTENT_DIR),
                        (GRASPSIM_CONTAINER_DIR, GRASPSIM_CONFIGS_DIR)):
        if normalized == named or normalized.startswith(named + os.sep):
            return here / os.path.relpath(normalized, named)
    return Path(normalized)
