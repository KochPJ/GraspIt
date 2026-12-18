"""Robot configs as the sphere editor needs them, and their collision spheres saved back.

Everything is read the way cuRobo reads it (CudaRobotGeneratorConfig.__post_init__):

- a robot config is a YAML file with `robot_cfg: kinematics:` - in cuRobo's robot config directory
  ("ur5e.yml") or in graspsim's ("graspsim:franka.yml", see spheres_env.py),
- `collision_spheres` is either the spheres themselves, or the name of a YAML file with a
  top-level `collision_spheres`, joined onto external_robot_configs_path or else cuRobo's robot
  config directory (franka.yml: spheres/franka_mesh.yml),
- `urdf_path` and `asset_root_path` are joined onto external_asset_path or else cuRobo's assets
  directory; the URDF's mesh file names are relative to asset_root_path, which defaults to the
  URDF's directory.

Saving writes the spheres where they came from: into the config itself, or into its sphere file -
only the collision_spheres block (sphere_yaml.py), after a copy of the file has gone to the backups.
"""

import hashlib
import os
import stat
import threading
import time
from pathlib import Path
from typing import Any

import yaml

import spheres_env
import sphere_yaml
from spheres_env import ASSETS_DIR, CONFIGS_DIR, ROOTS, label

CONFIG_SUFFIXES = ('.yml', '.yaml')
INLINE_PATH = ('robot_cfg', 'kinematics', 'collision_spheres')
FILE_PATH = ('collision_spheres',)
# Far more than any robot config has (franka: 246 spheres) - a request beyond that is a mistake.
MAX_LINKS = 1000
MAX_SPHERES = 20000

_save_lock = threading.Lock()


class ConfigError(Exception):
    """A config that cannot be shown or saved as it is - the message says why."""


class Conflict(Exception):
    """The file changed since the page loaded it."""


def _config_file(config_id: str) -> Path:
    """A robot config by its name: the file name in cuRobo's robot config directory, or
    "graspsim:<file name>" in graspsim's. Only the files directly in there: sub-directories hold
    sphere files (spheres/) and Isaac Sim descriptions."""
    root, _, name = config_id.rpartition(':')
    if (root not in ROOTS or not name or name != os.path.basename(name) or name.startswith('.')
            or not name.endswith(CONFIG_SUFFIXES)):
        raise ValueError(f'"{config_id}" ist kein Name einer Robot-Config.')
    path = ROOTS[root] / name
    if not path.is_file():
        raise FileNotFoundError(f'{config_id} gibt es in {spheres_env.host_path(ROOTS[root])} nicht.')
    return path


def _config_id(root: str, path: Path) -> str:
    return f'{root}:{path.name}' if root else path.name


def _kinematics(document: Any, name: str) -> dict:
    kinematics = document.get('robot_cfg', {}) if isinstance(document, dict) else None
    kinematics = kinematics.get('kinematics') if isinstance(kinematics, dict) else None
    if not isinstance(kinematics, dict):
        raise ConfigError(f'{name} hat kein robot_cfg: kinematics: - keine Robot-Config für cuRobo.')
    return kinematics


def _join(base: Any, reference: str) -> Path:
    """cuRobo's join_path(base, reference) - os.path.join('/', base + '/', reference), so a relative
    base counts from / and an absolute reference stays as it is - as reachable here."""
    joined = os.path.join(os.sep, f'{base}{os.sep}', reference)
    return Path(os.path.normpath(spheres_env.from_named_path(joined)))


def _sphere_path(reference: str, kinematics: dict) -> Path:
    return _join(kinematics.get('external_robot_configs_path') or CONFIGS_DIR, reference)


def _sphere_file(reference: str, kinematics: dict, name: str) -> Path:
    """The sphere file a config names - here only reachable in one of the robot config directories."""
    path = _sphere_path(reference, kinematics)
    if not any(path.is_relative_to(root) for root in ROOTS.values()):
        raise ConfigError(
            f'Die Sphärendatei von {name} ({reference}) liegt außerhalb der Robot-Config-Ordner '
            f'und ist hier nicht erreichbar: {path}')
    if not path.is_file():
        raise ConfigError(
            f'Die Sphärendatei von {name} gibt es nicht: {spheres_env.host_path(path)} '
            f'(collision_spheres: "{reference}" - cuRobo sucht relativ zu '
            f'{kinematics.get("external_robot_configs_path") or "seinem robot-Config-Ordner"}).')
    return path


def _asset(reference: Any, what: str, kinematics: dict, name: str) -> str:
    """A path below cuRobo's assets directory as cuRobo's join_path finds it - for the page,
    relative to the assets directory."""
    if not isinstance(reference, str) or not reference:
        raise ConfigError(f'{name} nennt keinen {what}.')
    path = _join(kinematics.get('external_asset_path') or ASSETS_DIR, reference)
    if not path.is_relative_to(ASSETS_DIR):
        raise ConfigError(
            f'{what} von {name} ({reference}) liegt außerhalb von '
            f'{spheres_env.host_path(ASSETS_DIR)} und ist hier nicht erreichbar.')
    return path.relative_to(ASSETS_DIR).as_posix()


def _normalize(raw: Any, where: str) -> dict[str, list[dict[str, Any]]]:
    """collision_spheres as {link: [{'center': [x, y, z], 'radius': r}]} with floats - or the
    reason why it is not."""
    if raw is None:
        return {}
    if not isinstance(raw, dict):
        raise ConfigError(f'collision_spheres in {where} ist keine Zuordnung Glied → Sphären.')
    if len(raw) > MAX_LINKS:
        raise ConfigError(f'collision_spheres in {where}: mehr als {MAX_LINKS} Glieder.')
    result = {}
    total = 0
    for link, items in raw.items():
        if not isinstance(link, str) or not link:
            raise ConfigError(f'collision_spheres in {where}: Gliednamen müssen Text sein ({link!r}).')
        items = items if items is not None else []
        if not isinstance(items, list):
            raise ConfigError(f'collision_spheres in {where}: {link} ist keine Liste von Sphären.')
        spheres = []
        for i, item in enumerate(items):
            try:
                center = [float(v) for v in item['center']]
                radius = float(item['radius'])
            except (KeyError, TypeError, ValueError):
                center, radius = [], float('nan')
            if len(center) != 3 or not all(map(_finite, center + [radius])):
                raise ConfigError(
                    f'collision_spheres in {where}: Sphäre {i} von {link} braucht center: [x, y, z] '
                    f'und radius als Zahlen.')
            spheres.append({'center': center, 'radius': radius})
        total += len(spheres)
        result[link] = spheres
    if total > MAX_SPHERES:
        raise ConfigError(f'collision_spheres in {where}: mehr als {MAX_SPHERES} Sphären.')
    return result


def _finite(value: float) -> bool:
    return isinstance(value, float) and value == value and abs(value) != float('inf')


def _version(*contents: bytes) -> str:
    """What the page loaded: a save is refused once either file has changed since."""
    digest = hashlib.sha256()
    for content in contents:
        digest.update(len(content).to_bytes(8, 'little'))
        digest.update(content)
    return digest.hexdigest()[:16]


def _read(config_id: str) -> dict:
    """A config with its sphere source: the files as they are now."""
    path = _config_file(config_id)
    content = path.read_bytes()
    try:
        document = yaml.safe_load(content)
    except yaml.YAMLError as e:
        raise ConfigError(f'{config_id} ist kein gültiges YAML: {e}') from None
    kinematics = _kinematics(document, config_id)
    reference = kinematics.get('collision_spheres')
    if isinstance(reference, str):
        sphere_path = _sphere_file(reference, kinematics, config_id)
        sphere_content = sphere_path.read_bytes()
        try:
            sphere_document = yaml.safe_load(sphere_content)
        except yaml.YAMLError as e:
            raise ConfigError(f'{label(sphere_path)} ist kein gültiges YAML: {e}') from None
        if not isinstance(sphere_document, dict) or 'collision_spheres' not in sphere_document:
            raise ConfigError(f'{label(sphere_path)} hat kein collision_spheres:.')
        source = {'kind': 'file', 'path': sphere_path, 'key_path': FILE_PATH}
        raw = sphere_document['collision_spheres']
        version = _version(content, sphere_content)
    else:
        source = {'kind': 'inline', 'path': path, 'key_path': INLINE_PATH}
        raw = reference
        version = _version(content)
    return {
        'path': path,
        'kinematics': kinematics,
        'source': source,
        'spheres': _normalize(raw, label(source['path'])),
        'version': version,
    }


def _robot_configs() -> list[tuple[str, Path]]:
    """(root, file) of every YAML file directly in the robot config directories."""
    if not CONFIGS_DIR.is_dir():
        raise FileNotFoundError(
            f'{spheres_env.host_path(CONFIGS_DIR)} gibt es nicht - CUROBO_CONTENT_DIR in .env prüfen.')
    return [
        (root, path)
        for root, directory in ROOTS.items() if directory.is_dir()
        for path in sorted(directory.iterdir())
        if path.is_file() and path.suffix in CONFIG_SUFFIXES and not path.name.startswith('.')
    ]


def _sphere_reference(path: Path) -> Path | None:
    """The sphere file a config file names, if any."""
    try:
        kinematics = _kinematics(yaml.safe_load(path.read_bytes()), path.name)
    except (ConfigError, yaml.YAMLError, OSError):
        return None
    reference = kinematics.get('collision_spheres')
    return _sphere_path(reference, kinematics) if isinstance(reference, str) else None


def list_configs() -> dict:
    """Every robot config of both directories, with what the selection needs to show."""
    configs = []
    for root, path in _robot_configs():
        try:
            document = yaml.safe_load(path.read_bytes())
        except yaml.YAMLError:
            document = None
        if not isinstance(document, dict) or 'robot_cfg' not in document:
            continue  # not a robot config: a sphere file next to the configs
        entry = {'id': _config_id(root, path), 'name': path.name, 'root': root or 'curobo'}
        try:
            config = _read(entry['id'])
            entry.update(
                sphere_file=(label(config['source']['path']) if config['source']['kind'] == 'file' else None),
                spheres=sum(len(s) for s in config['spheres'].values()),
                collision_links=len(config['kinematics'].get('collision_link_names') or []),
            )
        except (ConfigError, OSError) as e:
            entry['error'] = str(e)
        configs.append(entry)
    return {
        'roots': [
            {'id': 'curobo', 'label': 'cuRobo', 'path': spheres_env.host_path(CONFIGS_DIR)},
            {'id': 'graspsim', 'label': 'graspsim', 'path': spheres_env.host_path(spheres_env.GRASPSIM_CONFIGS_DIR)},
        ],
        'configs': configs,
    }


def _names(value: Any) -> list[str]:
    return [str(v) for v in value] if isinstance(value, list) else []


def _numbers(value: Any) -> dict[str, float]:
    if not isinstance(value, dict):
        return {}
    return {str(k): float(v) for k, v in value.items() if isinstance(v, (int, float))}


def load_config(config_id: str) -> dict:
    """One config for the sphere editor: where its URDF is, what of its kinematics the view and the
    self-collision check need, its spheres per link, and where they are saved."""
    config = _read(config_id)
    kinematics = config['kinematics']
    source = config['source']
    urdf = _asset(kinematics.get('urdf_path'), 'URDF (urdf_path)', kinematics, config_id)
    if not (ASSETS_DIR / urdf).is_file():
        raise ConfigError(f'Das URDF von {config_id} gibt es nicht: {spheres_env.host_path(ASSETS_DIR / urdf)}')
    asset_root = kinematics.get('asset_root_path') or ''
    asset_root = (_asset(asset_root, 'asset_root_path', kinematics, config_id) if asset_root
                  else os.path.dirname(urdf))

    shared_with = []
    if source['kind'] == 'file':
        shared_with = [
            _config_id(root, path) for root, path in _robot_configs()
            if path != config['path'] and _sphere_reference(path) == source['path']
        ]

    buffer = kinematics.get('collision_sphere_buffer')
    buffer = buffer if isinstance(buffer, (int, float, dict)) else 0.0
    cspace = kinematics.get('cspace') if isinstance(kinematics.get('cspace'), dict) else {}
    ignore = kinematics.get('self_collision_ignore')
    extra_links = kinematics.get('extra_links')
    return {
        'id': config_id,
        'path': spheres_env.host_path(config['path']),
        'urdf': urdf,
        'asset_root': asset_root,
        'base_link': kinematics.get('base_link'),
        'ee_link': kinematics.get('ee_link'),
        'collision_link_names': _names(kinematics.get('collision_link_names')),
        'collision_sphere_buffer': (_numbers(buffer) if isinstance(buffer, dict) else float(buffer)),
        'self_collision_ignore': ({str(k): _names(v) for k, v in ignore.items()}
                                  if isinstance(ignore, dict) else {}),
        'self_collision_buffer': _numbers(kinematics.get('self_collision_buffer')),
        'extra_links': extra_links if isinstance(extra_links, dict) else {},
        'extra_collision_spheres': _numbers(kinematics.get('extra_collision_spheres')),
        'lock_joints': _numbers(kinematics.get('lock_joints')),
        'cspace': {
            'joint_names': _names(cspace.get('joint_names')),
            'retract_config': [float(v) for v in cspace.get('retract_config') or []
                               if isinstance(v, (int, float))],
        },
        'spheres': config['spheres'],
        'source': {
            'kind': source['kind'],
            'file': label(source['path']),
            'path': spheres_env.host_path(source['path']),
            'shared_with': shared_with,
        },
        'version': config['version'],
    }


def _backup(path: Path, content: bytes) -> Path:
    """A copy of `path` as it was before this save, under the backup directory by where it lives
    plus the time: backups/curobo/spheres/franka_mesh.20261009-143012.yml,
    backups/graspsim/franka_mesh.20261009-143012.yml."""
    root, directory = next((r or 'curobo', d) for r, d in ROOTS.items() if path.is_relative_to(d))
    relative = path.relative_to(directory)
    folder = spheres_env.BACKUP_DIR / root / relative.parent
    folder.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime('%Y%m%d-%H%M%S')
    backup = folder / f'{relative.stem}.{stamp}{relative.suffix}'
    n = 1
    while backup.exists():
        backup = folder / f'{relative.stem}.{stamp}-{n}{relative.suffix}'
        n += 1
    backup.write_bytes(content)
    return backup


def _write(path: Path, text: str) -> None:
    """Replaces the file in one step (a write cut short leaves the old file, not half a new one),
    with the old file's permissions."""
    mode = stat.S_IMODE(path.stat().st_mode)
    temporary = path.with_name(f'.{path.name}.{os.getpid()}.tmp')
    try:
        with open(temporary, 'w', encoding='utf-8', newline='') as f:
            f.write(text)
        os.chmod(temporary, mode)
        os.replace(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()


def save_spheres(config_id: str, version: str, spheres: Any) -> dict:
    """Writes `spheres` where the config keeps its spheres, if neither file changed since the page
    loaded `version`."""
    spheres = _normalize(spheres, 'der Anfrage')
    with _save_lock:
        config = _read(config_id)
        if config['version'] != version:
            raise Conflict(
                f'{config_id} oder seine Sphärendatei wurde geändert, seit der Editor sie geladen hat. '
                f'Neu laden - die Änderungen hier gehen dabei verloren.')
        source = config['source']
        path = source['path']
        content = path.read_bytes()
        old_text = content.decode('utf-8')
        new_text = sphere_yaml.replace_spheres(old_text, source['key_path'], config['spheres'], spheres)
        if new_text == old_text:
            return {
                'message': f'{label(path)}: keine Änderungen',
                'version': config['version'],
                'path': spheres_env.host_path(path),
                'backup': None,
            }
        sphere_yaml.check(old_text, new_text, source['key_path'], spheres)
        backup = _backup(path, content)
        _write(path, new_text)
        saved = _read(config_id)
    return {
        'message': f'{label(path)} gespeichert',
        'version': saved['version'],
        'path': spheres_env.host_path(path),
        'backup': backup.relative_to(spheres_env.BACKUP_DIR).as_posix(),
    }
