#!/usr/bin/env python3
"""Hand a calibration capture to the RegistrationPipeline: SAM-6D registration, then Isaac Sim.

The pipeline lives outside this repo (~/Registration and ~/OptiSim/isaacsim, run by
~/RegistrationPipeline/compose.yaml) and nothing here changes it. It reads one scene as
/scenes/scene_<NNNN>/, which holds the same files a replay writes into captures/<run>/:

    cam_*.png, depth_*.png, [0-9]*.json   DataLoader.create_run_dir globs these and ZIPS THE THREE
                                          SORTED LISTS - so they have to pair up by index exactly
    metadata.json                         'labels': the objects to register

So a capture is exported by copying it to <scenes>/scene_<NNNN> under a number of its own, which
captures/<run>/registration.json remembers, so a rerun reuses it. The results come back as

    <runs>/scene_<N>/outputs/poses.json        registration: per object T_BO_final, fitness, RMSE
    <scenes>/scene_<NNNN>/synth/scene.yaml     simulation: how far each object moved once physics
                                               settled it (T_drift) - a pose that is off by a few
                                               millimetres into the table or another object drifts

and from the simulation's poses, for the Grasp Sampler and graspsim (write_real_scene):

    <share>/real_scenes/scene_<k>/scene.yaml   the picked objects at T_sim, scene_sampler form
    <share>/real_scenes/scene_<k>/registration_poses.yaml   synth/scene.yaml as it is (T_pre,
                                               T_center for graspsim's pendant export)

graspsim's pendant export of scene_<k> can be copied back into the capture (copy_into_capture),
which registration.json names by real_scene_index - there "Greifpose anfahren" offers it.

Note the two spellings: scenes are scene_{index:04d}, runs are scene_{index} (main.py's own).

No rclpy, no FastAPI, no docker in here - registration_api.py does those - so this runs under plain
pytest (test/test_registration.py).
"""
import json
import math
import os
import re
import shutil
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from data_acquisition.calib_session import own_like, write_json_atomic
import yaml

INFO_NAME = 'registration.json'
LOG_NAME = 'registration.log'
METADATA_NAME = 'metadata.json'

# DataLoader.create_run_dir's globs, verbatim. Anything else in the folder is ignored by it.
RGB_GLOB = 'cam_*.png'
DEPTH_GLOB = 'depth_*.png'
POSE_GLOB = '[0-9]*.json'
# Copied into the scene folder besides those three: the labels, and the trajectory for reference.
EXTRA_FILES = (METADATA_NAME, 'trajectory.json')

# main.py picks a deterministic subset of 30 views out of the capture.
RECOMMENDED_VIEWS = 30
# DataLoader hard-codes depth_scale 0.1 (raw depth * 0.1 = mm), i.e. one depth unit is 0.1 mm -
# the D405's default. A capture from a camera with another unit (a D435: 1 mm) registers at a
# tenth of the real distance.
PIPELINE_DEPTH_SCALE_M = 0.0001

_INDEX_RE = re.compile(r'(\d+)')


def scene_name(index: int) -> str:
    """The scene folder name, as main.py builds it: scene_{index:04d}."""
    return f'scene_{index:04d}'


def run_name(index: int) -> str:
    """The pipeline's run folder name under Runs/, as main.py builds it: scene_{index}."""
    return f'scene_{index}'


def capture_dir(captures: Path, run: str) -> Path:
    """captures/<run>, refusing anything that is not one plain folder name inside it."""
    if not run or run != Path(run).name or run.startswith('.'):
        raise ValueError(f'Ungültiger Aufnahme-Ordner: {run!r}')
    path = captures / run
    if not path.is_dir():
        raise ValueError(f'Aufnahme {run} gibt es nicht.')
    return path


def _indices(paths: List[Path]) -> List[Optional[int]]:
    """The pose index in each file name (its last number), in the order given."""
    out = []
    for p in paths:
        numbers = _INDEX_RE.findall(p.stem)
        out.append(int(numbers[-1]) if numbers else None)
    return out


def view_files(run_dir: Path) -> Dict[str, List[Path]]:
    """The three lists exactly as DataLoader sees them: globbed, then sorted by name."""
    return {
        'rgb': sorted(run_dir.glob(RGB_GLOB)),
        'depth': sorted(run_dir.glob(DEPTH_GLOB)),
        'pose': sorted(run_dir.glob(POSE_GLOB)),
    }


def read_labels(run_dir: Path) -> Optional[List[str]]:
    """metadata.json's 'labels', or None without a readable one."""
    try:
        data = json.loads((run_dir / METADATA_NAME).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
    labels = data.get('labels') if isinstance(data, dict) else None
    if not isinstance(labels, list):
        return None
    return [str(label) for label in labels]


def _depth_scale(pose_file: Path) -> Optional[float]:
    try:
        data = json.loads(pose_file.read_text(encoding='utf-8'))
        value = data['image']['depth_scale_m']
        return float(value) if value is not None else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


def check_capture(run_dir: Path, templates: Path, meshes: Path, drive_mounted: bool) -> Dict:
    """Whether the pipeline can take this capture as it is.

    {'views', 'labels', 'problems', 'warnings'}: any problem blocks the start, warnings do not.
    """
    problems: List[str] = []
    warnings: List[str] = []
    files = view_files(run_dir)
    counts = {kind: len(paths) for kind, paths in files.items()}
    views = counts['rgb']

    if not views:
        problems.append('Keine Fotos (cam_*.png) in der Aufnahme.')
    elif len(set(counts.values())) != 1:
        problems.append(
            f'Fotos, Tiefenbilder und Pose-JSONs passen nicht zusammen ({counts["rgb"]} / '
            f'{counts["depth"]} / {counts["pose"]}). Die Pipeline paart sie der Reihe nach - '
            'eine fehlende Datei verschiebt alle folgenden Posen.')
    else:
        lists = {kind: _indices(paths) for kind, paths in files.items()}
        if None in lists['rgb'] or None in lists['depth'] or None in lists['pose']:
            problems.append('Ein Dateiname ohne Posennummer (cam_/depth_/<Zahl>.json).')
        elif not lists['rgb'] == lists['depth'] == lists['pose']:
            problems.append(
                'Fotos, Tiefenbilder und Pose-JSONs ergeben sortiert nicht dieselbe '
                'Posenreihenfolge - die Pipeline würde falsche Paare bilden.')
        elif views < RECOMMENDED_VIEWS:
            warnings.append(
                f'Nur {views} Posen - die Pipeline wählt {RECOMMENDED_VIEWS} Ansichten aus.')

    if files['pose']:
        scale = _depth_scale(files['pose'][0])
        if scale is not None and not math.isclose(scale, PIPELINE_DEPTH_SCALE_M, rel_tol=1e-3):
            warnings.append(
                f'Tiefeneinheit der Aufnahme {scale * 1000:g} mm, die Pipeline rechnet mit '
                f'{PIPELINE_DEPTH_SCALE_M * 1000:g} mm (D405) - Abstände wären falsch skaliert.')

    labels = read_labels(run_dir)
    if labels is None:
        problems.append('Keine metadata.json mit Objekten - vor „Start + Fotos“ '
                        '„Objekte wählen“.')
        labels = []
    elif not labels:
        problems.append('metadata.json nennt keine Objekte.')

    no_templates = [x for x in labels if not _has_entries(templates / x / 'templates')]
    if no_templates:
        problems.append(f'Keine Templates in {templates} für: {", ".join(no_templates)}')
    if not drive_mounted:
        problems.append(f'Laufwerk nicht eingehängt: {meshes.parent} liegt auf der Systemplatte.')
    else:
        no_mesh = [x for x in labels if not (meshes / x / 'scaled_mesh.obj').is_file()]
        if no_mesh:
            problems.append(f'Kein scaled_mesh.obj in {meshes} für: {", ".join(no_mesh)}')
    return {'views': views, 'labels': labels, 'problems': problems, 'warnings': warnings}


def _has_entries(path: Path) -> bool:
    try:
        return path.is_dir() and any(path.iterdir())
    except OSError:
        return False


def load_info(run_dir: Path) -> Dict:
    """captures/<run>/registration.json, {} if there is none yet."""
    try:
        data = json.loads((run_dir / INFO_NAME).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def save_info(run_dir: Path, info: Dict, owner_root: Path) -> None:
    write_json_atomic(run_dir / INFO_NAME, info, owner_root)


def assign_index(run_dir: Path, scenes: Path, runs: Path, first: int) -> int:
    """The capture's scene number: the one it had before, else the lowest free one from `first`.

    Free means neither <scenes>/scene_<NNNN> nor <runs>/scene_<N> exists, so a number never lands
    on a scene of another source (the GraspIt scenes are numbered from 0) or on an old result.
    """
    index = load_info(run_dir).get('scene_index')
    if isinstance(index, int) and index >= 0:
        return index
    index = first
    while (scenes / scene_name(index)).exists() or (runs / run_name(index)).exists():
        index += 1
    return index


def export_scene(run_dir: Path, scene_dir: Path, owner_root: Path) -> int:
    """Make scene_dir hold exactly the capture's view files and labels. Returns the files copied.

    Unchanged files (same size and mtime) are skipped, so a rerun copies nothing. View files in
    scene_dir that the capture no longer has are deleted - DataLoader would pair them up too.
    Subfolders (the simulation's synth/) are left alone.
    """
    scene_dir.mkdir(parents=True, exist_ok=True)
    own_like(scene_dir, owner_root)
    wanted = {}
    for paths in view_files(run_dir).values():
        for p in paths:
            wanted[p.name] = p
    for name in EXTRA_FILES:
        if (run_dir / name).is_file():
            wanted[name] = run_dir / name

    for glob in (RGB_GLOB, DEPTH_GLOB, POSE_GLOB) + EXTRA_FILES:
        for stale in scene_dir.glob(glob):
            if stale.is_file() and stale.name not in wanted:
                stale.unlink()

    copied = 0
    for name, source in sorted(wanted.items()):
        target = scene_dir / name
        src = source.stat()
        try:
            dst = target.stat()
            if dst.st_size == src.st_size and int(dst.st_mtime) == int(src.st_mtime):
                continue
        except FileNotFoundError:
            pass
        shutil.copy2(source, target)
        own_like(target, owner_root)
        copied += 1
    return copied


def read_poses(runs: Path, index: int) -> Optional[List[Dict]]:
    """The registration result: [{'name', 'fitness', 'rmse_mm'}], None before there is one.

    main.py stores open3d's inlier_rmse_m under the key 'RMSE_mm', so that value is in METRES
    (0.003 = 3 mm). An 'RMSE_m' key, should it appear, is taken as metres as well.
    """
    path = runs / run_name(index) / 'outputs' / 'poses.json'
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
    objects = data.get('objects') if isinstance(data, dict) else None
    if not isinstance(objects, dict):
        return None
    out = []
    for name, entry in sorted(objects.items()):
        entry = entry if isinstance(entry, dict) else {}
        rmse_m = entry.get('RMSE_m', entry.get('RMSE_mm'))
        out.append({
            'name': name,
            'fitness': _number(entry.get('fitness')),
            'rmse_mm': None if _number(rmse_m) is None else _number(rmse_m) * 1000.0,
        })
    return out


def read_drift(scene_dir: Path) -> Optional[Dict[str, Dict]]:
    """The simulation's drift per object: {name: {'translation_mm', 'rotation_deg'}}, or None.

    From synth/scene.yaml, which the simulation writes after letting the registered objects fall
    under physics: T_pre is the registered pose, T_sim the settled one. Computed from those two the
    way the simulation's own log does (scene_sampler Pose.diff): the distance between the
    positions, and the angle of the rotation between them.

    Not from the file's T_drift: Pose.from_rotation hands a wxyz quaternion to a constructor that
    takes xyzw, so every pose it builds - T_drift included - has a scrambled rotation (a 0.5 degree
    drift reads as 180 degrees there).
    """
    try:
        data = yaml.safe_load((scene_dir / 'synth' / 'scene.yaml').read_text(encoding='utf-8'))
    except (OSError, ValueError, yaml.YAMLError):
        # Missing, unreadable, or written with python object tags: then there is no drift to show.
        return None
    if not isinstance(data, dict):
        return None
    out = {}
    for name, entry in data.items():
        if not isinstance(entry, dict):
            continue
        pre, sim = entry.get('T_pre'), entry.get('T_sim')
        if not isinstance(pre, dict) or not isinstance(sim, dict):
            continue  # T_center and anything else that is not an object
        name = str(name).rsplit('/', 1)[-1]
        out[name] = {
            'translation_mm': _distance_mm(pre.get('translation'), sim.get('translation')),
            'rotation_deg': _angle_deg(pre.get('quat_xyzw'), sim.get('quat_xyzw')),
        }
    return out


# --- the registered scene for the sampler and graspsim (<share>/real_scenes/scene_<k>) -----------
#
# After a run, the simulation's poses become a scene.yaml in the scene_sampler's form (as in
# scenes_test/scene_1), so that the Grasp Sampler and graspsim read it like any other scene:
#
#   T_sim.translation -> position, T_sim.quat_xyzw -> orientation AS IT STANDS (the values are
#   w, x, y, z in spite of the key - what scene.yaml expects), scale 0.001 (the scans are in mm).
#   T_sim is where the object lies still on the table in the simulation; sampler and graspsim work
#   in that pose.
#
# Next to it registration_poses.yaml, the simulation's synth/scene.yaml as it is: graspsim's pendant
# export takes T_pre and T_center from there (T_base_grasp = Trans(-T_center) . T_pre . T_sim^-1 .
# T_grasp_sim) and warns when the scene.yaml's pose is not that T_sim - so the scene.yaml's poses must
# not be edited afterwards. T_drift is not used anywhere.

SYNTH_POSES = Path('synth') / 'scene.yaml'
REAL_SCENE_FILE = 'scene.yaml'
# graspsim/pendant_export.py: REGISTRATION_FILE, read next to the scene.yaml.
REAL_POSES_FILE = 'registration_poses.yaml'
# The scan of an object in the share's realassets_scaled/<label>/ (the sampler and graspsim take its
# _simplified copy beside it themselves, with "Objekt-Meshes: vereinfacht").
REAL_MESH = 'scaled_mesh.usd'
REAL_SCALE = (0.001, 0.001, 0.001)
# The tables the simulation draws from, as sampler and graspsim see them: <name>/<name>.usd.
REAL_TABLES = Path('/share/assets')
# The scene_sampler's table entry, with the table of a run that does not name its own.
REAL_TABLE = {
    'file_path': '/share/assets/table/table.usd',
    'name': 'table',
    'orientation': [0.0, 0.0, 0.0, 0.0],
    'position': [0.0, 0.0, 0.0],
    'scale': [0.01, 0.01, 0.01],
}
# T_center's height with REAL_TABLE: its top (0.8266 m) and the 5-10 mm the objects are dropped from.
REAL_TABLE_CENTER_Z = (0.82, 0.85)
GRASPS_GLOB = 'grasps*.hdf5'


def real_scene_name(index: int) -> str:
    """The folder under real_scenes: scene_<k>, numbered from 0 like the scene_sampler's."""
    return f'scene_{index}'


def assign_real_scene(info: Dict, real_scenes: Path) -> int:
    """The capture's folder number under real_scenes.

    The one it had before - a rerun rewrites its own folder - unless grasps were sampled in there
    since: those belong to the old poses, so the new ones get a folder of their own. Otherwise the
    lowest free number from 0.
    """
    index = info.get('real_scene_index')
    if isinstance(index, int) and index >= 0:
        folder = real_scenes / real_scene_name(index)
        if not any(folder.glob(GRASPS_GLOB)):
            return index
    index = 0
    while (real_scenes / real_scene_name(index)).exists():
        index += 1
    return index


def real_scene_index(name: str) -> Optional[int]:
    """scene_<k> -> k, None for any other folder name."""
    match = re.fullmatch(r'scene_(\d+)', str(name or ''))
    return int(match.group(1)) if match else None


def capture_of_real_scene(captures: Path, index: int) -> Optional[Path]:
    """The capture folder registered as real_scenes/scene_<index> (its registration.json's
    real_scene_index), None if there is none. Should two claim it - the folder deleted and the
    number given out again - the one registered last."""
    best, best_key = None, None
    try:
        runs = [p for p in Path(captures).iterdir() if p.is_dir()]
    except OSError:
        return None
    for run_dir in runs:
        info = load_info(run_dir)
        value = info.get('real_scene_index')
        if isinstance(value, bool) or value != index:
            continue
        key = (str(info.get('finished') or info.get('started') or ''), run_dir.name)
        if best_key is None or key > best_key:
            best, best_key = run_dir, key
    return best


def copy_into_capture(source: Path, run_dir: Path, owner_root: Path) -> Path:
    """`source` (graspsim's pendant export of the capture's real scene) into captures/<run>/ under
    its own name, replacing a copy from an earlier export; given to the owner of `owner_root`."""
    target = Path(run_dir) / Path(source).name
    tmp = target.with_name(f'.{target.name}.tmp')
    try:
        shutil.copyfile(source, tmp)
        os.chmod(tmp, 0o644)
        os.replace(tmp, target)
    finally:
        if tmp.exists():
            tmp.unlink()
    own_like(target, owner_root)
    return target


def _registered(poses) -> Dict[str, Dict]:
    """The synth file's objects by label: entries with a T_sim (not T_center)."""
    if not isinstance(poses, dict):
        raise ValueError('synth/scene.yaml ist keine Zuordnung')
    out = {}
    for key, entry in poses.items():
        if key != 'T_center' and isinstance(entry, dict) and isinstance(entry.get('T_sim'), dict):
            out[str(key).rsplit('/', 1)[-1]] = entry
    return out


def _real_table(centre, tables: Path) -> Tuple[Dict, Optional[str]]:
    """The scene.yaml's table: (entry, warning). The simulation puts the objects onto a table drawn at
    random (since 2026-12-11) and names it in T_center's "table"; the poses' height is that table's.
    Without a name - an older run - REAL_TABLE, with a warning where the height is another table's."""
    centre = centre if isinstance(centre, dict) else {}
    table = dict(REAL_TABLE)
    name = centre.get('table')
    if name is not None:
        usd = tables / str(name) / f'{name}.usd'
        if re.fullmatch(r'[A-Za-z0-9_-]+', str(name)) and usd.is_file():
            return {**table, 'file_path': str(usd)}, None
        return table, (f'Tisch {name} der Simulation fehlt unter {tables} - in der scene.yaml steht '
                       'table.usd, die Höhe der Objekte passt nicht dazu')
    try:
        z = float(centre['translation'][2])
    except (KeyError, IndexError, TypeError, ValueError):
        return table, None  # real_scene_doc warns about a missing T_center itself
    low, high = REAL_TABLE_CENTER_Z
    if low <= z <= high:
        return table, None
    return table, (f'die Simulation nennt ihren Tisch nicht, und die Objekte stehen auf {z:.2f} m statt '
                   'auf table.usd (0,83 m) - die Szene so nicht verwenden')


def real_scene_doc(poses, labels: Optional[List[str]], grasp_path: str, assets: Path,
                   tables: Path = REAL_TABLES) -> Tuple[Dict, List[str], List[str]]:
    """The scene.yaml for the registered objects: (doc, objects in it, warnings).

    `labels` are the objects picked for the capture (metadata.json), in that order; each one with a
    T_sim becomes object0, object1, ... - one without is left out with a warning. None (no readable
    metadata.json): every registered object, sorted by name.
    """
    registered = _registered(poses)
    if not registered:
        raise ValueError('synth/scene.yaml enthält kein Objekt mit T_sim')
    warnings = []
    if labels is None:
        names = sorted(registered)
    else:
        names = [label for label in labels if label in registered]
        missing = [label for label in labels if label not in registered]
        if missing:
            warnings.append(f'ohne registrierte Pose, nicht in der scene.yaml: {", ".join(missing)}')
        if not names:
            raise ValueError('keines der gewählten Objekte hat eine registrierte Pose')

    doc: Dict = {'grasp_path': grasp_path}
    for i, name in enumerate(names):
        t_sim = registered[name]['T_sim']
        position = [float(v) for v in t_sim.get('translation') or []]
        orientation = [float(v) for v in t_sim.get('quat_xyzw') or []]
        if len(position) != 3 or len(orientation) != 4:
            raise ValueError(f'{name}: T_sim ohne translation (3) und quat_xyzw (4)')
        mesh = assets / name / REAL_MESH
        if not mesh.is_file():
            warnings.append(f'{name}: {mesh} fehlt')
        doc[f'object{i}'] = {
            'file_path': str(mesh),
            'name': name,
            'orientation': orientation,
            'position': position,
            'scale': list(REAL_SCALE),
        }
    # The pendant export's own check (pendant_export.registration): T_center must be a pure
    # translation, its quat_xyzw exactly (0, 0, 0, 1).
    centre = poses.get('T_center') if isinstance(poses, dict) else None
    doc['table'], table_warning = _real_table(centre, tables)
    if table_warning:
        warnings.append(table_warning)
    quat = centre.get('quat_xyzw') if isinstance(centre, dict) else None
    try:
        quat = [float(v) for v in quat] if quat is not None else [0.0, 0.0, 0.0, 1.0]
        pure = len(quat) == 4 and max(abs(v - e) for v, e in zip(quat, (0, 0, 0, 1))) <= 1e-6
    except (TypeError, ValueError):
        pure = False
    if not isinstance(centre, dict) or len(centre.get('translation') or []) != 3:
        warnings.append('T_center fehlt - der Pendant-Export geht damit nicht')
    elif not pure:
        warnings.append(f'T_center ist keine reine Verschiebung ({quat}) - der Pendant-Export bricht ab')
    return doc, names, warnings


def _write_atomic(path: Path, text: str) -> None:
    tmp = path.with_name(f'.{path.name}.tmp')
    tmp.write_text(text, encoding='utf-8')
    os.chmod(tmp, 0o664)
    os.replace(tmp, path)


def write_real_scene(synth_file: Path, labels: Optional[List[str]], target: Path, assets: Path,
                     own) -> Dict:
    """scene.yaml and registration_poses.yaml into `target` (made if missing); `own(path)` gives each
    folder and file to the host user. Returns {'dir', 'objects', 'warnings'}."""
    text = synth_file.read_text(encoding='utf-8')
    poses = yaml.safe_load(text)
    doc, names, warnings = real_scene_doc(
        poses, labels, str(target / 'grasps.hdf5'), assets)
    for folder in (target.parent, target):
        if not folder.is_dir():
            folder.mkdir(parents=True, exist_ok=True)
            own(folder)
    # The scene_sampler's form: keys sorted, the lists of numbers inline - on ONE line each (no
    # wrapping), which the pendant export's small YAML reader needs.
    scene_text = yaml.safe_dump(doc, sort_keys=True, default_flow_style=None, width=float('inf'))
    _write_atomic(target / REAL_SCENE_FILE, scene_text)
    own(target / REAL_SCENE_FILE)
    _write_atomic(target / REAL_POSES_FILE, text)
    own(target / REAL_POSES_FILE)
    return {'dir': str(target), 'objects': names, 'warnings': warnings}


def _distance_mm(a, b) -> Optional[float]:
    try:
        if len(a) != 3 or len(b) != 3:
            return None
        return math.dist([float(v) for v in a], [float(v) for v in b]) * 1000.0
    except (TypeError, ValueError):
        return None


def _angle_deg(qa, qb) -> Optional[float]:
    """The angle of the rotation from qa to qb, in degrees; either quaternion sign is fine."""
    try:
        if len(qa) != 4 or len(qb) != 4:
            return None
        qa, qb = [float(v) for v in qa], [float(v) for v in qb]
        norm = math.sqrt(sum(v * v for v in qa)) * math.sqrt(sum(v * v for v in qb))
        dot = abs(sum(x * y for x, y in zip(qa, qb))) / norm
    except (TypeError, ValueError, ZeroDivisionError):
        return None
    return math.degrees(2.0 * math.acos(min(1.0, dot)))


def tail(path: Path, lines: int, max_bytes: int = 64 * 1024) -> List[str]:
    """The last `lines` lines of a text file, [] if it does not exist."""
    try:
        with open(path, 'rb') as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - max_bytes))
            text = f.read().decode('utf-8', errors='replace')
    except OSError:
        return []
    # Compose redraws progress lines with carriage returns; keep what the line ended up as.
    # split('\n'), not splitlines(): that would cut at every '\r' as well.
    rows = [row.rsplit('\r', 1)[-1] for row in text.split('\n')]
    return [row for row in rows if row.strip()][-lines:]


def now_iso() -> str:
    # With the offset: the container runs in UTC, the host does not; a bare time reads an hour off.
    return datetime.now(timezone.utc).astimezone().isoformat(timespec='seconds')


def _number(value) -> Optional[float]:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None
