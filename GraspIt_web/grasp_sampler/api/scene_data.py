"""Scenes, their geometry and their sampled grasps for the 3D view.

Everything is loaded with grasp_sampler's own code (get_scene_paths, Object, create_plane,
Gripper), so the browser shows the scene the sampler actually works on: same scene order, same
mesh files, same scaling and poses, same table plane, same gripper offset - only with lighter
meshes for display (_display_mesh).

Arrays travel as base64 of little-endian float32/uint32, which keeps a scene of a few hundred
thousand triangles at a few MB instead of tens of MB of JSON numbers.
"""

import base64
import contextlib
import io
import json
import os
import re
import threading
from functools import lru_cache
from pathlib import Path

import h5py
import numpy as np
import trimesh
from trimesh.sample import sample_surface

import mesh_detail
import sampler_env
import usd_mesh
from gripper import DEFAULT_GRIPPER, GRIPPERS, Gripper, grasp_filename, gripper_label, parse_key, variant_key  # noqa: F401 - server.py's too
from main import LOG_DIR, SKIP_TABLE_NAME
from object import Object
from sampler import CONTACT_SAMPLED, GRASP_FILENAMES, GraspSampler, smooth_normals
from utlis import create_plane, find_table_height, get_scene_paths, load_yaml

# The meshes here are loaded with Object too, a .usd with no .obj converted on the way: with pxr,
# as in a run - aspose-3d's .NET would end this whole server (usd_mesh.py).
usd_mesh.patch()

# Object colours, in object order. Fixed rather than Scene's random ones, so an object keeps its
# colour between page loads. Nothing green (the grasps are green, as in plot_grasps.py) and
# nothing close to the table plane's blue.
PALETTE = [
    '#F76707', '#7950F2', '#E64980', '#FAB005', '#4263EB',
    '#FA5252', '#BE4BDB', '#A0522D', '#868E96', '#1098AD',
]
PLANE_COLOR = '#00CCFF'
TABLE_COLOR = '#C9B79C'

# get_scene_paths prints its whole list. Silenced here, because the GUI asks for it every couple
# of seconds; the lock is there because redirect_stdout swaps the process-wide sys.stdout, and two
# overlapping swaps from two request threads would leave it pointing at a dead buffer.
_QUIET = threading.Lock()


def _b64(array, dtype) -> str:
    return base64.b64encode(np.ascontiguousarray(array, dtype=dtype).tobytes()).decode('ascii')


def _mesh(mesh) -> dict:
    return {'vertices': _b64(mesh.vertices, '<f4'), 'faces': _b64(mesh.faces, '<u4')}


def scene_paths(scenes_path_yml: str, indices: str) -> list[str]:
    """The scene.yaml files main.py would process for these two options, in its order - the
    directory taken as the sampler sees it (sampler_env.to_sampler_path).

    Raises ValueError for a relative or missing directory, and for an index string or a scene
    directory name main.py cannot handle.
    """
    if not os.path.isabs(scenes_path_yml):
        raise ValueError(f'Das Szenen-Verzeichnis muss ein absoluter Pfad sein, z. B. {sampler_env.default_scenes_dir()}')
    scenes_path_yml = sampler_env.to_sampler_path(scenes_path_yml)
    if not os.path.isdir(scenes_path_yml):
        visible = ', '.join(r['path'] if r['path'] == r['host'] else f"{r['path']} (= {r['host']})"
                            for r in sampler_env.visible_roots())
        raise ValueError(f'{scenes_path_yml} gibt es nicht. Mit Docker sichtbar: {visible} - siehe .env.')
    with _QUIET, contextlib.redirect_stdout(io.StringIO()):
        return get_scene_paths(scenes_path_yml, indices)


@lru_cache(maxsize=1024)
def _table_name(path: str, mtime: float) -> str:
    return (load_yaml(path).get('table') or {}).get('name', '')


# A variant's grasps file (gripper.grasp_filename): grasps_hand_e_finger20mm.hdf5 -> its key
_VARIANT_FILE = re.compile(r'^grasps_(\w+_finger-?\d+mm)\.hdf5$')


def scene_entry(path: str, status: str | None, gripper: str = DEFAULT_GRIPPER) -> dict:
    """A scene of the list: its run status, and when the grasps of `gripper` (or of its variant
    with longer fingers) were written (or null) - and, by gripper, which grasps files it has: the
    grippers' and the variants' it has."""
    scene_dir = os.path.dirname(path)
    keys = list(GRASP_FILENAMES)
    try:
        keys += sorted(m[1] for m in map(_VARIANT_FILE.match, os.listdir(scene_dir)) if m and m[1] not in keys)
    except OSError:
        pass
    if gripper not in keys:
        keys.append(gripper)
    mtimes = {}
    for key in keys:
        try:
            parse_key(key)
        except ValueError:
            continue
        name = os.path.join(scene_dir, grasp_filename(key))
        mtimes[key] = os.path.getmtime(name) if os.path.exists(name) else None
    entry = {
        'path': path,
        'name': os.path.basename(scene_dir),
        'grasps_mtime': mtimes[gripper],
        'grasps_by_gripper': mtimes,
        'status': status,
        'skipped_table': False,
    }
    try:
        entry['skipped_table'] = _table_name(path, os.path.getmtime(path)) == SKIP_TABLE_NAME
    except Exception:  # an unreadable YAML shows up when the scene is opened, not in the list
        pass
    return entry


def scene_log(path: str) -> str | None:
    """main.py writes each scene's output to logs/<scene directory name>.log."""
    log_path = sampler_env.WORK_DIR / LOG_DIR / f'{os.path.basename(os.path.dirname(path))}.log'
    if not log_path.is_file():
        return None
    with open(log_path, 'rb') as f:
        f.seek(max(0, log_path.stat().st_size - 256_000))
        return f.read().decode('utf-8', errors='replace')


def check_scene_path(path: str) -> str:
    if os.path.basename(path) != 'scene.yaml' or not os.path.isfile(path):
        raise FileNotFoundError(f'Keine scene.yaml: {path}')
    return path


def scene_geometry(path: str, detail: str = mesh_detail.FULL) -> dict:
    """`detail`: the meshes as main.py's --mesh_detail picks them - simplified copies only where
    they exist already (a run makes missing ones, this never does)."""
    check_scene_path(path)
    path = os.path.realpath(path)
    return _geometry(path, *_scene_key(path, detail))


def _scene_key(path: str, detail: str) -> tuple:
    """What the cached meshes of a scene depend on: its scene.yaml, the mesh variant, and which
    mesh file each object takes now and when it was written - a simplified copy made after the
    scene was first shown counts from then on."""
    config = load_yaml(path)
    mesh_detail.apply(config, detail)
    files = []
    for key, value in config.items():
        if key.startswith('object') and isinstance(value, dict):
            file_path = str(value.get('file_path', ''))
            root = os.path.splitext(file_path)[0]
            # Any of the files Object._load_mesh may take
            stamps = [os.path.getmtime(root + ext) for ext in mesh_detail.MESH_EXTENSIONS if os.path.isfile(root + ext)]
            files.append((file_path, max(stamps, default=None)))
    return os.path.getmtime(path), detail, tuple(files)


# One scene's full meshes at a time: a single asset can be a 1 GB OBJ.
@lru_cache(maxsize=1)
def _scene_objects(path: str, mtime: float, detail: str, files: tuple) -> tuple[list[Object], frozenset]:
    """The scene's objects, and the names of those loaded from their simplified copy (the
    arguments after `path`: _scene_key)."""
    # Scene.from_dict's object loop, without its table: from_dict also loads the table mesh,
    # which the sampler neither shows nor collides with.
    config = load_yaml(path)
    simplified = mesh_detail.apply(config, detail)
    objects = [Object(**value) for key, value in config.items() if key.startswith('object')]
    return objects, frozenset(simplified)


@lru_cache(maxsize=8)
def _geometry(path: str, mtime: float, detail: str, files: tuple) -> dict:
    objects, simplified = _scene_objects(path, mtime, detail, files)
    if not objects:
        raise ValueError('Die Szene enthält keine Objekte.')
    # The table plane as Scene.__post_init__ builds it - computed directly, because Scene would
    # also build a collision manager over every full mesh just to be shown here.
    bounds = np.array([
        np.min([obj.mesh.bounds[0] for obj in objects], axis=0),
        np.max([obj.mesh.bounds[1] for obj in objects], axis=0),
    ])
    table_height = find_table_height([obj.mesh.bounds[0][2] for obj in objects], _table_top(path, mtime))
    plane = create_plane(bounds, table_height)
    shown = [_display_mesh(obj.mesh) for obj in objects]
    return {
        'objects': [
            {'name': obj.name, 'color': PALETTE[i % len(PALETTE)], 'simplified': obj.name in simplified,
             'faces_total': len(obj.mesh.faces), 'faces_shown': len(mesh.faces), **_mesh(mesh)}
            for i, (obj, mesh) in enumerate(zip(objects, shown))
        ],
        'plane': {'color': PLANE_COLOR, **_mesh(plane)},
        'bounds': [np.minimum(bounds[0], plane.bounds[0]).tolist(), np.maximum(bounds[1], plane.bounds[1]).tolist()],
        'table_height': table_height,
        'table_name': (load_yaml(path).get('table') or {}).get('name', ''),
    }


def scene_table(path: str) -> dict:
    """The scene's table, which the sampler itself leaves out: loaded as Scene.from_dict loads it
    - its file at its scale, without a pose of its own, as demo_recorder places it in Isaac Sim
    too (scene_setup.py) - with its bounds, whose top is the table's surface."""
    check_scene_path(path)
    return _table(os.path.realpath(path), os.path.getmtime(path))


def _table_top(path: str, mtime: float) -> float | None:
    """The top of the scene's table mesh [m], as Scene takes it - None without a table that loads:
    the view shows the objects all the same."""
    try:
        return _table(path, mtime)['bounds'][1][2]
    except Exception:
        return None


@lru_cache(maxsize=4)
def _table(path: str, mtime: float) -> dict:
    value = load_yaml(path).get('table')
    if not isinstance(value, dict) or not value.get('file_path'):
        raise ValueError('Die Szene hat keinen Tisch (table mit file_path).')
    table = Object(name='table', file_path=value['file_path'], scale=value.get('scale'))
    return {
        'name': value.get('name', 'table'),
        'color': TABLE_COLOR,
        'bounds': table.mesh.bounds.tolist(),
        **_mesh(_display_mesh(table.mesh)),
    }


# The browser gets lighter meshes than the sampler uses - the sampler always works on the full
# ones. Assets here range up to 1 GB OBJ files, which no browser should be sent whole.
DISPLAY_FACES = 60_000          # aimed for per object
DISPLAY_FACES_MAX = 400_000     # never more per object: past that, a vertex grid takes over
DISPLAY_GRID = 500              # grid cells along the object's longest side


def _display_mesh(mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    """Merged first: many of these OBJ exports give every triangle its own vertices, which both
    bloats what is sent and makes decimation collapse whole parts. Then decimated - kept only if
    the object's extent survives it, otherwise the shape would be wrong. Whatever is still too big
    is snapped to a fine vertex grid, which keeps the shape at the cost of small detail."""
    shown = trimesh.Trimesh(vertices=mesh.vertices, faces=mesh.faces, process=False)
    shown.merge_vertices()
    if len(shown.faces) > DISPLAY_FACES:
        try:
            reduced = shown.simplify_quadric_decimation(face_count=DISPLAY_FACES)
            if np.allclose(reduced.extents, shown.extents, rtol=0.02, atol=1e-6):
                shown = reduced
        except Exception:   # e.g. fast_simplification missing: the merged mesh as it is
            pass
    if len(shown.faces) > DISPLAY_FACES_MAX:
        step = shown.extents.max() / DISPLAY_GRID
        shown.vertices = np.round(shown.vertices / step) * step
        shown.merge_vertices()
        shown.update_faces(shown.nondegenerate_faces())
        shown.remove_unreferenced_vertices()
    return shown


# ---- grasps ------------------------------------------------------------------------------------
#
# Both sources answer in the same shape, so the browser handles them alike:
#   source   'file' (the grasps file of a finished scene) or 'live' (found so far in the current run)
#   from     how many grasps the browser already has and this answer leaves out; 0 = everything
#   total    grasps in the source up to and including this answer
#   objects  object name -> base64 float32 poses (4x4, column-major, as THREE.Matrix4.fromArray
#            expects), the grasp pose of each pair only: its 180° flip about the approach axis
#            puts the Franka hand onto itself, so drawing both doubles the work for the same picture.
#   max_tilt how far off straight down the file's grasps may approach (sampler --max_tilt), in
#            degrees; null where the file does not say (sampled before there was the option: any)

def scene_grasps(path: str, gripper: str = DEFAULT_GRIPPER) -> dict:
    name = grasp_filename(gripper)
    grasp_file = Path(check_scene_path(path)).parent / name
    if not grasp_file.is_file():
        return {'source': 'file', 'available': False, 'from': 0, 'total': 0, 'objects': {},
                'reason': f'Noch keine {name} - die Szene wurde für den {gripper_label(gripper)} nicht gesampelt.'}
    try:
        return _grasps(str(grasp_file.resolve()), grasp_file.stat().st_mtime)
    except OSError as e:
        # Most likely the sampler is writing it this very moment; the next poll picks it up.
        return {'source': 'file', 'available': False, 'from': 0, 'total': 0, 'objects': {},
                'reason': f'{name} nicht lesbar: {e}'}


@lru_cache(maxsize=8)
def _grasps(grasp_file: str, mtime: float) -> dict:
    objects, total = {}, 0
    with h5py.File(grasp_file, 'r') as f:
        max_tilt = float(f.attrs['max_tilt']) if 'max_tilt' in f.attrs else None
        # main.py --mesh_detail: None where the file does not say (sampled before the option: full)
        detail = str(f.attrs['mesh_detail']) if 'mesh_detail' in f.attrs else None
        # main.py --normal_radius [mm]; None where the file does not say (before the option: 0)
        normal_radius = float(f.attrs['normal_radius']) if 'normal_radius' in f.attrs else None
        # main.py --contact_point; None where the file does not say (before the option: sampled)
        contact_point = str(f.attrs['contact_point']) if 'contact_point' in f.attrs else None
        # main.py --max_grasps per object (0: all) and --num_contacts; None where the file does
        # not say (before 2026-12-03: max_grasps was the contact points, no cap)
        max_grasps = int(f.attrs['max_grasps']) if 'max_grasps' in f.attrs else None
        num_contacts = int(f.attrs['num_contacts']) if 'num_contacts' in f.attrs else None
        # main.py --fingertip_grip [mm] (0: no fingertip grasps); None before the option
        fingertip_grip = float(f.attrs['fingertip_grip']) if 'fingertip_grip' in f.attrs else None
        # main.py --contact_search; None where the file does not say (before the option: surface)
        contact_search = str(f.attrs['contact_search']) if 'contact_search' in f.attrs else None
        for name in f:
            data = np.asarray(f[name][()])          # (N, 2, 4, 4): grasp and its 180° flip
            if len(data):
                objects[name] = _b64(data[:, 0].transpose(0, 2, 1), '<f4')
                total += len(data)
    return {'source': 'file', 'available': True, 'from': 0, 'total': total, 'objects': objects,
            'max_tilt': max_tilt, 'mesh_detail': detail, 'normal_radius': normal_radius,
            'contact_point': contact_point, 'max_grasps': max_grasps, 'num_contacts': num_contacts,
            'fingertip_grip': fingertip_grip, 'contact_search': contact_search}


def live_grasps(path: str, live_dir: Path | None, after: int) -> dict:
    """The grasps the current run has found for this scene, from the `after`-th on."""
    check_scene_path(path)
    empty = {'source': 'live', 'available': True, 'from': 0, 'total': 0, 'objects': {}}
    if live_dir is None:
        return empty
    records_file, names_file = sampler_env.live_grasp_files(live_dir, path)
    record_bytes = 4 * sampler_env.LIVE_RECORD_FLOATS
    try:
        # Whole records only: the worker may be halfway through appending the next one.
        total = records_file.stat().st_size // record_bytes
        start = after if 0 <= after <= total else 0     # fewer than the browser has: a new run
        with open(records_file, 'rb') as f:
            f.seek(start * record_bytes)
            raw = f.read((total - start) * record_bytes)
        names = json.loads(names_file.read_text())
    except FileNotFoundError:
        return empty
    records = np.frombuffer(raw, dtype='<f4').reshape(-1, sampler_env.LIVE_RECORD_FLOATS)
    indices = records[:, 0].astype(int)
    objects = {names[i]: _b64(records[indices == i, 1:], '<f4') for i in np.unique(indices)}
    return {'source': 'live', 'available': True, 'from': start, 'total': total, 'objects': objects}


def grippers(variants: tuple[str, ...] = ()) -> dict:
    """Each gripper (GRIPPERS) - and each of `variants` (variant keys: hand_e_finger20mm) - with
    its two models - `model` what the sampler checks for collisions, `simple` its cylinder model
    (custom=True) - each in its own frame, with the shift along the approach axis that puts it on a
    grasp pose (the same shift plot_grasps.py and the sampler apply), and its width, mesh file and
    grasps file. ValueError for a variant that is none."""
    keys = list(GRIPPERS) + [key for key in variants if key not in GRIPPERS]
    return {key: _gripper_entry(key) for key in keys}


@lru_cache(maxsize=16)
def _gripper_entry(key: str) -> dict:
    gripper, extension = parse_key(key)
    spec = GRIPPERS[gripper]
    entry = {'label': gripper_label(key), 'width': spec['width'], 'mesh': spec['mesh'],
             'grasps': grasp_filename(key), 'finger_extension': extension}
    for model, custom in (('model', False), ('simple', True)):
        built = Gripper(custom=custom, kind=key)
        entry[model] = {
            'offset': float(-built.gripper_total_length + built.marker_radius),
            **_mesh(built.marker),
        }
    return entry


# ---- preview for num_points and friction -------------------------------------------------------

MAX_PREVIEW_POINTS = 200_000
PAIR_ATTEMPTS = 300
# Pairs closer than this share of the gripper width (a rim, a thin wall) are real candidates but
# make cones too small to see, so a wider one is shown when there is one.
MIN_PAIR_WIDTH_SHARE = 0.15


class _ContactProbe:
    """GraspSampler's own search for the second contact point, borrowed as it is instead of being
    copied here. It needs only these two of the sampler's settings."""
    _calculate_intersection = GraspSampler._calculate_intersection
    _find_second_contact_point = GraspSampler._find_second_contact_point
    _exact_second_contact = GraspSampler._exact_second_contact
    _tree = GraspSampler._tree

    def __init__(self, contact_point: str, normal_radius: float):
        self.contact_point = contact_point
        self.normal_radius = normal_radius
        self._face_tree = None


def object_preview(path: str, index: int, num_points: int, seed: int, gripper: str = DEFAULT_GRIPPER,
                   detail: str = mesh_detail.FULL, normal_radius: float = 0.0,
                   contact_point: str = CONTACT_SAMPLED) -> dict:
    """One object as the sampler sees it with this num_points - the points sample_surface draws
    on it - and one contact pair the sampler could test: p1 one of those points, p2 found from
    it the way GraspSampler finds it. `seed` picks the pair; the points stay the same for a
    given num_points, so a new pair does not reshuffle the cloud."""
    check_scene_path(path)
    path = os.path.realpath(path)
    objects, _ = _scene_objects(path, *_scene_key(path, detail))
    if not 0 <= index < len(objects):
        raise IndexError(f'Objekt {index} gibt es in dieser Szene nicht')
    if not 1 <= num_points <= MAX_PREVIEW_POINTS:
        raise ValueError(f'num_points muss zwischen 1 und {MAX_PREVIEW_POINTS} liegen')

    mesh = objects[index].mesh
    points, face_index = sample_surface(mesh, num_points, seed=0)
    # As GraspSampler._sample_object: averaged over normal_radius [mm] (main.py --normal_radius)
    normals = smooth_normals(mesh, points, face_index, max(normal_radius, 0.0) / 1000)

    # Preferably a pair the gripper could hold - the sampler drops wider ones before it ever looks
    # at friction - and not so narrow that its cones vanish. Otherwise the best one found.
    width = GRIPPERS[parse_key(gripper)[0]]['width']
    probe = _ContactProbe(contact_point, max(normal_radius, 0.0))
    best = {}           # preference (0 best) -> first pair found with it
    for i in np.random.default_rng(seed).permutation(num_points)[:PAIR_ATTEMPTS]:
        p2, n2 = probe._find_second_contact_point(mesh, points, normals, points[i], normals[i])
        if p2 is None:
            continue
        distance = float(np.linalg.norm(p2 - points[i]))
        if distance == 0:
            continue
        if MIN_PAIR_WIDTH_SHARE * width <= distance < width:
            preference = 0
        else:
            preference = 1 if distance < width else 2
        best.setdefault(preference, {
            'p1': points[i].tolist(), 'n1': normals[i].tolist(), 'p2': p2.tolist(), 'n2': n2.tolist(),
        })
        if preference == 0:
            break
    pair = best[min(best)] if best else None

    return {
        'objects': [{'name': obj.name, 'color': PALETTE[i % len(PALETTE)]} for i, obj in enumerate(objects)],
        'index': index,
        'num_points': num_points,
        'points': _b64(points, '<f4'),
        'pair': pair,
        'gripper_width': width,
    }
