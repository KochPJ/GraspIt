#!/usr/bin/env python3
"""
Debug-Viewer für importierte OptiSim-Dev-Szenen.

Liest:
    /data/dataset/{synt_scenes,real_scenes}/...
    /data/assets/...

Schreibt:
    keine Dataset-Dateien

Referenz:
    GraspItDataset in multi_obj_sampler.py.

Koordinaten:
    - YAML-Objektpose: Objekt -> Welt
    - dataset.json-Griffpose: Fingerspitzen -> Welt
    - Palm: Fingerspitzenursprung minus 0,05 m entlang lokaler +Z
    - lokale Y-Achse: Öffnungsrichtung
    - lokale Z-Achse: Vorwärts-/Annäherungsrichtung
    - Kamera: USD/OpenGL -> OpenCV über Rx(pi)

Sichtbarkeit:
    - Objekt muss mindestens min_visible_pixels im Originalbild belegen.
    - Palm-Ursprung wird im Originalbild projiziert.
    - Lokaler Tiefenmedian aus depth_<index>.png.
    - Sichtbar, wenn grasp_z <= depth_median + margin.
"""

from __future__ import annotations

import ast
import json
import os
import re
from collections import defaultdict
from pathlib import Path

import numpy as np
import plotly.graph_objects as go
import streamlit as st
import trimesh
import yaml
from PIL import Image
from scipy.spatial.transform import Rotation


DATASET_ROOT = Path(
    os.environ.get("GRASPIT_DATASET_ROOT", "/data/dataset")
)

ASSETS_ROOT = Path(
    os.environ.get("GRASPIT_ASSETS_ROOT", "/data/assets")
)

ASSET_PC_ROOT = Path(
    os.environ.get("GRASPIT_ASSET_PC_ROOT", "/data/assets_pc")
)

FRAME_RE = re.compile(r"frame_(\d+)$")
RGB_RE = re.compile(r"rgb_(\d+)\.png$")

DEPTH_SCALE = 1.0 / 5000.0
FINGER_LENGTH = 0.05
DEFAULT_WIDTH = 0.08


st.set_page_config(
    page_title="GraspIT Scene Debug Viewer",
    layout="wide",
)


# ---------------------------------------------------------------------
# Allgemeine Helfer
# ---------------------------------------------------------------------

def numeric_sort_key(value: str):
    value = str(value)

    if value.isdigit():
        return 0, int(value)

    return 1, value


def read_json(path: Path):
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def read_image(path: Path, mode: str | None = None):
    with Image.open(path) as image:
        if mode is not None:
            image = image.convert(mode)

        return np.array(image)


def transform_points(points: np.ndarray, transform: np.ndarray):
    points = np.asarray(points, dtype=np.float64)

    return (
        points @ transform[:3, :3].T
        + transform[:3, 3]
    )


def quaternion_wxyz_to_matrix(value):
    q = np.asarray(value, dtype=np.float64)

    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError(f"Ungültiges Quaternion: {value}")

    # Entspricht dem alten quaternion_to_rotation_matrix:
    # Null-Quaternion wird als Identität behandelt.
    if np.linalg.norm(q) < 1e-8:
        return np.eye(3, dtype=np.float64)

    q = q / np.linalg.norm(q)

    return Rotation.from_quat(
        [q[1], q[2], q[3], q[0]]
    ).as_matrix()


def scene_dirs(root: Path, kind: str):
    if kind == "synt":
        base = root / "synt_scenes"
        prefix = "scene_"
    else:
        base = root / "real_scenes"
        prefix = "rscene_"

    if not base.is_dir():
        return []

    return sorted(
        path
        for path in base.iterdir()
        if path.is_dir() and path.name.startswith(prefix)
    )


def frame_dirs(scene_dir: Path):
    base = scene_dir / "frames"

    if not base.is_dir():
        return []

    frames = [
        path
        for path in base.iterdir()
        if path.is_dir() and FRAME_RE.fullmatch(path.name)
    ]

    return sorted(
        frames,
        key=lambda path: int(
            FRAME_RE.fullmatch(path.name).group(1)
        ),
    )


def frame_suffix(frame_dir: Path):
    matches = []

    for path in frame_dir.iterdir():
        match = RGB_RE.fullmatch(path.name)

        if path.is_file() and match:
            matches.append(match.group(1))

    if len(matches) != 1:
        raise ValueError(
            f"Genau eine RGB-Datei erwartet in {frame_dir}; "
            f"gefunden: {matches}"
        )

    return matches[0]


# ---------------------------------------------------------------------
# Szene und Objektzuordnung
# ---------------------------------------------------------------------

def asset_id_from_yaml(entry: dict):
    """
    Entspricht der bevorzugten Asset-ID-Ermittlung im alten Loader.
    """
    file_path = str(entry.get("file_path", ""))
    match = re.search(r"/assets/(\d+)/", file_path)

    if match:
        return match.group(1)

    name = str(entry.get("name", ""))
    match = re.search(r"(\d+)", name)

    return match.group(1) if match else None


@st.cache_data(show_spinner=False)
def load_scene_metadata(
    scene_yaml_path: str,
    yaml_mtime_ns: int,
):
    del yaml_mtime_ns

    with open(scene_yaml_path, "r", encoding="utf-8") as handle:
        scene_yaml = yaml.safe_load(handle)

    if not isinstance(scene_yaml, dict):
        raise ValueError("scene.yaml enthält kein Dictionary")

    objects = []
    table = None
    seen_asset_ids = set()
    duplicates = []

    # Wie im alten Loader:
    # obj_idx zählt gültige Objekt-Einträge in YAML-Reihenfolge.
    loader_index = 0

    for yaml_key, entry in scene_yaml.items():
        if not isinstance(entry, dict):
            continue

        required = ("file_path", "position", "orientation")

        if not all(key in entry for key in required):
            continue

        is_table = (
            str(yaml_key).strip().lower() == "table"
            or str(entry.get("name", "")).strip().lower() == "table"
        )

        position = np.asarray(
            entry["position"],
            dtype=np.float64,
        )

        if position.shape != (3,):
            raise ValueError(
                f"{yaml_key}: position muss drei Werte enthalten"
            )

        scale = entry.get("scale", [1, 1, 1])

        if np.isscalar(scale):
            scale = [scale, scale, scale]

        scale = np.asarray(scale, dtype=np.float64)

        if scale.shape != (3,) or not np.isfinite(scale).all():
            raise ValueError(f"{yaml_key}: ungültige Skalierung")

        item = {
            "yaml_key": str(yaml_key),
            "name": str(entry.get("name", yaml_key)),
            "file_path": str(entry["file_path"]),
            "position": position,
            "rotation": quaternion_wxyz_to_matrix(
                entry["orientation"]
            ),
            "scale": scale,
            "is_table": is_table,
        }

        if is_table:
            table = item
            continue

        asset_id = asset_id_from_yaml(entry)

        if asset_id is None:
            continue

        if asset_id in seen_asset_ids:
            duplicates.append(asset_id)

        seen_asset_ids.add(asset_id)

        item["asset_id"] = asset_id
        item["loader_key"] = str(loader_index)

        objects.append(item)
        loader_index += 1

    return {
        "objects": objects,
        "table": table,
        "duplicate_asset_ids": sorted(set(duplicates)),
    }


def resolve_obj_path(item: dict, assets_root: Path):
    """
    Objekt:
        /share/assets/103047/103047.usd
        -> /data/assets/103047/103047.obj

    Tisch:
        /share/assets/Midtown/Midtown.obj
        -> /data/assets/Midtown/Midtown.obj

    Es wird kein zusätzlicher Achsenflip angewendet.
    """
    source = str(item["file_path"])
    marker = "/assets/"

    if marker not in source:
        raise ValueError(
            f"Asset-Pfad enthält kein {marker}: {source}"
        )

    relative_text = source.split(marker, 1)[1]
    relative = Path(relative_text)

    if relative.is_absolute() or ".." in relative.parts:
        raise ValueError(f"Unsicherer Asset-Pfad: {relative}")

    if item["is_table"]:
        candidate = assets_root / relative

        if candidate.suffix.lower() != ".obj":
            candidate = candidate.with_suffix(".obj")

        if not candidate.is_file():
            raise FileNotFoundError(candidate)

        return candidate

    asset_dir = assets_root / item["asset_id"]
    preferred = asset_dir / f'{item["asset_id"]}.obj'

    if preferred.is_file():
        return preferred

    candidates = sorted(asset_dir.glob("*.obj"))

    if len(candidates) == 1:
        return candidates[0]

    if not candidates:
        raise FileNotFoundError(
            f"Keine OBJ-Datei gefunden in {asset_dir}"
        )

    raise ValueError(
        f"Mehrere OBJ-Dateien in {asset_dir}; "
        "keine eindeutige Auswahl möglich."
    )


@st.cache_data(show_spinner=False)
def load_obj_mesh(path_text: str, mtime_ns: int):
    del mtime_ns

    path = Path(path_text)

    loaded = trimesh.load(
        path,
        force="scene",
        process=False,
    )

    if isinstance(loaded, trimesh.Scene):
        geometries = []

        # Szene-Geometrien einschließlich lokaler Scene-Graph-Transforms.
        for node_name in loaded.graph.nodes_geometry:
            transform, geometry_name = loaded.graph[node_name]
            geometry = loaded.geometry[geometry_name].copy()
            geometry.apply_transform(transform)
            geometries.append(geometry)

        if not geometries:
            raise ValueError(f"Keine Geometrie in {path}")

        mesh = trimesh.util.concatenate(geometries)

    elif isinstance(loaded, trimesh.Trimesh):
        mesh = loaded

    else:
        raise ValueError(
            f"Nicht unterstützte Geometrie in {path}: {type(loaded)}"
        )

    vertices = np.asarray(mesh.vertices, dtype=np.float64)
    faces = np.asarray(mesh.faces, dtype=np.int64)

    if vertices.ndim != 2 or vertices.shape[1] != 3:
        raise ValueError(f"Ungültige Vertices in {path}")

    if faces.ndim != 2 or faces.shape[1] != 3:
        raise ValueError(f"Ungültige Dreiecksflächen in {path}")

    return vertices, faces

@st.cache_data(show_spinner=False)
def simplify_mesh(
    path_text: str,
    mtime_ns: int,
    max_faces: int,
):
    """
    Lädt und vereinfacht ein OBJ-Mesh ausschließlich für die Anzeige.

    Die Quelldatei wird nicht verändert. Das Ergebnis wird anhand von
    Dateipfad, Änderungszeit und gewünschter Maximalzahl gecacht.
    """
    import open3d as o3d

    vertices, faces = load_obj_mesh(path_text, mtime_ns)
    original_faces = len(faces)

    if original_faces <= max_faces:
        return vertices, faces, original_faces

    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(vertices)
    mesh.triangles = o3d.utility.Vector3iVector(faces)

    simplified = mesh.simplify_quadric_decimation(
        target_number_of_triangles=int(max_faces)
    )

    simplified_vertices = np.asarray(
        simplified.vertices,
        dtype=np.float64,
    )
    simplified_faces = np.asarray(
        simplified.triangles,
        dtype=np.int64,
    )

    if len(simplified_vertices) == 0 or len(simplified_faces) == 0:
        raise ValueError(
            f"Mesh-Vereinfachung erzeugte keine Geometrie: {path_text}"
        )

    return simplified_vertices, simplified_faces, original_faces

@st.cache_data(show_spinner=False)
def load_asset_pointcloud(path_text: str, mtime_ns: int):
    """
    Lädt eine vorbereitete Objekt-Punktwolke.

    Die PLY-Punkte werden nicht verändert oder neu auf die Festplatte
    geschrieben. mtime_ns sorgt für eine Cache-Aktualisierung bei Änderungen.
    """
    import open3d as o3d

    del mtime_ns

    cloud = o3d.io.read_point_cloud(path_text)

    if cloud is None or not cloud.has_points():
        raise ValueError(
            f"Keine Punkte in PLY-Datei: {path_text}"
        )

    points = np.asarray(
        cloud.points,
        dtype=np.float64,
    )

    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError(
            f"Ungültige Punktwolkenform: {points.shape}"
        )

    if not np.isfinite(points).all():
        raise ValueError(
            f"Nicht-endliche Punkte in: {path_text}"
        )

    return points


def world_asset_pointcloud(item: dict, pc_root: Path):
    """
    Transformiert vorbereitete Asset-Punkte in den Weltframe.

    Analog zum alten Loader:
        p_world = R @ (p_asset * scene_scale) + t

    Es wird kein zusätzlicher Achsenflip angewendet.
    """
    path = (
        pc_root
        / item["asset_id"]
        / "model_pc768.ply"
    )

    if not path.is_file():
        raise FileNotFoundError(path)

    points = load_asset_pointcloud(
        str(path),
        path.stat().st_mtime_ns,
    )

    scaled = points * item["scale"][None, :]
    world = scaled @ item["rotation"].T + item["position"]

    return world, path

def world_mesh(
    item: dict,
    assets_root: Path,
    max_faces: int,
):
    obj_path = resolve_obj_path(item, assets_root)
    stat = obj_path.stat()

    vertices, faces, original_faces = simplify_mesh(
        str(obj_path),
        stat.st_mtime_ns,
        max_faces,
    )

    # Wie im alten Loader:
    # p_world = R @ (p_obj * scene_scale) + t.
    scaled = vertices * item["scale"][None, :]
    world = scaled @ item["rotation"].T + item["position"]

    return world, faces, obj_path, original_faces


# ---------------------------------------------------------------------
# Scores und Griffe
# ---------------------------------------------------------------------

def flatten_numbers(value):
    if value is None:
        return []

    if isinstance(value, (list, tuple)):
        result = []

        for item in value:
            result.extend(flatten_numbers(item))

        return result

    number = float(value)

    if not np.isfinite(number):
        raise ValueError("Nicht-endlicher Slip-Wert")

    return [abs(number)]


def historical_score(dataset: dict, object_key: str, grasp_key: str):
    """
    Übernimmt die historische Score-Logik aus _load_grasps.

    None bedeutet: Slip-Daten sind nicht auswertbar.
    """
    slip_root = dataset.get("slip", {})

    if not isinstance(slip_root, dict):
        return None

    object_slips = slip_root.get(object_key, {})

    if not isinstance(object_slips, dict):
        return None

    if grasp_key not in object_slips:
        return 0.0

    try:
        slip_xyz, slip_rpy = object_slips[grasp_key]
        score = 1.0

        if slip_xyz[0][0] is None:
            score = 0.0

        # Absichtlich dieselbe Struktur wie im alten Loader.
        if slip_xyz[1][0] is None:
            score = 0.25
        elif slip_xyz[2][0] is None:
            score = 0.5
        elif slip_xyz[3][0] is None:
            score = 0.75

        if score > 0.0:
            xyz_values = flatten_numbers(slip_xyz)
            rpy_values = flatten_numbers(slip_rpy)

            if not xyz_values or not rpy_values:
                return None

            if max(xyz_values) > 0.02:
                score -= 0.25 / 3.0

            if max(rpy_values) > 10.0:
                score -= 0.25 / 3.0

        return float(score)

    except (TypeError, ValueError, IndexError, KeyError):
        return None


@st.cache_data(show_spinner=False)
def load_grasp_dataset(path_text: str, mtime_ns: int):
    del mtime_ns
    return read_json(Path(path_text))


def grasps_for_object(
    dataset: dict,
    item: dict,
    finger_length: float,
):
    """
    loader_key ist der historische Index aus der YAML-Reihenfolge.
    """
    object_key = item["loader_key"]
    raw_grasps = dataset.get("grasp", {}).get(object_key, {})

    if not isinstance(raw_grasps, dict):
        raise ValueError(
            f"Griffe für Loader-Key {object_key} sind kein Dictionary"
        )

    result = []

    for grasp_key in sorted(raw_grasps, key=numeric_sort_key):
        try:
            transform = np.asarray(
                raw_grasps[grasp_key],
                dtype=np.float64,
            )
        except (TypeError, ValueError):
            continue

        if transform.shape != (4, 4):
            continue

        if not np.isfinite(transform).all():
            continue

        fingertips = transform[:3, 3]
        rotation = transform[:3, :3]
        palm = fingertips - finger_length * rotation[:, 2]

        score = historical_score(
            dataset,
            object_key,
            str(grasp_key),
        )

        result.append(
            {
                "loader_key": object_key,
                "grasp_key": str(grasp_key),
                "rotation": rotation,
                "fingertips": fingertips,
                "palm": palm,
                "score": score,
            }
        )

    # Ungültige Scores zuletzt; ansonsten höchster Score zuerst.
    result.sort(
        key=lambda grasp: (
            grasp["score"] is None,
            -(grasp["score"] or 0.0),
            numeric_sort_key(grasp["grasp_key"]),
        )
    )

    return result


# ---------------------------------------------------------------------
# Frame und Kameratransformation
# ---------------------------------------------------------------------

def camera_data(camera: dict):
    resolution = camera.get("renderProductResolution")
    view = camera.get("cameraViewTransform")

    if resolution is None or len(resolution) != 2:
        raise ValueError("renderProductResolution fehlt")

    if view is None or len(view) != 16:
        raise ValueError("cameraViewTransform fehlt")

    width, height = map(int, resolution)

    world_to_usd_camera = np.asarray(
        view,
        dtype=np.float64,
    ).reshape(4, 4, order="F")

    usd_to_opencv = np.diag([1.0, -1.0, -1.0, 1.0])

    world_to_camera = usd_to_opencv @ world_to_usd_camera
    camera_to_world = np.linalg.inv(world_to_camera)

    projection = camera.get("cameraProjection")

    if projection is not None and len(projection) == 16:
        matrix = np.asarray(
            projection,
            dtype=np.float64,
        ).reshape(4, 4, order="F")

        fx = width * matrix[0, 0] / 2.0
        fy = height * matrix[1, 1] / 2.0
        cx = width * (1.0 + matrix[0, 2]) / 2.0
        cy = height * (1.0 + matrix[1, 2]) / 2.0

    else:
        aperture_x, aperture_y = camera["cameraAperture"]
        focal = camera["cameraFocalLength"]

        fx = focal / aperture_x * width
        fy = focal / aperture_y * height
        cx = width / 2.0
        cy = height / 2.0

    if fx <= 0 or fy <= 0:
        raise ValueError("Ungültige Kameraintrinsics")

    return {
        "world_to_camera": world_to_camera,
        "camera_to_world": camera_to_world,
        "intrinsics": np.asarray(
            [cx, cy, fx, fy],
            dtype=np.float64,
        ),
        "resolution": (width, height),
    }


@st.cache_data(show_spinner=False)
def load_frame(
    frame_dir_text: str,
    rgb_mtime_ns: int,
    depth_mtime_ns: int,
    camera_mtime_ns: int,
    segmentation_mtime_ns: int,
    labels_mtime_ns: int,
):
    del (
        rgb_mtime_ns,
        depth_mtime_ns,
        camera_mtime_ns,
        segmentation_mtime_ns,
        labels_mtime_ns,
    )

    frame_dir = Path(frame_dir_text)
    suffix = frame_suffix(frame_dir)

    rgb = read_image(
        frame_dir / f"rgb_{suffix}.png",
        mode="RGB",
    )
    depth_raw = read_image(
        frame_dir / f"depth_{suffix}.png",
    )
    segmentation = read_image(
        frame_dir / f"semantic_segmentation_{suffix}.png",
        mode="RGBA",
    )

    labels = read_json(
        frame_dir / f"semantic_segmentation_labels_{suffix}.json"
    )
    camera = read_json(
        frame_dir / f"camera_params_{suffix}.json"
    )

    if depth_raw.ndim != 2:
        raise ValueError(
            f"Tiefe ist nicht 2D: {depth_raw.shape}"
        )

    if (
        rgb.shape[:2] != depth_raw.shape
        or segmentation.shape[:2] != depth_raw.shape
    ):
        raise ValueError(
            "RGB, Tiefe und Segmentierung haben unterschiedliche Größen"
        )

    camera_info = camera_data(camera)

    if camera_info["resolution"] != (
        depth_raw.shape[1],
        depth_raw.shape[0],
    ):
        raise ValueError(
            "Kameraauflösung stimmt nicht mit der Bildgröße überein"
        )

    return {
        "rgb": rgb,
        "depth_raw": depth_raw,
        "depth_m": depth_raw.astype(np.float64) * DEPTH_SCALE,
        "segmentation": segmentation,
        "labels": labels,
        **camera_info,
    }


def parse_segmentation(segmentation: np.ndarray, labels: dict):
    masks = {}

    for color_text, entry in labels.items():
        class_name = str(
            entry.get("class", "UNKNOWN")
        ).strip()

        try:
            color = tuple(ast.literal_eval(color_text))
        except (SyntaxError, ValueError, TypeError):
            continue

        if len(color) >= 4:
            mask = np.all(
                segmentation[:, :, :4]
                == np.asarray(color[:4], dtype=np.uint8),
                axis=2,
            )
        elif len(color) >= 3:
            mask = np.all(
                segmentation[:, :, :3]
                == np.asarray(color[:3], dtype=np.uint8),
                axis=2,
            )
        else:
            continue

        if class_name in masks:
            masks[class_name] |= mask
        else:
            masks[class_name] = mask

    return masks


def visible_asset_ids(masks: dict, min_pixels: int):
    visible = set()

    for class_name, mask in masks.items():
        match = re.fullmatch(
            r"object(\d+)",
            class_name.lower(),
        )

        if match and int(mask.sum()) >= min_pixels:
            visible.add(match.group(1))

    return visible


def background_mask(masks: dict, image_shape):
    result = np.zeros(image_shape, dtype=bool)

    for class_name, mask in masks.items():
        if class_name.lower() in {"background", "plane"}:
            result |= mask

    return result


def is_visible_grasp(
    grasp: dict,
    frame: dict,
    margin_m: float,
    patch: int,
):
    point = transform_points(
        grasp["palm"].reshape(1, 3),
        frame["world_to_camera"],
    )[0]

    x, y, z = point

    if not np.isfinite(point).all() or z <= 1e-6:
        return False

    cx, cy, fx, fy = frame["intrinsics"]

    u = fx * x / z + cx
    v = fy * y / z + cy

    depth = frame["depth_m"]
    height, width = depth.shape

    if not (0 <= u < width and 0 <= v < height):
        return False

    ui = int(round(u))
    vi = int(round(v))

    x1 = max(0, ui - patch)
    x2 = min(width, ui + patch + 1)
    y1 = max(0, vi - patch)
    y2 = min(height, vi + patch + 1)

    window = depth[y1:y2, x1:x2]
    valid = window[np.isfinite(window) & (window > 0)]

    if valid.size == 0:
        return False

    return bool(z <= float(np.median(valid)) + margin_m)


def rgbd_world_points(
    frame: dict,
    masks: dict,
    remove_background: bool,
    max_points: int,
    min_depth: float,
    max_depth: float,
):
    depth = frame["depth_m"]

    valid = (
        np.isfinite(depth)
        & (depth > 0)
        & (depth >= min_depth)
        & (depth <= max_depth)
    )

    if remove_background:
        valid &= ~background_mask(masks, depth.shape)

    ys, xs = np.nonzero(valid)

    if len(xs) == 0:
        return (
            np.empty((0, 3)),
            np.empty((0, 3), dtype=np.uint8),
        )

    if len(xs) > max_points:
        indices = np.linspace(
            0,
            len(xs) - 1,
            max_points,
            dtype=np.int64,
        )
        xs = xs[indices]
        ys = ys[indices]

    cx, cy, fx, fy = frame["intrinsics"]
    z = depth[ys, xs]
    x = (xs - cx) * z / fx
    y = (ys - cy) * z / fy

    camera_points = np.stack([x, y, z], axis=1)
    world_points = transform_points(
        camera_points,
        frame["camera_to_world"],
    )

    return world_points, frame["rgb"][ys, xs]


# ---------------------------------------------------------------------
# Plotly-Zeichnungen
# ---------------------------------------------------------------------

def add_line(fig, points, color, name, width=4, showlegend=False):
    points = np.asarray(points, dtype=np.float64)

    fig.add_trace(
        go.Scatter3d(
            x=points[:, 0],
            y=points[:, 1],
            z=points[:, 2],
            mode="lines",
            line={"color": color, "width": width},
            name=name,
            showlegend=showlegend,
            hoverinfo="name",
        )
    )


def add_axes(fig, origin, rotation, length, name):
    for axis, color, suffix in (
        (0, "red", "X"),
        (1, "green", "Y"),
        (2, "blue", "Z"),
    ):
        add_line(
            fig,
            [origin, origin + length * rotation[:, axis]],
            color,
            f"{name} {suffix}",
            width=5,
        )


def add_mesh(fig, vertices, faces, name, color, opacity):
    fig.add_trace(
        go.Mesh3d(
            x=vertices[:, 0],
            y=vertices[:, 1],
            z=vertices[:, 2],
            i=faces[:, 0],
            j=faces[:, 1],
            k=faces[:, 2],
            color=color,
            opacity=opacity,
            name=name,
            flatshading=True,
            hoverinfo="name",
        )
    )


def add_grasp(
    fig,
    grasp,
    color,
    width,
    finger_length,
    show_axes,
    axis_length,
):
    palm = grasp["palm"]
    rotation = grasp["rotation"]
    opening = rotation[:, 1]
    forward = rotation[:, 2]

    left = palm - 0.5 * width * opening
    right = palm + 0.5 * width * opening

    left_tip = left + finger_length * forward
    right_tip = right + finger_length * forward

    points = [
        left,
        left_tip,
        None,
        right,
        right_tip,
        None,
        left,
        right,
    ]

    def coordinate(axis):
        return [
            None if point is None else float(point[axis])
            for point in points
        ]

    score = grasp["score"]
    score_text = "invalid" if score is None else f"{score:.3f}"

    fig.add_trace(
        go.Scatter3d(
            x=coordinate(0),
            y=coordinate(1),
            z=coordinate(2),
            mode="lines",
            line={"color": color, "width": 6},
            name=(
                f'Objekt {grasp["loader_key"]}, '
                f'Griff {grasp["grasp_key"]}'
            ),
            hovertemplate=(
                f'Objekt-Key: {grasp["loader_key"]}<br>'
                f'Griff-Key: {grasp["grasp_key"]}<br>'
                f"Score: {score_text}<extra></extra>"
            ),
            showlegend=False,
        )
    )

    if show_axes:
        add_axes(
            fig,
            palm,
            rotation,
            axis_length,
            f'Griff {grasp["grasp_key"]}',
        )


def add_camera_frustum(fig, frame, length):
    height, width = frame["depth_m"].shape
    cx, cy, fx, fy = frame["intrinsics"]

    corners_uv = [
        (0.0, 0.0),
        (width - 1.0, 0.0),
        (width - 1.0, height - 1.0),
        (0.0, height - 1.0),
    ]

    corners_camera = np.asarray(
        [
            [
                (u - cx) * length / fx,
                (v - cy) * length / fy,
                length,
            ]
            for u, v in corners_uv
        ],
        dtype=np.float64,
    )

    transform = frame["camera_to_world"]
    origin = transform[:3, 3]
    corners = transform_points(corners_camera, transform)

    points = np.vstack([origin, corners])

    fig.add_trace(
        go.Mesh3d(
            x=points[:, 0],
            y=points[:, 1],
            z=points[:, 2],
            i=[0, 0, 0, 0, 1, 1],
            j=[1, 2, 3, 4, 2, 3],
            k=[2, 3, 4, 1, 3, 4],
            color="gold",
            opacity=0.2,
            name="Kamera-Sichtfeld",
            hoverinfo="name",
        )
    )

    for corner in corners:
        add_line(
            fig,
            [origin, corner],
            "gold",
            "Kamera-Sichtfeld",
        )

    for index in range(4):
        add_line(
            fig,
            [corners[index], corners[(index + 1) % 4]],
            "gold",
            "Kamera-Sichtfeld",
        )


def depth_image(
    depth,
    masks,
    remove_background,
    minimum,
    maximum,
    cmap_name,
):
    import matplotlib

    valid = (
        np.isfinite(depth)
        & (depth > 0)
        & (depth >= minimum)
        & (depth <= maximum)
    )

    if remove_background:
        valid &= ~background_mask(masks, depth.shape)

    normalized = np.clip(
        (depth - minimum) / max(maximum - minimum, 1e-12),
        0,
        1,
    )

    image = (
        matplotlib.colormaps[cmap_name](normalized)[:, :, :3] * 255
    ).astype(np.uint8)

    image[~valid] = 0

    return image


def segmentation_image(masks, image_shape):
    import matplotlib

    result = np.zeros((*image_shape, 3), dtype=np.uint8)
    legend = []
    palette = matplotlib.colormaps["tab20"]

    for index, class_name in enumerate(sorted(masks)):
        rgb = (
            np.asarray(palette(index % 20)[:3]) * 255
        ).astype(np.uint8)

        result[masks[class_name]] = rgb

        legend.append(
            (
                class_name,
                tuple(int(value) for value in rgb),
                int(masks[class_name].sum()),
            )
        )

    return result, legend

def build_grasp_diagnostics(
    objects,
    selected_objects,
    dataset,
    frame,
    visible_ids,
    mode,
    *,
    show_good,
    show_bad,
    show_invalid,
    only_visible_grasps,
    visibility_margin,
    patch,
    max_grasps,
):
    """
    Diagnose der Griffdaten aus dataset.json.

    Zählt pro YAML-Objekt:
    - Anzahl Rohmatrizen
    - Anzahl gültiger Matrizen
    - good / bad / ungültiger Score
    - Anzahl nach den aktiven Score-Filtern
    - Anzahl nach dem optionalen Sichtbarkeitstest
    - Anzahl, die bei aktuellem Limit gezeichnet werden sollte

    Wichtig:
    Die Zuordnung verwendet denselben loader_key wie der aktuelle Viewer.
    Die Statistik beweist nicht, dass diese Zuordnung physisch korrekt ist.
    """
    grasp_root = dataset.get("grasp", {})

    if not isinstance(grasp_root, dict):
        raise ValueError("dataset.json['grasp'] ist kein Dictionary")

    selected_keys = {
        item["loader_key"]
        for item in selected_objects
    }

    rows = []
    frame_available = mode == "Frame" and frame is not None

    for item in objects:
        object_key = item["loader_key"]
        raw_grasps = grasp_root.get(object_key, {})

        if not isinstance(raw_grasps, dict):
            raise ValueError(
                f"Griffe für Loader-Key {object_key} "
                "sind kein Dictionary"
            )

        grasps = grasps_for_object(
            dataset,
            item,
            FINGER_LENGTH,
        )

        good_count = 0
        bad_count = 0
        invalid_score_count = 0

        score_filtered = []
        visible_count = 0

        for grasp in grasps:
            score = grasp["score"]

            if score is None:
                invalid_score_count += 1
                enabled = show_invalid
            elif score >= 0.5:
                good_count += 1
                enabled = show_good
            else:
                bad_count += 1
                enabled = show_bad

            if not enabled:
                continue

            score_filtered.append(grasp)

            if frame_available and item["asset_id"] in visible_ids:
                if is_visible_grasp(
                    grasp,
                    frame,
                    visibility_margin,
                    patch,
                ):
                    visible_count += 1

        object_selected = object_key in selected_keys
        object_visible = (
            item["asset_id"] in visible_ids
            if frame_available
            else None
        )

        if frame_available and only_visible_grasps:
            eligible_count = visible_count
        else:
            eligible_count = len(score_filtered)

        expected_drawn = (
            min(eligible_count, max_grasps)
            if object_selected
            else 0
        )

        # Nur Diagnose: mittlere Fingerspitzenposition gegenüber
        # dem YAML-Ursprung des aktuell zugeordneten Objekts.
        if grasps:
            mean_fingertips = np.mean(
                np.stack(
                    [grasp["fingertips"] for grasp in grasps]
                ),
                axis=0,
            )
            distance_to_origin = float(
                np.linalg.norm(
                    mean_fingertips - item["position"]
                )
            )
            mean_position = [
                round(float(value), 6)
                for value in mean_fingertips
            ]
        else:
            distance_to_origin = None
            mean_position = None

        rows.append(
            {
                "YAML": item["yaml_key"],
                "Asset": item["asset_id"],
                "Loader-Key": object_key,
                "Roh": len(raw_grasps),
                "Gültige Matrizen": len(grasps),
                "Ungültige Matrizen": (
                    len(raw_grasps) - len(grasps)
                ),
                "Good": good_count,
                "Bad": bad_count,
                "Score ungültig": invalid_score_count,
                "Nach Score-Filter": len(score_filtered),
                "Objekt sichtbar": object_visible,
                "Griffe sichtbar": (
                    visible_count if frame_available else None
                ),
                "Objekt ausgewählt": object_selected,
                "Erwartet gezeichnet": expected_drawn,
                "Mittlere Fingerspitze Welt [m]": mean_position,
                "Abstand Mittelwert zu Ursprung [m]": (
                    round(distance_to_origin, 6)
                    if distance_to_origin is not None
                    else None
                ),
            }
        )

    known_keys = {item["loader_key"] for item in objects}
    unmatched_dataset_keys = sorted(
        (
            str(key)
            for key in grasp_root
            if str(key) not in known_keys
        ),
        key=numeric_sort_key,
    )

    return rows, unmatched_dataset_keys


# ---------------------------------------------------------------------
# Streamlit
# ---------------------------------------------------------------------

st.title("GraspIT – Szenen- und Frame-Debugger")

if not DATASET_ROOT.is_dir():
    st.error(f"Datensatz-Mount fehlt: {DATASET_ROOT}")
    st.stop()

if not ASSETS_ROOT.is_dir():
    st.error(f"Asset-Mount fehlt: {ASSETS_ROOT}")
    st.stop()

with st.sidebar:
    kind = st.selectbox("Datensatz", ["synt", "real"])

    # Die Liste bleibt stabil, während im Hintergrund importiert wird.
    # Ein Wechsel zwischen synt und real aktualisiert sie automatisch.
    kind_changed = st.session_state.get("scene_list_kind") != kind
    refresh = st.button("Szenenliste aktualisieren")

    if kind_changed or refresh or "scene_paths" not in st.session_state:
        discovered = scene_dirs(DATASET_ROOT, kind)

        # Nur vollständig aussehende Szenen anbieten.
        discovered = [
            path for path in discovered
            if (path / "scene.yaml").is_file()
            and (path / "dataset.json").is_file()
            and (path / "frames").is_dir()
        ]

        st.session_state["scene_paths"] = [
            str(path) for path in discovered
        ]
        st.session_state["scene_list_kind"] = kind

        # Bei einem Wechsel des Datensatztyps zurücksetzen.
        # Beim manuellen Aktualisieren die Auswahl behalten, falls möglich.
        if (
            kind_changed
            or st.session_state.get("selected_scene_path")
            not in st.session_state["scene_paths"]
        ):
            st.session_state["selected_scene_path"] = (
                st.session_state["scene_paths"][0]
                if st.session_state["scene_paths"]
                else None
            )

    scenes = st.session_state["scene_paths"]

    if not scenes:
        st.warning(
            "Keine vollständigen importierten Szenen gefunden. "
            "Nach dem Import auf 'Szenenliste aktualisieren' klicken."
        )
        st.stop()

    selected_scene_path = st.selectbox(
        "Szene",
        scenes,
        key="selected_scene_path",
        format_func=lambda path: Path(path).name,
    )

    scene_dir = Path(selected_scene_path)

    mode = st.radio(
        "Modus",
        ["Gesamte Szene", "Frame"],
    )

    show_table = st.checkbox("Tisch anzeigen", value=True)
    max_mesh_faces = st.slider(
        "Max. Dreiecke pro Asset",
        min_value=500,
        max_value=20000,
        value=3000,
        step=500,
        help=(
            "Nur für die 3D-Anzeige. "
            "Die OBJ-Dateien bleiben unverändert."
        ),
    )
    show_world_axes = st.checkbox(
        "Weltachsen anzeigen",
        value=True,
    )
    show_object_axes = st.checkbox(
        "Objektachsen anzeigen",
        value=False,
    )
    show_grasp_axes = st.checkbox(
        "Griffachsen anzeigen",
        value=False,
    )

    axis_length = st.slider(
        "Achsenlänge [m]",
        min_value=0.01,
        max_value=0.25,
        value=0.05,
        step=0.01,
    )

    show_good = st.checkbox("Gute Griffe", value=True)
    show_bad = st.checkbox("Schlechte Griffe", value=False)
    show_invalid = st.checkbox(
        "Griffe mit ungültigem Score",
        value=False,
    )

    max_grasps = st.slider(
        "Max. Griffe pro Objekt",
        min_value=0,
        max_value=30,
        value=5,
    )

    grasp_width = st.slider(
        "Greiferbreite [m]",
        min_value=0.01,
        max_value=0.15,
        value=DEFAULT_WIDTH,
        step=0.005,
    )

yaml_path = scene_dir / "scene.yaml"
dataset_path = scene_dir / "dataset.json"

try:
    metadata = load_scene_metadata(
        str(yaml_path),
        yaml_path.stat().st_mtime_ns,
    )
    grasp_dataset = load_grasp_dataset(
        str(dataset_path),
        dataset_path.stat().st_mtime_ns,
    )
except Exception as exc:
    st.error(f"Szenendaten konnten nicht geladen werden: {exc}")
    st.stop()

if metadata["duplicate_asset_ids"]:
    st.warning(
        "Mehrfach verwendete Asset-IDs: "
        + ", ".join(metadata["duplicate_asset_ids"])
        + ". Die historische Zuordnung ist für solche Szenen "
          "nicht eindeutig und muss gesondert geprüft werden."
    )

objects = metadata["objects"]

object_choices = ["Alle"] + [
    f'{item["yaml_key"]} | Asset {item["asset_id"]} '
    f'| Loader-Key {item["loader_key"]}'
    for item in objects
]

selected_object = st.sidebar.selectbox(
    "Objektauswahl",
    object_choices,
)

if selected_object == "Alle":
    selected_objects = objects
else:
    selected_index = object_choices.index(selected_object) - 1
    selected_objects = [objects[selected_index]]

frame = None
masks = {}
visible_ids = set()

if mode == "Frame":
    frames = frame_dirs(scene_dir)

    if not frames:
        st.error("Keine Frames gefunden.")
        st.stop()

    frame_dir = st.sidebar.selectbox(
        "Frame",
        frames,
        format_func=lambda path: path.name,
    )

    only_visible_objects = st.sidebar.checkbox(
        "Nur sichtbare Objekte",
        value=True,
    )
    only_visible_grasps = st.sidebar.checkbox(
        "Nur sichtbare Griffe",
        value=True,
    )
    remove_background = st.sidebar.checkbox(
        "Hintergrund aus Tiefe und Punktwolke entfernen",
        value=True,
    )
    show_cloud = st.sidebar.checkbox(
        "RGB-D-Punktwolke",
        value=True,
    )
    show_camera = st.sidebar.checkbox(
        "Kamera anzeigen",
        value=True,
    )

    min_visible_pixels = st.sidebar.number_input(
        "Minimale Objektpixel",
        min_value=1,
        value=50,
    )
    visibility_margin = st.sidebar.number_input(
        "Sichtbarkeitstoleranz [m]",
        min_value=0.0,
        value=0.01,
        step=0.005,
        format="%.3f",
    )
    patch = st.sidebar.number_input(
        "Tiefen-Patch-Halbreite [Pixel]",
        min_value=0,
        max_value=20,
        value=3,
    )
    max_points = st.sidebar.slider(
        "Max. RGB-D-Punkte",
        min_value=1000,
        max_value=30000,
        value=8000,
        step=1000,
    )
    min_depth = st.sidebar.number_input(
        "Minimale Tiefe [m]",
        min_value=0.0,
        value=0.1,
        step=0.05,
    )
    max_depth = st.sidebar.number_input(
        "Maximale Tiefe [m]",
        min_value=0.01,
        value=3.0,
        step=0.1,
    )
    cmap_name = st.sidebar.selectbox(
        "Tiefen-Farbkarte",
        ["magma", "viridis", "inferno", "plasma", "gray", "turbo"],
    )

    if max_depth <= min_depth:
        st.error("Maximale Tiefe muss größer als minimale Tiefe sein.")
        st.stop()

    try:
        suffix = frame_suffix(frame_dir)

        paths = [
            frame_dir / f"rgb_{suffix}.png",
            frame_dir / f"depth_{suffix}.png",
            frame_dir / f"camera_params_{suffix}.json",
            frame_dir / f"semantic_segmentation_{suffix}.png",
            frame_dir / f"semantic_segmentation_labels_{suffix}.json",
        ]

        frame = load_frame(
            str(frame_dir),
            *(path.stat().st_mtime_ns for path in paths),
        )
        masks = parse_segmentation(
            frame["segmentation"],
            frame["labels"],
        )
        visible_ids = visible_asset_ids(
            masks,
            int(min_visible_pixels),
        )

    except Exception as exc:
        st.error(f"Frame konnte nicht geladen werden: {exc}")
        st.stop()

    if only_visible_objects:
        selected_objects = [
            item
            for item in selected_objects
            if item["asset_id"] in visible_ids
        ]

fig = go.Figure()
warnings = []
shown_grasps = 0

if show_world_axes:
    add_axes(
        fig,
        np.zeros(3),
        np.eye(3),
        axis_length,
        "Welt",
    )

if show_table and metadata["table"] is not None:
    try:
        vertices, faces, obj_path, original_faces = world_mesh(
            metadata["table"],
            ASSETS_ROOT,
            max_mesh_faces,
        )
        print(
            f"[MESH] Tisch {obj_path.name}: "
            f"{original_faces} -> {len(faces)} Dreiecke",
            flush=True,
        )
        add_mesh(
            fig,
            vertices,
            faces,
            f"Tisch: {obj_path.name}",
            "saddlebrown",
            0.65,
        )
    except Exception as exc:
        warnings.append(f"Tisch: {exc}")

palette = [
    "orange",
    "cornflowerblue",
    "orchid",
    "mediumseagreen",
    "salmon",
    "goldenrod",
    "steelblue",
    "violet",
    "turquoise",
    "coral",
]

for index, item in enumerate(selected_objects):
    try:
        points, pc_path = world_asset_pointcloud(
            item,
            ASSET_PC_ROOT,
        )

        print(
            f'[POINTCLOUD] {item["yaml_key"]} / {pc_path.name}: '
            f"{len(points)} Punkte",
            flush=True,
        )

        fig.add_trace(
            go.Scatter3d(
                x=points[:, 0],
                y=points[:, 1],
                z=points[:, 2],
                mode="markers",
                marker={
                    "size": 3,
                    "color": palette[index % len(palette)],
                },
                name=(
                    f'{item["yaml_key"]}: {item["asset_id"]} '
                    f'(Loader-Key {item["loader_key"]})'
                ),
                hoverinfo="name",
            )
        )

    except Exception as exc:
        warnings.append(
            f'{item["yaml_key"]}: Punktwolke konnte nicht '
            f"geladen werden: {exc}"
        )

    if show_object_axes:
        add_axes(
            fig,
            item["position"],
            item["rotation"],
            axis_length,
            item["yaml_key"],
        )

    if max_grasps == 0:
        continue

    try:
        grasps = grasps_for_object(
            grasp_dataset,
            item,
            FINGER_LENGTH,
        )
    except Exception as exc:
        warnings.append(f'Griffe {item["yaml_key"]}: {exc}')
        continue

    count = 0

    for grasp in grasps:
        score = grasp["score"]

        if score is None:
            if not show_invalid:
                continue
            color = "gray"
        elif score >= 0.5:
            if not show_good:
                continue
            color = "lime"
        else:
            if not show_bad:
                continue
            color = "red"

        if mode == "Frame" and only_visible_grasps:
            if item["asset_id"] not in visible_ids:
                continue

            if not is_visible_grasp(
                grasp,
                frame,
                float(visibility_margin),
                int(patch),
            ):
                continue

        add_grasp(
            fig,
            grasp,
            color,
            grasp_width,
            FINGER_LENGTH,
            show_grasp_axes,
            axis_length,
        )

        count += 1
        shown_grasps += 1

        if count >= max_grasps:
            break

if mode == "Frame":
    if show_cloud:
        points, colors = rgbd_world_points(
            frame,
            masks,
            remove_background,
            max_points,
            min_depth,
            max_depth,
        )

        if len(points):
            color_strings = [
                f"rgb({int(r)},{int(g)},{int(b)})"
                for r, g, b in colors
            ]

            fig.add_trace(
                go.Scatter3d(
                    x=points[:, 0],
                    y=points[:, 1],
                    z=points[:, 2],
                    mode="markers",
                    marker={
                        "size": 2,
                        "color": color_strings,
                    },
                    name="RGB-D",
                    hoverinfo="skip",
                )
            )

    if show_camera:
        add_camera_frustum(fig, frame, length=0.15)
        add_axes(
            fig,
            frame["camera_to_world"][:3, 3],
            frame["camera_to_world"][:3, :3],
            axis_length,
            "Kamera",
        )

fig.update_layout(
    height=850,
    margin={"l": 0, "r": 0, "t": 0, "b": 0},
    scene={
        "aspectmode": "data",
        "xaxis_title": "Welt X [m]",
        "yaxis_title": "Welt Y [m]",
        "zaxis_title": "Welt Z [m]",
    },
    uirevision=f"{kind}-{scene_dir.name}",
)

left, right = st.columns([3, 2])

with left:
    st.plotly_chart(
        fig,
        use_container_width=True,
    )

    st.caption(
        f"Angezeigte Griffe: {shown_grasps}. "
        "Grün: gut; Rot: schlecht; Grau: Score ungültig."
    )

    st.subheader("Griff-Diagnose")

    try:
        diagnostic_rows, unmatched_keys = build_grasp_diagnostics(
            objects=objects,
            selected_objects=selected_objects,
            dataset=grasp_dataset,
            frame=frame,
            visible_ids=visible_ids,
            mode=mode,
            show_good=show_good,
            show_bad=show_bad,
            show_invalid=show_invalid,
            only_visible_grasps=(
                only_visible_grasps
                if mode == "Frame"
                else False
            ),
            visibility_margin=(
                float(visibility_margin)
                if mode == "Frame"
                else 0.01
            ),
            patch=(
                int(patch)
                if mode == "Frame"
                else 3
            ),
            max_grasps=max_grasps,
        )

        st.dataframe(
            diagnostic_rows,
            hide_index=True,
            use_container_width=True,
        )

        if unmatched_keys:
            st.warning(
                "dataset.json enthält Griff-Keys ohne Zuordnung "
                f"im aktuellen Viewer: {unmatched_keys}"
            )

        expected_total = sum(
            row["Erwartet gezeichnet"]
            for row in diagnostic_rows
        )

        if expected_total != shown_grasps:
            st.warning(
                "Diagnose und Plot unterscheiden sich: "
                f"erwartet={expected_total}, "
                f"gezeichnet={shown_grasps}. "
                "Bitte den Debug-Bericht senden."
            )

        st.caption(
            "Der Abstand zum Objektursprung ist nur ein Diagnosewert "
            "und beweist keine korrekte Objektzuordnung."
        )

        if st.button("Debug-Bericht ins Server-Terminal schreiben"):
            report = {
                "scene": scene_dir.name,
                "kind": kind,
                "mode": mode,
                "frame": (
                    frame_dir.name if mode == "Frame" else None
                ),
                "dataset_json_grasp_keys": {
                    str(key): (
                        len(value)
                        if isinstance(value, dict)
                        else "kein Dictionary"
                    )
                    for key, value in (
                        grasp_dataset.get("grasp", {}).items()
                    )
                },
                "unmatched_dataset_keys": unmatched_keys,
                "visible_asset_ids": sorted(visible_ids),
                "settings": {
                    "show_good": show_good,
                    "show_bad": show_bad,
                    "show_invalid": show_invalid,
                    "max_grasps_per_object": max_grasps,
                    "only_visible_objects": (
                        only_visible_objects
                        if mode == "Frame"
                        else None
                    ),
                    "only_visible_grasps": (
                        only_visible_grasps
                        if mode == "Frame"
                        else None
                    ),
                    "visibility_margin_m": (
                        float(visibility_margin)
                        if mode == "Frame"
                        else None
                    ),
                    "depth_patch_half_width_px": (
                        int(patch)
                        if mode == "Frame"
                        else None
                    ),
                },
                "shown_grasps": shown_grasps,
                "expected_grasps": expected_total,
                "asset_warnings": warnings,
                "objects": diagnostic_rows,
            }

            print(
                "\n========== GRASPIT DEBUG START ==========",
                flush=True,
            )
            print(
                json.dumps(
                    report,
                    indent=2,
                    ensure_ascii=False,
                ),
                flush=True,
            )
            print(
                "========== GRASPIT DEBUG END ==========\n",
                flush=True,
            )

            st.success(
                "Debug-Bericht wurde im Server-Terminal ausgegeben."
            )

    except Exception as exc:
        st.error(f"Griff-Diagnose fehlgeschlagen: {exc}")

    for warning in warnings:
        st.warning(warning)

with right:
    st.subheader("Historische Objektzuordnung")

    st.dataframe(
        [
            {
                "YAML-Key": item["yaml_key"],
                "Asset-ID": item["asset_id"],
                "Loader-Key": item["loader_key"],
                "Anzahl Rohgriffe": len(
                    grasp_dataset.get("grasp", {}).get(
                        item["loader_key"],
                        {},
                    )
                ),
            }
            for item in objects
        ],
        hide_index=True,
        use_container_width=True,
    )

    if mode == "Frame":
        st.subheader("RGB")
        st.image(
            frame["rgb"],
            use_container_width=True,
        )

        st.subheader("Tiefe")
        st.image(
            depth_image(
                frame["depth_m"],
                masks,
                remove_background,
                min_depth,
                max_depth,
                cmap_name,
            ),
            use_container_width=True,
        )

        st.subheader("Segmentierung")
        seg_image, legend = segmentation_image(
            masks,
            frame["depth_m"].shape,
        )

        st.image(
            seg_image,
            use_container_width=True,
        )

        st.dataframe(
            [
                {
                    "Klasse": class_name,
                    "Farbe RGB": str(color),
                    "Pixel": pixels,
                }
                for class_name, color, pixels in legend
            ],
            hide_index=True,
            use_container_width=True,
        )

st.info(
    "Debug-Modus: keine HDF5-Erzeugung und keine gespeicherten "
    "Griff-Caches. Die Tiefen-Sichtbarkeit wird für den ausgewählten "
    "Frame aus dem Original-Tiefenbild berechnet."
)