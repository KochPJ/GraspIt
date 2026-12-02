#!/usr/bin/env python3
"""
Konvertiert importierte OptiSim-Szenen in GraspIT-Release-HDF5.

Eingabe:
    <dataset-root>/synt_scenes/scene_00000/...
    <assets-root>/...

Ausgabe:
    <dataset-root>/synt_scenes/scene_00000/rscene_00000.hdf5

Eigenschaften:
    - Original-RGB, Originaltiefe und Segmentierung als PNG-Bytes.
    - depth_<index>.png wird verwendet; depth.png wird ignoriert.
    - Alte frame_grasps.npz werden nicht gelesen.
    - OBJ-Geometrie und YAML-Objektpose werden gespeichert.
    - Griffe werden einmal pro Szene gespeichert.
    - Sichtbare Good-/Bad-Griff-IDs werden pro Frame neu berechnet.
    - Slip-XYZ und Slip-RPY werden pro Griff, Stufe und Achse gespeichert.
    - Die alte Score-Logik bleibt vorerst unverändert.
    - HDF5 wird temporär erstellt und nach Erfolg atomar ersetzt.

Koordinaten:
    - OBJ-Punkte: lokaler Objektframe, ohne zusätzlichen Achsenflip.
    - YAML-Pose: Objekt -> Welt.
    - Roh-Griffpose: Fingerspitzen -> Welt.
    - Release-Griffpose: Palm -> Welt.
    - Kamera: USD/OpenGL -> OpenCV über Rx(pi).

Slip:
    - slip_xyz: [N, 4, 3]
    - slip_rpy: [N, 4, 3]
    - null wird numerisch als NaN gespeichert.
    - Originaleintrag bleibt zusätzlich als JSON erhalten.
"""

from __future__ import annotations

import argparse
import ast
import fcntl
import hashlib
import json
import os
import re
import sqlite3
import sys
import tempfile
from pathlib import Path

import h5py
import numpy as np
import trimesh
import yaml
from PIL import Image

from scripts.graspit_geometry import (
    camera_intrinsics,
    camera_transforms,
    fingertips_to_palm,
    object_pose_from_yaml,
    palm_visible_in_depth,
    validate_transform,
)


SCHEMA_VERSION = "graspit-release-v1"
CONVERTER_VERSION = "1.1.0"

FRAME_RE = re.compile(r"frame_(\d+)$")
RGB_RE = re.compile(r"rgb_(\d+)\.png$")

STRING_DTYPE = h5py.string_dtype(encoding="utf-8")

DEFAULT_DEPTH_SCALE = 1.0 / 5000.0
DEFAULT_FINGER_LENGTH = 0.05


# ---------------------------------------------------------------------
# Allgemeine Helfer
# ---------------------------------------------------------------------

def numeric_key(value):
    value = str(value)

    if value.isdigit():
        return 0, int(value)

    return 1, value


def read_json(path: Path):
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def read_image(path: Path, mode: str | None = None) -> np.ndarray:
    with Image.open(path) as image:
        if mode is not None:
            image = image.convert(mode)

        return np.array(image)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()

    with path.open("rb") as handle:
        while True:
            block = handle.read(4 * 1024 * 1024)

            if not block:
                break

            digest.update(block)

    return digest.hexdigest()


def scene_directory(root: Path, kind: str, scene_id: int) -> Path:
    formatted = f"{scene_id:05d}"

    if kind == "synt":
        return root / "synt_scenes" / f"scene_{formatted}"

    if kind == "real":
        return root / "real_scenes" / f"rscene_{formatted}"

    raise ValueError(f"Unbekannter Datensatztyp: {kind}")


def list_scene_ids(
    root: Path,
    kind: str,
    selected: list[int] | None,
) -> list[tuple[int, str]]:
    db_path = root / "import_index.sqlite3"

    if not db_path.is_file():
        raise FileNotFoundError(f"Import-LUT fehlt: {db_path}")

    db = sqlite3.connect(
        f"{db_path.resolve().as_uri()}?mode=ro",
        uri=True,
    )

    try:
        rows = db.execute(
            """
            SELECT scene_id, version_sha256
            FROM scenes
            WHERE kind = ?
              AND version_sha256 IS NOT NULL
            ORDER BY scene_id
            """,
            (kind,),
        ).fetchall()
    finally:
        db.close()

    available = {
        int(scene_id): str(version)
        for scene_id, version in rows
    }

    if selected is None:
        return sorted(available.items())

    missing = sorted(set(selected) - set(available))

    if missing:
        raise ValueError(
            f"Unbekannte oder nicht vollständig importierte "
            f"Szenen-IDs: {missing}"
        )

    return [
        (scene_id, available[scene_id])
        for scene_id in sorted(set(selected))
    ]


# ---------------------------------------------------------------------
# Szene und Objektzuordnung
# ---------------------------------------------------------------------

def asset_id_from_entry(entry: dict) -> str | None:
    """
    Ermittelt die Asset-ID wie im historischen GraspItDataset.

    Zuerst:
        /assets/<id>/...

    Fallback:
        erste Ziffernfolge im Namen
    """
    file_path = str(entry.get("file_path", ""))

    match = re.search(r"/assets/(\d+)/", file_path)

    if match:
        return match.group(1)

    name = str(entry.get("name", ""))
    match = re.search(r"(\d+)", name)

    return match.group(1) if match else None


def parse_scene_yaml(path: Path) -> tuple[list[dict], dict | None]:
    with path.open("r", encoding="utf-8") as handle:
        scene = yaml.safe_load(handle)

    if not isinstance(scene, dict):
        raise ValueError("scene.yaml enthält kein Dictionary")

    objects = []
    table = None
    seen_asset_ids = set()
    loader_index = 0

    for yaml_key, entry in scene.items():
        if not isinstance(entry, dict):
            continue

        required = ("file_path", "position", "orientation")

        if not all(key in entry for key in required):
            continue

        is_table = (
            str(yaml_key).strip().lower() == "table"
            or str(entry.get("name", "")).strip().lower() == "table"
        )

        transform, scale = object_pose_from_yaml(entry)

        item = {
            "yaml_key": str(yaml_key),
            "name": str(entry.get("name", yaml_key)),
            "file_path": str(entry["file_path"]),
            "transform": transform,
            "scale": scale,
            "is_table": is_table,
        }

        if is_table:
            if table is not None:
                raise ValueError(
                    "Mehr als ein Tisch-Eintrag in scene.yaml"
                )

            table = item
            continue

        asset_id = asset_id_from_entry(entry)

        if asset_id is None:
            # Entspricht dem historischen Loader: Einträge ohne
            # erkennbare Asset-ID werden übersprungen.
            continue

        if asset_id in seen_asset_ids:
            raise ValueError(
                f"Asset-ID {asset_id} kommt mehrfach vor. "
                "Die historische Zuordnung über Asset-ID ist "
                "für diese Szene mehrdeutig."
            )

        seen_asset_ids.add(asset_id)

        item["asset_id"] = asset_id

        # Historischer Loader:
        # obj_key = fortlaufender Index der akzeptierten YAML-Einträge.
        item["loader_key"] = str(loader_index)

        objects.append(item)
        loader_index += 1

    return objects, table


def resolve_obj(item: dict, assets_root: Path) -> Path:
    """
    Bestimmt die OBJ-Datei innerhalb des read-only Asset-Mounts.

    Objekt:
        /share/assets/103047/103047.usd
        -> <assets_root>/103047/103047.obj

    Tisch:
        /share/assets/Midtown/Midtown.obj
        -> <assets_root>/Midtown/Midtown.obj
    """
    source = item["file_path"]
    marker = "/assets/"

    if marker not in source:
        raise ValueError(
            f"Asset-Pfad enthält kein {marker!r}: {source}"
        )

    relative_text = source.split(marker, 1)[1]
    relative = Path(relative_text)

    if relative.is_absolute() or ".." in relative.parts:
        raise ValueError(
            f"Unsicherer relativer Asset-Pfad: {relative}"
        )

    if item["is_table"]:
        candidate = assets_root / relative

        if candidate.suffix.lower() != ".obj":
            candidate = candidate.with_suffix(".obj")

        if not candidate.is_file():
            raise FileNotFoundError(
                f"Tisch-OBJ nicht gefunden: {candidate}"
            )

        return candidate

    asset_dir = assets_root / item["asset_id"]
    preferred = asset_dir / f'{item["asset_id"]}.obj'

    if preferred.is_file():
        return preferred

    candidates = sorted(asset_dir.glob("*.obj"))

    if not candidates:
        raise FileNotFoundError(
            f"Keine OBJ-Datei gefunden in {asset_dir}"
        )

    if len(candidates) > 1:
        raise ValueError(
            f"Mehrere OBJ-Dateien in {asset_dir}; "
            f"keine eindeutige Auswahl: {candidates}"
        )

    return candidates[0]


def load_mesh(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """
    Lädt OBJ-Dreiecksgeometrie.

    Die lokalen Scene-Graph-Transformationen eines trimesh.Scene
    werden berücksichtigt. Es wird kein zusätzlicher Achsenflip
    angewendet.

    Materialien und Texturen werden derzeit nicht gespeichert.
    """
    loaded = trimesh.load(
        path,
        force="scene",
        process=False,
    )

    if isinstance(loaded, trimesh.Scene):
        parts = []

        for node_name in loaded.graph.nodes_geometry:
            transform, geometry_name = loaded.graph[node_name]
            geometry = loaded.geometry[geometry_name].copy()
            geometry.apply_transform(transform)
            parts.append(geometry)

        if not parts:
            raise ValueError(
                f"Keine Mesh-Geometrie in {path}"
            )

        mesh = trimesh.util.concatenate(parts)

    elif isinstance(loaded, trimesh.Trimesh):
        mesh = loaded

    else:
        raise ValueError(
            f"Nicht unterstützte Geometrie in {path}: "
            f"{type(loaded)}"
        )

    vertices = np.asarray(mesh.vertices, dtype=np.float64)
    faces = np.asarray(mesh.faces, dtype=np.int64)

    if (
        vertices.ndim != 2
        or vertices.shape[1] != 3
        or len(vertices) == 0
        or not np.isfinite(vertices).all()
    ):
        raise ValueError(
            f"Ungültige Mesh-Vertices in {path}"
        )

    if (
        faces.ndim != 2
        or faces.shape[1] != 3
        or len(faces) == 0
    ):
        raise ValueError(
            f"Keine gültigen Dreiecksflächen in {path}"
        )

    if np.any(faces < 0) or np.any(faces >= len(vertices)):
        raise ValueError(
            f"Ungültige Vertex-Indizes in {path}"
        )

    return vertices, faces


# ---------------------------------------------------------------------
# Historische Score-Logik
# ---------------------------------------------------------------------

def flatten_numbers(value):
    """
    Sammelt alle nicht-null numerischen Werte rekursiv.
    """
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


def historical_score(
    dataset: dict,
    object_key: str,
    grasp_key: str,
) -> tuple[float, int]:
    """
    Score-Logik aus dem historischen GraspItDataset.

    category:
         1 = good
         0 = bad
        -1 = nicht auswertbarer Score

    Wichtig:
    Die historische if-/elif-Struktur bleibt bewusst erhalten.
    Sie ist nicht identisch mit der im Paper beschriebenen
    stufenweisen Penalty-Regel.
    """
    slip_root = dataset.get("slip", {})

    if not isinstance(slip_root, dict):
        return np.nan, -1

    object_slips = slip_root.get(object_key, {})

    if not isinstance(object_slips, dict):
        return np.nan, -1

    if grasp_key not in object_slips:
        return 0.0, 0

    try:
        slip_xyz, slip_rpy = object_slips[grasp_key]

        score = 1.0

        if slip_xyz[0][0] is None:
            score = 0.0

        # Diese Struktur entspricht dem alten Loader.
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
                return np.nan, -1

            if max(xyz_values) > 0.02:
                score -= 0.25 / 3.0

            if max(rpy_values) > 10.0:
                score -= 0.25 / 3.0

        category = 1 if score >= 0.5 else 0

        return float(score), category

    except (TypeError, ValueError, IndexError, KeyError):
        return np.nan, -1


# ---------------------------------------------------------------------
# Slip-Werte
# ---------------------------------------------------------------------

def parse_slip_entry(
    dataset: dict,
    object_key: str,
    grasp_key: str,
):
    """
    Liest den Slip-Eintrag eines Griffs.

    Erwartetes Format:
        slip[0]: Positions-Slip [4 Stufen][XYZ]
        slip[1]: Orientierungs-Slip [4 Stufen][RPY]

    Rückgabe:
        xyz:         float64 [4, 3], fehlende Werte = NaN
        rpy:         float64 [4, 3], fehlende Werte = NaN
        present:     bool, ob der Slip-Key existiert
        parse_valid: bool, ob die erwartete Struktur vorliegt
        raw_json:    JSON-String; leer, wenn der Key fehlt

    Vorhandene, aber nicht parsebare Einträge bleiben als raw_json
    erhalten.
    """
    empty_xyz = np.full((4, 3), np.nan, dtype=np.float64)
    empty_rpy = np.full((4, 3), np.nan, dtype=np.float64)

    slip_root = dataset.get("slip", {})

    if not isinstance(slip_root, dict):
        raise ValueError(
            "dataset.json['slip'] ist kein Dictionary"
        )

    object_slips = slip_root.get(object_key, {})

    if not isinstance(object_slips, dict):
        raise ValueError(
            f"Slip-Daten für Objekt {object_key} "
            "sind kein Dictionary"
        )

    if grasp_key not in object_slips:
        return empty_xyz, empty_rpy, False, False, ""

    raw = object_slips[grasp_key]

    try:
        raw_json = json.dumps(
            raw,
            ensure_ascii=False,
            separators=(",", ":"),
            allow_nan=False,
        )
    except (TypeError, ValueError) as exc:
        raise ValueError(
            f"Slip {object_key}/{grasp_key} ist nicht als "
            "standardkonformes JSON speicherbar"
        ) from exc

    def parse_component(component):
        result = np.full((4, 3), np.nan, dtype=np.float64)

        if not isinstance(component, list) or len(component) != 4:
            raise ValueError("Vier Slip-Stufen erwartet")

        for stage_index, stage in enumerate(component):
            if not isinstance(stage, list) or len(stage) != 3:
                raise ValueError(
                    f"Stufe {stage_index}: drei Achsenwerte erwartet"
                )

            for axis_index, value in enumerate(stage):
                if value is None:
                    continue

                if isinstance(value, bool):
                    raise ValueError(
                        "Boolescher Wert ist kein gültiger Slip-Wert"
                    )

                number = float(value)

                if not np.isfinite(number):
                    raise ValueError(
                        "Nicht-endlicher Slip-Wert"
                    )

                result[stage_index, axis_index] = number

        return result

    try:
        if not isinstance(raw, list) or len(raw) != 2:
            raise ValueError(
                "Slip-Eintrag muss [xyz, rpy] enthalten"
            )

        xyz = parse_component(raw[0])
        rpy = parse_component(raw[1])

        return xyz, rpy, True, True, raw_json

    except (TypeError, ValueError):
        return (
            empty_xyz,
            empty_rpy,
            True,
            False,
            raw_json,
        )


# ---------------------------------------------------------------------
# Griffpool
# ---------------------------------------------------------------------

def make_grasp_pool(
    dataset: dict,
    objects: list[dict],
    finger_length: float,
):
    raw = dataset.get("grasp", {})

    if not isinstance(raw, dict):
        raise ValueError(
            "dataset.json['grasp'] ist kein Dictionary"
        )

    object_by_loader_key = {
        item["loader_key"]: index
        for index, item in enumerate(objects)
    }

    rows = []
    rejected = 0

    for object_key in sorted(raw, key=numeric_key):
        object_key = str(object_key)

        if object_key not in object_by_loader_key:
            raise ValueError(
                f"Griff-Key {object_key} hat keine YAML-Zuordnung "
                "nach historischer Loader-Reihenfolge"
            )

        raw_grasps = raw[object_key]

        if not isinstance(raw_grasps, dict):
            raise ValueError(
                f"Griffe für Key {object_key} sind kein Dictionary"
            )

        for grasp_key in sorted(raw_grasps, key=numeric_key):
            grasp_key = str(grasp_key)

            try:
                source_transform = validate_transform(
                    np.asarray(
                        raw_grasps[grasp_key],
                        dtype=np.float64,
                    ),
                    f"Griff {object_key}/{grasp_key}",
                )
            except (ValueError, TypeError):
                rejected += 1
                continue

            palm_transform = fingertips_to_palm(
                source_transform,
                finger_length,
            )

            score, category = historical_score(
                dataset,
                object_key,
                grasp_key,
            )

            (
                slip_xyz,
                slip_rpy,
                slip_present,
                slip_parse_valid,
                slip_raw_json,
            ) = parse_slip_entry(
                dataset,
                object_key,
                grasp_key,
            )

            rows.append(
                {
                    "object_index": object_by_loader_key[object_key],
                    "source_object_key": object_key,
                    "source_grasp_key": grasp_key,
                    "source_transform": source_transform,
                    "palm_transform": palm_transform,
                    "score": score,
                    "category": category,
                    "slip_xyz": slip_xyz,
                    "slip_rpy": slip_rpy,
                    "slip_present": slip_present,
                    "slip_parse_valid": slip_parse_valid,
                    "slip_raw_json": slip_raw_json,
                }
            )

    return rows, rejected


# ---------------------------------------------------------------------
# Frame-Dateien und Segmentierung
# ---------------------------------------------------------------------

def frame_files(frame_dir: Path) -> dict[str, Path]:
    rgb_files = []

    for path in frame_dir.iterdir():
        match = RGB_RE.fullmatch(path.name)

        if path.is_file() and match:
            rgb_files.append((path, match.group(1)))

    if len(rgb_files) != 1:
        raise ValueError(
            f"Genau eine RGB-Datei erwartet in {frame_dir}; "
            f"gefunden: {rgb_files}"
        )

    rgb_path, suffix = rgb_files[0]

    files = {
        "rgb": rgb_path,
        "depth": frame_dir / f"depth_{suffix}.png",
        "segmentation": (
            frame_dir / f"semantic_segmentation_{suffix}.png"
        ),
        "labels": (
            frame_dir / f"semantic_segmentation_labels_{suffix}.json"
        ),
        "camera": (
            frame_dir / f"camera_params_{suffix}.json"
        ),
    }

    for name, path in files.items():
        if not path.is_file():
            raise FileNotFoundError(
                f"Frame-Datei {name} fehlt: {path}"
            )

    return files


def parse_segmentation(
    segmentation: np.ndarray,
    labels: dict,
) -> dict[str, int]:
    """
    Liefert Asset-ID -> sichtbare Pixelzahl.

    Mehrere Segmentierungsfarben derselben Klasse werden addiert.
    """
    counts = {}

    for color_text, entry in labels.items():
        if not isinstance(entry, dict):
            continue

        class_name = str(
            entry.get("class", "")
        ).strip().lower()

        match = re.fullmatch(r"object(\d+)", class_name)

        if not match:
            continue

        try:
            color = tuple(ast.literal_eval(color_text))
        except (SyntaxError, ValueError, TypeError):
            continue

        if len(color) >= 4:
            expected = np.asarray(
                color[:4],
                dtype=np.uint8,
            )
            mask = np.all(
                segmentation[:, :, :4] == expected,
                axis=2,
            )

        elif len(color) >= 3:
            expected = np.asarray(
                color[:3],
                dtype=np.uint8,
            )
            mask = np.all(
                segmentation[:, :, :3] == expected,
                axis=2,
            )

        else:
            continue

        asset_id = match.group(1)

        counts[asset_id] = (
            counts.get(asset_id, 0) + int(mask.sum())
        )

    return counts


# ---------------------------------------------------------------------
# HDF5-Schreiben
# ---------------------------------------------------------------------

def write_blob(
    group: h5py.Group,
    name: str,
    path: Path,
) -> None:
    """
    Speichert Originaldateibytes unverändert.

    PNG-Dateien sind bereits komprimiert und erhalten keine
    zusätzliche HDF5-Kompression.
    """
    data = np.frombuffer(
        path.read_bytes(),
        dtype=np.uint8,
    )

    group.create_dataset(
        name,
        data=data,
        dtype=np.uint8,
    )


def write_string_array(
    group: h5py.Group,
    name: str,
    values: list[str],
) -> None:
    group.create_dataset(
        name,
        data=np.asarray(values, dtype=object),
        dtype=STRING_DTYPE,
    )


def write_mesh_group(
    group: h5py.Group,
    item: dict,
    asset_path: Path,
    assets_root: Path,
) -> None:
    vertices, faces = load_mesh(asset_path)

    group.attrs["yaml_key"] = item["yaml_key"]
    group.attrs["name"] = item["name"]
    group.attrs["source_obj"] = str(
        asset_path.relative_to(assets_root)
    )
    group.attrs["source_obj_sha256"] = sha256_file(asset_path)

    if not item["is_table"]:
        group.attrs["asset_id"] = item["asset_id"]
        group.attrs["loader_key"] = item["loader_key"]

    group.create_dataset(
        "T_world_object",
        data=item["transform"],
        dtype=np.float64,
    )
    group.create_dataset(
        "scale",
        data=item["scale"],
        dtype=np.float64,
    )
    group.create_dataset(
        "vertices",
        data=vertices,
        dtype=np.float64,
        compression="gzip",
        compression_opts=4,
        shuffle=True,
    )
    group.create_dataset(
        "faces",
        data=faces,
        dtype=np.int64,
        compression="gzip",
        compression_opts=4,
        shuffle=True,
    )


def write_scene_hdf5(
    output_path: Path,
    scene_dir: Path,
    assets_root: Path,
    kind: str,
    scene_id: int,
    import_version: str,
    args,
) -> None:
    scene_yaml_path = scene_dir / "scene.yaml"
    dataset_json_path = scene_dir / "dataset.json"

    if not scene_yaml_path.is_file():
        raise FileNotFoundError(scene_yaml_path)

    if not dataset_json_path.is_file():
        raise FileNotFoundError(dataset_json_path)

    objects, table = parse_scene_yaml(scene_yaml_path)
    dataset = read_json(dataset_json_path)

    if not isinstance(dataset, dict):
        raise ValueError(
            "dataset.json enthält kein Dictionary"
        )

    rows, rejected = make_grasp_pool(
        dataset,
        objects,
        args.finger_length,
    )

    frames_dir = scene_dir / "frames"

    if not frames_dir.is_dir():
        raise FileNotFoundError(
            f"Frame-Ordner fehlt: {frames_dir}"
        )

    frames = sorted(
        (
            path
            for path in frames_dir.iterdir()
            if path.is_dir() and FRAME_RE.fullmatch(path.name)
        ),
        key=lambda path: int(
            FRAME_RE.fullmatch(path.name).group(1)
        ),
    )

    if not frames:
        raise ValueError(
            f"Keine Frames gefunden in {frames_dir}"
        )

    asset_paths = [
        resolve_obj(item, assets_root)
        for item in objects
    ]

    table_path = (
        resolve_obj(table, assets_root)
        if table is not None
        else None
    )

    with h5py.File(output_path, "w") as h5:
        # -------------------------------------------------------------
        # Allgemeine Metadaten
        # -------------------------------------------------------------
        h5.attrs["schema_version"] = SCHEMA_VERSION
        h5.attrs["converter_version"] = CONVERTER_VERSION
        h5.attrs["complete"] = False

        h5.attrs["kind"] = kind
        h5.attrs["scene_id"] = scene_id
        h5.attrs["import_version_sha256"] = import_version

        h5.attrs["depth_scale_m_per_unit"] = args.depth_scale
        h5.attrs["finger_length_m"] = args.finger_length
        h5.attrs["visibility_margin_m"] = args.margin
        h5.attrs["visibility_patch"] = args.patch
        h5.attrs["min_visible_pixels"] = args.min_visible_pixels

        h5.attrs["camera_convention"] = (
            "OpenCV: +X right, +Y down, +Z forward"
        )
        h5.attrs["grasp_origin"] = "palm"
        h5.attrs["grasp_width_axis"] = "+Y"
        h5.attrs["grasp_forward_axis"] = "+Z"
        h5.attrs["source_grasp_origin"] = "fingertips"
        h5.attrs["asset_extra_axis_flip"] = "none"

        h5.attrs["rejected_grasp_matrices"] = rejected

        # -------------------------------------------------------------
        # Szene und Asset-Geometrie
        # -------------------------------------------------------------
        scene_group = h5.create_group("scene")
        object_group = scene_group.create_group("objects")

        for index, (item, asset_path) in enumerate(
            zip(objects, asset_paths)
        ):
            group = object_group.create_group(str(index))

            write_mesh_group(
                group,
                item,
                asset_path,
                assets_root,
            )

        if table is not None:
            group = scene_group.create_group("table")

            write_mesh_group(
                group,
                table,
                table_path,
                assets_root,
            )

        # -------------------------------------------------------------
        # Griffpool
        # -------------------------------------------------------------
        grasp_group = h5.create_group("grasps")
        count = len(rows)

        ids = np.arange(count, dtype=np.uint64)

        object_indices = np.asarray(
            [row["object_index"] for row in rows],
            dtype=np.int32,
        )
        scores = np.asarray(
            [row["score"] for row in rows],
            dtype=np.float32,
        )
        categories = np.asarray(
            [row["category"] for row in rows],
            dtype=np.int8,
        )

        if rows:
            source_transforms = np.stack(
                [row["source_transform"] for row in rows],
                axis=0,
            )
            palm_transforms = np.stack(
                [row["palm_transform"] for row in rows],
                axis=0,
            )
            slip_xyz = np.stack(
                [row["slip_xyz"] for row in rows],
                axis=0,
            )
            slip_rpy = np.stack(
                [row["slip_rpy"] for row in rows],
                axis=0,
            )
        else:
            source_transforms = np.empty(
                (0, 4, 4),
                dtype=np.float64,
            )
            palm_transforms = np.empty(
                (0, 4, 4),
                dtype=np.float64,
            )
            slip_xyz = np.empty(
                (0, 4, 3),
                dtype=np.float64,
            )
            slip_rpy = np.empty(
                (0, 4, 3),
                dtype=np.float64,
            )

        grasp_group.create_dataset(
            "id",
            data=ids,
            dtype=np.uint64,
        )
        grasp_group.create_dataset(
            "object_index",
            data=object_indices,
            dtype=np.int32,
        )
        grasp_group.create_dataset(
            "score",
            data=scores,
            dtype=np.float32,
        )
        grasp_group.create_dataset(
            "category",
            data=categories,
            dtype=np.int8,
        )
        grasp_group.create_dataset(
            "T_world_fingertips",
            data=source_transforms,
            dtype=np.float64,
        )
        grasp_group.create_dataset(
            "T_world_palm",
            data=palm_transforms,
            dtype=np.float64,
        )

        write_string_array(
            grasp_group,
            "source_object_key",
            [row["source_object_key"] for row in rows],
        )
        write_string_array(
            grasp_group,
            "source_grasp_key",
            [row["source_grasp_key"] for row in rows],
        )

        # -------------------------------------------------------------
        # Slip-Werte pro Griff, Stufe und Achse
        # -------------------------------------------------------------
        grasp_group.create_dataset(
            "slip_xyz",
            data=slip_xyz,
            dtype=np.float64,
        )
        grasp_group.create_dataset(
            "slip_rpy",
            data=slip_rpy,
            dtype=np.float64,
        )
        grasp_group.create_dataset(
            "slip_present",
            data=np.asarray(
                [row["slip_present"] for row in rows],
                dtype=np.bool_,
            ),
        )
        grasp_group.create_dataset(
            "slip_parse_valid",
            data=np.asarray(
                [row["slip_parse_valid"] for row in rows],
                dtype=np.bool_,
            ),
        )

        write_string_array(
            grasp_group,
            "slip_raw_json",
            [row["slip_raw_json"] for row in rows],
        )

        grasp_group.attrs["slip_stage_order_assumed"] = (
            "close,lift,horizontal,pendulum"
        )
        grasp_group.attrs["slip_xyz_axis_order"] = "x,y,z"
        grasp_group.attrs["slip_rpy_axis_order_assumed"] = (
            "roll,pitch,yaw"
        )
        grasp_group.attrs["slip_xyz_unit_assumed"] = "m"
        grasp_group.attrs["slip_rpy_unit_assumed"] = "degree"
        grasp_group.attrs["slip_coordinate_frame"] = "unknown"
        grasp_group.attrs["slip_euler_convention"] = "unknown"
        grasp_group.attrs["slip_missing_value"] = "NaN"
        grasp_group.attrs["score_rule"] = (
            "legacy_graspit_loader"
        )

        # -------------------------------------------------------------
        # Frames und sichtbare Griff-IDs
        # -------------------------------------------------------------
        frame_group = h5.create_group("frames")

        for frame_number, frame_dir in enumerate(frames, start=1):
            files = frame_files(frame_dir)

            camera = read_json(files["camera"])
            labels = read_json(files["labels"])

            rgb = read_image(
                files["rgb"],
                mode="RGB",
            )
            depth_raw = read_image(files["depth"])
            segmentation = read_image(
                files["segmentation"],
                mode="RGBA",
            )

            if depth_raw.ndim != 2:
                raise ValueError(
                    f"{frame_dir.name}: Tiefe ist nicht 2D"
                )

            height, width = depth_raw.shape

            if (
                rgb.shape[:2] != (height, width)
                or segmentation.shape[:2] != (height, width)
            ):
                raise ValueError(
                    f"{frame_dir.name}: RGB, Tiefe und "
                    "Segmentierung haben unterschiedliche Größen"
                )

            resolution = camera.get("renderProductResolution")

            if (
                resolution is None
                or tuple(map(int, resolution)) != (width, height)
            ):
                raise ValueError(
                    f"{frame_dir.name}: Kameraauflösung stimmt "
                    "nicht mit der Bildgröße überein"
                )

            intrinsics = camera_intrinsics(camera)

            (
                t_camera_world,
                t_world_camera,
            ) = camera_transforms(camera)

            # Originaltiefe, ohne Augmentation.
            depth_m = (
                depth_raw.astype(np.float64) * args.depth_scale
            )

            pixel_counts = parse_segmentation(
                segmentation,
                labels,
            )

            visible_object_indices = [
                index
                for index, item in enumerate(objects)
                if pixel_counts.get(item["asset_id"], 0)
                >= args.min_visible_pixels
            ]

            visible_objects = set(visible_object_indices)
            visible_grasp_ids = []

            for grasp_id, row in enumerate(rows):
                if row["category"] < 0:
                    continue

                if row["object_index"] not in visible_objects:
                    continue

                t_camera_palm = (
                    t_camera_world @ row["palm_transform"]
                )

                if palm_visible_in_depth(
                    t_camera_palm[:3, 3],
                    intrinsics,
                    depth_m,
                    margin_m=args.margin,
                    patch=args.patch,
                ):
                    visible_grasp_ids.append(grasp_id)

            visible_grasp_ids = np.asarray(
                visible_grasp_ids,
                dtype=np.int64,
            )

            group = frame_group.create_group(frame_dir.name)

            group.attrs["frame_index"] = int(
                FRAME_RE.fullmatch(frame_dir.name).group(1)
            )
            group.attrs["width"] = width
            group.attrs["height"] = height

            write_blob(group, "rgb_png", files["rgb"])
            write_blob(group, "depth_png", files["depth"])
            write_blob(
                group,
                "segmentation_png",
                files["segmentation"],
            )

            group.create_dataset(
                "segmentation_labels_json",
                data=json.dumps(
                    labels,
                    ensure_ascii=False,
                ),
                dtype=STRING_DTYPE,
            )
            group.create_dataset(
                "camera_params_json",
                data=json.dumps(
                    camera,
                    ensure_ascii=False,
                ),
                dtype=STRING_DTYPE,
            )

            group.create_dataset(
                "intrinsics",
                data=intrinsics,
                dtype=np.float64,
            )
            group.create_dataset(
                "T_camera_world",
                data=t_camera_world,
                dtype=np.float64,
            )
            group.create_dataset(
                "T_world_camera",
                data=t_world_camera,
                dtype=np.float64,
            )
            group.create_dataset(
                "visible_object_indices",
                data=np.asarray(
                    visible_object_indices,
                    dtype=np.int32,
                ),
            )

            for category, name in (
                (1, "visible_good_grasp_ids"),
                (0, "visible_bad_grasp_ids"),
            ):
                selected = visible_grasp_ids[
                    categories[visible_grasp_ids] == category
                ]

                if len(selected):
                    order = np.argsort(
                        -scores[selected],
                        kind="stable",
                    )
                    selected = selected[order]

                group.create_dataset(
                    name,
                    data=selected.astype(np.uint64),
                    dtype=np.uint64,
                )

            if (
                frame_number % 25 == 0
                or frame_number == len(frames)
            ):
                print(
                    f"[INFO] Frames {frame_number}/{len(frames)}",
                    flush=True,
                )

        h5.attrs["complete"] = True
        h5.flush()

    slip_present = sum(
        bool(row["slip_present"])
        for row in rows
    )
    slip_parse_valid = sum(
        bool(row["slip_parse_valid"])
        for row in rows
    )
    slip_present_invalid = sum(
        bool(row["slip_present"])
        and not bool(row["slip_parse_valid"])
        for row in rows
    )

    print(
        "[INFO] Griffe: "
        f"total={count}, "
        f"good={int((categories == 1).sum())}, "
        f"bad={int((categories == 0).sum())}, "
        f"invalid_score={int((categories == -1).sum())}, "
        f"rejected_matrix={rejected}",
        flush=True,
    )

    print(
        "[INFO] Slip: "
        f"vorhanden={slip_present}, "
        f"parsebar={slip_parse_valid}, "
        f"vorhanden_aber_nicht_parsebar={slip_present_invalid}, "
        f"fehlend={count - slip_present}",
        flush=True,
    )


# ---------------------------------------------------------------------
# Aktualitätsprüfung und atomarer Austausch
# ---------------------------------------------------------------------

def hdf5_is_current(
    target: Path,
    import_version: str,
    args,
) -> bool:
    if not target.is_file():
        return False

    try:
        with h5py.File(target, "r") as h5:
            return (
                bool(h5.attrs.get("complete", False))
                and h5.attrs.get("schema_version") == SCHEMA_VERSION
                and h5.attrs.get("converter_version")
                == CONVERTER_VERSION
                and h5.attrs.get("import_version_sha256")
                == import_version
                and float(h5.attrs["depth_scale_m_per_unit"])
                == args.depth_scale
                and float(h5.attrs["finger_length_m"])
                == args.finger_length
                and float(h5.attrs["visibility_margin_m"])
                == args.margin
                and int(h5.attrs["visibility_patch"])
                == args.patch
                and int(h5.attrs["min_visible_pixels"])
                == args.min_visible_pixels
                and "grasps/slip_xyz" in h5
                and "grasps/slip_rpy" in h5
                and "grasps/slip_present" in h5
                and "grasps/slip_parse_valid" in h5
                and "grasps/slip_raw_json" in h5
            )

    except (OSError, KeyError, ValueError, TypeError):
        return False


def convert_scene(
    root: Path,
    assets_root: Path,
    kind: str,
    scene_id: int,
    import_version: str,
    args,
) -> str:
    scene_dir = scene_directory(root, kind, scene_id)
    target = scene_dir / f"rscene_{scene_id:05d}.hdf5"

    if not scene_dir.is_dir():
        raise FileNotFoundError(
            f"Importierte Szene fehlt: {scene_dir}"
        )

    if not args.force and hdf5_is_current(
        target,
        import_version,
        args,
    ):
        print(f"[SKIP] {target}: aktuell", flush=True)
        return "skipped"

    staging_dir = root / ".hdf5_staging"
    staging_dir.mkdir(parents=True, exist_ok=True)

    fd, temporary_name = tempfile.mkstemp(
        prefix=f"{kind}_{scene_id:05d}_",
        suffix=".hdf5.tmp",
        dir=staging_dir,
    )
    os.close(fd)

    temporary = Path(temporary_name)

    try:
        print(
            f"[BUILD] {scene_dir} -> {target}",
            flush=True,
        )

        write_scene_hdf5(
            output_path=temporary,
            scene_dir=scene_dir,
            assets_root=assets_root,
            kind=kind,
            scene_id=scene_id,
            import_version=import_version,
            args=args,
        )

        # Minimale Strukturprüfung vor dem Austausch.
        with h5py.File(temporary, "r") as h5:
            if not bool(h5.attrs.get("complete", False)):
                raise RuntimeError(
                    "Temporäre HDF5 ist als unvollständig markiert"
                )

            required = (
                "scene",
                "grasps",
                "frames",
                "grasps/slip_xyz",
                "grasps/slip_rpy",
                "grasps/slip_present",
                "grasps/slip_parse_valid",
                "grasps/slip_raw_json",
            )

            for path in required:
                if path not in h5:
                    raise RuntimeError(
                        f"Benötigtes HDF5-Dataset fehlt: {path}"
                    )

        # Staging und Ziel liegen unter demselben Dataset-Mount.
        # Das bestehende HDF5 wird erst nach Erfolg ersetzt.
        os.replace(temporary, target)

        print(f"[OK] {target}", flush=True)
        return "converted"

    except BaseException:
        temporary.unlink(missing_ok=True)
        raise


# ---------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------

def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Konvertiert importierte OptiSim-Szenen in "
            "GraspIT-Release-HDF5."
        )
    )

    parser.add_argument(
        "--dataset-root",
        required=True,
        type=Path,
    )
    parser.add_argument(
        "--assets-root",
        required=True,
        type=Path,
    )
    parser.add_argument(
        "--kind",
        required=True,
        choices=("synt", "real"),
    )
    parser.add_argument(
        "--scene-id",
        type=int,
        action="append",
        default=None,
        help=(
            "Nur diese Szenen-ID konvertieren; "
            "kann mehrfach angegeben werden."
        ),
    )
    parser.add_argument(
        "--depth-scale",
        type=float,
        default=DEFAULT_DEPTH_SCALE,
    )
    parser.add_argument(
        "--finger-length",
        type=float,
        default=DEFAULT_FINGER_LENGTH,
    )
    parser.add_argument(
        "--margin",
        type=float,
        default=0.01,
    )
    parser.add_argument(
        "--patch",
        type=int,
        default=3,
    )
    parser.add_argument(
        "--min-visible-pixels",
        type=int,
        default=50,
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="HDF5 auch bei unveränderter Version neu erstellen.",
    )

    args = parser.parse_args()

    root = args.dataset_root.resolve()
    assets_root = args.assets_root.resolve()

    if not root.is_dir():
        parser.error(
            f"Dataset nicht gefunden: {root}"
        )

    if not assets_root.is_dir():
        parser.error(
            f"Assets nicht gefunden: {assets_root}"
        )

    if (
        not np.isfinite(args.depth_scale)
        or args.depth_scale <= 0
    ):
        parser.error(
            "--depth-scale muss endlich und positiv sein"
        )

    if (
        not np.isfinite(args.finger_length)
        or args.finger_length < 0
    ):
        parser.error(
            "--finger-length muss endlich und >= 0 sein"
        )

    if not np.isfinite(args.margin) or args.margin < 0:
        parser.error(
            "--margin muss endlich und >= 0 sein"
        )

    if args.patch < 0:
        parser.error("--patch muss >= 0 sein")

    if args.min_visible_pixels < 1:
        parser.error(
            "--min-visible-pixels muss >= 1 sein"
        )

    counts = {
        "converted": 0,
        "skipped": 0,
        "failed": 0,
    }

    # Derselbe Lock wie beim Importer und bei der Analyse.
    lock_path = root / ".import.lock"

    with lock_path.open("a+") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)

        try:
            scenes = list_scene_ids(
                root,
                args.kind,
                args.scene_id,
            )

            if not scenes:
                print(
                    f"[INFO] Keine importierten {args.kind}-Szenen.",
                    flush=True,
                )

            for scene_id, import_version in scenes:
                try:
                    result = convert_scene(
                        root=root,
                        assets_root=assets_root,
                        kind=args.kind,
                        scene_id=scene_id,
                        import_version=import_version,
                        args=args,
                    )
                    counts[result] += 1

                except Exception as exc:
                    counts["failed"] += 1

                    print(
                        f"[ERROR] {args.kind}/{scene_id:05d}: {exc}",
                        file=sys.stderr,
                        flush=True,
                    )

        finally:
            fcntl.flock(lock.fileno(), fcntl.LOCK_UN)

    print(
        "[DONE] "
        f"konvertiert={counts['converted']}, "
        f"übersprungen={counts['skipped']}, "
        f"fehlerhaft={counts['failed']}",
        flush=True,
    )

    return 1 if counts["failed"] else 0


if __name__ == "__main__":
    raise SystemExit(main())