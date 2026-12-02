#!/usr/bin/env python3
"""
Konvertiert importierte GraspIT-Szenen in ein eigenständiges HDF5.

Eingabe:
    /data/dataset/synt_scenes/scene_00000/...
    /data/assets/...

Ausgabe:
    /data/dataset/synt_scenes/scene_00000/rscene_00000.hdf5

Die Quelle wird nicht verändert. Das HDF5 wird zunächst temporär
erstellt und nach erfolgreicher Validierung atomar ersetzt.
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
CONVERTER_VERSION = "1.0.0"

FRAME_RE = re.compile(r"frame_(\d+)$")
RGB_RE = re.compile(r"rgb_(\d+)\.png$")

STRING = h5py.string_dtype(encoding="utf-8")

DEPTH_SCALE = 1.0 / 5000.0
FINGER_LENGTH = 0.05


def numeric_key(value):
    value = str(value)

    if value.isdigit():
        return 0, int(value)

    return 1, value


def read_json(path):
    with Path(path).open("r", encoding="utf-8") as handle:
        return json.load(handle)


def read_image(path, mode=None):
    with Image.open(path) as image:
        if mode is not None:
            image = image.convert(mode)
        return np.array(image)


def scene_directory(root, kind, scene_id):
    formatted = f"{scene_id:05d}"

    if kind == "synt":
        return root / "synt_scenes" / f"scene_{formatted}"

    return root / "real_scenes" / f"rscene_{formatted}"


def list_scene_ids(root, kind, selected):
    db_path = root / "import_index.sqlite3"

    if not db_path.is_file():
        raise FileNotFoundError(db_path)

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
        raise ValueError(f"Unbekannte Szenen-IDs: {missing}")

    return [
        (scene_id, available[scene_id])
        for scene_id in sorted(set(selected))
    ]


def asset_id_from_entry(entry):
    """
    Entspricht der bevorzugten ID-Ermittlung im alten Loader.
    """
    path = str(entry.get("file_path", ""))
    match = re.search(r"/assets/(\d+)/", path)

    if match:
        return match.group(1)

    name = str(entry.get("name", ""))
    match = re.search(r"(\d+)", name)

    return match.group(1) if match else None


def parse_scene_yaml(path):
    with path.open("r", encoding="utf-8") as handle:
        scene = yaml.safe_load(handle)

    if not isinstance(scene, dict):
        raise ValueError("scene.yaml ist kein Dictionary")

    objects = []
    table = None
    seen_assets = set()
    loader_index = 0

    for yaml_key, entry in scene.items():
        if not isinstance(entry, dict):
            continue

        if not all(
            key in entry
            for key in ("file_path", "position", "orientation")
        ):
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
                raise ValueError("Mehr als ein Tisch-Eintrag")

            table = item
            continue

        asset_id = asset_id_from_entry(entry)

        if asset_id is None:
            # Der alte Loader überspringt solche Einträge ebenfalls.
            continue

        if asset_id in seen_assets:
            raise ValueError(
                f"Asset-ID {asset_id} kommt mehrfach vor. "
                "Die historische Zuordnung ist mehrdeutig."
            )

        seen_assets.add(asset_id)

        item["asset_id"] = asset_id
        item["loader_key"] = str(loader_index)

        objects.append(item)
        loader_index += 1

    return objects, table


def resolve_obj(item, assets_root):
    source = item["file_path"]
    marker = "/assets/"

    if marker not in source:
        raise ValueError(f"Kein /assets/-Pfad: {source}")

    relative = Path(source.split(marker, 1)[1])

    if relative.is_absolute() or ".." in relative.parts:
        raise ValueError(f"Unsicherer Asset-Pfad: {relative}")

    if item["is_table"]:
        candidate = assets_root / relative

        if candidate.suffix.lower() != ".obj":
            candidate = candidate.with_suffix(".obj")

        if not candidate.is_file():
            raise FileNotFoundError(candidate)

        return candidate

    directory = assets_root / item["asset_id"]
    preferred = directory / f'{item["asset_id"]}.obj'

    if preferred.is_file():
        return preferred

    candidates = sorted(directory.glob("*.obj"))

    if len(candidates) != 1:
        raise ValueError(
            f"OBJ-Datei in {directory} nicht eindeutig: {candidates}"
        )

    return candidates[0]


def load_mesh(path):
    """
    Lädt OBJ-Dreiecksgeometrie. Kein zusätzlicher Achsenflip.

    OBJ-Farben und Texturen werden in dieser Version nicht übernommen.
    """
    loaded = trimesh.load(path, force="scene", process=False)

    if isinstance(loaded, trimesh.Scene):
        parts = []

        for node_name in loaded.graph.nodes_geometry:
            transform, geometry_name = loaded.graph[node_name]
            geometry = loaded.geometry[geometry_name].copy()
            geometry.apply_transform(transform)
            parts.append(geometry)

        if not parts:
            raise ValueError(f"Keine Mesh-Geometrie in {path}")

        mesh = trimesh.util.concatenate(parts)

    elif isinstance(loaded, trimesh.Trimesh):
        mesh = loaded

    else:
        raise ValueError(f"Nicht unterstützte Geometrie: {path}")

    vertices = np.asarray(mesh.vertices, dtype=np.float64)
    faces = np.asarray(mesh.faces, dtype=np.int64)

    if vertices.ndim != 2 or vertices.shape[1] != 3:
        raise ValueError(f"Ungültige Vertices: {path}")

    if faces.ndim != 2 or faces.shape[1] != 3 or len(faces) == 0:
        raise ValueError(f"Keine gültigen Dreiecke: {path}")

    return vertices, faces


def sha256_file(path):
    digest = hashlib.sha256()

    with path.open("rb") as handle:
        while True:
            block = handle.read(4 * 1024 * 1024)

            if not block:
                break

            digest.update(block)

    return digest.hexdigest()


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


def historical_score(dataset, object_key, grasp_key):
    """
    Score-Logik aus dem alten GraspItDataset.

    category:
        1  = good
        0  = bad
        -1 = ungültige/unvollständige Score-Daten

    Die historische if/elif-Struktur bleibt unverändert.
    """
    slip_root = dataset.get("slip", {})

    if not isinstance(slip_root, dict):
        return np.nan, -1

    slips = slip_root.get(object_key, {})

    if not isinstance(slips, dict):
        return np.nan, -1

    if grasp_key not in slips:
        return 0.0, 0

    try:
        slip_xyz, slip_rpy = slips[grasp_key]
        score = 1.0

        if slip_xyz[0][0] is None:
            score = 0.0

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

        return float(score), 1 if score >= 0.5 else 0

    except (TypeError, ValueError, IndexError, KeyError):
        return np.nan, -1



def parse_slip_entry(dataset, object_key, grasp_key):
    """
    Liest den Slip-Eintrag eines Griffs.

    Erwartetes Format:
        slip[0]: Positions-Slip [4 Stufen][XYZ]
        slip[1]: Orientierungs-Slip [4 Stufen][RPY]

    Rückgabe:
        xyz:         float64 [4, 3], fehlende Werte = NaN
        rpy:         float64 [4, 3], fehlende Werte = NaN
        present:     bool, ob der Slip-Key vorhanden ist
        parse_valid: bool, ob der Eintrag die erwartete Struktur hat
        raw_json:    JSON-String; leer, wenn der Key fehlt

    Ein vorhandenener, aber ungültiger Eintrag bleibt als raw_json
    erhalten. Er wird nicht stillschweigend verworfen.
    """
    xyz = np.full((4, 3), np.nan, dtype=np.float64)
    rpy = np.full((4, 3), np.nan, dtype=np.float64)

    slip_root = dataset.get("slip", {})

    if not isinstance(slip_root, dict):
        raise ValueError("dataset.json['slip'] ist kein Dictionary")

    object_slips = slip_root.get(object_key, {})

    if not isinstance(object_slips, dict):
        raise ValueError(
            f"Slip-Daten für Objekt {object_key} sind kein Dictionary"
        )

    if grasp_key not in object_slips:
        return xyz, rpy, False, False, ""

    raw = object_slips[grasp_key]

    # JSON bewahrt null und die Struktur für spätere Prüfungen.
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
            raise ValueError("Vier Stufen erwartet")

        for stage_index, stage in enumerate(component):
            if not isinstance(stage, list) or len(stage) != 3:
                raise ValueError(
                    f"Stufe {stage_index}: drei Achsenwerte erwartet"
                )

            for axis_index, value in enumerate(stage):
                if value is None:
                    continue

                # bool ist in Python ein int-Untertyp, aber kein
                # gültiger numerischer Slip-Wert.
                if isinstance(value, bool):
                    raise ValueError("Boolescher Slip-Wert")

                number = float(value)

                if not np.isfinite(number):
                    raise ValueError("Nicht-endlicher Slip-Wert")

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
        # Keine partiell interpretierten Arrays ausgeben: raw_json
        # enthält den vollständigen Originaleintrag zur Untersuchung.
        return (
            np.full((4, 3), np.nan, dtype=np.float64),
            np.full((4, 3), np.nan, dtype=np.float64),
            True,
            False,
            raw_json,
        )

def make_grasp_pool(dataset, objects, finger_length):
    raw = dataset.get("grasp", {})

    if not isinstance(raw, dict):
        raise ValueError("dataset.json['grasp'] ist kein Dictionary")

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
                f"Griff-Key {object_key} hat keine YAML-Zuordnung"
            )

        raw_grasps = raw[object_key]

        if not isinstance(raw_grasps, dict):
            raise ValueError(
                f"Griffe für Key {object_key} sind kein Dictionary"
            )

        for grasp_key in sorted(raw_grasps, key=numeric_key):
            grasp_key = str(grasp_key)

            try:
                source = validate_transform(
                    np.asarray(
                        raw_grasps[grasp_key],
                        dtype=np.float64,
                    ),
                    f"Griff {object_key}/{grasp_key}",
                )
            except (ValueError, TypeError):
                rejected += 1
                continue

            palm = fingertips_to_palm(source, finger_length)

            score, category = historical_score(
                dataset,
                object_key,
                grasp_key,
            )

            rows.append(
                {
                    "object_index": object_by_loader_key[object_key],
                    "source_object_key": object_key,
                    "source_grasp_key": grasp_key,
                    "source_transform": source,
                    "palm_transform": palm,
                    "score": score,
                    "category": category,
                }
            )

    return rows, rejected


def parse_segmentation(segmentation, labels):
    """
    Liefert:
        asset_id -> sichtbare Pixelzahl

    Mehrere Farben derselben Klasse werden zusammengezählt.
    """
    counts = {}

    for color_text, entry in labels.items():
        class_name = str(entry.get("class", "")).strip().lower()
        match = re.fullmatch(r"object(\d+)", class_name)

        if not match:
            continue

        try:
            color = tuple(ast.literal_eval(color_text))
        except (SyntaxError, ValueError, TypeError):
            continue

        if len(color) >= 4:
            expected = np.asarray(color[:4], dtype=np.uint8)
            mask = np.all(
                segmentation[:, :, :4] == expected,
                axis=2,
            )
        elif len(color) >= 3:
            expected = np.asarray(color[:3], dtype=np.uint8)
            mask = np.all(
                segmentation[:, :, :3] == expected,
                axis=2,
            )
        else:
            continue

        asset_id = match.group(1)
        counts[asset_id] = counts.get(asset_id, 0) + int(mask.sum())

    return counts


def frame_files(frame_dir):
    rgb_files = []

    for path in frame_dir.iterdir():
        match = RGB_RE.fullmatch(path.name)

        if path.is_file() and match:
            rgb_files.append((path, match.group(1)))

    if len(rgb_files) != 1:
        raise ValueError(
            f"Genau eine RGB-Datei erwartet in {frame_dir}: {rgb_files}"
        )

    rgb, suffix = rgb_files[0]

    files = {
        "rgb": rgb,
        "depth": frame_dir / f"depth_{suffix}.png",
        "segmentation": (
            frame_dir / f"semantic_segmentation_{suffix}.png"
        ),
        "labels": (
            frame_dir / f"semantic_segmentation_labels_{suffix}.json"
        ),
        "camera": frame_dir / f"camera_params_{suffix}.json",
    }

    for name, path in files.items():
        if not path.is_file():
            raise FileNotFoundError(f"{name}: {path}")

    return files


def write_blob(group, name, path):
    """
    Speichert Originaldateibytes unverändert.

    PNG ist bereits komprimiert; keine zusätzliche HDF5-Kompression.
    """
    data = np.frombuffer(path.read_bytes(), dtype=np.uint8)

    group.create_dataset(name, data=data, dtype=np.uint8)


def write_string_array(group, name, values):
    group.create_dataset(
        name,
        data=np.asarray(values, dtype=object),
        dtype=STRING,
    )


def write_scene_hdf5(
    output_path,
    scene_dir,
    assets_root,
    kind,
    scene_id,
    import_version,
    args,
):
    objects, table = parse_scene_yaml(scene_dir / "scene.yaml")
    dataset = read_json(scene_dir / "dataset.json")

    rows, rejected = make_grasp_pool(
        dataset,
        objects,
        args.finger_length,
    )

    frames_dir = scene_dir / "frames"

    frames = sorted(
        (
            path
            for path in frames_dir.iterdir()
            if path.is_dir() and FRAME_RE.fullmatch(path.name)
        ),
        key=lambda path: int(FRAME_RE.fullmatch(path.name).group(1)),
    )

    if not frames:
        raise ValueError(f"Keine Frames in {frames_dir}")

    # Asset-Dateien vor dem Schreiben bestimmen.
    asset_paths = [resolve_obj(item, assets_root) for item in objects]

    table_path = (
        resolve_obj(table, assets_root)
        if table is not None
        else None
    )

    with h5py.File(output_path, "w") as h5:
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
        # Szene und Assets
        # -------------------------------------------------------------
        scene_group = h5.create_group("scene")
        object_group = scene_group.create_group("objects")

        for index, (item, asset_path) in enumerate(
            zip(objects, asset_paths)
        ):
            group = object_group.create_group(str(index))
            vertices, faces = load_mesh(asset_path)

            group.attrs["yaml_key"] = item["yaml_key"]
            group.attrs["name"] = item["name"]
            group.attrs["asset_id"] = item["asset_id"]
            group.attrs["loader_key"] = item["loader_key"]
            group.attrs["source_obj"] = str(
                asset_path.relative_to(assets_root)
            )
            group.attrs["source_obj_sha256"] = sha256_file(asset_path)

            group.create_dataset(
                "T_world_object",
                data=item["transform"],
            )
            group.create_dataset("scale", data=item["scale"])

            group.create_dataset(
                "vertices",
                data=vertices,
                compression="gzip",
                compression_opts=4,
                shuffle=True,
            )
            group.create_dataset(
                "faces",
                data=faces,
                compression="gzip",
                compression_opts=4,
                shuffle=True,
            )

        if table is not None:
            group = scene_group.create_group("table")
            vertices, faces = load_mesh(table_path)

            group.attrs["yaml_key"] = table["yaml_key"]
            group.attrs["name"] = table["name"]
            group.attrs["source_obj"] = str(
                table_path.relative_to(assets_root)
            )
            group.attrs["source_obj_sha256"] = sha256_file(table_path)

            group.create_dataset(
                "T_world_object",
                data=table["transform"],
            )
            group.create_dataset("scale", data=table["scale"])
            group.create_dataset(
                "vertices",
                data=vertices,
                compression="gzip",
                compression_opts=4,
                shuffle=True,
            )
            group.create_dataset(
                "faces",
                data=faces,
                compression="gzip",
                compression_opts=4,
                shuffle=True,
            )

        # -------------------------------------------------------------
        # Einmaliger Griffpool im Weltframe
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
                [row["source_transform"] for row in rows]
            )
            palm_transforms = np.stack(
                [row["palm_transform"] for row in rows]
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

        grasp_group.create_dataset("id", data=ids)
        grasp_group.create_dataset(
            "object_index",
            data=object_indices,
        )
        grasp_group.create_dataset("score", data=scores)
        grasp_group.create_dataset("category", data=categories)
        grasp_group.create_dataset(
            "T_world_fingertips",
            data=source_transforms,
        )
        grasp_group.create_dataset(
            "T_world_palm",
            data=palm_transforms,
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
        # Frames
        # -------------------------------------------------------------
        frame_group = h5.create_group("frames")

        for frame_number, frame_dir in enumerate(frames, start=1):
            files = frame_files(frame_dir)

            camera = read_json(files["camera"])
            labels = read_json(files["labels"])

            rgb = read_image(files["rgb"], mode="RGB")
            depth_raw = read_image(files["depth"])
            segmentation = read_image(
                files["segmentation"],
                mode="RGBA",
            )

            if depth_raw.ndim != 2:
                raise ValueError(
                    f"{frame_dir.name}: Tiefe ist nicht zweidimensional"
                )

            height, width = depth_raw.shape

            if (
                rgb.shape[:2] != (height, width)
                or segmentation.shape[:2] != (height, width)
            ):
                raise ValueError(
                    f"{frame_dir.name}: Bildgrößen stimmen nicht überein"
                )

            resolution = camera.get("renderProductResolution")

            if resolution is None or tuple(map(int, resolution)) != (
                width,
                height,
            ):
                raise ValueError(
                    f"{frame_dir.name}: Kameraauflösung stimmt nicht "
                    "mit dem Tiefenbild überein"
                )

            intrinsics = camera_intrinsics(camera)
            t_camera_world, t_world_camera = camera_transforms(camera)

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

            visible_set = set(visible_object_indices)
            visible_ids = []

            for grasp_id, row in enumerate(rows):
                if row["category"] < 0:
                    continue

                if row["object_index"] not in visible_set:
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
                    visible_ids.append(grasp_id)

            visible_ids = np.asarray(
                visible_ids,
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
                data=json.dumps(labels, ensure_ascii=False),
                dtype=STRING,
            )
            group.create_dataset(
                "camera_params_json",
                data=json.dumps(camera, ensure_ascii=False),
                dtype=STRING,
            )
            group.create_dataset("intrinsics", data=intrinsics)
            group.create_dataset(
                "T_camera_world",
                data=t_camera_world,
            )
            group.create_dataset(
                "T_world_camera",
                data=t_world_camera,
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
                selected = visible_ids[
                    categories[visible_ids] == category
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
                )

            if frame_number % 25 == 0 or frame_number == len(frames):
                print(
                    f"[INFO] Frames {frame_number}/{len(frames)}",
                    flush=True,
                )

        h5.attrs["complete"] = True
        h5.flush()

    print(
        f"[INFO] Griffe: total={count}, "
        f"good={int((categories == 1).sum())}, "
        f"bad={int((categories == 0).sum())}, "
        f"invalid_score={int((categories == -1).sum())}, "
        f"rejected_matrix={rejected}",
        flush=True,
    )


def convert_scene(root, assets_root, kind, scene_id, version, args):
    scene_dir = scene_directory(root, kind, scene_id)
    target = scene_dir / f"rscene_{scene_id:05d}.hdf5"

    if not scene_dir.is_dir():
        raise FileNotFoundError(scene_dir)

    # Bereits fertige Datei nur dann überspringen, wenn Quelle und
    # Konvertierungsparameter übereinstimmen.
    if target.is_file() and not args.force:
        try:
            with h5py.File(target, "r") as h5:
                current = (
                    bool(h5.attrs.get("complete", False))
                    and h5.attrs.get("schema_version") == SCHEMA_VERSION
                    and h5.attrs.get("converter_version")
                    == CONVERTER_VERSION
                    and h5.attrs.get("import_version_sha256") == version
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
                )

                if current:
                    print(f"[SKIP] {target}")
                    return "skipped"

        except (OSError, KeyError, ValueError):
            pass

    staging = root / ".hdf5_staging"
    staging.mkdir(parents=True, exist_ok=True)

    fd, temporary_name = tempfile.mkstemp(
        prefix=f"{kind}_{scene_id:05d}_",
        suffix=".hdf5.tmp",
        dir=staging,
    )
    os.close(fd)
    temporary = Path(temporary_name)

    try:
        print(f"[BUILD] {scene_dir} -> {target}", flush=True)

        write_scene_hdf5(
            temporary,
            scene_dir,
            assets_root,
            kind,
            scene_id,
            version,
            args,
        )

        with h5py.File(temporary, "r") as h5:
            if not bool(h5.attrs.get("complete", False)):
                raise RuntimeError("Temporäre HDF5 ist unvollständig")

            for name in ("scene", "grasps", "frames"):
                if name not in h5:
                    raise RuntimeError(f"HDF5-Gruppe fehlt: {name}")

        os.replace(temporary, target)

        print(f"[OK] {target}", flush=True)
        return "converted"

    except BaseException:
        temporary.unlink(missing_ok=True)
        raise


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--dataset-root", required=True, type=Path)
    parser.add_argument("--assets-root", required=True, type=Path)
    parser.add_argument("--kind", required=True, choices=("synt", "real"))
    parser.add_argument("--scene-id", type=int, action="append")
    parser.add_argument("--depth-scale", type=float, default=DEPTH_SCALE)
    parser.add_argument(
        "--finger-length",
        type=float,
        default=FINGER_LENGTH,
    )
    parser.add_argument("--margin", type=float, default=0.01)
    parser.add_argument("--patch", type=int, default=3)
    parser.add_argument("--min-visible-pixels", type=int, default=50)
    parser.add_argument("--force", action="store_true")

    args = parser.parse_args()

    root = args.dataset_root.resolve()
    assets_root = args.assets_root.resolve()

    if not root.is_dir():
        parser.error(f"Dataset nicht gefunden: {root}")

    if not assets_root.is_dir():
        parser.error(f"Assets nicht gefunden: {assets_root}")

    if args.depth_scale <= 0:
        parser.error("--depth-scale muss positiv sein")

    if args.finger_length < 0 or args.margin < 0 or args.patch < 0:
        parser.error("Fingerlänge, Margin und Patch müssen >= 0 sein")

    if args.min_visible_pixels < 1:
        parser.error("--min-visible-pixels muss >= 1 sein")

    counts = {"converted": 0, "skipped": 0, "failed": 0}

    with (root / ".import.lock").open("a+") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)

        try:
            scenes = list_scene_ids(root, args.kind, args.scene_id)

            for scene_id, version in scenes:
                try:
                    result = convert_scene(
                        root,
                        assets_root,
                        args.kind,
                        scene_id,
                        version,
                        args,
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
        f"[DONE] konvertiert={counts['converted']}, "
        f"übersprungen={counts['skipped']}, "
        f"fehlerhaft={counts['failed']}"
    )

    return 1 if counts["failed"] else 0


if __name__ == "__main__":
    raise SystemExit(main())