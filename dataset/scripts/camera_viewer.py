#!/usr/bin/env python3
"""
GraspIT Release-HDF5 Camera Viewer.

Kameraframe:
    +X rechts
    +Y unten
    +Z vorwärts

Transformationen:
    p_camera =
        T_camera_world
        @ T_world_object
        @ (scale * p_object)

    T_camera_palm =
        T_camera_world @ T_world_palm

Der USD/OpenGL -> OpenCV-Flip ist bereits in T_camera_world
enthalten. Für OBJ-Punkte wird kein zusätzlicher Flip verwendet.

Der Viewer liest HDF5-Dateien nur lesend.
"""

from __future__ import annotations

import ast
import io
import json
import os
import re
from pathlib import Path

import h5py
import matplotlib
import numpy as np
import pandas as pd
import plotly.graph_objects as go
import streamlit as st
from PIL import Image, ImageDraw


DATASET_ROOT = Path(
    os.environ.get("GRASPIT_DATASET_ROOT", "/data/dataset")
)

SUPPORTED_SCHEMA = "graspit-release-v1"
FRAME_RE = re.compile(r"frame_(\d+)$")


st.set_page_config(
    page_title="GraspIT Camera Viewer",
    layout="wide",
)


# ---------------------------------------------------------------------
# HDF5
# ---------------------------------------------------------------------

def find_scenes(kind: str) -> list[Path]:
    if kind == "synt":
        pattern = "synt_scenes/scene_*/rscene_*.hdf5"
    else:
        pattern = "real_scenes/rscene_*/rscene_*.hdf5"

    return sorted(DATASET_ROOT.glob(pattern))


def decode_image(dataset, mode: str | None = None) -> np.ndarray:
    raw = np.asarray(dataset, dtype=np.uint8).tobytes()

    with Image.open(io.BytesIO(raw)) as image:
        if mode is not None:
            image = image.convert(mode)

        return np.array(image)


def decode_text(dataset) -> str:
    value = dataset[()]

    if isinstance(value, bytes):
        return value.decode("utf-8")

    return str(value)


def frame_sort_key(name: str) -> int:
    match = FRAME_RE.fullmatch(name)

    if match is None:
        raise ValueError(f"Ungültiger Frame-Name: {name}")

    return int(match.group(1))


@st.cache_data(show_spinner=False, max_entries=4)
def inspect_scene(
    path_text: str,
    file_size: int,
    mtime_ns: int,
) -> dict:
    # Dateigröße und mtime sind Teil des Cache-Keys.
    del file_size, mtime_ns

    with h5py.File(path_text, "r") as h5:
        schema = str(h5.attrs.get("schema_version", ""))

        if schema != SUPPORTED_SCHEMA:
            raise ValueError(
                f"Nicht unterstütztes HDF5-Schema: {schema!r}"
            )

        if not bool(h5.attrs.get("complete", False)):
            raise ValueError(
                "HDF5 ist als unvollständig markiert."
            )

        for name in ("scene", "grasps", "frames"):
            if name not in h5:
                raise ValueError(
                    f"Benötigte HDF5-Gruppe fehlt: {name}"
                )

        frames = [
            name
            for name in h5["frames"].keys()
            if FRAME_RE.fullmatch(name)
        ]
        frames.sort(key=frame_sort_key)

        if not frames:
            raise ValueError(
                "Keine Frames in der HDF5 gefunden."
            )

        return {
            "frames": frames,
            "kind": str(h5.attrs.get("kind", "")),
            "scene_id": int(h5.attrs.get("scene_id", -1)),
            "depth_scale": float(
                h5.attrs["depth_scale_m_per_unit"]
            ),
            "finger_length": float(
                h5.attrs["finger_length_m"]
            ),
            "visibility_margin": float(
                h5.attrs["visibility_margin_m"]
            ),
            "visibility_patch": int(
                h5.attrs["visibility_patch"]
            ),
            "min_visible_pixels": int(
                h5.attrs["min_visible_pixels"]
            ),
        }


@st.cache_data(show_spinner=False, max_entries=8)
def read_frame(
    path_text: str,
    file_size: int,
    mtime_ns: int,
    frame_name: str,
) -> dict:
    del file_size, mtime_ns

    with h5py.File(path_text, "r") as h5:
        group = h5["frames"][frame_name]

        rgb = decode_image(
            group["rgb_png"],
            mode="RGB",
        )
        depth_raw = decode_image(
            group["depth_png"],
        )
        segmentation = decode_image(
            group["segmentation_png"],
            mode="RGBA",
        )

        labels = json.loads(
            decode_text(group["segmentation_labels_json"])
        )

        depth_scale = float(
            h5.attrs["depth_scale_m_per_unit"]
        )

        if depth_raw.ndim != 2:
            raise ValueError(
                f"Tiefenbild muss 2D sein: {depth_raw.shape}"
            )

        if (
            rgb.shape[:2] != depth_raw.shape
            or segmentation.shape[:2] != depth_raw.shape
        ):
            raise ValueError(
                "RGB, Tiefe und Segmentierung haben "
                "unterschiedliche Größen."
            )

        intrinsics = np.asarray(
            group["intrinsics"][:],
            dtype=np.float64,
        )
        t_camera_world = np.asarray(
            group["T_camera_world"][:],
            dtype=np.float64,
        )

        if intrinsics.shape != (4,):
            raise ValueError(
                f"Ungültige Intrinsics: {intrinsics.shape}"
            )

        if (
            not np.isfinite(intrinsics).all()
            or intrinsics[2] <= 0
            or intrinsics[3] <= 0
        ):
            raise ValueError(
                f"Ungültige Intrinsics-Werte: {intrinsics}"
            )

        if (
            t_camera_world.shape != (4, 4)
            or not np.isfinite(t_camera_world).all()
        ):
            raise ValueError(
                "T_camera_world ist keine gültige 4x4-Matrix."
            )

        return {
            "rgb": rgb,
            "depth_m": (
                depth_raw.astype(np.float64) * depth_scale
            ),
            "depth_dtype": str(depth_raw.dtype),
            "segmentation": segmentation,
            "labels": labels,
            "intrinsics": intrinsics,
            "T_camera_world": t_camera_world,
            "visible_object_indices": np.asarray(
                group["visible_object_indices"][:],
                dtype=np.int64,
            ),
            "visible_good_ids": np.asarray(
                group["visible_good_grasp_ids"][:],
                dtype=np.int64,
            ),
            "visible_bad_ids": np.asarray(
                group["visible_bad_grasp_ids"][:],
                dtype=np.int64,
            ),
        }


@st.cache_data(show_spinner=False, max_entries=4)
def read_scene_pool(
    path_text: str,
    file_size: int,
    mtime_ns: int,
) -> dict:
    del file_size, mtime_ns

    with h5py.File(path_text, "r") as h5:
        grasp_group = h5["grasps"]
        object_group = h5["scene/objects"]

        objects = []

        for key in sorted(object_group.keys(), key=int):
            group = object_group[key]

            objects.append(
                {
                    "index": int(key),
                    "yaml_key": str(
                        group.attrs.get("yaml_key", key)
                    ),
                    "asset_id": str(
                        group.attrs.get("asset_id", "")
                    ),
                    "loader_key": str(
                        group.attrs.get("loader_key", "")
                    ),
                }
            )

        result = {
            "objects": objects,
            "has_table": "table" in h5["scene"],
            "ids": np.asarray(
                grasp_group["id"][:],
                dtype=np.int64,
            ),
            "object_indices": np.asarray(
                grasp_group["object_index"][:],
                dtype=np.int64,
            ),
            "scores": np.asarray(
                grasp_group["score"][:],
                dtype=np.float64,
            ),
            "categories": np.asarray(
                grasp_group["category"][:],
                dtype=np.int8,
            ),
            "transforms_world": np.asarray(
                grasp_group["T_world_palm"][:],
                dtype=np.float64,
            ),
            "source_grasp_keys": (
                grasp_group["source_grasp_key"].asstr()[:]
            ),
            "source_object_keys": (
                grasp_group["source_object_key"].asstr()[:]
            ),
        }

    count = len(result["ids"])

    for name in (
        "object_indices",
        "scores",
        "categories",
        "transforms_world",
        "source_grasp_keys",
        "source_object_keys",
    ):
        if len(result[name]) != count:
            raise ValueError(
                f"Griff-Dataset {name} hat eine andere Länge "
                "als der Griffpool."
            )

    if not np.array_equal(
        result["ids"],
        np.arange(count, dtype=np.int64),
    ):
        raise ValueError(
            "Griff-IDs entsprechen nicht den Pool-Indizes. "
            "Dieses HDF5 wird vom Viewer nicht unterstützt."
        )

    return result


@st.cache_data(show_spinner=False, max_entries=32)
def read_mesh(
    path_text: str,
    file_size: int,
    mtime_ns: int,
    group_path: str,
    max_faces: int,
) -> dict:
    """
    Reduziert nur die Anzahl der dargestellten Dreiecke.

    Das ist keine echte geometrische Mesh-Vereinfachung.
    Die HDF5-Datei bleibt unverändert.
    """
    del file_size, mtime_ns

    with h5py.File(path_text, "r") as h5:
        group = h5[group_path]

        vertices = np.asarray(
            group["vertices"][:],
            dtype=np.float64,
        )
        faces = np.asarray(
            group["faces"][:],
            dtype=np.int64,
        )
        scale = np.asarray(
            group["scale"][:],
            dtype=np.float64,
        )
        t_world_object = np.asarray(
            group["T_world_object"][:],
            dtype=np.float64,
        )

    original_faces = len(faces)
    original_vertices = len(vertices)

    if len(faces) > max_faces:
        selection = np.linspace(
            0,
            len(faces) - 1,
            max_faces,
            dtype=np.int64,
        )
        faces = faces[selection]

    if faces.size:
        if np.any(faces < 0) or np.any(faces >= len(vertices)):
            raise ValueError(
                f"Ungültige Mesh-Indizes in {group_path}"
            )

        used_vertices, inverse = np.unique(
            faces.reshape(-1),
            return_inverse=True,
        )

        vertices = vertices[used_vertices]
        faces = inverse.reshape(-1, 3)

    return {
        "vertices": vertices,
        "faces": faces,
        "scale": scale,
        "T_world_object": t_world_object,
        "original_faces": original_faces,
        "original_vertices": original_vertices,
    }


# ---------------------------------------------------------------------
# Segmentierung und Bilder
# ---------------------------------------------------------------------

def segmentation_masks(
    segmentation: np.ndarray,
    labels: dict,
):
    masks = {}

    unmatched = np.ones(
        segmentation.shape[:2],
        dtype=bool,
    )

    for color_text, entry in labels.items():
        if not isinstance(entry, dict):
            continue

        class_name = str(
            entry.get("class", "UNKNOWN")
        ).strip()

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

        unmatched &= ~mask

        if class_name in masks:
            masks[class_name] |= mask
        else:
            masks[class_name] = mask

    return masks, unmatched


def background_mask(
    masks: dict,
    shape,
) -> np.ndarray:
    """
    BACKGROUND und plane gelten als Hintergrund.

    UNLABELLED wird nicht automatisch entfernt.
    """
    result = np.zeros(shape, dtype=bool)

    for name, mask in masks.items():
        if name.strip().lower() in {"background", "plane"}:
            result |= mask

    return result


def colorize_depth(
    depth: np.ndarray,
    valid: np.ndarray,
    minimum: float,
    maximum: float,
    cmap_name: str,
) -> np.ndarray:
    normalized = np.clip(
        (depth - minimum) / max(maximum - minimum, 1e-12),
        0.0,
        1.0,
    )

    image = (
        matplotlib.colormaps[cmap_name](normalized)[:, :, :3]
        * 255
    ).astype(np.uint8)

    image[~valid] = 0

    return image


def colorize_segmentation(
    masks: dict,
    depth_m: np.ndarray,
):
    """
    Die Distanzstatistik verwendet gültige positive Z-Tiefen
    pro Klasse, unabhängig vom gewählten Anzeige-Tiefenbereich.
    """
    image = np.zeros(
        (*depth_m.shape, 3),
        dtype=np.uint8,
    )

    palette = matplotlib.colormaps["tab20"]
    rows = []
    colors = []

    for index, name in enumerate(sorted(masks)):
        color = (
            np.asarray(palette(index % 20)[:3]) * 255
        ).astype(np.uint8)

        mask = masks[name]
        image[mask] = color

        valid_depth = (
            mask
            & np.isfinite(depth_m)
            & (depth_m > 0)
        )
        values = depth_m[valid_depth]

        if values.size:
            mean_depth = float(np.mean(values))
            std_depth = float(np.std(values, ddof=0))
        else:
            mean_depth = np.nan
            std_depth = np.nan

        color_hex = (
            f"#{int(color[0]):02x}"
            f"{int(color[1]):02x}"
            f"{int(color[2]):02x}"
        )

        rows.append(
            {
                "Farbe": " ",
                "Klasse": name,
                "Pixel": int(mask.sum()),
                "Tiefe N": int(values.size),
                "Mean Z [m]": mean_depth,
                "Std Z [m]": std_depth,
            }
        )
        colors.append(color_hex)

    return image, rows, colors


def segmentation_table_style(
    rows: list[dict],
    colors: list[str],
):
    """
    Erstellt eine Pandas-Styler-Tabelle mit echten Farbfeldern.

    Streamlit unterstützt für Styler grundlegende Zellfarben.
    """
    frame = pd.DataFrame(rows)

    if frame.empty:
        return frame

    def style_color_column(column):
        return [
            (
                f"background-color: {color}; "
                "color: transparent;"
            )
            for color in colors
        ]

    return (
        frame.style
        .apply(
            style_color_column,
            subset=["Farbe"],
        )
        .format(
            {
                "Mean Z [m]": "{:.3f}",
                "Std Z [m]": "{:.3f}",
            },
            na_rep="–",
        )
    )


# ---------------------------------------------------------------------
# Kamera-Geometrie
# ---------------------------------------------------------------------

def transform_points(
    transform: np.ndarray,
    points: np.ndarray,
) -> np.ndarray:
    points = np.asarray(points, dtype=np.float64)

    return (
        points @ transform[:3, :3].T
        + transform[:3, 3]
    )


def project_point(
    point_camera: np.ndarray,
    intrinsics: np.ndarray,
):
    point = np.asarray(point_camera, dtype=np.float64)

    if point.shape != (3,):
        return None

    if not np.isfinite(point).all() or point[2] <= 1e-6:
        return None

    cx, cy, fx, fy = intrinsics
    x, y, z = point

    return (
        float(fx * x / z + cx),
        float(fy * y / z + cy),
    )


def rgbd_camera_points(
    depth: np.ndarray,
    rgb: np.ndarray,
    intrinsics: np.ndarray,
    valid: np.ndarray,
    max_points: int,
):
    ys, xs = np.nonzero(valid)

    if len(xs) == 0:
        return (
            np.empty((0, 3), dtype=np.float64),
            np.empty((0, 3), dtype=np.uint8),
        )

    if len(xs) > max_points:
        selection = np.linspace(
            0,
            len(xs) - 1,
            max_points,
            dtype=np.int64,
        )
        xs = xs[selection]
        ys = ys[selection]

    cx, cy, fx, fy = intrinsics

    z = depth[ys, xs]
    x = (xs - cx) * z / fx
    y = (ys - cy) * z / fy

    points = np.stack([x, y, z], axis=1)

    return points, rgb[ys, xs]


def add_camera_axes(fig, length: float):
    for endpoint, color, name in (
        ([length, 0, 0], "red", "Kamera X"),
        ([0, length, 0], "green", "Kamera Y"),
        ([0, 0, length], "blue", "Kamera Z"),
    ):
        fig.add_trace(
            go.Scatter3d(
                x=[0, endpoint[0]],
                y=[0, endpoint[1]],
                z=[0, endpoint[2]],
                mode="lines",
                line={"color": color, "width": 6},
                name=name,
                showlegend=False,
                hoverinfo="name",
            )
        )


def add_mesh(
    fig,
    mesh: dict,
    t_camera_world: np.ndarray,
    name: str,
    color: str,
    opacity: float,
):
    t_camera_object = (
        t_camera_world @ mesh["T_world_object"]
    )

    points_camera = transform_points(
        t_camera_object,
        mesh["vertices"] * mesh["scale"],
    )

    faces = mesh["faces"]

    fig.add_trace(
        go.Mesh3d(
            x=points_camera[:, 0],
            y=points_camera[:, 1],
            z=points_camera[:, 2],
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


def grasp_points(
    t_camera_palm: np.ndarray,
    width_m: float,
    finger_length_m: float,
):
    palm = t_camera_palm[:3, 3]
    opening = t_camera_palm[:3, 1]
    forward = t_camera_palm[:3, 2]

    left = palm - 0.5 * width_m * opening
    right = palm + 0.5 * width_m * opening

    left_tip = left + finger_length_m * forward
    right_tip = right + finger_length_m * forward

    return palm, left, right, left_tip, right_tip


def add_grasp_3d(
    fig,
    t_camera_palm,
    width_m,
    finger_length_m,
    color,
    label,
):
    _, left, right, left_tip, right_tip = grasp_points(
        t_camera_palm,
        width_m,
        finger_length_m,
    )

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

    def values(axis):
        return [
            None if point is None else float(point[axis])
            for point in points
        ]

    fig.add_trace(
        go.Scatter3d(
            x=values(0),
            y=values(1),
            z=values(2),
            mode="lines",
            line={"color": color, "width": 6},
            name=label,
            hoverinfo="name",
            showlegend=False,
        )
    )


def draw_grasp_rgb(
    draw: ImageDraw.ImageDraw,
    t_camera_palm,
    intrinsics,
    width_m,
    finger_length_m,
    color,
):
    palm, left, right, left_tip, right_tip = grasp_points(
        t_camera_palm,
        width_m,
        finger_length_m,
    )

    projected = [
        project_point(point, intrinsics)
        for point in (
            palm,
            left,
            right,
            left_tip,
            right_tip,
        )
    ]

    (
        p_palm,
        p_left,
        p_right,
        p_left_tip,
        p_right_tip,
    ) = projected

    def draw_line(a, b):
        if a is not None and b is not None:
            draw.line(
                [a, b],
                fill=color,
                width=3,
            )

    draw_line(p_left, p_left_tip)
    draw_line(p_right, p_right_tip)
    draw_line(p_left, p_right)

    if p_palm is not None:
        u, v = p_palm

        draw.ellipse(
            (u - 3, v - 3, u + 3, v + 3),
            fill=color,
        )


def add_camera_frustum(
    fig,
    intrinsics: np.ndarray,
    image_shape,
    length: float,
):
    height, width = image_shape
    cx, cy, fx, fy = intrinsics

    corners = np.asarray(
        [
            [
                (u - cx) * length / fx,
                (v - cy) * length / fy,
                length,
            ]
            for u, v in (
                (0.0, 0.0),
                (width - 1.0, 0.0),
                (width - 1.0, height - 1.0),
                (0.0, height - 1.0),
            )
        ],
        dtype=np.float64,
    )

    points = np.vstack([np.zeros(3), corners])

    fig.add_trace(
        go.Mesh3d(
            x=points[:, 0],
            y=points[:, 1],
            z=points[:, 2],
            i=[0, 0, 0, 0, 1, 1],
            j=[1, 2, 3, 4, 2, 3],
            k=[2, 3, 4, 1, 3, 4],
            color="gold",
            opacity=0.25,
            name="Kamera-Frustum",
            hoverinfo="name",
        )
    )


# ---------------------------------------------------------------------
# Griffauswahl und Statistik
# ---------------------------------------------------------------------

def validate_frame_grasp_ids(pool: dict, frame: dict):
    pool_size = len(pool["ids"])

    for name in ("visible_good_ids", "visible_bad_ids"):
        ids = frame[name]

        if np.any(ids < 0) or np.any(ids >= pool_size):
            raise ValueError(
                f"{name} enthält ungültige Griff-IDs."
            )

        if len(np.unique(ids)) != len(ids):
            raise ValueError(
                f"{name} enthält doppelte Griff-IDs."
            )

    if len(frame["visible_good_ids"]) and np.any(
        pool["categories"][frame["visible_good_ids"]] != 1
    ):
        raise ValueError(
            "visible_good_ids enthält einen nicht-guten Griff."
        )

    if len(frame["visible_bad_ids"]) and np.any(
        pool["categories"][frame["visible_bad_ids"]] != 0
    ):
        raise ValueError(
            "visible_bad_ids enthält einen nicht-schlechten Griff."
        )


def select_grasps(
    pool: dict,
    frame: dict,
    *,
    show_good: bool,
    show_bad: bool,
    visible_only: bool,
    only_visible_objects: bool,
    max_grasps_per_object: int,
):
    if max_grasps_per_object <= 0:
        return np.empty(0, dtype=np.int64)

    categories = pool["categories"]
    scores = pool["scores"]
    object_indices = pool["object_indices"]

    if visible_only:
        parts = []

        if show_good:
            parts.append(frame["visible_good_ids"])

        if show_bad:
            parts.append(frame["visible_bad_ids"])

        candidates = (
            np.concatenate(parts).astype(np.int64)
            if parts
            else np.empty(0, dtype=np.int64)
        )
    else:
        mask = np.zeros(len(categories), dtype=bool)

        if show_good:
            mask |= categories == 1

        if show_bad:
            mask |= categories == 0

        candidates = np.flatnonzero(mask)

    if len(candidates) == 0:
        return candidates

    candidates = candidates[
        np.argsort(-scores[candidates], kind="stable")
    ]

    visible_objects = {
        int(value)
        for value in frame["visible_object_indices"]
    }

    counts = {}
    selected = []

    for grasp_id in candidates:
        object_index = int(object_indices[grasp_id])

        if (
            only_visible_objects
            and object_index not in visible_objects
        ):
            continue

        count = counts.get(object_index, 0)

        if count >= max_grasps_per_object:
            continue

        selected.append(int(grasp_id))
        counts[object_index] = count + 1

    return np.asarray(selected, dtype=np.int64)


def object_grasp_statistics(
    pool: dict,
    frame: dict,
):
    """
    Zeigt alle Objekte unabhängig vom Viewer-Filter.

    Idx = historischer Dev-Objekt-Key.
    """
    object_indices = pool["object_indices"]
    categories = pool["categories"]

    visible_good_ids = frame["visible_good_ids"]
    visible_bad_ids = frame["visible_bad_ids"]

    visible_objects = {
        int(value)
        for value in frame["visible_object_indices"]
    }

    rows = []

    for obj in pool["objects"]:
        object_index = obj["index"]
        belongs = object_indices == object_index

        good_total = int(
            np.count_nonzero(
                belongs & (categories == 1)
            )
        )
        bad_total = int(
            np.count_nonzero(
                belongs & (categories == 0)
            )
        )

        good_visible = int(
            np.count_nonzero(
                object_indices[visible_good_ids] == object_index
            )
        )
        bad_visible = int(
            np.count_nonzero(
                object_indices[visible_bad_ids] == object_index
            )
        )

        rows.append(
            {
                "Idx": obj["loader_key"],
                "YAML": obj["yaml_key"],
                "Asset": obj["asset_id"],
                "Sichtbar": (
                    "👁" if object_index in visible_objects else "—"
                ),
                "✓ Gesamt": good_total,
                "✗ Gesamt": bad_total,
                "✓ Sichtbar": good_visible,
                "✗ Sichtbar": bad_visible,
            }
        )

    return rows


# ---------------------------------------------------------------------
# UI
# ---------------------------------------------------------------------

st.title("GraspIT – Kamera-Frame-Viewer")

if not DATASET_ROOT.is_dir():
    st.error(f"Dataset-Mount fehlt: {DATASET_ROOT}")
    st.stop()

with st.sidebar:
    st.header("Datensatz")

    kind = st.selectbox(
        "Typ",
        ["synt", "real"],
    )

    scenes = find_scenes(kind)

    if not scenes:
        st.warning(
            "Keine Release-HDF5 gefunden. "
            "Bitte zuerst eine Szene konvertieren."
        )
        st.stop()

    scene_path = st.selectbox(
        "Szene",
        scenes,
        format_func=lambda path: path.parent.name,
    )

    st.header("3D")

    show_cloud = st.checkbox(
        "RGB-D-Punktwolke",
        value=True,
    )
    show_meshes = st.checkbox(
        "Objekt-Meshes",
        value=True,
    )
    only_visible_objects = st.checkbox(
        "Nur sichtbare Objekte",
        value=True,
    )
    show_table = st.checkbox(
        "Tisch",
        value=False,
    )
    show_camera_axes = st.checkbox(
        "Kamera-Koordinatenachsen",
        value=True,
    )
    show_camera_frustum = st.checkbox(
        "Goldenes Kamera-Frustum",
        value=True,
    )

    max_faces = st.slider(
        "Max. dargestellte Dreiecke pro Mesh",
        min_value=500,
        max_value=20000,
        value=3000,
        step=500,
        help=(
            "Nur für die Anzeige. "
            "Die HDF5-Meshes werden nicht verändert."
        ),
    )

    max_points = st.slider(
        "Max. Punktwolkenpunkte",
        min_value=1000,
        max_value=20000,
        value=5000,
        step=1000,
    )

    st.header("Griffe")

    show_good = st.checkbox(
        "Gute Griffe",
        value=True,
    )
    show_bad = st.checkbox(
        "Schlechte Griffe",
        value=False,
    )
    visible_only = st.checkbox(
        "Nur gespeicherte sichtbare Griffe",
        value=True,
    )
    show_rgb_grasps = st.checkbox(
        "Griffe auf RGB projizieren",
        value=True,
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
        value=0.08,
        step=0.005,
    )

    st.header("Tiefe")

    remove_background = st.checkbox(
        "Hintergrund aus Tiefe und Punktwolke entfernen",
        value=True,
    )

    min_depth = st.number_input(
        "Min. Tiefe [m]",
        min_value=0.0,
        value=0.1,
        step=0.05,
    )

    max_depth = st.number_input(
        "Max. Tiefe [m]",
        min_value=0.01,
        value=3.0,
        step=0.1,
    )

    cmap_name = st.selectbox(
        "Tiefen-Farbkarte",
        [
            "magma",
            "viridis",
            "inferno",
            "plasma",
            "gray",
            "turbo",
        ],
    )


if max_depth <= min_depth:
    st.error(
        "Maximale Tiefe muss größer als minimale Tiefe sein."
    )
    st.stop()

try:
    stat = scene_path.stat()

    scene = inspect_scene(
        str(scene_path),
        stat.st_size,
        stat.st_mtime_ns,
    )

    pool = read_scene_pool(
        str(scene_path),
        stat.st_size,
        stat.st_mtime_ns,
    )

except Exception as exc:
    st.error(f"Szene konnte nicht geladen werden: {exc}")
    st.stop()


# ---------------------------------------------------------------------
# Frame-Navigation
# ---------------------------------------------------------------------

scene_key = str(scene_path)
frames = scene["frames"]

if st.session_state.get("camera_scene_key") != scene_key:
    st.session_state["camera_scene_key"] = scene_key
    st.session_state["camera_frame_position"] = 0
    st.session_state["camera_frame_dropdown"] = frames[0]
    st.session_state["camera_frame_number"] = frame_sort_key(
        frames[0]
    )
    st.session_state.pop("camera_frame_error", None)


def set_frame_position(position: int):
    position = max(
        0,
        min(position, len(frames) - 1),
    )

    st.session_state["camera_frame_position"] = position
    st.session_state["camera_frame_dropdown"] = frames[position]
    st.session_state["camera_frame_number"] = frame_sort_key(
        frames[position]
    )


def previous_frame():
    current = st.session_state["camera_frame_position"]

    set_frame_position(
        (current - 1) % len(frames)
    )
    st.session_state.pop("camera_frame_error", None)


def next_frame():
    current = st.session_state["camera_frame_position"]

    set_frame_position(
        (current + 1) % len(frames)
    )
    st.session_state.pop("camera_frame_error", None)


def dropdown_changed():
    selected = st.session_state["camera_frame_dropdown"]

    set_frame_position(frames.index(selected))
    st.session_state.pop("camera_frame_error", None)


def jump_to_frame_number():
    requested = int(
        st.session_state["camera_frame_number"]
    )

    matching = [
        index
        for index, name in enumerate(frames)
        if frame_sort_key(name) == requested
    ]

    if matching:
        set_frame_position(matching[0])
        st.session_state.pop("camera_frame_error", None)
    else:
        st.session_state["camera_frame_error"] = (
            f"Frame-ID {requested} existiert in dieser Szene nicht."
        )


nav_prev, nav_next, nav_select, nav_number, nav_go = st.columns(
    [1, 1, 3, 2, 1]
)

with nav_prev:
    st.button(
        "◀ Previous",
        on_click=previous_frame,
        use_container_width=True,
    )

with nav_next:
    st.button(
        "Next ▶",
        on_click=next_frame,
        use_container_width=True,
    )

with nav_select:
    st.selectbox(
        "Frame auswählen",
        frames,
        key="camera_frame_dropdown",
        on_change=dropdown_changed,
    )

with nav_number:
    st.number_input(
        "Frame-ID eingeben",
        min_value=0,
        step=1,
        key="camera_frame_number",
        help=(
            "Die Nummer aus frame_<Nummer>, nicht die Position "
            "in der sortierten Liste."
        ),
    )

with nav_go:
    st.button(
        "Gehe zu",
        on_click=jump_to_frame_number,
        use_container_width=True,
    )

if st.session_state.get("camera_frame_error"):
    st.warning(st.session_state["camera_frame_error"])

position = st.session_state["camera_frame_position"]
frame_name = frames[position]

st.caption(
    f"{scene_path.parent.name} / {frame_name} "
    f"– Position {position + 1} von {len(frames)}"
)


# ---------------------------------------------------------------------
# Frame laden und darstellen
# ---------------------------------------------------------------------

try:
    frame = read_frame(
        str(scene_path),
        stat.st_size,
        stat.st_mtime_ns,
        frame_name,
    )

    validate_frame_grasp_ids(pool, frame)

    selected_ids = select_grasps(
        pool,
        frame,
        show_good=show_good,
        show_bad=show_bad,
        visible_only=visible_only,
        only_visible_objects=only_visible_objects,
        max_grasps_per_object=max_grasps,
    )

    statistics = object_grasp_statistics(
        pool,
        frame,
    )

    masks, unmatched = segmentation_masks(
        frame["segmentation"],
        frame["labels"],
    )

    depth = frame["depth_m"]

    valid_display_depth = (
        np.isfinite(depth)
        & (depth > 0)
        & (depth >= min_depth)
        & (depth <= max_depth)
    )

    if remove_background:
        valid_display_depth &= ~background_mask(
            masks,
            depth.shape,
        )

    figure = go.Figure()
    t_camera_world = frame["T_camera_world"]

    if show_cloud:
        points, colors = rgbd_camera_points(
            depth,
            frame["rgb"],
            frame["intrinsics"],
            valid_display_depth,
            max_points,
        )

        if len(points):
            color_strings = [
                f"rgb({int(r)},{int(g)},{int(b)})"
                for r, g, b in colors
            ]

            figure.add_trace(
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

    if show_camera_axes:
        add_camera_axes(
            figure,
            length=0.05,
        )

    if show_camera_frustum:
        add_camera_frustum(
            figure,
            frame["intrinsics"],
            depth.shape,
            length=0.15,
        )

    visible_objects = {
        int(value)
        for value in frame["visible_object_indices"]
    }

    displayed_objects = []
    displayed_faces = 0

    palette = [
        "orange",
        "cornflowerblue",
        "orchid",
        "mediumseagreen",
        "salmon",
        "goldenrod",
    ]

    if show_meshes:
        for item in pool["objects"]:
            object_index = item["index"]

            if (
                only_visible_objects
                and object_index not in visible_objects
            ):
                continue

            mesh = read_mesh(
                str(scene_path),
                stat.st_size,
                stat.st_mtime_ns,
                f"scene/objects/{object_index}",
                max_faces,
            )

            add_mesh(
                figure,
                mesh,
                t_camera_world,
                (
                    f'{item["yaml_key"]} / '
                    f'{item["asset_id"]}'
                ),
                palette[object_index % len(palette)],
                opacity=0.7,
            )

            displayed_objects.append(object_index)
            displayed_faces += len(mesh["faces"])

    if show_table and pool["has_table"]:
        table = read_mesh(
            str(scene_path),
            stat.st_size,
            stat.st_mtime_ns,
            "scene/table",
            max_faces,
        )

        add_mesh(
            figure,
            table,
            t_camera_world,
            "Tisch",
            "saddlebrown",
            opacity=0.4,
        )

        displayed_faces += len(table["faces"])

    rgb_overlay = Image.fromarray(frame["rgb"].copy())
    rgb_draw = ImageDraw.Draw(rgb_overlay)

    projected_centers_in_image = 0

    for grasp_id in selected_ids:
        t_camera_palm = (
            t_camera_world
            @ pool["transforms_world"][grasp_id]
        )

        category = int(pool["categories"][grasp_id])

        if category == 1:
            color_3d = "lime"
            color_rgb = (0, 255, 0)
        else:
            color_3d = "red"
            color_rgb = (255, 0, 0)

        score = float(pool["scores"][grasp_id])
        grasp_key = pool["source_grasp_keys"][grasp_id]
        source_object = pool["source_object_keys"][grasp_id]

        label = (
            f"Pool-ID {grasp_id}; "
            f"Objekt-Key {source_object}; "
            f"Griff-Key {grasp_key}; "
            f"Score {score:.3f}"
        )

        add_grasp_3d(
            figure,
            t_camera_palm,
            grasp_width,
            scene["finger_length"],
            color_3d,
            label,
        )

        projected = project_point(
            t_camera_palm[:3, 3],
            frame["intrinsics"],
        )

        if projected is not None:
            u, v = projected
            height, width = depth.shape

            if 0 <= u < width and 0 <= v < height:
                projected_centers_in_image += 1

        if show_rgb_grasps:
            draw_grasp_rgb(
                rgb_draw,
                t_camera_palm,
                frame["intrinsics"],
                grasp_width,
                scene["finger_length"],
                color_rgb,
            )

    figure.update_layout(
        height=750,
        margin={
            "l": 0,
            "r": 0,
            "t": 0,
            "b": 0,
        },
        scene={
            "aspectmode": "data",
            "xaxis_title": "Kamera X rechts [m]",
            "yaxis_title": "Kamera Y unten [m]",
            "zaxis_title": "Kamera Z vorwärts [m]",
            "camera": {
                "eye": {"x": 0, "y": 0, "z": -2.5},
                "center": {"x": 0, "y": 0, "z": 0},
                "up": {"x": 0, "y": -1, "z": 0},
                "projection": {
                    "type": "perspective",
                },
            },
        },
        uirevision=scene_key,
    )

    # -------------------------------------------------------------
    # Oben: Griffstatistik links, 3D-Plot rechts
    # -------------------------------------------------------------
    stats_column, plot_column = st.columns([3, 5])

    with stats_column:
        st.subheader("Griffe pro Objekt")

        st.dataframe(
            pd.DataFrame(statistics),
            hide_index=True,
            use_container_width=True,
            height=520,
            column_config={
                "Idx": st.column_config.TextColumn(
                    "Idx",
                    help=(
                        "Historischer Dev-Objekt-Key "
                        "aus dataset.json."
                    ),
                    width="small",
                ),
                "YAML": st.column_config.TextColumn(
                    "YAML",
                    help="Objekt-Key aus scene.yaml.",
                    width="small",
                ),
                "Asset": st.column_config.TextColumn(
                    "Asset",
                    help="ID des zugeordneten Objekt-Assets.",
                    width="small",
                ),
                "Sichtbar": st.column_config.TextColumn(
                    "👁",
                    help=(
                        "👁: Objekt laut gespeicherter "
                        "Sichtbarkeitsliste sichtbar; "
                        "—: nicht sichtbar."
                    ),
                    width="small",
                ),
                "✓ Gesamt": st.column_config.NumberColumn(
                    "✓ Alle",
                    help="Alle guten Griffe dieses Objekts.",
                    width="small",
                ),
                "✗ Gesamt": st.column_config.NumberColumn(
                    "✗ Alle",
                    help="Alle schlechten Griffe dieses Objekts.",
                    width="small",
                ),
                "✓ Sichtbar": st.column_config.NumberColumn(
                    "✓ 👁",
                    help=(
                        "Gute Griffe, die für diesen Frame "
                        "als sichtbar gespeichert wurden."
                    ),
                    width="small",
                ),
                "✗ Sichtbar": st.column_config.NumberColumn(
                    "✗ 👁",
                    help=(
                        "Schlechte Griffe, die für diesen Frame "
                        "als sichtbar gespeichert wurden."
                    ),
                    width="small",
                ),
            },
        )

        st.caption(
            "👁 = Objekt sichtbar · — = Objekt nicht sichtbar · "
            "✓ = Good · ✗ = Bad · "
            "Alle = Szenenpool · 👁 = gespeicherte "
            "Frame-Sichtbarkeit."
        )

        st.write(
            f"**Aktuell angezeigte Griffe:** {len(selected_ids)}"
        )

        with st.expander("Frame-Diagnose"):
            st.write(
                "Sichtbare HDF5-Objektindizes:",
                sorted(visible_objects),
            )
            st.write(
                "Dargestellte Objekt-Meshes:",
                displayed_objects,
            )
            st.write(
                "Dargestellte Mesh-Dreiecke:",
                displayed_faces,
            )
            st.write(
                "Gespeicherte sichtbare gute Griffe:",
                len(frame["visible_good_ids"]),
            )
            st.write(
                "Gespeicherte sichtbare schlechte Griffe:",
                len(frame["visible_bad_ids"]),
            )
            st.write(
                "Ausgewählte Palm-Ursprünge im Bild:",
                projected_centers_in_image,
            )
            st.write(
                "Intrinsics [cx, cy, fx, fy]:",
                frame["intrinsics"].tolist(),
            )
            st.write(
                "Nicht zugeordnete Segmentierungspixel:",
                int(unmatched.sum()),
            )

            st.caption(
                "Sichtbarkeit beim Konvertieren: "
                f"Margin {scene['visibility_margin']:.3f} m, "
                f"Patch-Halbreite {scene['visibility_patch']}, "
                f"mindestens {scene['min_visible_pixels']} "
                "sichtbare Objektpixel."
            )

    with plot_column:
        st.plotly_chart(
            figure,
            use_container_width=True,
            key="camera_frame_plot",
        )

        st.caption(
            "Referenz: OpenCV-Kameraframe. "
            "Kameraursprung = (0, 0, 0). "
            "Grün = gut, Rot = schlecht."
        )

    # -------------------------------------------------------------
    # Unten: RGB, Tiefe und Segmentierung nebeneinander
    # -------------------------------------------------------------
    st.divider()

    rgb_column, depth_column, segmentation_column = st.columns(3)

    with rgb_column:
        st.subheader(
            "RGB mit Griffen"
            if show_rgb_grasps
            else "RGB"
        )

        st.image(
            np.asarray(rgb_overlay),
            use_container_width=True,
        )

    with depth_column:
        st.subheader("Tiefe")

        st.image(
            colorize_depth(
                depth,
                valid_display_depth,
                min_depth,
                max_depth,
                cmap_name,
            ),
            use_container_width=True,
        )

        st.caption(
            f"Rohformat: {frame['depth_dtype']}; "
            f"Maßstab: {scene['depth_scale']:.8f} m/Einheit. "
            "Schwarz: ungültig, außerhalb des Anzeigebereichs "
            "oder ausgeblendeter Hintergrund."
        )

    with segmentation_column:
        st.subheader("Segmentierung")

        seg_image, legend_rows, legend_colors = (
            colorize_segmentation(
                masks,
                depth,
            )
        )

        st.image(
            seg_image,
            use_container_width=True,
        )

        st.dataframe(
            segmentation_table_style(
                legend_rows,
                legend_colors,
            ),
            hide_index=True,
            use_container_width=True,
            column_config={
                "Farbe": st.column_config.TextColumn(
                    "Farbe",
                    help=(
                        "Farbe der Klasse im Segmentierungsbild."
                    ),
                    width="small",
                ),
                "Klasse": st.column_config.TextColumn(
                    "Klasse",
                    width="medium",
                ),
                "Pixel": st.column_config.NumberColumn(
                    "Pixel",
                    width="small",
                ),
                "Tiefe N": st.column_config.NumberColumn(
                    "Tiefe N",
                    help=(
                        "Anzahl gültiger positiver Tiefenpixel "
                        "dieser Klasse."
                    ),
                    width="small",
                ),
                "Mean Z [m]": st.column_config.NumberColumn(
                    "Mean Z [m]",
                    format="%.3f",
                    width="small",
                ),
                "Std Z [m]": st.column_config.NumberColumn(
                    "Std Z [m]",
                    format="%.3f",
                    width="small",
                ),
            },
        )

        st.caption(
            "Mean Z und Std Z verwenden alle gültigen positiven "
            "Tiefenwerte der Klasse, unabhängig vom gewählten "
            "Anzeige-Tiefenbereich. Std ist die "
            "Populationsstandardabweichung."
        )

except Exception as exc:
    st.error(f"Frame konnte nicht dargestellt werden: {exc}")