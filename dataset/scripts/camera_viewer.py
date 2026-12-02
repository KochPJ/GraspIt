#!/usr/bin/env python3
"""
GraspIT Release-HDF5 Camera Viewer.

Referenz:
    OpenCV-Kamera:
        +X rechts
        +Y unten
        +Z vorwärts

Transformationen:
    OBJ -> Kamera:
        T_camera_world @ T_world_object @ (scale * p_object)

    Palm -> Kamera:
        T_camera_world @ T_world_palm

Der USD/OpenGL-Kameraflip ist bereits in T_camera_world enthalten.
Auf OBJ-Punkte wird kein zusätzlicher Flip angewendet.

Der Viewer liest ausschließlich HDF5-Dateien und verändert sie nicht.
"""

from __future__ import annotations

import ast
import io
import json
import os
import re
import time
from pathlib import Path

import h5py
import matplotlib
import numpy as np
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
    # Teil des Cache-Keys.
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
            raise ValueError("Keine Frames in der HDF5 gefunden.")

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

        intrinsics = group["intrinsics"][:]
        t_camera_world = group["T_camera_world"][:]

        if intrinsics.shape != (4,):
            raise ValueError(
                f"Ungültige Intrinsics: {intrinsics.shape}"
            )

        if t_camera_world.shape != (4, 4):
            raise ValueError(
                "T_camera_world muss eine 4x4-Matrix sein."
            )

        return {
            "rgb": rgb,
            "depth_m": (
                depth_raw.astype(np.float32) * depth_scale
            ),
            "depth_dtype": str(depth_raw.dtype),
            "segmentation": segmentation,
            "labels": labels,
            "intrinsics": intrinsics,
            "T_camera_world": t_camera_world,
            "visible_object_indices": (
                group["visible_object_indices"][:]
            ),
            "visible_good_ids": (
                group["visible_good_grasp_ids"][:]
            ),
            "visible_bad_ids": (
                group["visible_bad_grasp_ids"][:]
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

        return {
            "objects": objects,
            "has_table": "table" in h5["scene"],
            "ids": grasp_group["id"][:],
            "object_indices": grasp_group["object_index"][:],
            "scores": grasp_group["score"][:],
            "categories": grasp_group["category"][:],
            "transforms_world": (
                grasp_group["T_world_palm"][:]
            ),
            "source_grasp_keys": (
                grasp_group["source_grasp_key"].asstr()[:]
            ),
            "source_object_keys": (
                grasp_group["source_object_key"].asstr()[:]
            ),
        }


@st.cache_data(show_spinner=False, max_entries=32)
def read_mesh(
    path_text: str,
    file_size: int,
    mtime_ns: int,
    group_path: str,
    max_faces: int,
) -> dict:
    """
    Reduziert die Darstellung auf ausgewählte Dreiecke und nur die
    Vertices, die diese Dreiecke verwenden.

    Keine echte geometrische Vereinfachung; nur ein schneller
    Darstellungsmodus. Die HDF5 bleibt unverändert.
    """
    del file_size, mtime_ns

    with h5py.File(path_text, "r") as h5:
        group = h5[group_path]

        vertices = group["vertices"][:]
        faces = group["faces"][:]
        scale = group["scale"][:]
        t_world_object = group["T_world_object"][:]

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
# Segmentierung und Tiefenanzeige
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
    Entfernt BACKGROUND und plane.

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
        matplotlib.colormaps[cmap_name](normalized)[:, :, :3] * 255
    ).astype(np.uint8)

    image[~valid] = 0
    return image


def colorize_segmentation(
    masks: dict,
    shape,
):
    image = np.zeros((*shape, 3), dtype=np.uint8)
    palette = matplotlib.colormaps["tab20"]
    legend = []

    for index, name in enumerate(sorted(masks)):
        color = (
            np.asarray(palette(index % 20)[:3]) * 255
        ).astype(np.uint8)

        image[masks[name]] = color

        legend.append(
            {
                "Klasse": name,
                "Farbe RGB": str(
                    tuple(int(value) for value in color)
                ),
                "Pixel": int(masks[name].sum()),
            }
        )

    return image, legend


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
            np.empty((0, 3), dtype=np.float32),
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
    """
    Kameraursprung ist im Kameraframe immer (0, 0, 0).
    """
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
    # Skalierung findet im lokalen Objektframe statt.
    # Es wird kein zusätzlicher OBJ-Achsenflip angewendet.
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
    """
    +Y: Öffnungsachse
    +Z: Palm -> Fingerspitzen
    """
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
# Griffauswahl
# ---------------------------------------------------------------------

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

    expected_ids = np.arange(
        len(pool["ids"]),
        dtype=pool["ids"].dtype,
    )

    if not np.array_equal(pool["ids"], expected_ids):
        raise ValueError(
            "Griff-IDs entsprechen nicht den Pool-Indizes. "
            "Dieses Schema wird vom Viewer nicht unterstützt."
        )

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

    if np.any(candidates < 0) or np.any(candidates >= len(categories)):
        raise ValueError(
            "Sichtbarkeitsliste enthält eine ungültige Griff-ID."
        )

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

    # Gewünschter neuer Standard.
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
            "Nur Anzeige: HDF5-Daten werden nicht verändert."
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

    st.header("Wiedergabe")

    play = st.checkbox(
        "Play",
        value=False,
    )

    interval_s = st.number_input(
        "Intervall [s]",
        min_value=0.5,
        max_value=30.0,
        value=2.0,
        step=0.5,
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


scene_key = str(scene_path)

if st.session_state.get("camera_scene_key") != scene_key:
    st.session_state["camera_scene_key"] = scene_key
    st.session_state["camera_frame_index"] = 0
    st.session_state["camera_next_tick"] = (
        time.monotonic() + interval_s
    )


@st.fragment(run_every=f"{interval_s}s" if play else None)
def render_frame():
    frame_count = len(scene["frames"])
    now = time.monotonic()

    if play and now >= st.session_state.get(
        "camera_next_tick",
        now + interval_s,
    ):
        st.session_state["camera_frame_index"] = (
            st.session_state["camera_frame_index"] + 1
        ) % frame_count

        st.session_state["camera_next_tick"] = (
            now + interval_s
        )

    previous, following, info = st.columns([1, 1, 5])

    if previous.button("◀ Previous"):
        st.session_state["camera_frame_index"] = (
            st.session_state["camera_frame_index"] - 1
        ) % frame_count

        st.session_state["camera_next_tick"] = (
            time.monotonic() + interval_s
        )

    if following.button("Next ▶"):
        st.session_state["camera_frame_index"] = (
            st.session_state["camera_frame_index"] + 1
        ) % frame_count

        st.session_state["camera_next_tick"] = (
            time.monotonic() + interval_s
        )

    position = st.session_state["camera_frame_index"]
    frame_name = scene["frames"][position]

    info.write(
        f"**{scene_path.parent.name} / {frame_name}** "
        f"– Frame {position + 1} von {frame_count}"
    )

    try:
        frame = read_frame(
            str(scene_path),
            stat.st_size,
            stat.st_mtime_ns,
            frame_name,
        )

        selected_ids = select_grasps(
            pool,
            frame,
            show_good=show_good,
            show_bad=show_bad,
            visible_only=visible_only,
            only_visible_objects=only_visible_objects,
            max_grasps_per_object=max_grasps,
        )

        masks, unmatched = segmentation_masks(
            frame["segmentation"],
            frame["labels"],
        )

        depth = frame["depth_m"]

        valid = (
            np.isfinite(depth)
            & (depth > 0)
            & (depth >= min_depth)
            & (depth <= max_depth)
        )

        if remove_background:
            valid &= ~background_mask(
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
                valid,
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

        shown_per_object = {}
        projected_centers_in_image = 0

        for grasp_id in selected_ids:
            object_index = int(
                pool["object_indices"][grasp_id]
            )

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

            shown_per_object[object_index] = (
                shown_per_object.get(object_index, 0) + 1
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
                    # Plotly-Kamera vor der dargestellten Szene;
                    # Blickrichtung entlang +Z.
                    "eye": {"x": 0, "y": 0, "z": -2.5},
                    "center": {"x": 0, "y": 0, "z": 0},
                    # OpenCV +Y zeigt nach unten.
                    "up": {"x": 0, "y": -1, "z": 0},
                    "projection": {"type": "perspective"},
                },
            },
            uirevision=scene_key,
        )

        left, right = st.columns([3, 2])

        with left:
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

            st.subheader("Griffstatistik pro Objekt")

            visible_good_ids = np.asarray(
                frame["visible_good_ids"],
                dtype=np.int64,
            )
            visible_bad_ids = np.asarray(
                frame["visible_bad_ids"],
                dtype=np.int64,
            )

            object_indices = pool["object_indices"]
            categories = pool["categories"]

            # Sicherheitsprüfung: Die Listen enthalten Pool-Indizes.
            pool_size = len(object_indices)

            for list_name, ids in (
                ("visible_good_ids", visible_good_ids),
                ("visible_bad_ids", visible_bad_ids),
                ("selected_ids", selected_ids),
            ):
                if np.any(ids < 0) or np.any(ids >= pool_size):
                    raise ValueError(
                        f"{list_name} enthält ungültige Griff-IDs."
                    )

            statistics = []

            for obj in pool["objects"]:
                object_index = obj["index"]
                belongs_to_object = object_indices == object_index

                good_total = int(
                    np.count_nonzero(
                        belongs_to_object & (categories == 1)
                    )
                )
                bad_total = int(
                    np.count_nonzero(
                        belongs_to_object & (categories == 0)
                    )
                )
                invalid_total = int(
                    np.count_nonzero(
                        belongs_to_object & (categories < 0)
                    )
                )

                good_visible = int(
                    np.count_nonzero(
                        object_indices[visible_good_ids]
                        == object_index
                    )
                )
                bad_visible = int(
                    np.count_nonzero(
                        object_indices[visible_bad_ids]
                        == object_index
                    )
                )

                selected_for_object = selected_ids[
                    object_indices[selected_ids] == object_index
                ]

                good_shown = int(
                    np.count_nonzero(
                        categories[selected_for_object] == 1
                    )
                )
                bad_shown = int(
                    np.count_nonzero(
                        categories[selected_for_object] == 0
                    )
                )

                statistics.append(
                    {
                        "Objekt": obj["yaml_key"],
                        "Asset-ID": obj["asset_id"],
                        "Dev-Objekt-Key": obj["loader_key"],
                        "Im Frame sichtbar": (
                            "Ja"
                            if object_index in visible_objects
                            else "Nein"
                        ),
                        "Good gesamt": good_total,
                        "Bad gesamt": bad_total,
                        "Score ungültig": invalid_total,
                        "Good sichtbar": good_visible,
                        "Bad sichtbar": bad_visible,
                        "Good angezeigt": good_shown,
                        "Bad angezeigt": bad_shown,
                    }
                )

            st.dataframe(
                statistics,
                hide_index=True,
                use_container_width=True,
                column_config={
                    "Objekt": st.column_config.TextColumn(
                        "YAML-Objekt",
                        help="Objekt-Key aus scene.yaml.",
                    ),
                    "Asset-ID": st.column_config.TextColumn(
                        "Asset-ID",
                        help="ID des zugeordneten Objekt-Assets.",
                    ),
                    "Dev-Objekt-Key": st.column_config.TextColumn(
                        "Dev-Key",
                        help=(
                            "Historischer Objekt-Key aus dataset.json."
                        ),
                    ),
                    "Im Frame sichtbar": st.column_config.TextColumn(
                        "Objekt sichtbar",
                        help=(
                            "Beim Konvertieren anhand der "
                            "Segmentierung berechnet."
                        ),
                    ),
                },
            )

            st.caption(
                f"Insgesamt angezeigt: {len(selected_ids)} Griffe. "
                "‚Sichtbar‘ bezeichnet die beim Konvertieren "
                "gespeicherten Sichtbarkeitslisten; ‚angezeigt‘ "
                "berücksichtigt die aktuellen Viewer-Filter und "
                "das Limit pro Objekt."
            )

            with st.expander("Frame-Diagnose"):
                st.write(
                    "Sichtbare Objekt-Indizes:",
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

        with right:
            st.subheader(
                "RGB mit Griffprojektion"
                if show_rgb_grasps
                else "RGB"
            )

            st.image(
                np.asarray(rgb_overlay),
                use_container_width=True,
            )

            st.subheader("Tiefe")

            st.image(
                colorize_depth(
                    depth,
                    valid,
                    min_depth,
                    max_depth,
                    cmap_name,
                ),
                use_container_width=True,
            )

            st.caption(
                f"Rohformat: {frame['depth_dtype']}; "
                f"Maßstab: {scene['depth_scale']:.8f} m/Einheit. "
                "Schwarz: ungültig, außerhalb des gewählten "
                "Tiefenbereichs oder ausgeblendeter Hintergrund."
            )

            st.subheader("Segmentierung")

            seg_image, legend = colorize_segmentation(
                masks,
                depth.shape,
            )

            st.image(
                seg_image,
                use_container_width=True,
            )

            st.dataframe(
                legend,
                hide_index=True,
                use_container_width=True,
            )

    except Exception as exc:
        st.error(f"Frame konnte nicht dargestellt werden: {exc}")


render_frame()