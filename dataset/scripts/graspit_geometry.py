#!/usr/bin/env python3
"""
Gemeinsame Geometrie für GraspIT-Konverter und Viewer.

Transformationsnamen:
    T_A_B transformiert Koordinaten von Frame B nach Frame A.

Frames:
    world       : Szenen-Weltkoordinaten
    usd_camera  : USD/OpenGL-Kamerakoordinaten
    camera      : OpenCV-Kamerakoordinaten
    fingertips  : ursprünglicher GraspIt-Griffursprung
    palm        : um finger_length_m zurückversetzter Griffursprung

Kamerakonvention:
    OpenCV: +X rechts, +Y unten, +Z nach vorne.

Greiferkonvention:
    lokale +Y: Öffnungsrichtung
    lokale +Z: von der Palm zu den Fingerspitzen

Wichtig:
    Rx(pi) betrifft den Kameraframe.
    Auf OBJ-Punkte wird kein zusätzlicher Achsenflip angewendet.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np


DEFAULT_FINGER_LENGTH_M = 0.05
DEFAULT_DEPTH_SCALE_M = 1.0 / 5000.0


def validate_transform(
    transform: np.ndarray,
    name: str = "transform",
    tolerance: float = 1e-3,
) -> np.ndarray:
    """
    Prüft eine starre 4×4-Transformation.

    Gibt eine float64-Kopie zurück.
    """
    matrix = np.asarray(transform, dtype=np.float64)

    if matrix.shape != (4, 4):
        raise ValueError(
            f"{name}: erwartet (4, 4), erhalten {matrix.shape}"
        )

    if not np.isfinite(matrix).all():
        raise ValueError(f"{name}: nicht-endliche Werte")

    if not np.allclose(
        matrix[3],
        [0.0, 0.0, 0.0, 1.0],
        atol=tolerance,
        rtol=0.0,
    ):
        raise ValueError(f"{name}: ungültige letzte Zeile")

    rotation = matrix[:3, :3]

    if not np.allclose(
        rotation.T @ rotation,
        np.eye(3),
        atol=tolerance,
        rtol=0.0,
    ):
        raise ValueError(f"{name}: Rotation nicht orthogonal")

    determinant = float(np.linalg.det(rotation))

    if not math.isclose(
        determinant,
        1.0,
        abs_tol=tolerance,
        rel_tol=0.0,
    ):
        raise ValueError(
            f"{name}: Rotation nicht rechtshändig; det={determinant}"
        )

    return matrix.copy()


def invert_transform(transform: np.ndarray) -> np.ndarray:
    """
    Invertiert eine starre Transformation.
    """
    matrix = validate_transform(transform)

    rotation = matrix[:3, :3]
    translation = matrix[:3, 3]

    inverse = np.eye(4, dtype=np.float64)
    inverse[:3, :3] = rotation.T
    inverse[:3, 3] = -(rotation.T @ translation)

    return inverse


def transform_points(
    transform: np.ndarray,
    points: np.ndarray,
) -> np.ndarray:
    """
    Transformiert Punkte mit T_A_B von Frame B nach Frame A.

    points: [..., 3]
    """
    matrix = validate_transform(transform)
    points = np.asarray(points, dtype=np.float64)

    if points.ndim < 1 or points.shape[-1] != 3:
        raise ValueError(
            f"Punkte müssen Form [..., 3] haben: {points.shape}"
        )

    return points @ matrix[:3, :3].T + matrix[:3, 3]


def quaternion_wxyz_to_rotation(value: Any) -> np.ndarray:
    """
    Quaternion [w, x, y, z] -> 3×3-Rotation.

    Wie im alten Loader wird ein Null-Quaternion als Identität
    behandelt. Das ist insbesondere für manche Tisch-Einträge wichtig.
    """
    q = np.asarray(value, dtype=np.float64)

    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError(f"Ungültiges Quaternion: {value}")

    w, x, y, z = q
    norm_squared = float(q @ q)

    if norm_squared < 1e-8:
        return np.eye(3, dtype=np.float64)

    s = 2.0 / norm_squared

    return np.array(
        [
            [
                1.0 - s * (y * y + z * z),
                s * (x * y - w * z),
                s * (x * z + w * y),
            ],
            [
                s * (x * y + w * z),
                1.0 - s * (x * x + z * z),
                s * (y * z - w * x),
            ],
            [
                s * (x * z - w * y),
                s * (y * z + w * x),
                1.0 - s * (x * x + y * y),
            ],
        ],
        dtype=np.float64,
    )


def object_pose_from_yaml(entry: dict) -> tuple[np.ndarray, np.ndarray]:
    """
    Liefert:
        T_world_object: Objektframe -> Weltframe
        scale: komponentenweise Skalierung im Objektframe

    Skalierung wird NICHT in die starre Transformationsmatrix eingebaut.
    """
    position = np.asarray(entry["position"], dtype=np.float64)

    if position.shape != (3,) or not np.isfinite(position).all():
        raise ValueError("Ungültige Objektposition")

    rotation = quaternion_wxyz_to_rotation(entry["orientation"])

    scale = entry.get("scale", [1.0, 1.0, 1.0])

    if np.isscalar(scale):
        scale = [scale, scale, scale]

    scale = np.asarray(scale, dtype=np.float64)

    if scale.shape != (3,) or not np.isfinite(scale).all():
        raise ValueError("Ungültige Objektskalierung")

    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = position

    return validate_transform(transform, "T_world_object"), scale


def object_points_to_world(
    points_object: np.ndarray,
    t_world_object: np.ndarray,
    scale: np.ndarray,
) -> np.ndarray:
    """
    Entspricht dem alten Loader:

        p_world = R_world_object @ (p_object * scale) + t

    Kein zusätzlicher OBJ-Achsenflip.
    """
    points = np.asarray(points_object, dtype=np.float64)
    scale = np.asarray(scale, dtype=np.float64)

    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("points_object muss Form [N, 3] haben")

    if scale.shape != (3,) or not np.isfinite(scale).all():
        raise ValueError("scale muss drei endliche Werte enthalten")

    return transform_points(t_world_object, points * scale)


def fingertips_to_palm(
    t_world_fingertips: np.ndarray,
    finger_length_m: float = DEFAULT_FINGER_LENGTH_M,
) -> np.ndarray:
    """
    Verschiebt den Ursprung von Fingerspitzen zur Palm.

    Die Rotation bleibt unverändert:

        p_palm = p_fingertips - finger_length * lokale_Z_in_Welt
    """
    if not math.isfinite(finger_length_m) or finger_length_m < 0:
        raise ValueError("finger_length_m muss endlich und >= 0 sein")

    fingertips = validate_transform(
        t_world_fingertips,
        "T_world_fingertips",
    )

    palm = fingertips.copy()
    palm[:3, 3] -= finger_length_m * fingertips[:3, 2]

    return palm


def palm_to_fingertips(
    t_world_palm: np.ndarray,
    finger_length_m: float = DEFAULT_FINGER_LENGTH_M,
) -> np.ndarray:
    """
    Umkehrung von fingertips_to_palm.
    """
    if not math.isfinite(finger_length_m) or finger_length_m < 0:
        raise ValueError("finger_length_m muss endlich und >= 0 sein")

    palm = validate_transform(t_world_palm, "T_world_palm")

    fingertips = palm.copy()
    fingertips[:3, 3] += finger_length_m * palm[:3, 2]

    return fingertips


def camera_transforms(
    camera_params: dict,
) -> tuple[np.ndarray, np.ndarray]:
    """
    Liefert:
        T_camera_world: Welt -> OpenCV-Kamera
        T_world_camera: OpenCV-Kamera -> Welt

    cameraViewTransform wird wie im alten Loader column-major gelesen.
    """
    values = camera_params.get("cameraViewTransform")

    if values is None or len(values) != 16:
        raise ValueError(
            "cameraViewTransform fehlt oder enthält nicht 16 Werte"
        )

    t_usd_camera_world = np.asarray(
        values,
        dtype=np.float64,
    ).reshape(4, 4, order="F")

    t_usd_camera_world = validate_transform(
        t_usd_camera_world,
        "T_usd_camera_world",
    )

    usd_camera_to_opencv = np.diag(
        [1.0, -1.0, -1.0, 1.0]
    )

    t_camera_world = usd_camera_to_opencv @ t_usd_camera_world
    t_world_camera = invert_transform(t_camera_world)

    return (
        validate_transform(t_camera_world, "T_camera_world"),
        t_world_camera,
    )


def camera_intrinsics(camera_params: dict) -> np.ndarray:
    """
    Gibt [cx, cy, fx, fy] zurück.

    Priorität und Formeln entsprechen dem alten GraspItDataset:
    cameraProjection; ansonsten Apertur/Brennweite.
    """
    resolution = camera_params.get("renderProductResolution")

    if resolution is None or len(resolution) != 2:
        raise ValueError("renderProductResolution fehlt")

    width, height = map(float, resolution)

    if width <= 0 or height <= 0:
        raise ValueError("Ungültige Bildauflösung")

    projection = camera_params.get("cameraProjection")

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
        aperture_x, aperture_y = camera_params["cameraAperture"]
        focal = camera_params["cameraFocalLength"]

        fx = float(focal) / float(aperture_x) * width
        fy = float(focal) / float(aperture_y) * height
        cx = width / 2.0
        cy = height / 2.0

    result = np.asarray([cx, cy, fx, fy], dtype=np.float64)

    if not np.isfinite(result).all() or fx <= 0 or fy <= 0:
        raise ValueError(f"Ungültige Intrinsics: {result.tolist()}")

    return result


def project_camera_point(
    point_camera: np.ndarray,
    intrinsics: np.ndarray,
) -> tuple[float, float] | None:
    """
    Projiziert einen Punkt im OpenCV-Kameraframe.

    Gibt None zurück, wenn der Punkt ungültig oder hinter der Kamera ist.
    """
    point = np.asarray(point_camera, dtype=np.float64)
    intrinsics = np.asarray(intrinsics, dtype=np.float64)

    if point.shape != (3,) or intrinsics.shape != (4,):
        raise ValueError("Ungültige Punkt- oder Intrinsics-Form")

    if not np.isfinite(point).all() or point[2] <= 1e-6:
        return None

    cx, cy, fx, fy = intrinsics
    x, y, z = point

    return (
        float(fx * x / z + cx),
        float(fy * y / z + cy),
    )


def palm_visible_in_depth(
    palm_camera: np.ndarray,
    intrinsics: np.ndarray,
    depth_m: np.ndarray,
    margin_m: float = 0.01,
    patch: int = 3,
) -> bool:
    """
    Historischer Palm-Ursprung-Sichtbarkeitstest.

    Verwendet das Original-Tiefenbild ohne Augmentation.
    Dieser Test prüft weder vollständige Greifersichtbarkeit
    noch Kollisionen.
    """
    if not math.isfinite(margin_m) or margin_m < 0 or patch < 0:
        raise ValueError("Ungültige Sichtbarkeitsparameter")

    depth = np.asarray(depth_m)

    if depth.ndim != 2:
        raise ValueError("depth_m muss zweidimensional sein")

    projected = project_camera_point(palm_camera, intrinsics)

    if projected is None:
        return False

    u, v = projected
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

    return bool(
        float(np.asarray(palm_camera)[2])
        <= float(np.median(valid)) + margin_m
    )