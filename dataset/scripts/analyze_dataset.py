#!/usr/bin/env python3
"""
Analysiert GraspIT-Release-HDF5-Dateien.

Ausgabe:
    analysis.json
    analysis.tex
    progress.json

Die HDF5-Dateien werden ausschließlich gelesen. Die Analyse verwendet
einen eigenen Lock und kann parallel zum Konverter laufen.

Hinweis:
    Während der Konvertierung ist das Ergebnis kein atomarer Snapshot
    des gesamten Datensatzes.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
import re
import tempfile
import time
import traceback
from collections import Counter
from pathlib import Path

import h5py
import numpy as np


ANALYSIS_VERSION = "2.1.0"
SUPPORTED_SCHEMA = "graspit-release-v1"

FRAME_RE = re.compile(r"frame_\d+$")

STAGES = (
    "close",
    "lift",
    "horizontal",
    "pendulum",
)


# ---------------------------------------------------------------------
# Dateien atomar schreiben
# ---------------------------------------------------------------------

def atomic_write_text(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)

    fd, temporary_name = tempfile.mkstemp(
        prefix=f".{path.name}.",
        suffix=".tmp",
        dir=path.parent,
    )

    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(content)
            handle.flush()
            os.fsync(handle.fileno())

        os.replace(temporary_name, path)

    except BaseException:
        try:
            os.unlink(temporary_name)
        except FileNotFoundError:
            pass
        raise


def atomic_write_json(path: Path, value: dict) -> None:
    atomic_write_text(
        path,
        json.dumps(
            value,
            indent=2,
            ensure_ascii=False,
            allow_nan=False,
        )
        + "\n",
    )


def text(value) -> str:
    if isinstance(value, bytes):
        return value.decode("utf-8")

    return str(value)


# ---------------------------------------------------------------------
# Online-Statistik
# ---------------------------------------------------------------------

class Stats:
    """
    Numerisch stabile Statistik.

    Die Standardabweichung ist die Populationsstandardabweichung:
        sqrt(M2 / N)
    """

    def __init__(self):
        self.count = 0
        self.mean = 0.0
        self.m2 = 0.0
        self.minimum = None
        self.maximum = None

    def add(self, value) -> None:
        value = float(value)

        if not math.isfinite(value):
            raise ValueError(f"Nicht-endlicher Wert: {value}")

        self.count += 1

        delta = value - self.mean
        self.mean += delta / self.count
        self.m2 += delta * (value - self.mean)

        if self.minimum is None:
            self.minimum = value
            self.maximum = value
        else:
            self.minimum = min(self.minimum, value)
            self.maximum = max(self.maximum, value)

    def add_array(self, values) -> None:
        values = np.asarray(values, dtype=np.float64).reshape(-1)

        if values.size == 0:
            return

        if not np.isfinite(values).all():
            raise ValueError(
                "Statistik enthält nicht-endliche Werte."
            )

        other = Stats()
        other.count = int(values.size)
        other.mean = float(values.mean())
        other.m2 = float(
            np.square(values - other.mean).sum()
        )
        other.minimum = float(values.min())
        other.maximum = float(values.max())

        self.merge(other)

    def merge(self, other: "Stats") -> None:
        if other.count == 0:
            return

        if self.count == 0:
            self.count = other.count
            self.mean = other.mean
            self.m2 = other.m2
            self.minimum = other.minimum
            self.maximum = other.maximum
            return

        total = self.count + other.count
        delta = other.mean - self.mean

        self.m2 += (
            other.m2
            + delta * delta * self.count * other.count / total
        )
        self.mean += delta * other.count / total
        self.count = total

        self.minimum = min(self.minimum, other.minimum)
        self.maximum = max(self.maximum, other.maximum)

    def result(self) -> dict:
        if self.count == 0:
            return {
                "count": 0,
                "min": None,
                "max": None,
                "mean": None,
                "std": None,
            }

        return {
            "count": self.count,
            "min": float(self.minimum),
            "max": float(self.maximum),
            "mean": float(self.mean),
            "std": float(
                math.sqrt(max(0.0, self.m2 / self.count))
            ),
        }


# ---------------------------------------------------------------------
# Aggregation
# ---------------------------------------------------------------------

class Aggregate:
    SCALAR_FIELDS = (
        "scenes",
        "frames",
        "frames_rgb",
        "frames_depth",
        "frames_rgb_depth",
        "objects",
        "missing_asset_ids",
        "good",
        "bad",
        "invalid_category",
        "nonfinite_scores",
        "visible_good_refs",
        "visible_bad_refs",
        "slip_schema_scenes",
        "slip_unavailable_scenes",
        "slip_unavailable_grasps",
        "slip_present",
        "slip_missing",
        "slip_parse_valid",
        "slip_present_invalid",
    )

    STAT_FIELDS = (
        "frames_per_scene",
        "objects_per_scene",
        "visible_objects_per_frame",
        "size_x",
        "size_y",
        "size_z",
        "distance",
        "grasps_per_scene",
        "good_per_scene",
        "bad_per_scene",
        "grasps_per_object",
        "good_per_object",
        "bad_per_object",
        "score_all",
        "score_good",
        "score_bad",
    )

    STAGE_FIELDS = (
        "complete_xyz_rpy",
        "partial_xyz_rpy",
        "all_values_missing",
        "xyz_any_axis_over_2cm",
        "rpy_any_axis_over_10deg",
    )

    def __init__(self):
        for field in self.SCALAR_FIELDS:
            setattr(self, field, 0)

        for field in self.STAT_FIELDS:
            setattr(self, field, Stats())

        self.asset_ids = set()
        self.resolutions = Counter()
        self.converter_versions = Counter()

        self.stages = {
            stage: {
                field: 0
                for field in self.STAGE_FIELDS
            }
            for stage in STAGES
        }

    def merge(self, other: "Aggregate") -> None:
        for field in self.SCALAR_FIELDS:
            setattr(
                self,
                field,
                getattr(self, field) + getattr(other, field),
            )

        for field in self.STAT_FIELDS:
            getattr(self, field).merge(
                getattr(other, field)
            )

        self.asset_ids.update(other.asset_ids)
        self.resolutions.update(other.resolutions)
        self.converter_versions.update(other.converter_versions)

        for stage in STAGES:
            for field in self.STAGE_FIELDS:
                self.stages[stage][field] += (
                    other.stages[stage][field]
                )

    def result(self) -> dict:
        return {
            "counts": {
                "scenes": self.scenes,
                "frames": self.frames,
                "frames_with_rgb": self.frames_rgb,
                "frames_with_depth": self.frames_depth,
                "frames_with_rgb_and_depth": self.frames_rgb_depth,
                "object_instances": self.objects,
                "unique_asset_ids": len(self.asset_ids),
                "objects_without_asset_id": self.missing_asset_ids,
                "good_grasps": self.good,
                "bad_grasps": self.bad,
                "invalid_category_grasps": self.invalid_category,
                "nonfinite_scores": self.nonfinite_scores,
                "visible_good_grasp_frame_references": (
                    self.visible_good_refs
                ),
                "visible_bad_grasp_frame_references": (
                    self.visible_bad_refs
                ),
            },
            "frames_per_scene": self.frames_per_scene.result(),
            "objects_per_scene": self.objects_per_scene.result(),
            "visible_objects_per_frame": (
                self.visible_objects_per_frame.result()
            ),
            "object_size_local_scaled_m": {
                "x": self.size_x.result(),
                "y": self.size_y.result(),
                "z": self.size_z.result(),
            },
            "camera_to_visible_object_origin_m": (
                self.distance.result()
            ),
            "grasps_per_scene": self.grasps_per_scene.result(),
            "good_grasps_per_scene": self.good_per_scene.result(),
            "bad_grasps_per_scene": self.bad_per_scene.result(),
            "grasps_per_object": self.grasps_per_object.result(),
            "good_grasps_per_object": self.good_per_object.result(),
            "bad_grasps_per_object": self.bad_per_object.result(),
            "scores": {
                "all_finite": self.score_all.result(),
                "good_finite": self.score_good.result(),
                "bad_finite": self.score_bad.result(),
            },
            "slip": {
                "schema_scenes": self.slip_schema_scenes,
                "unavailable_scenes": self.slip_unavailable_scenes,
                "unavailable_grasps": self.slip_unavailable_grasps,
                "present": self.slip_present,
                "missing": self.slip_missing,
                "parse_valid": self.slip_parse_valid,
                "present_but_invalid": self.slip_present_invalid,
                "stages": self.stages,
                "stage_denominator": (
                    "Nur Griffe mit vorhandenem und parsebarem "
                    "Slip-Eintrag."
                ),
                "stage_outcomes_validated": False,
            },
            "filter_funnel": {
                "available": False,
                "reason": (
                    "Kandidatenzahlen vor den Filterstufen sind "
                    "im aktuellen HDF5-Schema nicht gespeichert."
                ),
            },
            "resolutions": dict(
                sorted(self.resolutions.items())
            ),
            "converter_versions": dict(
                sorted(self.converter_versions.items())
            ),
        }


# ---------------------------------------------------------------------
# Slip-Statistik
# ---------------------------------------------------------------------

def analyze_slip(
    grasp_group: h5py.Group,
    grasp_count: int,
    local: Aggregate,
) -> None:
    required = (
        "slip_xyz",
        "slip_rpy",
        "slip_present",
        "slip_parse_valid",
        "slip_raw_json",
    )

    if not all(name in grasp_group for name in required):
        local.slip_unavailable_scenes += 1
        local.slip_unavailable_grasps += grasp_count
        return

    xyz = np.asarray(
        grasp_group["slip_xyz"][:],
        dtype=np.float64,
    )
    rpy = np.asarray(
        grasp_group["slip_rpy"][:],
        dtype=np.float64,
    )
    present = np.asarray(
        grasp_group["slip_present"][:],
        dtype=bool,
    )
    parse_valid = np.asarray(
        grasp_group["slip_parse_valid"][:],
        dtype=bool,
    )

    if xyz.shape != (grasp_count, 4, 3):
        raise ValueError(
            f"Ungültige slip_xyz-Form: {xyz.shape}"
        )

    if rpy.shape != (grasp_count, 4, 3):
        raise ValueError(
            f"Ungültige slip_rpy-Form: {rpy.shape}"
        )

    if (
        present.shape != (grasp_count,)
        or parse_valid.shape != (grasp_count,)
    ):
        raise ValueError("Ungültige Slip-Maskenform")

    if len(grasp_group["slip_raw_json"]) != grasp_count:
        raise ValueError(
            "slip_raw_json hat eine falsche Länge"
        )

    if np.any(parse_valid & ~present):
        raise ValueError(
            "Slip kann nicht parsebar und gleichzeitig fehlend sein"
        )

    # NaN ist für fehlende Achsenwerte erlaubt; Inf nicht.
    if np.isinf(xyz).any() or np.isinf(rpy).any():
        raise ValueError(
            "Slip-Arrays enthalten unendliche Werte"
        )

    local.slip_schema_scenes += 1
    local.slip_present += int(present.sum())
    local.slip_missing += int((~present).sum())
    local.slip_parse_valid += int(parse_valid.sum())
    local.slip_present_invalid += int(
        (present & ~parse_valid).sum()
    )

    usable = present & parse_valid

    for stage_index, stage_name in enumerate(STAGES):
        xyz_stage = xyz[:, stage_index, :]
        rpy_stage = rpy[:, stage_index, :]

        xyz_valid = np.isfinite(xyz_stage)
        rpy_valid = np.isfinite(rpy_stage)

        complete = (
            xyz_valid.all(axis=1)
            & rpy_valid.all(axis=1)
        )

        all_missing = (
            ~xyz_valid.any(axis=1)
            & ~rpy_valid.any(axis=1)
        )

        partial = ~(complete | all_missing)

        xyz_over = np.any(
            xyz_valid & (np.abs(xyz_stage) > 0.02),
            axis=1,
        )
        rpy_over = np.any(
            rpy_valid & (np.abs(rpy_stage) > 10.0),
            axis=1,
        )

        local.stages[stage_name]["complete_xyz_rpy"] += int(
            (usable & complete).sum()
        )
        local.stages[stage_name]["partial_xyz_rpy"] += int(
            (usable & partial).sum()
        )
        local.stages[stage_name]["all_values_missing"] += int(
            (usable & all_missing).sum()
        )
        local.stages[stage_name]["xyz_any_axis_over_2cm"] += int(
            (usable & xyz_over).sum()
        )
        local.stages[stage_name]["rpy_any_axis_over_10deg"] += int(
            (usable & rpy_over).sum()
        )


# ---------------------------------------------------------------------
# Szenenanalyse
# ---------------------------------------------------------------------

def validate_ids(
    values,
    grasp_count: int,
    label: str,
) -> np.ndarray:
    ids = np.asarray(values, dtype=np.int64)

    if ids.ndim != 1:
        raise ValueError(
            f"{label}: eindimensionale IDs erwartet"
        )

    if (
        np.any(ids < 0)
        or np.any(ids >= grasp_count)
        or len(np.unique(ids)) != len(ids)
    ):
        raise ValueError(
            f"{label}: ungültige oder doppelte IDs"
        )

    return ids


def analyze_scene(
    path: Path,
    expected_kind: str,
) -> tuple[Aggregate, dict]:
    """
    Analysiert eine Szene zuerst vollständig lokal. Erst danach wird
    sie in die Gesamtsummen übernommen. Bei einem Fehler gibt es
    dadurch keine halbe Szenenzählung.
    """
    local = Aggregate()

    with h5py.File(path, "r") as h5:
        schema = text(h5.attrs.get("schema_version", ""))

        if schema != SUPPORTED_SCHEMA:
            raise ValueError(
                f"Nicht unterstütztes Schema: {schema!r}"
            )

        if not bool(h5.attrs.get("complete", False)):
            raise ValueError(
                "HDF5 ist als unvollständig markiert"
            )

        kind = text(h5.attrs.get("kind", ""))

        if kind != expected_kind:
            raise ValueError(
                f"HDF5-Typ {kind!r}, erwartet {expected_kind!r}"
            )

        converter_version = text(
            h5.attrs.get("converter_version", "unknown")
        )
        local.converter_versions[converter_version] += 1

        for required in ("scene/objects", "grasps", "frames"):
            if required not in h5:
                raise ValueError(
                    f"Benötigte HDF5-Gruppe fehlt: {required}"
                )

        objects = h5["scene/objects"]
        grasps = h5["grasps"]
        frames = h5["frames"]

        object_indices = set()
        object_origins = {}

        for key in sorted(objects.keys(), key=int):
            index = int(key)

            if index in object_indices:
                raise ValueError(
                    f"Doppelter Objektindex: {index}"
                )

            object_indices.add(index)
            group = objects[key]

            asset_id = text(
                group.attrs.get("asset_id", "")
            ).strip()

            if asset_id:
                local.asset_ids.add(asset_id)
            else:
                local.missing_asset_ids += 1

            vertices = np.asarray(
                group["vertices"][:],
                dtype=np.float64,
            )
            scale = np.asarray(
                group["scale"][:],
                dtype=np.float64,
            )
            transform = np.asarray(
                group["T_world_object"][:],
                dtype=np.float64,
            )

            if (
                vertices.ndim != 2
                or vertices.shape[1] != 3
                or len(vertices) == 0
                or not np.isfinite(vertices).all()
            ):
                raise ValueError(
                    f"Objekt {index}: ungültige Mesh-Vertices"
                )

            if (
                scale.shape != (3,)
                or not np.isfinite(scale).all()
            ):
                raise ValueError(
                    f"Objekt {index}: ungültige Skalierung"
                )

            if (
                transform.shape != (4, 4)
                or not np.isfinite(transform).all()
            ):
                raise ValueError(
                    f"Objekt {index}: ungültige Transformation"
                )

            scaled = vertices * scale[None, :]
            extent = scaled.max(axis=0) - scaled.min(axis=0)

            local.size_x.add(extent[0])
            local.size_y.add(extent[1])
            local.size_z.add(extent[2])

            object_origins[index] = transform[:3, 3]

        local.objects = len(object_indices)
        local.objects_per_scene.add(local.objects)

        ids = np.asarray(
            grasps["id"][:],
            dtype=np.int64,
        )
        categories = np.asarray(
            grasps["category"][:],
            dtype=np.int8,
        )
        scores = np.asarray(
            grasps["score"][:],
            dtype=np.float64,
        )
        grasp_objects = np.asarray(
            grasps["object_index"][:],
            dtype=np.int64,
        )

        grasp_count = len(ids)

        if not (
            len(categories)
            == len(scores)
            == len(grasp_objects)
            == grasp_count
        ):
            raise ValueError(
                "Griff-Datasets haben unterschiedliche Längen"
            )

        if not np.array_equal(
            ids,
            np.arange(grasp_count, dtype=np.int64),
        ):
            raise ValueError(
                "Griff-IDs entsprechen nicht den Pool-Indizes"
            )

        if any(
            int(index) not in object_indices
            for index in np.unique(grasp_objects)
        ):
            raise ValueError(
                "Ein Griff verweist auf einen unbekannten Objektindex"
            )

        good = categories == 1
        bad = categories == 0
        invalid = ~(good | bad)
        finite = np.isfinite(scores)

        local.good = int(good.sum())
        local.bad = int(bad.sum())
        local.invalid_category = int(invalid.sum())
        local.nonfinite_scores = int((~finite).sum())

        local.grasps_per_scene.add(grasp_count)
        local.good_per_scene.add(local.good)
        local.bad_per_scene.add(local.bad)

        local.score_all.add_array(scores[finite])
        local.score_good.add_array(scores[finite & good])
        local.score_bad.add_array(scores[finite & bad])

        for index in object_indices:
            belongs = grasp_objects == index

            local.grasps_per_object.add(
                int(belongs.sum())
            )
            local.good_per_object.add(
                int((belongs & good).sum())
            )
            local.bad_per_object.add(
                int((belongs & bad).sum())
            )

        analyze_slip(
            grasps,
            grasp_count,
            local,
        )

        frame_keys = [
            key
            for key in frames.keys()
            if FRAME_RE.fullmatch(key)
        ]

        local.frames = len(frame_keys)
        local.frames_per_scene.add(local.frames)

        for frame_name in frame_keys:
            frame = frames[frame_name]

            has_rgb = "rgb_png" in frame
            has_depth = "depth_png" in frame

            local.frames_rgb += int(has_rgb)
            local.frames_depth += int(has_depth)
            local.frames_rgb_depth += int(
                has_rgb and has_depth
            )

            width = int(frame.attrs.get("width", 0))
            height = int(frame.attrs.get("height", 0))

            if width > 0 and height > 0:
                local.resolutions[f"{width}x{height}"] += 1

            visible = np.asarray(
                frame["visible_object_indices"][:],
                dtype=np.int64,
            )

            if (
                visible.ndim != 1
                or len(np.unique(visible)) != len(visible)
                or any(
                    int(index) not in object_indices
                    for index in visible
                )
            ):
                raise ValueError(
                    f"{frame_name}: ungültige sichtbare Objektindizes"
                )

            local.visible_objects_per_frame.add(len(visible))

            t_camera_world = np.asarray(
                frame["T_camera_world"][:],
                dtype=np.float64,
            )

            if (
                t_camera_world.shape != (4, 4)
                or not np.isfinite(t_camera_world).all()
            ):
                raise ValueError(
                    f"{frame_name}: ungültige Kameratransformation"
                )

            for index in visible:
                origin_world = object_origins[int(index)]

                origin_camera = (
                    t_camera_world[:3, :3] @ origin_world
                    + t_camera_world[:3, 3]
                )

                local.distance.add(
                    np.linalg.norm(origin_camera)
                )

            good_ids = validate_ids(
                frame["visible_good_grasp_ids"][:],
                grasp_count,
                f"{frame_name}/visible_good_grasp_ids",
            )
            bad_ids = validate_ids(
                frame["visible_bad_grasp_ids"][:],
                grasp_count,
                f"{frame_name}/visible_bad_grasp_ids",
            )

            if len(good_ids) and np.any(
                categories[good_ids] != 1
            ):
                raise ValueError(
                    f"{frame_name}: Good-Liste enthält "
                    "eine andere Kategorie"
                )

            if len(bad_ids) and np.any(
                categories[bad_ids] != 0
            ):
                raise ValueError(
                    f"{frame_name}: Bad-Liste enthält "
                    "eine andere Kategorie"
                )

            local.visible_good_refs += len(good_ids)
            local.visible_bad_refs += len(bad_ids)

        local.scenes = 1

        scene_info = {
            "path": str(path),
            "kind": kind,
            "scene_id": int(h5.attrs.get("scene_id", -1)),
            "converter_version": converter_version,
            "frames": local.frames,
            "objects": local.objects,
            "good_grasps": local.good,
            "bad_grasps": local.bad,
            "slip_schema_available": (
                local.slip_schema_scenes == 1
            ),
        }

    return local, scene_info


# ---------------------------------------------------------------------
# HDF5-Dateien finden
# ---------------------------------------------------------------------

def discover_files(root: Path):
    files = []

    for kind, pattern in (
        ("synt", "synt_scenes/scene_*/rscene_*.hdf5"),
        ("real", "real_scenes/rscene_*/rscene_*.hdf5"),
    ):
        files.extend(
            (kind, path)
            for path in sorted(root.glob(pattern))
        )

    return files


# ---------------------------------------------------------------------
# LaTeX
# ---------------------------------------------------------------------

def format_stat(value: dict, digits: int = 2) -> str:
    if not value or value["count"] == 0:
        return "--"

    return (
        f'{value["mean"]:.{digits}f} $\\pm$ '
        f'{value["std"]:.{digits}f} '
        f'[{value["min"]:.{digits}f}, '
        f'{value["max"]:.{digits}f}]'
    )


def make_latex(report: dict) -> str:
    groups = report["statistics"]

    def count(group, key):
        return str(groups[group]["counts"][key])

    rows = [
        (
            "Scenes",
            lambda g: count(g, "scenes"),
        ),
        (
            "RGB-D frames",
            lambda g: count(g, "frames_with_rgb_and_depth"),
        ),
        (
            "Frames per scene",
            lambda g: format_stat(groups[g]["frames_per_scene"], 1),
        ),
        (
            "Object instances",
            lambda g: count(g, "object_instances"),
        ),
        (
            "Unique asset IDs",
            lambda g: count(g, "unique_asset_ids"),
        ),
        (
            "Objects per scene",
            lambda g: format_stat(groups[g]["objects_per_scene"]),
        ),
        (
            "Visible objects per frame",
            lambda g: format_stat(
                groups[g]["visible_objects_per_frame"]
            ),
        ),
        (
            "Object extent X [m]",
            lambda g: format_stat(
                groups[g]["object_size_local_scaled_m"]["x"], 3
            ),
        ),
        (
            "Object extent Y [m]",
            lambda g: format_stat(
                groups[g]["object_size_local_scaled_m"]["y"], 3
            ),
        ),
        (
            "Object extent Z [m]",
            lambda g: format_stat(
                groups[g]["object_size_local_scaled_m"]["z"], 3
            ),
        ),
        (
            "Camera to visible object origin [m]",
            lambda g: format_stat(
                groups[g]["camera_to_visible_object_origin_m"], 3
            ),
        ),
        (
            "Good grasps",
            lambda g: count(g, "good_grasps"),
        ),
        (
            "Bad grasps",
            lambda g: count(g, "bad_grasps"),
        ),
        (
            "Grasps per scene",
            lambda g: format_stat(
                groups[g]["grasps_per_scene"], 1
            ),
        ),
        (
            "Grasps per object",
            lambda g: format_stat(
                groups[g]["grasps_per_object"], 1
            ),
        ),
    ]

    lines = [
        r"\begin{table*}[t]",
        r"\centering",
        r"\caption{Statistics of successfully analyzed GraspIT scenes.}",
        r"\label{tab:graspit_generated_stats}",
        r"\begin{tabular}{lrrr}",
        r"\toprule",
        r"Property & Synthetic & Real & Combined \\",
        r"\midrule",
    ]

    for label, getter in rows:
        lines.append(
            f"{label} & "
            f"{getter('synt')} & "
            f"{getter('real')} & "
            f"{getter('combined')} \\\\"
        )

    lines.extend(
        [
            r"\bottomrule",
            r"\end{tabular}",
            r"\par\smallskip",
            (
                r"\footnotesize Values with dispersion are mean "
                r"$\pm$ population standard deviation [min, max]. "
                r"Object extents use scaled local mesh coordinates. "
                r"Distances use visible object origins."
            ),
            r"\end{table*}",
            "",
            r"\begin{table*}[t]",
            r"\centering",
            (
                r"\caption{Recorded slip values per stage. "
                r"These are not validated pass/fail counts.}"
            ),
            r"\label{tab:graspit_generated_slip}",
            r"\begin{tabular}{llrrr}",
            r"\toprule",
            (
                r"Dataset & Stage & Complete XYZ/RPY & "
                r"XYZ $>2$ cm & RPY $>10^\circ$ \\"
            ),
            r"\midrule",
        ]
    )

    for kind in ("synt", "real", "combined"):
        stages = groups[kind]["slip"]["stages"]

        for stage in STAGES:
            values = stages[stage]

            lines.append(
                f"{kind} & {stage} & "
                f"{values['complete_xyz_rpy']} & "
                f"{values['xyz_any_axis_over_2cm']} & "
                f"{values['rpy_any_axis_over_10deg']} \\\\"
            )

    lines.extend(
        [
            r"\bottomrule",
            r"\end{tabular}",
            r"\par\smallskip",
            (
                r"\footnotesize Threshold counts refer to at least "
                r"one absolute axis value above the threshold among "
                r"present and parseable slip entries."
            ),
            r"\end{table*}",
            "",
        ]
    )

    return "\n".join(lines)


# ---------------------------------------------------------------------
# Analyseablauf
# ---------------------------------------------------------------------

def write_progress(
    path: Path,
    progress: dict,
    aggregates: dict[str, Aggregate],
) -> None:
    progress["updated_at_unix"] = time.time()
    progress["statistics"] = {
        name: aggregate.result()
        for name, aggregate in aggregates.items()
    }

    atomic_write_json(path, progress)


def analyze(root: Path, output: Path) -> int:
    aggregates = {
        "synt": Aggregate(),
        "real": Aggregate(),
        "combined": Aggregate(),
    }

    scenes = []
    errors = []
    started = time.time()

    progress_path = output / "progress.json"

    progress = {
        "analysis_version": ANALYSIS_VERSION,
        "status": "discovering",
        "started_at_unix": started,
        "updated_at_unix": started,
        "total_files": 0,
        "processed_files": 0,
        "successful_scenes": 0,
        "failed_scenes": 0,
        "current_file": None,
        "current_kind": None,
        "latest_error": None,
    }

    write_progress(
        progress_path,
        progress,
        aggregates,
    )

    files = discover_files(root)
    progress["total_files"] = len(files)

    if not files:
        progress["status"] = "failed"
        progress["error"] = (
            f"Keine Release-HDF5-Dateien gefunden unter {root}"
        )

        write_progress(
            progress_path,
            progress,
            aggregates,
        )

        print(f"[ERROR] {progress['error']}", flush=True)
        return 1

    progress["status"] = "running"

    write_progress(
        progress_path,
        progress,
        aggregates,
    )

    for index, (kind, path) in enumerate(files, start=1):
        progress["current_file"] = str(path)
        progress["current_kind"] = kind

        write_progress(
            progress_path,
            progress,
            aggregates,
        )

        print(
            f"[{index}/{len(files)}] {kind}: {path}",
            flush=True,
        )

        try:
            local, info = analyze_scene(path, kind)

            aggregates[kind].merge(local)
            aggregates["combined"].merge(local)
            scenes.append(info)

        except Exception as exc:
            error = {
                "kind": kind,
                "path": str(path),
                "error": str(exc),
            }
            errors.append(error)
            progress["latest_error"] = error

            print(
                f"[ERROR] {path}: {exc}",
                flush=True,
            )

        progress["processed_files"] = index
        progress["successful_scenes"] = len(scenes)
        progress["failed_scenes"] = len(errors)

        write_progress(
            progress_path,
            progress,
            aggregates,
        )

    finished = time.time()

    report = {
        "analysis_version": ANALYSIS_VERSION,
        "hdf5_schema": SUPPORTED_SCHEMA,
        "dataset_root": str(root),
        "started_at_unix": started,
        "finished_at_unix": finished,
        "duration_seconds": finished - started,
        "discovered_hdf5_files": len(files),
        "successful_scenes": len(scenes),
        "failed_scenes": len(errors),
        "snapshot_warning": (
            "Bei parallel laufender Konvertierung ist dies kein "
            "atomarer Snapshot des gesamten Datensatzes."
        ),
        "definitions": {
            "frames": (
                "HDF5-Framegruppen. RGB und Tiefe werden anhand "
                "vorhandener Datasets gezählt, nicht dekodiert."
            ),
            "unique_objects": (
                "Unterschiedliche nichtleere Asset-IDs. Combined ist "
                "die Mengenvereinigung von synt und real."
            ),
            "object_size": (
                "Achsenparallele Ausdehnung der skalierten "
                "Mesh-Vertices im lokalen Objektframe in Metern."
            ),
            "distance": (
                "Euklidischer Abstand vom Kameraursprung zum "
                "YAML-Objektursprung für sichtbare Objekt-Frame-Paare."
            ),
            "std": (
                "Populationsstandardabweichung, Division durch N."
            ),
            "good_bad": (
                "Gespeicherte Kategorie: 1=good, 0=bad. "
                "Keine erneute Score-Berechnung."
            ),
            "slip_threshold": (
                "Mindestens ein absoluter Achsenwert über dem "
                "Grenzwert. Nur vorhandene und parsebare Einträge."
            ),
            "slip_stage_status": (
                "Keine validierte Pass-/Fail-Klassifikation."
            ),
            "visible_grasp_references": (
                "Griff-Frame-Referenzen: Ein Szenengriff kann "
                "in mehreren Frames gezählt werden."
            ),
        },
        "statistics": {
            name: aggregate.result()
            for name, aggregate in aggregates.items()
        },
        "scenes": scenes,
        "errors": errors,
    }

    atomic_write_json(
        output / "analysis.json",
        report,
    )

    atomic_write_text(
        output / "analysis.tex",
        make_latex(report),
    )

    progress["status"] = (
        "completed_with_errors" if errors else "completed"
    )
    progress["current_file"] = None
    progress["current_kind"] = None
    progress["finished_at_unix"] = finished

    write_progress(
        progress_path,
        progress,
        aggregates,
    )

    print(
        f"[DONE] erfolgreich={len(scenes)}, "
        f"fehlerhaft={len(errors)}",
        flush=True,
    )
    print(
        f"[JSON] {output / 'analysis.json'}",
        flush=True,
    )
    print(
        f"[LATEX] {output / 'analysis.tex'}",
        flush=True,
    )

    return 1 if errors else 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Analysiert GraspIT-Release-HDF5-Dateien."
    )
    parser.add_argument(
        "--dataset-root",
        required=True,
        type=Path,
    )
    parser.add_argument(
        "--output-dir",
        required=True,
        type=Path,
    )

    args = parser.parse_args()

    root = args.dataset_root.resolve()
    output = args.output_dir.resolve()

    if not root.is_dir():
        parser.error(f"Dataset nicht gefunden: {root}")

    output.mkdir(parents=True, exist_ok=True)

    # Nur Analyseprozesse gegenseitig ausschließen.
    # Der Konverter verwendet weiterhin .import.lock.
    lock_path = output / ".analysis.lock"

    with lock_path.open("a+") as lock:
        try:
            fcntl.flock(
                lock.fileno(),
                fcntl.LOCK_EX | fcntl.LOCK_NB,
            )
        except BlockingIOError:
            print(
                "[ERROR] Eine andere Analyse läuft bereits.",
                flush=True,
            )
            return 2

        try:
            return analyze(root, output)

        except Exception as exc:
            atomic_write_json(
                output / "progress.json",
                {
                    "analysis_version": ANALYSIS_VERSION,
                    "status": "failed",
                    "updated_at_unix": time.time(),
                    "error": str(exc),
                    "traceback": traceback.format_exc(),
                },
            )

            traceback.print_exc()
            return 1

        finally:
            fcntl.flock(lock.fileno(), fcntl.LOCK_UN)


if __name__ == "__main__":
    raise SystemExit(main())