#!/usr/bin/env python3
"""
Analysiert GraspIT Release-HDF5-Dateien.

Schreibt:
    <output-dir>/analysis.json
    <output-dir>/analysis.tex
    <output-dir>/progress.json

Es werden keine HDF5-Dateien verändert.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import tempfile
import time
import traceback
from collections import Counter
from pathlib import Path

import h5py
import numpy as np


SUPPORTED_SCHEMA = "graspit-release-v1"
ANALYSIS_VERSION = "1.0.0"


def atomic_write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)

    fd, temporary_name = tempfile.mkstemp(
        prefix=f".{path.name}.",
        suffix=".tmp",
        dir=path.parent,
    )

    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(text)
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


class RunningStats:
    """
    Numerisch stabile Online-Statistik.

    std ist die Populationsstandardabweichung, also sqrt(M2 / N).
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
            raise ValueError(f"Nicht-endlicher Statistikwert: {value}")

        self.count += 1

        delta = value - self.mean
        self.mean += delta / self.count
        self.m2 += delta * (value - self.mean)

        self.minimum = (
            value
            if self.minimum is None
            else min(self.minimum, value)
        )
        self.maximum = (
            value
            if self.maximum is None
            else max(self.maximum, value)
        )

    def add_array(self, values) -> None:
        for value in np.asarray(values).reshape(-1):
            self.add(value)

    def merge(self, other: "RunningStats") -> None:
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

    def as_dict(self) -> dict:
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


class Aggregate:
    def __init__(self):
        self.scenes = 0
        self.frames = 0
        self.frames_with_rgb = 0
        self.frames_with_depth = 0
        self.frames_with_rgb_and_depth = 0

        self.objects = 0
        self.missing_asset_ids = 0
        self.unique_asset_ids = set()

        self.good_grasps = 0
        self.bad_grasps = 0
        self.invalid_category_grasps = 0

        self.visible_good_references = 0
        self.visible_bad_references = 0

        self.frames_per_scene = RunningStats()
        self.objects_per_scene = RunningStats()
        self.visible_objects_per_frame = RunningStats()

        self.object_size_x_m = RunningStats()
        self.object_size_y_m = RunningStats()
        self.object_size_z_m = RunningStats()

        self.camera_to_visible_object_origin_m = RunningStats()

        self.grasps_per_scene = RunningStats()
        self.good_grasps_per_scene = RunningStats()
        self.bad_grasps_per_scene = RunningStats()

        self.grasps_per_object = RunningStats()
        self.good_grasps_per_object = RunningStats()
        self.bad_grasps_per_object = RunningStats()

        self.score_all = RunningStats()
        self.score_good = RunningStats()
        self.score_bad = RunningStats()
        self.nonfinite_scores = 0

        self.resolutions = Counter()

    def merge(self, other: "Aggregate") -> None:
        scalar_fields = (
            "scenes",
            "frames",
            "frames_with_rgb",
            "frames_with_depth",
            "frames_with_rgb_and_depth",
            "objects",
            "missing_asset_ids",
            "good_grasps",
            "bad_grasps",
            "invalid_category_grasps",
            "visible_good_references",
            "visible_bad_references",
            "nonfinite_scores",
        )

        for field in scalar_fields:
            setattr(
                self,
                field,
                getattr(self, field) + getattr(other, field),
            )

        self.unique_asset_ids.update(other.unique_asset_ids)
        self.resolutions.update(other.resolutions)

        stat_fields = (
            "frames_per_scene",
            "objects_per_scene",
            "visible_objects_per_frame",
            "object_size_x_m",
            "object_size_y_m",
            "object_size_z_m",
            "camera_to_visible_object_origin_m",
            "grasps_per_scene",
            "good_grasps_per_scene",
            "bad_grasps_per_scene",
            "grasps_per_object",
            "good_grasps_per_object",
            "bad_grasps_per_object",
            "score_all",
            "score_good",
            "score_bad",
        )

        for field in stat_fields:
            getattr(self, field).merge(getattr(other, field))

    def as_dict(self) -> dict:
        return {
            "counts": {
                "scenes": self.scenes,
                "frames": self.frames,
                "frames_with_rgb_dataset": self.frames_with_rgb,
                "frames_with_depth_dataset": self.frames_with_depth,
                "frames_with_rgb_and_depth_datasets": (
                    self.frames_with_rgb_and_depth
                ),
                "object_instances": self.objects,
                "unique_asset_ids": len(self.unique_asset_ids),
                "objects_without_asset_id": self.missing_asset_ids,
                "good_grasps": self.good_grasps,
                "bad_grasps": self.bad_grasps,
                "invalid_category_grasps": (
                    self.invalid_category_grasps
                ),
                "visible_good_grasp_frame_references": (
                    self.visible_good_references
                ),
                "visible_bad_grasp_frame_references": (
                    self.visible_bad_references
                ),
                "nonfinite_grasp_scores": self.nonfinite_scores,
            },
            "frames_per_scene": self.frames_per_scene.as_dict(),
            "objects_per_scene": self.objects_per_scene.as_dict(),
            "visible_objects_per_frame": (
                self.visible_objects_per_frame.as_dict()
            ),
            "object_size_local_scaled_m": {
                "x": self.object_size_x_m.as_dict(),
                "y": self.object_size_y_m.as_dict(),
                "z": self.object_size_z_m.as_dict(),
            },
            "camera_to_visible_object_origin_m": (
                self.camera_to_visible_object_origin_m.as_dict()
            ),
            "grasps_per_scene": self.grasps_per_scene.as_dict(),
            "good_grasps_per_scene": (
                self.good_grasps_per_scene.as_dict()
            ),
            "bad_grasps_per_scene": (
                self.bad_grasps_per_scene.as_dict()
            ),
            "grasps_per_object": self.grasps_per_object.as_dict(),
            "good_grasps_per_object": (
                self.good_grasps_per_object.as_dict()
            ),
            "bad_grasps_per_object": (
                self.bad_grasps_per_object.as_dict()
            ),
            "grasp_score": {
                "all_finite": self.score_all.as_dict(),
                "good_finite": self.score_good.as_dict(),
                "bad_finite": self.score_bad.as_dict(),
            },
            "resolutions_width_x_height": dict(
                sorted(self.resolutions.items())
            ),
            "slip_test_stages": {
                "available": False,
                "counts": None,
                "reason": (
                    "graspit-release-v1 speichert keine separaten "
                    "ursprünglichen Slip-Test-Stufen. Sie lassen "
                    "sich aus penalisierten Scores nicht zuverlässig "
                    "rekonstruieren."
                ),
            },
            "filter_funnel": {
                "available": False,
                "reason": (
                    "Kandidatenzahlen vor den Filterstufen sind im "
                    "aktuellen Release-HDF5 nicht gespeichert."
                ),
            },
        }


def attribute_text(value) -> str:
    if isinstance(value, bytes):
        return value.decode("utf-8")

    return str(value)


def read_scene(path: Path, expected_kind: str) -> tuple[Aggregate, dict]:
    """
    Analysiert eine Szene vollständig in einem lokalen Aggregate.

    Erst nach erfolgreichem Abschluss wird sie in die Gesamtsummen
    übernommen. So entstehen keine Teilzählungen bei defekten Szenen.
    """
    local = Aggregate()

    with h5py.File(path, "r") as h5:
        schema = attribute_text(h5.attrs.get("schema_version", ""))

        if schema != SUPPORTED_SCHEMA:
            raise ValueError(f"Nicht unterstütztes Schema: {schema!r}")

        if not bool(h5.attrs.get("complete", False)):
            raise ValueError("HDF5 ist als unvollständig markiert")

        file_kind = attribute_text(h5.attrs.get("kind", ""))

        if file_kind != expected_kind:
            raise ValueError(
                f"Typ in HDF5={file_kind!r}, erwartet={expected_kind!r}"
            )

        for required in ("scene/objects", "grasps", "frames"):
            if required not in h5:
                raise ValueError(f"Fehlende Gruppe: {required}")

        objects_group = h5["scene/objects"]
        grasps_group = h5["grasps"]
        frames_group = h5["frames"]

        object_keys = sorted(objects_group.keys(), key=int)

        object_origins = {}
        object_ids = set()

        for key in object_keys:
            index = int(key)

            if index in object_ids:
                raise ValueError(f"Doppelter Objektindex: {index}")

            object_ids.add(index)
            group = objects_group[key]

            asset_id = attribute_text(
                group.attrs.get("asset_id", "")
            ).strip()

            if asset_id:
                local.unique_asset_ids.add(asset_id)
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
                or vertices.shape[0] == 0
                or not np.isfinite(vertices).all()
            ):
                raise ValueError(
                    f"Objekt {index}: ungültige Mesh-Vertices"
                )

            if scale.shape != (3,) or not np.isfinite(scale).all():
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
            extents = scaled.max(axis=0) - scaled.min(axis=0)

            local.object_size_x_m.add(extents[0])
            local.object_size_y_m.add(extents[1])
            local.object_size_z_m.add(extents[2])

            object_origins[index] = transform[:3, 3]

        local.objects = len(object_keys)
        local.objects_per_scene.add(local.objects)

        categories = np.asarray(
            grasps_group["category"][:],
            dtype=np.int8,
        )
        scores = np.asarray(
            grasps_group["score"][:],
            dtype=np.float64,
        )
        grasp_object_indices = np.asarray(
            grasps_group["object_index"][:],
            dtype=np.int64,
        )
        grasp_ids = np.asarray(
            grasps_group["id"][:],
            dtype=np.int64,
        )

        count = len(categories)

        if not (
            len(scores)
            == len(grasp_object_indices)
            == len(grasp_ids)
            == count
        ):
            raise ValueError(
                "Griff-Datasets haben unterschiedliche Längen"
            )

        if not np.array_equal(
            grasp_ids,
            np.arange(count, dtype=np.int64),
        ):
            raise ValueError(
                "Griff-IDs entsprechen nicht den Pool-Indizes"
            )

        if any(
            int(index) not in object_ids
            for index in np.unique(grasp_object_indices)
        ):
            raise ValueError(
                "Ein Griff verweist auf einen unbekannten Objektindex"
            )

        good = categories == 1
        bad = categories == 0
        invalid = ~(good | bad)

        local.good_grasps = int(good.sum())
        local.bad_grasps = int(bad.sum())
        local.invalid_category_grasps = int(invalid.sum())

        local.grasps_per_scene.add(count)
        local.good_grasps_per_scene.add(local.good_grasps)
        local.bad_grasps_per_scene.add(local.bad_grasps)

        finite = np.isfinite(scores)
        local.nonfinite_scores = int((~finite).sum())

        local.score_all.add_array(scores[finite])
        local.score_good.add_array(scores[finite & good])
        local.score_bad.add_array(scores[finite & bad])

        for object_index in object_ids:
            mask = grasp_object_indices == object_index

            local.grasps_per_object.add(int(mask.sum()))
            local.good_grasps_per_object.add(
                int((mask & good).sum())
            )
            local.bad_grasps_per_object.add(
                int((mask & bad).sum())
            )

        frame_keys = list(frames_group.keys())
        local.frames = len(frame_keys)
        local.frames_per_scene.add(local.frames)

        for frame_name in frame_keys:
            frame = frames_group[frame_name]

            has_rgb = "rgb_png" in frame
            has_depth = "depth_png" in frame

            local.frames_with_rgb += int(has_rgb)
            local.frames_with_depth += int(has_depth)
            local.frames_with_rgb_and_depth += int(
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

            if len(np.unique(visible)) != len(visible):
                raise ValueError(
                    f"{frame_name}: doppelte sichtbare Objektindizes"
                )

            if any(int(index) not in object_ids for index in visible):
                raise ValueError(
                    f"{frame_name}: unbekannter sichtbarer Objektindex"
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

            for object_index in visible:
                origin_world = object_origins[int(object_index)]

                origin_camera = (
                    t_camera_world[:3, :3] @ origin_world
                    + t_camera_world[:3, 3]
                )

                local.camera_to_visible_object_origin_m.add(
                    np.linalg.norm(origin_camera)
                )

            for dataset_name, expected_category in (
                ("visible_good_grasp_ids", 1),
                ("visible_bad_grasp_ids", 0),
            ):
                ids = np.asarray(
                    frame[dataset_name][:],
                    dtype=np.int64,
                )

                if (
                    np.any(ids < 0)
                    or np.any(ids >= count)
                    or len(np.unique(ids)) != len(ids)
                ):
                    raise ValueError(
                        f"{frame_name}: ungültige oder doppelte IDs "
                        f"in {dataset_name}"
                    )

                if len(ids) and np.any(
                    categories[ids] != expected_category
                ):
                    raise ValueError(
                        f"{frame_name}: Kategorie widerspricht "
                        f"{dataset_name}"
                    )

                if dataset_name == "visible_good_grasp_ids":
                    local.visible_good_references += len(ids)
                else:
                    local.visible_bad_references += len(ids)

        local.scenes = 1

        scene_info = {
            "path": str(path),
            "kind": expected_kind,
            "scene_id": int(h5.attrs.get("scene_id", -1)),
            "frames": local.frames,
            "objects": local.objects,
            "good_grasps": local.good_grasps,
            "bad_grasps": local.bad_grasps,
            "invalid_category_grasps": (
                local.invalid_category_grasps
            ),
        }

    return local, scene_info


def discover_files(root: Path) -> list[tuple[str, Path]]:
    result = []

    for kind, pattern in (
        ("synt", "synt_scenes/scene_*/rscene_*.hdf5"),
        ("real", "real_scenes/rscene_*/rscene_*.hdf5"),
    ):
        result.extend(
            (kind, path)
            for path in sorted(root.glob(pattern))
        )

    return result


def format_stat(value: dict, digits: int = 3) -> str:
    if value["count"] == 0:
        return "--"

    return (
        f'{value["mean"]:.{digits}f} '
        f'$\\pm$ {value["std"]:.{digits}f} '
        f'[{value["min"]:.{digits}f}, '
        f'{value["max"]:.{digits}f}]'
    )


def latex_escape(text: str) -> str:
    replacements = {
        "\\": r"\textbackslash{}",
        "&": r"\&",
        "%": r"\%",
        "$": r"\$",
        "#": r"\#",
        "_": r"\_",
        "{": r"\{",
        "}": r"\}",
        "~": r"\textasciitilde{}",
        "^": r"\textasciicircum{}",
    }

    return "".join(
        replacements.get(character, character)
        for character in text
    )


def make_latex(report: dict) -> str:
    """
    Erstellt eine Tabelle für synt, real und gesamt.
    Benötigt booktabs.
    """
    groups = report["statistics"]

    def counts(group, key):
        return str(groups[group]["counts"][key])

    def stat(group, key, digits=3):
        return format_stat(groups[group][key], digits)

    def size(group, axis):
        return format_stat(
            groups[group]["object_size_local_scaled_m"][axis]
        )

    rows = [
        (
            "Szenen",
            lambda group: counts(group, "scenes"),
        ),
        (
            "Frames mit RGB und Tiefe",
            lambda group: counts(
                group,
                "frames_with_rgb_and_depth_datasets",
            ),
        ),
        (
            "Frames pro Szene",
            lambda group: stat(group, "frames_per_scene", 1),
        ),
        (
            "Objektinstanzen",
            lambda group: counts(group, "object_instances"),
        ),
        (
            "Eindeutige Asset-IDs",
            lambda group: counts(group, "unique_asset_ids"),
        ),
        (
            "Objekte pro Szene",
            lambda group: stat(group, "objects_per_scene", 2),
        ),
        (
            "Sichtbare Objekte pro Frame",
            lambda group: stat(
                group,
                "visible_objects_per_frame",
                2,
            ),
        ),
        (
            "Objektgröße X [m]",
            lambda group: size(group, "x"),
        ),
        (
            "Objektgröße Y [m]",
            lambda group: size(group, "y"),
        ),
        (
            "Objektgröße Z [m]",
            lambda group: size(group, "z"),
        ),
        (
            "Kamera--Objektursprung [m]",
            lambda group: stat(
                group,
                "camera_to_visible_object_origin_m",
            ),
        ),
        (
            "Gute Griffe",
            lambda group: counts(group, "good_grasps"),
        ),
        (
            "Schlechte Griffe",
            lambda group: counts(group, "bad_grasps"),
        ),
        (
            "Griffe pro Szene",
            lambda group: stat(group, "grasps_per_scene", 1),
        ),
        (
            "Griffe pro Objektinstanz",
            lambda group: stat(group, "grasps_per_object", 1),
        ),
    ]

    lines = [
        r"\begin{table*}[t]",
        r"\centering",
        r"\caption{Statistik der erfolgreich analysierten GraspIT-HDF5-Szenen.}",
        r"\label{tab:graspit_generated_stats}",
        r"\begin{tabular}{lrrr}",
        r"\toprule",
        r"Eigenschaft & Synthetisch & Real & Gesamt \\",
        r"\midrule",
    ]

    for label, getter in rows:
        lines.append(
            f"{latex_escape(label)} & "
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
                r"\footnotesize Werte mit Streuung: "
                r"Mittelwert $\pm$ Populationsstandardabweichung "
                r"[Minimum, Maximum]. Objektgrößen sind lokale, "
                r"skalierte Mesh-Ausdehnungen. Kameraabstände beziehen "
                r"sich auf sichtbare Objektursprünge."
            ),
            r"\end{table*}",
            "",
        ]
    )

    return "\n".join(lines)


def analyze(root: Path, output_dir: Path) -> int:
    files = discover_files(root)

    if not files:
        raise RuntimeError(
            f"Keine Release-HDF5-Dateien gefunden unter {root}"
        )

    started = time.time()

    aggregates = {
        "synt": Aggregate(),
        "real": Aggregate(),
        "combined": Aggregate(),
    }

    scenes = []
    errors = []

    progress_path = output_dir / "progress.json"

    progress = {
        "status": "running",
        "started_at_unix": started,
        "updated_at_unix": started,
        "total_files": len(files),
        "processed_files": 0,
        "successful_scenes": 0,
        "failed_scenes": 0,
        "current_file": None,
        "current_kind": None,
        "statistics": {
            key: value.as_dict()
            for key, value in aggregates.items()
        },
    }

    atomic_write_json(progress_path, progress)

    for index, (kind, path) in enumerate(files, start=1):
        progress["current_file"] = str(path)
        progress["current_kind"] = kind
        progress["updated_at_unix"] = time.time()
        atomic_write_json(progress_path, progress)

        print(
            f"[{index}/{len(files)}] {kind}: {path}",
            flush=True,
        )

        try:
            local, scene_info = read_scene(path, kind)

            aggregates[kind].merge(local)
            aggregates["combined"].merge(local)
            scenes.append(scene_info)

        except Exception as exc:
            error = {
                "kind": kind,
                "path": str(path),
                "error": str(exc),
            }
            errors.append(error)

            print(
                f"[ERROR] {path}: {exc}",
                flush=True,
            )

        progress["processed_files"] = index
        progress["successful_scenes"] = len(scenes)
        progress["failed_scenes"] = len(errors)
        progress["updated_at_unix"] = time.time()
        progress["statistics"] = {
            key: value.as_dict()
            for key, value in aggregates.items()
        }
        progress["latest_error"] = errors[-1] if errors else None

        atomic_write_json(progress_path, progress)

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
        "definitions": {
            "frame": (
                "Eine HDF5-Framegruppe; RGB/Tiefe werden anhand "
                "vorhandener Datasets gezählt, nicht dekodiert."
            ),
            "unique_objects": (
                "Unterschiedliche nichtleere asset_id-Werte. "
                "Gesamt ist die Mengenvereinigung über synt und real."
            ),
            "object_size_xyz": (
                "Achsenparallele Ausdehnung der skalierten Mesh-Vertices "
                "im lokalen Objektframe, in Metern."
            ),
            "distance": (
                "Euklidische Distanz vom Kameraursprung zum "
                "YAML-Objektursprung für sichtbare Objekt-Frame-Paare."
            ),
            "std": "Populationsstandardabweichung (Division durch N).",
            "good_bad": (
                "Gespeicherte category-Werte: 1=good, 0=bad. "
                "Keine erneute Score-Berechnung."
            ),
            "visible_grasp_references": (
                "Griff-Frame-Referenzen; ein Szenengriff kann "
                "in mehreren Frames gezählt werden."
            ),
            "slip_stages": (
                "Nicht verfügbar: im Release-Schema v1 nicht "
                "separat gespeichert."
            ),
        },
        "statistics": {
            key: value.as_dict()
            for key, value in aggregates.items()
        },
        "scenes": scenes,
        "errors": errors,
    }

    output_dir.mkdir(parents=True, exist_ok=True)

    atomic_write_json(
        output_dir / "analysis.json",
        report,
    )

    atomic_write_text(
        output_dir / "analysis.tex",
        make_latex(report),
    )

    progress["status"] = (
        "completed_with_errors" if errors else "completed"
    )
    progress["updated_at_unix"] = finished
    progress["finished_at_unix"] = finished
    progress["current_file"] = None
    progress["current_kind"] = None
    progress["statistics"] = report["statistics"]

    atomic_write_json(progress_path, progress)

    print(
        f"[DONE] erfolgreich={len(scenes)}, "
        f"fehlerhaft={len(errors)}",
        flush=True,
    )
    print(f"[JSON]  {output_dir / 'analysis.json'}", flush=True)
    print(f"[LATEX] {output_dir / 'analysis.tex'}", flush=True)

    return 1 if errors else 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Analysiert GraspIT Release-HDF5-Dateien."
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
    output_dir = args.output_dir.resolve()

    if not root.is_dir():
        parser.error(f"Dataset nicht gefunden: {root}")

    output_dir.mkdir(parents=True, exist_ok=True)

    # Gleicher Lock wie Import/Konvertierung:
    # Während der Analyse werden Szenen nicht ausgetauscht.
    lock_path = root / ".import.lock"

    import fcntl

    with lock_path.open("a+") as lock:
        try:
            fcntl.flock(
                lock.fileno(),
                fcntl.LOCK_EX | fcntl.LOCK_NB,
            )
        except BlockingIOError:
            print(
                "[ERROR] Dataset ist durch Import, Konvertierung "
                "oder eine andere Analyse gesperrt.",
                flush=True,
            )
            return 2

        try:
            return analyze(root, output_dir)

        except Exception as exc:
            error_progress = {
                "status": "failed",
                "updated_at_unix": time.time(),
                "error": str(exc),
                "traceback": traceback.format_exc(),
            }

            atomic_write_json(
                output_dir / "progress.json",
                error_progress,
            )

            print(f"[ERROR] {exc}", flush=True)
            traceback.print_exc()
            return 1

        finally:
            fcntl.flock(lock.fileno(), fcntl.LOCK_UN)


if __name__ == "__main__":
    raise SystemExit(main())