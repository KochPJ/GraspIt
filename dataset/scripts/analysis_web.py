#!/usr/bin/env python3
"""
Streamlit-Webseite für die GraspIT-Dataset-Analyse.

Diese Datei startet scripts.analyze_dataset als separaten Python-Prozess
und zeigt dessen progress.json während der Verarbeitung an.
"""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path

import streamlit as st


DATASET_ROOT = Path(
    os.environ.get(
        "GRASPIT_DATASET_ROOT",
        "/data/dataset",
    )
)

OUTPUT_DIR = Path(
    os.environ.get(
        "GRASPIT_ANALYSIS_OUTPUT",
        "/data/dataset/analysis",
    )
)

PROGRESS_PATH = OUTPUT_DIR / "progress.json"
REPORT_PATH = OUTPUT_DIR / "analysis.json"
LATEX_PATH = OUTPUT_DIR / "analysis.tex"
LOG_PATH = OUTPUT_DIR / "analysis.log"

STAGES = (
    "close",
    "lift",
    "horizontal",
    "pendulum",
)


st.set_page_config(
    page_title="GraspIT Dataset Analysis",
    layout="wide",
)


# ---------------------------------------------------------------------
# Hilfsfunktionen
# ---------------------------------------------------------------------

def read_json_file(path: Path):
    if not path.is_file():
        return None

    try:
        with path.open("r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, json.JSONDecodeError):
        return None


def format_stat(value, digits=2):
    if not value or not value.get("count"):
        return "–"

    return (
        f'{value["mean"]:.{digits}f} ± '
        f'{value["std"]:.{digits}f} '
        f'[{value["min"]:.{digits}f}, '
        f'{value["max"]:.{digits}f}]'
    )


def log_tail():
    if not LOG_PATH.is_file():
        return ""

    try:
        lines = LOG_PATH.read_text(
            encoding="utf-8",
            errors="replace",
        ).splitlines()

        return "\n".join(lines[-100:])

    except OSError as exc:
        return f"Log konnte nicht gelesen werden: {exc}"


def overview_rows(statistics):
    rows = []

    for kind in ("synt", "real", "combined"):
        group = statistics.get(kind)

        if not group:
            continue

        counts = group["counts"]

        rows.append(
            {
                "Bereich": kind,
                "Szenen": counts["scenes"],
                "Frames": counts["frames"],
                "RGB + Tiefe": (
                    counts["frames_with_rgb_and_depth"]
                ),
                "Frames/Szene": format_stat(
                    group["frames_per_scene"],
                    1,
                ),
                "Objektinstanzen": (
                    counts["object_instances"]
                ),
                "Unique Asset-IDs": (
                    counts["unique_asset_ids"]
                ),
                "Objekte/Szene": format_stat(
                    group["objects_per_scene"]
                ),
                "Sichtbare Objekte/Frame": format_stat(
                    group["visible_objects_per_frame"]
                ),
                "Good": counts["good_grasps"],
                "Bad": counts["bad_grasps"],
            }
        )

    return rows


def geometry_rows(statistics):
    rows = []

    for kind in ("synt", "real", "combined"):
        group = statistics.get(kind)

        if not group:
            continue

        sizes = group["object_size_local_scaled_m"]

        rows.append(
            {
                "Bereich": kind,
                "Größe X [m]": format_stat(
                    sizes["x"],
                    3,
                ),
                "Größe Y [m]": format_stat(
                    sizes["y"],
                    3,
                ),
                "Größe Z [m]": format_stat(
                    sizes["z"],
                    3,
                ),
                "Kamera–Objektursprung [m]": format_stat(
                    group["camera_to_visible_object_origin_m"],
                    3,
                ),
            }
        )

    return rows


def grasp_rows(statistics):
    rows = []

    for kind in ("synt", "real", "combined"):
        group = statistics.get(kind)

        if not group:
            continue

        counts = group["counts"]
        slip = group["slip"]

        rows.append(
            {
                "Bereich": kind,
                "Good": counts["good_grasps"],
                "Bad": counts["bad_grasps"],
                "Kategorie ungültig": (
                    counts["invalid_category_grasps"]
                ),
                "Griffe/Szene": format_stat(
                    group["grasps_per_scene"],
                    1,
                ),
                "Good/Objekt": format_stat(
                    group["good_grasps_per_object"],
                    1,
                ),
                "Bad/Objekt": format_stat(
                    group["bad_grasps_per_object"],
                    1,
                ),
                "Score gesamt": format_stat(
                    group["scores"]["all_finite"],
                    3,
                ),
                "Score Good": format_stat(
                    group["scores"]["good_finite"],
                    3,
                ),
                "Score Bad": format_stat(
                    group["scores"]["bad_finite"],
                    3,
                ),
                "Slip vorhanden": slip["present"],
                "Slip fehlend": slip["missing"],
                "Slip parsebar": slip["parse_valid"],
                "Slip ungültig": (
                    slip["present_but_invalid"]
                ),
                "Slip-Schema fehlt: Szenen": (
                    slip["unavailable_scenes"]
                ),
            }
        )

    return rows


def slip_rows(statistics):
    rows = []

    for kind in ("synt", "real", "combined"):
        group = statistics.get(kind)

        if not group:
            continue

        for stage in STAGES:
            values = group["slip"]["stages"][stage]

            rows.append(
                {
                    "Bereich": kind,
                    "Stufe": stage,
                    "XYZ + RPY vollständig": (
                        values["complete_xyz_rpy"]
                    ),
                    "Teilweise fehlend": (
                        values["partial_xyz_rpy"]
                    ),
                    "Alle Werte fehlend": (
                        values["all_values_missing"]
                    ),
                    "XYZ: Achse > 2 cm": (
                        values["xyz_any_axis_over_2cm"]
                    ),
                    "RPY: Achse > 10°": (
                        values["rpy_any_axis_over_10deg"]
                    ),
                }
            )

    return rows


def start_analysis():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    previous = st.session_state.get("analysis_process")

    if previous is not None and previous.poll() is None:
        st.warning(
            "In dieser Browser-Sitzung läuft bereits eine Analyse."
        )
        return

    command = [
        "python",
        "-m",
        "scripts.analyze_dataset",
        "--dataset-root",
        str(DATASET_ROOT),
        "--output-dir",
        str(OUTPUT_DIR),
    ]

    # Zeitpunkt vor Popen erfassen, damit auch ein sehr schnell
    # geschriebener Fortschritt als neuer Lauf erkannt wird.
    start_time = time.time()

    with LOG_PATH.open("a", encoding="utf-8") as log:
        log.write(
            "\n===== Neuer Analyselauf "
            f"{time.strftime('%Y-%m-%d %H:%M:%S')} =====\n"
        )
        log.flush()

        process = subprocess.Popen(
            command,
            cwd="/workspace",
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    st.session_state["analysis_process"] = process
    st.session_state["analysis_start_time"] = start_time

    st.success(
        f"Analyse gestartet. Prozess-ID: {process.pid}"
    )


# ---------------------------------------------------------------------
# Seite
# ---------------------------------------------------------------------

st.title("GraspIT Dataset Analysis")

st.write(f"**Dataset:** `{DATASET_ROOT}`")
st.write(f"**Ausgabe:** `{OUTPUT_DIR}`")

if not DATASET_ROOT.is_dir():
    st.error(
        "Dataset-Mount wurde nicht gefunden."
    )
    st.stop()

st.info(
    "Die Analyse darf parallel zur Konvertierung laufen. "
    "Währenddessen ist das Ergebnis ein Zwischenstand und kein "
    "konsistenter Snapshot des gesamten Datensatzes."
)

st.warning(
    "Die Slip-Tabelle zeigt gespeicherte Werte und "
    "Grenzwertüberschreitungen. Sie sind noch keine validierten "
    "Pass-/Fail-Kategorien der vier Stufen. Die Filter-Funnel-Zahlen "
    "sind weiterhin nicht im Release-HDF5 gespeichert."
)

if st.button(
    "Analyse starten",
    type="primary",
):
    start_analysis()


@st.fragment(run_every="2s")
def show_progress():
    process = st.session_state.get("analysis_process")
    start_time = st.session_state.get("analysis_start_time")
    progress = read_json_file(PROGRESS_PATH)

    # Ein Fortschritt, der älter als der in dieser Sitzung gestartete
    # Prozess ist, gehört möglicherweise zu einem vorherigen Lauf.
    if (
        progress
        and start_time is not None
        and progress.get("updated_at_unix", 0) < start_time
    ):
        progress = None

    if not progress:
        if process is not None and process.poll() is not None:
            st.error(
                "Analyse beendet, bevor Fortschritt geschrieben wurde. "
                f"Exit-Code: {process.returncode}"
            )
            st.code(
                log_tail(),
                language="text",
            )

        elif process is not None:
            st.info(
                "Worker startet oder sucht nach HDF5-Dateien …"
            )

        else:
            st.info(
                "Noch kein Analysefortschritt vorhanden."
            )

        return

    status = progress.get("status", "unknown")
    st.subheader(f"Status: {status}")

    total = int(progress.get("total_files", 0))
    processed = int(progress.get("processed_files", 0))

    if total > 0:
        st.progress(
            min(1.0, processed / total),
            text=f"{processed} / {total} HDF5-Dateien",
        )

    columns = st.columns(3)

    columns[0].metric(
        "Erfolgreiche Szenen",
        int(progress.get("successful_scenes", 0)),
    )
    columns[1].metric(
        "Fehlerhafte Szenen",
        int(progress.get("failed_scenes", 0)),
    )
    columns[2].metric(
        "Verarbeitete Dateien",
        processed,
    )

    current_file = progress.get("current_file")

    if current_file:
        st.caption(f"Aktuell: `{current_file}`")

    if progress.get("error"):
        st.error(progress["error"])

    statistics = progress.get("statistics")

    if statistics:
        try:
            st.subheader("Übersicht")
            st.dataframe(
                overview_rows(statistics),
                hide_index=True,
                use_container_width=True,
            )

            st.subheader("Geometrie")
            st.dataframe(
                geometry_rows(statistics),
                hide_index=True,
                use_container_width=True,
            )

            st.subheader("Griffe")
            st.dataframe(
                grasp_rows(statistics),
                hide_index=True,
                use_container_width=True,
            )

            st.subheader("Slip-Werte pro Stufe")
            st.dataframe(
                slip_rows(statistics),
                hide_index=True,
                use_container_width=True,
            )

            st.caption(
                "Statistikformat: Mittelwert ± "
                "Populationsstandardabweichung "
                "[Minimum, Maximum]. Slip-Grenzwerte zählen Griffe "
                "mit mindestens einer überschreitenden Achse."
            )

        except KeyError as exc:
            st.warning(
                "Der gespeicherte Fortschritt verwendet ein anderes "
                f"Analyseformat: {exc}. Bitte eine neue Analyse starten."
            )

    latest_error = progress.get("latest_error")

    if latest_error:
        with st.expander("Letzter Dateifehler"):
            st.json(latest_error)

    if process is not None and process.poll() is not None:
        st.caption(
            f"Worker beendet mit Exit-Code {process.returncode}."
        )

    updated = progress.get("updated_at_unix")

    if updated:
        st.caption(
            "Letzte Aktualisierung: "
            + time.strftime(
                "%Y-%m-%d %H:%M:%S",
                time.localtime(updated),
            )
        )


show_progress()

st.divider()
st.subheader("Ergebnisdateien")

report = read_json_file(REPORT_PATH)

if report:
    st.write(
        "Letzter abgeschlossener Bericht: "
        f"{report.get('successful_scenes', 0)} erfolgreiche, "
        f"{report.get('failed_scenes', 0)} fehlerhafte Szenen."
    )

    st.download_button(
        "JSON herunterladen",
        data=REPORT_PATH.read_bytes(),
        file_name="analysis.json",
        mime="application/json",
    )

if LATEX_PATH.is_file():
    st.download_button(
        "LaTeX herunterladen",
        data=LATEX_PATH.read_bytes(),
        file_name="analysis.tex",
        mime="text/plain",
    )

with st.expander("Letzte Log-Ausgabe"):
    st.code(
        log_tail(),
        language="text",
    )