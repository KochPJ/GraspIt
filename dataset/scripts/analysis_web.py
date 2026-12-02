#!/usr/bin/env python3

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path

import streamlit as st


DATASET_ROOT = Path(
    os.environ.get("GRASPIT_DATASET_ROOT", "/data/dataset")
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


st.set_page_config(
    page_title="GraspIT Dataset Analysis",
    layout="wide",
)


def read_json_file(path: Path):
    if not path.is_file():
        return None

    try:
        with path.open("r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, json.JSONDecodeError):
        return None


def format_stat(value: dict | None, digits=2):
    if not value or not value.get("count"):
        return "–"

    return (
        f'{value["mean"]:.{digits}f} ± '
        f'{value["std"]:.{digits}f} '
        f'[{value["min"]:.{digits}f}, '
        f'{value["max"]:.{digits}f}]'
    )


def build_overview(statistics):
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
                    counts["frames_with_rgb_and_depth_datasets"]
                ),
                "Frames/Szene": format_stat(
                    group["frames_per_scene"], 1
                ),
                "Objektinstanzen": counts["object_instances"],
                "Unique Asset-IDs": counts["unique_asset_ids"],
                "Objekte/Szene": format_stat(
                    group["objects_per_scene"]
                ),
                "Sichtbare Objekte/Frame": format_stat(
                    group["visible_objects_per_frame"]
                ),
                "Good": counts["good_grasps"],
                "Bad": counts["bad_grasps"],
                "Score ungültig": (
                    counts["nonfinite_grasp_scores"]
                ),
            }
        )

    return rows


def build_geometry_table(statistics):
    rows = []

    for kind in ("synt", "real", "combined"):
        group = statistics.get(kind)

        if not group:
            continue

        sizes = group["object_size_local_scaled_m"]

        rows.append(
            {
                "Bereich": kind,
                "Größe X [m]": format_stat(sizes["x"], 3),
                "Größe Y [m]": format_stat(sizes["y"], 3),
                "Größe Z [m]": format_stat(sizes["z"], 3),
                "Kamera–Objektursprung [m]": format_stat(
                    group["camera_to_visible_object_origin_m"],
                    3,
                ),
            }
        )

    return rows


def build_grasp_table(statistics):
    rows = []

    for kind in ("synt", "real", "combined"):
        group = statistics.get(kind)

        if not group:
            continue

        counts = group["counts"]

        rows.append(
            {
                "Bereich": kind,
                "Good": counts["good_grasps"],
                "Bad": counts["bad_grasps"],
                "Ungültige Kategorie": (
                    counts["invalid_category_grasps"]
                ),
                "Griffe/Szene": format_stat(
                    group["grasps_per_scene"], 1
                ),
                "Good/Objekt": format_stat(
                    group["good_grasps_per_object"], 1
                ),
                "Bad/Objekt": format_stat(
                    group["bad_grasps_per_object"], 1
                ),
                "Score gesamt": format_stat(
                    group["grasp_score"]["all_finite"], 3
                ),
                "Score Good": format_stat(
                    group["grasp_score"]["good_finite"], 3
                ),
                "Score Bad": format_stat(
                    group["grasp_score"]["bad_finite"], 3
                ),
                "Sichtbare Good-Referenzen": (
                    counts["visible_good_grasp_frame_references"]
                ),
                "Sichtbare Bad-Referenzen": (
                    counts["visible_bad_grasp_frame_references"]
                ),
            }
        )

    return rows


def start_analysis():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    # Nur den Prozess dieser Streamlit-Sitzung prüfen.
    previous = st.session_state.get("analysis_process")

    if previous is not None and previous.poll() is None:
        st.warning("In dieser Sitzung läuft bereits eine Analyse.")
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

    # Der Dateilock im Worker verhindert parallele Dataset-Operationen.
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
    st.session_state["analysis_started_here"] = True
    st.success(f"Analyse gestartet. Prozess-ID: {process.pid}")


st.title("GraspIT Dataset Analysis")

st.write(f"**Dataset:** `{DATASET_ROOT}`")
st.write(f"**Ausgabe:** `{OUTPUT_DIR}`")

if not DATASET_ROOT.is_dir():
    st.error("Dataset-Mount wurde nicht gefunden.")
    st.stop()

st.warning(
    "Die vier ursprünglichen Slip-Test-Stufen und die Filter-Funnel-"
    "Zahlen sind im aktuellen HDF5-Schema nicht separat gespeichert. "
    "Sie werden deshalb nicht aus finalen Scores geschätzt."
)

if st.button("Analyse starten", type="primary"):
    start_analysis()


@st.fragment(run_every="2s")
def show_progress():
    progress = read_json_file(PROGRESS_PATH)

    if not progress:
        st.info(
            "Noch kein Analysefortschritt vorhanden. "
            "Starte einen Lauf über den Button."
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

    current = progress.get("current_file")

    if current:
        st.caption(f"Aktuell: `{current}`")

    if progress.get("error"):
        st.error(progress["error"])

    statistics = progress.get("statistics")

    if statistics:
        st.subheader("Übersicht")
        st.dataframe(
            build_overview(statistics),
            hide_index=True,
            use_container_width=True,
        )

        st.subheader("Geometrie")
        st.dataframe(
            build_geometry_table(statistics),
            hide_index=True,
            use_container_width=True,
        )

        st.subheader("Griffe")
        st.dataframe(
            build_grasp_table(statistics),
            hide_index=True,
            use_container_width=True,
        )

        st.caption(
            "Statistikformat: Mittelwert ± Populationsstandardabweichung "
            "[Minimum, Maximum]. Abstände werden für sichtbare "
            "Objekt-Frame-Paare berechnet."
        )

    latest_error = progress.get("latest_error")

    if latest_error:
        with st.expander("Letzter Dateifehler"):
            st.json(latest_error)

    process = st.session_state.get("analysis_process")

    if process is not None and process.poll() is not None:
        st.caption(f"Worker beendet mit Exit-Code {process.returncode}.")

    # Eine alte progress.json kann nach einem Containerabbruch
    # weiterhin "running" anzeigen. Deshalb den Zeitstempel anzeigen.
    updated = progress.get("updated_at_unix")

    if updated:
        st.caption(
            "Letzte Fortschrittsaktualisierung: "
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
        f"Letzter vollständiger Bericht: "
        f"{report.get('successful_scenes', 0)} erfolgreiche und "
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

if LOG_PATH.is_file():
    with st.expander("Letzte Log-Ausgabe"):
        try:
            lines = LOG_PATH.read_text(
                encoding="utf-8",
                errors="replace",
            ).splitlines()

            st.code(
                "\n".join(lines[-100:]),
                language="text",
            )
        except OSError as exc:
            st.warning(f"Log konnte nicht gelesen werden: {exc}")