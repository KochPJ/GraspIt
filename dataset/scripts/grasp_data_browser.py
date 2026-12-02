#!/usr/bin/env python3
"""
Browser für die originalen Grasp-Daten importierter Szenen.

Zeigt:
    - dataset.json
    - grasps.hdf5

Der Browser liest nur und schreibt keine Dateien.
"""

from __future__ import annotations

import json
import os
import re
from pathlib import Path

import h5py
import numpy as np
import streamlit as st


DATASET_ROOT = Path(
    os.environ.get("GRASPIT_DATASET_ROOT", "/data/dataset")
)

SCENE_PATTERNS = {
    "synt": re.compile(r"scene_(\d+)$"),
    "real": re.compile(r"rscene_(\d+)$"),
}


st.set_page_config(
    page_title="GraspIT – Rohdaten-Browser",
    layout="wide",
)


def natural_key(value):
    """
    Sortiert numerische Schlüssel numerisch.
    Andere Schlüssel werden lexikografisch sortiert.
    """
    text = str(value)

    if text.isdigit():
        return 0, int(text)

    parts = re.split(r"(\d+)", text.lower())

    return 1, tuple(
        (0, int(part)) if part.isdigit() else (1, part)
        for part in parts
    )


def find_scenes(root: Path, kind: str) -> list[Path]:
    folder = (
        root / "synt_scenes"
        if kind == "synt"
        else root / "real_scenes"
    )

    if not folder.is_dir():
        return []

    pattern = SCENE_PATTERNS[kind]

    scenes = [
        path
        for path in folder.iterdir()
        if path.is_dir()
        and pattern.fullmatch(path.name)
        and (path / "scene.yaml").is_file()
        and (path / "dataset.json").is_file()
    ]

    return sorted(
        scenes,
        key=lambda path: int(
            pattern.fullmatch(path.name).group(1)
        ),
    )


@st.cache_data(show_spinner=False, max_entries=4)
def load_json_cached(path_text: str, mtime_ns: int, size: int):
    """
    Der Dateistatus ist Teil des Cache-Keys.
    """
    del mtime_ns, size

    with open(path_text, "r", encoding="utf-8") as handle:
        return json.load(handle)


def json_safe(value):
    """
    Wandelt NumPy-Werte und HDF5-Attribute in JSON-fähige Werte um.
    """
    if isinstance(value, np.ndarray):
        return json_safe(value.tolist())

    if isinstance(value, np.generic):
        return json_safe(value.item())

    if isinstance(value, bytes):
        return value.decode("utf-8", errors="replace")

    if isinstance(value, dict):
        return {
            str(key): json_safe(item)
            for key, item in value.items()
        }

    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]

    if isinstance(value, Path):
        return str(value)

    if isinstance(value, float) and not np.isfinite(value):
        return str(value)

    return value


def describe(value):
    if isinstance(value, dict):
        return f"Dictionary: {len(value)} Einträge"

    if isinstance(value, list):
        try:
            shape = np.asarray(value).shape
            return f"Liste: {len(value)} Einträge, Form {shape}"
        except (ValueError, TypeError):
            return f"Liste: {len(value)} Einträge"

    return f"{type(value).__name__}: {str(value)[:120]}"


def show_json_value(value, key_prefix: str):
    """
    Zeigt einen ausgewählten JSON-Wert.

    Dictionaries werden über eine Auswahl navigiert, damit große Dateien
    nicht vollständig an den Browser gesendet werden.
    """
    st.caption(describe(value))

    if isinstance(value, dict):
        if not value:
            st.info("Leeres Dictionary.")
            return

        keys = sorted(value.keys(), key=natural_key)

        selected = st.selectbox(
            "Untergeordneten Key auswählen",
            keys,
            key=f"{key_prefix}_child",
        )

        child = value[selected]

        st.write(
            f"**Key:** `{selected}` – {describe(child)}"
        )

        if isinstance(child, dict):
            if not child:
                st.info("Leeres Dictionary.")
                return

            child_keys = sorted(child.keys(), key=natural_key)

            selected_grandchild = st.selectbox(
                "Eintrag auswählen",
                child_keys,
                key=f"{key_prefix}_grandchild",
            )

            with st.expander(
                f"Inhalt: {selected_grandchild}",
                expanded=True,
            ):
                st.json(
                    json_safe(child[selected_grandchild]),
                    expanded=False,
                )
        else:
            with st.expander("Inhalt", expanded=True):
                st.json(json_safe(child), expanded=False)

    else:
        with st.expander("Inhalt", expanded=True):
            st.json(json_safe(value), expanded=False)


def show_dataset_json(scene_dir: Path, scene_key: str):
    path = scene_dir / "dataset.json"

    st.subheader("dataset.json")
    st.caption(str(path))

    if not path.is_file():
        st.error("dataset.json fehlt.")
        return

    try:
        stat = path.stat()
        data = load_json_cached(
            str(path),
            stat.st_mtime_ns,
            stat.st_size,
        )
    except Exception as exc:
        st.error(f"JSON konnte nicht geladen werden: {exc}")
        return

    if not isinstance(data, dict):
        st.error("Die JSON-Wurzel ist kein Dictionary.")
        return

    root_keys = sorted(data.keys(), key=natural_key)

    if not root_keys:
        st.info("dataset.json ist leer.")
        return

    with st.expander("Übersicht aller Bereiche", expanded=True):
        for root_key in root_keys:
            st.write(f"`{root_key}` — {describe(data[root_key])}")

    grasp_data = data.get("grasp")

    if isinstance(grasp_data, dict):
        with st.expander(
            "Griff-Anzahl pro JSON-Objekt-Key",
            expanded=True,
        ):
            rows = []

            for object_key in sorted(grasp_data, key=natural_key):
                value = grasp_data[object_key]

                rows.append(
                    {
                        "Objekt-Key": str(object_key),
                        "Anzahl": (
                            len(value)
                            if isinstance(value, dict)
                            else None
                        ),
                        "Typ": type(value).__name__,
                    }
                )

            st.dataframe(
                rows,
                hide_index=True,
                use_container_width=True,
            )

    preferred_index = (
        root_keys.index("grasp")
        if "grasp" in root_keys
        else 0
    )

    root_key = st.selectbox(
        "JSON-Bereich",
        root_keys,
        index=preferred_index,
        key=f"{scene_key}_json_root",
    )

    st.markdown(f"### `{root_key}`")

    show_json_value(
        data[root_key],
        key_prefix=f"{scene_key}_json_{root_key}",
    )


def collect_hdf5_datasets(h5: h5py.File):
    """
    Liest nur Metadaten, nicht die Inhalte der Datasets.
    """
    datasets = []

    def visitor(name, obj):
        if isinstance(obj, h5py.Dataset):
            datasets.append(
                {
                    "path": name,
                    "shape": tuple(obj.shape),
                    "dtype": str(obj.dtype),
                }
            )

    h5.visititems(visitor)
    return sorted(datasets, key=lambda item: natural_key(item["path"]))


def attrs_as_dict(obj):
    return {
        str(key): json_safe(value)
        for key, value in obj.attrs.items()
    }


def show_hdf5(scene_dir: Path, scene_key: str):
    path = scene_dir / "grasps.hdf5"

    st.subheader("grasps.hdf5")
    st.caption(str(path))

    if not path.is_file():
        st.warning("grasps.hdf5 fehlt in dieser Szene.")
        return

    try:
        with h5py.File(path, "r") as h5:
            entries = collect_hdf5_datasets(h5)

            with st.expander(
                "HDF5-Datasets und Formen",
                expanded=True,
            ):
                if entries:
                    st.dataframe(
                        [
                            {
                                "Pfad": item["path"],
                                "Form": str(item["shape"]),
                                "Datentyp": item["dtype"],
                                "Anzahl": (
                                    item["shape"][0]
                                    if item["shape"]
                                    else 1
                                ),
                            }
                            for item in entries
                        ],
                        hide_index=True,
                        use_container_width=True,
                    )
                else:
                    st.info("Keine HDF5-Datasets gefunden.")

            if not entries:
                return

            paths = [item["path"] for item in entries]

            selected_path = st.selectbox(
                "HDF5-Dataset auswählen",
                paths,
                key=f"{scene_key}_h5_path",
            )

            dataset = h5[selected_path]

            st.write(
                f"**Form:** `{dataset.shape}`  \n"
                f"**Datentyp:** `{dataset.dtype}`"
            )

            with st.expander("HDF5-Attribute"):
                st.json(
                    {
                        "Datei": attrs_as_dict(h5),
                        "Dataset": attrs_as_dict(dataset),
                    },
                    expanded=False,
                )

            if dataset.ndim == 0:
                with st.expander("Skalarwert", expanded=True):
                    st.json(json_safe(dataset[()]), expanded=False)
                return

            count = int(dataset.shape[0])

            if count == 0:
                st.info("Dieses Dataset enthält keine Einträge.")
                return

            selected_index = st.number_input(
                "Eintrag / Kandidatenindex",
                min_value=0,
                max_value=count - 1,
                value=0,
                step=1,
                key=f"{scene_key}_h5_index_{selected_path}",
            )

            # Nur einen Eintrag lesen, nicht das gesamte Dataset.
            value = dataset[int(selected_index)]

            # Bei sehr großen einzelnen Einträgen keine automatische Ausgabe.
            if isinstance(value, np.ndarray) and value.size > 10000:
                st.warning(
                    f"Der ausgewählte Eintrag enthält {value.size} Werte "
                    "und wird nicht automatisch vollständig angezeigt."
                )
                st.write(
                    f"Form des ausgewählten Eintrags: `{value.shape}`"
                )
                return

            with st.expander(
                f"Inhalt: {selected_path}[{selected_index}]",
                expanded=True,
            ):
                st.json(json_safe(value), expanded=False)

                # Für das gezeigte Format (2, 4, 4):
                # beide Varianten getrennt anzeigen.
                if (
                    isinstance(value, np.ndarray)
                    and value.shape == (2, 4, 4)
                ):
                    st.markdown("**Matrix 0**")
                    st.dataframe(
                        value[0],
                        use_container_width=True,
                    )

                    st.markdown("**Matrix 1**")
                    st.dataframe(
                        value[1],
                        use_container_width=True,
                    )

                    st.caption(
                        "Die Bedeutung der beiden Varianten wird hier "
                        "nicht verändert oder automatisch interpretiert."
                    )

    except Exception as exc:
        st.error(f"HDF5 konnte nicht gelesen werden: {exc}")


# ---------------------------------------------------------------------
# Benutzeroberfläche
# ---------------------------------------------------------------------

st.title("GraspIT – dataset.json vs. grasps.hdf5")

st.info(
    "Nur-Lese-Browser für importierte Dev-Szenen. "
    "Es werden keine Griffe konvertiert und keine Dateien geändert."
)

if not DATASET_ROOT.is_dir():
    st.error(f"Dataset-Mount fehlt: {DATASET_ROOT}")
    st.stop()

with st.sidebar:
    kind = st.selectbox(
        "Datensatztyp",
        ["synt", "real"],
        key="browser_kind",
    )

    refresh = st.button("Szenenliste aktualisieren")

    # Liste stabil halten, während im Hintergrund importiert wird.
    cached_kind = st.session_state.get("browser_scene_kind")

    if (
        refresh
        or cached_kind != kind
        or "browser_scenes" not in st.session_state
    ):
        discovered = find_scenes(DATASET_ROOT, kind)

        st.session_state["browser_scenes"] = [
            str(path) for path in discovered
        ]
        st.session_state["browser_scene_kind"] = kind

        if (
            cached_kind != kind
            or st.session_state.get("browser_scene")
            not in st.session_state["browser_scenes"]
        ):
            st.session_state["browser_scene"] = (
                st.session_state["browser_scenes"][0]
                if st.session_state["browser_scenes"]
                else None
            )

    scenes = st.session_state["browser_scenes"]

    if not scenes:
        st.warning("Keine importierten Szenen gefunden.")
        st.stop()

    selected_scene = st.selectbox(
        "Szene",
        scenes,
        key="browser_scene",
        format_func=lambda value: Path(value).name,
    )

    view = st.radio(
        "Dateiansicht",
        [
            "Beide nebeneinander",
            "Nur dataset.json",
            "Nur grasps.hdf5",
        ],
    )

scene_dir = Path(selected_scene)
scene_key = f"{kind}_{scene_dir.name}"

st.caption(f"Ausgewählte Szene: `{scene_dir}`")

if view == "Beide nebeneinander":
    left, right = st.columns(2)

    with left:
        show_dataset_json(scene_dir, scene_key)

    with right:
        show_hdf5(scene_dir, scene_key)

elif view == "Nur dataset.json":
    show_dataset_json(scene_dir, scene_key)

else:
    show_hdf5(scene_dir, scene_key)