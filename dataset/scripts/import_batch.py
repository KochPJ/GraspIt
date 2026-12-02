#!/usr/bin/env python3
"""
Importiert genau einen OptiSim-Batch.

Quelle:
    scenes_5/scene_0/frame_0/...

Ziel:
    synt_scenes/scene_00000/frames/frame_0/...

Es werden keine Quelldateien verändert.

Ausgeschlossen:
    depth.png
    frame_grasps.npz

Szenenidentität:
    - stabile Zuordnung über kind/source_id/source_scene
    - neue Quellen mit identischem scene.yaml-Hash werden als Alias
      derselben Szene behandelt
    - Konflikte zwischen real und synt werden nicht automatisch aufgelöst

Versionshash:
    - SHA-256 des Inhalts von scene.yaml
    - relative Dateinamen, Dateigrößen und Änderungszeiten der
      zu kopierenden Dateien

Hinweis:
    Der Statistik-Hash erkennt keine Inhaltsänderung, wenn Dateigröße
    und Änderungszeit unverändert bleiben.
"""

from __future__ import annotations

import argparse
import fcntl
import hashlib
import json
import os
import re
import shutil
import sqlite3
import sys
import tempfile
import time
from pathlib import Path


SCENE_RE = re.compile(r"scene_(\d+)$")
FRAME_RE = re.compile(r"frame_(\d+)$")

EXCLUDED_NAMES = {
    "depth.png",
    "frame_grasps.npz",
}


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def scene_output_path(root: Path, kind: str, scene_id: int) -> Path:
    formatted = f"{scene_id:05d}"

    if kind == "synt":
        return root / "synt_scenes" / f"scene_{formatted}"

    if kind == "real":
        return root / "real_scenes" / f"rscene_{formatted}"

    raise ValueError(f"Unbekannter Datensatztyp: {kind}")


def connect_db(path: Path) -> sqlite3.Connection:
    db = sqlite3.connect(path)

    db.execute("PRAGMA foreign_keys = ON")
    db.execute("PRAGMA journal_mode = WAL")
    db.execute("PRAGMA synchronous = FULL")

    db.executescript(
        """
        CREATE TABLE IF NOT EXISTS scenes (
            kind TEXT NOT NULL CHECK(kind IN ('synt', 'real')),
            scene_id INTEGER NOT NULL,
            yaml_sha256 TEXT NOT NULL UNIQUE,
            version_sha256 TEXT,
            updated_at REAL,
            PRIMARY KEY (kind, scene_id)
        );

        CREATE TABLE IF NOT EXISTS sources (
            kind TEXT NOT NULL,
            source_id TEXT NOT NULL,
            source_scene TEXT NOT NULL,
            scene_id INTEGER NOT NULL,
            PRIMARY KEY (kind, source_id, source_scene),
            FOREIGN KEY (kind, scene_id)
                REFERENCES scenes(kind, scene_id)
        );

        CREATE TABLE IF NOT EXISTS versions (
            kind TEXT NOT NULL,
            scene_id INTEGER NOT NULL,
            version_sha256 TEXT NOT NULL,
            yaml_sha256 TEXT NOT NULL,
            source_id TEXT NOT NULL,
            source_scene TEXT NOT NULL,
            imported_at REAL NOT NULL,
            FOREIGN KEY (kind, scene_id)
                REFERENCES scenes(kind, scene_id)
        );

        CREATE INDEX IF NOT EXISTS versions_scene_idx
            ON versions(kind, scene_id, imported_at);
        """
    )

    db.commit()
    return db


def collect_files(scene: Path) -> list[tuple[str, int, int]]:
    entries = []

    for root, directories, files in os.walk(scene, followlinks=False):
        root_path = Path(root)

        for name in directories:
            path = root_path / name

            if path.is_symlink():
                raise RuntimeError(
                    f"Symbolischer Ordner-Link nicht erlaubt: {path}"
                )

        for name in files:
            path = root_path / name

            if path.is_symlink():
                raise RuntimeError(
                    f"Symbolischer Datei-Link nicht erlaubt: {path}"
                )

            if name in EXCLUDED_NAMES:
                continue

            if not path.is_file():
                raise RuntimeError(
                    f"Keine reguläre Datei: {path}"
                )

            stat = path.stat()
            relative = path.relative_to(scene).as_posix()

            entries.append(
                (
                    relative,
                    stat.st_size,
                    stat.st_mtime_ns,
                )
            )

    entries.sort(key=lambda item: item[0])
    return entries


def get_snapshot(
    scene: Path,
) -> tuple[list[tuple[str, int, int]], str, str]:
    yaml_path = scene / "scene.yaml"

    if not yaml_path.is_file():
        raise RuntimeError(f"scene.yaml fehlt: {scene}")

    if not (scene / "dataset.json").is_file():
        raise RuntimeError(f"dataset.json fehlt: {scene}")

    if (scene / "frames").exists():
        raise RuntimeError(
            f"Unerwarteter frames/-Ordner in Quelle: {scene}. "
            "Erwartet werden frame_<index>-Ordner."
        )

    frames = [
        path
        for path in scene.iterdir()
        if path.is_dir() and FRAME_RE.fullmatch(path.name)
    ]

    if not frames:
        raise RuntimeError(f"Keine Frames gefunden: {scene}")

    files = collect_files(scene)
    yaml_hash = sha256_bytes(yaml_path.read_bytes())

    payload = {
        "format": "optisim-scene-stats-v2",
        "excluded_names": sorted(EXCLUDED_NAMES),
        "scene_yaml_sha256": yaml_hash,
        "files": files,
    }

    encoded = json.dumps(
        payload,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")

    return files, yaml_hash, sha256_bytes(encoded)


def destination_relpath(source_relative: str) -> Path:
    relative = Path(source_relative)

    if relative.parts and FRAME_RE.fullmatch(relative.parts[0]):
        return Path("frames") / relative

    return relative


def copy_scene(
    source: Path,
    stage: Path,
    files: list[tuple[str, int, int]],
) -> None:
    total = len(files)

    for index, (relative, _, _) in enumerate(files, start=1):
        source_file = source / relative
        destination_file = stage / destination_relpath(relative)

        destination_file.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source_file, destination_file)

        if index % 500 == 0 or index == total:
            print(
                f"[COPY] {index}/{total} Dateien",
                flush=True,
            )


def write_json_atomic(path: Path, value: dict) -> None:
    temporary = path.with_name(path.name + ".tmp")

    with temporary.open("w", encoding="utf-8") as handle:
        json.dump(value, handle, indent=2)
        handle.flush()
        os.fsync(handle.fileno())

    os.replace(temporary, path)


def remove_path(path: Path) -> None:
    if path.is_dir() and not path.is_symlink():
        shutil.rmtree(path)
    elif path.exists() or path.is_symlink():
        path.unlink()


def recover_transactions(root: Path, db: sqlite3.Connection) -> None:
    """
    Räumt bestätigte Importe auf oder stellt den letzten vorherigen
    Szenenstand nach einem unterbrochenen Import wieder her.
    """
    journal_dir = root / ".import_journal"
    journal_dir.mkdir(parents=True, exist_ok=True)

    for journal in sorted(journal_dir.glob("*.json")):
        with journal.open("r", encoding="utf-8") as handle:
            record = json.load(handle)

        kind = record["kind"]
        scene_id = int(record["scene_id"])
        new_version = record["version_sha256"]

        destination = Path(record["destination"])
        stage = Path(record["stage"])
        backup = Path(record["backup"])
        had_existing = bool(record["had_existing"])

        row = db.execute(
            """
            SELECT version_sha256
            FROM scenes
            WHERE kind = ? AND scene_id = ?
            """,
            (kind, scene_id),
        ).fetchone()

        committed = row is not None and row[0] == new_version

        if committed:
            if not destination.exists():
                raise RuntimeError(
                    "LUT bestätigt den Import, aber das Ziel fehlt: "
                    f"{destination}. Journal bleibt bestehen: {journal}"
                )

            remove_path(backup)
            remove_path(stage)
            journal.unlink()

            print(
                f"[RECOVER] Bestätigten Import aufgeräumt: {destination}"
            )
            continue

        if backup.exists():
            remove_path(destination)
            os.replace(backup, destination)

        elif not had_existing and not stage.exists():
            # Neues Ziel wurde aktiviert, aber nicht in der LUT bestätigt.
            remove_path(destination)

        remove_path(stage)
        journal.unlink()

        print(
            f"[RECOVER] Unvollständigen Import zurückgesetzt: {destination}"
        )


def reserve_scene(
    db: sqlite3.Connection,
    root: Path,
    kind: str,
    source_id: str,
    source_scene: str,
    yaml_hash: str,
) -> tuple[int, str | None]:
    row = db.execute(
        """
        SELECT scene_id
        FROM sources
        WHERE kind = ? AND source_id = ? AND source_scene = ?
        """,
        (kind, source_id, source_scene),
    ).fetchone()

    if row is not None:
        scene_id = int(row[0])

        conflict = db.execute(
            """
            SELECT kind, scene_id
            FROM scenes
            WHERE yaml_sha256 = ?
              AND NOT (kind = ? AND scene_id = ?)
            """,
            (yaml_hash, kind, scene_id),
        ).fetchone()

        if conflict is not None:
            raise RuntimeError(
                f"YAML-Hash gehört bereits zu {conflict}; "
                f"{kind}/{scene_id:05d} wird nicht umgehängt."
            )

        current = db.execute(
            """
            SELECT version_sha256
            FROM scenes
            WHERE kind = ? AND scene_id = ?
            """,
            (kind, scene_id),
        ).fetchone()

        return scene_id, current[0]

    existing = db.execute(
        """
        SELECT kind, scene_id, version_sha256
        FROM scenes
        WHERE yaml_sha256 = ?
        """,
        (yaml_hash,),
    ).fetchone()

    if existing is not None:
        existing_kind, scene_id, version = existing

        if existing_kind != kind:
            raise RuntimeError(
                "Identischer scene.yaml-Hash bei real und synt: "
                f"{existing_kind}/{int(scene_id):05d}. "
                "Keine automatische Zusammenführung."
            )

        with db:
            db.execute(
                """
                INSERT INTO sources(
                    kind, source_id, source_scene, scene_id
                )
                VALUES (?, ?, ?, ?)
                """,
                (kind, source_id, source_scene, scene_id),
            )

        print(
            f"[ALIAS] {source_id}/{source_scene} -> "
            f"{kind}/{int(scene_id):05d}"
        )

        return int(scene_id), version

    row = db.execute(
        """
        SELECT COALESCE(MAX(scene_id), -1)
        FROM scenes
        WHERE kind = ?
        """,
        (kind,),
    ).fetchone()

    scene_id = int(row[0]) + 1
    destination = scene_output_path(root, kind, scene_id)

    if destination.exists():
        raise RuntimeError(
            "Ziel existiert ohne passende LUT-Zuordnung: "
            f"{destination}"
        )

    with db:
        db.execute(
            """
            INSERT INTO scenes(
                kind, scene_id, yaml_sha256, version_sha256
            )
            VALUES (?, ?, ?, NULL)
            """,
            (kind, scene_id, yaml_hash),
        )

        db.execute(
            """
            INSERT INTO sources(
                kind, source_id, source_scene, scene_id
            )
            VALUES (?, ?, ?, ?)
            """,
            (kind, source_id, source_scene, scene_id),
        )

    return scene_id, None


def import_scene(
    source: Path,
    root: Path,
    kind: str,
    source_id: str,
    db: sqlite3.Connection,
) -> str:
    files, yaml_hash, version_hash = get_snapshot(source)

    scene_id, current_version = reserve_scene(
        db=db,
        root=root,
        kind=kind,
        source_id=source_id,
        source_scene=source.name,
        yaml_hash=yaml_hash,
    )

    destination = scene_output_path(root, kind, scene_id)

    if current_version == version_hash and destination.is_dir():
        print(
            f"[SKIP] {source.name} -> {destination.name}: unverändert"
        )
        return "skipped"

    staging_root = root / ".import_staging"
    backup_root = root / ".import_backups"
    journal_root = root / ".import_journal"

    for directory in (
        staging_root,
        backup_root,
        journal_root,
        destination.parent,
    ):
        directory.mkdir(parents=True, exist_ok=True)

    stage = Path(
        tempfile.mkdtemp(
            prefix=f"{kind}_{scene_id:05d}_",
            dir=staging_root,
        )
    )

    token = stage.name
    backup = backup_root / token
    journal = journal_root / f"{token}.json"

    try:
        print(
            f"[START] {source} -> {destination}",
            flush=True,
        )

        copy_scene(source, stage, files)

        files_after, yaml_after, version_after = get_snapshot(source)

        if (
            files_after != files
            or yaml_after != yaml_hash
            or version_after != version_hash
        ):
            raise RuntimeError(
                "Quelle wurde während des Kopierens verändert: "
                f"{source}"
            )

        record = {
            "kind": kind,
            "scene_id": scene_id,
            "version_sha256": version_hash,
            "destination": str(destination),
            "stage": str(stage),
            "backup": str(backup),
            "had_existing": destination.exists(),
        }

        write_json_atomic(journal, record)

        if destination.exists():
            os.replace(destination, backup)

        os.replace(stage, destination)

        now = time.time()

        with db:
            db.execute(
                """
                UPDATE scenes
                SET yaml_sha256 = ?,
                    version_sha256 = ?,
                    updated_at = ?
                WHERE kind = ? AND scene_id = ?
                """,
                (
                    yaml_hash,
                    version_hash,
                    now,
                    kind,
                    scene_id,
                ),
            )

            db.execute(
                """
                INSERT INTO versions(
                    kind,
                    scene_id,
                    version_sha256,
                    yaml_sha256,
                    source_id,
                    source_scene,
                    imported_at
                )
                VALUES (?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    kind,
                    scene_id,
                    version_hash,
                    yaml_hash,
                    source_id,
                    source.name,
                    now,
                ),
            )

        remove_path(backup)
        journal.unlink()

        print(
            f"[OK] {destination} | "
            f"Dateien={len(files)} | "
            f"Version={version_hash[:16]}",
            flush=True,
        )

        return "imported"

    except BaseException:
        if journal.exists():
            recover_transactions(root, db)
        else:
            remove_path(stage)

        raise


def scene_sort_key(path: Path) -> int:
    match = SCENE_RE.fullmatch(path.name)

    if match is None:
        raise ValueError(path)

    return int(match.group(1))


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Importiert einen OptiSim-Batch."
    )

    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--kind",
        required=True,
        choices=("synt", "real"),
    )
    parser.add_argument(
        "--source-id",
        default=None,
        help="Stabile Batch-ID, z. B. scenes_5.",
    )
    parser.add_argument(
        "--scene",
        action="append",
        default=None,
        help=(
            "Optionaler Quell-Szenenname, z. B. scene_0. "
            "Mehrfach verwendbar."
        ),
    )

    args = parser.parse_args()

    source = args.source.resolve()
    root = args.output.resolve()

    if not source.is_dir():
        parser.error(f"Quelle existiert nicht: {source}")

    if (
        source == root
        or source.is_relative_to(root)
        or root.is_relative_to(source)
    ):
        parser.error("Quelle und Ziel dürfen nicht ineinander liegen.")

    source_id = args.source_id or source.name

    if not source_id.strip():
        parser.error("--source-id darf nicht leer sein.")

    available = {
        path.name: path
        for path in source.iterdir()
        if path.is_dir() and SCENE_RE.fullmatch(path.name)
    }

    if args.scene:
        missing = sorted(set(args.scene) - set(available))

        if missing:
            parser.error(f"Quellszenen nicht gefunden: {missing}")

        scenes = [available[name] for name in set(args.scene)]
    else:
        scenes = list(available.values())

    scenes.sort(key=scene_sort_key)

    if not scenes:
        parser.error(f"Keine scene_<index>-Ordner in {source}")

    root.mkdir(parents=True, exist_ok=True)
    counts = {"imported": 0, "skipped": 0, "failed": 0}

    with (root / ".import.lock").open("a+") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        db = connect_db(root / "import_index.sqlite3")

        try:
            recover_transactions(root, db)

            for scene in scenes:
                try:
                    result = import_scene(
                        source=scene,
                        root=root,
                        kind=args.kind,
                        source_id=source_id,
                        db=db,
                    )
                    counts[result] += 1

                except Exception as exc:
                    counts["failed"] += 1
                    print(
                        f"[ERROR] {scene}: {exc}",
                        file=sys.stderr,
                        flush=True,
                    )

        finally:
            db.close()
            fcntl.flock(lock.fileno(), fcntl.LOCK_UN)

    print(
        "[DONE] "
        f"importiert={counts['imported']}, "
        f"unverändert={counts['skipped']}, "
        f"fehlerhaft={counts['failed']}"
    )

    return 1 if counts["failed"] else 0


if __name__ == "__main__":
    raise SystemExit(main())