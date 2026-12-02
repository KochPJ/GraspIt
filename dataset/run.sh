#!/bin/sh
set -eu

INPUT_DIR="${INPUT_DIR:-/mnt/kikerp/OptiSim/scenes_3}"
OUTPUT_DIR="${OUTPUT_DIR:-/mnt/kikerp/GraspIT}"
IMAGE="${IMAGE:-graspit-dataset-tools:latest}"
MOUNT_INPUT="${MOUNT_INPUT:-1}"

REPO_DIR="$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)"

if [ "$#" -eq 0 ]; then
    echo "Verwendung: sh run.sh <befehl> [argumente ...]" >&2
    exit 1
fi

if ! command -v docker >/dev/null 2>&1; then
    echo "[ERROR] Docker wurde nicht gefunden." >&2
    exit 1
fi

case "$MOUNT_INPUT" in
    0|1) ;;
    *)
        echo "[ERROR] MOUNT_INPUT muss 0 oder 1 sein." >&2
        exit 1
        ;;
esac

OUTPUT_REAL="$(realpath -m -- "$OUTPUT_DIR")"
REPO_REAL="$(realpath -- "$REPO_DIR")"

if [ "$OUTPUT_REAL" = "/" ]; then
    echo "[ERROR] '/' ist als Ausgabeordner nicht erlaubt." >&2
    exit 1
fi

paths_overlap() {
    first="$1"
    second="$2"

    if [ "$first" = "$second" ]; then
        return 0
    fi

    case "$first/" in
        "$second/"*) return 0 ;;
    esac

    case "$second/" in
        "$first/"*) return 0 ;;
    esac

    return 1
}

# Schützt das Git-Projekt vor dem rekursiven chmod.
if paths_overlap "$REPO_REAL" "$OUTPUT_REAL"; then
    echo "[ERROR] Git-Projekt und Ausgabe dürfen nicht ineinander liegen." >&2
    exit 1
fi

case "$OUTPUT_REAL$REPO_REAL" in
    *,*)
        echo "[ERROR] Kommas in Mount-Pfaden werden nicht unterstützt." >&2
        exit 1
        ;;
esac

if [ "$MOUNT_INPUT" = "1" ]; then
    if [ ! -d "$INPUT_DIR" ]; then
        echo "[ERROR] Eingabeordner existiert nicht: $INPUT_DIR" >&2
        exit 1
    fi

    INPUT_REAL="$(realpath -- "$INPUT_DIR")"

    if [ "$INPUT_REAL" = "/" ]; then
        echo "[ERROR] '/' ist als Eingabeordner nicht erlaubt." >&2
        exit 1
    fi

    if paths_overlap "$INPUT_REAL" "$OUTPUT_REAL"; then
        echo "[ERROR] Eingabe und Ausgabe dürfen nicht ineinander liegen." >&2
        exit 1
    fi

    case "$INPUT_REAL" in
        *,*)
            echo "[ERROR] Kommas in Mount-Pfaden werden nicht unterstützt." >&2
            exit 1
            ;;
    esac
fi

mkdir -p -- "$OUTPUT_REAL"

echo "[INFO] Image:   $IMAGE"
echo "[INFO] Projekt: $REPO_REAL -> /workspace (read-only)"

if [ "$MOUNT_INPUT" = "1" ]; then
    echo "[INFO] Eingabe: $INPUT_REAL -> /data/input (read-only)"
else
    echo "[INFO] Eingabe: kein separater Mount"
fi

echo "[INFO] Ausgabe: $OUTPUT_REAL -> /data/output"
echo "[INFO] Befehl:  $*"

# Docker-Befehl samt ursprünglichen Argumenten zusammenstellen.
set -- "$IMAGE" \
    sh -c '
        set +e

        "$@"
        command_status=$?

        echo "[INFO] Setze chmod -R 777 auf /data/output ..."
        chmod -R 777 /data/output
        chmod_status=$?

        if [ "$chmod_status" -ne 0 ]; then
            echo "[ERROR] Berechtigungen konnten nicht gesetzt werden." >&2
            exit 1
        fi

        exit "$command_status"
    ' sh "$@"

if [ "$MOUNT_INPUT" = "1" ]; then
    set -- \
        --mount "type=bind,src=$INPUT_REAL,dst=/data/input,readonly" \
        "$@"
fi

set -- \
    --rm \
    --mount "type=bind,src=$REPO_REAL,dst=/workspace,readonly" \
    --mount "type=bind,src=$OUTPUT_REAL,dst=/data/output" \
    "$@"

docker run "$@"