#!/bin/sh
set -eu

INPUT_DIR="${INPUT_DIR:-/mnt/kikerp/OptiSim/scenes_5}"
OUTPUT_DIR="${OUTPUT_DIR:-/mnt/kikerp/GraspIT}"
KIND="${KIND:-synt}"

if [ ! -d "$INPUT_DIR" ]; then
    echo "[ERROR] Eingabeordner existiert nicht: $INPUT_DIR" >&2
    exit 1
fi

if [ -z "${SOURCE_ID:-}" ]; then
    SOURCE_ID="$(basename -- "$(realpath -- "$INPUT_DIR")")"
fi

case "$KIND" in
    synt|real) ;;
    *)
        echo "[ERROR] KIND muss synt oder real sein." >&2
        exit 1
        ;;
esac

REPO_DIR="$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)"

MOUNT_INPUT=1
export INPUT_DIR OUTPUT_DIR MOUNT_INPUT

# Zusätzliche Argumente, z. B. --scene scene_0,
# werden an den Python-Importer weitergegeben.
exec sh "$REPO_DIR/run.sh" \
    python /workspace/scripts/import_batch.py \
        --source /data/input \
        --output /data/output \
        --kind "$KIND" \
        --source-id "$SOURCE_ID" \
        "$@"