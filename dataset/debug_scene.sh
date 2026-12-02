#!/bin/sh
set -eu

OUTPUT_DIR="${OUTPUT_DIR:-/mnt/kikerp/GraspIT}"
KIND="${KIND:-synt}"
SCENE_ID="${SCENE_ID:-0}"

FRAME="${FRAME:-frame_0}"
OBJECT_KEY="${OBJECT_KEY:-0}"
GRASP_KEY="${GRASP_KEY:-0}"

case "$KIND" in
    synt)
        SCENE_SUBDIR="synt_scenes"
        SCENE_PREFIX="scene"
        ;;
    real)
        SCENE_SUBDIR="real_scenes"
        SCENE_PREFIX="rscene"
        ;;
    *)
        echo "[ERROR] KIND muss synt oder real sein." >&2
        exit 1
        ;;
esac

case "$SCENE_ID" in
    ''|*[!0-9]*)
        echo "[ERROR] SCENE_ID muss eine nichtnegative Zahl sein." >&2
        exit 1
        ;;
esac

# Führende Nullen entfernen, damit printf sie nicht als Oktalzahl liest.
SCENE_NUMBER="$(printf '%s' "$SCENE_ID" | sed 's/^0*//')"
SCENE_NUMBER="${SCENE_NUMBER:-0}"
FORMATTED_ID="$(printf '%05d' "$SCENE_NUMBER")"

REPO_DIR="$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)"

MOUNT_INPUT=0
export OUTPUT_DIR MOUNT_INPUT

exec sh "$REPO_DIR/run.sh" \
    python /workspace/scripts/debug_scene.py \
        --scene-dir "/data/output/$SCENE_SUBDIR/${SCENE_PREFIX}_${FORMATTED_ID}" \
        --frame "$FRAME" \
        --object-key "$OBJECT_KEY" \
        --grasp-key "$GRASP_KEY" \
        "$@"