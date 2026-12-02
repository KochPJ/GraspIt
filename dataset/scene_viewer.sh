#!/bin/sh
set -eu

DATASET_DIR="${DATASET_DIR:-/mnt/kikerp/GraspIT}"
ASSETS_DIR="${ASSETS_DIR:-/mnt/kikerp/OptiSim/assets}"
ASSET_PC_DIR="${ASSET_PC_DIR:-/mnt/kikerp/OptiSim/assets_pc_768}"

IMAGE="${IMAGE:-graspit-dataset-tools:latest}"

HOST_IP="${HOST_IP:-172.17.21.2}"
PORT="${PORT:-9000}"

REPO_DIR="$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)"

if [ ! -d "$DATASET_DIR" ]; then
    echo "[ERROR] Datensatz nicht gefunden: $DATASET_DIR" >&2
    exit 1
fi

if [ ! -d "$ASSETS_DIR" ]; then
    echo "[ERROR] Assets nicht gefunden: $ASSETS_DIR" >&2
    exit 1
fi

if [ ! -d "$ASSET_PC_DIR" ]; then
    echo "[ERROR] Asset-Punktwolken nicht gefunden: $ASSET_PC_DIR" >&2
    exit 1
fi

DATASET_REAL="$(realpath -- "$DATASET_DIR")"
ASSETS_REAL="$(realpath -- "$ASSETS_DIR")"
ASSET_PC_REAL="$(realpath -- "$ASSET_PC_DIR")"
REPO_REAL="$(realpath -- "$REPO_DIR")"

case "$DATASET_REAL$ASSETS_REAL$ASSET_PC_REAL$REPO_REAL" in
    *,*)
        echo "[ERROR] Kommas in Mount-Pfaden werden nicht unterstützt." >&2
        exit 1
        ;;
esac

echo "[INFO] Viewer:   http://$HOST_IP:$PORT"
echo "[INFO] Dataset:  $DATASET_REAL (read-only)"
echo "[INFO] Assets:   $ASSETS_REAL (read-only)"
echo "[INFO] Projekt:  $REPO_REAL (read-only)"

exec docker run --rm \
    --mount "type=bind,src=$REPO_REAL,dst=/workspace,readonly" \
    --mount "type=bind,src=$DATASET_REAL,dst=/data/dataset,readonly" \
    --mount "type=bind,src=$ASSETS_REAL,dst=/data/assets,readonly" \
    --mount "type=bind,src=$ASSET_PC_REAL,dst=/data/assets_pc,readonly" \
    --env GRASPIT_DATASET_ROOT=/data/dataset \
    --env GRASPIT_ASSETS_ROOT=/data/assets \
    --env GRASPIT_ASSET_PC_ROOT=/data/assets_pc \
    --publish "$HOST_IP:$PORT:8501" \
    "$IMAGE" \
    streamlit run /workspace/scripts/scene_viewer.py \
        --server.address=0.0.0.0 \
        --server.port=8501 \
        --server.headless=true