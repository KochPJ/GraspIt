#!/bin/sh
set -eu

DATASET_DIR="${DATASET_DIR:-/mnt/kikerp/GraspIT}"
IMAGE="${IMAGE:-graspit-dataset-tools:latest}"

HOST_IP="${HOST_IP:-172.17.21.2}"
PORT="${PORT:-9100}"

REPO_DIR="$(
    CDPATH='' cd -- "$(dirname -- "$0")" &&
    pwd -P
)"

if [ ! -d "$DATASET_DIR" ]; then
    echo "[ERROR] Datensatz nicht gefunden: $DATASET_DIR" >&2
    exit 1
fi

DATASET_REAL="$(realpath -- "$DATASET_DIR")"
REPO_REAL="$(realpath -- "$REPO_DIR")"

case "$DATASET_REAL$REPO_REAL" in
    *,*)
        echo "[ERROR] Kommas in Mount-Pfaden werden nicht unterstützt." >&2
        exit 1
        ;;
esac

echo "[INFO] Browser:  http://$HOST_IP:$PORT"
echo "[INFO] Dataset:  $DATASET_REAL (read-only)"
echo "[INFO] Projekt:  $REPO_REAL (read-only)"

exec docker run --rm \
    --mount "type=bind,src=$REPO_REAL,dst=/workspace,readonly" \
    --mount "type=bind,src=$DATASET_REAL,dst=/data/dataset,readonly" \
    --env GRASPIT_DATASET_ROOT=/data/dataset \
    --publish "$HOST_IP:$PORT:8502" \
    "$IMAGE" \
    streamlit run /workspace/scripts/grasp_data_browser.py \
        --server.address=0.0.0.0 \
        --server.port=8502 \
        --server.headless=true