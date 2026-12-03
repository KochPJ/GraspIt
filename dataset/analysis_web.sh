#!/bin/sh
set -eu

DATASET_DIR="${DATASET_DIR:-/mnt/kikerp/GraspIT}"
IMAGE="${IMAGE:-graspit-dataset-tools:latest}"

HOST_IP="${HOST_IP:-172.17.21.2}"
PORT="${PORT:-5900}"

REPO_DIR="$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)"

if ! command -v docker >/dev/null 2>&1; then
    echo "[ERROR] Docker wurde nicht gefunden." >&2
    exit 1
fi

if [ ! -d "$DATASET_DIR" ]; then
    echo "[ERROR] Dataset nicht gefunden: $DATASET_DIR" >&2
    exit 1
fi

if [ ! -f "$REPO_DIR/scripts/analysis_web.py" ]; then
    echo "[ERROR] scripts/analysis_web.py fehlt." >&2
    exit 1
fi

if [ ! -f "$REPO_DIR/scripts/analyze_dataset.py" ]; then
    echo "[ERROR] scripts/analyze_dataset.py fehlt." >&2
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

echo "[INFO] Analyse-Webseite: http://$HOST_IP:$PORT"
echo "[INFO] Projekt: $REPO_REAL -> /workspace (read-only)"
echo "[INFO] Dataset: $DATASET_REAL -> /data/dataset"
echo "[INFO] Ausgabe: $DATASET_REAL/analysis"

exec docker run --rm \
    --mount "type=bind,src=$REPO_REAL,dst=/workspace,readonly" \
    --mount "type=bind,src=$DATASET_REAL,dst=/data/dataset" \
    --env GRASPIT_DATASET_ROOT=/data/dataset \
    --env GRASPIT_ANALYSIS_OUTPUT=/data/dataset/analysis \
    --publish "$HOST_IP:$PORT:8501" \
    "$IMAGE" \
    streamlit run /workspace/scripts/analysis_web.py \
        --server.address=0.0.0.0 \
        --server.port=8501 \
        --server.headless=true