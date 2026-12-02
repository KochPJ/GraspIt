#!/bin/sh
set -eu

DATASET_DIR="${DATASET_DIR:-/mnt/kikerp/GraspIT}"
ASSETS_DIR="${ASSETS_DIR:-/mnt/kikerp/OptiSim/assets}"
KIND="${KIND:-synt}"
IMAGE="${IMAGE:-graspit-dataset-tools:latest}"

REPO_DIR="$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)"

case "$KIND" in
    synt|real) ;;
    *)
        echo "[ERROR] KIND muss synt oder real sein." >&2
        exit 1
        ;;
esac

if [ ! -d "$DATASET_DIR" ]; then
    echo "[ERROR] Dataset nicht gefunden: $DATASET_DIR" >&2
    exit 1
fi

if [ ! -d "$ASSETS_DIR" ]; then
    echo "[ERROR] Assets nicht gefunden: $ASSETS_DIR" >&2
    exit 1
fi

DATASET_REAL="$(realpath -- "$DATASET_DIR")"
ASSETS_REAL="$(realpath -- "$ASSETS_DIR")"
REPO_REAL="$(realpath -- "$REPO_DIR")"

if [ "$DATASET_REAL" = "/" ]; then
    echo "[ERROR] '/' ist als Dataset nicht erlaubt." >&2
    exit 1
fi

# Dataset darf für chmod nicht Quelle, Assets oder Git enthalten.
paths_overlap() {
    first="$1"
    second="$2"

    [ "$first" = "$second" ] && return 0

    case "$first/" in "$second/"*) return 0 ;; esac
    case "$second/" in "$first/"*) return 0 ;; esac

    return 1
}

if paths_overlap "$DATASET_REAL" "$ASSETS_REAL"; then
    echo "[ERROR] Dataset und Assets dürfen nicht ineinander liegen." >&2
    exit 1
fi

if paths_overlap "$DATASET_REAL" "$REPO_REAL"; then
    echo "[ERROR] Dataset und Git dürfen nicht ineinander liegen." >&2
    exit 1
fi

case "$DATASET_REAL$ASSETS_REAL$REPO_REAL" in
    *,*)
        echo "[ERROR] Kommas in Mount-Pfaden werden nicht unterstützt." >&2
        exit 1
        ;;
esac

echo "[INFO] Dataset: $DATASET_REAL -> /data/dataset"
echo "[INFO] Assets:  $ASSETS_REAL -> /data/assets (read-only)"
echo "[INFO] Typ:     $KIND"

docker run --rm \
    --mount "type=bind,src=$REPO_REAL,dst=/workspace,readonly" \
    --mount "type=bind,src=$DATASET_REAL,dst=/data/dataset" \
    --mount "type=bind,src=$ASSETS_REAL,dst=/data/assets,readonly" \
    "$IMAGE" \
    sh -c '
        set +e

        python -m scripts.convert_hdf5 "$@"
        result=$?

        echo "[INFO] Setze chmod -R 777 auf /data/dataset ..."
        chmod -R 777 /data/dataset
        chmod_result=$?

        if [ "$chmod_result" -ne 0 ]; then
            exit 1
        fi

        exit "$result"
    ' sh \
        --dataset-root /data/dataset \
        --assets-root /data/assets \
        --kind "$KIND" \
        "$@"