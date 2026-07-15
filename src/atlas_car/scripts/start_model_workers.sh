#!/usr/bin/env bash
# set -euo pipefail

# SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

# if [ -f "${HOME}/miniconda3/etc/profile.d/conda.sh" ]; then
#   source "${HOME}/miniconda3/etc/profile.d/conda.sh"
# elif [ -f "${HOME}/anaconda3/etc/profile.d/conda.sh" ]; then
#   source "${HOME}/anaconda3/etc/profile.d/conda.sh"
# fi

# if command -v conda >/dev/null 2>&1; then
#   conda activate base
# fi

# YOLO_MODEL_PATH="${YOLO_MODEL_PATH:-${PKG_DIR}/models/yolo.onnx}"
# LANE_MODEL_PATH="${LANE_MODEL_PATH:-${PKG_DIR}/models/lanenet.onnx}"
# MODEL_BACKEND="${MODEL_BACKEND:-auto}"
# ASCEND_DEVICE_ID="${ASCEND_DEVICE_ID:-0}"
# LABEL_PATH="${LABEL_PATH:-${PKG_DIR}/configs/labels.txt}"

# python3 "${PKG_DIR}/tools/yolo_worker.py" \
#   --model_path "${YOLO_MODEL_PATH}" \
#   --label_path "${LABEL_PATH}" \
#   --backend "${MODEL_BACKEND}" \
#   --device_id "${ASCEND_DEVICE_ID}" &

# python3 "${PKG_DIR}/tools/lanenet_worker.py" \
#   --model_path "${LANE_MODEL_PATH}" \
#   --backend "${MODEL_BACKEND}" \
#   --device_id "${ASCEND_DEVICE_ID}" 

# use_ascend

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
CONFIG_FILE="${1:-${PKG_DIR}/configs/config.yaml}"

python3 "${PKG_DIR}/tools/yolo_worker.py" --config "${CONFIG_FILE}" &
YOLO_PID=$!

# sleep 8

python3 "${PKG_DIR}/tools/lanenet_worker.py" --config "${CONFIG_FILE}" &
LANE_PID=$!

trap 'kill "${YOLO_PID}" "${LANE_PID}" 2>/dev/null || true' INT TERM EXIT
wait "${YOLO_PID}" "${LANE_PID}"
