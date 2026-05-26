#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TRTEXEC="${TRTEXEC:-/usr/src/tensorrt/bin/trtexec}"
ONNX_PATH="${ONNX_PATH:-${SCRIPT_DIR}/yolov11.onnx}"
ENGINE_PATH="${ENGINE_PATH:-${SCRIPT_DIR}/yolov11.engine}"
INPUT_NAME="${INPUT_NAME:-images}"
INPUT_SIZE="${INPUT_SIZE:-640}"
BATCH_SIZE="${BATCH_SIZE:-1}"
WORKSPACE_MB="${WORKSPACE_MB:-4096}"

if [[ ! -x "${TRTEXEC}" ]]; then
    echo "[yolov11] trtexec not found: ${TRTEXEC}" >&2
    exit 1
fi

if [[ ! -f "${ONNX_PATH}" ]]; then
    echo "[yolov11] onnx not found: ${ONNX_PATH}" >&2
    exit 1
fi

echo "[yolov11] convert onnx -> engine"
echo "[yolov11] onnx=${ONNX_PATH}"
echo "[yolov11] engine=${ENGINE_PATH}"
echo "[yolov11] input_name=${INPUT_NAME}"
echo "[yolov11] input_size=${INPUT_SIZE}"

"${TRTEXEC}" \
    --onnx="${ONNX_PATH}" \
    --saveEngine="${ENGINE_PATH}" \
    --fp16 \
    --workspace="${WORKSPACE_MB}" \
    --minShapes="${INPUT_NAME}:${BATCH_SIZE}x3x${INPUT_SIZE}x${INPUT_SIZE}" \
    --optShapes="${INPUT_NAME}:${BATCH_SIZE}x3x${INPUT_SIZE}x${INPUT_SIZE}" \
    --maxShapes="${INPUT_NAME}:${BATCH_SIZE}x3x${INPUT_SIZE}x${INPUT_SIZE}"

echo "[yolov11] done"
