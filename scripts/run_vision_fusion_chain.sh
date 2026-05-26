#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_DIR="${ROOT_DIR}/output/logs/vision_fusion_chain"
mkdir -p "${LOG_DIR}"

export LD_LIBRARY_PATH="${ROOT_DIR}/submodules/thirdparty/fastdds/lib/aarch64:${ROOT_DIR}/submodules/thirdparty/tinyxml2/lib/aarch64:${ROOT_DIR}/submodules/thirdparty/foonathan/lib/aarch64:${ROOT_DIR}/submodules/thirdparty/protobuf/lib/aarch64:/usr/lib/aarch64-linux-gnu/tegra:/usr/lib/aarch64-linux-gnu/tegra-egl:/usr/local/cuda-11.4/targets/aarch64-linux/lib:${LD_LIBRARY_PATH:-}"

FUSION_LOG="${LOG_DIR}/fusion_tracking.log"
VISION_LOG="${LOG_DIR}/vision_perception.log"
SENSOR_LOG="${LOG_DIR}/sensor_hub.log"

cleanup() {
    set +e
    for pid in "${SENSOR_PID:-}" "${VISION_PID:-}" "${FUSION_PID:-}"; do
        if [[ -n "${pid:-}" ]] && kill -0 "${pid}" 2>/dev/null; then
            kill -TERM "${pid}" 2>/dev/null || true
        fi
    done
    sleep 1
    for pid in "${SENSOR_PID:-}" "${VISION_PID:-}" "${FUSION_PID:-}"; do
        if [[ -n "${pid:-}" ]] && kill -0 "${pid}" 2>/dev/null; then
            kill -KILL "${pid}" 2>/dev/null || true
        fi
    done
}

trap cleanup EXIT

echo "[chain] logs dir: ${LOG_DIR}"

stdbuf -oL -eL "${ROOT_DIR}/output/bin/fusion_tracking_activity" >"${FUSION_LOG}" 2>&1 &
FUSION_PID=$!
sleep 1

stdbuf -oL -eL "${ROOT_DIR}/output/bin/vision_perception_activity" >"${VISION_LOG}" 2>&1 &
VISION_PID=$!
sleep 2

stdbuf -oL -eL "${ROOT_DIR}/output/bin/sensor_hub_activity" >"${SENSOR_LOG}" 2>&1 &
SENSOR_PID=$!

RUN_SECONDS="${1:-15}"
echo "[chain] running for ${RUN_SECONDS}s"
sleep "${RUN_SECONDS}"

echo "[chain] stopping"
cleanup
trap - EXIT

echo "[chain] fusion sample:"
tail -n 20 "${FUSION_LOG}" || true
echo "[chain] vision sample:"
tail -n 20 "${VISION_LOG}" || true
echo "[chain] sensor sample:"
tail -n 20 "${SENSOR_LOG}" || true
