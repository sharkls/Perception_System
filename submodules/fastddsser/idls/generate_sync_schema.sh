#! /bin/bash

set -euo pipefail

FASTDDSGEN_BIN="${FASTDDSGEN_BIN:-}"
if [ -z "$FASTDDSGEN_BIN" ]; then
    if [ -x "$HOME/Fast-DDS-Gen/scripts/fastddsgen" ]; then
        FASTDDSGEN_BIN="$HOME/Fast-DDS-Gen/scripts/fastddsgen"
    elif [ -x "$HOME/Fast-DDS-Gen/share/fastddsgen/fastddsgen" ]; then
        FASTDDSGEN_BIN="$HOME/Fast-DDS-Gen/share/fastddsgen/fastddsgen"
    fi
fi

if [ -z "$FASTDDSGEN_BIN" ] || [ ! -x "$FASTDDSGEN_BIN" ]; then
    echo "fastddsgen not found. Set FASTDDSGEN_BIN to the fastddsgen executable."
    exit 1
fi

OUTPUT_DIR="../data_sync"
mkdir -p "${OUTPUT_DIR}"
rm -f "${OUTPUT_DIR}"/*

echo "Generating standalone sync schema..."
"$FASTDDSGEN_BIN" CSyncSensorFrameData.idl -d "${OUTPUT_DIR}" -replace

# 同步 schema 运行时复用主库 fastddsser 里的 CDataBase，
# 避免在 fastddsser_sync 中重复编译/导出同名符号。
rm -f "${OUTPUT_DIR}"/CDataBase*

echo "Sync schema generation completed: ${OUTPUT_DIR}"
