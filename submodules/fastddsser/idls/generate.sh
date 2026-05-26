#! /bin/bash

# 说明：
# 1. 本脚本依赖 fastddsgen
# 2. 修改 idl 后需要重新生成 ../data 下的 C++ 代码
# 3. 当前若系统未安装 fastddsgen，请先补齐工具链后再执行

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

# 创建data目录（如果不存在）
mkdir -p ../data

# 清理data目录中的文件
rm -f ../data/*

# 按依赖顺序生成IDL文件
# 1. 首先生成基础类CDataBase
echo "Generating CDataBase.idl..."
"$FASTDDSGEN_BIN" CDataBase.idl -d ../data -replace

# 2. 然后生成依赖CDataBase的文件
echo "Generating CTimeMatchSrcData.idl..."
"$FASTDDSGEN_BIN" CTimeMatchSrcData.idl -d ../data -replace

# 当前新版 schema（CSyncSensorFrameData 及其子 IDL）已经补齐定义，
# 但现有 fastddsgen 对多层 include 的处理较脆弱，直接纳入主生成流程会影响旧链路稳定性。
# 如需验证新版 schema，请单独执行 fastddsgen 并逐步调试 include 关系，不放在默认流程里。

echo "Generating VisionObjects.idl..."
"$FASTDDSGEN_BIN" VisionObjects.idl -d ../data -replace

echo "Generating CAlgResult.idl..."
"$FASTDDSGEN_BIN" CAlgResult.idl -d ../data -replace

echo "IDL generation completed!"
