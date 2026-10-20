#!/usr/bin/env bash
# eqm5_ins570d 协议解析核心自测（车机编译 colcon 之前先跑这个，不依赖 ROS）。
#
# 用协议表合成 63/88 字节测试帧（正确 XOR、典型值 + 边界值：INT16_MIN/MAX、
# 负角度、高精度经纬度），g++ 直接编译运行断言解析核心全字段。
# 退出码即结果：0 = 全部通过，1 = 有失败，2 = 编译失败。

set -u

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$DIR/build_selftest"
mkdir -p "$BUILD_DIR"

CXX="${CXX:-g++}"

echo "[selftest] compiling protocol core + tests with $CXX ..."
"$CXX" -std=c++17 -Wall -Wextra -O1 \
  -I "$DIR/include" \
  -o "$BUILD_DIR/selftest" \
  "$DIR/test/selftest.cpp" "$DIR/src/ins570d_protocol.cpp"
if [ $? -ne 0 ]; then
  echo "[selftest] COMPILE FAILED"
  exit 2
fi

echo "[selftest] running ..."
"$BUILD_DIR/selftest"
rc=$?
if [ $rc -eq 0 ]; then
  echo "[selftest] PASS"
else
  echo "[selftest] FAIL (rc=$rc)"
fi
exit $rc
