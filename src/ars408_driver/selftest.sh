#!/usr/bin/env bash
# pe_ars408_ros（EQM5 vendored 官方 ARS408 驱动）自测：合成帧验证解析器。
# 不依赖 ROS 环境，g++ 直接编译运行，退出码即结果（0 = 通过）。
# 测试向量移植自旧驱动 eqm5_ars408（含 2026-10-15 官方位域交叉校验回归）。
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
build="$here/.selftest_build"
mkdir -p "$build"
trap 'rm -rf "$build"' EXIT

g++ -std=c++17 -Wall -Wextra -Werror -O1 \
  -I"$here/include" \
  "$here/src/ars408_driver.cpp" \
  "$here/test/ars408_parser_test.cpp" \
  -o "$build/ars408_parser_test"
"$build/ars408_parser_test"

echo "pe_ars408_ros selftest PASS"
