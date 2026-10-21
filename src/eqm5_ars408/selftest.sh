#!/usr/bin/env bash
# eqm5_ars408 自测：合成帧验证 ARS408 解码器与 UDP CANET 帧解析。
# 不依赖 ROS 环境，g++ 直接编译运行，退出码即结果（0 = 通过）。
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
build="$here/.selftest_build"
mkdir -p "$build"
trap 'rm -rf "$build"' EXIT

g++ -std=c++17 -Wall -Wextra -Werror -O1 \
  -I"$here/include" \
  "$here/src/decoder/ars408_decoder.cpp" \
  "$here/test/decoder_test.cpp" \
  -o "$build/decoder_test"
"$build/decoder_test"

g++ -std=c++17 -Wall -Wextra -Werror -O1 \
  -I"$here/include" \
  "$here/src/hw_interface/udp_can_interface.cpp" \
  "$here/test/udp_parse_test.cpp" \
  -o "$build/udp_parse_test"
"$build/udp_parse_test"

g++ -std=c++17 -Wall -Wextra -Werror -O1 \
  -I"$here/include" \
  "$here/test/conversion_test.cpp" \
  -o "$build/conversion_test"
"$build/conversion_test"

echo "eqm5_ars408 selftest PASS"
