#!/usr/bin/env bash
# =============================================================================
# eqm5_camera 纯逻辑自检（对齐 eqm5_ins570d/selftest.sh 惯例，退出码即结果）
#
# 覆盖：掩码展开 / 空槽过滤 / camIdx 排名 / 话题与 camera_info 派生 /
#       port_N 扫描（真实车端配置做 fixture）/ FrameGate 限流 /
#       stamp offset（含负偏移借位、参数-环境变量优先级）/ 内参表口径。
#
# aarch64 车机上额外链接 vendored libyuv 跑 I420ToRAW 字节序守卫
# （红/蓝纯色探测帧，防上游换库后红蓝互换）；x64 开发机自动跳过该节。
#
# 仅依赖 g++，不依赖 ROS/colcon。
# =============================================================================
set -u
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "$DIR/../.." && pwd)"   # 仓库根
CXX="${CXX:-g++}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
FAIL=0

echo "== 树清洁守卫（vendor 脚本污染检测，retro-20261108 #1） =="
if git -C "$DIR" rev-parse --show-toplevel >/dev/null 2>&1; then
    if git -C "$DIR" diff --exit-code -- camera_drive/lib camera_drive/cfg >/dev/null 2>&1; then
        echo "  [OK]   camera_drive/lib,cfg 无未提交改动"
    else
        FAIL=$((FAIL+1))
        echo "  [FAIL] camera_drive/lib|cfg 有未提交改动——多半是测试跑了厂商脚本（前奏拷贝 codec）"
        echo "         还原: git checkout -- camera_drive/lib camera_drive/cfg"
    fi
else
    echo "  [SKIP] 非 git 工作区，跳过树清洁守卫"
fi

echo "== 口径 lint（GLOSSARY _Avoid_ 词 + 退役包名 + RT 归因口径，retro-20261108 #2） =="
# 只扫 authored 代码（sdk/ 是 vendor 拷贝不动；start_all_sensors 在对照表/ADR 里是合法历史引用，不进 lint）
LINT_HITS="$(grep -rn "通道号\|eqm5_bringup\|压制 SDK 内部 RT 线程" \
    "$DIR/src" "$DIR/include" "$DIR/launch" "$DIR/scripts" "$DIR/README.md" \
    "$WS_ROOT/src/eqm5_sensors_bringup/launch" "$WS_ROOT/src/eqm5_ins570d/CMakeLists.txt" 2>/dev/null || true)"
RT_DRIFT_HITS="$(grep -rnE "libgeccam.*(内部|拉起|写死|自建).*(RR|FIFO|RT)" \
    "$DIR/src" "$DIR/include" "$DIR/launch" "$DIR/scripts" "$DIR/README.md" 2>/dev/null \
    | grep -v "不自建" || true)"
if [ -z "$LINT_HITS" ] && [ -z "$RT_DRIFT_HITS" ]; then
    echo "  [OK]   无 _Avoid_ 词/退役包名/过时 RT 归因残引"
else
    FAIL=$((FAIL+1))
    echo "  [FAIL] 口径残引（改用 GLOSSARY 口径或现行包名）："
    echo "$LINT_HITS" | head -5
    echo "$RT_DRIFT_HITS" | head -5
fi

echo "== 编译纯逻辑自检 =="
"$CXX" -std=c++17 -Wall -Wextra -I"$DIR/include" -I"$DIR/include/eqm5_camera" \
    -o "$TMP/test_pure" "$DIR/selftest/test_camera_pure.cpp" || FAIL=1

if [ "$FAIL" -eq 0 ]; then
    "$TMP/test_pure" "$DIR/config/hb_j5dev.json" || FAIL=1
fi

echo "== libyuv 字节序守卫 =="
UNAME_M="$(uname -m)"
if [ "$UNAME_M" = "aarch64" ]; then
    "$CXX" -std=c++17 -I"$DIR/sdk/inc" \
        -o "$TMP/test_yuv" "$DIR/selftest/test_yuv_order.cpp" \
        -L"$DIR/sdk/lib" -lyuv -Wl,-rpath,"$DIR/sdk/lib" || FAIL=1
    if [ "$FAIL" -eq 0 ]; then
        "$TMP/test_yuv" || FAIL=1
    fi
else
    "$CXX" -fsyntax-only -std=c++17 -Wall -Wextra -I"$DIR/sdk/inc" \
        "$DIR/selftest/test_yuv_order.cpp" || FAIL=1
    echo "SKIP: 非 aarch64（$UNAME_M 不可链接车机 libyuv），上车后重跑本脚本补验"
fi

echo "== 节点源码语法守卫（ROS Humble 头） =="
bash "$DIR/scripts/syntax_check.sh" || FAIL=1

echo "== 集成接线自检（薄壳映射/授时门接线/launch 结构） =="
bash "$DIR/selftest/test_integration.sh" || FAIL=1

if [ "$FAIL" -eq 0 ]; then
    echo "== eqm5_camera selftest 全部通过 =="
else
    echo "== eqm5_camera selftest 存在失败项 =="
fi
exit "$FAIL"
