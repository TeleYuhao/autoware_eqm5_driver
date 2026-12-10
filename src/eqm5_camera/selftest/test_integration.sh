#!/usr/bin/env bash
# =============================================================================
# eqm5_camera 集成接线自检（x64 可跑，不需要相机硬件；由 selftest.sh 调用）
#
# 覆盖的是本次迁移"新写的胶水"，纯逻辑 selftest 够不到的部分：
#   A. tztek_camera.sh ros2 薄壳 → launch 参数映射（显式掩码/缺帧率/缺格式/空掩码）
#   B. 授时门接线：真实 timesync_gate.sh + 合成 INS 日志
#      （stepped / converged / timeout / 超时0=立即放行，验证 bringup 的实参顺序）
#   C. launch 描述结构断言：camera（wait_gate 条件结构 + LD_LIBRARY_PATH 注入）
#      与 bringup（INS tee、门实参、门后 4 个 include）
#   D. 源树完整性：vendored SDK 库 / 配置 fixture / launch 文件在位
#
# 说明：jq 为 aarch64，自动掩码只在车机生效；x64 上空掩码映射为 mask:=0
# （节点侧 <=0 回退 0..3，与旧 ros2_demo 无掩码语义一致）。
# =============================================================================
set -u
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # src/eqm5_camera
WS="$(cd "$DIR/../.." && pwd)"                            # 仓库根
PASS=0; FAIL=0
ok()  { PASS=$((PASS+1)); echo "  [OK]   $*"; }
bad() { FAIL=$((FAIL+1)); echo "  [FAIL] $*"; }
check() { # $1=描述 $2=命令(0为真)
    if eval "$2" >/dev/null 2>&1; then ok "$1"; else bad "$1"; fi
}

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

# ---------------------------------------------------------------- A. 薄壳映射
echo "== A. tztek_camera.sh ros2 薄壳参数映射 =="
cat > "$TMP/ros2" <<'EOF'
#!/usr/bin/env bash
printf '%s\n' "$@" > "$FAKE_ROS2_OUT"
EOF
chmod +x "$TMP/ros2"
thin_args() { # 其余参数为 tztek 的 param2..，输出 fake ros2 收到的实参（一行）
    # 沙箱副本内运行：薄壳顶部厂商前奏（codec 拷贝 + sudo 拷库 + demo/init.sh）
    # 会无条件先执行且全是相对路径操作，直接在真树跑会把 camera_drive/lib 污染
    # （2026-11-09 实证：jp6 codec 变体覆盖 lib 根 .so，树清洁守卫在 selftest 首位
    # 兜不住同轮后发的污染）；副本内相对路径全部自包含，前奏落空于沙箱。
    rm -rf "$TMP/cam"
    cp -r "$WS/camera_drive" "$TMP/cam"
    (cd "$TMP/cam" && PATH="$TMP:$PATH" FAKE_ROS2_OUT="$TMP/out" \
        bash ./tztek_camera.sh ros2 "$@" >/dev/null 2>&1)
    tr '\n' ' ' < "$TMP/out" 2>/dev/null | sed 's/ $//'
}

args="$(thin_args 223 10 raw)"
check "显式全参 → launch eqm5_camera camera.launch.py mask:=223 fps_cap:=10 format:=raw" \
    "[ \"$args\" = 'launch eqm5_camera camera.launch.py mask:=223 fps_cap:=10 format:=raw' ]"
args="$(thin_args 223 10)"
check "缺格式 → 不带 format 参数（走节点缺省 jpeg）" \
    "[ \"$args\" = 'launch eqm5_camera camera.launch.py mask:=223 fps_cap:=10' ]"
args="$(thin_args 223)"
check "缺帧率 → fps_cap:=0（旧版'未传=不限流'语义）" \
    "[ \"$args\" = 'launch eqm5_camera camera.launch.py mask:=223 fps_cap:=0' ]"
args="$(thin_args '' 10)"
check "空掩码（x64 无 aarch64 jq，自动掩码退化）→ mask:=<数字> 且 fps_cap:=10" \
    "echo \"$args\" | grep -Eq '^launch eqm5_camera camera\.launch\.py mask:=[0-9]+ fps_cap:=10$'"

# ------------------------------------------------------- B. 授时门接线
echo "== B. 授时门接线（真实脚本 + 合成 INS 日志） =="
GATE="$WS/src/eqm5_ins570d/tools/timesync_gate.sh"
check "gate 脚本在位且可执行" "[ -x \"$GATE\" ]"

printf '[WARN] [ins570d_node] host clock stepped by +2.345 s to GPS time (sync_steps=1)\n' \
    > "$TMP/ins_stepped.log"
out="$(bash "$GATE" "$TMP/ins_stepped.log" 60 200 2>/dev/null)"
check "步进日志 → PASS reason=stepped" \
    "[ \"$out\" = '[TIMESYNC_GATE] PASS reason=stepped' ]"

printf '[INFO] link: 148.7 fps (ok) gps_stamp_fallback=0 gps_host_offset=+8.3ms sync_steps=0\n[INFO] link: 149.1 fps (ok) gps_stamp_fallback=0 gps_host_offset=+8.1ms sync_steps=0\n' \
    > "$TMP/ins_conv.log"
out="$(bash "$GATE" "$TMP/ins_conv.log" 60 200 2>/dev/null)"
check "连续两帧收敛(fps>1, fallback不增, |δ|≤阈值) → PASS reason=converged" \
    "[ \"$out\" = '[TIMESYNC_GATE] PASS reason=converged' ]"

: > "$TMP/ins_empty.log"
out="$(bash "$GATE" "$TMP/ins_empty.log" 1 200 2>/dev/null)"
check "空日志超时(1s) → PASS reason=timeout（只延迟不阻塞出车）" \
    "[ \"$out\" = '[TIMESYNC_GATE] PASS reason=timeout' ]"

out="$(bash "$GATE" "$TMP/ins_empty.log" 60 200 --skip 2>/dev/null)"
check "--skip → PASS reason=skip 立即放行" \
    "[ \"$out\" = '[TIMESYNC_GATE] PASS reason=skip' ]"

out="$(bash "$GATE" "$TMP/ins_empty.log" 0 200 2>/dev/null)"
check "timeout=0（bringup 的 gate_timeout_s:=0 口径）→ 立即 PASS reason=timeout" \
    "[ \"$out\" = '[TIMESYNC_GATE] PASS reason=timeout' ]"

# ------------------------------------------------- C. launch 描述结构断言
echo "== C. launch 描述结构断言 =="
if [ -d /opt/ros/humble ]; then
    set +u
    source /opt/ros/humble/setup.bash
    [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
    set -u
    # 未安装 eqm5_camera 的环境（x64 开发机/未 build 的 checkout）垫最小假 ament
    # prefix：C 节只断言 launch 结构，不验 SDK 路径存在性——camera.launch.py 的
    # _sdk_ld_library_path 在描述生成期寻址包名，缺索引会 PackageNotFoundError
    # （selftest 头注释口径 = 不依赖 ROS/colcon 安装态）
    mkdir -p "$TMP/fake_prefix/share/ament_index/resource_index/packages"
    : > "$TMP/fake_prefix/share/ament_index/resource_index/packages/eqm5_camera"
    export AMENT_PREFIX_PATH="$TMP/fake_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    python3 - "$DIR" "$WS" <<'PYEOF' || FAIL=$((FAIL+1))
import importlib.util
import os
import sys

dir_cam, ws = sys.argv[1], sys.argv[2]
fails = []


def check(cond, msg):
    if not cond:
        fails.append(msg)


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def sub_entities(handler):
    """门事件处理器挂载的后续动作（on_exit 实体的公开视图）。"""
    ents = []
    for _, es in handler.describe_conditional_sub_entities():
        ents.extend(es)
    return ents


def flat_cmd(proc):
    """拍平 ExecuteProcess.cmd 的任意嵌套结构并求值文本（未定参数回退变量名）。"""
    from launch import LaunchContext
    out = []

    def walk(x):
        if isinstance(x, (list, tuple)):
            for i in x:
                walk(i)
        else:
            out.append(x)

    def to_text(s):
        try:
            return s.perform(LaunchContext())
        except Exception:
            vn = getattr(s, 'variable_name', None)  # LaunchConfiguration 未定值
            return f'$({vn})' if vn else repr(s)

    walk(proc.cmd)
    return [to_text(x) for x in out]


def deep_text(obj):
    """递归求值任意嵌套的 substitution 结构为文本（用于 additional_env 等）。"""
    from launch import LaunchContext
    ctx = LaunchContext()
    out = []

    def walk(x):
        if isinstance(x, (list, tuple)):
            for i in x:
                walk(i)
        elif hasattr(x, 'perform'):
            try:
                out.append(x.perform(ctx))
            except Exception:
                out.append(f'$({getattr(x, "variable_name", "?")})')
        else:
            out.append(str(x))

    walk(obj)
    return ' '.join(out)


from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node

# ⚠️ launch_ros.Node 继承自 launch.ExecuteProcess，统计纯进程必须排除 Node
procs_of = lambda ld_: [e for e in ld_.entities
                        if isinstance(e, ExecuteProcess) and not isinstance(e, Node)]

# ---- camera.launch.py ----
cam = load(os.path.join(dir_cam, 'launch', 'camera.launch.py'), 'camera_launch')
ld = cam.generate_launch_description()
nodes = [e for e in ld.entities if isinstance(e, Node)]
procs = procs_of(ld)
handlers = [e for e in ld.entities if isinstance(e, RegisterEventHandler)]
check(len(nodes) == 1, f'camera 顶层应 1 个直起 Node（门后节点在 handler 里），实际 {len(nodes)}')
check(all(n.node_executable == 'tztek_camera_node' for n in nodes),
      '节点可执行名应为 tztek_camera_node')
check(len(handlers) == 1, f'应恰有 1 个事件处理器，实际 {len(handlers)}')
# 进程按命令语义定位而非计数：授时门 + RT 降级守卫（cb8cba2 引入，可共存）
gate = next((p for p in procs if flat_cmd(p)[0].endswith('timesync_gate.sh')), None)
check(gate is not None, '应有授时门进程（timesync_gate.sh）')
check(any(flat_cmd(p)[0].endswith('rt_demote_watchdog.sh') for p in procs),
      '应有 RT 降级守卫进程（rt_demote_watchdog.sh）')
if gate is not None:
    gate_parts = flat_cmd(gate)
    check(isinstance(gate.condition, IfCondition), '门进程应挂 IfCondition(wait_gate)')
    check(gate_parts[0].endswith('timesync_gate.sh'), '门命令应为 timesync_gate.sh')
    check(len(gate_parts) == 4, f'门实参应为 <脚本> <日志> <超时> <阈值> 4 段，实际 {len(gate_parts)}')
check(any(isinstance(n.condition, UnlessCondition) for n in nodes),
      '直起节点应挂 UnlessCondition(wait_gate)')
check(type(handlers[0].event_handler).__name__ == 'OnProcessExit',
      '事件处理器应为 OnProcessExit（门退出触发）')
after = sub_entities(handlers[0])
check(len(after) == 1 and isinstance(after[0], Node) and
      after[0].node_executable == 'tztek_camera_node',
      '门放行后应恰好起 1 个相机节点')
env_text = deep_text(nodes[0].additional_env)
check('LD_LIBRARY_PATH' in env_text, '节点环境应注入 LD_LIBRARY_PATH')
for frag in ('sdk/lib', 'sensorlib', 'codec_so'):
    check(frag in env_text, f'节点 LD_LIBRARY_PATH 应含 {frag}')
# 参数下发按源文件文本断言（Node 的参数属性随 launch 版本无公开 API，结构断言不可靠）
with open(os.path.join(dir_cam, 'launch', 'camera.launch.py'), encoding='utf-8') as f:
    cam_src = f.read()
for k in ('mask', 'fps_cap', 'format', 'stamp_offset_ns', 'qos_reliable', 'qos_depth'):
    check(f"'{k}'" in cam_src, f'launch 应下发节点参数 {k}')
check("DeclareLaunchArgument('rt_watchdog', default_value='true'" in cam_src,
      'rt_watchdog 应保持默认启用（true）')
check('pointcloud_container' not in cam_src,
      'camera.launch.py 不得混入 pointcloud_container')

# ---- 组件化注册、发布直填消拷贝、Agnocast camera_info 与 dmabuff_fd 契约静态守卫 ----
with open(os.path.join(dir_cam, 'package.xml'), encoding='utf-8') as f:
    pkg_xml = f.read()
check('<depend>rclcpp_components</depend>' in pkg_xml,
      'package.xml 应声明 rclcpp_components 依赖')

with open(os.path.join(dir_cam, 'CMakeLists.txt'), encoding='utf-8') as f:
    cmake_src = f.read()
check('rclcpp_components_register_node' in cmake_src,
      'CMakeLists.txt 应使用 rclcpp_components_register_node 注册组件')
check('add_executable(tztek_camera_node' in cmake_src,
      'CMakeLists.txt 应保留 tztek_camera_node 独立可执行入口')
check('NOT CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64"' in cmake_src,
      'CMakeLists.txt 应保留非 aarch64 跳过节点构建门控')
cmake_code = '\n'.join(ln for ln in cmake_src.splitlines() if not ln.lstrip().startswith('#'))
check('pointcloud_container' not in cmake_code,
      'CMakeLists.txt 不得耦合 pointcloud_container')

with open(os.path.join(dir_cam, 'src', 'tztek_camera_node.cpp'), encoding='utf-8') as f:
    node_src = f.read()
check('RCLCPP_COMPONENTS_REGISTER_NODE' in node_src,
      'tztek_camera_node.cpp 应调用 RCLCPP_COMPONENTS_REGISTER_NODE')
check('rclcpp::NodeOptions' in node_src,
      'TztekCameraNode 构造函数应接受 rclcpp::NodeOptions')

with open(os.path.join(dir_cam, 'src', 'vic_helpers.hpp'), encoding='utf-8') as f:
    vic_hpp = f.read()
check('configure_vic_transform_session' in vic_hpp and
      'make_vic_transform_params' in vic_hpp and
      'NvBufSurfTransformCompute_VIC' in vic_hpp,
      'vic_helpers.hpp 应定义共享的 VIC 会话与变换参数辅助函数')

with open(os.path.join(dir_cam, 'src', 'mgr_camera_raw.h'), encoding='utf-8') as f:
    raw_h = f.read()
with open(os.path.join(dir_cam, 'src', 'mgr_camear_raw.cpp'), encoding='utf-8') as f:
    raw_cpp = f.read()
check('m_pRgb' not in raw_h and 'm_pRgb' not in raw_cpp,
      'CMgrCameraRaw 不得再持有中间图像缓冲 m_pRgb')
check('PublishDirect' in raw_cpp,
      'CMgrCameraRaw::PubRoutine 应通过 PublishDirect 直写发布器目标缓冲')
check('UsesHardwareVic' in raw_h and 'RawConvertMode' in raw_h,
      'CMgrCameraRaw 应暴露 UsesHardwareVic() 与 RawConvertMode 状态')
for sym in ('configure_vic_transform_session', 'make_vic_transform_params',
            'NVBUF_COLOR_FORMAT_RGB', 'NVBUF_COLOR_FORMAT_BGRA',
            'NvBufSurf::NvTransform', 'NvBufSurfaceMap',
            'NvBufSurfaceSyncForCpu', 'NvBufSurfaceUnMap',
            'NvBufSurf::NvDestroy', 'ARGBToRAW', 'dispatch_raw_slot'):
    check(sym in raw_cpp, f'mgr_camear_raw.cpp 应接入 VIC 硬件转换关键原语 {sym}')
check(raw_cpp.find('m_thread.join') >= 0 and 'destroyVicPool' in raw_cpp,
      'CMgrCameraRaw::Release 应调用 m_thread.join() 与 destroyVicPool()')
rel_start = raw_cpp.find('CMgrCameraRaw::Release()')
rel_end = raw_cpp.find('CMgrCameraRaw::Save(')
rel_body = raw_cpp[rel_start:rel_end] if (rel_start != -1 and rel_end > rel_start) else ''
check('m_thread.join' in rel_body and 'destroyVicPool' in rel_body and
      rel_body.find('m_thread.join') < rel_body.find('destroyVicPool'),
      'CMgrCameraRaw::Release 必须在停线程 join 后才调用 destroyVicPool() 销毁池表面')

with open(os.path.join(dir_cam, 'src', 'mgr_camear.cpp'), encoding='utf-8') as f:
    mgr_cpp = f.read()
check('UsesHardwareVic' in mgr_cpp and 'SetSkipCpuMap(true)' in mgr_cpp,
      'CCameraMgr::initHandle 应在 raw 链 VIC 启用后设置 SetSkipCpuMap(true)')
check(mgr_cpp.find('m_pCameraraw->Init()') < mgr_cpp.find('m_pCameraBase->Init()'),
      'raw 链须在 m_pCameraBase->Init() 前完成 VIC 探测并决定 SetSkipCpuMap')

with open(os.path.join(dir_cam, 'src', 'camera_publish.h'), encoding='utf-8') as f:
    pub_h = f.read()
check('publish_direct_with_info' in pub_h and 'info_pub->publish(info)' in pub_h,
      'camera_publish.h 应提供共享直写编排模板 publish_direct_with_info 并同步发布 camera_info')
check(0 <= pub_h.find('alloc_fn()') < pub_h.find('info_pub->publish(info)') < pub_h.find('publish_fn(std::move(msg))'),
      'publish_direct_with_info 应按 alloc -> info_pub->publish -> publish_fn(std::move(msg)) 顺序编排')

with open(os.path.join(dir_cam, 'src', 'camera_publish.cpp'), encoding='utf-8') as f:
    pub_cpp = f.read()
check('publish_direct_with_info' in pub_cpp and
      'std::make_unique<sensor_msgs::msg::CompressedImage>' in pub_cpp and
      'std::make_unique<sensor_msgs::msg::Image>' in pub_cpp and
      'pub_->publish(std::move(msg))' in pub_cpp,
      'DDS 发布路径应经 publish_direct_with_info 构造 unique_ptr 并以 std::move 发布')

with open(os.path.join(dir_cam, 'src', 'agnocast_transport.hpp'), encoding='utf-8') as f:
    agno_hpp = f.read()
agno_flat = ' '.join(agno_hpp.split())
check('agnocast::create_publisher<MsgT>( node.get()' in agno_flat or
      'agnocast::create_publisher<MsgT>(node.get()' in agno_flat,
      'AgnocastPub 构造应透传 node.get() 而非丢弃节点引用')
check('setup_camera_info' in agno_hpp and 'publish_direct_with_info' in agno_hpp,
      'Agnocast 分支应建立并经 publish_direct_with_info 同步 1:1 发布 DDS camera_info')
check('borrow_loaned_message' in agno_hpp and 'pub_->publish(std::move(loaned))' in agno_hpp,
      'Agnocast 分支应在 borrow_loaned_message 成功后才经 publish_direct_with_info 发布')

with open(os.path.join(dir_cam, 'src', 'v4l2cam.hpp'), encoding='utf-8') as f:
    v4l2_h = f.read()
with open(os.path.join(dir_cam, 'src', 'v4l2cam.cpp'), encoding='utf-8') as f:
    v4l2_cpp = f.read()
check('nDmaBufFd' in v4l2_h or 'dmabuff_fd' in v4l2_h,
      'src/v4l2cam.hpp 的回调签名应包含 DMA-BUF fd 参数')
check('m_pNvbuff[buf.index].dmabuff_fd' in v4l2_cpp,
      'v4l2cam.cpp 应在 IO_METHOD_DMA 下向回调传递 dmabuff_fd')

with open(os.path.join(dir_cam, 'scripts', 'rt_demote_watchdog.sh'), encoding='utf-8') as f:
    wd_sh = f.read()
check('不自建' in wd_sh or '调度继承' in wd_sh,
      'rt_demote_watchdog.sh 头注应准确说明防范实时调度继承残余（libgeccam 不自建 RT 线程）')

# ---- compressed 链 VIC + NvJPEGEncoder::encodeFromFd 全硬件 DMA-BUF 编码守卫 ----
check('NvJpegEncoder.h' in cmake_code and 'EQM5_HAS_JETSON_MMAPI=1' in cmake_code,
      'CMakeLists.txt 应探测 NvJpegEncoder.h 并条件定义 EQM5_HAS_JETSON_MMAPI=1')
check('NvJpegEncoder.cpp' not in cmake_code,
      'CMakeLists.txt 不得重复编译 NvJpegEncoder.cpp（libjpegenc.so 已导出 NvJPEGEncoder 符号）')

with open(os.path.join(dir_cam, 'src', 'mgr_camear.cpp'), encoding='utf-8') as f:
    mgr_cpp = f.read()
check('SetSkipCpuMap(true)' in mgr_cpp and 'UsesHwDmabuf' in mgr_cpp,
      'CCameraMgr 应在 !use_raw 启用 HW DMABUF 编码路径时为 CV4l2Cam 设置 SetSkipCpuMap(true)')
check(mgr_cpp.find('SetSkipCpuMap(true)') < mgr_cpp.find('m_pCameraBase->Init()'),
      'SetSkipCpuMap(true) 必须在 m_pCameraBase->Init() 之前调用')

with open(os.path.join(dir_cam, 'src', 'mgr_camear_jpegenc.cpp'), encoding='utf-8') as f:
    jpeg_cpp = f.read()
for token, desc in [
    ('EQM5_HAS_JETSON_MMAPI', 'mgr_camear_jpegenc.cpp 应保留 EQM5_HAS_JETSON_MMAPI 条件编译边界'),
    ('NVBUF_COLOR_FORMAT_YUV420', 'compressed 链硬件池应分配 NVBUF_COLOR_FORMAT_YUV420 表面'),
    ('configure_vic_transform_session', 'compressed 链应调用共享 configure_vic_transform_session() 设定 VIC 后端'),
    ('make_vic_transform_params', 'compressed 链应调用共享 make_vic_transform_params() 构造变换参数'),
    ('NvBufSurf::NvTransform', 'compressed 链 Save() 应使用 NvBufSurf::NvTransform 同步离场转换'),
    ('encodeFromFd', 'compressed 链编码线程应调用 NvJPEGEncoder::encodeFromFd 完成硬件编码'),
    ('PublishDirect', 'compressed 链应通过 PublishDirect 直写发布缓冲'),
]:
    check(token in jpeg_cpp, desc)
shutdown_idx = jpeg_cpp.find('CMgrCameraJpegEnc::shutdown()')
shutdown_body = jpeg_cpp[shutdown_idx:] if shutdown_idx >= 0 else ''
stop_pos = shutdown_body.find('m_pool.stop()')
join_pos = shutdown_body.find('m_encThread.join()')
destroy_pos = shutdown_body.find('destroyHandle()')
check(0 <= stop_pos < join_pos < destroy_pos,
      'CMgrCameraJpegEnc::shutdown 应严格遵循 m_pool.stop() -> m_encThread.join() -> destroyHandle() 停机顺序')

# ---- bringup eqm5_all.launch.py ----
br = load(os.path.join(ws, 'src', 'eqm5_sensors_bringup', 'launch', 'eqm5_all.launch.py'), 'bringup_launch')
ld2 = br.generate_launch_description()
procs2 = procs_of(ld2)
handlers2 = [e for e in ld2.entities if isinstance(e, RegisterEventHandler)]
check(len(procs2) == 2, f'bringup 应有 INS+门 2 个进程，实际 {len(procs2)}')
gate2 = [p for p in procs2 if flat_cmd(p)[0].endswith('timesync_gate.sh')]
ins = [p for p in procs2 if p not in gate2]
check(len(ins) == 1 and len(gate2) == 1, 'INS 进程与门进程各 1')
check(any('| tee' in part for part in flat_cmd(ins[0])), 'INS 输出应 tee 到固定路径供门监看')
check(any('sync_host_clock' in part for part in flat_cmd(ins[0])), 'INS 启动应带 sync_host_clock')
gate_parts2 = flat_cmd(gate2[0])
check(len(gate_parts2) == 4, '门实参应为 4 段')
# 预置 launch 参数后真实求值：位置 1/2/3 必须依次是 <日志> <超时> <阈值>
from launch import LaunchContext
_gctx = LaunchContext()
_gctx.launch_configurations.update(
    {'ins_log': '/tmp/TLOG', 'gate_timeout_s': '60', 'gate_threshold_ms': '200'})


def _perform_all(s):  # cmd 元素是"包一层的 substitutions 列表"，递归求值拼接
    if isinstance(s, (list, tuple)):
        return ''.join(_perform_all(x) for x in s)
    if hasattr(s, 'perform'):
        return s.perform(_gctx)
    return str(s)


_performed = [_perform_all(s) for s in gate2[0].cmd]
check(_performed[1] == '/tmp/TLOG' and _performed[2] == '60' and _performed[3] == '200',
      f'门实参顺序应为 <日志> <超时> <阈值>，实际 {_performed[1:]}')
check(len(handlers2) == 1 and type(handlers2[0].event_handler).__name__ == 'OnProcessExit',
      '门退出事件应存在')
after2 = sub_entities(handlers2[0])
check(len(after2) == 4 and all(isinstance(e, IncludeLaunchDescription) for e in after2),
      f'门放行后应依次 include 4 个组件，实际 {[type(e).__name__ for e in after2]}')
joined = ' '.join(str(getattr(e.launch_description_source, 'location', '')) for e in after2)
for pkg in ('camera.launch.py', 'vanjee_eqm5_all.launch.xml', 'ars408.launch.py',
            'can_board_driver.launch.py'):
    check(pkg in joined, f'组件组应包含 {pkg}（实际 {joined[:160]}）')

if fails:
    for m in fails:
        print(f'  [FAIL] {m}')
    sys.exit(1)
print('  [OK]   camera/bringup launch 描述结构全部符合设计')
PYEOF
else
    bad "未找到 /opt/ros/humble，跳过 launch 结构断言"
fi

# ------------------------------------------------------- D. 源树完整性
echo "== D. 源树完整性 =="
check "vendored SDK 主库" "[ -e \"$DIR/sdk/lib/libgeaccam.so\" ]"
check "vendored libyuv" "[ -e \"$DIR/sdk/lib/libyuv.so\" ]"
check "vendored sensorlib" "[ -n \"$(ls "$DIR"/sdk/lib/sensorlib/lib*.so* 2>/dev/null)\" ]"
check "vendored codec(jp6)" "[ -e \"$DIR/sdk/lib/codec_so/jp6/libjpegenc.so\" ]"
check "配置 fixture" "[ -e \"$DIR/config/hb_j5dev.json\" ]"
check "setup_env.sh 可执行" "[ -x \"$DIR/scripts/setup_env.sh\" ]"
check "bringup launch 在位" "[ -f \"$WS/src/eqm5_sensors_bringup/launch/eqm5_all.launch.py\" ]"

echo "== 集成接线自检: $PASS 通过, $FAIL 失败 =="
exit $((FAIL > 0))
