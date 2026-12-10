#!/bin/bash
# EQM5 相机 RT 兜底守卫（rt_watchdog，2026-11-11 实车实证引入，2026-11-13 静态审计修正归因）
#
# 背景: 静态符号审计证实，现行 libgeccam SDK 本身不自建 RT 线程（无 sched_setscheduler /
#   pthread_setschedparam 导入）。旧版 SCHED_RR 90 饿死事故（rear 雷达 4.2Hz、concat 1.4Hz、
#   负载 62~85 而 idle 仍剩）源于旧主线程设置 SCHED_RR 90 后 POSIX 默认 PTHREAD_INHERIT_SCHED
#   将该策略遗传给 SDK 创建的 20+ 个工作线程（sen0..7/recv*/dq*/tev/gc）。
#   源码侧默认已改回 SCHED_OTHER（tztek_camera_node.cpp / v4l2cam.cpp，EQM5_CAMERA_RT_PRIO
#   可选恢复），本守卫作为安全网持续运行，防范旧二进制或外部环境导致的实时调度继承残余。
#
# 行为: 找到相机节点进程（最多等 30s 等其启动），每 2s 把进程内
#   残余 SCHED_RR/SCHED_FIFO 线程降级为 SCHED_OTHER；进程退出则守卫退出。
#   设了 EQM5_CAMERA_RT_PRIO（显式需要 RT）时本守卫直接退出不干预。
set -u

[ -n "${EQM5_CAMERA_RT_PRIO:-}" ] && exit 0

pid=""
for _ in $(seq 1 15); do
  # comm 会被截断到 15 字符(tztek_camera_no),必须按完整命令行匹配
  pid=$(pgrep -f "lib/eqm5_camera/tztek_camera_" | head -1)
  [ -n "$pid" ] && break
  sleep 2
done
if [ -z "$pid" ]; then
  echo "rt_demote_watchdog: camera node not found, exit"
  exit 1
fi
echo "rt_demote_watchdog: guarding pid=$pid"

n=0
while kill -0 "$pid" 2>/dev/null; do
  for t in /proc/$pid/task/*; do
    tid=${t##*/}
    if chrt -p "$tid" 2>/dev/null | grep -q "SCHED_RR\|SCHED_FIFO"; then
      chrt -o -p 0 "$tid" >/dev/null 2>&1 && n=$((n+1))
    fi
  done
  if [ "$n" -gt 0 ]; then
    echo "rt_demote_watchdog: demoted $n RT thread(s)"
    n=0
  fi
  sleep 2
done
echo "rt_demote_watchdog: camera node gone, exit"
