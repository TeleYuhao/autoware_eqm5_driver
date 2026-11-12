#!/bin/bash
# EQM5 相机 SDK RT 线程降级守卫(2026-11-11 实车实证引入)
#
# 背景: libgeccam SDK 内部拉起 20+ 个 SCHED_RR 90 线程(sen0..7/recv*/dq*/tev/gc),
#   单进程独占整机实时调度,普通进程(雷达驱动/DDS/感知容器)被饿成突发式成批调度:
#   rear 雷达 4.2Hz、concat 1.4Hz、负载 62~85 而 idle 仍剩 —— 是排队不是算力。
#   源码侧已去掉自家线程 RT(tztek_camera_node.cpp / v4l2cam.cpp,
#   EQM5_CAMERA_RT_PRIO 可选恢复),SDK .so 内部线程只能运行时降。
#
# 行为: 找到 tztek_camera_node 进程(最多等 30s 等其启动),每 2s 把进程内
#   所有 RR/FIFO 线程降为 SCHED_OTHER;进程退出则守卫退出。
#   设了 EQM5_CAMERA_RT_PRIO(显式要 RT)时本守卫直接退出不干预。
set -u

[ -n "${EQM5_CAMERA_RT_PRIO:-}" ] && exit 0

pid=""
for _ in $(seq 1 15); do
  # comm 会被截断到 15 字符(tztek_camera_no),必须按完整命令行匹配
  pid=$(pgrep -f "lib/eqm5_camera/tztek_camera_node" | head -1)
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
