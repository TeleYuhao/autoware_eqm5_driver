#pragma once
/*
 * 时间戳常数补偿（授时票 03，纯逻辑，selftest.sh 可独立编译验证）。
 *
 * 取值优先级：ROS 参数 stamp_offset_ns 非 0 时用它；否则回退环境变量
 * CAMERA_STAMP_OFFSET_NS（兼容旧调用方式，默认 0 = 不补偿，回滚安全）。
 * 正值把发布时间戳整体后移（晚），负值整体前移（早）；camera_info 与图像
 * 同一时间戳，随之同步平移。标定工具：camera_drive/tools/calib_camera_latency.py。
 */
#include <cstdlib>
#include <ctime>

namespace eqm5_camera
{

/// 参数与环境变量的合成口径：参数非 0 优先，参数为 0 回退环境变量。
inline long long resolve_stamp_offset_ns(long long param_ns)
{
  if (param_ns != 0) {
    return param_ns;
  }
  const char * env = ::getenv("CAMERA_STAMP_OFFSET_NS");
  if (env == nullptr || env[0] == '\0') {
    return 0;
  }
  return ::atoll(env);  // 非整数前缀时按前缀解析（如 "12abc"→12），只应写纯整数
}

/// 应用补偿；含负偏移借位。ns == 0 时原样返回。
inline struct timespec apply_stamp_offset(struct timespec t, long long ns)
{
  if (ns == 0) {
    return t;
  }
  long long nsec = static_cast<long long>(t.tv_nsec) + ns;
  t.tv_sec += static_cast<time_t>(nsec / 1000000000LL);
  t.tv_nsec = static_cast<long>(nsec % 1000000000LL);
  if (t.tv_nsec < 0) {  // 负偏移借位
    t.tv_nsec += 1000000000L;
    t.tv_sec -= 1;
  }
  return t;
}

}  // namespace eqm5_camera
