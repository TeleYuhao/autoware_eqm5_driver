#pragma once
/*
 * 发布器公共接口：DDS / agnocast 两条传输路径共用（agnocast 见
 * agnocast_transport.hpp，EQM5_AGNOCAST=1 编译门控启用）。
 * 接口即旧版 CCameraPublisher/CRawImagePublisher 的 Publisher 签名，
 * mgr 层只依赖此抽象，A/B 切换零改动。
 */
#include <ctime>

namespace eqm5_camera
{

class IImagePub
{
public:
  virtual ~IImagePub() = default;
  virtual bool Publisher(struct timespec st_time, const unsigned char * data, int data_len) = 0;
};

}  // namespace eqm5_camera
