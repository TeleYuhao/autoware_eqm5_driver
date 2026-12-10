#pragma once
/*
 * Jetson VIC（NvBufSurfTransform）共享配置与变换参数构造辅助函数。
 * 供 raw 链（CMgrCameraRaw）与 compressed 链（CMgrCameraJpegEnc）共用。
 */
#include <cstdint>

#ifdef TZTEK_V4L2_DMA
#include "NvBufSurface.h"

namespace eqm5_camera
{

/// 将当前线程的 NvBufSurfTransform 会话计算后端设为 VIC
inline bool configure_vic_transform_session()
{
  NvBufSurfTransformConfigParams session_params{};
  session_params.compute_mode = NvBufSurfTransformCompute_VIC;
  session_params.gpu_id = 0;
  session_params.cuda_stream = nullptr;
  return NvBufSurfTransformSetSessionParams(&session_params) == NvBufSurfTransformError_Success;
}

/// 构造全帧零裁剪偏移、最近邻插值的 VIC NvCommonTransformParams
inline NvBufSurf::NvCommonTransformParams make_vic_transform_params(
  int width, int height,
  NvBufSurfTransform_Transform_Flag flag = static_cast<NvBufSurfTransform_Transform_Flag>(
    NVBUFSURF_TRANSFORM_FILTER | NVBUFSURF_TRANSFORM_CROP_SRC | NVBUFSURF_TRANSFORM_CROP_DST))
{
  NvBufSurf::NvCommonTransformParams tparams{};
  tparams.src_width = static_cast<uint32_t>(width);
  tparams.src_height = static_cast<uint32_t>(height);
  tparams.src_top = 0;
  tparams.src_left = 0;
  tparams.dst_width = static_cast<uint32_t>(width);
  tparams.dst_height = static_cast<uint32_t>(height);
  tparams.dst_top = 0;
  tparams.dst_left = 0;
  tparams.flag = flag;
  tparams.flip = NvBufSurfTransform_None;
  tparams.filter = NvBufSurfTransformInter_Nearest;
  return tparams;
}

}  // namespace eqm5_camera
#endif  // TZTEK_V4L2_DMA
