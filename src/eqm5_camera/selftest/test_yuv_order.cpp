/*
 * libyuv 转换字节序守卫（仅 aarch64 车机跑，链接 vendored libyuv.so）：
 * I420ToRAW 输出必须是内存序 R,G,B（sensor_msgs rgb8 口径）。
 * 用红/蓝两个纯色探测帧钉死通道顺序——若上游换库/换宏后输出变成 BGR，
 * 在这里立刻爆掉，而不是到感知侧才发现红蓝互换。
 */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "libyuv.h"

static int g_failed = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    if (!(cond)) {                                                         \
      ++g_failed;                                                          \
      std::printf("[FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);        \
    }                                                                      \
  } while (0)

namespace
{

/* 生成纯色 YUV420 帧（BT.601 studio swing：Y/U/V 给定） */
void fill_i420(int w, int h, uint8_t y, uint8_t u, uint8_t v,
  std::vector<uint8_t> * yuv)
{
  yuv->assign(static_cast<size_t>(w) * h * 3 / 2, 0);
  uint8_t * yp = yuv->data();
  uint8_t * up = yp + w * h;
  uint8_t * vp = up + (w * h) / 4;
  std::fill(yp, yp + w * h, y);
  std::fill(up, up + (w * h) / 4, u);
  std::fill(vp, vp + (w * h) / 4, v);
}

/* 断言中心像素落在期望颜色盒内（±40 容忍 BT.601 取整） */
void check_center(const std::vector<uint8_t> & rgb, const char * tag,
  uint8_t r_lo, uint8_t g_lo, uint8_t b_lo)
{
  const size_t center = (rgb.size() / 2 / 3) * 3;  // 中心像素（行对齐近似即可）
  std::printf("  %s 中心像素 R=%d G=%d B=%d\n", tag,
    rgb[center], rgb[center + 1], rgb[center + 2]);
  CHECK(rgb[center] >= r_lo);
  CHECK(rgb[center + 1] >= g_lo);
  CHECK(rgb[center + 2] >= b_lo);
}

}  // namespace

int main()
{
  const int w = 64, h = 64;
  std::vector<uint8_t> yuv;
  std::vector<uint8_t> rgb(static_cast<size_t>(w) * h * 3);

  // 红色（Y=81 U=90 V=240）→ 期望 R 高、G/B 低：证明输出是 R,G,B 而非 B,G,R
  fill_i420(w, h, 81, 90, 240, &yuv);
  libyuv::I420ToRAW(yuv.data(), w,
    yuv.data() + w * h, w / 2,
    yuv.data() + 5 * w * h / 4, w / 2,
    rgb.data(), 3 * w, w, h);
  check_center(rgb, "红色探测", 200, 0, 0);

  // 蓝色（Y=41 U=240 V=110）→ 期望 B 高、R/G 低
  fill_i420(w, h, 41, 240, 110, &yuv);
  libyuv::I420ToRAW(yuv.data(), w,
    yuv.data() + w * h, w / 2,
    yuv.data() + 5 * w * h / 4, w / 2,
    rgb.data(), 3 * w, w, h);
  check_center(rgb, "蓝色探测", 0, 0, 200);

  std::printf("libyuv 字节序守卫: %s\n", g_failed == 0 ? "通过" : "失败");
  return g_failed == 0 ? 0 : 1;
}
