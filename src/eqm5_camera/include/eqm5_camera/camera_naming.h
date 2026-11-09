#pragma once
/*
 * 相机命名与掩码纯逻辑（无 ROS、无第三方依赖，selftest.sh 可独立编译验证）。
 *
 * 口径见根 GLOSSARY.md：
 *   - pipeid：配置 hb_j5dev.json 中 port_N 的 N（硬件采集端口）
 *   - camIdx：占用端口升序排名（0 起），只用于话题名/frame_id；
 *     端口不连续（本车 {0,1,2,3,4,6,7}，5 号槽空）时 camIdx != pipeid
 *   - 掩码：2^pipeid 之和，如 223 = 0b11011111 = 端口 {0,1,2,3,4,6,7}
 */
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

namespace eqm5_camera
{

/// 掩码 → pipeid 列表（按位展开，升序）。mask <= 0 时回退默认 0..3（与旧 ros2_demo 语义一致）。
inline std::vector<int> expand_mask(int mask)
{
  std::vector<int> pipes;
  if (mask <= 0) {
    for (int i = 0; i < 4; ++i) {
      pipes.push_back(i);
    }
    return pipes;
  }
  for (int bit = 0; mask > 0; ++bit, mask >>= 1) {
    if (mask & 1) {
      pipes.push_back(bit);
    }
  }
  return pipes;
}

/// 过滤掉配置中不存在的 pipeid（掩码里含空槽会让底层 hb_port_mapping 崩溃，必须先滤掉）。
inline std::vector<int> filter_known_ports(
  const std::vector<int> & pipes, const std::vector<int> & port_ids)
{
  if (port_ids.empty()) {
    return pipes;  // 配置读取失败时不做过滤，保持旧行为（由底层报错）
  }
  std::vector<int> valid;
  for (int p : pipes) {
    if (std::find(port_ids.begin(), port_ids.end(), p) != port_ids.end()) {
      valid.push_back(p);
    }
  }
  return valid;
}

/// pipeid 在配置全部端口中的升序排名（0 起）；不在配置中时返回 -1。
inline int camera_index(const std::vector<int> & port_ids, int pipeid)
{
  auto it = std::find(port_ids.begin(), port_ids.end(), pipeid);
  if (it == port_ids.end()) {
    return -1;
  }
  return static_cast<int>(it - port_ids.begin());
}

/// 压缩链话题：<base>/image/compressed（相对名在 root 命名空间解析为 /sensing/...）
inline std::string compressed_topic(int cam_idx)
{
  char buf[128];
  std::snprintf(buf, sizeof(buf), "sensing/camera/camera_%02d/image/compressed", cam_idx + 1);
  return buf;
}

/// raw 链话题：<base>/image_raw（rgb8 直喂）
inline std::string raw_topic(int cam_idx)
{
  char buf[128];
  std::snprintf(buf, sizeof(buf), "sensing/camera/camera_%02d/image_raw", cam_idx + 1);
  return buf;
}

/// frame_id（Autoware optical link 惯例，图像与 camera_info 共用）
inline std::string frame_id(int cam_idx)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "camera_%02d_optical_link", cam_idx + 1);
  return buf;
}

/// camera_info 话题派生：从图像话题剥掉末尾 strip 段得 <base>，拼 /camera_info。
/// 压缩链 <base>/image/compressed 剥 2 段；raw 链 <base>/image_raw 剥 1 段。
/// 段数不足（畸形话题名）返回空串，调用方据此禁用 camera_info。
inline std::string derived_camera_info_topic(const std::string & image_topic, int strip)
{
  if (strip <= 0) {
    return std::string();
  }
  int slashes = 0;
  size_t cut = std::string::npos;  // 第 strip 段开头（从后数）的位置
  for (size_t i = image_topic.size(); i-- > 0; ) {
    if (image_topic[i] == '/') {
      if (++slashes == strip) {
        cut = i;
        break;
      }
    }
  }
  if (cut == std::string::npos || cut == 0) {
    return std::string();
  }
  return image_topic.substr(0, cut) + "/camera_info";
}

/// 从 hb_j5dev.json 文本扫描全部 port_N 顶层键（升序去重）。
/// 只认 "port_<数字>" 键名形态，不引完整 JSON 解析器；配置非法时返回空列表。
inline std::vector<int> scan_port_ids(const std::string & json_text)
{
  std::vector<int> ids;
  const std::string key = "\"port_";
  for (size_t pos = json_text.find(key); pos != std::string::npos;
       pos = json_text.find(key, pos + 1))
  {
    size_t digits = pos + key.size();
    int id = 0;
    bool has_digit = false;
    while (digits < json_text.size() && json_text[digits] >= '0' && json_text[digits] <= '9') {
      id = id * 10 + (json_text[digits] - '0');
      ++digits;
      has_digit = true;
    }
    // 键名必须恰以 '"' 收尾（port_N 后不能粘别的字符，如 port_10x）
    if (has_digit && digits < json_text.size() && json_text[digits] == '"' &&
        std::find(ids.begin(), ids.end(), id) == ids.end())
    {
      ids.push_back(id);
    }
  }
  std::sort(ids.begin(), ids.end());
  return ids;
}

}  // namespace eqm5_camera
