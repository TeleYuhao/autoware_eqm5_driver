/*
 * tztek_camera_node：EQM5 7 路 GMSL 相机单节点 ROS 2 驱动入口。
 *
 * 由 camera_drive/demo 的 ros2_demo（tztek_camer_demo.cpp）重构而来：
 *   - 旧版 7 路各挂一个 rclcpp::Node（防节点重名互顶），收敛为单节点 7 对
 *     image + camera_info publisher，采集/发布线程模型不变；
 *   - 命令行参数（掩码/限流/格式）改为 ROS 参数（mask/fps_cap/format）；
 *   - 配置路径不再依赖 CWD（./cfg/hb_j5dev.json → config_path 参数，
 *     缺省解析到包安装目录），SDK 库解析由 launch 注入 LD_LIBRARY_PATH；
 *   - 解串器电源时序（reset_power）与主线程 RR 调度按旧版原样保留。
 *
 * 参数与语义见包 README；话题口径见根 GLOSSARY.md。
 */
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "camera_sys.h"
#include "camera_type.h"
#include "hb_vin_interface.h"
#include "mgr_camera.h"
#include "rclcpp/rclcpp.hpp"
#include "vin_log.h"
#include "eqm5_camera/camera_naming.h"
#include "eqm5_camera/stamp_offset.h"

// 数据类型映射表：将数字编码转换为对应的字符串描述
static const std::map<u32, const char *> DateTypeMap = {
  {0, "RAW"},   // 原始图像格式
  {1, "YUYV"},  // YUV422格式（YUV交错排列，常见于视频采集）
  {2, "UYVY"},  // YUV422格式（另一种字节排列顺序）
  {3, "RAW10"},
};

namespace
{

/*
 * 执行系统命令（通过子进程）。
 * 自旧 tztek_camer_demo.cpp 原样迁移：vfork + execv，运行期忽略 SIGINT/SIGQUIT，
 * 防止电源时序中的 shell 子进程被终端中断拖死。
 */
int sensor_system(const char * p_cmd)
{
  pid_t pid;
  struct sigaction sa, intr, quit;
  int status = 0;

  if (p_cmd == NULL) {
    return 1;
  }

  // 临时忽略SIGINT和SIGQUIT信号（防止子进程被终端中断）
  sa.sa_handler = SIG_IGN;
  sa.sa_flags = 0;
  sigemptyset(&sa.sa_mask);
  if (sigaction(SIGINT, &sa, &intr) < 0 || sigaction(SIGQUIT, &sa, &quit) < 0) {
    return -1;
  }

  pid = vfork();
  if (pid == 0) {
    char ach_cmd[2048] = {0};
    strncpy(ach_cmd, p_cmd, sizeof(ach_cmd) - 1);

    char * ach_argv[4] = {const_cast<char *>("/bin/sh"), const_cast<char *>("-c"), ach_cmd, NULL};

    // 关闭所有非必要文件描述符（3及以上，防止资源泄漏）
    for (int nfd = 3; nfd < 4096; nfd++) {
      if (close(nfd) != 0) {
        break;
      }
    }

    // 恢复原始信号处理（子进程需要响应信号）
    (void)sigaction(SIGINT, &intr, static_cast<struct sigaction *>(NULL));
    (void)sigaction(SIGQUIT, &quit, static_cast<struct sigaction *>(NULL));

    int child_ret = execv("/bin/sh", ach_argv);
    if (child_ret < 0) {
      printf("%s failed %d errno =%d  %s!\n", p_cmd, child_ret, errno, strerror(errno));
      _exit(child_ret);
    }
  } else if (pid < 0) {
    return -1;
  } else {
    int n;
    do {
      n = waitpid(pid, &status, 0);
    } while (n == -1 && errno == EINTR);
    if (n != pid) {
      status = -1;
    }
  }

  if (sigaction(SIGINT, &intr, static_cast<struct sigaction *>(NULL)) ||
    sigaction(SIGQUIT, &quit, static_cast<struct sigaction *>(NULL)) != 0)
  {
    return -1;
  }
  return status;
}

/*
 * 重置相机电源（根据不同板卡型号执行差异化操作）。
 * 自旧版原样迁移：每次启动对解串器下电→上电，确保 GMSL 链路就绪。
 * 返回 0 表示成功。
 */
int reset_power()
{
  int board_id = camera_sys_get_board_id();
  debug_info("start reset power\n");
  debug_info("power off\n");

  if (board_id == GEAC91 ||
    board_id == GEAC90 ||
    board_id == GEACJX ||
    board_id == GEAC91VP)
  {
    // 解串器下电（通过GPIO控制，适用于特定板卡）
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_0_1-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_2_3-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_4_5-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_6_7-power/value");
    usleep(3000 * 1000);  // 等待3秒确保下电完成

    // 解串器上电（重新激活相机硬件）
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_0_1-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_2_3-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_4_5-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_6_7-power/value");
  } else if (board_id == T24DG26TYA_ORIN ||
    board_id == T24DG26TYB_ORIN)
  {
    // 解串器下电（主机0和1）
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_0_1-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_2_3-power/value");
    usleep(3000 * 1000);

    // 通过I2C控制相机电源下电（特定芯片地址，如0x28和0x29）
    sensor_system("i2ctransfer -f -y 7 w2@0x28 0x01 0x10");
    sensor_system("i2ctransfer -f -y 7 w2@0x29 0x01 0x10");
    usleep(100 * 1000);

    // I2C控制相机上电（恢复电源）
    sensor_system("i2ctransfer -f -y 7 w2@0x28 0x01 0x1f");
    sensor_system("i2ctransfer -f -y 7 w2@0x29 0x01 0x1f");
    usleep(100 * 1000);

    // 解串器上电
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_0_1-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_2_3-power/value");
  } else if (board_id == C24HH01 || board_id == T24DG26TYA_NX ||
    board_id == T24DG26TYB_NX || board_id == C24HH01ARFAYF)
  {
    // 解串器下电 + I2C控制相机电源（主机0和1）
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_0_1-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_2_3-power/value");
    sensor_system("i2ctransfer -f -y 1 w2@0x28 0x01 0x10");
    sensor_system("i2ctransfer -f -y 1 w2@0x29 0x01 0x10");
    usleep(100 * 1000);
    sensor_system("i2ctransfer -f -y 1 w2@0x28 0x01 0x1f");
    sensor_system("i2ctransfer -f -y 1 w2@0x29 0x01 0x1f");
    usleep(100 * 1000);
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_0_1-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_2_3-power/value");
  } else if (board_id == T25BH79)
  {
    // 解串器下电（主机0和1，控制不同通道范围）
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_0_3-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_4_7-power/value");
    sensor_system("i2ctransfer -f -y 11 w2@0x28 0x01 0x10");
    sensor_system("i2ctransfer -f -y 11 w2@0x29 0x01 0x10");
    usleep(100 * 1000);
    sensor_system("i2ctransfer -f -y 11 w2@0x29 0x01 0x1f");
    sensor_system("i2ctransfer -f -y 11 w2@0x28 0x01 0x1f");
    usleep(100 * 1000);
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_0_3-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_4_7-power/value");
  } else if (board_id == B25EJ21_007)
  {
    // 解串器下电（主机0和1，控制不同通道范围）
    sensor_system("echo 0 > /sys/class/tz_gpio/dser_1-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/dser_2-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/dser_3-power/value");
    sensor_system("i2ctransfer -f -y 2 w2@0x77 0x01 0x00");
    sensor_system("i2ctransfer -f -y 2 w2@0x70 0x01 0x00");
    sensor_system("i2ctransfer -f -y 2 w2@0x72 0x01 0x00");
    usleep(100 * 1000);
    sensor_system("i2ctransfer -f -y 2 w2@0x77 0x01 0x0f");
    sensor_system("i2ctransfer -f -y 2 w2@0x70 0x01 0x0f");
    sensor_system("i2ctransfer -f -y 2 w2@0x72 0x01 0x0f");
    usleep(100 * 1000);
    sensor_system("echo 1 > /sys/class/tz_gpio/dser_1-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/dser_2-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/dser_3-power/value");
  } else if (board_id == B22LD37X0XSJ)
  {
    sensor_system("i2ctransfer -f -y 11 w2@0x77 0x01 0x10");
    usleep(100 * 1000);
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_0_1-power/value");
    usleep(100 * 1000);
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_0_1-power/value");
    usleep(100 * 1000);
    sensor_system("i2ctransfer -f -y 11 w2@0x77 0x01 0x1f");
  } else {
    // 通用处理分支（适用于未识别的板卡，执行默认电源管理）
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_0_1-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_2_3-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_4_5-power/value");
    sensor_system("echo 0 > /sys/class/tz_gpio/camera_6_7-power/value");
    usleep(3000 * 1000);
    sensor_system("i2ctransfer -f -y 7 w2@0x28 0x01 0x10");
    sensor_system("i2ctransfer -f -y 7 w2@0x29 0x01 0x10");
    sensor_system("i2ctransfer -f -y 8 w2@0x28 0x01 0x10");
    sensor_system("i2ctransfer -f -y 8 w2@0x29 0x01 0x10");
    usleep(100 * 1000);
    sensor_system("i2ctransfer -f -y 7 w2@0x28 0x01 0x1f");
    sensor_system("i2ctransfer -f -y 7 w2@0x29 0x01 0x1f");
    sensor_system("i2ctransfer -f -y 8 w2@0x28 0x01 0x1f");
    sensor_system("i2ctransfer -f -y 8 w2@0x29 0x01 0x1f");
    usleep(100 * 1000);
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_0_1-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_2_3-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_4_5-power/value");
    sensor_system("echo 1 > /sys/class/tz_gpio/camera_6_7-power/value");
  }
  debug_info("power on\n");
  return 0;
}

}  // namespace

class TztekCameraNode : public rclcpp::Node
{
public:
  TztekCameraNode()
  : Node("tztek_camera_node")
  {
    // 参数口径：mask/fps_cap/format 与旧命令 ./tztek_camera.sh ros2 223 10 [raw] 一一对应
    mask_ = declare_parameter<int>("mask", 223);          // 相机掩码，<=0 时回退 0..3（旧版语义）
    fps_cap_ = declare_parameter<int>("fps_cap", 10);     // 发布帧率上限，<=0 不限流
    format_ = declare_parameter<std::string>("format", "jpeg");  // "jpeg"|"raw"
    config_path_ = declare_parameter<std::string>("config_path", "");  // 空=包内缺省配置
    qos_reliable_ = declare_parameter<bool>("qos_reliable", true);
    qos_depth_ = declare_parameter<int>("qos_depth", 2);
    // 时间戳补偿：参数非 0 优先，否则回退环境变量 CAMERA_STAMP_OFFSET_NS（旧方式兼容）
    stamp_offset_param_ns_ = declare_parameter<int64_t>("stamp_offset_ns", 0);

    if (format_ != "jpeg" && format_ != "raw") {
      throw std::invalid_argument("format 参数只接受 jpeg 或 raw: " + format_);
    }
    if (config_path_.empty()) {
      config_path_ = ament_index_cpp::get_package_share_directory("eqm5_camera") +
        "/config/hb_j5dev.json";
    }

    cfg_.fps_cap = fps_cap_;
    cfg_.use_raw = (format_ == "raw");
    cfg_.qos.reliable = qos_reliable_;
    cfg_.qos.depth = qos_depth_;
    cfg_.stamp_offset_ns = eqm5_camera::resolve_stamp_offset_ns(stamp_offset_param_ns_);
  }

  /*
   * 启动相机：掩码展开 → 配置端口过滤 → hb_vin_init → 逐路建链 → 开始采集。
   * 返回 false 表示硬件初始化失败（节点以非 0 退出）。
   */
  bool start_cameras()
  {
    if (cfg_.fps_cap > 0) {
      RCLCPP_INFO(get_logger(), "publish fps cap: %d (capture fps unchanged)", cfg_.fps_cap);
    }
    RCLCPP_INFO(get_logger(), "publish format: %s", cfg_.use_raw ? "raw rgb8" : "jpeg compressed");

    std::vector<int> pipes = eqm5_camera::expand_mask(mask_);
    std::vector<int> port_ids = load_port_ids(config_path_);
    pipes = eqm5_camera::filter_known_ports(pipes, port_ids);

    // 设备权限预检：setup_env.sh 未跑/未生效时给出明确指引（只警告不阻塞，
    // 让 hb_vin_init 的底层报错仍可观察到）
    {
      bool any_video = false;
      bool any_denied = false;
      for (const auto & entry : std::filesystem::directory_iterator("/dev")) {
        const std::string name = entry.path().filename().string();
        if (name.rfind("video", 0) == 0) {
          any_video = true;
          if (access(entry.path().c_str(), W_OK) != 0) {
            any_denied = true;
          }
        }
      }
      if (any_video && any_denied) {
        RCLCPP_WARN(get_logger(),
          "/dev/video* 对当前用户不可写，请先执行: sudo bash src/eqm5_camera/scripts/setup_env.sh");
      }
    }

    // 初始化相机接口（参数：保留字段，配置文件路径）
    if (hb_vin_init(0, config_path_.c_str()) < 0) {
      RCLCPP_ERROR(get_logger(), "hb_vin_init(%s) 失败", config_path_.c_str());
      return false;
    }

    for (int pipeid : pipes) {
      uint32_t video = 0, width = 0, height = 0, fps = 0, format = 0;
      hb_port_mapping(pipeid, &video, &width, &height, &fps, &format);

      // 相机序号 = 端口在配置全部端口中的升序排名（0起）。
      // 端口不连续（本车{0,1,2,3,4,6,7}），直接用pipeid+1会编出camera_08；
      // 按排名编号才能与7台标定相机camera_01~07一一对应
      int cam_idx = eqm5_camera::camera_index(port_ids, pipeid);

      const auto fmt_it = DateTypeMap.find(format);
      RCLCPP_INFO(get_logger(), "pipeid:%d camIdx:%d video:%d %ux%u@%u format:%s",
        pipeid, cam_idx, video, width, height, fps,
        (fmt_it != DateTypeMap.end() ? fmt_it->second : "未知"));

      cams_.emplace_back(std::make_shared<CCameraMgr>(
        shared_from_this(), pipeid, static_cast<int>(video), static_cast<int>(width),
        static_cast<int>(height), static_cast<int>(fps), static_cast<int>(format), cam_idx, cfg_));
    }

    // 先建采集/发布句柄再 Start：Init 里 creatHandle 会 new CV4l2Cam（打开
    // /dev/videoN 与 V4L2 缓冲），漏掉它则 m_pCameraBase 为 nullptr，Start 直接
    // NULL 解引用段错误（2026-11-09 车机首跑实证；x64 门控跳过节点构建故此前未暴露）
    cams_.erase(
      std::remove_if(
        cams_.begin(), cams_.end(),
        [this](const std::shared_ptr<CCameraMgr> & cam) {
          if (cam->Init()) {
            return false;
          }
          RCLCPP_ERROR(get_logger(), "相机 Init 失败, 跳过该路");
          return true;
        }),
      cams_.end());
    if (cams_.empty()) {
      RCLCPP_ERROR(get_logger(), "无相机初始化成功");
      return false;
    }

    for (auto & cam : cams_) {
      cam->Start();  // 采集启动后发布链随之工作
    }
    RCLCPP_INFO(get_logger(), "%zu 路相机已启动", cams_.size());
    return true;
  }

private:
  /* 读配置文件并扫描全部 port_N 顶层键（升序）。失败返回空表（不做过滤，与旧版一致） */
  static std::vector<int> load_port_ids(const std::string & path)
  {
    std::ifstream file(path);
    if (!file) {
      fprintf(stderr, "eqm5_camera: 配置文件打不开, 端口过滤跳过: %s\n", path.c_str());
      return {};
    }
    std::stringstream ss;
    ss << file.rdbuf();
    return eqm5_camera::scan_port_ids(ss.str());
  }

  int mask_ = 223;
  int fps_cap_ = 10;
  std::string format_ = "jpeg";
  std::string config_path_;
  bool qos_reliable_ = true;
  int qos_depth_ = 2;
  int64_t stamp_offset_param_ns_ = 0;
  CameraChainConfig cfg_;
  std::vector<std::shared_ptr<CCameraMgr>> cams_;
};

int main(int argc, char ** argv)
{
  // vendor SDK（libgeaccam）日志 printf 直写 stdout 且无级别开关（hb_pwm 触发
  // 线程每 100ms 一条等，实车终端刷屏不可用，2026-11-10 用户反馈）；rclcpp 日志
  // 走 stderr 不受影响。沉降后完整 SDK 日志在 /tmp/tztek_sdk.log 可查。
  freopen("/tmp/tztek_sdk.log", "a", stdout);

  rclcpp::init(argc, argv);

  // 调度策略: 2026-11-11 实车实证 SCHED_RR 90 会把整机普通进程(雷达驱动/DDS/
  // 感知容器)饿成突发式成批调度——rear 雷达 4.2Hz、concat 1.4Hz、负载 62 而
  // idle 仍有 21%(排队而非算力不足)。默认改回 SCHED_OTHER;确需 RT 时设
  // 环境变量 EQM5_CAMERA_RT_PRIO=1..99 恢复(旧版行为=90)。失败静默跳过。
  if (const char * rt_env = std::getenv("EQM5_CAMERA_RT_PRIO")) {
    const int rt_prio = std::atoi(rt_env);
    if (rt_prio > 0) {
      pthread_t native_handle = pthread_self();
      pthread_attr_t attr;
      pthread_attr_init(&attr);
      pthread_attr_setschedpolicy(&attr, SCHED_RR);
      struct sched_param param;
      param.sched_priority = rt_prio;
      pthread_attr_setschedparam(&attr, &param);
      pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
      pthread_setschedparam(native_handle, SCHED_RR, &param);
      pthread_attr_destroy(&attr);
    }
  }

  reset_power();  // 初始化时重置相机电源，确保硬件就绪

  std::shared_ptr<TztekCameraNode> node;
  try {
    node = std::make_shared<TztekCameraNode>();
  } catch (const std::exception & e) {
    fprintf(stderr, "eqm5_camera: 参数错误: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }

  if (!node->start_cameras()) {
    rclcpp::shutdown();
    return 1;
  }

  // rclcpp::spin 在独立线程驱动节点（发布器的旧 spin_some 随单节点化移除）
  std::thread spin_thread([node]() {rclcpp::spin(node);});

  while (rclcpp::ok()) {
    sleep(1);  // 旧版 sleep(10)；改 1s 以便 Ctrl+C / ros2 launch 退出更跟手
  }

  rclcpp::shutdown();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  node.reset();  // 析构停采集/发布线程
  return 0;
}
