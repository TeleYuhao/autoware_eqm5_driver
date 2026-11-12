#pragma once
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>

namespace eqm5_camera
{

/*
 * 固定槽位帧池（free/ready 双队列 + 条件变量）——采集回调与消费者线程
 * 解耦的最小调度原语。语义与 mgr_camera_raw 的 inline 帧池同款，抽成
 * 纯逻辑头供 selftest 独立编译（同 frame_gate.hpp 惯例）。
 *
 * 槽位只做调度，缓冲区所有权归使用方：
 *  - try_acquire()：取一个空闲槽下标；池满返回 -1（调用方丢本帧，
 *    保住已入队帧的时序，延迟不发散）
 *  - submit(idx)：  槽写完后入就绪队列并唤醒消费者
 *  - take()：       阻塞取就绪槽；stop() 后立即返回 -1（在途帧弃置）
 *  - recycle(idx)： 消费完归还空闲队列
 *  - stop()：       唤醒全部等待者，此后 take() 恒 -1
 *
 * 停止语义取"立即退出"而非"排干再退"——关停路径不应再产生新的消费
 * 动作（如送编码）。所有方法线程安全。
 */
class FramePool
{
public:
  explicit FramePool(std::size_t slots)
  {
    for (std::size_t i = slots; i > 0; --i) {
      m_free.push_back(static_cast<int>(i - 1));  // 倒序入列使槽 0 先被用
    }
  }

  // 不可拷贝/移动（持锁与 cv）
  FramePool(const FramePool &) = delete;
  FramePool & operator=(const FramePool &) = delete;

  int try_acquire()
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_free.empty()) {
      return -1;
    }
    const int idx = m_free.back();
    m_free.pop_back();
    return idx;
  }

  void submit(int idx)
  {
    {
      std::lock_guard<std::mutex> lock(m_mutex);
      m_ready.push_back(idx);
    }
    m_cv.notify_one();
  }

  int take()
  {
    std::unique_lock<std::mutex> lock(m_mutex);
    m_cv.wait(lock, [&] { return m_stopped || !m_ready.empty(); });
    if (m_stopped) {
      return -1;  // 立即退出：不消费在途帧
    }
    const int idx = m_ready.front();
    m_ready.pop_front();
    return idx;
  }

  void recycle(int idx)
  {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_free.push_back(idx);
  }

  void stop()
  {
    {
      std::lock_guard<std::mutex> lock(m_mutex);
      m_stopped = true;
    }
    m_cv.notify_all();
  }

private:
  std::mutex m_mutex;
  std::condition_variable m_cv;
  std::deque<int> m_free;
  std::deque<int> m_ready;
  bool m_stopped = false;
};

}  // namespace eqm5_camera
