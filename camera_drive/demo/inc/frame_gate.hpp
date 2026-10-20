#pragma once
#include <climits>
#include <ctime>

/*
 * 发布帧率限流器（Bresenham 整数累加，无浮点、无长期漂移）。
 *
 * 用相邻帧时间差累积"发布预算"（单位 ns），预算满 1s 发一帧：
 * 长期发布均值精确等于 cap_fps，且不会超过实际采集帧率。
 * 时间戳异常（倒退/跳变）通过钳位 dt 到 [1ms, 1s] 消化。
 *
 * cap_fps <= 0 表示不限流，全部放行。
 *
 * 每个相机实例一个 FrameGate，在采集回调线程里串行调用，无需加锁。
 */
class FrameGate
{
public:
    explicit FrameGate(int cap_fps = 0)
        : m_cap(cap_fps), m_last_ns(LLONG_MIN), m_budget_ns(0) {}

    void set_cap(int cap_fps) { m_cap = cap_fps; }

    // 每帧采集时调用一次，返回 true 表示本帧放行（编码并发布）
    bool allow(struct timespec ts)
    {
        if (m_cap <= 0)
        {
            return true;
        }

        long long now_ns = (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
        if (m_last_ns == LLONG_MIN) // 首帧放行并建立时间基准
        {
            m_last_ns = now_ns;
            return true;
        }

        long long dt = now_ns - m_last_ns;
        m_last_ns = now_ns;
        if (dt < 1000000LL) // < 1ms 钳到 1ms（时间戳抖动/倒退）
        {
            dt = 1000000LL;
        }
        else if (dt > 1000000000LL) // > 1s 钳到 1s（长时间断流后不补发）
        {
            dt = 1000000000LL;
        }

        m_budget_ns += (long long)m_cap * dt;
        if (m_budget_ns >= 1000000000LL)
        {
            m_budget_ns -= 1000000000LL;
            return true;
        }
        return false;
    }

private:
    int m_cap;             // 发布帧率上限（fps），<=0 不限流
    long long m_last_ns;   // 上一帧时间戳（ns）
    long long m_budget_ns; // 发布预算（ns），累积满 1s 放行一帧
};
