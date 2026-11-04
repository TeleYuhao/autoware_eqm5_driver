#if defined(SUPPORT_JPEGENC) && defined(SUPPORT_ROS2)
#include "../inc/mgr_camera_raw.h"
#include "../inc/libyuv.h"

/*
 * raw 图像发布管理器实现。
 * 话题：<base>/image_raw（rgb8）+ <base>/camera_info，<base>=sensing/camera/camera_0N。
 * 转换链 YUY2→I420→rgb8：rgb8 与现解压链（jpeg 解码）喂给模型的编码一致，
 * 消费端零改动；两步均走 libyuv SIMD（I420ToRAW 输出内存序 R,G,B = rgb8）。
 */

CMgrCameraRaw::CMgrCameraRaw(int dwChan, int dwWidth, int dwHeight, int dwFpsCap, int dwCamIdx)
{
	m_dwChan = dwChan;
	m_dwWidth = dwWidth;
	m_dwHeight = dwHeight;
	m_nCamIdx = dwCamIdx;
	m_FrameGate.set_cap(dwFpsCap); // 发布帧率上限（<=0 不限流），限流丢掉的帧不做拷贝/转换
}

CMgrCameraRaw::~CMgrCameraRaw()
{
	Release();
}

/*
创建发布者并启动发布线程
返回：成功true/失败false
*/
bool CMgrCameraRaw::Init()
{
	// 话题名：相机序号优先用配置端口排名（端口不连续时 pipeid+1 会编错号），未知时退回通道号
	int nCamIdx = (m_nCamIdx >= 0) ? m_nCamIdx : m_dwChan;
	char szTopic[128];
	snprintf(szTopic, sizeof(szTopic), "sensing/camera/camera_%02d/image_raw", nCamIdx + 1);
	m_pPublisher = std::make_shared<CRawImagePublisher>(szTopic, nCamIdx, m_dwWidth, m_dwHeight);

	// 帧池固定 2 槽，启动前全部挂到空闲列表（倒序入列使槽 0 先被用）
	m_pool.resize(2);
	m_qFree.clear();
	m_qReady.clear();
	for (int i = (int)m_pool.size() - 1; i >= 0; i--)
	{
		m_pool[i].yuv.resize((size_t)m_dwWidth * m_dwHeight * 3 / 2);
		m_qFree.push_back(i);
	}
	m_pRgb.resize((size_t)m_dwWidth * m_dwHeight * 3);

	m_bRun = true;
	m_thread = std::thread(&CMgrCameraRaw::PubRoutine, this);
	return true;
}

/*
停止发布线程并释放发布者
返回：成功true
*/
bool CMgrCameraRaw::Release()
{
	if (m_bRun.exchange(false))
	{
		{
			// 与等待方同锁再通知：避免"谓词刚查完、还没睡下"窗口里的丢唤醒
			std::lock_guard<std::mutex> lock(m_mutex);
		}
		m_cv.notify_all();
		if (m_thread.joinable())
		{
			m_thread.join();
		}
	}
	m_pPublisher.reset();
	return true;
}

/*
保存图像帧（采集回调线程调用）
nChan：通道号（未用，占形参对齐）
stTime：时间戳
nWidth/nHeight：图像尺寸
pData：YUY2 格式数据指针（采集缓冲在回调返回后即被复用，必须在此拷走）
nDatalen：数据长度（未用，尺寸以 nWidth/nHeight 为准）
返回：成功true/失败false
*/
bool CMgrCameraRaw::Save(int nChan, struct timespec stTime, int nWidth, int nHeight, unsigned char *pData, int nDatalen)
{
	(void)nChan;
	(void)nDatalen;
	if (pData == NULL)
	{
		return false;
	}

	// 发布帧率限流：被丢弃的帧直接跳过拷贝与转换（在采集线程里省 CPU）
	if (!m_FrameGate.allow(stTime))
	{
		return true;
	}

	// 分辨率与构造不符说明帧池尺寸不匹配，拒绝（防越界写）
	if (nWidth != m_dwWidth || nHeight != m_dwHeight)
	{
		debug_err("raw Save size %dx%d != init %dx%d, drop\n", nWidth, nHeight, m_dwWidth, m_dwHeight);
		return false;
	}

	int idx;
	{
		std::lock_guard<std::mutex> lock(m_mutex);
		if (m_qFree.empty())
		{
			// 两槽都在待发布=发布线程跟不上，丢本帧（保住已入队帧的时序，延迟不发散）
			return true;
		}
		idx = m_qFree.back();
		m_qFree.pop_back();
	}

	// YUY2→I420 拷贝在锁外：槽位已独占；采集线程成本与 jpeg 链的 Save 同量级
	RawSlot &slot = m_pool[idx];
	libyuv::YUY2ToI420(
		pData, 2 * nWidth,                                     // YUY2 数据及步长
		slot.yuv.data(), nWidth,                               // Y 分量
		slot.yuv.data() + nWidth * nHeight, nWidth / 2,        // U 分量
		slot.yuv.data() + 5 * nWidth * nHeight / 4, nWidth / 2, // V 分量
		nWidth, nHeight);
	slot.ts = stTime;

	{
		std::lock_guard<std::mutex> lock(m_mutex);
		m_qReady.push_back(idx);
	}
	m_cv.notify_one();
	return true;
}

/*
发布线程主体：出队 → I420→rgb8 → 发布（锁外转换与 DDS 发布）
*/
void CMgrCameraRaw::PubRoutine()
{
	while (m_bRun.load())
	{
		int idx;
		{
			std::unique_lock<std::mutex> lock(m_mutex);
			m_cv.wait(lock, [&] { return !m_bRun.load() || !m_qReady.empty(); });
			if (!m_bRun.load())
			{
				break;
			}
			idx = m_qReady.front();
			m_qReady.pop_front();
		}

		RawSlot &slot = m_pool[idx];
		// I420→rgb8（libyuv I420ToRAW 输出内存序 R,G,B），重转换在发布线程完成
		libyuv::I420ToRAW(
			slot.yuv.data(), m_dwWidth,                              // Y
			slot.yuv.data() + m_dwWidth * m_dwHeight, m_dwWidth / 2, // U
			slot.yuv.data() + 5 * m_dwWidth * m_dwHeight / 4, m_dwWidth / 2, // V
			m_pRgb.data(), 3 * m_dwWidth,                            // rgb8 输出
			m_dwWidth, m_dwHeight);

		if (m_pPublisher)
		{
			m_pPublisher->Publisher(slot.ts, m_pRgb.data(), (int)m_pRgb.size());
		}

		{
			std::lock_guard<std::mutex> lock(m_mutex);
			m_qFree.push_back(idx);
		}
	}
}
#endif
