#pragma once
#include <queue>
#include <bits/stdc++.h>
#include "jpeg_encode_api.h"
#include "camera_type.h"
#include "vin_log.h"
#include "frame_gate.hpp"
#ifdef SUPPORT_ROS1
#include "camera_publish.h"
#endif
#ifdef SUPPORT_ROS2
#include "camera_publish.h"
#endif
using namespace std;


class CMgrCameraJpegEnc
{
public:
	CMgrCameraJpegEnc(int dwChan, int dwWidth, int dwHeight, int dwQuality, int dwFpsCap = 0, int dwCamIdx = -1);
	~CMgrCameraJpegEnc();
	virtual bool Init();
	virtual bool Release();
	bool Save(int nChan,struct timespec stTime,int nWidth,int nHeight,unsigned char *pData,int nDatalen);
	friend void CALLBACK JpegEncCallBack(unsigned char *data,int datalen,void *userdata);
protected:
	bool createHandle();
	bool destroyHandle();
private:
	int					m_dwChan;
	int					m_dwWidth;
	int					m_dwHeight;
	int 				m_dwQuality;
	int					m_nCamIdx;		///< 相机序号（配置全部端口升序排名，0起；-1退回用通道号）
	void*				m_pEncHandle;
	queue<string> 		m_qFileName;
	mutex               m_mutex;
	unsigned char*      m_pYuv;
	FrameGate			m_FrameGate;	///< 发布帧率限流（<=0 不限流），丢掉的帧不做转换/编码
#ifdef SUPPORT_ROS1
    std::shared_ptr<CCameraPublisher> m_pRosPublisher;
#endif
#ifdef SUPPORT_ROS2
    std::shared_ptr<CCameraPublisher> m_pRosPublisher;
#endif
};
