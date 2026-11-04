#include <chrono>
#include <memory>
#include <string>
#include <unistd.h>
#include <thread>
#include <mutex>
#include <sys/time.h>

#include "libyuv.h"
#include "jpeg_encode_api.h"
#include "mgr_camera_jpegenc.h"
#if defined(SUPPORT_JPEGENC) && defined(SUPPORT_ROS2)
#include "mgr_camera_raw.h"
#endif
#include "camera_type.h"
#include "rtsps_push.h"
#include "vin_log.h"
#ifdef SUPPORT_SHOWIMG
#include <opencv2/opencv.hpp>
#include <X11/Xlib.h>
struct ImageData {
    int nChan;                  // 通道号（对应窗口）
    long llTimestamp;            // 时间戳（用于显示）
    long diff_ms;                 // 延迟（用于显示）
    cv::Mat imgRGB;             // 图像数据
};
#endif
#include "v4l2cam.hpp"
using namespace std;

class CCameraMgr
{
public:
    CCameraMgr(int dwPipeId, int dwVideoIndex, int dwWidth, int dwHeight, int dwFps, int format, int dwCamIdx = -1);
    ~CCameraMgr();
    bool Init();
    void Start();

    /* 相机接收图像回调并发布消息,这里可以拿到数据，进而去处理，比如编码，或者直接推流 */
    static void callbackImage(int nChan, struct timespec stTime, int nWidth, int nHeight, unsigned char *pData, int nDatalen, void *pUserData);

#ifdef SUPPORT_SHOWIMG
    bool doShowImage();
    bool SetNum(int dwNUm);//设置相机总数
#endif

#ifdef SUPPORT_JPEGENC
    friend void CALLBACK JpegEncCallBack(unsigned char *data, int datalen, void *userdata);
#endif

    TImageWrap m_stuImage; // 图像数据
    long m_llTimestamp;

private:
    bool creatHandle();   // 创建相机实例
    bool initHandle();    // 初始化相机
    void setCamPublish(); // 设置相机图片发布回调函数

private:
    std::mutex mtx;          // 互斥锁对象
    CV4l2Cam *m_pCameraBase; // 相机实例
    unsigned char *m_pRgbBuf; // 相机图片数据转化为rgb的buf
    unsigned char *m_pYuvBuf; // 相机图片原始yuv数据buf
    uint32_t m_dwHeight;
    uint32_t m_dwWidth;
    int m_nChan;
    int m_nFps;
    int m_nCamIdx;      // 相机序号（配置全部端口升序排名，0起；-1表示未知，退回用通道号）
    int m_dwFormat;
    int m_dwVideoIndex;
    long m_llFrame;
    long m_oldllTimestamp{0};

#ifdef SUPPORT_SHOWIMG
    unsigned char* m_pYuv420;//原始的YUV420数据
    int m_dwWinWidth;
    int m_dwWinHeight;
    int m_dwCamNum;//相机总数
public:
    ImageData m_ImageData;
    bool m_hasNewImage = false;      // 标记有新图
    std::mutex m_mutex;     // 互斥锁，保证线程安全
#endif

#ifdef SUPPORT_JPEGENC
    CMgrCameraJpegEnc *m_pCamerajpeg; // jpeg编码器
#if defined(SUPPORT_ROS2)
    CMgrCameraRaw *m_pCameraraw; // raw发布器（运行模式选 raw 时创建，jpeg句柄保持空）
#endif
#endif

#ifdef SUPPORT_RTSPS
    CVideoPush *m_pVideoPush;
#endif
};
