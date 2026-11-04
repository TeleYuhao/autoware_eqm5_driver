#include "../inc/mgr_camera.h"
#define SKIP_NUM 4  // 跳帧显示参数，每SKIP_NUM帧显示一帧

/**
 * @brief 相机管理器构造函数
 * @param dwPipeId 管道ID（对应相机设备）
 * @param dwVideoIndex 视频设备索引
 * @param dwWidth 图像宽度
 * @param dwHeight 图像高度
 * @param dwFps 帧率
 * @param format 图像格式（如RAW、YUYV等）
 * @param dwCamIdx 相机序号（配置全部端口升序排名，0起；-1表示未知）
 */
CCameraMgr::CCameraMgr(int dwPipeId, int dwVideoIndex, int dwWidth, int dwHeight, int dwFps, int format, int dwCamIdx)
{
    m_nChan = dwPipeId;                // 通道ID
    m_dwVideoIndex = dwVideoIndex;     // 视频设备索引
    m_dwWidth = dwWidth;               // 图像宽度
    m_dwHeight = dwHeight;             // 图像高度
    m_nFps = dwFps;                    // 帧率
    m_dwFormat = format;               // 图像格式
    m_nCamIdx = dwCamIdx;              // 相机序号（用于ROS话题/内参编号）
    m_pCameraBase = NULL;              // 基础相机操作句柄
    m_llTimestamp = 0;                 // 时间戳记录
    m_llFrame = 0;                     // 帧计数器

#ifdef SUPPORT_JPEGENC
    m_pCamerajpeg = NULL;              // JPEG编码句柄
#if defined(SUPPORT_ROS2)
    m_pCameraraw = NULL;               // raw发布句柄（运行模式选 raw 时创建）
#endif
#endif

#ifdef SUPPORT_RTSPS
    m_pVideoPush = NULL;               // RTSP推流句柄
    memset(&m_stuImage, 0, sizeof(m_stuImage));  // 图像数据结构初始化
#endif
}

/**
 * @brief 相机管理器析构函数
 */
CCameraMgr::~CCameraMgr()
{
}

/**
 * @brief 初始化相机管理器
 * @return 初始化成功返回true
 */
bool CCameraMgr::Init()
{
    creatHandle();     // 创建各类句柄
    initHandle();      // 初始化句柄
    return true;
}

/**
 * @brief 开始相机数据采集
 */
void CCameraMgr::Start()
{
    m_pCameraBase->StartAcquire();  // 调用基础相机接口开始采集
}

/**
 * @brief 创建各类功能句柄
 * @return 创建成功返回true
 */
bool CCameraMgr::creatHandle()
{
    /* 创建取图句柄 最基础的功能：取图 */
    m_pCameraBase = new CV4l2Cam(m_nChan, m_dwVideoIndex, m_dwWidth, m_dwHeight, m_nFps, m_dwFormat);
    if (m_pCameraBase == nullptr)
    {
        debug_err("creatHandle failed, /dev/video%d\n", m_nChan);
        return false;
    }

#ifdef SUPPORT_JPEGENC
    /* 发布句柄：raw(rgb8直喂) 或 jpeg(压缩/录包)，运行模式来自命令行第3参 */
    extern int pub_fps_cap;
#if defined(SUPPORT_ROS2)
    extern int pub_use_raw;            // 0=jpeg(缺省) 1=raw
    if (pub_use_raw)
    {
        m_pCameraraw = new CMgrCameraRaw(m_nChan, m_dwWidth, m_dwHeight, pub_fps_cap, m_nCamIdx);
        if (m_pCameraraw == nullptr)
        {
            debug_err("creatHandle failed, /dev/video%d\n", m_nChan);
            return false;
        }
    }
    else
#endif
    {
        m_pCamerajpeg = new CMgrCameraJpegEnc(m_nChan, m_dwWidth, m_dwHeight, 75, pub_fps_cap, m_nCamIdx);  // 压缩质量75%
        if (m_pCamerajpeg == nullptr)
        {
            debug_err("creatHandle failed, /dev/video%d\n", m_nChan);
            return false;
        }
    }
#endif

#ifdef SUPPORT_RTSPS
    /*  创建推流句柄： 封包，编码，推流*/
    m_pVideoPush = new CVideoPush(m_nChan, m_dwWidth, m_dwHeight, m_nFps);
    m_pVideoPush->Init();  // 初始化推流模块
#endif

    return true;
}

/**
 * @brief 初始化各类句柄
 * @return 初始化成功返回true
 */
bool CCameraMgr::initHandle()
{
    m_pCameraBase->Init();  // 初始化基础相机句柄
    setCamPublish();        // 设置相机数据回调

#ifdef SUPPORT_JPEGENC
#if defined(SUPPORT_ROS2)
    if (m_pCameraraw) m_pCameraraw->Init();  // raw发布链（建发布者+启动发布线程）
#endif
    if (m_pCamerajpeg) m_pCamerajpeg->Init();  // 初始化JPEG编码器
#endif

#ifdef SUPPORT_SHOWIMG
    //获取显示窗口分辨率
    Display* display = XOpenDisplay(nullptr);
    Screen* screen = DefaultScreenOfDisplay(display);
    m_dwWinWidth = WidthOfScreen(screen);   // 屏幕宽度
    m_dwWinHeight = HeightOfScreen(screen); // 屏幕高度
    XCloseDisplay(display);
    
    // 初始化 XCB 线程支持,程序是多线程的，所以调用 XInitThreads 函数来初始化 XCB 线程支持
    XInitThreads();
#endif

    return true;
}

/**
 * @brief 设置相机数据回调函数
 */
void CCameraMgr::setCamPublish()
{
    m_pCameraBase->SetDataCallback(CCameraMgr::callbackImage, this);  // 设置图像回调函数
}

#ifdef SUPPORT_SHOWIMG
/**
 * @brief 设置相机数量（用于多窗口布局）
 * @param dwNUm 相机总数
 * @return 设置成功返回true
 */
bool CCameraMgr::SetNum(int dwNUm)
{
    m_dwCamNum = dwNUm;  // 记录相机总数
    return true;
}

/**
 * @brief 显示图像（支持多窗口排列）
 * @param nChan 通道号
 * @param llTimestamp 时间戳
 * @param dwDiff 帧间隔时间
 * @param nWidth 图像宽度
 * @param nHeight 图像高度
 * @param pData 图像数据
 * @param nDatalen 数据长度
 * @return 显示成功返回true
 */
bool CCameraMgr::doShowImage()
{
    struct timeval tv1, tv2, tv3, tv4, tv5;
    gettimeofday(&tv1, NULL);  // 记录开始时间

    int NUM_OF_BOX_GRID = 3;   // 默认为3×3网格显示
    if(m_dwCamNum > 9)
    {
        NUM_OF_BOX_GRID = 4;   // 超过9个相机时使用4×4网格
    }

    std::lock_guard<std::mutex> lock(m_mutex);  // 加锁，避免数据竞争
    
    std::string windowname = std::string("chan:") + std::to_string(m_ImageData.nChan);  // 窗口名称
    cv::namedWindow(windowname.c_str(), cv::WINDOW_NORMAL);  // 创建可调整大小的窗口
    
    // 窗口大小设置为 m_dwWinWidth / NUM_OF_BOX_GRID -10 * m_dwWinHeight / NUM_OF_BOX_GRID -10 ,增加了窗口间的间隔
    cv::resizeWindow(windowname.c_str(), m_dwWinWidth / NUM_OF_BOX_GRID - 20, m_dwWinHeight / NUM_OF_BOX_GRID - 10);

    // 移动窗口到指定位置（dwWindowX, dwWindowY）
    int dwRow = m_ImageData.nChan % NUM_OF_BOX_GRID;    // 窗口属于第几行
    int dwColumn = m_ImageData.nChan / NUM_OF_BOX_GRID; // 窗口属于第几列
    int dwWindowX = dwRow * m_dwWinWidth / NUM_OF_BOX_GRID;
    int dwWindowY = dwColumn * m_dwWinHeight / NUM_OF_BOX_GRID;
    
    // 偏移是为了不重叠
    cv::moveWindow(windowname.c_str(), dwWindowX + m_dwWinWidth / 40, dwWindowY + m_dwWinHeight / 40);
    
    // cv::Mat imgRGB;  // RGB格式图像
    gettimeofday(&tv2, NULL);

    // 将 pData YUV422数据转化为CV能处理的格式
    // cv::Mat imgYUV(nHeight, nWidth, CV_8UC2, pData);
    gettimeofday(&tv3, NULL);
    
    // 将 YUV422 数据转换为 RGB 格式
    // cv::cvtColor(imgYUV, imgRGB, cv::COLOR_YUV2BGR_YUYV);
    gettimeofday(&tv4, NULL);

    // 设置文本格式与位置，并绘制时间戳文本
    std::string text = "tm:" + std::to_string(m_ImageData.llTimestamp) + ",diff:" + std::to_string(m_ImageData.diff_ms)+"ms";
    cv::Scalar textColor(255, 255, 255); // 文本颜色 RGB
    int fontSize = 4;
    int fontThickness = 3;
    int fontFace = cv::FONT_HERSHEY_SIMPLEX;
    cv::Size textSize = cv::getTextSize(text, fontFace, fontSize, fontThickness, nullptr);
    cv::Point textPosition((m_ImageData.imgRGB.cols - textSize.width) / 2, textSize.height);
    cv::putText(m_ImageData.imgRGB, text, textPosition, fontFace, fontSize, textColor, fontThickness);
    cv::imshow(windowname.c_str(), m_ImageData.imgRGB);  // 显示 RGB 图像
    cv::waitKey(1);  // 1ms 等待更新UI，如果没有此等待无法显示图片
    gettimeofday(&tv5, NULL);

    // 性能统计（当前注释掉）
    long diffms1 = (tv2.tv_sec * 1000 + tv2.tv_usec / 1000) - (tv1.tv_sec * 1000 + tv1.tv_usec / 1000);
    long diffms2 = (tv3.tv_sec * 1000 + tv3.tv_usec / 1000) - (tv2.tv_sec * 1000 + tv2.tv_usec / 1000);
    long diffms3 = (tv4.tv_sec * 1000 + tv4.tv_usec / 1000) - (tv3.tv_sec * 1000 + tv3.tv_usec / 1000);
    long diffms4 = (tv5.tv_sec * 1000 + tv5.tv_usec / 1000) - (tv4.tv_sec * 1000 + tv4.tv_usec / 1000);
    long diffms = (tv5.tv_sec * 1000 + tv5.tv_usec / 1000) - (tv1.tv_sec * 1000 + tv1.tv_usec / 1000);
    // debug_dbg("diff time1:%ldms,diff time2:%ldms,diff time3:%ldms,diff time4:%ldms，alltime:%ldms\n", diffms1, diffms2, diffms3, diffms4, diffms);
    m_hasNewImage = false; // 重置标志位

    return true;
}
#endif

/**
 * @brief 图像数据回调函数（静态成员函数）
 * @param nChan 通道号
 * @param stTime 时间戳
 * @param nWidth 图像宽度
 * @param nHeight 图像高度
 * @param pData 图像数据
 * @param nDatalen 数据长度
 * @param pUserData 用户数据指针（指向CCameraMgr实例）
 */
void CCameraMgr::callbackImage(int nChan, struct timespec stTime, int nWidth, int nHeight, unsigned char *pData, int nDatalen, void *pUserData)
{
    CCameraMgr *pCamMgr = (CCameraMgr *)pUserData;  // 获取相机管理器实例
    if (pCamMgr == NULL)
    {
        return;
    }
    
    /* 打印基础信息 */
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    struct timespec stv;
    stv.tv_sec = tv.tv_sec;
    stv.tv_nsec = tv.tv_usec * 1000;
    
    // rtcpu时间戳（毫秒）
    long llTimestamp = stTime.tv_sec * 1000 + stTime.tv_nsec / 1000000; 

    // sys上下两帧帧间隔（毫秒）
    long llsysDiff = stv.tv_sec * 1000 + stv.tv_nsec / 1000000 - pCamMgr->m_oldllTimestamp;
    pCamMgr->m_oldllTimestamp = stv.tv_sec * 1000 + stv.tv_nsec / 1000000;

    // rtcpu上下两帧帧间隔（毫秒）
    long dwDiff = llTimestamp - pCamMgr->m_llTimestamp;
    pCamMgr->m_llTimestamp = stTime.tv_sec * 1000 + stTime.tv_nsec / 1000000;
    
    // 当前系统时间-rtcpu时间（延迟）
    long diff_ms = stv.tv_sec * 1000 + stv.tv_nsec / 1000000 - llTimestamp;
    
    debug_info("[chan:%d]: frametime:%ld.%09ld,systime:%ld.%09ld,delay:%ldms interval:%ldms,llsysDiff:%ldms\n",
               nChan, stTime.tv_sec, stTime.tv_nsec, stv.tv_sec, stv.tv_nsec, diff_ms, dwDiff, llsysDiff);
    pCamMgr->m_llFrame++;  // 帧计数器递增

#ifdef SUPPORT_SHOWIMG
    // 抽 SKIP_NUM 帧显示
    if ((pCamMgr->m_llFrame % SKIP_NUM) == 0)
    {
        cv::Mat imgYUV(nHeight, nWidth, CV_8UC2, pData);  // 输入 YUY2 数据
        cv::Mat imgBGR_temp;
        cv::cvtColor(imgYUV, imgBGR_temp, cv::COLOR_YUV2BGR_YUYV);  // 转成 OpenCV 支持的 BGR 格式
        std::lock_guard<std::mutex> lock(pCamMgr->m_mutex);  // 加锁，避免数据竞争
        pCamMgr->m_ImageData.nChan = nChan;
        pCamMgr->m_ImageData.llTimestamp = llTimestamp;
        pCamMgr->m_ImageData.diff_ms = diff_ms;
        pCamMgr->m_ImageData.imgRGB = imgBGR_temp.clone();
        pCamMgr->m_hasNewImage = true;
    }
#endif

#ifdef SUPPORT_RTSPS
    // 准备推流数据
    pCamMgr->m_stuImage.imgHead.wWidth = nWidth;
    pCamMgr->m_stuImage.imgHead.wHeight = nHeight;
    pCamMgr->m_stuImage.imgHead.dwDataLength = 3 * nWidth * nHeight / 2;  // YUV420数据长度
    pCamMgr->m_stuImage.imgHead.dwTimestampSec = (unsigned int)stTime.tv_sec;
    pCamMgr->m_stuImage.imgHead.dwTimestampNsec = (unsigned int)stTime.tv_nsec;
    
    // YUY2转I420（YUV420格式）
    libyuv::YUY2ToI420((uint8_t *)pData, 2 * nWidth,
                       pCamMgr->m_stuImage.image, nWidth,
                       pCamMgr->m_stuImage.image + nWidth * nHeight, nWidth / 2,
                       pCamMgr->m_stuImage.image + 5 * nWidth * nHeight / 4, nWidth / 2, nWidth, nHeight);
    
    // 送给推流服务
    pCamMgr->m_pVideoPush->InputData(&pCamMgr->m_stuImage.imgHead);
#endif

#ifdef SUPPORT_JPEGENC
    /* 送入发布链（raw: 限流+I420拷贝入池，发布线程转换发布；jpeg: 送硬件编码） */
    if (pCamMgr->m_pCamerajpeg)
    {
        pCamMgr->m_pCamerajpeg->Save(nChan, stTime, nWidth, nHeight, pData, nDatalen);
    }
#if defined(SUPPORT_ROS2)
    if (pCamMgr->m_pCameraraw)
    {
        pCamMgr->m_pCameraraw->Save(nChan, stTime, nWidth, nHeight, pData, nDatalen);
    }
#endif
#endif

    return;
}