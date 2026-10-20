#ifndef __CANBUS_DEVICE_H__
#define __CANBUS_DEVICE_H__
#include <string>
#include <memory>



class CanbusDevice
{
public:
    explicit CanbusDevice(const char* dev_name);
    int Init();
    ~CanbusDevice();
    
public:
    int Read(unsigned char *data, int& len, int& msg_id);
    int Write(const unsigned char *data, int len, int msg_id);
    std::string GetDevName();
private:
    std::string m_can_dev_name;
    int m_can_fd;
};


#endif