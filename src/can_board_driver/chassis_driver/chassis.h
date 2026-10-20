
#ifndef __CHASSIS_H__
#define __CHASSIS_H__
#include <stdint.h>
namespace drivers{
namespace canbus{
namespace chassis{

const int CAN_DATA_LENGTH = 8;

class ChassisCommand
{
public:
    //return 1 for correct; 0 for data errors
    int check_command(const uint8_t* const data, int len);
};

typedef struct _chassis_control{
    int a;
}ChassisControl;


}//namespace chassis
} //namespace canbus
} //namespace drivers
#endif