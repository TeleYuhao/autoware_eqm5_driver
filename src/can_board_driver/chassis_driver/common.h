#ifndef __CAN_PARSE_COMMON_H__
#define __CAN_PARSE_COMMON_H__
#include <stdint.h>
namespace drivers{
namespace canbus{

//return 1 for success; 0 for fail;
int CheckSum(const uint8_t* const data, int len);

void dump_buf(const void* buf, int len);

} //namespace canbus
} //namespace drivers
#endif