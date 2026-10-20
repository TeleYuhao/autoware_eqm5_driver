#include "common.h"
#include <stdio.h>
namespace drivers{
namespace canbus{
int CheckSum(const uint8_t* const data, int len)
{
    if (data == nullptr || len <= 0)
    {
        return 0;
    }
    uint8_t check_sum = 0;
    for (int i = 1; i < len; i++)
    {
        check_sum ^= data[i];
    }
    if (data[0] == check_sum)
    {
       return 1;
    }
    else
    {
        return 0;
    }
}

void dump_buf(const void* buf, int len)
{
    unsigned char *tmp = (unsigned char *)buf;
    printf("buf: %p , len: %d\n", tmp, len);
    for (int i = 0; i < len; i++) 
    {
        if (i != 0 && i % 16 == 0)
            printf("\n");
        printf("%02x ", tmp[i]);
    }
    printf("\n");
}
} //namespace canbus
} //namespace drivers