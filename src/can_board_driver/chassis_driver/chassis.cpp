
#include "chassis.h"
#include "common.h"

namespace drivers{
namespace canbus{
namespace chassis{

int ChassisCommand::check_command(const uint8_t* const data, int len)
{
    return drivers::canbus::CheckSum(data, len);
}

}//namespace chassis
} //namespace canbus
} //namespace drivers
