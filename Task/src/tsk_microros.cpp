#include "tsk_microros.h"
#include "mid_microros.hpp"

namespace {
// Construct before scheduling: this project disables thread-safe local statics.
MicroROS service;
}

MicroROS &gsrlMicroROS()
{
    return service;
}

extern "C" void microROS_main(void *argument)
{
    (void)argument;
    service.run();
    vTaskDelete(nullptr);
}
