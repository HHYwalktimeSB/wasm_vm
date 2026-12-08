#include "robot_mmio.h"

static volatile uint32_t command = 42;

void robot_main_v1(void) {
    ROBOT_TARGET = 7;
    ROBOT_COMMAND = command;
    uint32_t status;
    do {
        status = ROBOT_STATUS;
    } while (status == ROBOT_COMMAND_BUSY);
    if (status != ROBOT_COMMAND_COMPLETE || ROBOT_RESPONSE != (42u ^ 0xa5u))
        __builtin_trap();
}

