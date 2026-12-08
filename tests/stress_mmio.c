#include "robot_mmio.h"

void robot_main_v1(void) {
    for (;;) {
        // Exercise device dispatch on every iteration without yielding or sleeping.
        const uint32_t pending = ROBOT_IRQ_PENDING;
        const uint32_t time = ROBOT_RTC_LOW ^ ROBOT_RTC_HIGH;
        ROBOT_IRQ_PENDING = pending;
        ROBOT_IRQ_WAKE = time;
        ROBOT_REG32(0x30u) = ROBOT_REG32(0x30u) ^ time; // GPIO register
    }
}
