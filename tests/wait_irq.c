#include "robot_mmio.h"

#define EVENTS (*(volatile uint32_t *)(uintptr_t)64u)
#define POWER_SLEEP 2u

void robot_irq_v1(uint32_t pending) {
    ROBOT_IRQ_PENDING = pending;
    ++EVENTS;
    ROBOT_POWER = POWER_SLEEP;
}

void robot_main_v1(void) {
    ROBOT_IRQ_WAKE = ROBOT_IRQ_TRANSFER;
    ROBOT_IRQ_ENABLE = ROBOT_IRQ_TRANSFER;
    ROBOT_POWER = POWER_SLEEP;
    for (;;) {
        __asm__ volatile("");
    }
}
