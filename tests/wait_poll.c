#include "robot_mmio.h"

// Fixed guest RAM address for the host benchmark to verify event delivery.
#define EVENTS (*(volatile uint32_t *)(uintptr_t)64u)

void robot_main_v1(void) {
    for (;;) {
        while (!(ROBOT_IRQ_PENDING & ROBOT_IRQ_TRANSFER)) {}
        ROBOT_IRQ_PENDING = ROBOT_IRQ_TRANSFER;
        ++EVENTS;
    }
}
