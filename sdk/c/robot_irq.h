#ifndef ROBOT_IRQ_H
#define ROBOT_IRQ_H

#include "robot_mmio.h"

/* Delivery invokes robot_irq_v1. Wake only changes the CPU power mode. */
static inline void robot_irq_set_enabled(uint32_t sources) {
    ROBOT_IRQ_ENABLE = sources;
}

static inline void robot_irq_set_wake_sources(uint32_t sources) {
    ROBOT_IRQ_WAKE = sources;
}

static inline uint32_t robot_irq_pending(void) {
    return ROBOT_IRQ_PENDING;
}

static inline void robot_irq_acknowledge(uint32_t sources) {
    ROBOT_IRQ_PENDING = sources;
}

#endif
