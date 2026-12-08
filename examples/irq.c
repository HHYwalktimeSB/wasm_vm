#include "robot_serial.h"

static volatile uint32_t in_handler, seen;

void robot_irq_v1(uint32_t pending) {
    if (in_handler) __builtin_trap();
    in_handler = 1;
    robot_irq_acknowledge(pending);
    if (pending == ROBOT_IRQ_UART_DMA) {
        /* Test fixture only. Hold the handler open to verify non-nesting. */
        while (!(robot_irq_pending() & ROBOT_IRQ_UART_RX)) {}
        if (seen) __builtin_trap();
        seen = 1;
    } else if (pending == ROBOT_IRQ_UART_RX) {
        uint8_t byte;
        if (seen != 1 || robot_uart_try_read(&byte) != ROBOT_IO_OK || byte != 43)
            __builtin_trap();
        seen = 2;
    } else {
        __builtin_trap();
    }
    in_handler = 0;
}

void robot_main_v1(void) {
    robot_irq_set_enabled(ROBOT_IRQ_UART_DMA | ROBOT_IRQ_UART_RX);
    while (seen != 2) {}
}
