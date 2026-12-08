#include "robot_serial.h"

static volatile uint32_t received;

void robot_irq_v1(uint32_t pending) {
    robot_irq_acknowledge(pending);
    if (pending & ROBOT_IRQ_UART_DMA) received = 1;
}

void robot_main_v1(void) {
    const uint8_t message[] = {7, 42, 90};
    uint8_t reply[sizeof(message)];

    /* Both robots run this program. Arm reception before sending. */
    robot_irq_set_enabled(ROBOT_IRQ_UART_DMA);
    if (robot_uart_start_rx_dma(reply, sizeof(reply)) != ROBOT_IO_OK)
        __builtin_trap();
    if (robot_uart_send(message, sizeof(message)) != ROBOT_IO_OK)
        __builtin_trap();
    if (robot_uart_try_write(51) != ROBOT_IO_OK) __builtin_trap();

    while (!received) {}
    if (robot_uart_poll_rx_dma() != ROBOT_IO_OK) __builtin_trap();
    for (uint32_t i = 0; i < sizeof(message); ++i) {
        if (reply[i] != message[i]) __builtin_trap();
    }
    robot_irq_set_enabled(0);
    robot_serial_ack(ROBOT_UART_RX_DMA_DONE, 0);

    /* Bytes beyond the DMA buffer are received through the UART FIFO. */
    uint8_t tail;
    robot_io_result result;
    do {
        result = robot_uart_try_read(&tail);
    } while (result == ROBOT_IO_WOULD_BLOCK);
    if (result != ROBOT_IO_OK || tail != 51) __builtin_trap();
}
