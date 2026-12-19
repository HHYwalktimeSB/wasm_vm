#include "robot_sensors.h"

void robot_main_v1(void) {
    const uint8_t message[] = {0x51, 0xa7};
    uint8_t reply[sizeof(message)];
    const uint8_t reg = 0;
    uint8_t data;

    if (robot_uart_start_rx_dma_on(1, reply, sizeof(reply)) != ROBOT_IO_OK ||
        robot_uart_start_tx_dma_on(1, message, sizeof(message)) != ROBOT_IO_OK ||
        robot_i2c_start_on(2, ROBOT_SENSOR_RANGE_ADDRESS, &reg, 1, &data, 1) != ROBOT_IO_OK ||
        robot_uart_poll_tx_on(1) != ROBOT_IO_BUSY ||
        robot_i2c_poll_on(2) != ROBOT_IO_BUSY)
        __builtin_trap();

    robot_io_result result;
    do {
        result = robot_i2c_poll_on(2);
    } while (result == ROBOT_IO_BUSY);
    if (result != ROBOT_IO_OK || data != ROBOT_SENSOR_VERSION)
        __builtin_trap();

    robot_range_sample sample;
    if (robot_range_read_on(2, ROBOT_SENSOR_RANGE_ADDRESS, &sample) != ROBOT_IO_OK ||
        sample.sequence != 1 || sample.distance_mm != 1325 ||
        robot_range_read(ROBOT_SENSOR_RANGE_ADDRESS, &sample) != ROBOT_IO_OK ||
        sample.sequence != 1 || sample.distance_mm != 875)
        __builtin_trap();

    const uint8_t trigger[] = {0, 42};
    if (robot_i2c_transfer_on(2, 0x21, trigger, sizeof(trigger), 0, 0) != ROBOT_IO_OK)
        __builtin_trap();
    do {
        result = robot_uart_poll_rx_dma_on(1);
    } while (result == ROBOT_IO_BUSY);
    if (result != ROBOT_IO_OK || reply[0] != message[0] || reply[1] != message[1])
        __builtin_trap();

    const uint32_t uart_irq = ROBOT_CONTROLLER_IRQ(1, ROBOT_IRQ_UART_DMA | ROBOT_IRQ_UART_TX);
    const uint32_t i2c_irq = ROBOT_CONTROLLER_IRQ(2, ROBOT_IRQ_I2C);
    if ((ROBOT_IRQ_PENDING & (uart_irq | i2c_irq | ROBOT_IRQ_I2C)) !=
        (uart_irq | i2c_irq | ROBOT_IRQ_I2C))
        __builtin_trap();
    robot_serial_ack_on(2, ROBOT_I2C_DONE, ROBOT_IRQ_I2C);
    if ((ROBOT_IRQ_PENDING & (uart_irq | i2c_irq)) != uart_irq ||
        !(robot_serial_status() & ROBOT_I2C_DONE))
        __builtin_trap();
    ROBOT_CONTROLLER_REG32(1, ROBOT_SERIAL_CONTROL_OFFSET) = ROBOT_SERIAL_RESET;
    if (ROBOT_IRQ_PENDING != ROBOT_IRQ_I2C)
        __builtin_trap();
}
