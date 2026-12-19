#ifndef ROBOT_SERIAL_H
#define ROBOT_SERIAL_H

#include "robot_irq.h"
#include <stdatomic.h>

typedef enum {
    ROBOT_IO_OK = 0,
    ROBOT_IO_BUSY,
    ROBOT_IO_WOULD_BLOCK,
    ROBOT_IO_INVALID,
    ROBOT_IO_REJECTED,
    ROBOT_IO_ADDRESS_NACK,
    ROBOT_IO_DATA_NACK,
    ROBOT_IO_DEVICE_BUSY
} robot_io_result;

static inline robot_io_result robot_uart_try_write_on(uint32_t slot, uint8_t byte) {
    if (ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) = ROBOT_SERIAL_REJECTED;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_UART_TX_DATA_OFFSET) = byte;
    return ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) & ROBOT_SERIAL_REJECTED ? ROBOT_IO_REJECTED : ROBOT_IO_OK;
}

static inline robot_io_result robot_uart_try_write(uint8_t byte) {
    return robot_uart_try_write_on(0, byte);
}

static inline robot_io_result robot_uart_try_read_on(uint32_t slot, uint8_t *byte) {
    if (!byte) return ROBOT_IO_INVALID;
    const uint32_t status = ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET);
    if (status & ROBOT_UART_RX_DMA_BUSY) return ROBOT_IO_BUSY;
    if (!(status & ROBOT_SERIAL_RX_READY)) return ROBOT_IO_WOULD_BLOCK;
    *byte = (uint8_t)ROBOT_CONTROLLER_REG32(slot, ROBOT_UART_RX_DATA_OFFSET);
    return ROBOT_IO_OK;
}

static inline robot_io_result robot_uart_try_read(uint8_t *byte) {
    return robot_uart_try_read_on(0, byte);
}

static inline robot_io_result robot_uart_start_tx_dma_on(uint32_t slot, const void *data, uint32_t size) {
    if (!data || !size) return ROBOT_IO_INVALID;
    if (ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) = ROBOT_SERIAL_REJECTED;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_TX_ADDRESS_OFFSET) = (uint32_t)(uintptr_t)data;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_TX_SIZE_OFFSET) = size;
    atomic_signal_fence(memory_order_seq_cst);
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_CONTROL_OFFSET) = ROBOT_UART_START_TX_DMA;
    return ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) & ROBOT_SERIAL_REJECTED ? ROBOT_IO_REJECTED : ROBOT_IO_OK;
}

static inline robot_io_result robot_uart_start_tx_dma(const void *data, uint32_t size) {
    return robot_uart_start_tx_dma_on(0, data, size);
}

static inline robot_io_result robot_uart_start_rx_dma_on(uint32_t slot, void *data, uint32_t size) {
    if (!data || !size) return ROBOT_IO_INVALID;
    if (ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) & ROBOT_UART_RX_DMA_BUSY) return ROBOT_IO_BUSY;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) = ROBOT_SERIAL_REJECTED;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_RX_ADDRESS_OFFSET) = (uint32_t)(uintptr_t)data;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_RX_SIZE_OFFSET) = size;
    atomic_signal_fence(memory_order_seq_cst);
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_CONTROL_OFFSET) = ROBOT_UART_START_RX_DMA;
    return ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) & ROBOT_SERIAL_REJECTED ? ROBOT_IO_REJECTED : ROBOT_IO_OK;
}

static inline robot_io_result robot_uart_start_rx_dma(void *data, uint32_t size) {
    return robot_uart_start_rx_dma_on(0, data, size);
}

static inline uint32_t robot_uart_cancel_rx_dma_on(uint32_t slot) {
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_CONTROL_OFFSET) = ROBOT_UART_CANCEL_RX_DMA;
    atomic_signal_fence(memory_order_seq_cst);
    return ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_RX_COUNT_OFFSET);
}

static inline uint32_t robot_uart_cancel_rx_dma(void) {
    return robot_uart_cancel_rx_dma_on(0);
}

static inline uint32_t robot_serial_status_on(uint32_t slot) {
    const uint32_t status = ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET);
    atomic_signal_fence(memory_order_seq_cst);
    return status;
}

static inline uint32_t robot_serial_status(void) {
    return robot_serial_status_on(0);
}

static inline void robot_serial_ack_on(uint32_t slot, uint32_t status, uint32_t irq) {
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) = status;
    robot_irq_acknowledge(ROBOT_CONTROLLER_IRQ(slot, irq));
}

static inline void robot_serial_ack(uint32_t status, uint32_t irq) {
    robot_serial_ack_on(0, status, irq);
}

/* A handler can acknowledge the IRQ while the main flow polls device status. */
static inline robot_io_result robot_uart_poll_tx_on(uint32_t slot) {
    const uint32_t status = robot_serial_status_on(slot);
    if (status & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    return status & ROBOT_UART_TX_DONE ? ROBOT_IO_OK : ROBOT_IO_WOULD_BLOCK;
}

static inline robot_io_result robot_uart_poll_tx(void) {
    return robot_uart_poll_tx_on(0);
}

static inline robot_io_result robot_uart_poll_rx_dma_on(uint32_t slot) {
    const uint32_t status = robot_serial_status_on(slot);
    if (status & ROBOT_UART_RX_DMA_BUSY) return ROBOT_IO_BUSY;
    return status & ROBOT_UART_RX_DMA_DONE ? ROBOT_IO_OK : ROBOT_IO_WOULD_BLOCK;
}

static inline robot_io_result robot_uart_poll_rx_dma(void) {
    return robot_uart_poll_rx_dma_on(0);
}

/* Send a DMA buffer and wait until the local controller has sent every byte. */
static inline robot_io_result robot_uart_send_on(uint32_t slot, const void *data, uint32_t size) {
    robot_io_result result = robot_uart_start_tx_dma_on(slot, data, size);
    if (result != ROBOT_IO_OK) return result;
    do {
        result = robot_uart_poll_tx_on(slot);
    } while (result == ROBOT_IO_BUSY);
    return result;
}

static inline robot_io_result robot_uart_send(const void *data, uint32_t size) {
    return robot_uart_send_on(0, data, size);
}

static inline robot_io_result robot_i2c_start_on(uint32_t slot, uint8_t address,
        const void *tx, uint32_t tx_size, void *rx, uint32_t rx_size) {
    if (address > 127 || (!tx_size && !rx_size) || (tx_size && !tx) || (rx_size && !rx))
        return ROBOT_IO_INVALID;
    if (ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) = ROBOT_SERIAL_REJECTED;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_I2C_ADDRESS_OFFSET) = address;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_TX_ADDRESS_OFFSET) = (uint32_t)(uintptr_t)tx;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_TX_SIZE_OFFSET) = tx_size;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_RX_ADDRESS_OFFSET) = (uint32_t)(uintptr_t)rx;
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_RX_SIZE_OFFSET) = rx_size;
    atomic_signal_fence(memory_order_seq_cst);
    ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_CONTROL_OFFSET) = ROBOT_I2C_START;
    return ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET) & ROBOT_SERIAL_REJECTED ? ROBOT_IO_REJECTED : ROBOT_IO_OK;
}

static inline robot_io_result robot_i2c_start(uint8_t address,
        const void *tx, uint32_t tx_size, void *rx, uint32_t rx_size) {
    return robot_i2c_start_on(0, address, tx, tx_size, rx, rx_size);
}

static inline robot_io_result robot_i2c_poll_on(uint32_t slot) {
    const uint32_t status = ROBOT_CONTROLLER_REG32(slot, ROBOT_SERIAL_STATUS_OFFSET);
    if (status & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    if (!(status & ROBOT_I2C_DONE)) return ROBOT_IO_WOULD_BLOCK;
    const uint32_t result = ROBOT_CONTROLLER_REG32(slot, ROBOT_I2C_RESULT_OFFSET);
    atomic_signal_fence(memory_order_seq_cst);
    if (result == ROBOT_I2C_OK) return ROBOT_IO_OK;
    if (result == ROBOT_I2C_ADDRESS_NACK) return ROBOT_IO_ADDRESS_NACK;
    if (result == ROBOT_I2C_DEVICE_BUSY) return ROBOT_IO_DEVICE_BUSY;
    if (result == ROBOT_I2C_DATA_NACK) return ROBOT_IO_DATA_NACK;
    return ROBOT_IO_REJECTED;
}

static inline robot_io_result robot_i2c_poll(void) {
    return robot_i2c_poll_on(0);
}

static inline robot_io_result robot_i2c_transfer_on(uint32_t slot, uint8_t address,
        const void *tx, uint32_t tx_size, void *rx, uint32_t rx_size) {
    robot_io_result result = robot_i2c_start_on(slot, address, tx, tx_size, rx, rx_size);
    if (result != ROBOT_IO_OK) return result;
    do {
        result = robot_i2c_poll_on(slot);
    } while (result == ROBOT_IO_BUSY);
    return result;
}

static inline robot_io_result robot_i2c_transfer(uint8_t address,
        const void *tx, uint32_t tx_size, void *rx, uint32_t rx_size) {
    return robot_i2c_transfer_on(0, address, tx, tx_size, rx, rx_size);
}

static inline robot_io_result robot_i2c_read_registers_on(uint32_t slot, uint8_t address, uint8_t reg,
        void *data, uint32_t size) {
    if (!data || !size) return ROBOT_IO_INVALID;
    return robot_i2c_transfer_on(slot, address, &reg, 1, data, size);
}

static inline robot_io_result robot_i2c_read_registers(uint8_t address, uint8_t reg,
        void *data, uint32_t size) {
    return robot_i2c_read_registers_on(0, address, reg, data, size);
}

#endif
