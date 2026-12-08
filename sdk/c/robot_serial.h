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
    ROBOT_IO_DATA_NACK
} robot_io_result;

static inline robot_io_result robot_uart_try_write(uint8_t byte) {
    if (ROBOT_SERIAL_STATUS & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    ROBOT_SERIAL_STATUS = ROBOT_SERIAL_REJECTED;
    ROBOT_UART_TX_DATA = byte;
    return ROBOT_SERIAL_STATUS & ROBOT_SERIAL_REJECTED ? ROBOT_IO_REJECTED : ROBOT_IO_OK;
}

static inline robot_io_result robot_uart_try_read(uint8_t *byte) {
    if (!byte) return ROBOT_IO_INVALID;
    const uint32_t status = ROBOT_SERIAL_STATUS;
    if (status & ROBOT_UART_RX_DMA_BUSY) return ROBOT_IO_BUSY;
    if (!(status & ROBOT_SERIAL_RX_READY)) return ROBOT_IO_WOULD_BLOCK;
    *byte = (uint8_t)ROBOT_UART_RX_DATA;
    return ROBOT_IO_OK;
}

static inline robot_io_result robot_uart_start_tx_dma(const void *data, uint32_t size) {
    if (!data || !size) return ROBOT_IO_INVALID;
    if (ROBOT_SERIAL_STATUS & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    ROBOT_SERIAL_STATUS = ROBOT_SERIAL_REJECTED;
    ROBOT_SERIAL_TX_ADDRESS = (uint32_t)(uintptr_t)data;
    ROBOT_SERIAL_TX_SIZE = size;
    atomic_signal_fence(memory_order_seq_cst);
    ROBOT_SERIAL_CONTROL = ROBOT_UART_START_TX_DMA;
    return ROBOT_SERIAL_STATUS & ROBOT_SERIAL_REJECTED ? ROBOT_IO_REJECTED : ROBOT_IO_OK;
}

static inline robot_io_result robot_uart_start_rx_dma(void *data, uint32_t size) {
    if (!data || !size) return ROBOT_IO_INVALID;
    if (ROBOT_SERIAL_STATUS & ROBOT_UART_RX_DMA_BUSY) return ROBOT_IO_BUSY;
    ROBOT_SERIAL_STATUS = ROBOT_SERIAL_REJECTED;
    ROBOT_SERIAL_RX_ADDRESS = (uint32_t)(uintptr_t)data;
    ROBOT_SERIAL_RX_SIZE = size;
    atomic_signal_fence(memory_order_seq_cst);
    ROBOT_SERIAL_CONTROL = ROBOT_UART_START_RX_DMA;
    return ROBOT_SERIAL_STATUS & ROBOT_SERIAL_REJECTED ? ROBOT_IO_REJECTED : ROBOT_IO_OK;
}

static inline uint32_t robot_uart_cancel_rx_dma(void) {
    ROBOT_SERIAL_CONTROL = ROBOT_UART_CANCEL_RX_DMA;
    atomic_signal_fence(memory_order_seq_cst);
    return ROBOT_SERIAL_RX_COUNT;
}

static inline uint32_t robot_serial_status(void) {
    const uint32_t status = ROBOT_SERIAL_STATUS;
    atomic_signal_fence(memory_order_seq_cst);
    return status;
}

static inline void robot_serial_ack(uint32_t status, uint32_t irq) {
    ROBOT_SERIAL_STATUS = status;
    robot_irq_acknowledge(irq);
}

/* A handler can acknowledge the IRQ while the main flow polls device status. */
static inline robot_io_result robot_uart_poll_tx(void) {
    const uint32_t status = robot_serial_status();
    if (status & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    return status & ROBOT_UART_TX_DONE ? ROBOT_IO_OK : ROBOT_IO_WOULD_BLOCK;
}

static inline robot_io_result robot_uart_poll_rx_dma(void) {
    const uint32_t status = robot_serial_status();
    if (status & ROBOT_UART_RX_DMA_BUSY) return ROBOT_IO_BUSY;
    return status & ROBOT_UART_RX_DMA_DONE ? ROBOT_IO_OK : ROBOT_IO_WOULD_BLOCK;
}

/* Send a DMA buffer and wait until the local controller has sent every byte. */
static inline robot_io_result robot_uart_send(const void *data, uint32_t size) {
    robot_io_result result = robot_uart_start_tx_dma(data, size);
    if (result != ROBOT_IO_OK) return result;
    do {
        result = robot_uart_poll_tx();
    } while (result == ROBOT_IO_BUSY);
    return result;
}

static inline robot_io_result robot_i2c_start(uint8_t address,
        const void *tx, uint32_t tx_size, void *rx, uint32_t rx_size) {
    if (address > 127 || (!tx_size && !rx_size) || (tx_size && !tx) || (rx_size && !rx))
        return ROBOT_IO_INVALID;
    if (ROBOT_SERIAL_STATUS & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    ROBOT_SERIAL_STATUS = ROBOT_SERIAL_REJECTED;
    ROBOT_I2C_ADDRESS = address;
    ROBOT_SERIAL_TX_ADDRESS = (uint32_t)(uintptr_t)tx;
    ROBOT_SERIAL_TX_SIZE = tx_size;
    ROBOT_SERIAL_RX_ADDRESS = (uint32_t)(uintptr_t)rx;
    ROBOT_SERIAL_RX_SIZE = rx_size;
    atomic_signal_fence(memory_order_seq_cst);
    ROBOT_SERIAL_CONTROL = ROBOT_I2C_START;
    return ROBOT_SERIAL_STATUS & ROBOT_SERIAL_REJECTED ? ROBOT_IO_REJECTED : ROBOT_IO_OK;
}

static inline robot_io_result robot_i2c_poll(void) {
    const uint32_t status = ROBOT_SERIAL_STATUS;
    if (status & ROBOT_SERIAL_TX_BUSY) return ROBOT_IO_BUSY;
    if (!(status & ROBOT_I2C_DONE)) return ROBOT_IO_WOULD_BLOCK;
    const uint32_t result = ROBOT_I2C_RESULT;
    atomic_signal_fence(memory_order_seq_cst);
    if (result == ROBOT_I2C_OK) return ROBOT_IO_OK;
    if (result == ROBOT_I2C_ADDRESS_NACK) return ROBOT_IO_ADDRESS_NACK;
    if (result == ROBOT_I2C_DATA_NACK) return ROBOT_IO_DATA_NACK;
    return ROBOT_IO_REJECTED;
}

static inline robot_io_result robot_i2c_transfer(uint8_t address,
        const void *tx, uint32_t tx_size, void *rx, uint32_t rx_size) {
    robot_io_result result = robot_i2c_start(address, tx, tx_size, rx, rx_size);
    if (result != ROBOT_IO_OK) return result;
    do {
        result = robot_i2c_poll();
    } while (result == ROBOT_IO_BUSY);
    return result;
}

static inline robot_io_result robot_i2c_read_registers(uint8_t address, uint8_t reg,
        void *data, uint32_t size) {
    if (!data || !size) return ROBOT_IO_INVALID;
    return robot_i2c_transfer(address, &reg, 1, data, size);
}

#endif
