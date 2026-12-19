#ifndef ROBOT_RADIO_H
#define ROBOT_RADIO_H

#include "robot_serial.h"

enum {
    ROBOT_RADIO_DRIVE = 1,
    ROBOT_RADIO_TELEMETRY = 2,
    ROBOT_RADIO_BODY_SIZE = 10,
    ROBOT_RADIO_MAX_FRAME = 22
};

typedef struct {
    uint32_t type;
    uint32_t sequence;
    uint32_t first;
    uint32_t second;
} robot_radio_message;

typedef struct {
    uint8_t body[ROBOT_RADIO_BODY_SIZE];
    uint8_t used;
    uint8_t active;
    uint8_t escaped;
} robot_radio_rx;

static inline void robot_radio_rx_init(robot_radio_rx *rx) {
    rx->used = 0;
    rx->active = 0;
    rx->escaped = 0;
}

static inline uint16_t robot_radio_crc(const volatile uint8_t *data, uint32_t size) {
    uint16_t crc = 0xffff;
    for (uint32_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint32_t bit = 0; bit < 8; ++bit) {
            const uint16_t polynomial = (crc & 0x8000) ? 0x1021 : 0;
            crc = (uint16_t)((crc << 1) ^ polynomial);
        }
    }
    return crc;
}

static inline uint16_t robot_radio_read_u16(const uint8_t *bytes) {
    return (uint16_t)(bytes[0] | ((uint16_t)bytes[1] << 8));
}

static inline int robot_radio_valid(uint32_t type, uint32_t first, uint32_t second) {
    if (type == ROBOT_RADIO_TELEMETRY) return first <= 65535 && second <= 65535;
    if (type != ROBOT_RADIO_DRIVE) return 0;
    return first <= 2000 && second <= 2000;
}

// Returns zero for an invalid message. The caller provides MAX_FRAME bytes.
static inline uint32_t robot_radio_encode(uint32_t type, uint32_t sequence,
        uint32_t first, uint32_t second, uint8_t out[ROBOT_RADIO_MAX_FRAME]) {
    if (sequence > 65535 || !robot_radio_valid(type, first, second)) return 0;
    // Keep frame writes byte-sized for the Wasm VM's i32-only instruction set.
    volatile uint8_t body[ROBOT_RADIO_BODY_SIZE];
    body[0] = 1;
    body[1] = (uint8_t)type;
    body[2] = (uint8_t)sequence;
    body[3] = (uint8_t)(sequence >> 8);
    body[4] = (uint8_t)first;
    body[5] = (uint8_t)(first >> 8);
    body[6] = (uint8_t)second;
    body[7] = (uint8_t)(second >> 8);
    const uint16_t crc = robot_radio_crc(body, 8);
    body[8] = (uint8_t)crc;
    body[9] = (uint8_t)(crc >> 8);

    uint32_t size = 0;
    out[size++] = 0x7e;
    for (uint32_t i = 0; i < sizeof(body); ++i) {
        uint8_t byte = body[i];
        if (byte == 0x7e || byte == 0x7d) {
            out[size++] = 0x7d;
            byte ^= 0x20;
        }
        out[size++] = byte;
    }
    out[size++] = 0x7e;
    return size;
}

// Initialize rx with robot_radio_rx_init. A delimiter starts a new candidate frame.
static inline int robot_radio_feed(robot_radio_rx *rx, uint8_t byte,
        robot_radio_message *out) {
    if (byte == 0x7e) {
        const int complete = rx->active && !rx->escaped &&
            rx->used == ROBOT_RADIO_BODY_SIZE;
        rx->used = 0;
        rx->active = 1;
        rx->escaped = 0;
        const uint8_t *body = rx->body;
        if (!complete || body[0] != 1 ||
            robot_radio_crc(body, 8) != robot_radio_read_u16(body + 8))
            return 0;
        const robot_radio_message message = {
            body[1], robot_radio_read_u16(body + 2),
            robot_radio_read_u16(body + 4), robot_radio_read_u16(body + 6)
        };
        if (!robot_radio_valid(message.type, message.first, message.second)) return 0;
        *out = message;
        return 1;
    }
    if (!rx->active) return 0;
    if (rx->escaped) {
        rx->escaped = 0;
        if (byte != 0x5d && byte != 0x5e) {
            rx->active = 0;
            return 0;
        }
        byte ^= 0x20;
    } else if (byte == 0x7d) {
        rx->escaped = 1;
        return 0;
    }
    if (rx->used == ROBOT_RADIO_BODY_SIZE) {
        rx->active = 0;
        return 0;
    }
    rx->body[rx->used++] = byte;
    return 0;
}

static inline robot_io_result robot_radio_send_on(uint32_t slot, uint32_t type, uint32_t sequence,
        uint32_t first, uint32_t second) {
    uint8_t frame[ROBOT_RADIO_MAX_FRAME];
    const uint32_t size = robot_radio_encode(type, sequence, first, second, frame);
    if (!size) return ROBOT_IO_INVALID;
    return robot_uart_send_on(slot, frame, size);
}

static inline robot_io_result robot_radio_send(uint32_t type, uint32_t sequence,
        uint32_t first, uint32_t second) {
    return robot_radio_send_on(0, type, sequence, first, second);
}

// Owns the FIFO receive path. Call repeatedly to drain queued messages.
static inline robot_io_result robot_radio_try_receive_on(uint32_t slot, robot_radio_rx *rx,
        robot_radio_message *out) {
    if (!rx || !out) return ROBOT_IO_INVALID;
    uint8_t byte;
    // Bound the work per poll even if bytes keep arriving.
    for (uint32_t i = 0; i < ROBOT_RADIO_MAX_FRAME; ++i) {
        if (robot_serial_status_on(slot) & ROBOT_UART_RX_OVERRUN) {
            rx->active = 0;
            robot_serial_ack_on(slot, ROBOT_UART_RX_OVERRUN, ROBOT_IRQ_SERIAL_ERROR);
            return ROBOT_IO_REJECTED;
        }
        const robot_io_result result = robot_uart_try_read_on(slot, &byte);
        if (result != ROBOT_IO_OK) return result;
        if (robot_radio_feed(rx, byte, out)) return ROBOT_IO_OK;
    }
    return ROBOT_IO_WOULD_BLOCK;
}

static inline robot_io_result robot_radio_try_receive(robot_radio_rx *rx,
        robot_radio_message *out) {
    return robot_radio_try_receive_on(0, rx, out);
}

#endif
