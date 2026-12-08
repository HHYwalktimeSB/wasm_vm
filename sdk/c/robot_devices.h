#ifndef ROBOT_DEVICES_H
#define ROBOT_DEVICES_H

#include "robot_serial.h"
#include "robot_sim/mock_registers.h"

typedef struct {
    int16_t measured_rpm;
    uint8_t status;
} robot_motor_feedback;

typedef struct {
    uint8_t detected;
    uint16_t distance_cm;
    int16_t bearing_degrees;
} robot_radar_sample;

static inline int16_t robot_device_read_i16(const uint8_t *data) {
    const uint32_t raw = (uint32_t)data[0] | ((uint32_t)data[1] << 8);
    return (int16_t)((int32_t)(raw ^ 0x8000u) - 0x8000);
}

static inline robot_io_result robot_motor_set_rpm(uint8_t address, int16_t rpm) {
    const uint16_t raw = (uint16_t)rpm;
    const uint8_t command[] = {ROBOT_MOTOR_COMMAND_REG, (uint8_t)raw, (uint8_t)(raw >> 8)};
    return robot_i2c_transfer(address, command, sizeof(command), 0, 0);
}

static inline robot_io_result robot_motor_read_feedback(uint8_t address, robot_motor_feedback *out) {
    if (!out) return ROBOT_IO_INVALID;
    uint8_t data[ROBOT_MOTOR_FEEDBACK_SIZE];
    const robot_io_result result = robot_i2c_read_registers(
        address, ROBOT_MOTOR_FEEDBACK_REG, data, sizeof(data));
    if (result == ROBOT_IO_OK) {
        out->measured_rpm = robot_device_read_i16(data);
        out->status = data[2];
    }
    return result;
}

static inline robot_io_result robot_radar_start(uint8_t address, uint8_t heading) {
    const uint8_t command[] = {ROBOT_RADAR_TRIGGER_REG, heading};
    return robot_i2c_transfer(address, command, sizeof(command), 0, 0);
}

static inline robot_io_result robot_radar_read(uint8_t address, robot_radar_sample *out) {
    if (!out) return ROBOT_IO_INVALID;
    uint8_t data[ROBOT_RADAR_SAMPLE_SIZE];
    const robot_io_result result = robot_i2c_read_registers(
        address, ROBOT_RADAR_SAMPLE_REG, data, sizeof(data));
    if (result != ROBOT_IO_OK) return result;
    if (data[0] == ROBOT_RADAR_BUSY) return ROBOT_IO_BUSY;
    if (data[0] != ROBOT_RADAR_READY) return ROBOT_IO_WOULD_BLOCK;
    out->detected = data[1];
    out->distance_cm = (uint16_t)((uint32_t)data[2] | ((uint32_t)data[3] << 8));
    out->bearing_degrees = robot_device_read_i16(&data[4]);
    return ROBOT_IO_OK;
}

/* Poll an already-started scan. The host must publish its result. */
static inline robot_io_result robot_radar_wait(uint8_t address, robot_radar_sample *out) {
    robot_io_result result;
    do {
        result = robot_radar_read(address, out);
    } while (result == ROBOT_IO_BUSY);
    return result;
}

static inline robot_io_result robot_radar_scan(uint8_t address, uint8_t heading,
        robot_radar_sample *out) {
    if (!out) return ROBOT_IO_INVALID;
    const robot_io_result result = robot_radar_start(address, heading);
    if (result != ROBOT_IO_OK) return result;
    return robot_radar_wait(address, out);
}

#endif
