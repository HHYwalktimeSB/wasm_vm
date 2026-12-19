#ifndef ROBOT_SENSORS_H
#define ROBOT_SENSORS_H

#include "robot_serial.h"
#include "robot_sim/sensor_registers.h"

typedef struct {
    uint32_t sequence;
    uint32_t tick;
    uint32_t status;
    uint32_t distance_mm;
} robot_range_sample;

static inline uint32_t robot_sensor_read_le(const uint8_t *data, uint32_t size) {
    uint32_t value = 0;
    for (uint32_t i = 0; i < size; ++i) value |= (uint32_t)data[i] << (8u * i);
    return value;
}

/* Distance is usable only when sample.status == ROBOT_SENSOR_OK. */
static inline robot_io_result robot_range_read_on(uint32_t slot, uint8_t address, robot_range_sample *sample) {
    if (!sample) return ROBOT_IO_INVALID;
    uint8_t data[ROBOT_SENSOR_RANGE_SIZE];
    const robot_io_result result = robot_i2c_read_registers_on(slot, 
        address, ROBOT_SENSOR_SAMPLE_REG, data, sizeof(data));
    if (result != ROBOT_IO_OK) return result;

    const uint32_t status = data[ROBOT_SENSOR_STATUS_OFFSET];
    const uint32_t distance = robot_sensor_read_le(data + ROBOT_SENSOR_RANGE_MM_OFFSET, 2);
    if (data[ROBOT_SENSOR_VERSION_OFFSET] != ROBOT_SENSOR_VERSION ||
        data[ROBOT_SENSOR_KIND_OFFSET] != ROBOT_SENSOR_RANGE_KIND ||
        data[ROBOT_SENSOR_FLAGS_OFFSET] != 0 ||
        robot_sensor_read_le(data + ROBOT_SENSOR_LENGTH_OFFSET, 2) != sizeof(data) ||
        status > ROBOT_SENSOR_FAULT || distance > ROBOT_SENSOR_RANGE_MAX_MM ||
        (status == ROBOT_SENSOR_NO_HIT && distance != ROBOT_SENSOR_RANGE_MAX_MM) ||
        (status >= ROBOT_SENSOR_STALE && distance != 0))
        return ROBOT_IO_INVALID;

    sample->sequence = robot_sensor_read_le(data + ROBOT_SENSOR_SEQUENCE_OFFSET, 4);
    sample->tick = robot_sensor_read_le(data + ROBOT_SENSOR_TICK_OFFSET, 4);
    sample->status = status;
    sample->distance_mm = distance;
    return ROBOT_IO_OK;
}

static inline robot_io_result robot_range_read(uint8_t address, robot_range_sample *sample) {
    return robot_range_read_on(0, address, sample);
}

#endif
