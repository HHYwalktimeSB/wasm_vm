#include "robot_sensors.h"

static void check_sample(uint32_t sequence, uint32_t tick, uint32_t status, uint32_t mm) {
    robot_range_sample sample;
    do {
        if (robot_range_read(ROBOT_SENSOR_RANGE_ADDRESS, &sample) != ROBOT_IO_OK ||
            sample.sequence > sequence)
            __builtin_trap();
    } while (sample.sequence != sequence);
    if (sample.tick != tick || sample.status != status || sample.distance_mm != mm)
        __builtin_trap();
}

void robot_main_v1(void) {
    robot_range_sample sample;
    if (robot_range_read(0x31, &sample) != ROBOT_IO_ADDRESS_NACK ||
        robot_range_read(0x32, &sample) != ROBOT_IO_INVALID)
        __builtin_trap();
    check_sample(0, 0, ROBOT_SENSOR_STALE, 0);
    check_sample(1, 12, ROBOT_SENSOR_OK, 1325);
    check_sample(1, 12, ROBOT_SENSOR_OK, 1325);
    check_sample(2, 24, ROBOT_SENSOR_NO_HIT, 8000);
    check_sample(3, 36, ROBOT_SENSOR_FAULT, 0);
    check_sample(4, 48, ROBOT_SENSOR_OK, 0);
}
