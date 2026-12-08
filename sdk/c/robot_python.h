#ifndef ROBOT_PYTHON_H
#define ROBOT_PYTHON_H

#include <stdbool.h>
#include "robot_devices.h"

typedef struct {
    int32_t result;
    bool detected;
    int32_t distance_cm;
    int32_t bearing_degrees;
} robot_py_radar;

typedef struct {
    int32_t result;
    int32_t measured_rpm;
    int32_t status;
} robot_py_motor;

static inline int32_t robot_py_motor_set_rpm(int32_t address, int32_t rpm) {
    if (address < 0 || address > 127 || rpm < INT16_MIN || rpm > INT16_MAX)
        return ROBOT_IO_INVALID;
    return robot_motor_set_rpm((uint8_t)address, (int16_t)rpm);
}

static inline robot_py_motor robot_py_motor_read(int32_t address) {
    if (address < 0 || address > 127) return (robot_py_motor){.result = ROBOT_IO_INVALID};
    robot_motor_feedback feedback = {0};
    const robot_io_result result = robot_motor_read_feedback((uint8_t)address, &feedback);
    return (robot_py_motor){result, feedback.measured_rpm, feedback.status};
}

static inline robot_py_radar robot_py_radar_scan(int32_t address, int32_t heading) {
    if (address < 0 || address > 127 || heading < 0 || heading > UINT8_MAX)
        return (robot_py_radar){.result = ROBOT_IO_INVALID};
    robot_radar_sample sample = {0};
    const robot_io_result result = robot_radar_scan((uint8_t)address, (uint8_t)heading, &sample);
    return (robot_py_radar){result, sample.detected != 0, sample.distance_cm, sample.bearing_degrees};
}

static inline int32_t robot_py_floor_div(int32_t left, int32_t right) {
    if (!right) __builtin_trap();
    if (left == INT32_MIN && right == -1) return INT32_MIN;
    const int32_t quotient = left / right;
    const int32_t remainder = left % right;
    return quotient - (remainder != 0 && ((remainder < 0) != (right < 0)));
}

static inline int32_t robot_py_mod(int32_t left, int32_t right) {
    if (!right) __builtin_trap();
    if (left == INT32_MIN && right == -1) return 0;
    const int32_t remainder = left % right;
    return remainder != 0 && ((remainder < 0) != (right < 0)) ? remainder + right : remainder;
}

static inline void robot_py_sleep_ms(int32_t milliseconds) {
    if (milliseconds < 0) __builtin_trap();
    if (milliseconds == 0) return;

    /* Split ms * 1000000 into two words using only Wasm i32 operations. */
    const uint32_t ms_low = (uint32_t)milliseconds & 0xffffu;
    const uint32_t ms_high = (uint32_t)milliseconds >> 16;
    const uint32_t low_product = ms_low * 16960u;
    const uint32_t middle = ms_high * 16960u + ms_low * 15u + (low_product >> 16);
    const uint32_t delta_low = (middle << 16) | (low_product & 0xffffu);
    const uint32_t delta_high = ms_high * 15u + (middle >> 16);

    uint32_t high;
    uint32_t low;
    do {
        high = ROBOT_RTC_HIGH;
        low = ROBOT_RTC_LOW;
    } while (high != ROBOT_RTC_HIGH);

    const uint32_t deadline_low = low + delta_low;
    const uint32_t previous_wake = ROBOT_IRQ_WAKE;
    const uint32_t previous_power = ROBOT_POWER;
    robot_irq_acknowledge(ROBOT_IRQ_ALARM);
    ROBOT_ALARM_LOW = deadline_low;
    ROBOT_ALARM_HIGH = high + delta_high + (deadline_low < low);
    ROBOT_ALARM_ARM = 1;
    robot_irq_set_wake_sources(ROBOT_IRQ_ALARM);
    ROBOT_POWER = 2u;
    while (!(robot_irq_pending() & ROBOT_IRQ_ALARM)) {}
    robot_irq_acknowledge(ROBOT_IRQ_ALARM);
    robot_irq_set_wake_sources(previous_wake);
    ROBOT_POWER = previous_power;
}

#endif
