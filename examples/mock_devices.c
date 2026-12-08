#include "robot_devices.h"

void robot_main_v1(void) {
    robot_motor_feedback motor;
    if (robot_motor_set_rpm(ROBOT_MOTOR_DEFAULT_ADDRESS, -120) != ROBOT_IO_OK ||
        robot_motor_read_feedback(ROBOT_MOTOR_DEFAULT_ADDRESS, &motor) != ROBOT_IO_OK ||
        motor.measured_rpm != -90 || motor.status != 3)
        __builtin_trap();

    if (robot_motor_read_feedback(0x7f, &motor) != ROBOT_IO_ADDRESS_NACK)
        __builtin_trap();
    const uint8_t read_only_write[] = {ROBOT_MOTOR_FEEDBACK_REG, 99};
    if (robot_i2c_transfer(ROBOT_MOTOR_DEFAULT_ADDRESS, read_only_write,
                          sizeof(read_only_write), 0, 0) != ROBOT_IO_DATA_NACK)
        __builtin_trap();

    robot_radar_sample radar;
    if (robot_radar_read(ROBOT_RADAR_DEFAULT_ADDRESS, &radar) != ROBOT_IO_WOULD_BLOCK ||
        robot_radar_start(ROBOT_RADAR_DEFAULT_ADDRESS, 30) != ROBOT_IO_OK)
        __builtin_trap();

    if (robot_radar_read(ROBOT_RADAR_DEFAULT_ADDRESS, &radar) != ROBOT_IO_BUSY ||
        robot_radar_start(ROBOT_RADAR_DEFAULT_ADDRESS, 45) != ROBOT_IO_DATA_NACK)
        __builtin_trap();

    if (robot_radar_wait(ROBOT_RADAR_DEFAULT_ADDRESS, &radar) != ROBOT_IO_OK ||
        !radar.detected ||
        radar.distance_cm != 725 || radar.bearing_degrees != -17)
        __builtin_trap();

    if (robot_radar_scan(ROBOT_RADAR_DEFAULT_ADDRESS, 30, &radar) != ROBOT_IO_OK ||
        !radar.detected || radar.distance_cm != 725 || radar.bearing_degrees != -17)
        __builtin_trap();
}
