#include "robot_devices.h"
#include "robot_radio.h"

#define RADIO_ADDRESS 0x32u
#define LINK_TIMEOUT_NS 250000000u

static void drive(int16_t left, int16_t right) {
    if (robot_motor_set_rpm(0x30, left) != ROBOT_IO_OK ||
        robot_motor_set_rpm(0x31, right) != ROBOT_IO_OK)
        __builtin_trap();
}

void robot_main_v1(void) {
    uint32_t last_sequence = 0, last_seen = 0;
    int linked = 0, have_sequence = 0;
    for (;;) {
        uint8_t frame[ROBOT_RADIO_MAX_FRAME];
        robot_radio_rx decoder;
        robot_radio_rx_init(&decoder);
        robot_radio_message message;
        if (robot_i2c_read_registers(RADIO_ADDRESS, 0, frame, sizeof(frame)) == ROBOT_IO_OK) {
            for (uint32_t i = 0; i < sizeof(frame); ++i) {
                if (!robot_radio_feed(&decoder, frame[i], &message) ||
                    message.type != ROBOT_RADIO_DRIVE) continue;
                const uint16_t advance = (uint16_t)(message.sequence - last_sequence);
                if (have_sequence && (advance == 0 || (linked && advance >= 32768u))) continue;
                have_sequence = 1;
                last_sequence = message.sequence;
                last_seen = ROBOT_RTC_LOW;
                linked = 1;
                drive(((int32_t)message.first - 1000) * 72 / 1000,
                      ((int32_t)message.second - 1000) * 72 / 1000);
            }
        }
        if (linked && (uint32_t)(ROBOT_RTC_LOW - last_seen) >= LINK_TIMEOUT_NS) {
            drive(0, 0);
            linked = 0;
        }
    }
}

