#include "robot_radio.h"

static void receive(robot_radio_rx *rx, robot_radio_message *message) {
    robot_io_result result;
    do {
        result = robot_radio_try_receive(rx, message);
    } while (result == ROBOT_IO_WOULD_BLOCK);
    if (result != ROBOT_IO_OK) __builtin_trap();
}

void robot_main_v1(void) {
    const robot_radio_message drive = {ROBOT_RADIO_DRIVE, 0x7d7e, 1000, 2000};
    const uint8_t expected[] = {
        0x7e, 1, 1, 0x7d, 0x5e, 0x7d, 0x5d, 0xe8, 3, 0xd0, 7, 0xf6, 0x0a, 0x7e
    };
    uint8_t frame[ROBOT_RADIO_MAX_FRAME];
    const uint32_t size = robot_radio_encode(drive.type, drive.sequence,
        drive.first, drive.second, frame);
    if (size != sizeof(expected)) __builtin_trap();
    for (uint32_t i = 0; i < size; ++i) {
        if (frame[i] != expected[i]) __builtin_trap();
    }
    if (robot_radio_send(ROBOT_RADIO_DRIVE, 0, 2001, 1000) != ROBOT_IO_INVALID)
        __builtin_trap();

    // Send a truncated frame, then a full frame with an invalid CRC.
    if (robot_uart_send(frame, 5) != ROBOT_IO_OK) __builtin_trap();
    frame[2] = ROBOT_RADIO_TELEMETRY;
    if (robot_uart_send(frame, size) != ROBOT_IO_OK) __builtin_trap();
    if (robot_radio_send(drive.type, drive.sequence, drive.first, drive.second) != ROBOT_IO_OK)
        __builtin_trap();

    robot_radio_rx rx;
    robot_radio_rx_init(&rx);
    robot_radio_message command;
    receive(&rx, &command);
    if (command.type != ROBOT_RADIO_DRIVE || command.sequence != drive.sequence ||
        command.first != drive.first || command.second != drive.second)
        __builtin_trap();

    const robot_radio_message telemetry = {
        ROBOT_RADIO_TELEMETRY, command.sequence, 0xffff, 7400
    };
    if (robot_radio_send(telemetry.type, telemetry.sequence,
            telemetry.first, telemetry.second) != ROBOT_IO_OK)
        __builtin_trap();
    robot_radio_message reply;
    receive(&rx, &reply);
    if (reply.type != ROBOT_RADIO_TELEMETRY || reply.sequence != telemetry.sequence ||
        reply.first != telemetry.first || reply.second != telemetry.second)
        __builtin_trap();
}
