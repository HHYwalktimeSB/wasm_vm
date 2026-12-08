#include <stdint.h>

static volatile uint32_t ram[8192];

void robot_main_v1(void) {
    uint32_t state = 0xabbafeed;
    for (;;) {
        // Generate a repeatable scattered read/modify/write stream over 32 KiB.
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        const uint32_t index = state & 8191u;
        ram[index] = ram[index] + state + ram[(index + 4093u) & 8191u];
    }
}
