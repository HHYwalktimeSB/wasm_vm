#include <stdint.h>

static volatile uint32_t sink;

static __attribute__((noinline)) uint32_t divide(uint32_t a, uint32_t b) {
    return a / b + a % b;
}

static __attribute__((noinline)) uint32_t scramble(uint32_t a) {
    return (a ^ (a >> 11)) * 1664525u + 1013904223u;
}

void robot_main_v1(void) {
    uint32_t state = 0x91a727efu;
    for (;;) {
        state = scramble(state);
        if (state & 0x80000000u)
            sink = divide(state, (state & 0x3ffu) + 1u);
        else
            sink = scramble(state ^ sink);
    }
}
