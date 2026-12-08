/* CRT smoke test: build with ROBOT_USE_CRT=ON to enter through main(). */
#include "robot_mmio.h"
#include <stddef.h>
#include <string.h>

static volatile unsigned char source[4] = {1, 2, 3, 4};

/* Allocate a fresh page so the fixture exercises the actual WASM grow path. */
static unsigned char *allocate_page(void) {
    const size_t previous = __builtin_wasm_memory_grow(0, 1);
    if (previous == (size_t)-1) __builtin_trap();
    return (unsigned char *)(uintptr_t)(previous * 65536u);
}

int main(void) {
    unsigned char *copy = allocate_page();
    unsigned char data[sizeof source];
    for (size_t i = 0; i < sizeof source; ++i) data[i] = source[i];
    memset(copy, 0xFF, 8);
    memcpy(copy, data, sizeof data);
    memmove(copy + 1, copy, sizeof data);
    if (memcmp(copy + 1, data, sizeof data) != 0 || copy[5] != 0xFF)
        __builtin_trap();
    memmove(copy, copy + 1, sizeof data);
    if (memcmp(copy, data, sizeof data) != 0 ||
        strlen("robot") != 5 || strcmp("robot", "robot") != 0 ||
        strcmp("robot", "robots") >= 0 || strcmp("b", "a") <= 0 ||
        __builtin_wasm_memory_size(0) != 2)
        __builtin_trap();
    ROBOT_TARGET = 7;
    ROBOT_COMMAND = copy[1] + copy[2];
    return 0;
}

