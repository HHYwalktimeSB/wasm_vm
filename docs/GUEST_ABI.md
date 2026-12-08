# Prototype robot-wasm32-v1

Deploy a WebAssembly binary version 1 exporting `robot_main_v1` with signature `() -> ()`. The export name declares the prototype ABI version. The interpreter supports i32 functions, direct calls, i32 globals and locals, void structured control flow, integer arithmetic/bit operations/comparisons, select, i32 loads and stores through 32 bits, memory.size/grow, and active data segments for memory zero. A module may export its sole memory. Initial and maximum page limits are applied at instantiation, with the smaller explicit module or hardware maximum governing growth.

Instantiation copies active data into committed RAM and starts the entry frame. The C examples use compiler-initialized storage and the compiler's linear-memory stack layout. The optional freestanding CRT supplies `robot_main_v1`, calls the player's `int main(void)`, and returns to the VM when main finishes. The VM has no exit status field, so the CRT discards the return value. The SDK's `<string.h>` provides `memcpy`, `memmove`, `memset`, `memcmp`, `strlen` and `strcmp`.

Pass `-DROBOT_USE_CRT=ON` to `sdk/c/build_guest.cmake` to link the CRT. The default build continues to accept programs defining `robot_main_v1` themselves. Heap allocation, formatted I/O and a hosted C library are outside this CRT. Modules using imports, start functions, tables, non-i32 types, value-producing blocks, SIMD, threads, or other unsupported instructions/sections are rejected.

Each executed guest instruction costs one CU, including instructions executed by the JIT. The VM tick step samples power at entry and carries half-CU rounding across ticks, using 100% in Active and 50% in LowPower. The guest can read back its requested mode immediately. The scheduler applies the request at the next tick boundary. The current tick can spend its full remaining budget even after requesting Sleep. Budget exhaustion preserves the exact continuation. A trap terminates execution of that VM instance.

The interpreter extends normal WASM memory bounds to dispatch ordinary load/store instructions to mapped physical MMIO. The same binary may validate in a standard runtime and trap there when it touches MMIO.


M4 through M6A add the game-facing Simulation configuration and scheduler. That path takes separate integer Active and LowPower CU rates from the game and accounts in simulated nanoseconds. The legacy single-VM positional CLI retains its prototype CU-per-tick interface.

The library validator can opt into the i32 sign-extension instructions through `WasmFeatures::sign_extension`. Enabled and disabled validation paths have fixture coverage. The CLI and SDK build profile use the default setting.
