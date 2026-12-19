# WASM motor demo

From the bot_game directory on Windows, with wasm_vm checked out alongside it:

```powershell
cmake -S . -B build/bot-game -G "Visual Studio 17 2022" "-DWASM_VM_DIR=$((Resolve-Path ../wasm_vm).Path)" "-DROBOT_CLANG=C:/Program Files/LLVM/bin/clang.exe" -DROBOT_ENABLE_JIT=OFF
cmake --build build/bot-game --config Release --target bot_motor_host
```

Import project.godot in Godot and press F5. Edit drive.c and rebuild to change the program. The left and right I2C motor addresses are 0x30 and 0x31. Negative RPM reverses a track.

The demo uses a local subprocess and exchanges one request/response per physics frame at 60 Hz. Godot converts RPM to differential track motion and resolves collisions with the existing CharacterBody3D.

Radio demo: start with F5. Up/down move, left/right turn in place,
and releasing the keys sends zero speed. Godot sends input each physics
tick; the host publishes a DRIVE frame at 20 Hz into the read-only I2C
radio at 0x32. The guest decodes it and writes the two I2C motors.
For this test the link has no range or loss model.

## Debugger calls from Godot

Enable the robot node's `debug_on_start` property before starting the scene.
The guest starts paused at its entry. The editor can call
`robot.debug_request(command)` from the main thread. Control commands return
`{"ok":true}` when accepted. Continue and step commands execute on subsequent
physics ticks. The rest of the simulation continues during a guest CPU pause.

| Command | Result |
| --- | --- |
| `inspect` | `finished`, `faulted` and the current `stop`, which is null while running. A stop includes its string `id`, reason, globals, and frames with locals and operands. Frames are ordered innermost first. |
| `functions` | Function count. |
| `code FUNCTION` | Instruction list as pairs of module byte offset and Wasm opcode. The array index is the instruction index. |
| `breakpoints COUNT FUNCTION INSTRUCTION ...` | Replaces the entire instruction breakpoint list. `breakpoints 0` clears it. |
| `pause` | Pauses the guest CPU at the current tick boundary. |
| `resume STOP_ID run` | Continues from the current stop. Use `into`, `over`, or `out` for single stepping. |
| `ram STOP_ID ADDRESS COUNT` | Reads guest RAM at the paused tick boundary, returning hex bytes. Each read is limited to one Wasm page. |

Function and instruction indices are zero-based. Local, global, and operand
values are raw Wasm i32 bits. Refresh the watch panel with `inspect` after the
stop ID changes. Breakpoints are bound to the loaded Wasm module. An editor
with a source map can use the module byte offsets to bind its source lines.

```gdscript
var state := robot.debug_request("inspect")
if state.get("ok", false) and state.get("stop") != null and not state.get("faulted", false):
    robot.debug_request("resume %s into" % state["stop"]["id"])
```

