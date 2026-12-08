# Python guest compiler

From the repository root, compile a Python script to C, then build it with
the existing guest SDK. Use a Clang installation with a Wasm target and
`wasm-ld`.

```powershell
python sdk/python/compile_guest.py examples/python_robot.py -o build/python_robot.c
cmake '-DSOURCE=build/python_robot.c' '-DOUTPUT=build/python_robot.wasm' -P sdk/c/build_guest.cmake
```

The compiler requires Python 3.10 or later. The guest starts at `main()`.
With `ROBOT_TEST_C_GUEST=ON` and Python available at configure time, building
`robot_mock_device_tests` also compiles the example. Run
`ctest --test-dir <build-dir> -C Release -R python_guest --output-on-failure`
to test it with the mock I2C radar and motor.

## Language subset

- Use `import robot` to access device functions. Define a parameterless
  `main()` with an optional `-> None` annotation. Helper parameters require
  `int` or `bool` annotations. A helper returning a value also needs a
  return type annotation.
- Local variables must be assigned before use and keep the type inferred
  from their first assignment. Conditions require booleans. Supported
  statements include `if/elif/else`, `while`, `for ... in range(stop)`,
  `for ... in range(start, stop)`, `break`, `continue`, `return` and
  `assert`. A variable introduced in a loop must be initialized before the
  loop if it will be read after the loop.
- Integers are signed 32-bit values. Addition, subtraction, multiplication
  and negation wrap modulo 2³². Floor division and remainder follow Python's
  rounding and sign rules. Division by zero traps, and the quotient of
  `INT32_MIN // -1` wraps to `INT32_MIN`.
- Boolean operators short-circuit. Comparisons take two operands. The
  compiler diagnoses unsupported syntax with a source location. The first
  version supports scalar values and the fixed records returned by the motor
  and radar functions.

## Robot API

| Call | Result |
|---|---|
| `robot.motor_set_rpm(address, rpm)` | Driver status code |
| `robot.motor_read_feedback(address)` | Record with `result`, `measured_rpm`, `status` |
| `robot.radar_scan(address, heading)` | Record with `result`, `detected`, `distance_cm`, `bearing_degrees` |
| `robot.sleep_ms(milliseconds)` | Waits using the RTC alarm and tick-based VM sleep |

Check the result against `robot.OK` before using record data. The device
calls use the same synchronous C drivers as the C examples. Sleep uses the
guest's one-shot RTC alarm and resumes at tick granularity. The VM applies the
sleep request at a tick boundary, so polling can consume the remainder of
the current tick.
