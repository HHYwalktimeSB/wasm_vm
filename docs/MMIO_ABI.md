# Robot MMIO ABI v1

The game-facing Simulation uses the default controller window at `0x40000000`. The lower-level Bus constructor can relocate the window, and the SDK targets the default layout. Listed registers require aligned 32-bit access. RAM allows unaligned little-endian access within committed pages. Effective addresses are checked as 64-bit sums before classification.

| Offset | Access | Behavior |
|---|---|---|
| 0x00 | R/W | Power mode. 0 Active, 1 LowPower, 2 Sleep |
| 0x10, 0x14 | R | Low/high halves of the authoritative simulation timestamp in nanoseconds |
| 0x18, 0x1c | R/W | Stage the next alarm deadline low/high halves |
| 0x20 | R/W | Latched IRQ bits. Write ones to acknowledge each selected bit |
| 0x24 | R/W | IRQ wake mask |
| 0x28 | R/W | Read whether an alarm is armed. Write 1 to latch and arm the staged deadline, or 0 to disarm |
| 0x2c | R/W | IRQ delivery mask for the optional guest handler. Defaults to zero. |
| 0x30 | R/W | GPIO placeholder |
| 0x100 | R/W | Target address |
| 0x104 | W | Queue a command and capture the target |
| 0x108 | R | 0 idle, 1 busy, 2 complete, 3 connection or peripheral failure, 4 timeout |
| 0x10c | R | Last successful response. It belongs to the current command when status is 2 |
| 0x120 | R/W | DMA guest RAM address |
| 0x124 | R/W | DMA size in bytes |
| 0x128 | W | Start DMA. 1 receives into RAM, 2 transmits from RAM |

The RTC timestamp stays constant throughout a guest execution slice. Both halves read during the same slice are coherent. At the first completed tick boundary at or after its deadline, a one-shot alarm disarms and latches IRQ bit 1. Reading either RTC register leaves pending IRQs latched.

IRQ bit 0 indicates ordinary protocol completion or failure, bit 1 indicates an RTC alarm, and bit 2 indicates DMA completion or failure. External IRQ masks, device results and alarms are merged at boundaries. Wake returns the CPU to Active and preserves pending bits. The Power register reports the last requested mode until a wake changes it. The scheduler uses that mode at the next tick boundary, after processing eligible wake events.

## Controller and DMA

The game opts into the abstract protocol when creating a VM. A connection assigns CLK and DATA to two distinct logical nets, each numbered 0 through 31. Requests require matching CLK/DATA nets at both ends and a matching target. A busy controller accepts one transfer at a time. A second start write faults. An unconnected or unconfigured route reports status 3 at a boundary. A valid route emits a request at the end of the producing tick. The game can return a completion at the start of a subsequent tick. A completion arriving at the configured timeout boundary takes priority over timeout.

The game enables DMA by configuring a positive maximum byte count up to 65,536. The start register validates the entire nonempty buffer against committed RAM and captures its address, size and direction. An invalid range faults before issuing a request.

A transmit request contains the complete RAM snapshot captured at the boundary where the game receives the request. The guest observes completion when the game subsequently acknowledges it. A successful receive writes the complete host payload to RAM before publishing completion and IRQ. A payload of the wrong length fails without committing bytes. The guest may read and write valid RAM while DMA is busy. Intermediate contents and the effect of conflicting writes are unspecified.


## UART and I²C

The host sets slot 0 with `RobotConfig::controller` and slots 1–4 with
`RobotConfig::additional_controllers` in order. Each slot uses one protocol.
UART and I²C can occupy any slot. The abstract host-transaction protocol uses
slot 0. Multiple slots may use the same serial protocol.

The offsets below are for slot 0. Add `slot * 0x100` for each other slot.
Unconfigured additional slots are unmapped. Each slot has its own wire byte
rate (including framing overhead), DMA registers and limit, and device state.
Slots share guest RAM. Use distinct buffers for overlapping DMA operations.
Serial events advance at guest instruction boundaries and while the VM is idle.
Guest software can poll the pending register or use the optional IRQ entry. Wake scheduling
still uses tick boundaries.

| Offset | Access | Behavior |
|---|---|---|
| 0x140 | R/W | Status. Bits 0 and 1 are TX/transaction busy and UART FIFO nonempty. Bit 3 is UART RX DMA busy. Write ones to clear sticky bits 2 (UART TX complete), 4 (UART RX DMA complete), 5 (RX overrun), 6 (start rejected), and 7 (I²C complete). |
| 0x144 | W | Send one UART byte. A write while busy sets the rejected flag. |
| 0x148 | R | Pop one UART byte. Reads return zero when the FIFO is empty or RX DMA owns the receive path. |
| 0x14c, 0x150 | R/W | TX RAM address and byte count. |
| 0x154, 0x158 | R/W | RX RAM address and byte count. |
| 0x15c | W | 0 resets the controller, 1 starts UART RX DMA, 2 starts UART TX DMA, 3 starts I²C, and 4 cancels UART RX DMA while preserving its partial count and data. |
| 0x160 | R/W | I²C 7-bit slave address. |
| 0x164 | R | I²C result. 0 none, 1 success, 2 address NACK, 3 data NACK, 4 latched device busy. |
| 0x168, 0x16c | R | TX and RX byte counts for the current or last operation. I²C TX count counts acknowledged payload bytes, excluding addresses. |

In slot 0, IRQ bits 4 through 8 signal UART FIFO becoming nonempty, UART TX done, UART
RX DMA done, serial rejection or RX overrun, and I²C transaction done,
respectively. For slot N, shift the mask left by `5 * N`. These masks apply to
the global pending, delivery, and wake registers. IRQ acknowledgements and
device status acknowledgements are independent.

`Simulation::connect_uart(a, b, a_slot, b_slot)` and `PeripheralBridge::connect_uart`
connect two UART endpoints in full duplex. The slot arguments default to zero.
Each transmitting controller captures a DMA source buffer
at start. It emits bytes at the configured wire rate. Output from one tick is delivered
in the next tick at the corresponding offsets, independent of worker scheduling.
The next-tick buffer accepts up to 65,536 transmitted bytes per transmitting controller
per tick. RX DMA consumes the oldest FIFO bytes at start and then receives incoming
bytes until its count is satisfied. Excess bytes stay in the FIFO up to the configured
capacity. Overrun drops new excess bytes. Reset cancels local work and clears FIFO
and status. Already emitted bytes are still delivered. Disconnect drops undelivered
input from that link.

A slot argument on the host I²C attach and publish APIs selects the bus. Triggered
measurement requests include their originating slot. Devices on separate buses
can have identical addresses.

Each I²C slot models a single master and simulator-owned register devices. A nonzero
TX length writes the register index in the first byte, followed by any register data.
A nonzero RX length reads from the current register index, optionally after a repeated
start. Each address or payload byte takes one wire slot. A read snapshots the register
values at the end of its address slot, and the DMA destination is committed when the
transaction completes. Register indices advance modulo 256. Unmapped reads return
0xff. Writes to read-only or unmapped registers return data NACK.

Attach devices with `attach_i2c`. A periodic sensor can supply its initial register
image at attach and refresh it with `publish_i2c` between calls to `step`. For a
triggered sensor, configure distinct trigger and status register indices. Writes to
the trigger register produce a host measurement request in the step result and set
the status register to 1 (busy). A second trigger while busy returns data NACK.
Publish the completed sample with `measurement_done=true` to set status 2 (ready).
Its initial status is 0.

Devices opting into `latch_until_ack` accept triggers from 1 through
`max_command`. While busy, register writes including parameter writes return
result 4 (`ROBOT_IO_DEVICE_BUSY`) before modifying the payload. Register-pointer
selection and reads remain available. This is a completed transaction, distinct
from the controller's in-progress `ROBOT_IO_BUSY` polling result.


## C SDK and engine-free device fixtures

| Header | First calls | Example |
|---|---|---|
| `robot_devices.h` | `robot_motor_set_rpm`, `robot_motor_read_feedback`, `robot_radar_scan` | `examples/mock_devices.c` |
| `robot_serial.h` | `robot_uart_send`, `robot_uart_try_read`, `robot_i2c_transfer` | `examples/uart_driver.c` |
| `robot_radio.h` | `robot_radio_send`, `robot_radio_try_receive` | [Radio protocol v1](RADIO_PROTOCOL.md) |
| `robot_sensors.h` | `robot_range_read` | [Sensor protocol v1](SENSOR_PROTOCOL.md) |

The serial, radio, and range APIs provide `_on(slot, ...)` variants. The original
functions use slot 0. For example, `robot_radio_send_on(1, ...)` sends on UART
slot 1 while `robot_range_read(ROBOT_SENSOR_RANGE_ADDRESS, &sample)` uses I²C
slot 0. Pass slot-0 IRQ flags to `robot_serial_ack_on`, which shifts them for
the selected slot. Use `ROBOT_CONTROLLER_IRQ(slot, mask)` when configuring IRQ
delivery or wake masks directly.
| `robot_irq.h` | `robot_irq_set_enabled`, `robot_irq_acknowledge` | UART example for normal use, `examples/irq.c` for the non-nesting test |
| `robot_mmio.h` | Abstract controller registers | `examples/controller.c` |

Check the `robot_io_result` before using a received buffer or device sample.
`robot_uart_send` waits for the local transmitter to finish.
`robot_radar_scan` waits for the host to publish the sample. These synchronous
helpers poll and consume guest compute budget. Use start and poll calls to
do other work while a device is busy.

Keep IRQ handlers short. The UART example acknowledges pending bits and sets
a volatile flag. The main flow checks `robot_uart_poll_rx_dma` before using
the buffer. Acknowledging the IRQ preserves the sticky device status for
that check. Set wake sources separately when using Sleep.

Include `robot_serial.h` for UART single-byte I/O, DMA setup, status and
acknowledgement, or I²C start, poll and synchronous transfers. The VM uses
the configured controller slot. For I²C, use the slave's 7-bit address.
Keep DMA buffers in committed guest RAM and within the controller's
configured DMA limit. Buffers for asynchronous reception must remain valid
until completion or cancellation. Check completion through the SDK before
reading the received data.

Include `robot_devices.h` for the mock motor and radar drivers.
`build_guest.cmake` sets the include paths for both the C SDK and the
shared device register definitions.

| Fixture | Default I²C address | Behavior |
|---|---|---|
| `MockMotor` | 0x20 | Records the signed RPM command. Reads return a configured signed measured RPM and a status byte. |
| `MockRadar` | 0x21 | Records the scan heading byte. After the configured latency, returns a detection flag, distance in centimeters, and signed bearing in degrees. |

Multi-byte device fields are little-endian. Motor command bytes are writable,
and feedback is read-only. Radar results are read-only. While a radar scan is
pending, the read driver returns `ROBOT_IO_BUSY` and a second trigger returns
`ROBOT_IO_DATA_NACK`.

In a host using `Simulation`, create a robot with an I²C controller, construct
`MockMotor` and `MockRadar` for its ID, then call `radar.after_step(sim.step())`
for each tick. The fixtures use predetermined feedback and perform no physics
or scene queries. See `examples/mock_devices.c` for a guest and
`tests/mock_devices.cpp` for the host. With `ROBOT_TEST_C_GUEST=ON`, run
`ctest -R c_mock_devices` from the configured build directory to exercise
both devices and UART between two C guests.

## Guest interrupt entry

The optional guest export `robot_irq_v1(uint32_t pending)` has signature
`(i32) -> ()`. Write the delivery mask to `ROBOT_IRQ_ENABLE` at offset
0x2c. The register starts at zero and is independent of `ROBOT_IRQ_WAKE`.
The VM calls the entry at an instruction boundary with the enabled pending
bits. Writing ones to `ROBOT_IRQ_PENDING` acknowledges those bits. Reading
pending or entering the handler leaves the bits latched.

While the handler or one of its callees runs, the VM masks all interrupt
delivery. New events still latch pending bits. The handler uses the same
instruction budget as the interrupted code, and may resume in the next
tick. On return, the VM resumes normal delivery and evaluates pending IRQs
before executing the interrupted instruction. If a bit stays enabled and
unacknowledged, the VM can call the handler again immediately. A handler can
change the configured mask for use after returning.

Shared guest C state accessed by the main flow and handler needs appropriate
compiler-visible synchronization. The SDK guest build disables the stack red
zone so an injected call cannot clobber stack storage below the published
stack pointer. Use the SDK build flags for every guest translation unit.
