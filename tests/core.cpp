#include "robot_sim/vm.hpp"
#include "robot_sim/simulation.hpp"
#include <initializer_list>
#include <array>
#include <fstream>
#include <iostream>
#include <source_location>

using namespace robot_sim;

static void check(bool ok, std::source_location where = std::source_location::current()) {
    if (!ok) {
        std::cerr << where.file_name() << ':' << where.line() << ": test assertion failed\n";
        throw std::runtime_error("test assertion failed");
    }
}
static void expect_fault(auto action, FaultKind kind) {
    try { action(); }
    catch (const Fault& fault) { check(fault.kind == kind); return; }
    throw std::runtime_error("expected memory fault");
}

static auto fixture_bytes(std::initializer_list<uint8_t> code) {
    std::vector<uint8_t> module{
        0,97,115,109,1,0,0,0,
        1,4,1,0x60,0,0,
        3,2,1,0,
        5,4,1,1,1,2,
        7,17,1,13,'r','o','b','o','t','_','m','a','i','n','_','v','1',0,0,
        10,uint8_t(code.size()+3),1,uint8_t(code.size()+1),0};
    module.insert(module.end(), code);
    return module;
}

static auto fixture(std::initializer_list<uint8_t> code) { return validate(fixture_bytes(code)); }

static void debugger_test() {
    const std::vector<uint8_t> program{
        0,97,115,109,1,0,0,0,
        1,4,1,0x60,0,0, 3,3,2,0,0, 5,3,1,0,1,
        6,6,1,0x7f,1,0x41,0,0x0b,
        7,17,1,13,'r','o','b','o','t','_','m','a','i','n','_','v','1',0,0,
        10,22,2,
        13,1,1,0x7f,0x41,7,0x21,0,0x10,1,0x03,0x40,0x0b,0x0b,
        6,0,0x41,9,0x24,0,0x0b};
    const auto module = validate(program);
    const auto code = debug_instructions(*module, 0);
    check(debug_function_count(*module) == 2 && code.size() == 6);
    for (const auto& instruction : code) check(program.at(instruction.wasm_offset) == instruction.opcode);

    Simulation sim({1, 2});
    RobotConfig config{1, 1, 1, {}, DebugMode::stop_on_entry};
    const auto robot = sim.add_robot(config, module);
    const auto other = sim.add_robot({}, fixture({0x01,0x0b}));
    check(!sim.debug_pause(other));
    const auto entry = sim.inspect(robot).debug_stop.value();
    check(entry.reason == DebugStopReason::entry && sim.inspect(robot).state == RunState::paused);
    sim.step();
    check(sim.inspect(other).state == RunState::finished && sim.inspect(robot).instructions == 0);
    check(sim.inspect(robot).power == Power::active && sim.inspect(robot).rtc_ns > 0);

    const std::array breakpoints{ExecutionLocation{0, 2}};
    const std::array invalid{ExecutionLocation{0, 6}};
    check(sim.set_breakpoints(robot, breakpoints) && !sim.set_breakpoints(robot, invalid));
    check(sim.debug_resume(robot, entry.id));
    check(!sim.debug_snapshot(robot, entry.id));
    for (unsigned i = 0; i < 3; ++i) sim.step();
    const auto call = sim.inspect(robot).debug_stop.value();
    const auto before = sim.debug_snapshot(robot, call.id).value();
    check(call.reason == DebugStopReason::breakpoint && call.location == breakpoints[0]);
    check(before.instructions == 2 && before.frames[0].locals == std::vector<uint32_t>{7});
    check(!sim.debug_resume(robot, entry.id));
    check(sim.debug_resume(robot, call.id, DebugResume::step_into));
    sim.step();
    const auto callee = sim.inspect(robot).debug_stop.value();
    const auto inside = sim.debug_snapshot(robot, callee.id).value();
    check(callee.location == ExecutionLocation{1, 0} && inside.frames.size() == 2);
    check(inside.frames[1].location == ExecutionLocation{0, 3});
    check(sim.debug_resume(robot, callee.id, DebugResume::step_out));
    for (unsigned i = 0; i < 3; ++i) sim.step();
    const auto after = sim.inspect(robot).debug_stop.value();
    check(after.location == ExecutionLocation{0, 3});
    check(sim.debug_snapshot(robot, after.id)->globals == std::vector<uint32_t>{9});
    check(sim.debug_read_ram(robot, after.id, 0, 1).value() == std::vector<uint8_t>{0});
    check(!sim.debug_read_ram(robot, after.id, Bus::page_size, 1));
    check(!sim.debug_read_ram(robot, call.id, 0, 1));
    check(sim.debug_resume(robot, after.id));
    for (unsigned i = 0; i < 3; ++i) sim.step();
    check(sim.inspect(robot).state == RunState::finished && !sim.inspect(robot).debug_stop);

    const auto trap = sim.add_robot(config, fixture({0x00,0x0b}));
    check(sim.debug_resume(trap, sim.inspect(trap).debug_stop->id));
    sim.step();
    const auto fault = sim.inspect(trap);
    check(!fault.fault.empty() && fault.debug_stop->reason == DebugStopReason::trap);
    check(fault.debug_stop->location == ExecutionLocation{0, 0});
    check(!sim.debug_resume(trap, fault.debug_stop->id));

    Vm over(module, 1, ExecutionMode::automatic, DebugMode::enabled);
    check(over.set_breakpoints(breakpoints) && over.run(10) == RunState::paused);
    check(over.debug_resume(over.debug_stop()->id, DebugResume::step_over));
    check(over.run(10) == RunState::paused);
    check(over.debug_stop()->location == ExecutionLocation{0, 3});
    check(over.native_instructions() == 0);

    Vm loop(fixture({0x03,0x40,0x0c,0,0x0b,0x0b}), 1,
            ExecutionMode::interpreter, DebugMode::enabled);
    const std::array loop_breakpoint{ExecutionLocation{0, 1}};
    check(loop.set_breakpoints(loop_breakpoint) && loop.run(10) == RunState::paused);
    const auto first_hit = loop.debug_stop()->id;
    check(loop.debug_resume(first_hit) && loop.run(10) == RunState::paused);
    check(loop.debug_stop()->id != first_hit && loop.instructions() == 2);
}

static std::vector<uint64_t> simulation_test(uint32_t workers) {
    const auto module = fixture({
        0x41,0x80,0x82,0x80,0x80,4,0x41,7,0x36,2,0,
        0x41,0xa0,0x82,0x80,0x80,4,0x41,16,0x36,2,0,
        0x41,0xa4,0x82,0x80,0x80,4,0x41,2,0x36,2,0,
        0x41,0xa8,0x82,0x80,0x80,4,0x41,1,0x36,2,0,
        0x41,0xa4,0x80,0x80,0x80,4,0x41,4,0x36,2,0,
        0x41,0x80,0x80,0x80,0x80,4,0x41,2,0x36,2,0,
        0x41,16,0x41,5,0x3a,0,0,0x0b});
    Simulation simulation({10, workers, true});
    RobotConfig config{190, 50, 1, ControllerConfig{}};
    config.controller->dma_max_bytes = 16;
    for (unsigned i = 0; i < 100; ++i) simulation.add_robot(config, module);
    const auto first = simulation.step();
    check(first.commands.size() == 100 && first.time_ns == 100000000);
    for (size_t i = 0; i < first.commands.size(); ++i) {
        check(first.commands[i].robot == i + 1);
        check(first.commands[i].transfer.dma_address == 16);
        check(simulation.inspect(i + 1).power == Power::sleep);
        check(simulation.inspect(i + 1).instructions == 19);
    }
    const auto idle = simulation.step();
    check(idle.commands.empty() && simulation.inspect(1).sleeping_ticks == 1);
    const auto asleep_instructions = simulation.inspect(1).instructions;
    WorldInput input;
    input.completions.push_back({1, first.commands.front().request, 2, 0, {33, 44}});
    const auto completed = simulation.step(input);
    const auto state = simulation.inspect(1);
    check(state.pending_irq == 4 && state.wakes == 1 && state.dma_bytes == 2);
    check(state.rtc_ns == completed.time_ns && state.state == RunState::finished);
    check(simulation.ram(1)[16] == 5 && simulation.ram(1)[17] == 44);
    check(simulation.inspect(2).instructions == asleep_instructions && simulation.ram(2)[17] == 0);
    WorldInput denied;
    denied.completions.push_back({2, first.commands[1].request, 3, 0, {}});
    const auto denied_step = simulation.step(denied);
    check(simulation.inspect(2).status == 3 && simulation.inspect(2).wakes == 1);
    check(simulation.inspect(2).dma_bytes == 0 && simulation.ram(2)[17] == 0);
    return {first.checksum, idle.checksum, completed.checksum, denied_step.checksum};
}

static void device_boundaries() {
    Bus bus(1, 1);
    ControllerConfig controller;
    controller.dma_max_bytes = 8;
    bus.configure(controller);
    const auto base = bus.base();
    bus.store(base + 0x100, 4, 7);
    bus.store(base + 0x120, 4, Bus::page_size - 1);
    bus.store(base + 0x124, 4, 2);
    expect_fault([&] { bus.store(base + 0x128, 4, 1); }, FaultKind::bounds);
    bus.store(base + 0x120, 4, 16);
    bus.store(16, 2, 0x2211);
    bus.store(base + 0x128, 4, 2);
    const auto transmit = bus.take_request();
    check(transmit && transmit->payload == std::vector<uint8_t>({0x11, 0x22}));
    bus.complete(2, 0);
    check(bus.pending_irq() == 4);
    bus.store(base + 0x20, 4, 4);
    bus.store(base + 0x18, 4, 1);
    bus.store(base + 0x28, 4, 1);
    bus.store(base + 0x24, 4, 2);
    bus.store(base, 4, 2);
    bus.boundary(0, 0);
    check(bus.power() == Power::sleep);
    bus.boundary(10, 0);
    check(bus.power() == Power::active && bus.pending_irq() == 2 && bus.alarm_count() == 1);
    bus.store(base, 4, 2);
    bus.boundary(20, 0);
    check(bus.power() == Power::active && bus.pending_irq() == 2);
}

static void scheduling_limits() {
    Simulation simulation({1, 2});
    RobotConfig config{10, 4, 1, ControllerConfig{}};
    config.controller->timeout_ticks = 1;
    const auto toggle = simulation.add_robot(config, fixture({
        0x41,0x80,0x80,0x80,0x80,4,0x41,0,0x36,2,0,
        0x41,0x80,0x80,0x80,0x80,4,0x41,1,0x36,2,0,
        0x03,0x40,0x0c,0,0x0b,0x0b}));
    const auto trap = simulation.add_robot(config, fixture({0x00,0x0b}));
    const auto send = simulation.add_robot(config, fixture({
        0x41,0x80,0x82,0x80,0x80,4,0x41,7,0x36,2,0,
        0x41,0x84,0x82,0x80,0x80,4,0x41,42,0x36,2,0,0x0b}));
    const auto first = simulation.step();
    check(first.commands.size() == 1 && first.commands[0].robot == send);
    check(simulation.inspect(toggle).instructions == 10 && simulation.inspect(toggle).power == Power::low_power);
    check(!simulation.inspect(trap).fault.empty());
    const auto second = simulation.step();
    check(second.commands.empty() && simulation.inspect(toggle).instructions == 14);
    check(simulation.inspect(send).status == 4 && simulation.inspect(send).protocol_errors == 1);
    check(simulation.inspect(send).pending_irq == 1 && simulation.inspect(trap).instructions == 1);
}


static auto serial_config(Protocol protocol) {
    ControllerConfig config;
    config.protocol = protocol;
    config.bytes_per_second = 100000000;
    config.dma_max_bytes = 256;
    config.uart_rx_fifo = 8;
    return config;
}

static void uart_dma_tail(bool rearm) {
    Bus bus(1, 1);
    bus.configure(serial_config(Protocol::uart));
    const auto base = bus.base();
    auto set = [&](uint32_t offset, uint32_t value) { bus.store(base + offset, 4, value); };
    auto reg = [&](uint32_t offset) { return bus.load(base + offset, 4); };
    set(0x154, 16);
    set(0x158, 64);
    set(0x15c, 1);
    std::vector<uint8_t> input(80);
    for (size_t i = 0; i < input.size(); ++i) input[i] = static_cast<uint8_t>(i + 1);
    bus.schedule_uart({10, 10, input});
    bus.advance_serial(640);
    check(reg(0x140) == 16 && bus.pending_irq() == 64 && reg(0x16c) == 64);
    check(bus.load(16, 1) == 1 && bus.load(79, 1) == 64);
    set(0x140, 16);
    if (rearm) {
        set(0x154, 80);
        set(0x158, 16);
        set(0x15c, 1);
    }
    bus.advance_serial(800);
    if (rearm) {
        check(reg(0x140) == 16 && reg(0x16c) == 16 && bus.load(95, 1) == 80);
    } else {
        check(reg(0x140) == (2 | 32));
        for (uint32_t i = 65; i <= 72; ++i) check(reg(0x148) == i);
        check(reg(0x140) == 32);
    }
}

static void i2c_sensor_transactions() {
    Bus bus(1, 1);
    bus.configure(serial_config(Protocol::i2c));
    bus.attach_i2c(0x21, {{10, 20, 30, 0, 0}, false, 3, 4});
    const auto base = bus.base();
    auto set = [&](uint32_t offset, uint32_t value) { bus.store(base + offset, 4, value); };
    auto reg = [&](uint32_t offset) { return bus.load(base + offset, 4); };
    set(0x160, 0x21);
    set(0x150, 1);
    set(0x154, 16);
    set(0x158, 2);
    bus.store(0, 1, 1);
    set(0x15c, 3);
    bus.boundary(30, 0); // Combined transaction has entered its read phase.
    bus.publish_i2c(0x21, std::array<uint8_t, 5>{11, 21, 31, 0, 0});
    check(reg(0x140) == 1 && bus.load(16, 2) == 0);
    bus.boundary(50, 0);
    check(reg(0x164) == 1 && reg(0x140) == 128 && reg(0x16c) == 2);
    check(bus.load(16, 2) == (20 | (30 << 8)));
    set(0x15c, 3);
    bus.advance_serial(100);
    check(bus.load(16, 2) == (21 | (31 << 8)));

    bus.store(0, 2, (9 << 8) | 3);
    set(0x150, 2);
    set(0x158, 0);
    set(0x15c, 3);
    bus.advance_serial(130);
    const auto requests = bus.take_measurements();
    check(requests.size() == 1 && requests[0].address == 0x21 && requests[0].command == 9);
    set(0x15c, 3);
    bus.advance_serial(160);
    check(reg(0x164) == 3 && reg(0x168) == 1 && bus.take_measurements().empty());
    bus.store(0, 1, 4);
    set(0x150, 1);
    set(0x158, 1);
    set(0x15c, 3);
    bus.advance_serial(200);
    check(bus.load(16, 1) == 1);
    bus.publish_i2c(0x21, std::array<uint8_t, 5>{12, 22, 32, 0, 0}, true);
    set(0x15c, 3);
    bus.advance_serial(240);
    check(bus.load(16, 1) == 2);
    set(0x160, 0x22);
    set(0x15c, 3);
    bus.advance_serial(250);
    check(reg(0x164) == 2 && reg(0x168) == 0 && reg(0x16c) == 0);
}


static uint64_t uart_guest_rearm(ExecutionMode mode) {
    Vm vm(fixture({
        0x03,0x40,
          0x41,0xc0,0x82,0x80,0x80,4,0x28,2,0,0x41,16,0x71,0x45,0x0d,0,
        0x0b,
        0x41,0xd4,0x82,0x80,0x80,4,0x41,0xd0,0,0x36,2,0,
        0x41,0xd8,0x82,0x80,0x80,4,0x41,16,0x36,2,0,
        0x41,0xdc,0x82,0x80,0x80,4,0x41,1,0x36,2,0,
        0x03,0x40,
          0x41,0xc0,0x82,0x80,0x80,4,0x28,2,0,0x41,16,0x71,0x45,0x0d,0,
        0x0b,0x0b}), 1, mode);
    auto& bus = vm.bus();
    bus.configure(serial_config(Protocol::uart));
    bus.store(bus.base() + 0x154, 4, 16);
    bus.store(bus.base() + 0x158, 4, 64);
    bus.store(bus.base() + 0x15c, 4, 1);
    std::vector<uint8_t> input(80);
    for (size_t i = 0; i < input.size(); ++i) input[i] = static_cast<uint8_t>(i + 1);
    bus.schedule_uart({100, 100, input});
    check(vm.run_timed(1000, 10000) == RunState::finished);
    check(bus.load(95, 1) == 80 && bus.controller_status() == 16);
    return vm.checksum();
}

static void i2c_host_measurement() {
    Simulation sim({10, 2});
    RobotConfig config{1000, 500, 1, serial_config(Protocol::i2c)};
    const auto robot = sim.add_robot(config, fixture({
        0x41,0,0x41,3,0x3a,0,0,
        0x41,1,0x41,9,0x3a,0,0,
        0x41,0xe0,0x82,0x80,0x80,4,0x41,0x21,0x36,2,0,
        0x41,0xd0,0x82,0x80,0x80,4,0x41,2,0x36,2,0,
        0x41,0xdc,0x82,0x80,0x80,4,0x41,3,0x36,2,0,
        0x0b}));
    sim.attach_i2c(robot, 0x21, {{10, 20, 30, 0, 0}, false, 3, 4});
    const auto first = sim.step();
    check(first.commands.empty() && first.measurements.size() == 1);
    const auto& measurement = first.measurements.front();
    check(measurement.robot == robot && measurement.request.address == 0x21 &&
          measurement.request.command == 9 && sim.inspect(robot).response == 1);
    sim.publish_i2c(robot, 0x21, std::array<uint8_t, 5>{11, 21, 31, 0, 0}, true);
    check(sim.step().measurements.empty());
}

static std::array<uint64_t, 2> uart_link(uint32_t workers) {
    const auto module = fixture({
        0x41,0xc4,0x82,0x80,0x80,4,0x41,42,0x36,2,0,
        0x03,0x40,
          0x41,0xc0,0x82,0x80,0x80,4,0x28,2,0,0x41,4,0x71,0x45,0x0d,0,
        0x0b,
        0x41,0xc4,0x82,0x80,0x80,4,0x41,43,0x36,2,0,
        0x03,0x40,
          0x41,0xc0,0x82,0x80,0x80,4,0x28,2,0,0x41,2,0x71,0x45,0x0d,0,
        0x0b,
        0x41,0,0x41,0xc8,0x82,0x80,0x80,4,0x28,2,0,0x36,2,0,0x0b});
    Simulation sim({10, workers, true});
    RobotConfig config{1000, 500, 1, serial_config(Protocol::uart)};
    const auto a = sim.add_robot(config, module);
    const auto b = sim.add_robot(config, module);
    sim.connect_uart(a, b);
    const auto first = sim.step();
    for (auto robot : {a, b}) {
        check(sim.inspect(robot).status == 4 && sim.inspect(robot).state == RunState::budget);
        check(sim.ram(robot)[0] == 0);
    }
    const auto second = sim.step();
    for (auto robot : {a, b}) {
        check(sim.inspect(robot).state == RunState::finished);
        check(sim.ram(robot)[0] == 42 && sim.inspect(robot).status == (4 | 2));
    }
    return {first.checksum, second.checksum};
}

int main(int argc, char** argv) {
    if (argc == 2) {
        const auto module = fixture_bytes({
            0x41,0x80,0x82,0x80,0x80,4,0x41,7,0x36,2,0,
            0x41,0x84,0x82,0x80,0x80,4,0x41,42,0x36,2,0,
            0x41,0x98,0x80,0x80,0x80,4,0x41,1,0x36,2,0,
            0x41,0xa8,0x80,0x80,0x80,4,0x41,1,0x36,2,0,
            0x41,0xa4,0x80,0x80,0x80,4,0x41,2,0x36,2,0,
            0x41,0x80,0x80,0x80,0x80,4,0x41,2,0x36,2,0,0x0b});
        std::ofstream output(argv[1], std::ios::binary);
        output.write(reinterpret_cast<const char*>(module.data()), module.size());
        output.close();
        return output ? 0 : 1;
    }
    try { debugger_test(); }
    catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    Bus bus(1, 2);
    for (unsigned width : {1, 2, 4, 8}) {
        const auto value = UINT64_MAX >> (64 - width * 8);
        bus.store(3, width, value);
        check(bus.load(3, width) == value);
    }
    bus.store(3, 4, 0x12345678);
    check(bus.load(3, 1) == 0x78 && bus.load(6, 1) == 0x12);
    bus.store(65535, 1, 42);
    expect_fault([&] { bus.store(65535, 2, 0); }, FaultKind::bounds);
    check(bus.load(65535, 1) == 42);
    expect_fault([&] { bus.load(0xffffffff, 4); }, FaultKind::unmapped);
    expect_fault([&] { bus.store(bus.base() + 1, 4, 0); }, FaultKind::alignment);
    expect_fault([&] { bus.store(bus.base(), 2, 0); }, FaultKind::width);
    check(bus.grow(1) == 1 && bus.load(65536, 8) == 0 && bus.grow(1) == UINT32_MAX);
    try { bus.connect({0, 0}, {0, 1}, 7); check(false); }
    catch (const std::invalid_argument&) {}
    bus.connect({0, 1}, {1, 0}, 7);
    bus.store(bus.base() + 0x100, 4, 7);
    bus.store(bus.base() + 0x104, 4, 42);
    check(bus.load(bus.base() + 0x108, 4) == 1);
    bus.tick();
    check(bus.load(bus.base() + 0x108, 4) == 3);
    bus.connect({0, 1}, {0, 1}, 7);
    bus.store(bus.base() + 0x104, 4, 42);
    bus.tick();
    check(bus.load(bus.base() + 0x108, 4) == 2 && bus.load(bus.base() + 0x10c, 4) == (42 ^ 0xa5));

    Vm loop(fixture({0x03,0x40,0x0c,0,0x0b,0x0b}));
    check(loop.run(10) == RunState::budget && loop.instructions() == 10);
    check(loop.run(11) == RunState::budget && loop.instructions() == 21);
    loop.bus().store(loop.bus().base(), 4, 1);
    check(loop.step(5) == RunState::budget && loop.instructions() == 23);
    check(loop.step(5) == RunState::budget && loop.instructions() == 26);
    try { fixture({0x6a,0x0b}); check(false); }
    catch (const LoadError&) {}
    try { fixture({0xfd,0x0b}); check(false); }
    catch (const LoadError&) {}

    const auto extension = fixture_bytes({0x41,0,0x41,0xff,1,0xc0,0x36,2,0,0x0b});
    try { validate(extension); check(false); }
    catch (const LoadError&) {}
    Vm extended(validate(extension, {.sign_extension = true}));
    check(extended.run(20) == RunState::finished && extended.bus().load(0,4) == UINT32_MAX);
    const auto growth = fixture({
        0x41,0,0x41,1,0x40,0,0x36,2,0,
        0x41,4,0x41,1,0x40,0,0x36,2,0,0x0b});
    Vm growing(growth, 2);
    check(growing.run(20) == RunState::finished && growing.bus().pages() == 2);
    check(growing.bus().load(0,4) == 1 && growing.bus().load(4,4) == UINT32_MAX);
    Vm capped(growth, 1);
    check(capped.run(20) == RunState::finished && capped.bus().pages() == 1);
    check(capped.bus().load(0,4) == UINT32_MAX);

    auto arithmetic = fixture({0x41,0,0x41,6,0x41,7,0x6c,0x36,2,0,0x0b});
    Vm stepped(arithmetic, 16, ExecutionMode::interpreter), straight(arithmetic);
    check(stepped.run(3) == RunState::budget && stepped.bus().load(0,4) == 0);
    check(stepped.run(3) == RunState::finished && straight.run(6) == RunState::finished);
    check(stepped.bus().load(0,4) == 42 && straight.bus().load(0,4) == 42);
    check(stepped.checksum() == straight.checksum());
#ifdef ROBOT_TEST_HAS_JIT
    check(straight.native_instructions() == 4 && stepped.native_instructions() == 0);
#endif
    for (const uint8_t op : {0x46, 0x47, 0x48, 0x49, 0x4a, 0x4b, 0x4c, 0x4d, 0x4e, 0x4f,
                             0x6a, 0x6b, 0x6c, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78}) {
        const auto module = fixture({0x41,0,0x41,0x7d,0x41,35,op,0x36,2,0,0x0b});
        Vm native(module), reference(module, 16, ExecutionMode::interpreter);
        check(native.run(1) == reference.run(1)); // Resume at an interior instruction.
        check(native.run(3) == reference.run(3));
        check(native.checksum() == reference.checksum());
        check(native.run(20) == reference.run(20));
        check(native.checksum() == reference.checksum());
#ifdef ROBOT_TEST_HAS_JIT
        check(native.native_instructions() == 3);
#endif
    }

    auto power = fixture({
        0x41,0x80,0x80,0x80,0x80,4,0x41,1,0x36,2,0,
        0x41,0x80,0x80,0x80,0x80,4,0x41,2,0x36,2,0,
        0x41,0,0x41,42,0x36,2,0,0x0b});
    Vm sleeper(power);
    check(sleeper.run(3) == RunState::budget && sleeper.bus().power() == Power::low_power);
    check(sleeper.run(5) == RunState::budget && sleeper.instructions() == 8);
    check(sleeper.run(20) == RunState::sleeping && sleeper.bus().load(0,4) == 0);
    sleeper.bus().store(sleeper.bus().base(), 4, 0);
    check(sleeper.run(20) == RunState::finished && sleeper.bus().load(0,4) == 42);
    Vm finishes_in_tick(power);
    check(finishes_in_tick.run(20) == RunState::finished &&
          finishes_in_tick.bus().power() == Power::sleep &&
          finishes_in_tick.bus().load(0,4) == 42);

    Vm transfer(fixture({
        0x41,0x80,0x82,0x80,0x80,4,0x41,7,0x36,2,0,
        0x41,0x84,0x82,0x80,0x80,4,0x41,42,0x36,2,0,0x0b}));
    transfer.bus().connect({0, 1}, {0, 1}, 7);
    check(transfer.run(20) == RunState::finished);
    check(transfer.bus().load(0x40000108, 4) == 1);
    check(transfer.bus().load(0x4000010c, 4) == 0);
    transfer.bus().tick();
    check(transfer.bus().load(0x40000108, 4) == 2);
    check(transfer.bus().load(0x4000010c, 4) == 143);
    check(transfer.bus().load(0x104, 4) == 0);

    Vm trapped(fixture({0x41,0x7f,0x28,2,1,0x1a,0x0b}));
    expect_fault([&] { trapped.run(20); }, FaultKind::unmapped);
    uart_dma_tail(true);
    uart_dma_tail(false);
    i2c_sensor_transactions();
    i2c_host_measurement();
    check(uart_guest_rearm(ExecutionMode::interpreter) == uart_guest_rearm(ExecutionMode::automatic));
    check(uart_link(1) == uart_link(2));
    device_boundaries();
    scheduling_limits();
    Simulation debug_sim({30, 2});
    const auto debug_program = fixture({0x0b});
    const auto attached = debug_sim.add_robot({}, debug_program);
    const auto detached = debug_sim.add_robot({}, debug_program);
    check(debug_sim.step().checksum == 0 && !debug_sim.inspect(attached).debug_checksum);
    debug_sim.set_debugger_attached(attached, true);
    check(debug_sim.step().checksum == 0 && debug_sim.inspect(attached).debug_checksum &&
          !debug_sim.inspect(detached).debug_checksum);
    debug_sim.set_debugger_attached(attached, false);
    debug_sim.step();
    check(!debug_sim.inspect(attached).debug_checksum);
    const auto reference = simulation_test(1);
    check(simulation_test(2) == reference && simulation_test(4) == reference);
    expect_fault([&] { trapped.run(20); }, FaultKind::unmapped);
    std::cout << "core acceptance tests passed\n";
}

