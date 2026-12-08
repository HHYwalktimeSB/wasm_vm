#include "robot_sim/mock_devices.hpp"
#include <fstream>
#include <iostream>
#include <iterator>

using namespace robot_sim;

static auto load_guest(const char* path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("cannot open guest module");
    const std::vector<uint8_t> wasm{std::istreambuf_iterator<char>(input), {}};
    return validate(wasm);
}

static bool finished(const Simulation& sim, RobotId robot) {
    const auto snapshot = sim.inspect(robot);
    if (!snapshot.fault.empty()) throw std::runtime_error(snapshot.fault);
    return snapshot.state == RunState::finished;
}

static RobotConfig configure(Protocol protocol) {
    RobotConfig config;
    config.ram_pages = 1;
    config.controller = ControllerConfig{.protocol = protocol, .dma_max_bytes = 64,
                                         .bytes_per_second = 1000000};
    return config;
}

static void test_i2c(const char* path, bool expect_sleep = false) {
    Simulation sim({100, 1});
    const auto robot = sim.add_robot(configure(Protocol::i2c), load_guest(path));
    const MockMotor motor(sim, robot, {.measured_rpm = -90, .status = 3});
    MockRadar radar(sim, robot, {.distance_cm = 725, .bearing_degrees = -17, .latency_ticks = 3});
    for (int tick = 0; tick < 20; ++tick) {
        radar.after_step(sim.step());
        if (!finished(sim, robot)) continue;
        if (motor.commanded_rpm() != -120 || radar.last_heading() != 30)
            throw std::runtime_error("mock devices did not observe the expected commands");
        const auto snapshot = sim.inspect(robot);
        if (expect_sleep && (snapshot.sleeping_ticks < 2 || snapshot.wakes != 1))
            throw std::runtime_error("Python guest did not sleep and wake via the RTC");
        return;
    }
    throw std::runtime_error("I2C guest did not finish");
}

static void test_uart(const char* path) {
    Simulation sim({100, 2});
    const auto config = configure(Protocol::uart);
    const auto guest = load_guest(path);
    const auto a = sim.add_robot(config, guest);
    const auto b = sim.add_robot(config, guest);
    sim.connect_uart(a, b);
    for (int tick = 0; tick < 10; ++tick) {
        sim.step();
        const bool a_done = finished(sim, a);
        const bool b_done = finished(sim, b);
        if (a_done && b_done) return;
    }
    throw std::runtime_error("UART guests did not finish");
}

static uint64_t test_irq(const char* path, ExecutionMode mode) {
    Vm vm(load_guest(path), 1, mode);
    auto& bus = vm.bus();
    bus.configure(configure(Protocol::uart).controller);
    const auto base = bus.base();
    bus.store(base + 0x154, 4, 8192);
    bus.store(base + 0x158, 4, 1);
    bus.store(base + 0x15c, 4, 1);
    bus.schedule_uart({2000, 4000, {42, 43}});
    if (vm.run_timed(40, 4000) != RunState::budget ||
        !vm.location() ||
        bus.ram()[8192] != 42 || bus.pending_irq() != 0)
        throw std::runtime_error("IRQ handler failed to suspend at the tick boundary");
    if (vm.run_timed(100, 10000) != RunState::finished || bus.pending_irq() != 0)
        throw std::runtime_error("IRQ handler failed to return and deliver the queued event");
    return vm.checksum();
}

int main(int argc, char** argv) {
    try {
        if (argc == 2) {
            test_i2c(argv[1], true);
            return 0;
        }
        if (argc != 4) throw std::invalid_argument("expected I2C, UART and IRQ guest module paths");
        test_i2c(argv[1]);
        test_uart(argv[2]);
        if (test_irq(argv[3], ExecutionMode::automatic) !=
            test_irq(argv[3], ExecutionMode::interpreter))
            throw std::runtime_error("IRQ delivery diverged between execution modes");
        std::cout << "C controller and mock device drivers passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
