#include "robot_sim/simulation.hpp"

#include <charconv>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <string_view>

using namespace robot_sim;

namespace {
constexpr uint32_t irq_mask = 1;
constexpr uint32_t tick_rate = 30;
constexpr uint32_t warmup_ticks = 30;
constexpr size_t event_counter = 64;
using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::duration<double, std::milli>;

std::shared_ptr<const Module> load(const char* path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error(std::string("could not open ") + path);
    const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(file)), {});
    return validate(bytes);
}

uint32_t number(std::string_view text, uint32_t minimum, uint32_t maximum) {
    uint32_t value = 0;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size() || value < minimum || value > maximum)
        throw std::invalid_argument("numeric argument out of range");
    return value;
}

void measure(const std::shared_ptr<const Module>& module, bool sleep, uint32_t robots,
             uint32_t workers, uint32_t ticks, uint32_t period, uint32_t cu) {
    Simulation sim({tick_rate, workers});
    RobotConfig config;
    config.active_cu_per_second = cu;
    config.low_power_cu_per_second = cu;
    config.ram_pages = 1;
    WorldInput event;
    const WorldInput idle;
    for (uint32_t i = 0; i < robots; ++i)
        event.irqs.push_back({sim.add_robot(config, module), irq_mask});
    for (uint32_t i = 0; i < warmup_ticks; ++i)
        sim.step();

    uint64_t before = 0;
    for (const auto& irq : event.irqs) before += sim.inspect(irq.robot).instructions;
    Milliseconds idle_time{}, event_time{};
    for (uint32_t tick = 1; tick <= ticks; ++tick) {
        const bool raise = tick % period == 0;
        const auto start = Clock::now();
        sim.step(raise ? event : idle);
        (raise ? event_time : idle_time) += Clock::now() - start;
    }

    const auto events = ticks / period;
    uint64_t instructions = 0;
    for (const auto& irq : event.irqs) {
        const auto snapshot = sim.inspect(irq.robot);
        if (!snapshot.fault.empty()) throw std::runtime_error(snapshot.fault);
        const auto ram = sim.ram(irq.robot);
        uint32_t acknowledged = 0;
        for (unsigned byte = 0; byte < 4; ++byte)
            acknowledged |= uint32_t{ram[event_counter + byte]} << (byte * 8);
        if (acknowledged != events || snapshot.wakes != (sleep ? events : 0) ||
            snapshot.power != (sleep ? Power::sleep : Power::active))
            throw std::runtime_error("guest did not acknowledge every event as expected");
        instructions += snapshot.instructions;
    }
    std::cout << (sleep ? "sleep_irq" : "busy_wait") << ',' << robots << ',' << workers << ','
              << cu << ',' << ticks << ',' << period << ',' << events << ','
              << std::fixed << std::setprecision(4) << (idle_time + event_time).count() / ticks << ',';
    if (ticks != events) std::cout << idle_time.count() / (ticks - events);
    std::cout << ',';
    if (events) std::cout << event_time.count() / events;
    std::cout << ',' << instructions - before << '\n';
}
}

int main(int argc, char** argv) try {
    if (argc < 3 || argc > 8)
        throw std::invalid_argument("Usage: robot_wait_bench poll.wasm irq.wasm "
                                    "[robots] [workers] [ticks] [event period in ticks] [CU/s]");
    const auto robots = argc > 3 ? number(argv[3], 1, 1024) : 100;
    const auto workers = argc > 4 ? number(argv[4], 1, 64) : 4;
    const auto ticks = argc > 5 ? number(argv[5], 1, 1000000) : 600;
    const auto period = argc > 6 ? number(argv[6], 1, ticks) : std::min(30u, ticks);
    const auto cu = argc > 7 ? number(argv[7], 3000, 10000000) : 50000;
    std::cout << "mode,robots,workers,cu_per_second,ticks,event_period,event_ticks,"
                 "mean_tick_ms,idle_tick_ms,event_tick_ms,wasm_instructions\n";
    measure(load(argv[1]), false, robots, workers, ticks, period, cu);
    measure(load(argv[2]), true, robots, workers, ticks, period, cu);
    return 0;
} catch (const std::exception& error) {
    std::cerr << "robot_wait_bench: " << error.what() << '\n';
    return 1;
}
