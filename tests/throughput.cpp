#include "robot_sim/simulation.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <string_view>

using namespace robot_sim;

namespace {
constexpr uint32_t ticks_per_second = 30;
constexpr uint32_t default_cu_per_second = 900000;
constexpr uint32_t warmup_ticks = 30;

std::shared_ptr<const Module> workload(uint32_t variant, uint8_t pages) {
    std::vector<uint8_t> bytes{
        0, 'a', 's', 'm', 1, 0, 0, 0,
        1, 4, 1, 0x60, 0, 0, // () -> ()
        3, 2, 1, 0,          // One function of that type
        5, 4, 1, 1, pages, std::max(uint8_t{1}, pages),
        7, 17, 1, 13, 'r','o','b','o','t','_','m','a','i','n','_','v','1', 0, 0,
    };
    constexpr std::array<uint8_t, 4> arithmetic{0x6a, 0x6b, 0x6c, 0x73};
    std::vector<uint8_t> body{1, 1, 0x7f, 0x03, 0x40, 0x20, 0}; // i32 local, loop, local.get
    for (unsigned i = 0; i < 12; ++i) {
        // Two seven-bit chunks give each robot its own constants at the same instruction count.
        const auto constant = variant + i + 1;
        body.insert(body.end(), {0x41, uint8_t(0x80 | (constant & 0x7f)),
                                uint8_t(constant >> 7), arithmetic[(variant + i) % arithmetic.size()]});
    }
    body.insert(body.end(), {0x21, 0, 0x0c, 0, 0x0b, 0x0b}); // local.set, br, end, end
    // The fixed body and code section both fit in a single unsigned LEB128 byte.
    bytes.insert(bytes.end(), {10, uint8_t(body.size() + 2), 1, uint8_t(body.size())});
    bytes.insert(bytes.end(), body.begin(), body.end());
    return validate(bytes);
}

using GuestBytes = std::vector<uint8_t>;

GuestBytes read_guest(const char* path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error(std::string("could not open ") + path);
    return GuestBytes(std::istreambuf_iterator<char>(file), {});
}

void measure(bool shared, uint32_t robots, uint32_t workers, uint32_t ticks,
             uint32_t cu_per_second, uint8_t pages, const std::vector<GuestBytes>& guests) {
    Simulation simulation({ticks_per_second, workers});
    RobotConfig config;
    config.active_cu_per_second = cu_per_second;
    config.low_power_cu_per_second = std::min<uint64_t>(config.low_power_cu_per_second, cu_per_second);
    config.ram_pages = std::max(uint8_t{1}, pages);
    std::vector<std::shared_ptr<const Module>> modules;
    if (guests.empty()) {
        modules.push_back(workload(0, pages));
    } else if (shared) {
        for (const auto& guest : guests) modules.push_back(validate(guest));
    }
    std::vector<RobotId> ids;
    for (uint32_t i = 0; i < robots; ++i) {
        const auto module = shared ? modules[i % modules.size()]
            : guests.empty() ? workload(i, pages) : validate(guests[i % guests.size()]);
        ids.push_back(simulation.add_robot(config, module));
    }

    for (uint32_t i = 0; i < warmup_ticks; ++i) simulation.step();
    std::vector<RobotSnapshot> before;
    for (const auto id : ids) before.push_back(simulation.inspect(id));

    using Clock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::duration<double, std::milli>;
    constexpr double tick_budget_ms = 1000.0 / ticks_per_second;
    std::vector<double> tick_ms;
    tick_ms.reserve(ticks);
    const auto start = Clock::now();
    auto previous = start;
    for (uint32_t i = 0; i < ticks; ++i) {
        simulation.step();
        const auto now = Clock::now();
        tick_ms.push_back(Milliseconds(now - previous).count());
        previous = now;
    }
    const std::chrono::duration<double> elapsed = previous - start;
    std::sort(tick_ms.begin(), tick_ms.end());
    const auto deadline_misses = tick_ms.end() -
        std::upper_bound(tick_ms.begin(), tick_ms.end(), tick_budget_ms);
    const auto p99 = tick_ms[(size_t{ticks} * 99 + 99) / 100 - 1];
    const auto expected = uint64_t{cu_per_second} * (warmup_ticks + ticks) / ticks_per_second -
                          uint64_t{cu_per_second} * warmup_ticks / ticks_per_second;

    uint64_t instructions = 0, native = 0;
    for (size_t i = 0; i < ids.size(); ++i) {
        const auto after = simulation.inspect(ids[i]);
        const auto executed = after.instructions - before[i].instructions;
        if (!after.fault.empty()) throw std::runtime_error(after.fault);
        if (after.state != RunState::budget || executed != expected)
            throw std::runtime_error("robot did not consume its full instruction budget");
        instructions += executed;
        native += after.native_instructions - before[i].native_instructions;
    }
    std::cout << (shared ? "shared" : "distinct") << ',' << robots << ',' << workers << ','
              << ticks << ',' << instructions << ',' << std::fixed << std::setprecision(3)
              << elapsed.count() << ',' << instructions / elapsed.count() / 1e6 << ','
              << static_cast<double>(instructions) / elapsed.count() / 1e6 / robots << ','
              << 100.0 * native / instructions << ',' << cu_per_second << ','
              << static_cast<unsigned>(pages) << ',' << elapsed.count() * 1000 / ticks << ','
              << p99 << ',' << tick_ms.back() << ',' << deadline_misses << '\n';
}

uint32_t argument(std::string_view text, uint32_t min, uint32_t max) {
    uint32_t value = 0;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size() || value < min || value > max)
        throw std::invalid_argument("argument out of range");
    return value;
}
}

int main(int argc, char** argv) try {
    constexpr auto usage = "Usage: robot_sim_bench [robots 1..1024] [workers 1..64] [ticks 1..1000000] "
                           "[shared|distinct] [CU/s 30..10000000] [RAM pages 0..127] [guest.wasm ...]\n";
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        std::cout << usage;
        return 0;
    }
    const auto robots = argc > 1 ? argument(argv[1], 1, 1024) : 16;
    const auto workers = argc > 2 ? argument(argv[2], 1, 64) : 1;
    const auto ticks = argc > 3 ? argument(argv[3], 1, 1000000) : 120;
    const std::string_view workload = argc > 4 ? argv[4] : "";
    if (argc > 4 && workload != "shared" && workload != "distinct")
        throw std::invalid_argument(usage);
    const auto cu = argc > 5 ? argument(argv[5], 30, 10000000) : default_cu_per_second;
    const auto pages = argc > 6 ? static_cast<uint8_t>(argument(argv[6], 0, 127)) : uint8_t{0};
    std::vector<GuestBytes> guests;
    for (int i = 7; i < argc; ++i) guests.push_back(read_guest(argv[i]));
    if (!guests.empty() && pages == 0)
        throw std::invalid_argument("provide a positive RAM limit for guest modules");
    std::cout << "workload,robots,workers,ticks,wasm_instructions,seconds,total_MIPS,per_robot_MIPS,jit_pct,"
                 "cu_per_second,ram_pages,mean_tick_ms,p99_tick_ms,max_tick_ms,deadline_misses\n";
    if (workload != "distinct") measure(true, robots, workers, ticks, cu, pages, guests);
    if (workload != "shared") measure(false, robots, workers, ticks, cu, pages, guests);
    return 0;
} catch (const std::exception& error) {
    std::cerr << "robot_sim_bench: " << error.what() << '\n';
    return 1;
}
