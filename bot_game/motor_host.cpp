#include "robot_sim/mock_devices.hpp"
#include <algorithm>
#include <array>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <atomic>
using std::atomic_signal_fence;
using std::memory_order_seq_cst;
#include "c/robot_radio.h"
#include <iostream>
#include <iterator>

namespace {
using namespace robot_sim;

void print_values(std::ostream& out, const std::vector<uint32_t>& values) {
    out << '[';
    for (size_t i = 0; i < values.size(); ++i)
        out << (i ? "," : "") << values[i];
    out << ']';
}

std::string debug_request(std::istream& request, Simulation& sim, RobotId robot,
                          const Module& module) {
    constexpr auto invalid = R"({"ok":false,"error":"invalid debug request or state"})";
    std::string command;
    request >> command;
    std::ostringstream out;
    if (command == "inspect") {
        const auto status = sim.inspect(robot);
        out << R"({"ok":true,"finished":)" << std::boolalpha << (status.state == RunState::finished)
            << R"(,"faulted":)" << !status.fault.empty() << R"(,"stop":)";
        if (!status.debug_stop) {
            out << "null}";
        } else {
            const auto& stop = *status.debug_stop;
            const auto state = sim.debug_snapshot(robot, stop.id).value();
            constexpr std::array reasons{"entry", "pause", "breakpoint", "step", "trap"};
            out << R"({"id":")" << stop.id << R"(","reason":")" << reasons[size_t(stop.reason)]
                << R"(","instructions":")" << state.instructions << R"(","globals":)";
            print_values(out, state.globals);
            out << R"(,"frames":[)";
            for (size_t i = 0; i < state.frames.size(); ++i) {
                const auto& frame = state.frames[i];
                out << (i ? "," : "") << R"({"function":)" << frame.location.function
                    << R"(,"instruction":)" << frame.location.instruction
                    << R"(,"irq":)" << frame.irq << R"(,"locals":)";
                print_values(out, frame.locals);
                out << R"(,"operands":)";
                print_values(out, frame.operands);
                out << '}';
            }
            out << "]}}";
        }
    } else if (command == "pause") {
        return sim.debug_pause(robot) ? R"({"ok":true})" : invalid;
    } else if (command == "resume") {
        uint64_t id;
        std::string mode;
        if (!(request >> id >> mode)) return invalid;
        constexpr std::array names{"run", "into", "over", "out"};
        const auto match = std::ranges::find(names, mode);
        if (match == names.end()) return invalid;
        return sim.debug_resume(robot, id, DebugResume(match - names.begin()))
            ? R"({"ok":true})" : invalid;
    } else if (command == "breakpoints") {
        size_t count;
        if (!(request >> count) || count > 4096) return invalid;
        std::vector<ExecutionLocation> locations(count);
        for (auto& [function, instruction] : locations)
            if (!(request >> function >> instruction)) return invalid;
        return sim.set_breakpoints(robot, locations) ? R"({"ok":true})" : invalid;
    } else if (command == "code") {
        size_t function;
        if (!(request >> function) || function >= debug_function_count(module)) return invalid;
        const auto instructions = debug_instructions(module, function);
        out << R"({"ok":true,"instructions":[)";
        for (size_t i = 0; i < instructions.size(); ++i)
            out << (i ? "," : "") << '[' << instructions[i].wasm_offset << ','
                << unsigned(instructions[i].opcode) << ']';
        out << "]}";
    } else if (command == "functions") {
        out << R"({"ok":true,"count":)" << debug_function_count(module) << '}';
    } else if (command == "ram") {
        uint64_t id;
        size_t address, count;
        if (!(request >> id >> address >> count)) return invalid;
        const auto bytes = sim.debug_read_ram(robot, id, address, count);
        if (!bytes) return invalid;
        out << R"({"ok":true,"hex":")" << std::hex << std::setfill('0');
        for (const auto byte : *bytes) out << std::setw(2) << unsigned(byte);
        out << R"("})";
    } else {
        return invalid;
    }
    return out.str();
}
}

int main(int argc, char** argv) {
    using namespace robot_sim;
    try {
        const bool debug = argc == 3 && std::string_view(argv[2]) == "--debug";
        if (argc != 2 && !debug) throw std::invalid_argument("expected guest path and optional --debug");
        std::ifstream file(argv[1], std::ios::binary);
        if (!file) throw std::runtime_error("cannot open guest");
        const std::vector<uint8_t> bytes{std::istreambuf_iterator<char>(file), {}};
        Simulation simulator({60, 1});
        RobotConfig config;
        config.ram_pages = 1;
        config.controller = ControllerConfig{.protocol = Protocol::i2c, .dma_max_bytes = 64,
                                              .bytes_per_second = 1000000};
        config.debug = debug ? DebugMode::stop_on_entry : DebugMode::disabled;
        const auto module = validate(bytes);
        const auto robot = simulator.add_robot(config, module);
        const MockMotor left(simulator, robot, {}, 0x30);
        const MockMotor right(simulator, robot, {}, 0x31);
        constexpr uint8_t radio_address = 0x32;
        simulator.attach_i2c(robot, radio_address,
                             I2cDeviceConfig{std::vector<uint8_t>(ROBOT_RADIO_MAX_FRAME)});
        unsigned tick = 0;
        uint16_t sequence = 0;
        for (std::string line; std::getline(std::cin, line);) {
            std::istringstream request(line);
            std::string command;
            request >> command;
            if (command == "debug") {
                std::cout << (debug ? debug_request(request, simulator, robot, *module)
                                    : R"({"ok":false,"error":"debugging disabled"})") << std::endl;
                continue;
            }
            int left_input, right_input;
            if (command != "tick" || !(request >> left_input >> right_input) ||
                left_input < -1000 || left_input > 1000 ||
                right_input < -1000 || right_input > 1000)
                throw std::invalid_argument("expected tick and two normalized track values");
            if (tick++ % 3 == 0) {
                std::array<uint8_t, ROBOT_RADIO_MAX_FRAME> frame{};
                robot_radio_encode(ROBOT_RADIO_DRIVE, sequence++,
                                   left_input + 1000, right_input + 1000, frame.data());
                simulator.publish_i2c(robot, radio_address, frame);
            }
            simulator.step();
            const auto state = simulator.inspect(robot);
            if (!debug && !state.fault.empty()) throw std::runtime_error(state.fault);
            const bool finished = state.state == RunState::finished || !state.fault.empty();
            std::cout << (finished ? 0 : left.commanded_rpm()) << ' '
                      << (finished ? 0 : right.commanded_rpm()) << std::endl;
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}


