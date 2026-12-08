#pragma once
#include "robot_sim/bus.hpp"
#include <memory>
#include <span>
#include <exception>

namespace robot_sim {
struct Module;
struct LoadError : std::runtime_error { using std::runtime_error::runtime_error; };
struct WasmFeatures { bool sign_extension = false; };
std::shared_ptr<const Module> validate(std::span<const uint8_t> bytes, WasmFeatures features = {});
enum class RunState { finished, budget, sleeping };
enum class ExecutionMode { automatic, interpreter };
struct ExecutionLocation { size_t function, instruction; };

class Vm {
public:
    explicit Vm(std::shared_ptr<const Module> module, uint32_t ram_cap = 16,
                ExecutionMode mode = ExecutionMode::automatic);
    RunState run(uint64_t budget);
    RunState run_timed(uint64_t budget, uint64_t duration_ns);
    RunState step(uint32_t active_units);
    Bus& bus() { return bus_; }
    const Bus& bus() const { return bus_; }
    uint64_t instructions() const { return instructions_; }
    uint64_t native_instructions() const { return native_instructions_; }
    uint64_t checksum() const;
    std::optional<ExecutionLocation> location() const;
private:
    struct Frame { size_t function, pc, stack_base; std::vector<uint32_t> locals; };
    void call(size_t function);
    std::shared_ptr<const Module> module_;
    Bus bus_;
    std::vector<uint32_t> stack_, globals_;
    std::vector<Frame> frames_;
    uint64_t instructions_ = 0;
    uint64_t native_instructions_ = 0;
    ExecutionMode mode_;
    unsigned half_cu_ = 0;
    size_t irq_frame_depth_ = 0;
    std::exception_ptr trap_;
};
}

