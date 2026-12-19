#pragma once
#include "robot_sim/bus.hpp"
#include <memory>
#include <span>
#include <exception>
#include <compare>
#include <optional>
#include <vector>

namespace robot_sim {
struct Module;
struct LoadError : std::runtime_error { using std::runtime_error::runtime_error; };
struct WasmFeatures { bool sign_extension = false; };
std::shared_ptr<const Module> validate(std::span<const uint8_t> bytes, WasmFeatures features = {});
enum class RunState { finished, budget, sleeping, paused };
enum class ExecutionMode { automatic, interpreter, fleet };
// Optional single-session diagnostics, accumulated across calls.
struct VmProbe {
    uint64_t run_ns=0, block_ns=0, blocks=0, mmio_ns=0, mmio=0, memory_ops=0;
};
struct ExecutionLocation {
    size_t function, instruction;
    auto operator<=>(const ExecutionLocation&) const = default;
};

enum class DebugMode { disabled, enabled, stop_on_entry };
enum class DebugResume { run, step_into, step_over, step_out };
enum class DebugStopReason { entry, pause, breakpoint, step, trap };
struct DebugStop {
    uint64_t id;
    DebugStopReason reason;
    ExecutionLocation location;
};
struct DebugInstruction { uint32_t wasm_offset; uint8_t opcode; };
// Both indices in ExecutionLocation are zero-based. Offsets are from the module start.
std::vector<DebugInstruction> debug_instructions(const Module& module, size_t function);
size_t debug_function_count(const Module& module);

struct DebugFrame {
    ExecutionLocation location; // Suspended callers show their return location.
    std::vector<uint32_t> locals, operands;
    bool irq;
};
struct DebugSnapshot {
    DebugStop stop;
    uint64_t instructions;
    std::vector<DebugFrame> frames; // Innermost first.
    std::vector<uint32_t> globals;
};

class Vm {
public:
    explicit Vm(std::shared_ptr<const Module> module, uint32_t ram_cap = 16,
                ExecutionMode mode = ExecutionMode::automatic,
                DebugMode debug = DebugMode::disabled);
    RunState run(uint64_t budget);
    RunState run_timed(uint64_t budget, uint64_t duration_ns, VmProbe* probe=nullptr);
    RunState step(uint32_t active_units);
    Bus& bus() { return bus_; }
    const Bus& bus() const { return bus_; }
    uint64_t instructions() const { return instructions_; }
    uint64_t native_instructions() const { return native_instructions_; }
    uint64_t checksum() const;
    std::optional<ExecutionLocation> location() const;
    // Call at a quiescent boundary. Stop IDs are scoped to this VM.
    // Replaces the entire list. Invalid locations leave the previous list in place.
    bool set_breakpoints(std::span<const ExecutionLocation> locations);
    std::optional<DebugStop> debug_stop() const;
    bool debug_pause();
    bool debug_resume(uint64_t stop_id, DebugResume mode = DebugResume::run);
    std::optional<DebugSnapshot> debug_snapshot(uint64_t stop_id) const;
    // Reads current RAM at the tick boundary, including any device writes since the stop.
    std::optional<std::vector<uint8_t>> debug_read_ram(uint64_t stop_id, size_t address,
                                                       size_t count) const;
private:
    template<bool Fast,bool Measure>
    RunState run_loop(uint64_t budget,uint64_t duration_ns,VmProbe* probe);
    struct Frame { size_t function, pc, stack_base; std::vector<uint32_t> locals; };
    void call(size_t function);
    void stop_debugger(DebugStopReason reason, ExecutionLocation location);
    struct DebugState {
        std::vector<ExecutionLocation> breakpoints;
        std::optional<DebugStop> stop;
        std::optional<ExecutionLocation> skip_breakpoint;
        DebugResume resume = DebugResume::run;
        uint64_t stop_id = 0, start_instructions = 0;
        size_t start_depth = 0;
    };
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
    std::optional<DebugState> debug_;
};
}

