#include "robot_sim/simulation.hpp"
#include "robot_sim/worker_pool.hpp"
#include <algorithm>
#include <set>

namespace robot_sim {
Simulation::Simulation(SimulatorConfig config) : config_(config) {
    if (!config.workers || config.workers > 64 ||
        !config.ticks_per_second || config.ticks_per_second > 1000000000)
        throw std::invalid_argument("invalid worker count or tick rate");
    workers_ = std::make_unique<WorkerPool>(config.workers);
}

Simulation::~Simulation() = default;

Simulation::Robot::Robot(const RobotConfig& cfg, std::shared_ptr<const Module> module)
    : config(cfg), vm(std::move(module), cfg.ram_pages, cfg.execution, cfg.debug) {
    vm.bus().configure(cfg.controller);
    if (cfg.additional_controllers.size() >= Bus::controller_slots)
        throw std::invalid_argument("too many controllers");
    for (uint32_t i = 0; i < cfg.additional_controllers.size(); ++i)
        vm.bus().configure(cfg.additional_controllers[i], i + 1);
}

RobotId Simulation::add_robot(const RobotConfig& config, std::shared_ptr<const Module> module) {
    if (!config.active_cu_per_second || config.low_power_cu_per_second > config.active_cu_per_second ||
        !config.low_power_cu_per_second || config.active_cu_per_second > UINT64_MAX - config_.ticks_per_second ||
        config.ram_pages > 16384 || robots_.size() >= 1024 || next_id_ == UINT64_MAX)
        throw std::invalid_argument("invalid robot limits");
    robots_.try_emplace(next_id_, config, std::move(module));
    return next_id_++;
}

void Simulation::connect_uart(RobotId first, RobotId second, uint32_t first_slot, uint32_t second_slot) {
    const UartEndpoint a{first, first_slot}, b{second, second_slot};
    if (a == b || robots_.at(first).vm.bus().protocol(first_slot) != Protocol::uart ||
        robots_.at(second).vm.bus().protocol(second_slot) != Protocol::uart ||
        uart_peers_.contains(a) || uart_peers_.contains(b))
        throw std::invalid_argument("UART links require two free UART controllers");
    uart_peers_.emplace(a, b);
    try {
        uart_peers_.emplace(b, a);
    } catch (...) {
        uart_peers_.erase(a);
        throw;
    }
}

void Simulation::disconnect_uart(RobotId id, uint32_t slot) {
    auto link = uart_peers_.find({id, slot});
    if (link == uart_peers_.end()) return;
    const auto [peer, peer_slot] = link->second;
    robots_.at(id).vm.bus().clear_uart_input(slot);
    robots_.at(peer).vm.bus().clear_uart_input(peer_slot);
    uart_peers_.erase(link);
    uart_peers_.erase({peer, peer_slot});
}

std::span<const uint8_t> Simulation::i2c_registers(RobotId robot, uint8_t address, uint32_t slot) const {
    return robots_.at(robot).vm.bus().i2c_registers(address, slot);
}

void Simulation::attach_i2c(RobotId robot, uint8_t address, I2cDeviceConfig device, uint32_t slot) {
    robots_.at(robot).vm.bus().attach_i2c(address, std::move(device), slot);
}

void Simulation::publish_i2c(RobotId robot, uint8_t address, std::span<const uint8_t> registers,
                             bool measurement_done, uint32_t slot) {
    robots_.at(robot).vm.bus().publish_i2c(address, registers, measurement_done, slot);
}

bool Simulation::remove_robot(RobotId id) {
    const auto found = robots_.find(id);
    if (found == robots_.end()) return false;
    if (const auto alarm = found->second.queued_alarm) alarms_.erase({*alarm, id});
    for (uint32_t slot = 0; slot < Bus::controller_slots; ++slot) disconnect_uart(id, slot);
    robots_.erase(found);
    return true;
}

ExecutionState Simulation::execution_state(RobotId id) const {
    const auto& r=robots_.at(id);
    return {r.stats.state,r.vm.instructions(),r.vm.native_instructions(),r.stats.fault};
}

RobotSnapshot Simulation::inspect(RobotId id) const {
    const auto& robot = robots_.at(id);
    const auto& bus = robot.vm.bus();
    auto snapshot = robot.stats;
    snapshot.power = bus.power();
    snapshot.debug_stop = robot.vm.debug_stop();
    if (snapshot.debug_stop && snapshot.debug_stop->reason != DebugStopReason::trap)
        snapshot.state = RunState::paused;
    else if (snapshot.state == RunState::paused)
        snapshot.state = snapshot.power == Power::sleep ? RunState::sleeping : RunState::budget;
    else if (snapshot.state == RunState::sleeping && snapshot.power != Power::sleep)
        snapshot.state = RunState::budget;
    snapshot.instructions = robot.vm.instructions();
    snapshot.native_instructions = robot.vm.native_instructions();
    snapshot.mmio_accesses = bus.mmio_accesses();
    snapshot.alarms = bus.alarm_count();
    snapshot.ram_pages = bus.pages();
    snapshot.pending_irq = bus.pending_irq();
    snapshot.status = bus.controller_status();
    snapshot.response = bus.controller_response();
    snapshot.rtc_ns = bus.rtc_ns();
    snapshot.location = robot.vm.location();
    return snapshot;
}

void Simulation::set_debugger_attached(RobotId id, bool attached) {
    auto& robot = robots_.at(id);
    robot.debugger_attached = attached;
    if (!attached) robot.stats.debug_checksum.reset();
}

bool Simulation::set_breakpoints(RobotId id, std::span<const ExecutionLocation> locations) {
    return robots_.at(id).vm.set_breakpoints(locations);
}

bool Simulation::debug_pause(RobotId id) { return robots_.at(id).vm.debug_pause(); }

bool Simulation::debug_resume(RobotId id, uint64_t stop_id, DebugResume mode) {
    return robots_.at(id).vm.debug_resume(stop_id, mode);
}

std::optional<DebugSnapshot> Simulation::debug_snapshot(RobotId id, uint64_t stop_id) const {
    return robots_.at(id).vm.debug_snapshot(stop_id);
}

std::optional<std::vector<uint8_t>> Simulation::debug_read_ram(RobotId id, uint64_t stop_id,
                                                               size_t address, size_t count) const {
    return robots_.at(id).vm.debug_read_ram(stop_id, address, count);
}

std::span<const uint8_t> Simulation::ram(RobotId id) const { return robots_.at(id).vm.bus().ram(); }

StepResult Simulation::step(const WorldInput& input,VmProbe* probe) {
    if (probe && robots_.size()!=1) throw std::invalid_argument("probe requires one robot");
    const uint64_t nanos = 1000000000 + clock_remainder_;
    const auto elapsed = nanos / config_.ticks_per_second;
    if (elapsed > UINT64_MAX - time_ns_ || tick_ >= UINT64_MAX - UINT32_MAX)
        throw std::overflow_error("simulation clock exhausted");
    if (input.completions.size() > robots_.size() || input.irqs.size() > robots_.size())
        throw std::invalid_argument("too many boundary inputs");

    std::map<RobotId, uint32_t> irq_masks;
    for (const auto& irq : input.irqs) {
        if (!robots_.contains(irq.robot) || !irq_masks.emplace(irq.robot, irq.mask).second)
            throw std::invalid_argument("invalid or duplicate IRQ input");
    }
    std::set<RobotId> responders;
    for (const auto& response : input.completions) {
        const auto found = robots_.find(response.robot);
        if (found == robots_.end() || !responders.insert(response.robot).second ||
            !found->second.waiting || found->second.sequence != response.request ||
            (response.status != 2 && response.status != 3))
            throw std::invalid_argument("invalid completion input");
    }

    for (const auto& response : input.completions) {
        auto& robot = robots_.at(response.robot);
        const bool receive = robot.pending_direction == 1;
        const bool valid = response.status == 2 &&
            (receive ? response.payload.size() == robot.pending_bytes : response.payload.empty());
        robot.vm.bus().complete(valid ? 2 : 3, response.response, response.payload);
        robot.waiting = false;
        robot.stats.completed += valid;
        robot.stats.protocol_errors += !valid;
        if (valid) robot.stats.dma_bytes += robot.pending_bytes;
    }

    StepResult result{++tick_, time_ns_ += elapsed, 0, {}, {}};
    clock_remainder_ = nanos % config_.ticks_per_second;
    std::vector<Robot*> runnable;
    // Fleet sessions already execute inside a worker pool. Avoid per-tick
    // allocations for a single runnable VM and usually empty command list.
    const bool single=robots_.size()==1 && robots_.begin()->second.config.execution==ExecutionMode::fleet;
    Robot* only=nullptr;
    if (!single) {
        runnable.reserve(robots_.size());
        result.commands.reserve(robots_.size());
    }
    for (auto& [id, robot] : robots_) {
        auto& bus = robot.vm.bus();
        if (robot.waiting && tick_ >= robot.deadline) {
            bus.complete(4, 0);
            robot.waiting = false;
            ++robot.stats.protocol_errors;
        }
        const auto old_power = bus.power();
        const auto irq = irq_masks.find(id);
        bus.boundary(time_ns_ - elapsed, irq == irq_masks.end() ? 0 : irq->second, false);
        if (old_power == Power::sleep && bus.power() != Power::sleep) ++robot.stats.wakes;
        if (!robot.stats.fault.empty() || robot.stats.state == RunState::finished) continue;
        if (robot.vm.debug_stop()) {
            const auto rate = bus.power() == Power::active ? robot.config.active_cu_per_second
                                                          : robot.config.low_power_cu_per_second;
            if (bus.power() != Power::sleep)
                robot.remainder = (rate + robot.remainder) % config_.ticks_per_second;
            continue;
        }
        switch (bus.power()) {
        case Power::sleep:
            robot.stats.state = RunState::sleeping;
            ++robot.stats.sleeping_ticks;
            robot.stats.sleeping_ns += elapsed;
            continue;
        case Power::active:
            ++robot.stats.active_ticks;
            robot.stats.active_ns += elapsed;
            break;
        case Power::low_power:
            ++robot.stats.low_power_ticks;
            robot.stats.low_power_ns += elapsed;
            break;
        }
        if (single) only=&robot;
        else runnable.push_back(&robot);
    }
    const auto execute_robot = [&](size_t index) {
        auto& robot = *(single ? only : runnable[index]);
        const auto rate = robot.vm.bus().power() == Power::active ?
            robot.config.active_cu_per_second : robot.config.low_power_cu_per_second;
        const auto total = rate + robot.remainder;
        robot.remainder = total % config_.ticks_per_second;
        try {
            robot.stats.state = robot.vm.run_timed(total / config_.ticks_per_second, elapsed,probe);
        } catch (const Fault& fault) {
            robot.stats.fault = fault.what();
            robot.stats.memory_fault = fault.kind;
            robot.stats.fault_address = fault.address;
        } catch (const std::exception& fault) {
            robot.stats.fault = fault.what();
        }
    };
    if (only) execute_robot(0);
    else workers_->parallel_for(runnable.size(), execute_robot);
    uint64_t hash = 14695981039346656037ull;
    auto mix = [&](uint64_t value) {
        for (int i = 0; i < 8; ++i) {
            hash = (hash ^ (value & 255)) * 1099511628211ull;
            value >>= 8;
        }
    };
    mix(tick_);
    mix(time_ns_);
    for (auto& [id, robot] : robots_) {
        const auto errors = robot.vm.bus().routing_errors();
        if (auto transfer = robot.vm.bus().take_request()) {
            ++robot.stats.transactions;
            robot.waiting = true;
            robot.deadline = tick_ + robot.config.controller->timeout_ticks;
            robot.pending_bytes = transfer->dma_size;
            robot.pending_direction = transfer->direction;
            result.commands.push_back({id, ++robot.sequence, std::move(*transfer)});
        }
        const auto rejected = robot.vm.bus().routing_errors() - errors;
        robot.stats.protocol_errors += rejected;
        robot.stats.transactions += rejected;
        const auto alarm = robot.vm.bus().alarm_deadline();
        if (alarm != robot.queued_alarm) {
            if (robot.queued_alarm) alarms_.erase({*robot.queued_alarm, id});
            if (alarm) alarms_.emplace(*alarm, id);
            robot.queued_alarm = alarm;
        }
    }
    while (!alarms_.empty() && alarms_.begin()->first <= time_ns_) {
        const auto id = alarms_.begin()->second;
        alarms_.erase(alarms_.begin());
        auto& robot = robots_.at(id);
        robot.queued_alarm.reset();
        const auto previous_power = robot.vm.bus().power();
        robot.vm.bus().boundary(time_ns_, 0);
        if (previous_power == Power::sleep && robot.vm.bus().power() != Power::sleep)
            ++robot.stats.wakes;
    }
    for (auto& [id, robot] : robots_) {
        auto& bus = robot.vm.bus();
        const auto previous_power = bus.power();
        bus.boundary(time_ns_, 0, false);
        if (previous_power == Power::sleep && bus.power() != Power::sleep) ++robot.stats.wakes;
    }
    // The only cross-worker UART handoff is at the tick boundary. Preserve wire spacing.
    for (auto& [id, robot] : robots_) {
        auto& bus = robot.vm.bus();
        for (uint32_t slot = 0; slot <= robot.config.additional_controllers.size(); ++slot) {
            if (bus.protocol(slot) == Protocol::i2c) {
                for (const auto& request : bus.take_measurements(slot))
                    result.measurements.push_back({id, request});
            }
            if (bus.protocol(slot) != Protocol::uart) continue;
            auto bytes = bus.take_uart_output(slot);
            const auto peer = uart_peers_.find({id, slot});
            if (peer == uart_peers_.end()) continue;
            const auto [peer_id, peer_slot] = peer->second;
            for (auto& run : bytes) {
                const auto offset = run.first_ns - (time_ns_ - elapsed);
                const auto length = run.byte_ns * (run.bytes.size() - 1);
                if (offset + length > UINT64_MAX - time_ns_)
                    throw std::overflow_error("UART delivery clock exhausted");
                run.first_ns = time_ns_ + offset;
                robots_.at(peer_id).vm.bus().schedule_uart(std::move(run), peer_slot);
            }
        }
    }
    for (auto& [id, robot] : robots_) {
        if (!config_.checksum_every_tick && !robot.debugger_attached) continue;
        const auto vm_checksum = robot.vm.checksum();
        if (robot.debugger_attached) robot.stats.debug_checksum = vm_checksum;
        if (config_.checksum_every_tick) {
            mix(id);
            for (uint32_t slot = 0; slot <= robot.config.additional_controllers.size(); ++slot) {
                if (robot.vm.bus().protocol(slot) != Protocol::uart) continue;
                const auto peer = uart_peers_.find({id, slot});
                mix(peer == uart_peers_.end() ? 0 : peer->second.first);
                if (slot || (peer != uart_peers_.end() && peer->second.second))
                    mix(peer == uart_peers_.end() ? 0 : peer->second.second);
            }
            mix(robot.remainder);
            mix(robot.sequence);
            mix(robot.waiting ? robot.deadline : 0);
            mix(vm_checksum);
        }
    }
    if (config_.checksum_every_tick) result.checksum = hash;
    return result;
}
}
