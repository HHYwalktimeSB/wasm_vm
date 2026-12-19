#include <string>
#include <algorithm>
#include <utility>
#include "robot_sim/bus.hpp"
#include "checksum.hpp"

namespace robot_sim {
Fault::Fault(FaultKind kind, uint64_t address)
    : std::runtime_error("memory fault " + std::to_string(static_cast<int>(kind)) +
                         " at " + std::to_string(address)), kind(kind), address(address) {}

Bus::Bus(uint32_t initial, uint32_t maximum, uint32_t base)
    : maximum_(maximum), base_(base) {
    if (initial > maximum || uint64_t(maximum) * page_size > base ||
        base % 4 || uint64_t(base) + 0x200 > (uint64_t{1} << 32))
        throw std::invalid_argument("invalid RAM or controller mapping");
    ram_.resize(size_t(initial) * page_size);
}

uint32_t Bus::pages() const { return static_cast<uint32_t>(ram_.size() / page_size); }

uint32_t Bus::grow(uint32_t delta) {
    const auto previous = pages();
    if (delta > maximum_ - previous) return UINT32_MAX;
    try { ram_.resize(size_t(previous + delta) * page_size); }
    catch (const std::bad_alloc&) { return UINT32_MAX; }
    catch (const std::length_error&) { return UINT32_MAX; }
    return previous;
}

bool Bus::in_ram(uint64_t address, unsigned width) const {
    if (width != 1 && width != 2 && width != 4 && width != 8)
        throw Fault(FaultKind::width, address);
    if (address >= base_) return false;
    if (address >= ram_.size() || width > ram_.size() - address)
        throw Fault(FaultKind::bounds, address);
    return true;
}

uint32_t Bus::mmio_offset(uint64_t address, unsigned width) const {
    if (address - base_ >= (controller_slots + 1) * controller_stride)
        throw Fault(FaultKind::unmapped, address);
    const auto offset = static_cast<uint32_t>(address - base_);
    const auto slot = offset < 0x100 ? 0 : (offset - 0x100) / controller_stride;
    if (slot && !serial_controllers_[slot]) throw Fault(FaultKind::unmapped, address);
    if (width != 4) throw Fault(FaultKind::width, address);
    if (address % 4) throw Fault(FaultKind::alignment, address);
    if (offset >= 0x100) {
        const auto reg = offset - slot * controller_stride;
        if (serial_controllers_[slot] ? reg < 0x140
                                      : !enabled_ || reg >= 0x140 || (reg >= 0x120 && !dma_limit_))
            throw Fault(FaultKind::register_access, address);
    }
    ++accesses_;
    return offset;
}

uint64_t Bus::load(uint64_t address, unsigned width) const {
    if (in_ram(address, width)) {
        uint64_t result = 0;
        for (unsigned i = 0; i < width; ++i)
            result |= uint64_t(ram_[size_t(address) + i]) << (8 * i);
        return result;
    }
    const auto offset = mmio_offset(address, width);
    if (offset >= 0x140) {
        const auto slot = (offset - 0x100) / controller_stride;
        return serial_at(slot).serial_load(offset - slot * controller_stride);
    }
    switch (offset) {
    case 0x00: return static_cast<uint32_t>(power_);
    case 0x10: return static_cast<uint32_t>(time_ns_);
    case 0x14: return time_ns_ >> 32;
    case 0x18: return static_cast<uint32_t>(alarm_shadow_);
    case 0x1c: return alarm_shadow_ >> 32;
    case 0x20: return pending_irq();
    case 0x24: return wake_mask_;
    case 0x28: return alarm_armed_;
    case 0x2c: return irq_enable_;
    case 0x30: return gpio_;
    case 0x100: return target_;
    case 0x108: return status_;
    case 0x10c: return response_;
    case 0x120: return dma_address_;
    case 0x124: return dma_size_;
    default: throw Fault(FaultKind::register_access, address);
    }
}

void Bus::store(uint64_t address, unsigned width, uint64_t value) {
    if (in_ram(address, width)) {
        for (unsigned i = 0; i < width; ++i)
            ram_[size_t(address) + i] = static_cast<uint8_t>(value >> (8 * i));
        return;
    }
    const auto word = static_cast<uint32_t>(value);
    const auto offset = mmio_offset(address, width);
    if (offset >= 0x140) {
        const auto slot = (offset - 0x100) / controller_stride;
        const auto reg = offset - slot * controller_stride;
        serial_at(slot).serial_store(reg, word, ram_);
        if (reg == 0x15c && word == 0) irq_ &= ~(0x1f0u << (5 * slot));
        return;
    }
    switch (offset) {
    case 0x00:
        if (word > 2) break;
        power_ = static_cast<Power>(word);
        return;
    case 0x20:
        irq_ &= ~word;
        for (uint32_t slot = 0; slot < controller_slots; ++slot)
            if (auto& controller = serial_controllers_[slot])
                controller->irq_ &= ~(word >> (5 * slot));
        return;
    case 0x18: alarm_shadow_ = (alarm_shadow_ & 0xffffffff00000000ull) | word; return;
    case 0x1c: alarm_shadow_ = (alarm_shadow_ & 0xffffffffull) | (uint64_t(word) << 32); return;
    case 0x24: wake_mask_ = word; return;
    case 0x28:
        if (word > 1) break;
        alarm_armed_ = word != 0;
        if (alarm_armed_) alarm_ = alarm_shadow_;
        return;
    case 0x2c: irq_enable_ = word; return;
    case 0x30: gpio_ = word; return;
    case 0x100: target_ = word; return;
    case 0x120: dma_address_ = word; return;
    case 0x124: dma_size_ = word; return;
    case 0x104: case 0x128: {
        if (pending_) break;
        Transfer request{target_, word};
        if (address - base_ == 0x128) {
            if (word != 1 && word != 2) break;
            if (!dma_size_ || dma_size_ > dma_limit_ ||
                uint64_t(dma_address_) + dma_size_ > ram_.size())
                throw Fault(FaultKind::bounds, dma_address_);
            request.dma_address = dma_address_;
            request.dma_size = dma_size_;
            request.direction = word;
        }
        pending_ = std::move(request);
        issued_ = false;
        status_ = 1;
        return;
    }
    }
    throw Fault(FaultKind::register_access, address);
}

void Bus::connect(Pins controller, Pins peripheral, uint32_t address) {
    if (controller.clock >= 32 || controller.data >= 32 || peripheral.clock >= 32 ||
        peripheral.data >= 32 || controller.clock == controller.data ||
        peripheral.clock == peripheral.data)
        throw std::invalid_argument("invalid CLK/DATA pin assignment");
    wired_ = controller.clock == peripheral.clock && controller.data == peripheral.data;
    peripheral_address_ = address;
}

void Bus::tick() {
    ++ticks_;
    if (const auto request = take_request())
        complete(2, request->command ^ 0xa5u);
    boundary(ticks_, 0);
}

void Bus::configure(std::optional<ControllerConfig> controller, uint32_t slot) {
    if (slot >= controller_slots ||
        uint64_t(base_) + (slot + 2) * controller_stride > (uint64_t{1} << 32))
        throw std::invalid_argument("invalid controller slot or MMIO mapping");
    if (!slot && pending_) throw std::logic_error("controller is busy");
    if (controller) {
        if ((controller->protocol != Protocol::abstract && controller->protocol != Protocol::uart &&
             controller->protocol != Protocol::i2c) || !controller->timeout_ticks ||
            !controller->bytes_per_second || controller->dma_max_bytes > 65536 ||
            (slot && controller->protocol == Protocol::abstract) ||
            (controller->protocol == Protocol::uart &&
             (!controller->uart_rx_fifo || controller->uart_rx_fifo > 65536)))
            throw std::invalid_argument("unsupported controller configuration");
        if (controller->protocol == Protocol::abstract)
            connect(controller->controller, controller->peripheral, controller->address);
    }
    auto& serial = serial_controllers_[slot];
    if (controller && controller->protocol != Protocol::abstract) {
        serial_now_ = std::max(serial_now_, time_ns_);
        serial.emplace(*controller, base_ + slot * controller_stride, serial_now_);
        irq_ &= ~(0x1f0u << (5 * slot));
        if (!slot) target_ = 0;
    } else if (serial) {
        serial.reset();
        irq_ &= ~(0x1f0u << (5 * slot));
    }
    if (!slot) {
        enabled_ = controller.has_value();
        dma_limit_ = controller ? controller->dma_max_bytes : 0;
    }
}

Protocol Bus::protocol(uint32_t slot) const {
    const auto& controller = serial_controllers_.at(slot);
    return controller ? controller->protocol_ : Protocol::abstract;
}

bool Bus::serial() const {
    return std::ranges::any_of(serial_controllers_, [](const auto& controller) {
        return controller.has_value();
    });
}

const Bus::SerialController& Bus::serial_at(uint32_t slot) const {
    if (slot >= controller_slots || !serial_controllers_[slot])
        throw std::invalid_argument("missing serial controller");
    return *serial_controllers_[slot];
}

Bus::SerialController& Bus::serial_at(uint32_t slot) {
    return const_cast<SerialController&>(std::as_const(*this).serial_at(slot));
}

uint32_t Bus::pending_irq() const {
    auto pending = irq_;
    for (uint32_t slot = 0; slot < controller_slots; ++slot)
        if (const auto& controller = serial_controllers_[slot]) pending |= controller->irq_ << (5 * slot);
    return pending;
}

uint32_t Bus::controller_status(uint32_t slot) const {
    return slot || serial_controllers_[0] ? serial_at(slot).serial_load(0x140) : status_;
}

uint32_t Bus::controller_response(uint32_t slot) const {
    return slot || serial_controllers_[0] ? serial_at(slot).serial_result_ : response_;
}

void Bus::advance_serial(uint64_t now) {
    if (now < serial_now_) return;
    serial_now_ = now;
    for (auto& controller : serial_controllers_)
        if (controller) controller->advance_serial(now, ram_);
}

std::optional<uint64_t> Bus::next_serial_event() const {
    std::optional<uint64_t> next;
    for (const auto& controller : serial_controllers_) {
        if (!controller) continue;
        const auto event = controller->next_serial_event();
        if (event && (!next || *event < *next)) next = event;
    }
    return next;
}

void Bus::schedule_uart(UartBytes bytes, uint32_t slot) {
    serial_at(slot).schedule_uart(std::move(bytes));
}

void Bus::clear_uart_input(uint32_t slot) {
    serial_at(slot).uart_input_.clear();
}

std::vector<UartBytes> Bus::take_uart_output(uint32_t slot) {
    return serial_at(slot).take_uart_output();
}

std::span<const uint8_t> Bus::i2c_registers(uint8_t address, uint32_t slot) const {
    return serial_at(slot).i2c_registers(address);
}

void Bus::attach_i2c(uint8_t address, I2cDeviceConfig device, uint32_t slot) {
    serial_at(slot).attach_i2c(address, std::move(device));
}

void Bus::publish_i2c(uint8_t address, std::span<const uint8_t> registers,
                      bool measurement_done, uint32_t slot) {
    serial_at(slot).publish_i2c(address, registers, measurement_done);
}

std::vector<I2cMeasurement> Bus::take_measurements(uint32_t slot) {
    auto measurements = serial_at(slot).take_measurements();
    for (auto& request : measurements) request.slot = slot;
    return measurements;
}

std::optional<Transfer> Bus::take_request() {
    if (!pending_ || issued_) return {};
    if (!wired_ || peripheral_address_ != pending_->target) {
        ++routing_errors_;
        complete(3, 0);
        return {};
    }
    auto request = *pending_;
    if (request.direction == 2) {
        const auto first = ram_.begin() + request.dma_address;
        request.payload.assign(first, first + request.dma_size);
    }
    issued_ = true;
    return request;
}

void Bus::complete(uint32_t status, uint32_t response, std::span<const uint8_t> payload) {
    if (!pending_) return;
    if (status == 2 && pending_->direction == 1) {
        if (payload.size() == pending_->dma_size) {
            for (size_t i = 0; i < payload.size(); ++i)
                ram_[pending_->dma_address + i] = payload[i];
        } else status = 3;
    }
    status_ = status;
    if (status == 2) response_ = response;
    irq_ |= pending_->direction ? 4u : 1u;
    pending_.reset();
}

void Bus::boundary(uint64_t time_ns, uint32_t irq, bool check_alarm) {
    advance_serial(time_ns);
    time_ns_ = time_ns;
    irq_ |= irq;
    if (check_alarm && alarm_armed_ && time_ns_ >= alarm_) {
        alarm_armed_ = false;
        irq_ |= 2;
        ++alarms_;
    }
    if (power_ == Power::sleep && (pending_irq() & wake_mask_)) power_ = Power::active;
}

uint64_t Bus::checksum() const {
    Checksum hash;
    hash.word(ram_.size());
    for (auto byte : ram_) hash.byte(byte);
    for (auto word : {uint64_t(static_cast<uint32_t>(power_)), time_ns_, alarm_, alarm_shadow_,
                      uint64_t(alarm_armed_), uint64_t(pending_irq()), uint64_t(wake_mask_),
                      uint64_t(gpio_), uint64_t(serial_controllers_[0] ? serial_controllers_[0]->target_ : target_), uint64_t(response_),
                      uint64_t(status_), uint64_t(dma_address_), uint64_t(dma_size_)})
        hash.word(word);
    if (irq_enable_) hash.word(irq_enable_);
    hash.word(pending_.has_value());
    if (pending_) {
        hash.word(pending_->target);
        hash.word(pending_->command);
        hash.word(pending_->dma_address);
        hash.word(pending_->dma_size);
        hash.word(pending_->direction);
        hash.word(issued_);
    }
    if (serial_controllers_[0]) serial_controllers_[0]->checksum(hash);
    for (uint32_t slot = 1; slot < controller_slots; ++slot) {
        if (!serial_controllers_[slot]) continue;
        hash.word(slot);
        serial_controllers_[slot]->checksum(hash);
    }
    return hash.value();
}

void Bus::SerialController::checksum(Checksum& hash) const {
    for (auto word : {uint64_t(protocol_), serial_now_, byte_ns_, uint64_t(fifo_capacity_),
         uint64_t(dma_limit_), uint64_t(serial_flags_), uint64_t(tx_address_), uint64_t(tx_size_),
         uint64_t(rx_address_), uint64_t(rx_size_), uint64_t(tx_count_), uint64_t(rx_count_),
         uint64_t(serial_result_), uint64_t(target_)}) hash.word(word);
    auto bytes = [&](const auto& data) {
        hash.word(data.size());
        for (auto b : data) hash.byte(b);
    };
    auto run = [&](const UartBytes& value) {
        hash.word(value.first_ns);
        hash.word(value.byte_ns);
        bytes(value.bytes);
    };
    bytes(uart_fifo_);
    hash.word(rx_dma_.has_value());
    if (rx_dma_) { hash.word(rx_dma_->address); hash.word(rx_dma_->size); }
    hash.word(uart_tx_.has_value());
    if (uart_tx_) { run(uart_tx_->run); hash.word(uart_tx_->consumed); }
    hash.word(uart_input_.size());
    for (const auto& input : uart_input_) { run(input.run); hash.word(input.consumed); }
    hash.word(uart_output_.size());
    for (const auto& output : uart_output_) run(output);
    hash.word(i2c_devices_.size());
    for (const auto& [address, device] : i2c_devices_) {
        hash.word(address);
        hash.word(device.pointer);
        hash.word(device.measurement_status);
        hash.word(device.config.writable);
        if (device.config.latch_until_ack) hash.word(0x100u+device.config.max_command);
        if (device.config.writable_prefix) hash.word(*device.config.writable_prefix + 1u);
        hash.word(device.config.trigger_register ? *device.config.trigger_register : 256);
        hash.word(device.config.status_register ? *device.config.status_register : 256);
        bytes(device.config.registers);
    }
    hash.word(i2c_.has_value());
    if (i2c_) {
        hash.word(i2c_->address); hash.word(i2c_->rx_address); hash.word(i2c_->rx_size);
        hash.word(i2c_->phase_ns); hash.word(i2c_->addressed); hash.word(i2c_->reading);
        bytes(i2c_->tx); bytes(i2c_->rx);
    }
    hash.word(measurements_.size());
    for (const auto& command : measurements_) {
        hash.word(command.address); hash.word(command.command);
    }
}

namespace {
constexpr uint32_t tx_busy = 1, rx_ready = 2, tx_done = 4, rx_busy = 8,
                   dma_done = 16, rx_overrun = 32, rejected = 64, i2c_done = 128;
constexpr uint32_t rx_irq = 16, tx_irq = 32, dma_irq = 64, error_irq = 128, i2c_irq = 256;
constexpr size_t uart_tick_limit = 65536;

uint64_t after(uint64_t time, uint64_t delay) {
    if (delay > UINT64_MAX - time) throw std::overflow_error("serial clock exhausted");
    return time + delay;
}
}

Bus::SerialController::SerialController(const ControllerConfig& config, uint32_t base, uint64_t now)
    : protocol_(config.protocol), base_(base), dma_limit_(config.dma_max_bytes), serial_now_(now),
      byte_ns_((999999999ull + config.bytes_per_second) / config.bytes_per_second),
      fifo_capacity_(config.uart_rx_fifo) {}

uint32_t Bus::SerialController::serial_load(uint32_t offset) const {
    switch (offset) {
    case 0x140:
        return serial_flags_ | ((uart_tx_ || i2c_) ? tx_busy : 0) |
            (rx_dma_ ? rx_busy : 0) | (!uart_fifo_.empty() ? rx_ready : 0);
    case 0x148:
        if (protocol_ == Protocol::uart) {
            if (rx_dma_ || uart_fifo_.empty()) return 0;
            const auto value = uart_fifo_.front();
            uart_fifo_.pop_front();
            return value;
        }
        break;
    case 0x14c: return tx_address_;
    case 0x150: return tx_size_;
    case 0x154: return rx_address_;
    case 0x158: return rx_size_;
    case 0x160: if (protocol_ == Protocol::i2c) return target_; break;
    case 0x164: return serial_result_;
    case 0x168: return tx_count_;
    case 0x16c: return rx_count_;
    }
    throw Fault(FaultKind::register_access, uint64_t(base_) + offset);
}

void Bus::SerialController::check_dma(uint32_t address, uint32_t size, size_t ram_size) const {
    if (size > dma_limit_ || (size && uint64_t(address) + size > ram_size))
        throw Fault(FaultKind::bounds, address);
}

void Bus::SerialController::serial_store(uint32_t offset, uint32_t word, std::span<uint8_t> ram) {
    switch (offset) {
    case 0x140:
        serial_flags_ &= ~(word & (tx_done | dma_done | rx_overrun | rejected | i2c_done));
        return;
    case 0x144:
        if (protocol_ == Protocol::uart && word <= UINT8_MAX) {
            start_uart({static_cast<uint8_t>(word)});
            return;
        }
        break;
    case 0x14c: tx_address_ = word; return;
    case 0x150: tx_size_ = word; return;
    case 0x154: rx_address_ = word; return;
    case 0x158: rx_size_ = word; return;
    case 0x160:
        if (protocol_ == Protocol::i2c && word <= 127) { target_ = word; return; }
        break;
    case 0x15c:
        if (word == 0) { reset_serial(); return; }
        if (protocol_ == Protocol::uart && word == 1) {
            if (rx_dma_ || !rx_size_) {
                serial_flags_ |= rejected;
                irq_ |= error_irq;
                return;
            }
            check_dma(rx_address_, rx_size_, ram.size());
            rx_count_ = 0;
            serial_flags_ &= ~dma_done;
            rx_dma_ = RxDma{rx_address_, rx_size_};
            const auto count = std::min<size_t>(uart_fifo_.size(), rx_size_);
            std::copy_n(uart_fifo_.begin(), count, ram.begin() + rx_address_);
            uart_fifo_.erase(uart_fifo_.begin(), uart_fifo_.begin() + count);
            advance_rx_dma(count);
            return;
        }
        if (protocol_ == Protocol::uart && word == 2) {
            if (uart_tx_ || !tx_size_ || tx_size_ > uart_tick_limit - uart_output_bytes_) {
                serial_flags_ |= rejected;
                irq_ |= error_irq;
                return;
            }
            check_dma(tx_address_, tx_size_, ram.size());
            const auto begin = ram.begin() + tx_address_;
            start_uart({begin, begin + tx_size_});
            return;
        }
        if (protocol_ == Protocol::uart && word == 4) { rx_dma_.reset(); return; }
        if (protocol_ == Protocol::i2c && word == 3) { start_i2c(ram); return; }
        break;
    }
    throw Fault(FaultKind::register_access, uint64_t(base_) + offset);
}

void Bus::SerialController::reset_serial() {
    uart_tx_.reset();
    uart_fifo_.clear();
    rx_dma_.reset();
    i2c_.reset();
    tx_address_ = tx_size_ = rx_address_ = rx_size_ = 0;
    serial_flags_ = rx_count_ = tx_count_ = serial_result_ = target_ = 0;
    irq_ &= ~(rx_irq | tx_irq | dma_irq | error_irq | i2c_irq);
}

void Bus::SerialController::start_uart(std::vector<uint8_t> bytes) {
    if (uart_tx_ || bytes.size() > uart_tick_limit - uart_output_bytes_) {
        serial_flags_ |= rejected;
        irq_ |= error_irq;
        return;
    }
    const auto first = after(serial_now_, byte_ns_);
    after(first, byte_ns_ * (bytes.size() - 1));
    serial_flags_ &= ~tx_done;
    tx_count_ = 0;
    uart_tx_ = WireRun{UartBytes{first, byte_ns_, std::move(bytes)}};
}

void Bus::SerialController::advance_rx_dma(size_t count) {
    rx_count_ += static_cast<uint32_t>(count);
    if (rx_count_ == rx_dma_->size) {
        rx_dma_.reset();
        serial_flags_ |= dma_done;
        irq_ |= dma_irq;
    }
}

UartDelivery Bus::SerialController::receive_uart(std::span<const uint8_t> bytes, std::span<uint8_t> ram) {
    size_t copied = 0;
    if (rx_dma_) {
        copied = std::min<size_t>(bytes.size(), rx_dma_->size - rx_count_);
        std::copy_n(bytes.begin(), copied, ram.begin() + rx_dma_->address + rx_count_);
        advance_rx_dma(copied);
    }
    bytes = bytes.subspan(copied);
    const auto queued = std::min(bytes.size(), fifo_capacity_ - uart_fifo_.size());
    if (queued && uart_fifo_.empty()) irq_ |= rx_irq;
    uart_fifo_.insert(uart_fifo_.end(), bytes.begin(), bytes.begin() + queued);
    if (queued != bytes.size()) {
        serial_flags_ |= rx_overrun;
        irq_ |= error_irq;
    }
    return {copied + queued, bytes.size() - queued};
}

void Bus::SerialController::schedule_uart(UartBytes bytes) {
    if (protocol_ != Protocol::uart || bytes.bytes.empty() || bytes.bytes.size() > uart_tick_limit ||
        !bytes.byte_ns || bytes.byte_ns > 1000000000 || bytes.first_ns < serial_now_)
        throw std::invalid_argument("invalid UART delivery");
    after(bytes.first_ns, bytes.byte_ns * (bytes.bytes.size() - 1));
    if (!uart_input_.empty()) {
        const auto& last = uart_input_.back().run;
        if (bytes.first_ns < last.first_ns + last.byte_ns * (last.bytes.size() - 1))
            throw std::invalid_argument("out-of-order UART delivery");
    }
    uart_input_.push_back({std::move(bytes)});
}

std::vector<UartBytes> Bus::SerialController::take_uart_output() {
    uart_output_bytes_ = 0;
    return std::exchange(uart_output_, {});
}

std::optional<uint64_t> Bus::SerialController::next_serial_event() const {
    if (i2c_) return i2c_->phase_ns;
    auto deadline = [](const auto& wire) {
        return wire.run.first_ns + wire.run.byte_ns * wire.consumed;
    };
    if (!uart_tx_) {
        if (uart_input_.empty()) return {};
        return deadline(uart_input_.front());
    }
    const auto tx = deadline(*uart_tx_);
    return uart_input_.empty() ? tx : std::min(tx, deadline(uart_input_.front()));
}

void Bus::SerialController::advance_serial(uint64_t now, std::span<uint8_t> ram) {
    if (now < serial_now_) return;
    serial_now_ = now;
    if (protocol_ == Protocol::i2c) { advance_i2c(ram); return; }

    auto available = [now](const WireRun& wire) {
        if (now < wire.run.first_ns) return size_t{0};
        const auto slots = (now - wire.run.first_ns) / wire.run.byte_ns;
        return static_cast<size_t>(std::min<uint64_t>(slots, wire.run.bytes.size() - 1) + 1)
            - wire.consumed;
    };
    if (uart_tx_) {
        auto& wire = *uart_tx_;
        const auto count = available(wire);
        if (count) {
            const auto time = wire.run.first_ns + wire.consumed * wire.run.byte_ns;
            if (uart_output_.empty() ||
                time - uart_output_.back().first_ns != uart_output_.back().bytes.size() * byte_ns_)
                uart_output_.push_back({time, byte_ns_, {}});
            auto& output = uart_output_.back().bytes;
            const auto first = wire.run.bytes.begin() + wire.consumed;
            output.insert(output.end(), first, first + count);
            uart_output_bytes_ += count;
            wire.consumed += count;
            tx_count_ += static_cast<uint32_t>(count);
            if (wire.consumed == wire.run.bytes.size()) {
                uart_tx_.reset();
                serial_flags_ |= tx_done;
                irq_ |= tx_irq;
            }
        }
    }
    while (!uart_input_.empty()) {
        auto& wire = uart_input_.front();
        const auto count = available(wire);
        if (!count) break;
        receive_uart(std::span(wire.run.bytes).subspan(wire.consumed, count), ram);
        wire.consumed += count;
        if (wire.consumed == wire.run.bytes.size()) uart_input_.pop_front();
        else break;
    }
}

std::span<const uint8_t> Bus::SerialController::i2c_registers(uint8_t address) const {
    return i2c_devices_.at(address).config.registers;
}

void Bus::SerialController::attach_i2c(uint8_t address, I2cDeviceConfig device) {
    const auto size = device.registers.size();
    if (protocol_ != Protocol::i2c || address > 127 || !size || size > 256 ||
        (device.writable_prefix && (!device.writable || *device.writable_prefix > size)) ||
        (device.latch_until_ack && (!device.trigger_register || !device.max_command)) ||
        (device.trigger_register && *device.trigger_register >= size) ||
        (device.status_register && *device.status_register >= size) ||
        device.trigger_register.has_value() != device.status_register.has_value() ||
        (device.trigger_register && device.trigger_register == device.status_register) ||
        !i2c_devices_.try_emplace(address, I2cDevice{std::move(device)}).second)
        throw std::invalid_argument("invalid or duplicate I2C device");
}

void Bus::SerialController::publish_i2c(uint8_t address, std::span<const uint8_t> registers, bool measurement_done) {
    auto& device = i2c_devices_.at(address);
    if (registers.size() != device.config.registers.size() ||
        (measurement_done && device.measurement_status != 1))
        throw std::invalid_argument("invalid I2C sample");
    std::copy(registers.begin(), registers.end(), device.config.registers.begin());
    if (measurement_done) device.measurement_status = 2;
}

std::vector<I2cMeasurement> Bus::SerialController::take_measurements() {
    return std::exchange(measurements_, {});
}

void Bus::SerialController::start_i2c(std::span<const uint8_t> ram) {
    if (i2c_ || (!tx_size_ && !rx_size_)) {
        serial_flags_ |= rejected;
        irq_ |= error_irq;
        return;
    }
    check_dma(tx_address_, tx_size_, ram.size());
    check_dma(rx_address_, rx_size_, ram.size());
    after(serial_now_, (uint64_t(tx_size_) + rx_size_ + 2) * byte_ns_);
    I2cTransaction request{serial_now_ + byte_ns_, target_, rx_address_, rx_size_};
    request.reading = !tx_size_;
    if (tx_size_) {
        const auto first = ram.begin() + tx_address_;
        request.tx.assign(first, first + tx_size_);
    }
    tx_count_ = rx_count_ = serial_result_ = 0;
    serial_flags_ &= ~i2c_done;
    i2c_ = std::move(request);
}

void Bus::SerialController::advance_i2c(std::span<uint8_t> ram) {
    auto finish = [&](uint32_t result) {
        if (result == 1 && !i2c_->rx.empty()) {
            std::copy(i2c_->rx.begin(), i2c_->rx.end(), ram.begin() + i2c_->rx_address);
            rx_count_ = static_cast<uint32_t>(i2c_->rx.size());
        }
        i2c_.reset();
        serial_result_ = result;
        serial_flags_ |= i2c_done;
        irq_ |= i2c_irq;
    };
    while (i2c_ && i2c_->phase_ns <= serial_now_) {
        auto& transfer = *i2c_;
        const auto found = i2c_devices_.find(static_cast<uint8_t>(transfer.address));
        if (found == i2c_devices_.end()) { finish(2); return; }
        auto& device = found->second;
        auto& config = device.config;
        if (!transfer.addressed) {
            transfer.addressed = true;
            if (transfer.reading) {
                transfer.rx.reserve(transfer.rx_size);
                for (uint32_t i = 0; i < transfer.rx_size; ++i) {
                    const auto reg = (device.pointer + i) % 256;
                    transfer.rx.push_back(config.status_register == reg ? device.measurement_status :
                        reg < config.registers.size() ? config.registers[reg] : 0xff);
                }
                transfer.phase_ns += byte_ns_ * transfer.rx_size;
            } else transfer.phase_ns += byte_ns_;
            continue;
        }
        if (transfer.reading) {
            device.pointer = (device.pointer + transfer.rx_size) % 256;
            finish(1);
            return;
        }

        const auto value = transfer.tx[tx_count_];
        const auto reg = device.pointer;
        if (!tx_count_) device.pointer = value;
        else {
            // Reject a second actuator write before touching the latched payload.
            // Pointer-only reads (tx_count_ == 0) remain legal while busy.
            if (config.latch_until_ack && device.measurement_status == 1) { finish(4); return; }
            if (config.trigger_register == reg) {
                if (config.latch_until_ack && (!value || value > config.max_command)) { finish(3); return; }
                if (device.measurement_status == 1) { finish(3); return; }
                measurements_.push_back({static_cast<uint8_t>(transfer.address), value});
                device.measurement_status = 1;
            } else if (config.writable && config.status_register != reg && reg < config.writable_prefix.value_or(static_cast<uint16_t>(config.registers.size())))
                config.registers[reg] = value;
            else { finish(3); return; }
            device.pointer = (reg + 1) % 256;
        }
        ++tx_count_;
        if (tx_count_ == transfer.tx.size()) {
            if (!transfer.rx_size) { finish(1); return; }
            transfer.reading = true;
            transfer.addressed = false;
        }
        transfer.phase_ns += byte_ns_;
    }
}

}
