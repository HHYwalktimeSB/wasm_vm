#pragma once
#include <array>
#include <cstdint>
#include <stdexcept>
#include <optional>
#include <vector>
#include <span>
#include <deque>
#include <map>

namespace robot_sim {
enum class FaultKind { unmapped, bounds, width, alignment, register_access };
struct Fault : std::runtime_error {
    FaultKind kind;
    uint64_t address;
    Fault(FaultKind kind, uint64_t address);
};
enum class Power : uint32_t { active, low_power, sleep };
struct Pins { unsigned clock, data; };
enum class Protocol : uint32_t { abstract = 1, uart, i2c };
struct ControllerConfig {
    Protocol protocol = Protocol::abstract;
    Pins controller{0, 1}, peripheral{0, 1};
    uint32_t address = 7, timeout_ticks = 8;
    uint32_t dma_max_bytes = 0;
    uint32_t bytes_per_second = UINT32_MAX;
    uint32_t uart_rx_fifo = 16;
};
struct Transfer {
    uint32_t target, command, dma_address = 0, dma_size = 0, direction = 0;
    std::vector<uint8_t> payload;
};

struct UartBytes {
    uint64_t first_ns, byte_ns;
    std::vector<uint8_t> bytes;
};
struct UartDelivery { size_t accepted = 0, dropped = 0; };
struct I2cDeviceConfig {
    std::vector<uint8_t> registers;
    bool writable = false;
    std::optional<uint8_t> trigger_register, status_register;
    std::optional<uint16_t> writable_prefix;
    bool latch_until_ack = false;
    uint8_t max_command = 255;
};
struct I2cMeasurement {
    uint8_t address, command;
    uint32_t slot = 0;
};

class Bus {
public:
    static constexpr uint32_t controller_slots = 5;
    static constexpr uint32_t controller_stride = 0x100;
    static constexpr uint32_t page_size = 65536;
    explicit Bus(uint32_t initial, uint32_t maximum, uint32_t base = 0x40000000);
    uint64_t load(uint64_t address, unsigned width) const;
    void store(uint64_t address, unsigned width, uint64_t value);
    uint32_t pages() const;
    uint32_t grow(uint32_t delta);
    void connect(Pins controller, Pins peripheral, uint32_t address);
    void tick();
    Protocol protocol(uint32_t slot = 0) const;
    bool serial() const;
    void advance_serial(uint64_t time_ns);
    std::optional<uint64_t> next_serial_event() const;
    void schedule_uart(UartBytes bytes, uint32_t slot = 0);
    void clear_uart_input(uint32_t slot = 0);
    std::vector<UartBytes> take_uart_output(uint32_t slot = 0);
    std::span<const uint8_t> i2c_registers(uint8_t address, uint32_t slot = 0) const;
    void attach_i2c(uint8_t address, I2cDeviceConfig device, uint32_t slot = 0);
    void publish_i2c(uint8_t address, std::span<const uint8_t> registers,
                     bool measurement_done = false, uint32_t slot = 0);
    std::vector<I2cMeasurement> take_measurements(uint32_t slot = 0);
    void configure(std::optional<ControllerConfig> controller, uint32_t slot = 0);
    std::optional<Transfer> take_request();
    void complete(uint32_t status, uint32_t response, std::span<const uint8_t> payload = {});
    void boundary(uint64_t time_ns, uint32_t irq, bool check_alarm = true);
    std::optional<uint64_t> alarm_deadline() const {
        if (!alarm_armed_) return {};
        return alarm_;
    }
    uint32_t irq_enable() const { return irq_enable_; }
    uint32_t pending_irq() const;
    uint64_t mmio_accesses() const { return accesses_; }
    uint64_t alarm_count() const { return alarms_; }
    uint64_t routing_errors() const { return routing_errors_; }
    uint32_t controller_status(uint32_t slot = 0) const;
    uint32_t controller_response(uint32_t slot = 0) const;
    uint64_t rtc_ns() const { return time_ns_; }
    uint64_t serial_time() const { return serial_now_; }
    std::span<const uint8_t> ram() const { return ram_; }
    uint64_t checksum() const;
    Power power() const { return power_; }
    uint32_t base() const { return base_; }
private:
    struct SerialController;
    friend class Vm;
    bool single_i2c() const {
        if (!serial_controllers_[0] || serial_controllers_[0]->protocol_!=Protocol::i2c) return false;
        for (size_t i=1;i<controller_slots;++i) if (serial_controllers_[i]) return false;
        return true;
    }
    // Same timestamps and DMA visibility as advance_serial for one I2C slot.
    void advance_single_i2c(uint64_t now) {
        if (now<serial_now_) return;
        auto& c=*serial_controllers_[0];
        serial_now_=c.serial_now_=now;
        if (c.i2c_ && c.i2c_->phase_ns<=now) c.advance_i2c(ram_);
    }
    SerialController& serial_at(uint32_t slot);
    const SerialController& serial_at(uint32_t slot) const;
    uint32_t mmio_offset(uint64_t address, unsigned width) const;
    bool in_ram(uint64_t address, unsigned width) const;
    std::vector<uint8_t> ram_;
    uint32_t maximum_, base_;
    Power power_ = Power::active;
    uint32_t irq_ = 0, irq_enable_ = 0, wake_mask_ = 0, gpio_ = 0;
    uint64_t ticks_ = 0;
    uint32_t target_ = 0, response_ = 0, status_ = 0;
    std::optional<Transfer> pending_;
    std::optional<uint32_t> peripheral_address_;
    bool wired_ = false;
    bool enabled_ = true, issued_ = false;
    uint32_t dma_limit_ = 0, dma_address_ = 0, dma_size_ = 0;
    uint64_t time_ns_ = 0, alarm_ = 0, alarm_shadow_ = 0, alarms_ = 0;
    uint64_t routing_errors_ = 0;
    bool alarm_armed_ = false;
    mutable uint64_t accesses_ = 0;

    uint64_t serial_now_ = 0;
    struct SerialController {
        SerialController(const ControllerConfig& config, uint32_t base, uint64_t now);
        uint32_t serial_load(uint32_t offset) const;
        void serial_store(uint32_t offset, uint32_t word, std::span<uint8_t> ram);
        void reset_serial();
        void check_dma(uint32_t address, uint32_t size, size_t ram_size) const;
        void advance_rx_dma(size_t count);
        UartDelivery receive_uart(std::span<const uint8_t> bytes, std::span<uint8_t> ram);
        void start_uart(std::vector<uint8_t> bytes);
        void start_i2c(std::span<const uint8_t> ram);
        void advance_i2c(std::span<uint8_t> ram);
        void advance_serial(uint64_t now, std::span<uint8_t> ram);
        std::optional<uint64_t> next_serial_event() const;
        void schedule_uart(UartBytes bytes);
        std::vector<UartBytes> take_uart_output();
        std::span<const uint8_t> i2c_registers(uint8_t address) const;
        void attach_i2c(uint8_t address, I2cDeviceConfig device);
        void publish_i2c(uint8_t address, std::span<const uint8_t> registers, bool measurement_done);
        std::vector<I2cMeasurement> take_measurements();
        void checksum(class Checksum& hash) const;

        Protocol protocol_;
        uint32_t base_, dma_limit_, irq_ = 0, target_ = 0;
        uint64_t serial_now_ = 0, byte_ns_ = 1;
        uint32_t fifo_capacity_ = 16, serial_flags_ = 0;
        uint32_t tx_address_ = 0, tx_size_ = 0, rx_address_ = 0, rx_size_ = 0;
        uint32_t rx_count_ = 0, tx_count_ = 0, serial_result_ = 0;
        struct RxDma { uint32_t address, size; };
        std::optional<RxDma> rx_dma_;
        struct WireRun { UartBytes run; size_t consumed = 0; };
        std::optional<WireRun> uart_tx_;
        std::deque<WireRun> uart_input_;
        mutable std::deque<uint8_t> uart_fifo_;
        std::vector<UartBytes> uart_output_;
        size_t uart_output_bytes_ = 0;

        struct I2cDevice {
            I2cDeviceConfig config;
            size_t pointer = 0;
            uint8_t measurement_status = 0;
        };
        struct I2cTransaction {
            uint64_t phase_ns;
            uint32_t address, rx_address, rx_size;
            std::vector<uint8_t> tx, rx;
            bool addressed = false, reading = false;
        };
        std::map<uint8_t, I2cDevice> i2c_devices_;
        std::optional<I2cTransaction> i2c_;
        std::vector<I2cMeasurement> measurements_;
    };
    std::array<std::optional<SerialController>, controller_slots> serial_controllers_;
};
}
