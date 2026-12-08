#pragma once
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
};
struct I2cMeasurement {
    uint8_t address, command;
};

class Bus {
public:
    static constexpr uint32_t page_size = 65536;
    explicit Bus(uint32_t initial, uint32_t maximum, uint32_t base = 0x40000000);
    uint64_t load(uint64_t address, unsigned width) const;
    void store(uint64_t address, unsigned width, uint64_t value);
    uint32_t pages() const;
    uint32_t grow(uint32_t delta);
    void connect(Pins controller, Pins peripheral, uint32_t address);
    void tick();
    Protocol protocol() const { return protocol_; }
    bool serial() const { return protocol_ != Protocol::abstract; }
    void advance_serial(uint64_t time_ns);
    std::optional<uint64_t> next_serial_event() const;
    void schedule_uart(UartBytes bytes);
    void clear_uart_input() { uart_input_.clear(); }
    std::vector<UartBytes> take_uart_output();
    std::span<const uint8_t> i2c_registers(uint8_t address) const;
    void attach_i2c(uint8_t address, I2cDeviceConfig device);
    void publish_i2c(uint8_t address, std::span<const uint8_t> registers, bool measurement_done = false);
    std::vector<I2cMeasurement> take_measurements();
    void configure(std::optional<ControllerConfig> controller);
    std::optional<Transfer> take_request();
    void complete(uint32_t status, uint32_t response, std::span<const uint8_t> payload = {});
    void boundary(uint64_t time_ns, uint32_t irq, bool check_alarm = true);
    std::optional<uint64_t> alarm_deadline() const {
        if (!alarm_armed_) return {};
        return alarm_;
    }
    uint32_t irq_enable() const { return irq_enable_; }
    uint32_t pending_irq() const { return irq_; }
    uint64_t mmio_accesses() const { return accesses_; }
    uint64_t alarm_count() const { return alarms_; }
    uint64_t routing_errors() const { return routing_errors_; }
    uint32_t controller_status() const { return serial() ? serial_load(0x140) : status_; }
    uint32_t controller_response() const { return serial() ? serial_result_ : response_; }
    uint64_t rtc_ns() const { return time_ns_; }
    uint64_t serial_time() const { return serial_now_; }
    std::span<const uint8_t> ram() const { return ram_; }
    uint64_t checksum() const;
    Power power() const { return power_; }
    uint32_t base() const { return base_; }
private:
    uint32_t serial_load(uint32_t offset) const;
    void serial_store(uint32_t offset, uint32_t word);
    void reset_serial();
    void check_dma(uint32_t address, uint32_t size) const;
    void advance_rx_dma(size_t count);
    UartDelivery receive_uart(std::span<const uint8_t> bytes);
    void start_uart(std::vector<uint8_t> bytes);
    void start_i2c();
    void advance_i2c();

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

    Protocol protocol_ = Protocol::abstract;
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
}

