#pragma once

#include "robot_sim/mock_registers.h"
#include "robot_sim/sensor_registers.h"
#include "robot_sim/simulation.hpp"
#include <array>
#include <bit>

namespace robot_sim {

// Publishes scripted samples between simulation steps. I2C reads reuse the
// published image until the host supplies the next sample.
class MockRangeSensor {
public:
    MockRangeSensor(Simulation& sim, RobotId robot, uint8_t address = ROBOT_SENSOR_RANGE_ADDRESS,
                    uint32_t slot = 0)
        : sim_(sim), robot_(robot), address_(address), slot_(slot) {
        const auto initial = image(0, 0, ROBOT_SENSOR_STALE, 0);
        I2cDeviceConfig device;
        device.registers.assign(initial.begin(), initial.end());
        sim_.attach_i2c(robot_, address_, std::move(device), slot_);
    }

    void publish(uint32_t tick, uint8_t status, uint16_t distance_mm) {
        if (status > ROBOT_SENSOR_FAULT || distance_mm > ROBOT_SENSOR_RANGE_MAX_MM ||
            (status == ROBOT_SENSOR_NO_HIT && distance_mm != ROBOT_SENSOR_RANGE_MAX_MM) ||
            (status >= ROBOT_SENSOR_STALE && distance_mm != 0))
            throw std::invalid_argument("invalid range sample");
        sim_.publish_i2c(robot_, address_, image(sequence_ + 1, tick, status, distance_mm), false, slot_);
        ++sequence_;
    }

private:
    static std::array<uint8_t, ROBOT_SENSOR_RANGE_SIZE> image(
            uint32_t seq, uint32_t tick, uint8_t status, uint16_t distance) {
        std::array<uint8_t, ROBOT_SENSOR_RANGE_SIZE> bytes{};
        const auto put = [&](unsigned offset, uint32_t value, unsigned width) {
            for (unsigned i = 0; i < width; ++i)
                bytes[offset + i] = static_cast<uint8_t>(value >> (8 * i));
        };
        bytes[ROBOT_SENSOR_VERSION_OFFSET] = ROBOT_SENSOR_VERSION;
        bytes[ROBOT_SENSOR_KIND_OFFSET] = ROBOT_SENSOR_RANGE_KIND;
        bytes[ROBOT_SENSOR_STATUS_OFFSET] = status;
        put(ROBOT_SENSOR_LENGTH_OFFSET, ROBOT_SENSOR_RANGE_SIZE, 2);
        put(ROBOT_SENSOR_SEQUENCE_OFFSET, seq, 4);
        put(ROBOT_SENSOR_TICK_OFFSET, tick, 4);
        put(ROBOT_SENSOR_RANGE_MM_OFFSET, distance, 2);
        return bytes;
    }

    Simulation& sim_;
    RobotId robot_;
    uint8_t address_;
    uint32_t slot_;
    uint32_t sequence_ = 0;
};

struct MockMotorConfig {
    int16_t measured_rpm = 0;
    uint8_t status = 0;
};

// These fixtures are driven from the host at tick boundaries.
class MockMotor {
public:
    MockMotor(Simulation& sim, RobotId robot, MockMotorConfig config = {},
              uint8_t address = ROBOT_MOTOR_DEFAULT_ADDRESS)
        : sim_(sim), robot_(robot), address_(address) {
        const auto rpm = static_cast<uint16_t>(config.measured_rpm);
        sim_.attach_i2c(robot_, address_, {{0, 0, uint8_t(rpm), uint8_t(rpm >> 8), config.status},
                                          true, {}, {}, ROBOT_MOTOR_FEEDBACK_REG});
    }

    int16_t commanded_rpm() const {
        const auto regs = sim_.i2c_registers(robot_, address_);
        const auto raw = static_cast<uint16_t>(regs[0] | (uint16_t(regs[1]) << 8));
        return std::bit_cast<int16_t>(raw);
    }

private:
    Simulation& sim_;
    RobotId robot_;
    uint8_t address_;
};

struct MockRadarConfig {
    bool detected = true;
    uint16_t distance_cm = 100;
    int16_t bearing_degrees = 0;
    uint32_t latency_ticks = 1;
};

class MockRadar {
public:
    MockRadar(Simulation& sim, RobotId robot, MockRadarConfig config = {},
              uint8_t address = ROBOT_RADAR_DEFAULT_ADDRESS)
        : sim_(sim), robot_(robot), address_(address), config_(config) {
        if (!config_.latency_ticks) throw std::invalid_argument("radar latency must be positive");
        sim_.attach_i2c(robot_, address_, {
            std::vector<uint8_t>(ROBOT_RADAR_SAMPLE_REG + ROBOT_RADAR_SAMPLE_SIZE),
            false, ROBOT_RADAR_TRIGGER_REG, ROBOT_RADAR_SAMPLE_REG});
    }

    // Call once after each step. A command emitted by tick N with latency 1
    // becomes visible when the next tick starts.
    void after_step(const StepResult& step) {
        for (const auto& measurement : step.measurements) {
            if (measurement.robot != robot_ || measurement.request.address != address_) continue;
            last_heading_ = measurement.request.command;
            requested_tick_ = step.tick;
        }
        if (!requested_tick_ || step.tick - *requested_tick_ < config_.latency_ticks - 1) return;
        const auto distance = config_.detected ? config_.distance_cm : uint16_t{0};
        const auto bearing = config_.detected ? static_cast<uint16_t>(config_.bearing_degrees)
                                              : uint16_t{0};
        const uint8_t image[]{0, 0, uint8_t(config_.detected), uint8_t(distance),
                              uint8_t(distance >> 8), uint8_t(bearing), uint8_t(bearing >> 8)};
        sim_.publish_i2c(robot_, address_, image, true);
        requested_tick_.reset();
    }

    std::optional<uint8_t> last_heading() const { return last_heading_; }

private:
    Simulation& sim_;
    RobotId robot_;
    uint8_t address_;
    MockRadarConfig config_;
    std::optional<uint8_t> last_heading_;
    std::optional<uint64_t> requested_tick_;
};

}
