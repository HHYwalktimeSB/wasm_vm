#pragma once

#include "robot_sim/mock_registers.h"
#include "robot_sim/simulation.hpp"
#include <bit>

namespace robot_sim {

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
