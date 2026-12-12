#pragma once

#include "control.hpp"
#include "wire.hpp"

namespace motor::firmware {

inline constexpr unsigned sample_hz = 10000;
inline constexpr float sample_period = 1.0F / sample_hz;

struct Config {
    bool commissioned = false;
    float bus_min = 0.0F, bus_max = 0.0F, current_limit = 0.0F;
    unsigned command_ticks = 2500;
    unsigned dc_stall_ticks = 10000;
    float dc_stall_duty = 0.30F, dc_stall_rpm = 3.0F;
    unsigned steps_per_turn = 3200;
    float max_step_rate = 2500.0F;
    float step_acceleration = 5000.0F;
    std::array<float, 3> dc_gains{0.015F, 0.08F, 0.0F};
    std::array<float, 2> bldc_speed_gains{0.01F, 0.07F};
    std::array<float, 2> bldc_current_gains{0.5F, 20.0F};
};

struct Sample {
    bool valid = false;
    bool driver_fault = false;
    float bus_v = 0.0F, dc_current = 0.0F, dc_rpm = 0.0F;
    float step_current = 0.0F;
    float bldc_rpm = 0.0F, electrical_angle = 0.0F;
    std::array<float, 3> phase_current{};
};

struct Output {
    bool enabled = false;
    Mode mode = Mode::dc;
    float dc_duty = 0.0F;
    bool dc_forward = true;
    bool step_pulse = false, step_forward = true;
    std::array<float, 3> phase_duty{};
};

enum class StopReason { none, sensor, driver, undervoltage, overvoltage, overcurrent, timeout, feedback };

class Controller {
public:
    explicit Controller(Config config);
    bool local_action(const Sample& input);
    bool accept(const Command& command);
    Output tick(const Sample& input);
    void trip(StopReason reason);
    StopReason fault() const { return fault_; }

private:
    StopReason inspect(const Sample& sample) const;
    void run_dc(const Sample& sample, bool speed_tick, Output& output);
    void run_step(Output& output);
    void run_bldc(const Sample& sample, bool speed_tick, Output& output);
    void clear_command();

    Config config_;
    PidController<float> dc_, bldc_speed_, current_d_, current_q_;
    StopReason fault_ = StopReason::none;
    bool armed_ = false;
    std::optional<Mode> mode_;
    unsigned lease_ = 0, sample_index_ = 0, dc_stall_ = 0;
    float target_ = 0, dc_voltage_ = 0, bldc_current_ = 0;
    int step_position_ = 0;
    float step_velocity_ = 0, phase_ = 0;
};

}  // namespace motor::firmware
