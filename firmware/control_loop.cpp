#include "control_loop.hpp"
#include "power.hpp"

#include <algorithm>
#include <cmath>

namespace motor::firmware {
namespace {

bool usable_gain(float gain) { return gain >= 0.0F && gain <= 1000.0F; }

}  // namespace

Controller::Controller(Config config)
    : config_(config),
      dc_(config.dc_gains[0], config.dc_gains[1], config.dc_gains[2]),
      bldc_speed_(config.bldc_speed_gains[0], config.bldc_speed_gains[1], 0.0F),
      current_d_(config.bldc_current_gains[0], config.bldc_current_gains[1], 0.0F, sample_period),
      current_q_(config.bldc_current_gains[0], config.bldc_current_gains[1], 0.0F, sample_period) {}

StopReason Controller::inspect(const Sample& input) const {
    if (input.driver_fault) return StopReason::driver;
    if (!input.valid || !std::isfinite(input.bus_v)) return StopReason::sensor;
    if (input.bus_v < config_.bus_min) return StopReason::undervoltage;
    if (power_limit_fault(input.bus_v, 0.0F, config_.bus_max, config_.current_limit) == Fault::overvoltage) {
        return StopReason::overvoltage;
    }
    if (!mode_) return StopReason::none;

    float peak = 0.0F;
    switch (*mode_) {
        case Mode::dc:
            if (!std::isfinite(input.dc_current) || !std::isfinite(input.dc_rpm)) return StopReason::sensor;
            peak = std::abs(input.dc_current);
            break;
        case Mode::stepper:
            if (!std::isfinite(input.step_current)) return StopReason::sensor;
            peak = std::abs(input.step_current);
            break;
        case Mode::bldc:
            if (!std::isfinite(input.bldc_rpm) || !std::isfinite(input.electrical_angle)) return StopReason::sensor;
            for (float amps : input.phase_current) {
                if (!std::isfinite(amps)) return StopReason::sensor;
                peak = std::max(peak, std::abs(amps));
            }
            break;
    }
    return power_limit_fault(input.bus_v, peak, config_.bus_max, config_.current_limit) == Fault::overcurrent
        ? StopReason::overcurrent : StopReason::none;
}

void Controller::clear_command() {
    lease_ = dc_stall_ = 0;
    target_ = dc_voltage_ = bldc_current_ = 0.0F;
    step_velocity_ = phase_ = 0.0F;
    sample_index_ = 0;
    dc_.reset();
    bldc_speed_.reset();
    current_d_.reset();
    current_q_.reset();
}

void Controller::trip(StopReason reason) {
    if (fault_ == StopReason::none) fault_ = reason;
    armed_ = false;
    clear_command();
}

bool Controller::local_action(const Sample& input) {
    if (armed_) {
        armed_ = false;
        clear_command();
        return false;
    }
    if (!config_.commissioned || config_.bus_min <= 0.0F || config_.bus_max <= config_.bus_min
        || !std::isfinite(config_.bus_max) || !std::isfinite(config_.bus_min)
        || !std::isfinite(config_.current_limit) || config_.current_limit <= 0.0F
        || config_.command_ticks == 0 || config_.dc_stall_ticks == 0
        || !(config_.dc_stall_duty > 0.0F && config_.dc_stall_duty < 0.90F)
        || !(config_.dc_stall_rpm > 0.0F && config_.dc_stall_rpm <= 1500.0F)
        || !std::all_of(config_.dc_gains.begin(), config_.dc_gains.end(), usable_gain)
        || !std::all_of(config_.bldc_speed_gains.begin(), config_.bldc_speed_gains.end(), usable_gain)
        || !std::all_of(config_.bldc_current_gains.begin(), config_.bldc_current_gains.end(), usable_gain)
        || config_.steps_per_turn == 0 || config_.steps_per_turn > 1000000
        || !(config_.max_step_rate > 0.0F && config_.max_step_rate <= sample_hz / 2)
        || !(config_.step_acceleration > 0.0F && config_.step_acceleration <= 1000000.0F)
        || inspect(input) != StopReason::none) return false;
    fault_ = StopReason::none;
    armed_ = true;
    mode_.reset();
    step_position_ = 0;
    return true;
}

bool Controller::accept(const Command& command) {
    if (!armed_ || command.opcode != Opcode::target || !std::isfinite(command.target)
        || static_cast<unsigned>(command.mode) > static_cast<unsigned>(Mode::bldc)
        || std::abs(command.target) > max_target(command.mode)
        || (mode_ && *mode_ != command.mode)) return false;
    mode_ = command.mode;
    target_ = static_cast<float>(command.target);
    lease_ = config_.command_ticks;
    return true;
}

Output Controller::tick(const Sample& input) {
    if (!armed_) return {};
    const auto reason = inspect(input);
    if (reason != StopReason::none) {
        trip(reason);
        return {};
    }
    if (!mode_) return {};
    if (lease_ == 0) {
        trip(StopReason::timeout);
        return {};
    }
    --lease_;
    const bool speed_tick = (sample_index_++ % 10u) == 0;
    Output output;
    output.enabled = true;
    output.mode = *mode_;
    switch (*mode_) {
        case Mode::dc:
            run_dc(input, speed_tick, output);
            if (output.dc_duty >= config_.dc_stall_duty && std::abs(input.dc_rpm) < config_.dc_stall_rpm) {
                if (++dc_stall_ >= config_.dc_stall_ticks) {
                    trip(StopReason::feedback);
                    return {};
                }
            } else {
                dc_stall_ = 0;
            }
            break;
        case Mode::stepper: run_step(output); break;
        case Mode::bldc: run_bldc(input, speed_tick, output); break;
    }
    return output;
}

void Controller::run_dc(const Sample& input, bool speed_tick, Output& output) {
    if (speed_tick) dc_voltage_ = dc_.update(target_, input.dc_rpm, input.bus_v * 0.90F);
    output.dc_duty = std::min(std::abs(dc_voltage_) / input.bus_v, 0.90F);
    output.dc_forward = dc_voltage_ >= 0.0F;
}

void Controller::run_step(Output& output) {
    const int target_step = static_cast<int>(std::round(target_ * static_cast<float>(config_.steps_per_turn) / 360.0F));
    const auto remaining = static_cast<float>(target_step - step_position_);
    if (remaining == 0.0F) {
        phase_ = step_velocity_ = 0.0F;
        return;
    }
    if ((sample_index_ % 10u) == 1u) {
        step_velocity_ = ramp_velocity(step_velocity_, remaining, config_.max_step_rate,
                                       config_.step_acceleration, 0.001F);
    }
    if (step_velocity_ * remaining <= 0.0F) {
        phase_ = 0.0F;
        return;
    }
    phase_ += std::abs(step_velocity_) * sample_period;
    if (phase_ < 1.0F) return;
    phase_ -= 1.0F;
    output.step_pulse = true;
    output.step_forward = step_velocity_ > 0.0F;
    step_position_ += output.step_forward ? 1 : -1;
}

void Controller::run_bldc(const Sample& input, bool speed_tick, Output& output) {
    if (speed_tick) {
        bldc_current_ = bldc_speed_.update(target_, input.bldc_rpm, config_.current_limit * 0.60F);
    }
    const auto current = to_axes(input.phase_current, input.electrical_angle);
    const float limit = input.bus_v * 0.318F;
    Axes<float> voltage{current_d_.update(0.0F, current.d, limit),
                        current_q_.update(bldc_current_, current.q, limit)};
    const float magnitude = std::sqrt(voltage.d * voltage.d + voltage.q * voltage.q);
    if (magnitude > limit) {
        const float scale = limit / magnitude;
        voltage.d *= scale;
        voltage.q *= scale;
    }
    const auto phases = from_axes(voltage, input.electrical_angle);
    for (unsigned i = 0; i < phases.size(); ++i) output.phase_duty[i] = 0.5F + phases[i] / input.bus_v;
}

}  // namespace motor::firmware
