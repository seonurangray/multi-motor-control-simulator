#include "simulation.hpp"

#include "power.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <type_traits>

namespace motor {
namespace {

constexpr int control_ticks = 10;
constexpr int sample_ticks = 100;
constexpr int command_tick = 2500;
constexpr int injection_ticks = 1000;
constexpr int reset_delay_ticks = 1800;

double peak(const Phases& phases) {
    return std::max({std::abs(phases[0]), std::abs(phases[1]), std::abs(phases[2])});
}

double send_target(Result& result, double time_s) {
    const Settings& settings = result.settings;
    const auto frame = encode(settings.transport, {Opcode::target, settings.mode, 1, settings.target});
    const auto command = decode(settings.transport, frame);
    if (!command) {
        throw std::runtime_error("could not decode the virtual target frame");
    }

    const auto reply = encode(settings.transport, {Opcode::ack, command->mode, command->sequence, command->target});
    const auto ack = decode(settings.transport, reply);
    if (!ack || ack->opcode != Opcode::ack || ack->sequence != command->sequence) {
        throw std::runtime_error("could not verify the virtual acknowledgment");
    }

    result.events.push_back({time_s, "command", "set_target", frame});
    result.events.push_back({time_s, "ack", "target_accepted", reply});
    return command->target;
}

template <class Motor>
Result simulate(Settings settings) {
    Motor drive;
    PowerUnit power{Motor::current_limit_a};
    Result result{settings, Motor::phase_count, Motor::current_limit_a, 0.0, false, {}, {}};
    const int end_tick = static_cast<int>(std::lround(settings.duration_s / step_s));
    const int fault_tick = static_cast<int>(std::lround(end_tick * 0.65));
    result.samples.reserve(end_tick / sample_ticks + 2);
    double target = 0.0;

    for (int tick = 0; tick <= end_tick; ++tick) {
        const double time_s = tick * step_s;
        if (tick == command_tick) {
            target = send_target(result, time_s);
        }

        const bool injecting = tick >= fault_tick && tick < fault_tick + injection_ticks;
        const double bus_v = injecting && settings.scenario == Fault::overvoltage ? 36.0 : bus_nominal_v;
        const double physical_current = peak(drive.currents);
        const double measured_current = injecting && settings.scenario == Fault::overcurrent
            ? Motor::current_limit_a + 2.0 : physical_current;
        result.peak_current_a = std::max(result.peak_current_a, physical_current);

        const bool was_enabled = power.enabled();
        const Fault fault = power.inspect(bus_v, measured_current);
        if (was_enabled && !power.enabled()) {
            result.events.push_back({time_s, "fault", name(fault), std::nullopt});
        }
        if (!power.enabled() && settings.reset && tick == fault_tick + reset_delay_ticks) {
            if (power.reset(bus_v, measured_current)) {
                drive.reset_control();
                result.events.push_back({time_s, "reset", "drive_enabled", std::nullopt});
            } else {
                result.events.push_back({time_s, "reset_rejected", "fault_present", std::nullopt});
            }
        }

        Phases voltage{};
        if (power.enabled()) {
            voltage = drive.command(target, bus_v, tick % control_ticks == 0);
        }
        std::optional<bool> voltage_limited;
        if constexpr (std::is_same_v<Motor, BldcMotor>) {
            voltage_limited = power.enabled() && drive.voltage_limited;
            result.voltage_limit_hit = result.voltage_limit_hit || *voltage_limited;
        }

        if (tick % sample_ticks == 0 || tick == end_tick) {
            Sample sample{
                time_s, target, drive.rotor.speed / rad_per_rpm, drive.rotor.angle / rad_per_degree,
                bus_v, Motor::phase_count == 1 ? voltage[0] : peak(voltage), measured_current,
                power.enabled(), drive.currents, std::nullopt, std::nullopt, voltage_limited
            };
            if constexpr (std::is_same_v<Motor, BldcMotor>) {
                sample.dq_current_a = drive.measured_dq();
            }
            if constexpr (std::is_same_v<Motor, StepperMotor>) {
                sample.commanded_position_deg = drive.command_position_deg();
            }
            result.samples.push_back(sample);
        }
        if (tick < end_tick) {
            drive.advance(voltage);
        }
    }
    return result;
}

}  // namespace

Result run_simulation(Settings settings) {
    if (!std::isfinite(settings.target) || std::abs(settings.target) > max_target(settings.mode)) {
        throw std::invalid_argument("target is outside the selected motor range");
    }
    if (!std::isfinite(settings.duration_s) || settings.duration_s < 1.0 || settings.duration_s > 15.0) {
        throw std::invalid_argument("duration must be between 1 and 15 seconds");
    }
    if (settings.reset && settings.scenario == Fault::none) {
        throw std::invalid_argument("reset requires a fault scenario");
    }
    settings.target = std::round(settings.target * 1000.0) / 1000.0;
    settings.duration_s = std::round(settings.duration_s / step_s) * step_s;
    switch (settings.mode) {
        case Mode::dc: return simulate<DcMotor>(settings);
        case Mode::stepper: return simulate<StepperMotor>(settings);
        case Mode::bldc: return simulate<BldcMotor>(settings);
    }
    throw std::invalid_argument("unknown motor");
}

}  // namespace motor
