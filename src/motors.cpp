#include "motors.hpp"

#include <algorithm>
#include <cmath>

namespace motor {
namespace {

constexpr double sqrt_three = 1.7320508075688772935;
constexpr double dc_r = 2.0, dc_l = 0.018, dc_k = 0.095;
constexpr double step_r = 2.3, step_l = 0.006, step_k = 0.1;
constexpr double step_electrical_ratio = 50.0;
constexpr double bldc_r = 0.65, bldc_l = 0.0035, bldc_flux = 0.025;
constexpr double pole_pairs = 4.0;

}  // namespace

Dq to_dq(const Phases& phases, double angle) {
    const double alpha = (2.0 * phases[0] - phases[1] - phases[2]) / 3.0;
    const double beta = (phases[1] - phases[2]) / sqrt_three;
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    return {alpha * cosine + beta * sine, -alpha * sine + beta * cosine};
}

Phases to_phases(Dq axes, double angle) {
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    const double alpha = axes.d * cosine - axes.q * sine;
    const double beta = axes.d * sine + axes.q * cosine;
    return {alpha, (-alpha + sqrt_three * beta) / 2.0, (-alpha - sqrt_three * beta) / 2.0};
}

double Pid::update(double target, double measurement, double limit) {
    const double error = target - measurement;
    const double derivative = initialized_ ? (measurement - previous_measurement_) / control_s : 0.0;
    const double proportional_and_derivative = kp_ * error - kd_ * derivative;
    const double candidate = integral_ + ki_ * error * control_s;
    const double requested = proportional_and_derivative + candidate;

    if ((requested <= limit || error < 0.0) && (requested >= -limit || error > 0.0)) {
        integral_ = candidate;
    }
    previous_measurement_ = measurement;
    initialized_ = true;
    return std::clamp(proportional_and_derivative + integral_, -limit, limit);
}

void Pid::reset() {
    integral_ = 0.0;
    initialized_ = false;
}

void Rotor::advance(double torque, double inertia, double damping) {
    speed += step_s * (torque - damping * speed) / inertia;
    angle += step_s * speed;
}

Phases DcMotor::command(double target, double bus_v, bool outer_tick) {
    if (outer_tick) {
        demand_v_ = speed_pid_.update(target * rad_per_rpm, rotor.speed, bus_v);
    }
    return {std::clamp(demand_v_, -bus_v, bus_v), 0.0, 0.0};
}

void DcMotor::advance(const Phases& voltage) {
    const double back_emf = dc_k * rotor.speed;
    currents[0] += step_s * (voltage[0] - dc_r * currents[0] - back_emf) / dc_l;
    const double load = 0.015 * std::tanh(rotor.speed / 2.0);
    rotor.advance(dc_k * currents[0] - load, 0.002, 0.0012);
}

void DcMotor::reset_control() {
    speed_pid_.reset();
    demand_v_ = 0.0;
}

Phases StepperMotor::command(double target, double bus_v, bool outer_tick) {
    constexpr double increment = pi / (100.0 * microsteps);
    constexpr double max_speed = 4.0;
    constexpr double max_acceleration = 14.0;

    if (outer_tick) {
        const double goal = std::round(target * rad_per_degree / increment) * increment;
        const double remaining = goal - trajectory_angle_;
        const double stopping_speed = std::sqrt(2.0 * max_acceleration * std::abs(remaining));
        const double desired_speed = std::copysign(std::min(max_speed, stopping_speed), remaining);
        const double speed_change = max_acceleration * control_s;
        trajectory_speed_ += std::clamp(desired_speed - trajectory_speed_, -speed_change, speed_change);
        const double travel = trajectory_speed_ * control_s;
        if (std::abs(remaining) <= std::abs(travel) && remaining * travel >= 0.0) {
            trajectory_angle_ = goal;
            trajectory_speed_ = 0.0;
        } else {
            trajectory_angle_ += travel;
        }
        phase_angle_ = std::round(trajectory_angle_ / increment) * increment * step_electrical_ratio;
    }

    const double angle = rotor.angle * step_electrical_ratio;
    const double back_emf_a = -step_k * rotor.speed * std::sin(angle);
    const double back_emf_b = step_k * rotor.speed * std::cos(angle);
    const double target_a = 1.4 * std::cos(phase_angle_);
    const double target_b = 1.4 * std::sin(phase_angle_);
    const auto voltage = [bus_v](double target_a, double measured, double back_emf) {
        return std::clamp(step_r * target_a + 5.0 * (target_a - measured) + back_emf, -bus_v, bus_v);
    };
    return {voltage(target_a, currents[0], back_emf_a), voltage(target_b, currents[1], back_emf_b), 0.0};
}

void StepperMotor::advance(const Phases& voltage) {
    const double angle = rotor.angle * step_electrical_ratio;
    const double sine = std::sin(angle);
    const double cosine = std::cos(angle);
    currents[0] += step_s * (voltage[0] - step_r * currents[0] + step_k * rotor.speed * sine) / step_l;
    currents[1] += step_s * (voltage[1] - step_r * currents[1] - step_k * rotor.speed * cosine) / step_l;
    rotor.advance(step_k * (-currents[0] * sine + currents[1] * cosine), 0.00022, 0.0025);
}

void StepperMotor::reset_control() {
    trajectory_angle_ = rotor.angle;
    trajectory_speed_ = 0.0;
    phase_angle_ = rotor.angle * step_electrical_ratio;
}

double StepperMotor::command_position_deg() const {
    return phase_angle_ / (step_electrical_ratio * rad_per_degree);
}

Dq BldcMotor::measured_dq() const {
    return to_dq(currents, rotor.angle * pole_pairs);
}

Phases BldcMotor::command(double target, double bus_v, bool outer_tick) {
    if (outer_tick) {
        iq_target_ = speed_pid_.update(target * rad_per_rpm, rotor.speed, 5.0);
    }

    const double angle = rotor.angle * pole_pairs;
    const double electrical_speed = rotor.speed * pole_pairs;
    const Dq measured = measured_dq();
    const Dq error{-measured.d, iq_target_ - measured.q};
    const Dq demand{
        2.8 * error.d + integrals_.d - electrical_speed * bldc_l * measured.q,
        2.8 * error.q + integrals_.q + electrical_speed * (bldc_l * measured.d + bldc_flux)
    };
    const double limit = bus_v / sqrt_three;
    const double magnitude = std::hypot(demand.d, demand.q);
    voltage_limited = magnitude > limit;
    const double scale = voltage_limited ? limit / magnitude : 1.0;
    const Dq limited{demand.d * scale, demand.q * scale};
    integrals_.d += step_s * (130.0 * error.d + 280.0 * (limited.d - demand.d));
    integrals_.q += step_s * (130.0 * error.q + 280.0 * (limited.q - demand.q));
    return to_phases(limited, angle);
}

void BldcMotor::advance(const Phases& voltage) {
    const Dq vdq = to_dq(voltage, rotor.angle * pole_pairs);
    const double electrical_speed = rotor.speed * pole_pairs;
    const double d_rate = (vdq.d - bldc_r * dq_current_.d) / bldc_l + electrical_speed * dq_current_.q;
    const double q_rate = (vdq.q - bldc_r * dq_current_.q - electrical_speed * bldc_flux) / bldc_l
                          - electrical_speed * dq_current_.d;
    dq_current_.d += step_s * d_rate;
    dq_current_.q += step_s * q_rate;
    const double load = 0.020 * std::tanh(rotor.speed / 2.0);
    const double torque = 1.5 * pole_pairs * bldc_flux * dq_current_.q;
    rotor.advance(torque - load, 0.0018, 0.0010);
    currents = to_phases(dq_current_, rotor.angle * pole_pairs);
}

void BldcMotor::reset_control() {
    speed_pid_.reset();
    integrals_ = {0.0, 0.0};
    iq_target_ = 0.0;
}

}  // namespace motor
