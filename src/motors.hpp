#pragma once

#include "control.hpp"

namespace motor {

using Dq = Axes<double>;
using Pid = PidController<double>;
Dq to_dq(const Phases& phases, double electrical_angle);
Phases to_phases(Dq axes, double electrical_angle);

struct Rotor {
    double angle = 0.0;
    double speed = 0.0;
    void advance(double torque, double inertia, double damping);
};

class DcMotor {
public:
    static constexpr double current_limit_a = 14.0;
    static constexpr int phase_count = 1;
    Rotor rotor;
    Phases currents{};

    Phases command(double target, double bus_v, bool outer_tick);
    void advance(const Phases& voltage);
    void reset_control();

private:
    Pid speed_pid_{0.36, 3.4, 0.001};
    double demand_v_ = 0.0;
};

class StepperMotor {
public:
    static constexpr double current_limit_a = 4.0;
    static constexpr int phase_count = 2;
    static constexpr int microsteps = 16;
    Rotor rotor;
    Phases currents{};

    Phases command(double target, double bus_v, bool outer_tick);
    void advance(const Phases& voltage);
    void reset_control();
    double command_position_deg() const;

private:
    double trajectory_angle_ = 0.0;
    double trajectory_speed_ = 0.0;
    double phase_angle_ = 0.0;
};

class BldcMotor {
public:
    static constexpr double current_limit_a = 8.0;
    static constexpr int phase_count = 3;
    Rotor rotor;
    Phases currents{};
    bool voltage_limited = false;

    Phases command(double target, double bus_v, bool outer_tick);
    void advance(const Phases& voltage);
    void reset_control();
    Dq measured_dq() const;

private:
    Pid speed_pid_{0.12, 2.6, 0.0};
    Dq integrals_{0.0, 0.0};
    Dq dq_current_{0.0, 0.0};
    double iq_target_ = 0.0;
};

}  // namespace motor
