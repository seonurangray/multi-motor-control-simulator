#pragma once

#include "motors.hpp"
#include "transport.hpp"

#include <optional>

namespace motor {

struct Settings {
    Mode mode = Mode::dc;
    double target = 600.0;
    double duration_s = 3.0;
    Transport transport = Transport::can;
    Fault scenario = Fault::none;
    bool reset = false;
};

struct Sample {
    double time_s;
    double target;
    double speed_rpm;
    double position_deg;
    double bus_voltage_v;
    double drive_voltage_v;
    double measured_current_a;
    bool drive_enabled;
    Phases phase_current_a;
    std::optional<Dq> dq_current_a;
    std::optional<double> commanded_position_deg;
    std::optional<bool> voltage_limited;
};

struct Event {
    double time_s;
    std::string_view kind;
    std::string_view detail;
    std::optional<Frame> frame;
};

struct Result {
    Settings settings;
    int phase_count;
    double current_limit_a;
    double peak_current_a = 0.0;
    bool voltage_limit_hit = false;
    std::vector<Sample> samples;
    std::vector<Event> events;
};

Result run_simulation(Settings settings);

}  // namespace motor
