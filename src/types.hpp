#pragma once

#include <array>
#include <string_view>

namespace motor {

enum class Mode { dc, stepper, bldc };
enum class Transport { can, rs485 };
enum class Fault { none, overcurrent, overvoltage };

inline constexpr double pi = 3.14159265358979323846;
inline constexpr double rad_per_rpm = 2.0 * pi / 60.0;
inline constexpr double rad_per_degree = pi / 180.0;
inline constexpr double step_s = 0.0001;
inline constexpr double control_s = 0.001;
inline constexpr double bus_nominal_v = 24.0;

using Phases = std::array<double, 3>;

inline std::string_view name(Mode mode) {
    switch (mode) {
        case Mode::dc: return "dc";
        case Mode::stepper: return "stepper";
        case Mode::bldc: return "bldc";
    }
    return {};
}

inline std::string_view name(Transport transport) {
    return transport == Transport::can ? "can" : "rs485";
}

inline std::string_view name(Fault fault) {
    switch (fault) {
        case Fault::none: return "normal";
        case Fault::overcurrent: return "overcurrent";
        case Fault::overvoltage: return "overvoltage";
    }
    return {};
}

inline double default_target(Mode mode) {
    return mode == Mode::stepper ? 90.0 : 600.0;
}

inline double max_target(Mode mode) {
    switch (mode) {
        case Mode::dc: return 1500.0;
        case Mode::stepper: return 360.0;
        case Mode::bldc: return 1000.0;
    }
    return 0.0;
}

}  // namespace motor
