#pragma once

#include "control_loop.hpp"

namespace motor::firmware::board {

struct Calibration {
    unsigned encoder_counts = 0;
    unsigned pole_pairs = 0;
    float bus_v_per_count = 0;
    float dc_a_per_count = 0, dc_zero = 0;
    float step_a_per_count = 0, step_zero = 0;
    float a_a_per_count = 0, a_zero = 0;
    float b_a_per_count = 0, b_zero = 0;
    unsigned angle_min = 0, angle_max = 0;
    float electrical_zero = 0;
    int encoder_sign = 1, angle_sign = 1;
};

}  // namespace motor::firmware::board

#ifdef MOTOR_COMMISSIONING_HEADER
#include MOTOR_COMMISSIONING_HEADER
#else
namespace motor::firmware::board {
inline constexpr Config configured_control{};
inline const Calibration calibration{};
}
#endif
