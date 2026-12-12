#pragma once

namespace motor::firmware::board {

// Use board measurements and driver limits before enabling the physical build.
inline constexpr Config configured_control = [] {
    Config settings{};
    settings.commissioned = false;
    settings.bus_min = 0.0F;
    settings.bus_max = 0.0F;
    settings.current_limit = 0.0F;
    // Set gains, step resolution, motion limits and stall detection for the selected hardware.
    return settings;
}();

inline const Calibration calibration = [] {
    Calibration measured{};
    // Set bus/current scales and zero counts, encoder resolution and direction,
    // analog angle endpoints, pole-pair count and the calibrated electrical zero.
    return measured;
}();

}  // namespace motor::firmware::board
