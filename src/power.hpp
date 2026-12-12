#pragma once

#include "types.hpp"

namespace motor {

template <class Real>
Fault power_limit_fault(Real bus_v, Real peak_current_a, Real voltage_limit_v, Real current_limit_a) {
    if (bus_v > voltage_limit_v) return Fault::overvoltage;
    return peak_current_a > current_limit_a ? Fault::overcurrent : Fault::none;
}

class PowerUnit {
public:
    static constexpr double voltage_limit_v = 30.0;

    explicit PowerUnit(double current_limit_a) : current_limit_a_(current_limit_a) {}

    Fault inspect(double bus_v, double peak_current_a) {
        if (enabled()) {
            latched_ = detect(bus_v, peak_current_a);
        }
        return latched_;
    }

    bool reset(double bus_v, double peak_current_a) {
        if (detect(bus_v, peak_current_a) != Fault::none) {
            return false;
        }
        latched_ = Fault::none;
        return true;
    }

    bool enabled() const { return latched_ == Fault::none; }

private:
    Fault detect(double bus_v, double peak_current_a) const {
        return power_limit_fault(bus_v, peak_current_a, voltage_limit_v, current_limit_a_);
    }

    double current_limit_a_;
    Fault latched_ = Fault::none;
};

}  // namespace motor
