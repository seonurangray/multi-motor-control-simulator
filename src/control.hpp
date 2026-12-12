#pragma once

#include "types.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace motor {

template <class Real> struct Axes { Real d, q; };

template <class Real>
Axes<Real> to_axes(const std::array<Real, 3>& phase, Real angle) {
    constexpr Real sqrt_three = static_cast<Real>(1.7320508075688772935);
    const Real alpha = (Real{2} * phase[0] - phase[1] - phase[2]) / Real{3};
    const Real beta = (phase[1] - phase[2]) / sqrt_three;
    const Real c = std::cos(angle);
    const Real s = std::sin(angle);
    return {alpha * c + beta * s, -alpha * s + beta * c};
}

template <class Real>
std::array<Real, 3> from_axes(Axes<Real> axes, Real angle) {
    constexpr Real sqrt_three = static_cast<Real>(1.7320508075688772935);
    const Real c = std::cos(angle);
    const Real s = std::sin(angle);
    const Real alpha = axes.d * c - axes.q * s;
    const Real beta = axes.d * s + axes.q * c;
    return {alpha, (-alpha + sqrt_three * beta) / Real{2}, (-alpha - sqrt_three * beta) / Real{2}};
}

template <class Real>
class PidController {
public:
    PidController(Real kp, Real ki, Real kd, Real period = static_cast<Real>(control_s))
        : kp_(kp), ki_(ki), kd_(kd), period_(period) {}

    Real update(Real target, Real measurement, Real limit) {
        const Real error = target - measurement;
        const Real derivative = initialized_ ? (measurement - previous_) / period_ : Real{0};
        const Real pd = kp_ * error - kd_ * derivative;
        const Real candidate = integral_ + ki_ * error * period_;
        const Real requested = pd + candidate;
        if ((requested <= limit || error < Real{0}) && (requested >= -limit || error > Real{0})) {
            integral_ = candidate;
        }
        previous_ = measurement;
        initialized_ = true;
        return std::clamp(pd + integral_, -limit, limit);
    }

    void reset() {
        integral_ = Real{0};
        initialized_ = false;
    }

private:
    Real kp_, ki_, kd_, period_;
    Real integral_ = 0;
    Real previous_ = 0;
    bool initialized_ = false;
};

template <class Real>
Real ramp_velocity(Real velocity, Real remaining, Real max_speed, Real acceleration, Real dt) {
    const Real peak = std::sqrt(Real{2} * acceleration * std::abs(remaining));
    const Real target = std::copysign(std::min(max_speed, peak), remaining);
    const Real limit = acceleration * dt;
    return velocity + std::clamp(target - velocity, -limit, limit);
}

}  // namespace motor
