#include "motors.hpp"
#include "power.hpp"
#include "transport.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

int main() {
    const motor::Dq axes{1.7, -2.8};
    for (double angle : {-3.0, -0.25, 0.0, 1.2, 6.0}) {
        const auto phases = motor::to_phases(axes, angle);
        const auto round_trip = motor::to_dq(phases, angle);
        check(std::abs(axes.d - round_trip.d) < 1e-12, "d-axis round trip");
        check(std::abs(axes.q - round_trip.q) < 1e-12, "q-axis round trip");
        check(std::abs(phases[0] + phases[1] + phases[2]) < 1e-12, "balanced phases");
    }

    motor::Pid pid{0.1, 2.0, 0.0};
    for (int tick = 0; tick < 1000; ++tick) {
        check(pid.update(100.0, 0.0, 1.0) == 1.0, "PID limit at saturation");
    }
    check(std::abs(pid.update(0.0, 0.0, 1.0)) < 1e-12, "PID recovers from saturation");

    motor::BldcMotor bldc;
    bldc.rotor.speed = 250.0;
    const auto limited = motor::to_dq(bldc.command(1000.0, 24.0, false), 0.0);
    check(bldc.voltage_limited && std::hypot(limited.d, limited.q) < 14.0,
          "FOC reports and bounds voltage saturation");

    const motor::Command command{motor::Opcode::target, motor::Mode::bldc, 7, -601.125};
    auto rs485 = motor::encode(motor::Transport::rs485, command);
    const auto decoded = motor::decode(motor::Transport::rs485, rs485);
    check(decoded && decoded->target == command.target && decoded->sequence == 7,
          "RS-485 signed target round trip");
    rs485.bytes[8] ^= 0x80;
    check(!motor::decode(motor::Transport::rs485, rs485), "RS-485 rejects a bad CRC");

    auto can = motor::encode(motor::Transport::can, command);
    can.id = 0x122;
    check(!motor::decode(motor::Transport::can, can), "CAN rejects the wrong ID");
    can.id = 0x120;
    can.bytes.pop_back();
    check(!motor::decode(motor::Transport::can, can), "CAN rejects the wrong length");

    motor::PowerUnit power{8.0};
    check(power.inspect(24.0, 9.0) == motor::Fault::overcurrent, "detect overcurrent");
    check(!power.enabled() && !power.reset(24.0, 9.0), "reject reset during fault");
    power.inspect(24.0, 0.0);
    check(!power.enabled(), "safe input alone leaves the latch set");
    check(power.reset(24.0, 0.0) && power.enabled(), "explicit reset releases latch");
    std::cout << "Core tests passed\n";
}
