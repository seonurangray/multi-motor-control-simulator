#include "control_loop.hpp"
#include "transport.hpp"
#include "wire.hpp"

#include <cassert>
#include <iostream>
#include <limits>
#include <vector>

namespace {
using namespace motor;
using namespace motor::firmware;

Config test_config() {
    Config config;
    config.commissioned = true;
    config.bus_min = 8.0F;
    config.bus_max = 24.0F;
    config.current_limit = 2.0F;
    config.command_ticks = 2500;
    return config;
}

Sample sample() {
    Sample input;
    input.valid = true;
    input.bus_v = 12.0F;
    return input;
}

void dc_and_protection() {
    auto input = sample();
    Controller locked(Config{});
    assert(!locked.local_action(input));
    assert(!locked.tick(input).enabled);

    Controller controller(test_config());
    assert(!controller.accept({Opcode::target, Mode::dc, 0, 100}));
    assert(controller.local_action(input));
    assert(!controller.tick(input).enabled);
    assert(controller.accept({Opcode::target, Mode::dc, 1, 100}));
    Output output;
    for (int i = 0; i < 10; ++i) output = controller.tick(input);
    assert(output.enabled && output.dc_duty > 0.0F && output.dc_forward);
    std::cout << "DC: 12 V, 0 rpm, target 100 rpm => "
              << output.dc_duty * 100.0F << "% forward PWM\n";
    assert(!controller.accept({Opcode::target, Mode::stepper, 2, 3}));
    input.bus_v = 25.0F;
    assert(!controller.tick(input).enabled && controller.fault() == StopReason::overvoltage);
    assert(!controller.local_action(input));
    input.bus_v = 12.0F;
    assert(!controller.tick(input).enabled);
    assert(controller.local_action(input));
    assert(!controller.tick(input).enabled);
    assert(controller.accept({Opcode::target, Mode::dc, 3, -100}));
    for (int i = 0; i < 10; ++i) output = controller.tick(input);
    assert(output.enabled && output.dc_duty > 0.0F && !output.dc_forward);
    input.dc_current = -3.0F;
    assert(!controller.tick(input).enabled && controller.fault() == StopReason::overcurrent);
    std::cout << "Protection: overvoltage and reverse overcurrent latched; reset requires a safe sample and a fresh target\n";
}

void dc_feedback_timeout() {
    auto config = test_config();
    config.dc_stall_duty = 0.1F;
    config.dc_stall_ticks = 20;
    const auto input = sample();
    Controller controller(config);
    assert(controller.local_action(input));
    assert(controller.accept({Opcode::target, Mode::dc, 1, 150}));
    for (unsigned i = 0; i < config.dc_stall_ticks - 1; ++i) assert(controller.tick(input).enabled);
    assert(!controller.tick(input).enabled && controller.fault() == StopReason::feedback);
    std::cout << "DC feedback: stalled or disconnected encoder latched under sustained drive\n";
}

void dc_supply_sag_and_bad_profile() {
    auto config = test_config();
    auto input = sample();
    input.bus_v = 23.0F;
    Controller controller(config);
    assert(controller.local_action(input));
    assert(controller.accept({Opcode::target, Mode::dc, 1, 1500}));
    assert(controller.tick(input).dc_duty <= 0.90F);
    input.bus_v = 9.0F;
    const auto output = controller.tick(input);
    assert(output.enabled && output.dc_duty <= 0.90F);

    config.dc_gains[0] = std::numeric_limits<float>::infinity();
    Controller malformed(config);
    assert(!malformed.local_action(input));
    std::cout << "DC: in-range supply sag stayed within 90% PWM; invalid gains prevented arming\n";
}

void step_direction_and_count() {
    auto config = test_config();
    Controller controller(config);
    const auto input = sample();
    assert(controller.local_action(input));
    const double travel = 100.0 * 360.0 / config.steps_per_turn;
    assert(controller.accept({Opcode::target, Mode::stepper, 1, -travel}));
    unsigned pulses = 0;
    for (int i = 0; i < 10000; ++i) {
        if (i % 1000 == 0) assert(controller.accept({Opcode::target, Mode::stepper, 1, -travel}));
        auto output = controller.tick(input);
        if (output.step_pulse) {
            assert(!output.step_forward);
            ++pulses;
        }
    }
    assert(pulses == 100);
    assert(controller.accept({Opcode::target, Mode::stepper, 2, 0}));
    pulses = 0;
    for (int i = 0; i < 10000; ++i) {
        if (i % 1000 == 0) assert(controller.accept({Opcode::target, Mode::stepper, 2, 0}));
        auto output = controller.tick(input);
        if (output.step_pulse) {
            assert(output.step_forward);
            ++pulses;
        }
    }
    assert(pulses == 100);
    std::cout << "Step: 100 reverse pulses followed by 100 forward pulses\n";
}

void bldc_and_timeout() {
    auto input = sample();
    Controller controller(test_config());
    assert(controller.local_action(input));
    assert(controller.accept({Opcode::target, Mode::bldc, 1, 150}));
    Output output;
    for (int i = 0; i < 20; ++i) output = controller.tick(input);
    assert(output.enabled);
    for (float duty : output.phase_duty) assert(duty > 0.0F && duty < 1.0F);
    assert(output.phase_duty[1] > output.phase_duty[0] && output.phase_duty[0] > output.phase_duty[2]);
    std::cout << "BLDC: injected angle 0 rad, zero phase current => duties "
              << output.phase_duty[0] << ", " << output.phase_duty[1] << ", " << output.phase_duty[2] << '\n';
    for (int i = 0; i < 2500; ++i) output = controller.tick(input);
    assert(!output.enabled && controller.fault() == StopReason::timeout);
    assert(controller.local_action(input));
    assert(controller.accept({Opcode::target, Mode::bldc, 2, 150}));
    input.electrical_angle = std::numeric_limits<float>::quiet_NaN();
    assert(!controller.tick(input).enabled && controller.fault() == StopReason::sensor);
    input = sample();
    assert(controller.local_action(input));
    assert(controller.accept({Opcode::target, Mode::bldc, 3, 150}));
    input.driver_fault = true;
    assert(!controller.tick(input).enabled && controller.fault() == StopReason::driver);
    std::cout << "Protection: command timeout, invalid sensor and driver fault disable output\n";
}

void physical_frame_format() {
    for (auto link : {Transport::can, Transport::rs485}) {
        const auto host = encode(link, {Opcode::target, Mode::stepper, 7, -12.5});
        auto packet = encode_packet(link, {Opcode::target, Mode::stepper, 7, -12.5});
        assert(host.id == packet.id);
        assert(host.bytes == std::vector<std::uint8_t>(packet.bytes.begin(), packet.bytes.begin() + packet.size));
        auto command = decode_packet(link, packet);
        assert(command && command->target == -12.5 && command->sequence == 7);
        --packet.size;
        assert(!decode_packet(link, packet));
    }
    const auto valid = encode_packet(Transport::rs485, {Opcode::target, Mode::dc, 1, 250});
    Rs485Receiver receiver;
    auto damaged = valid;
    damaged.bytes[5] ^= 1;
    for (std::size_t i = 0; i < damaged.size; ++i) assert(!receiver.push(damaged.bytes[i]));
    assert(!receiver.push(0xA5));
    receiver.reset();
    for (std::size_t i = 0; i + 1 < valid.size; ++i) assert(!receiver.push(valid.bytes[i]));
    auto command = receiver.push(valid.bytes[valid.size - 1]);
    assert(command && command->target == 250.0);
    std::cout << "CAN/RS-485: compatible payloads, malformed length and CRC rejected\n";
}
}  // namespace

int main() {
    dc_and_protection();
    dc_feedback_timeout();
    dc_supply_sag_and_bad_profile();
    step_direction_and_count();
    bldc_and_timeout();
    physical_frame_format();
}
