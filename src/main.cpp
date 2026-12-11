#include "simulation.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

using motor::Fault;
using motor::Mode;
using motor::Settings;
using motor::Transport;

constexpr const char* usage =
    "Usage: motor-sim [--motor dc|stepper|bldc] [--target NUMBER] [--duration SECONDS]\n"
    "                 [--transport can|rs485] [--scenario normal|overcurrent|overvoltage] [--reset]\n"
    "Targets are rpm for DC/BLDC and degrees for Step. Output is JSON.\n";

double number(const std::string& text) {
    std::size_t consumed = 0;
    const double value = std::stod(text, &consumed);
    if (consumed != text.size() || !std::isfinite(value)) {
        throw std::invalid_argument("expected a finite number");
    }
    return value;
}

template <typename Enum>
Enum option(const std::string& input, std::initializer_list<Enum> options) {
    for (const Enum value : options) {
        if (input == motor::name(value)) {
            return value;
        }
    }
    throw std::invalid_argument("unsupported option: " + input);
}

Settings parse(int argc, char** argv) {
    Settings settings;
    std::optional<double> target;
    for (int i = 1; i < argc; ++i) {
        const std::string flag = argv[i];
        if (flag == "--reset") {
            settings.reset = true;
            continue;
        }
        if (i + 1 >= argc) {
            throw std::invalid_argument("expected a value for " + flag);
        }

        const std::string value = argv[++i];
        if (flag == "--motor") {
            settings.mode = option(value, {Mode::dc, Mode::stepper, Mode::bldc});
        } else if (flag == "--target") {
            target = number(value);
        } else if (flag == "--duration") {
            settings.duration_s = number(value);
        } else if (flag == "--transport") {
            settings.transport = option(value, {Transport::can, Transport::rs485});
        } else if (flag == "--scenario") {
            settings.scenario = option(value, {Fault::none, Fault::overcurrent, Fault::overvoltage});
        } else {
            throw std::invalid_argument("unknown option: " + flag);
        }
    }
    settings.target = target.value_or(motor::default_target(settings.mode));
    return settings;
}

const char* json_bool(bool value) {
    return value ? "true" : "false";
}

void write_sample(std::ostream& out, const motor::Sample& sample, int phase_count) {
    out << "{\"time_s\":" << sample.time_s << ",\"target\":" << sample.target
        << ",\"speed_rpm\":" << sample.speed_rpm << ",\"position_deg\":" << sample.position_deg
        << ",\"bus_voltage_v\":" << sample.bus_voltage_v << ",\"drive_voltage_v\":" << sample.drive_voltage_v
        << ",\"measured_current_a\":" << sample.measured_current_a
        << ",\"drive_enabled\":" << json_bool(sample.drive_enabled)
        << ",\"phase_current_a\":[" << sample.phase_current_a[0];
    for (int i = 1; i < phase_count; ++i) {
        out << ',' << sample.phase_current_a[i];
    }
    out << "],\"dq_current_a\":";
    if (sample.dq_current_a) {
        out << '[' << sample.dq_current_a->d << ',' << sample.dq_current_a->q << ']';
    } else {
        out << "null";
    }
    out << ",\"commanded_position_deg\":";
    if (sample.commanded_position_deg) {
        out << *sample.commanded_position_deg;
    } else {
        out << "null";
    }
    out << ",\"voltage_limited\":"
        << (sample.voltage_limited ? json_bool(*sample.voltage_limited) : "null");
    out << '}';
}

void write_event(std::ostream& out, const motor::Event& event) {
    out << "{\"time_s\":" << event.time_s << ",\"kind\":\"" << event.kind
        << "\",\"detail\":\"" << event.detail << "\",\"frame_id\":";
    if (event.frame && event.frame->id) {
        out << *event.frame->id;
    } else {
        out << "null";
    }
    out << ",\"frame_hex\":";
    if (event.frame) {
        out << '"' << motor::hex_bytes(*event.frame) << '"';
    } else {
        out << "null";
    }
    out << '}';
}

void write_result(std::ostream& out, const motor::Result& result) {
    const Settings& settings = result.settings;
    const auto& final = result.samples.back();
    out << std::setprecision(10) << "{\"config\":{\"motor\":\"" << motor::name(settings.mode)
        << "\",\"target\":" << settings.target << ",\"target_unit\":\""
        << (settings.mode == Mode::stepper ? "deg" : "rpm")
        << "\",\"duration_s\":" << settings.duration_s << ",\"transport\":\""
        << motor::name(settings.transport) << "\",\"scenario\":\"" << motor::name(settings.scenario)
        << "\",\"reset\":" << json_bool(settings.reset)
        << ",\"current_limit_a\":" << result.current_limit_a << ",\"microsteps\":";
    if (settings.mode == Mode::stepper) {
        out << motor::StepperMotor::microsteps;
    } else {
        out << "null";
    }
    out << "},\"summary\":{\"final_speed_rpm\":" << final.speed_rpm
        << ",\"final_position_deg\":" << final.position_deg
        << ",\"peak_current_a\":" << result.peak_current_a
        << ",\"voltage_limit_hit\":"
        << (settings.mode == Mode::bldc ? json_bool(result.voltage_limit_hit) : "null")
        << ",\"drive_enabled\":" << json_bool(final.drive_enabled) << "},\"events\":[";
    for (std::size_t i = 0; i < result.events.size(); ++i) {
        if (i != 0) {
            out << ',';
        }
        write_event(out, result.events[i]);
    }
    out << "],\"samples\":[";
    for (std::size_t i = 0; i < result.samples.size(); ++i) {
        if (i != 0) {
            out << ',';
        }
        write_sample(out, result.samples[i], result.phase_count);
    }
    out << "]}\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << usage;
        return 0;
    }
    try {
        write_result(std::cout, motor::run_simulation(parse(argc, argv)));
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
