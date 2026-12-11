#pragma once

#include "types.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace motor {

enum class Opcode : std::uint8_t { target = 1, ack = 2 };

struct Command {
    Opcode opcode;
    Mode mode;
    std::uint8_t sequence;
    double target;
};

struct Frame {
    std::optional<std::uint16_t> id;
    std::vector<std::uint8_t> bytes;
};

Frame encode(Transport transport, Command command);
std::optional<Command> decode(Transport transport, const Frame& frame);
std::string hex_bytes(const Frame& frame);

}  // namespace motor
