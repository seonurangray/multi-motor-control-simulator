#pragma once

#include "wire.hpp"
#include <string>
#include <vector>

namespace motor {

struct Frame {
    std::optional<std::uint16_t> id;
    std::vector<std::uint8_t> bytes;
};

Frame encode(Transport transport, Command command);
std::optional<Command> decode(Transport transport, const Frame& frame);
std::string hex_bytes(const Frame& frame);

}  // namespace motor
