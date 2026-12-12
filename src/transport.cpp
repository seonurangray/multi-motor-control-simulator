#include "transport.hpp"

#include <algorithm>
#include <iomanip>
#include <sstream>

namespace motor {

Frame encode(Transport transport, Command command) {
    const Packet packet = encode_packet(transport, command);
    return {packet.id, {packet.bytes.begin(), packet.bytes.begin() + packet.size}};
}

std::optional<Command> decode(Transport transport, const Frame& frame) {
    Packet packet;
    if (frame.bytes.size() > packet.bytes.size()) return std::nullopt;
    packet.id = frame.id;
    packet.size = frame.bytes.size();
    std::copy(frame.bytes.begin(), frame.bytes.end(), packet.bytes.begin());
    return decode_packet(transport, packet);
}

std::string hex_bytes(const Frame& frame) {
    std::ostringstream out;
    out << std::setfill('0') << std::uppercase << std::hex;
    for (std::size_t i = 0; i < frame.bytes.size(); ++i) {
        if (i != 0) out << ' ';
        out << std::setw(2) << static_cast<unsigned>(frame.bytes[i]);
    }
    return out.str();
}

}  // namespace motor
