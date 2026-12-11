#include "transport.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

namespace motor {
namespace {

constexpr std::uint16_t target_id = 0x120;
constexpr std::uint16_t ack_id = 0x121;
constexpr std::uint8_t sync = 0xA5;
constexpr std::uint8_t address = 0x21;
constexpr std::uint8_t payload_size = 8;

std::uint16_t crc16(const std::vector<std::uint8_t>& bytes, std::size_t end) {
    std::uint16_t crc = 0xFFFF;
    for (std::size_t i = 1; i < end; ++i) {
        crc ^= static_cast<std::uint16_t>(bytes[i]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            const auto shifted = static_cast<std::uint16_t>(crc << 1);
            crc = crc & 0x8000 ? shifted ^ 0x1021 : shifted;
        }
    }
    return crc;
}

std::uint16_t frame_id(Opcode opcode) {
    return opcode == Opcode::target ? target_id : ack_id;
}

}  // namespace

Frame encode(Transport transport, Command command) {
    const auto scaled = static_cast<std::int32_t>(std::round(command.target * 1000.0));
    const auto raw = static_cast<std::uint32_t>(scaled);
    Frame frame;
    if (transport == Transport::can) {
        frame.id = frame_id(command.opcode);
    } else {
        frame.bytes = {sync, address, payload_size};
    }

    frame.bytes.insert(frame.bytes.end(), {
        1, static_cast<std::uint8_t>(command.opcode), static_cast<std::uint8_t>(command.mode),
        command.sequence, static_cast<std::uint8_t>(raw), static_cast<std::uint8_t>(raw >> 8),
        static_cast<std::uint8_t>(raw >> 16), static_cast<std::uint8_t>(raw >> 24)
    });
    if (transport == Transport::rs485) {
        const auto crc = crc16(frame.bytes, frame.bytes.size());
        frame.bytes.push_back(static_cast<std::uint8_t>(crc >> 8));
        frame.bytes.push_back(static_cast<std::uint8_t>(crc));
    }
    return frame;
}

std::optional<Command> decode(Transport transport, const Frame& frame) {
    const auto& bytes = frame.bytes;
    std::size_t start = 0;
    if (transport == Transport::can) {
        if (!frame.id || bytes.size() != payload_size) {
            return std::nullopt;
        }
    } else {
        if (frame.id || bytes.size() != 5 + payload_size || bytes[0] != sync
            || bytes[1] != address || bytes[2] != payload_size) {
            return std::nullopt;
        }
        const std::size_t crc_start = bytes.size() - 2;
        const auto transmitted = static_cast<std::uint16_t>((bytes[crc_start] << 8) | bytes[crc_start + 1]);
        if (crc16(bytes, crc_start) != transmitted) {
            return std::nullopt;
        }
        start = 3;
    }

    const auto opcode = static_cast<Opcode>(bytes[start + 1]);
    if (bytes[start] != 1 || (opcode != Opcode::target && opcode != Opcode::ack)
        || bytes[start + 2] > static_cast<std::uint8_t>(Mode::bldc)
        || (frame.id && *frame.id != frame_id(opcode))) {
        return std::nullopt;
    }
    std::uint32_t raw = 0;
    for (int i = 0; i < 4; ++i) {
        raw |= static_cast<std::uint32_t>(bytes[start + 4 + i]) << (8 * i);
    }
    const auto signed_value = raw < 0x80000000u ? static_cast<std::int64_t>(raw)
                                               : static_cast<std::int64_t>(raw) - 0x100000000LL;
    const auto mode = static_cast<Mode>(bytes[start + 2]);
    const double target = static_cast<double>(signed_value) / 1000.0;
    if (std::abs(target) > max_target(mode)) {
        return std::nullopt;
    }
    return Command{opcode, mode, bytes[start + 3], target};
}

std::string hex_bytes(const Frame& frame) {
    std::ostringstream out;
    out << std::setfill('0') << std::uppercase << std::hex;
    for (std::size_t i = 0; i < frame.bytes.size(); ++i) {
        if (i != 0) {
            out << ' ';
        }
        out << std::setw(2) << static_cast<unsigned>(frame.bytes[i]);
    }
    return out.str();
}

}  // namespace motor
