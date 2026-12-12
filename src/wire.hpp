#pragma once

#include "types.hpp"
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace motor {

enum class Opcode : std::uint8_t { target = 1, ack = 2 };

struct Command {
    Opcode opcode;
    Mode mode;
    std::uint8_t sequence;
    double target;
};

inline constexpr std::uint16_t target_id = 0x120;
inline constexpr std::uint16_t ack_id = 0x121;
inline constexpr std::size_t can_size = 8;
inline constexpr std::size_t rs485_size = 13;
inline constexpr std::uint8_t rs485_sync = 0xA5;
inline constexpr std::uint8_t rs485_address = 0x21;

struct Packet {
    std::optional<std::uint16_t> id;
    std::array<std::uint8_t, rs485_size> bytes{};
    std::size_t size = 0;
};

inline std::uint16_t wire_crc(const Packet& packet) {
    std::uint16_t crc = 0xFFFF;
    for (std::size_t i = 1; i < packet.size - 2; ++i) {
        crc ^= static_cast<std::uint16_t>(static_cast<unsigned>(packet.bytes[i]) << 8);
        for (int bit = 0; bit < 8; ++bit) {
            const auto shifted = static_cast<std::uint16_t>(crc << 1);
            crc = static_cast<std::uint16_t>(crc & 0x8000 ? shifted ^ 0x1021 : shifted);
        }
    }
    return crc;
}

inline std::uint16_t frame_id(Opcode opcode) {
    return opcode == Opcode::target ? target_id : ack_id;
}

inline Packet encode_packet(Transport link, Command command) {
    Packet packet;
    if (!std::isfinite(command.target) || std::abs(command.target) > 2147483.647) return packet;
    const auto raw = static_cast<std::uint32_t>(static_cast<std::int32_t>(std::round(command.target * 1000.0)));
    const bool can = link == Transport::can;
    const std::size_t start = can ? 0 : 3;
    auto& bytes = packet.bytes;
    packet.size = can ? can_size : rs485_size;
    if (can) {
        packet.id = frame_id(command.opcode);
    } else {
        bytes[0] = rs485_sync;
        bytes[1] = rs485_address;
        bytes[2] = can_size;
    }
    bytes[start] = 1;
    bytes[start + 1] = static_cast<std::uint8_t>(command.opcode);
    bytes[start + 2] = static_cast<std::uint8_t>(command.mode);
    bytes[start + 3] = command.sequence;
    for (unsigned i = 0; i < 4; ++i) bytes[start + 4 + i] = static_cast<std::uint8_t>(raw >> (8 * i));
    if (!can) {
        const auto crc = wire_crc(packet);
        bytes[11] = static_cast<std::uint8_t>(crc >> 8);
        bytes[12] = static_cast<std::uint8_t>(crc);
    }
    return packet;
}

inline std::optional<Command> decode_packet(Transport link, const Packet& packet) {
    const auto& bytes = packet.bytes;
    std::size_t start = 0;
    if (link == Transport::can) {
        if (!packet.id || packet.size != can_size) return std::nullopt;
    } else {
        if (packet.id || packet.size != rs485_size || bytes[0] != rs485_sync
            || bytes[1] != rs485_address || bytes[2] != can_size) return std::nullopt;
        const auto transmitted = static_cast<std::uint16_t>((bytes[11] << 8) | bytes[12]);
        if (wire_crc(packet) != transmitted) return std::nullopt;
        start = 3;
    }
    const auto opcode = static_cast<Opcode>(bytes[start + 1]);
    if (bytes[start] != 1 || (opcode != Opcode::target && opcode != Opcode::ack)
        || bytes[start + 2] > static_cast<std::uint8_t>(Mode::bldc)
        || (packet.id && *packet.id != frame_id(opcode))) return std::nullopt;
    std::uint32_t raw = 0;
    for (unsigned i = 0; i < 4; ++i) raw |= static_cast<std::uint32_t>(bytes[start + 4 + i]) << (8 * i);
    const auto signed_value = raw < 0x80000000u ? static_cast<std::int64_t>(raw)
                                               : static_cast<std::int64_t>(raw) - 0x100000000LL;
    const auto mode = static_cast<Mode>(bytes[start + 2]);
    const double target = static_cast<double>(signed_value) / 1000.0;
    if (std::abs(target) > max_target(mode)) return std::nullopt;
    return Command{opcode, mode, bytes[start + 3], target};
}

class Rs485Receiver {
public:
    std::optional<Command> push(std::uint8_t byte) {
        if (packet_.size == 0 && byte != rs485_sync) return std::nullopt;
        if ((packet_.size == 1 && byte != rs485_address) ||
            (packet_.size == 2 && byte != can_size)) {
            reset();
            if (byte != rs485_sync) return std::nullopt;
        }
        packet_.bytes[packet_.size++] = byte;
        if (packet_.size < rs485_size) return std::nullopt;
        const auto command = decode_packet(Transport::rs485, packet_);
        reset();
        if (!command && byte == rs485_sync) packet_.bytes[packet_.size++] = byte;
        return command;
    }

    void reset() { packet_.size = 0; }

private:
    Packet packet_{};
};

}  // namespace motor
