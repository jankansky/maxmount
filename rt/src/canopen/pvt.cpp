// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/canopen/pvt.hpp"

#include <algorithm>
#include <cmath>

namespace maxmount::canopen {

bool representable(const PvtPoint& p) noexcept {
    return p.pos >= kPvtPosMin && p.pos <= kPvtPosMax && p.vel >= kPvtVelMin && p.vel <= kPvtVelMax &&
           p.time >= 1 && p.time <= kPvtTimeMax && p.counter <= 0x7F;
}

Frame encode(const PvtPoint& p) noexcept {
    const auto pos = static_cast<std::uint32_t>(p.pos) & 0xFFFFFFu;
    const auto vel = static_cast<std::uint32_t>(p.vel) & 0xFFFFFFu;  // = 16.16 value >> 8
    return {static_cast<std::uint8_t>(pos),
            static_cast<std::uint8_t>(pos >> 8),
            static_cast<std::uint8_t>(vel),
            static_cast<std::uint8_t>(pos >> 16),
            static_cast<std::uint8_t>(vel >> 8),
            static_cast<std::uint8_t>(vel >> 16),
            static_cast<std::uint8_t>(p.time & 0xFF),
            static_cast<std::uint8_t>(((p.counter & 0x7F) << 1) | ((p.time >> 8) & 1))};
}

PvtPoint decode(const Frame& f) noexcept {
    const auto sext24 = [](std::uint32_t v) {
        return static_cast<std::int32_t>(v << 8) >> 8;
    };
    PvtPoint p;
    p.pos = sext24(f[0] | (f[1] << 8) | (static_cast<std::uint32_t>(f[3]) << 16));
    p.vel = sext24(f[2] | (f[4] << 8) | (static_cast<std::uint32_t>(f[5]) << 16));
    p.time = static_cast<std::uint16_t>(f[6] | ((f[7] & 1) << 8));
    p.counter = static_cast<std::uint8_t>(f[7] >> 1);
    return p;
}

std::int32_t vel_units(double counts_per_s, double sample_s) noexcept {
    const double v = std::round(counts_per_s * sample_s * 256.0);
    if (!(v == v)) return 0;
    return static_cast<std::int32_t>(std::clamp(v, static_cast<double>(kPvtVelMin), static_cast<double>(kPvtVelMax)));
}

std::optional<std::uint16_t> pvt_status_from_emcy(const std::uint8_t* data, std::size_t len) noexcept {
    if (len < 5 || data[0] != 0x01 || data[1] != 0xFF) return std::nullopt;
    return static_cast<std::uint16_t>(data[3] | (data[4] << 8));
}

}  // namespace maxmount::canopen
