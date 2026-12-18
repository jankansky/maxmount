// SPDX-License-Identifier: GPL-3.0-or-later
// Technosoft iPOS PVT points (interpolated position mode 7, sub-mode -1) as sent in 0x60C1
// sub 1 + 2: one 8-byte RxPDO per point. Layout verified on el (iPOS4808 MY-CAN-STO, F514K):
//   b0 pos[7:0]  b1 pos[15:8]  b2 vel[15:8]  b3 pos[23:16]  b4 vel[23:16]  b5 vel[31:24]
//   b6 time[7:0] b7 counter << 1 | time[8]
// pos: 24-bit signed (relative mode: the displacement over the segment), counts;
// vel: the top 24 bits of a 16.16 counts/sample value, i.e. counts/sample with 8 fraction bits;
// time: 1..511 samples; counter: 7-bit integrity counter (accepted only if equal to the
// drive's own, which then increments; see docs/design.md).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace maxmount::canopen {

inline constexpr std::int32_t kPvtPosMax = (1 << 23) - 1;
inline constexpr std::int32_t kPvtPosMin = -(1 << 23);
inline constexpr std::int32_t kPvtVelMax = (1 << 23) - 1;  // 1/256 counts per sample
inline constexpr std::int32_t kPvtVelMin = -(1 << 23);
inline constexpr int kPvtTimeMax = 511;

struct PvtPoint {
    std::int32_t pos = 0;      // counts (relative: displacement over the segment)
    std::int32_t vel = 0;      // 1/256 counts per sample, at the segment's end
    std::uint16_t time = 1;    // samples, 1..511
    std::uint8_t counter = 0;  // 0..127
    bool operator==(const PvtPoint&) const = default;
};

using Frame = std::array<std::uint8_t, 8>;

bool representable(const PvtPoint& p) noexcept;
// p must be representable(); out-of-range fields are masked as the drive would truncate them.
Frame encode(const PvtPoint& p) noexcept;
PvtPoint decode(const Frame& f) noexcept;

// Velocity in counts/s as the drive's 1/256 counts-per-sample units, for a sample lasting
// sample_s seconds of host time; saturated to the 24-bit range.
std::int32_t vel_units(double counts_per_s, double sample_s) noexcept;

// 0x2072 (PVTSTS) bits.
namespace pvt_status {
inline constexpr std::uint16_t kEmpty = 1u << 15;
inline constexpr std::uint16_t kLow = 1u << 14;
inline constexpr std::uint16_t kFull = 1u << 13;
inline constexpr std::uint16_t kIntegrityError = 1u << 12;
inline constexpr std::uint16_t kQuickStopEmpty = 1u << 11;  // emptied with a moving last point
inline constexpr std::uint16_t kPtDiscarded = 1u << 10;
inline constexpr std::uint16_t kCounterMask = 0x7F;
}  // namespace pvt_status

// 0x2074 (SETPVT) bits; write each operation separately (verified on el).
namespace pvt_command {
inline constexpr std::uint16_t kClear = 1u << 15;
inline constexpr std::uint16_t kNoIntegrityCheck = 1u << 14;
inline constexpr std::uint16_t kSetCounter = 1u << 13;  // to bits 0..6
inline constexpr std::uint16_t kInitialPosition = 1u << 12;
inline constexpr std::uint16_t kChangeLow = 1u << 7;    // low threshold in bits 8..11
constexpr std::uint16_t set_low(int points) noexcept {
    return static_cast<std::uint16_t>(kChangeLow | ((points & 0xF) << 8));
}
}  // namespace pvt_command

// A Technosoft PVT status emergency (EMCY code 0xFF01; 0x2072 in bytes 3..4): the status.
std::optional<std::uint16_t> pvt_status_from_emcy(const std::uint8_t* data, std::size_t len) noexcept;

}  // namespace maxmount::canopen
