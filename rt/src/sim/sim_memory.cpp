// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/sim/sim_memory.hpp"

#include <algorithm>
#include <cstring>

namespace maxmount::sim {

SimDriveMemory::SimDriveMemory(const SimServoUpdate& base) { rebase(base); }

void SimDriveMemory::rebase(const SimServoUpdate& base) {
    base_ = base;
    for (std::uint16_t a : {kKPP, kKIP, kKPS, kKIS}) words_[a] = static_cast<std::uint16_t>(kGainUnit);
    const int n = std::clamp(base.n_filters, 0, SimServoUpdate::kMaxFilters);
    words_[kBqCount] = static_cast<std::uint16_t>(n);
    for (int k = 0; k < SimServoUpdate::kMaxFilters; ++k) {
        const std::uint16_t a = static_cast<std::uint16_t>(kBqBase + kBqStride * k);
        const Biquad b = k < n ? base.filters[k] : Biquad{0.0, 0.0, 0.0, 0.0, 0.0};
        put_float(a + 0, b.a1);
        put_float(a + 2, b.a2);
        put_float(a + 4, b.b0);
        put_float(a + 6, b.b1);
        put_float(a + 8, b.b2);
    }
}

std::uint16_t SimDriveMemory::word(std::uint16_t addr) const {
    const auto it = words_.find(addr);
    return it == words_.end() ? 0 : it->second;
}

void SimDriveMemory::put_float(std::uint16_t addr, double v) {
    const float f = static_cast<float>(v);
    std::uint32_t u = 0;
    std::memcpy(&u, &f, 4);
    words_[addr] = static_cast<std::uint16_t>(u & 0xFFFF);
    words_[static_cast<std::uint16_t>(addr + 1)] = static_cast<std::uint16_t>(u >> 16);
}

double SimDriveMemory::get_float(std::uint16_t addr) const {
    const std::uint32_t u = word(addr) | (static_cast<std::uint32_t>(word(static_cast<std::uint16_t>(addr + 1))) << 16);
    float f = 0;
    std::memcpy(&f, &u, 4);
    return f;
}

bool SimDriveMemory::is_servo(std::uint16_t a) noexcept {
    return a == kKPP || a == kKIP || a == kKPS || a == kKIS || a == kBqCount ||
           (a >= kBqBase && a < kBqBase + kBqStride * SimServoUpdate::kMaxFilters);
}

void SimDriveMemory::advance() noexcept {
    if (cfg_ & 0x80) return;  // no auto-increment
    const std::uint32_t step = (cfg_ & 1) ? 2 : 1;
    cfg_ = ((static_cast<std::uint32_t>(address()) + step) & 0xFFFF) << 16 | (cfg_ & 0xFFFF);
}

std::optional<std::uint32_t> SimDriveMemory::read_sdo(std::uint16_t index, std::uint8_t subindex, std::size_t bytes) {
    if (subindex != 0 || bytes != 4) return std::nullopt;
    if (index == 0x2064) return cfg_;
    if (index != 0x2066 || !data_memory()) return std::nullopt;
    const std::uint16_t a = address();
    std::uint32_t v = word(a);
    if (cfg_ & 1) v |= static_cast<std::uint32_t>(word(static_cast<std::uint16_t>(a + 1))) << 16;
    advance();
    return v;
}

bool SimDriveMemory::write_sdo(std::uint16_t index, std::uint8_t subindex, std::uint32_t value, std::size_t bytes,
                               bool& changed) {
    changed = false;
    if (subindex != 0 || bytes != 4) return false;
    if (index == 0x2064) {
        cfg_ = value;
        return true;
    }
    if (index != 0x2065 || !data_memory()) return false;
    const std::uint16_t a = address();
    words_[a] = static_cast<std::uint16_t>(value & 0xFFFF);
    changed = is_servo(a);
    bool logger = a == kLogPtr;
    if (cfg_ & 1) {
        const std::uint16_t a2 = static_cast<std::uint16_t>(a + 1);
        words_[a2] = static_cast<std::uint16_t>(value >> 16);
        changed = changed || is_servo(a2);
        logger = logger || a2 == kLogPtr;
    }
    if (logger) arm_logger();
    advance();
    return true;
}

void SimDriveMemory::put32(std::uint16_t addr, std::uint32_t v) {
    words_[addr] = static_cast<std::uint16_t>(v & 0xFFFF);
    words_[static_cast<std::uint16_t>(addr + 1)] = static_cast<std::uint16_t>(v >> 16);
}

void SimDriveMemory::arm_logger() {
    log_ptr_ = word(kLogPtr);
    log_sub_ = 0;
    if (log_ptr_ & 3) log_wp_ = word(static_cast<std::uint16_t>((log_ptr_ & 0xFFFC) + 3));
}

void SimDriveMemory::step(std::int32_t apos, std::int32_t tpos, std::int16_t iqref) {
    put32(kAtime, ++atime_);
    put32(kApos, static_cast<std::uint32_t>(apos));
    put32(kTpos, static_cast<std::uint32_t>(tpos));
    words_[kIqref] = static_cast<std::uint16_t>(iqref);
    if (word(kLogPtr) != log_ptr_) arm_logger();
    if (!(log_ptr_ & 3)) return;
    const auto b = static_cast<std::uint16_t>(log_ptr_ & 0xFFFC);
    const std::uint16_t left = word(b);
    if (left == 0) return;
    if (++log_sub_ < std::max<std::uint16_t>(1, word(static_cast<std::uint16_t>(b + 2)))) return;
    log_sub_ = 0;
    for (std::uint16_t k = static_cast<std::uint16_t>(b + 4); k < b + 4 + 64; ++k) {
        const std::uint16_t addr = word(k);
        if (addr == 0) break;
        words_[log_wp_++] = word(addr);
    }
    words_[b] = static_cast<std::uint16_t>(left - 1);
}

SimServoUpdate SimDriveMemory::servo() const {
    SimServoUpdate u = base_;
    auto scale = [&](std::uint16_t a) { return static_cast<double>(static_cast<std::int16_t>(word(a))) / kGainUnit; };
    const double sp = scale(kKPP), ss = scale(kKPS), si = scale(kKIS);
    u.kp_pos = base_.kp_pos * std::max(sp, 0.0);
    u.kv = base_.kv * std::max(ss, 0.0);
    // The speed PI's integral gain is kv x ki_speed (sim_plant.cpp): KIS scales that product.
    u.ki_speed = ss > 0 ? base_.ki_speed * std::max(si, 0.0) / ss : 0.0;
    u.n_filters = std::clamp(static_cast<int>(static_cast<std::int16_t>(word(kBqCount))), 0, SimServoUpdate::kMaxFilters);
    for (int k = 0; k < u.n_filters; ++k) {
        const std::uint16_t a = static_cast<std::uint16_t>(kBqBase + kBqStride * k);
        u.filters[k] = {get_float(a + 4), get_float(a + 6), get_float(a + 8), get_float(a + 0), get_float(a + 2)};
    }
    return u;
}

}  // namespace maxmount::sim
