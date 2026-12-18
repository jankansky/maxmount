// SPDX-License-Identifier: GPL-3.0-or-later
// Maps a drive-side time scale x (e.g. PVT segment boundaries, or the drive's 0x1013 clock in
// microseconds) to host time from observations (x, host receive time). Every observation
// arrives late by a transport latency that is never negative (CAN frame, USB polling, the
// kernel), so the line is fitted through the *lower envelope*: the slope by least squares over
// a window, the offset from the earliest arrival relative to it, less the smallest latency
// the link can have. RT-safe: fixed storage, no allocation.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "maxmount/common/time.hpp"

namespace maxmount::canopen {

class LinearClock {
public:
    static constexpr std::size_t kCapacity = 1024;
    static constexpr std::size_t kRecent = 100;  // offset window before the slope is fitted

    // min_latency_ns: the shortest possible delay from the event to its host timestamp.
    // min_span_ns: the slope is fitted only once the observations span this much host time;
    // until then the prior's rate (nominally right to a few ppm) is better than a short fit.
    explicit LinearClock(nanos min_latency_ns = 0, nanos min_span_ns = 5'000'000'000)
        : min_latency_(min_latency_ns), min_span_(min_span_ns) {}

    // Before (and until) there are enough observations: host = h0 + rate_ns * x.
    void set_prior(nanos h0, double rate_ns) noexcept;
    void reset() noexcept;
    void add(double x, nanos host_rx) noexcept;

    nanos at(double x) const noexcept;          // host time of x
    double x_at(nanos host) const noexcept;     // inverse
    double rate_ns() const noexcept { return b_; }
    bool fitted() const noexcept { return fitted_; }
    std::size_t count() const noexcept { return n_; }
    // How tightly the envelope is defined: the 10th-percentile arrival minus the earliest (ns).
    nanos spread_ns() const noexcept { return spread_; }

private:
    void fit() noexcept;

    nanos min_latency_;
    nanos min_span_;
    nanos h_ref_ = 0;  // host times are stored relative to this
    bool have_ref_ = false;
    std::array<double, kCapacity> x_{}, h_{};
    std::array<double, kCapacity> scratch_{};
    std::size_t n_ = 0, head_ = 0;
    double a_ = 0.0;  // host - h_ref_ = a_ + b_ * x
    double b_ = 1.0;
    bool fitted_ = false;
    nanos spread_ = 0;
};

// Extends a wrapping 32-bit counter (0x1013 in microseconds wraps every 71.6 min) to 64 bits.
class Unwrap32 {
public:
    std::int64_t update(std::uint32_t raw) noexcept {
        if (!init_) {
            init_ = true;
            acc_ = raw;
        } else {
            acc_ += static_cast<std::int32_t>(raw - last_);
        }
        last_ = raw;
        return acc_;
    }

private:
    bool init_ = false;
    std::uint32_t last_ = 0;
    std::int64_t acc_ = 0;
};

}  // namespace maxmount::canopen
