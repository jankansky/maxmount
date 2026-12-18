// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/canopen/linear_clock.hpp"

#include <algorithm>
#include <cmath>

namespace maxmount::canopen {

void LinearClock::set_prior(nanos h0, double rate_ns) noexcept {
    if (!have_ref_) {
        h_ref_ = h0;
        have_ref_ = true;
    }
    a_ = static_cast<double>(h0 - h_ref_);
    b_ = rate_ns;
    fitted_ = false;
}

void LinearClock::reset() noexcept {
    n_ = head_ = 0;
    fitted_ = false;
    spread_ = 0;
}

void LinearClock::add(double x, nanos host_rx) noexcept {
    if (!have_ref_) {
        h_ref_ = host_rx;
        have_ref_ = true;
    }
    x_[head_] = x;
    h_[head_] = static_cast<double>(host_rx - h_ref_);
    head_ = (head_ + 1) % kCapacity;
    n_ = std::min(n_ + 1, kCapacity);
    fit();
}

void LinearClock::fit() noexcept {
    if (n_ == 0) return;
    // Slope: least squares, once the observations span enough of x to define it.
    double sx = 0, sh = 0, xmin = x_[0], xmax = x_[0];
    for (std::size_t i = 0; i < n_; ++i) {
        sx += x_[i];
        sh += h_[i];
        xmin = std::min(xmin, x_[i]);
        xmax = std::max(xmax, x_[i]);
    }
    const double mx = sx / static_cast<double>(n_), mh = sh / static_cast<double>(n_);
    if (n_ >= 8 && (xmax - xmin) * std::abs(b_) >= static_cast<double>(min_span_)) {
        double sxx = 0, sxh = 0;
        for (std::size_t i = 0; i < n_; ++i) {
            const double dx = x_[i] - mx;
            sxx += dx * dx;
            sxh += dx * (h_[i] - mh);
        }
        b_ = sxh / sxx;
        fitted_ = true;
    }
    // Offset: the earliest arrival relative to that slope, less the smallest latency. Until the
    // slope is fitted only the recent observations count, so a rate error cannot accumulate.
    const std::size_t m = fitted_ ? n_ : std::min(n_, kRecent);
    for (std::size_t i = 0; i < m; ++i) {
        const std::size_t j = (head_ + kCapacity - 1 - i) % kCapacity;
        scratch_[i] = h_[j] - b_ * x_[j];
    }
    const auto k = std::min<std::size_t>(m - 1, m / 10);
    const auto end = scratch_.begin() + static_cast<std::ptrdiff_t>(m);
    std::nth_element(scratch_.begin(), scratch_.begin() + static_cast<std::ptrdiff_t>(k), end);
    const double p10 = scratch_[k];
    const double lo = *std::min_element(scratch_.begin(), end);
    a_ = lo - static_cast<double>(min_latency_);
    spread_ = static_cast<nanos>(std::llround(p10 - lo));
}

nanos LinearClock::at(double x) const noexcept { return h_ref_ + static_cast<nanos>(std::llround(a_ + b_ * x)); }

double LinearClock::x_at(nanos host) const noexcept { return (static_cast<double>(host - h_ref_) - a_) / b_; }

}  // namespace maxmount::canopen
