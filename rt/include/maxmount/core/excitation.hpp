// SPDX-License-Identifier: GPL-3.0-or-later
// Periodic multisine excitation for frequency-response measurement (system identification).
//
// The signal is added to an axis's position command while the drive's own loops hold the
// axis. Every tone is an exact harmonic of 1 / (period_cycles x dt), so each period repeats
// exactly. Analysis averages whole periods at the excited frequencies, and the response is
// taken relative to the excitation, which removes the effect of the closed loop.
//
// Timeline: one fade-in period (raised cosine), `periods` steady periods (the ones analysed),
// one fade-out period. Tones are spaced logarithmically over [f_lo, f_hi] when there are more
// harmonics than kMaxTones. Schroeder phases keep the crest factor low; the RMS is set to
// amplitude / 2, so the peak is close to `amplitude`.
//
// Shaping: with corner_hz > 0 each tone's amplitude is weighted by 1 / (1 + (f / corner)^2),
// flat below the corner and falling as 1/f^2 above it, so the acceleration (and the torque a
// drive with acceleration feedforward asks for) stays roughly flat instead of growing as f^2
// and saturating the drive.
//
// RT-safe: no allocation; start() makes up to kMaxTones sin/cos calls, next() a complex rotation per
// tone.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace maxmount {

struct ExcitationSpec {
    double amplitude = 0.0;            // axis units (rad), approximate peak
    double f_lo_hz = 1.0;
    double f_hi_hz = 100.0;
    std::uint32_t period_cycles = 2000;
    std::uint32_t periods = 4;         // steady periods, excluding fade-in and fade-out
    double corner_hz = 0.0;            // 0 = flat; else amplitude ~ 1 / (1 + (f / corner)^2)
};

class Multisine {
public:
    static constexpr int kMaxTones = 512;  // ~3 us per cycle on a Pi 4 while exciting

    // Returns false (and stays idle) if the spec cannot produce at least one tone.
    bool start(const ExcitationSpec& spec, double dt) noexcept {
        stop();
        if (!(spec.amplitude > 0.0) || !(dt > 0.0) || spec.period_cycles < 8 || spec.periods == 0) return false;
        const double n = static_cast<double>(spec.period_cycles);
        const double f0 = 1.0 / (n * dt);
        const auto k_lo = static_cast<std::int64_t>(std::max(1.0, std::ceil(spec.f_lo_hz / f0)));
        const auto k_max = static_cast<std::int64_t>(spec.period_cycles / 2 - 1);  // below Nyquist
        const auto k_hi = std::min<std::int64_t>(k_max, static_cast<std::int64_t>(std::floor(spec.f_hi_hz / f0)));
        if (k_hi < k_lo) return false;
        // Harmonic numbers: all of them, or log-spaced unique ones.
        tones_ = 0;
        const std::int64_t count = k_hi - k_lo + 1;
        if (count <= kMaxTones) {
            for (std::int64_t k = k_lo; k <= k_hi; ++k) harmonic_[tones_++] = static_cast<std::uint32_t>(k);
        } else {
            const double r = std::log(static_cast<double>(k_hi) / static_cast<double>(k_lo));
            std::int64_t last = 0;
            for (int i = 0; i < kMaxTones; ++i) {
                auto k = static_cast<std::int64_t>(std::llround(k_lo * std::exp(r * i / (kMaxTones - 1))));
                k = std::max(k, last + 1);
                if (k > k_hi) break;
                harmonic_[tones_++] = static_cast<std::uint32_t>(k);
                last = k;
            }
        }
        auto weight = [&](int i) {
            if (!(spec.corner_hz > 0.0)) return 1.0;
            const double r = harmonic_[i] * f0 / spec.corner_hz;
            return 1.0 / (1.0 + r * r);
        };
        double ss = 0.0;
        for (int i = 0; i < tones_; ++i) ss += weight(i) * weight(i) / 2.0;
        const double a = spec.amplitude / 2.0 / std::sqrt(ss);  // RMS = amplitude / 2
        constexpr double kTwoPi = 6.283185307179586;
        for (int i = 0; i < tones_; ++i) {
            const double phi = -kTwoPi * i * (i + 1) / (2.0 * tones_);  // Schroeder
            const double w = kTwoPi * harmonic_[i] / n;                 // rad per cycle
            c0_[i] = a * weight(i) * std::cos(phi);
            s0_[i] = a * weight(i) * std::sin(phi);
            rc_[i] = std::cos(w);
            rs_[i] = std::sin(w);
            c_[i] = c0_[i];
            s_[i] = s0_[i];
        }
        spec_ = spec;
        n_ = 0;
        total_ = static_cast<std::uint64_t>(spec.period_cycles) * (spec.periods + 2);
        running_ = true;
        return true;
    }

    void stop() noexcept {
        running_ = false;
        last_ = 0.0;
    }

    // Next sample; 0 once finished. The sum of the tones' imaginary parts is a sum of sines.
    double next() noexcept {
        if (!running_) return 0.0;
        if (n_ >= total_) {
            stop();
            return 0.0;
        }
        const std::uint32_t p = spec_.period_cycles;
        const std::uint64_t in_period = n_ % p;
        if (in_period == 0) {  // exact resynchronisation: tones are harmonics of the period
            for (int i = 0; i < tones_; ++i) {
                c_[i] = c0_[i];
                s_[i] = s0_[i];
            }
        }
        double v = 0.0;
        for (int i = 0; i < tones_; ++i) {
            v += s_[i];
            const double c = c_[i] * rc_[i] - s_[i] * rs_[i];
            s_[i] = c_[i] * rs_[i] + s_[i] * rc_[i];
            c_[i] = c;
        }
        // Fade in over the first period, out over the last.
        const std::uint64_t period_index = n_ / p;
        double g = 1.0;
        constexpr double kPi = 3.141592653589793;
        const double x = static_cast<double>(in_period) / p;
        if (period_index == 0) g = 0.5 - 0.5 * std::cos(kPi * x);
        else if (period_index == spec_.periods + 1) g = 0.5 + 0.5 * std::cos(kPi * x);
        ++n_;
        if (n_ >= total_) running_ = false;  // this was the last sample
        last_ = g * v;
        return last_;
    }

    bool running() const noexcept { return running_; }
    int tones() const noexcept { return tones_; }
    std::uint32_t harmonic(int i) const noexcept { return harmonic_[i]; }
    double progress() const noexcept { return total_ ? static_cast<double>(n_) / total_ : 0.0; }
    const ExcitationSpec& spec() const noexcept { return spec_; }
    double last() const noexcept { return last_; }

private:
    ExcitationSpec spec_{};
    bool running_ = false;
    int tones_ = 0;
    std::uint64_t n_ = 0;
    std::uint64_t total_ = 0;
    double last_ = 0.0;
    std::array<std::uint32_t, kMaxTones> harmonic_{};
    std::array<double, kMaxTones> c0_{}, s0_{}, rc_{}, rs_{}, c_{}, s_{};
};

}  // namespace maxmount
