// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/core/sun_keepout.hpp"

#include <algorithm>
#include <cmath>

namespace maxmount {

namespace {

// Position of an axis t seconds into a stop: one cycle at its speed (a discrete stop lags the
// continuous one by up to a cycle), then decelerating at acc; within its soft limits, which
// the limiter never crosses.
double stop_pos(const KeepoutAxis& m, double t, double dt) noexcept {
    double s = 0.0;
    if (t <= dt) {
        s = m.vel * t;
    } else {
        const double tb = std::min(t - dt, std::abs(m.vel) / m.acc);
        s = m.vel * dt + m.vel * tb - 0.5 * std::copysign(m.acc, m.vel) * tb * tb;
    }
    return std::clamp(m.pos + s, m.min_pos, m.max_pos);
}

constexpr double kSegment = 0.5 * 3.14159265358979323846 / 180.0;

double stop_time(const KeepoutAxis& m, double dt) noexcept {
    return m.vel == 0.0 ? 0.0 : dt + std::abs(m.vel) / m.acc;
}

}  // namespace

void SunKeepout::configure(const SunKeepoutConfig& c) noexcept {
    cfg_ = c;
    have_sun_ = false;
    next_update_ = 0;
}

void SunKeepout::set_site(double latitude, double longitude) noexcept {
    cfg_.has_site = true;
    cfg_.latitude = latitude;
    cfg_.longitude = longitude;
    have_sun_ = false;  // recomputed at the next update()
}

void SunKeepout::update(nanos t, bool force) noexcept {
    if (!cfg_.has_site) return;
    if (!force && have_sun_ && t < next_update_) return;
    sun_ = sun::sun_azel(t, cfg_.latitude, cfg_.longitude);
    sun_enu_ = sun::enu(sun_.az, sun_.el);
    have_sun_ = true;
    next_update_ = t + kSunUpdate;
}

KeepoutState SunKeepout::state() const noexcept {
    if (!cfg_.enabled) return KeepoutState::Off;
    if (cfg_.az_axis < 0 || cfg_.el_axis < 0) return KeepoutState::NoAxes;
    if (!cfg_.has_site) return KeepoutState::NoSite;  // with a site, cycle() has the Sun before the guard
    return KeepoutState::Active;
}

double SunKeepout::separation(double a, double e) const noexcept {
    return sun::separation(sun::axes_to_enu(a, e), sun_enu_);
}

SunKeepout::StopPath SunKeepout::stop_path(const KeepoutAxis& az, const KeepoutAxis& el, double dt,
                                           double need) const noexcept {
    const double s0 = separation(az.pos, el.pos);
    const double t_end = std::max(stop_time(az, dt), stop_time(el, dt));
    if (t_end == 0.0) return {s0, s0, true};
    // Fast path (almost every cycle): the direction moves by at most |d az| + |d el| (an
    // azimuth turn moves it by |d az| cos el), so a path shorter than the clearance is safe.
    const double reach = std::abs(stop_pos(az, t_end, dt) - az.pos) + std::abs(stop_pos(el, t_end, dt) - el.pos);
    if (s0 - reach >= need) return {s0 - reach, s0 - reach, false};
    // Sampled. Within a segment both axes move monotonically, so a point of it is no farther
    // from the two ends together than the segment's |d az| + |d el| = L: its separation is at
    // least (s_start + s_end - L) / 2. Segments of at most ~0.5 deg (up to 32 of them, for a
    // stop from full speed) keep that bound close to the truth.
    const int n = std::clamp(static_cast<int>(std::ceil(reach / kSegment)), 4, 32);
    StopPath p{s0, s0, true};
    double pa = az.pos, pe = el.pos, ps = s0;
    for (int k = 1; k <= n; ++k) {
        const double t = t_end * k / n;
        const double a = stop_pos(az, t, dt), e = stop_pos(el, t, dt);
        const double s = separation(a, e);
        const double len = std::abs(a - pa) + std::abs(e - pe);
        p.bound = std::min(p.bound, std::min(std::min(s, ps), 0.5 * (s + ps - len)));
        p.nearest = std::min(p.nearest, s);
        pa = a;
        pe = e;
        ps = s;
    }
    return p;
}

}  // namespace maxmount
