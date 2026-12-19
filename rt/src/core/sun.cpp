// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/core/sun.hpp"

#include <cmath>

namespace maxmount::sun {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kDeg = kPi / 180.0;
constexpr double kJ2000Unix = 946'728'000.0;  // 2000-01-01 12:00 UTC (JD 2451545.0), Unix seconds

double wrap(double a) noexcept {
    a = std::fmod(a, kTwoPi);
    return a < 0 ? a + kTwoPi : a;
}

// Days since J2000.0 (JD 2451545.0), from UTC. Integer and fractional seconds separately, so
// the double keeps full precision.
double days_j2000(nanos utc) noexcept {
    const nanos s = utc / kNsPerSec;
    const nanos ns = utc - s * kNsPerSec;
    return (static_cast<double>(s) - kJ2000Unix + static_cast<double>(ns) * 1e-9) / 86400.0;
}

}  // namespace

Equatorial sun_radec(nanos utc) noexcept {
    const double n = days_j2000(utc);
    const double L = (280.460 + 0.9856474 * n) * kDeg;  // mean longitude, aberration included
    const double g = (357.528 + 0.9856003 * n) * kDeg;  // mean anomaly
    const double lambda = L + (1.915 * std::sin(g) + 0.020 * std::sin(2.0 * g)) * kDeg;
    const double eps = (23.439 - 0.0000004 * n) * kDeg;
    const double sl = std::sin(lambda);
    Equatorial q;
    q.ra = wrap(std::atan2(std::cos(eps) * sl, std::cos(lambda)));
    q.dec = std::asin(std::sin(eps) * sl);
    return q;
}

double gmst(nanos utc) noexcept {
    const double d = days_j2000(utc);
    return wrap((280.46061837 + 360.98564736629 * d) * kDeg);
}

Horizontal to_azel(const Enu& v) noexcept {
    return {wrap(std::atan2(v.e, v.n)), std::atan2(v.u, std::hypot(v.e, v.n))};
}

Horizontal sun_azel(nanos utc, double lat, double lon, bool refraction) noexcept {
    const Equatorial q = sun_radec(utc);
    const double h = gmst(utc) + lon - q.ra;  // local hour angle
    const double sd = std::sin(q.dec), cd = std::cos(q.dec);
    const double sp = std::sin(lat), cp = std::cos(lat);
    const double ch = std::cos(h);
    const Enu v{-cd * std::sin(h), cp * sd - sp * cd * ch, sp * sd + cp * cd * ch};
    Horizontal out = to_azel(v);
    if (refraction && out.el > -1.0 * kDeg) {
        // Saemundsson (1986), 1010 hPa and 10 C: arcmin = 1.02 / tan(h + 10.3 / (h + 5.11)).
        const double hd = out.el / kDeg;
        out.el += 1.02 / std::tan((hd + 10.3 / (hd + 5.11)) * kDeg) / 60.0 * kDeg;
    }
    return out;
}

double separation(const Enu& a, const Enu& b) noexcept {
    const double cx = a.n * b.u - a.u * b.n;
    const double cy = a.u * b.e - a.e * b.u;
    const double cz = a.e * b.n - a.n * b.e;
    return std::atan2(std::sqrt(cx * cx + cy * cy + cz * cz), a.e * b.e + a.n * b.n + a.u * b.u);
}

}  // namespace maxmount::sun
