// SPDX-License-Identifier: GPL-3.0-or-later
// The Sun's position for the keep-out zone in mount-rt, computed on the Pi from the site and
// UTC alone (no mount-svc, no network).
//
// Ephemeris: the Astronomical Almanac's low-precision formulae (mean longitude, mean anomaly,
// two-term equation of centre; ecliptic longitude includes aberration), good to about 0.01 deg
// from 1950 to 2050. Time: UTC is used for UT1 (|UT1 - UTC| < 0.9 s, 0.004 deg) and for TT
// (69 s, 0.0008 deg of solar motion). The diurnal parallax (9") is ignored. Refraction: an
// optional standard-atmosphere term (Saemundsson), applied above el -1 deg. Against a keep-out
// radius of tens of degrees all of this is far below what matters; tests compare it with ERFA.
//
// Angles in radians. Azimuth from north through east, as everywhere in maxmount.
// RT-safe: no allocation, ~20 trig calls.
#pragma once

#include <cmath>

#include "maxmount/common/time.hpp"

namespace maxmount::sun {

struct Equatorial {
    double ra = 0.0;   // true equator and equinox of date
    double dec = 0.0;
};

struct Horizontal {
    double az = 0.0;   // [0, 2 pi), north through east
    double el = 0.0;
};

// East, north, up unit vector.
struct Enu {
    double e = 0.0, n = 0.0, u = 0.0;
};

Equatorial sun_radec(nanos utc) noexcept;
double gmst(nanos utc) noexcept;  // Greenwich mean sidereal time, rad in [0, 2 pi)

// Observed (topocentric direction, geodetic vertical) az/el; lon east positive.
Horizontal sun_azel(nanos utc, double lat, double lon, bool refraction = true) noexcept;

inline Enu enu(double az, double el) noexcept {
    const double ce = std::cos(el);
    return {ce * std::sin(az), ce * std::cos(az), std::sin(el)};
}

// Where an alt-az mount with these axis angles points: A is the azimuth axis, E the elevation
// axis, which may travel past the zenith (over the top, E > 90 deg: the sky azimuth is A + 180
// and the sky elevation 180 - E). The same formula covers both branches, because cos E changes
// sign past the zenith. The pointing model (a few arcmin) is not applied.
inline Enu axes_to_enu(double a, double e) noexcept { return enu(a, e); }

Horizontal to_azel(const Enu& v) noexcept;

// Angle between two unit vectors (well conditioned at every angle).
double separation(const Enu& a, const Enu& b) noexcept;

}  // namespace maxmount::sun
