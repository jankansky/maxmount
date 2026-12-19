// SPDX-License-Identifier: GPL-3.0-or-later
// Sun keep-out: the ephemeris against ERFA and the almanac, the alt-az mapping (over the top
// included), and the controller with a simulated bus cutting off trajectories, homing and
// excitation at the zone's edge. Sites are made up.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "maxmount/core/controller.hpp"
#include "maxmount/core/sun.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"

using namespace maxmount;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kDt = 0.001;
constexpr nanos kPeriod = 1'000'000;
constexpr double kCountsPerRad = 1e7;

// ---- Ephemeris ------------------------------------------------------------------------------

struct ErfaCase {
    nanos t;
    double lat, lon;  // deg, made-up sites
    double az, el;    // deg: maxmount_svc.astro.sun_observed (ERFA epv00 + atco13), no refraction
};

// Generated with svc/.venv (pyerfa): astro.sun_observed(t, Site(lat, lon, pressure_hpa=0)).
constexpr ErfaCase kErfa[] = {
    {1774008000LL * kNsPerSec, 40.0, -100.0, 82.3478, -9.0871},   // 2026-03-20 12:00 UTC
    {1782064800LL * kNsPerSec, 40.0, -100.0, 148.7999, 71.2288},  // 2026-06-21 18:00
    {1797660000LL * kNsPerSec, -35.0, 20.0, 99.1933, 29.6279},    // 2026-12-19 06:00
    {1914451200LL * kNsPerSec, 60.0, 150.0, 143.4978, 33.6276},   // 2030-09-01 00:00
    {1705332600LL * kNsPerSec, 0.0, 0.0, 243.2815, 36.6766},      // 2024-01-15 15:30
    {1790154900LL * kNsPerSec, -35.0, 20.0, 31.5822, 50.7461},    // 2026-09-23 09:15
    {1797854400LL * kNsPerSec, 89.0, 0.0, 180.4803, -22.4369},    // 2026-12-21 12:00
};

TEST(SunEphemeris, MatchesErfaWithinAHundredthOfADegree) {
    for (const ErfaCase& c : kErfa) {
        const sun::Horizontal h = sun::sun_azel(c.t, c.lat * kDeg, c.lon * kDeg, false);
        const double sep = sun::separation(sun::enu(h.az, h.el), sun::enu(c.az * kDeg, c.el * kDeg));
        EXPECT_LT(sep, 0.015 * kDeg) << "t " << c.t << ": az " << h.az / kDeg << " el " << h.el / kDeg;
    }
}

TEST(SunEphemeris, DeclinationAtTheSolsticeAndEquinox) {
    // Almanac: June solstice 2026-06-21 08:24 UTC (declination = true obliquity, 23.438 deg);
    // March equinox 2026-03-20 14:46 UTC (declination 0, right ascension 0).
    const sun::Equatorial jun = sun::sun_radec((1782030240LL) * kNsPerSec);
    EXPECT_NEAR(jun.dec / kDeg, 23.438, 0.01);
    EXPECT_NEAR(jun.ra / kDeg, 90.0, 0.02);
    const sun::Equatorial mar = sun::sun_radec((1774017960LL) * kNsPerSec);
    EXPECT_NEAR(mar.dec / kDeg, 0.0, 0.01);
    EXPECT_NEAR(std::remainder(mar.ra, 2 * kPi) / kDeg, 0.0, 0.02);
}

TEST(SunEphemeris, RefractionRaisesTheSunNearTheHorizonOnly) {
    const ErfaCase& c = kErfa[2];  // el 29.6 deg: ERFA with standard air gives 29.6562
    const sun::Horizontal r = sun::sun_azel(c.t, c.lat * kDeg, c.lon * kDeg, true);
    EXPECT_NEAR(r.el / kDeg, 29.6562, 0.01);
    const ErfaCase& below = kErfa[0];  // el -9 deg: no refraction
    const sun::Horizontal b = sun::sun_azel(below.t, below.lat * kDeg, below.lon * kDeg, true);
    EXPECT_NEAR(b.el / kDeg, below.el, 0.015);
}

// ---- Alt-az mapping -------------------------------------------------------------------------

// The sky direction of axis angles as svc kinematics.from_mech has it: past the zenith the
// azimuth flips by 180 deg and the elevation is 180 - E.
sun::Enu sky_of_axes(double a, double e) {
    if (e > kPi / 2) return sun::enu(a + kPi, kPi - e);
    return sun::enu(a, e);
}

TEST(SunMapping, AxesToSkyIncludingOverTheTop) {
    const double cases[][2] = {{10, 30}, {10, 120}, {-170, 150}, {200, 90}, {45, -20}, {270, 179}};
    for (const auto& c : cases) {
        const sun::Enu v = sun::axes_to_enu(c[0] * kDeg, c[1] * kDeg);
        const sun::Enu w = sky_of_axes(c[0] * kDeg, c[1] * kDeg);
        EXPECT_NEAR(sun::separation(v, w), 0.0, 1e-12) << c[0] << " " << c[1];
    }
    // (A 10, E 120) points at az 190, el 60.
    const sun::Horizontal h = sun::to_azel(sun::axes_to_enu(10 * kDeg, 120 * kDeg));
    EXPECT_NEAR(h.az / kDeg, 190.0, 1e-9);
    EXPECT_NEAR(h.el / kDeg, 60.0, 1e-9);
    EXPECT_NEAR(sun::separation(sun::enu(0, 0), sun::enu(kPi / 2, 0)) / kDeg, 90.0, 1e-9);
}

// ---- Controller -----------------------------------------------------------------------------

// 2026-03-20 12:00 UTC at a made-up site (40 N, 100 W): the Sun at az 82.35, el -9.09 deg.
// Below the horizon, but the zone applies all the same, and on the horizon (el axis at 0) it
// spans az 53.6 .. 111.1 deg for a 30 deg radius.
constexpr nanos kT0 = 1774008000LL * kNsPerSec;
constexpr double kLat = 40.0 * kDeg, kLon = -100.0 * kDeg;
constexpr double kRadius = 30.0 * kDeg;

class KeepoutTest : public ::testing::Test {
protected:
    // Axes start at drive position 0, i.e. at their offsets (deg).
    void make(double az0_deg, double el0_deg, bool enabled = true, bool site = true,
              const HomingConfig& az_homing = {}, const sim::SimSensorParams* az_sensors = nullptr) {
        std::vector<AxisConfig> axes(2);
        axes[0].name = "az";
        axes[0].limits = {-270 * kDeg, 270 * kDeg, 30 * kDeg, 20 * kDeg};
        axes[0].offset_rad = az0_deg * kDeg;
        axes[0].homing = az_homing;
        axes[1].name = "el";
        axes[1].limits = {-45 * kDeg, 180 * kDeg, 10 * kDeg, 10 * kDeg};
        axes[1].offset_rad = el0_deg * kDeg;
        for (auto& a : axes) {
            a.counts_per_rad = kCountsPerRad;
            a.vel_units_per_rad_s = kCountsPerRad;
        }
        bus = std::make_unique<sim::SimFieldbus>(2, kDt);
        if (az_sensors) bus->set_sensors(0, *az_sensors);
        bus->start();
        ControllerConfig cc;
        cc.keepout.enabled = enabled;
        cc.keepout.radius = kRadius;
        cc.keepout.az_axis = 0;
        cc.keepout.el_axis = 1;
        cc.keepout.has_site = site;
        cc.keepout.latitude = kLat;
        cc.keepout.longitude = kLon;
        ctl = std::make_unique<Controller>(*bus, axes, cc);
        min_sep = 1e9;
        cut_cycles = 0;
        exciting_cycles = 0;
    }

    // Steps n cycles, tracking the smallest separation of any command from the Sun (computed
    // here, independently of the controller).
    TelemetrySample step(int n) {
        TelemetrySample last{};
        for (int i = 0; i < n; ++i) {
            ctl->cycle(t, kDt);
            t += kPeriod;
            while (auto s = ctl->poll_telemetry()) {
                last = *s;
                const sun::Horizontal h = sun::sun_azel(s->t, kLat, kLon);
                const double sep = sun::separation(sky_of_axes(s->axes[0].cmd_pos, s->axes[1].cmd_pos),
                                                   sun::enu(h.az, h.el));
                min_sep = std::min(min_sep, sep);
                if (s->axes[0].flags & axis_flags::SunKeepout || s->axes[1].flags & axis_flags::SunKeepout) ++cut_cycles;
                if (s->axes[0].flags & axis_flags::Exciting) ++exciting_cycles;
            }
        }
        return last;
    }

    TelemetrySample enable() {
        EXPECT_TRUE(ctl->post({CommandType::Enable, kAllAxes, {}}));
        return step(50);
    }

    // Smooth move of both axes (deg) starting `in_s` from now, over T seconds, then holding.
    void move(double a0, double e0, double a1, double e1, double T, double in_s = 0.2) {
        const nanos start = t + static_cast<nanos>(in_s * 1e9);
        for (double s = 0; s <= T + 2.0 + 1e-9; s += 0.05) {
            const double u = std::min(s, T);
            const double f = 0.5 * (1 - std::cos(kPi * u / T));
            const double fd = s < T ? 0.5 * kPi / T * std::sin(kPi * u / T) : 0.0;
            const nanos tn = start + static_cast<nanos>(std::llround(s * 1e9));
            ASSERT_TRUE(ctl->post({CommandType::PushPoint, 0, {tn, (a0 + (a1 - a0) * f) * kDeg, (a1 - a0) * fd * kDeg}}));
            ASSERT_TRUE(ctl->post({CommandType::PushPoint, 1, {tn, (e0 + (e1 - e0) * f) * kDeg, (e1 - e0) * fd * kDeg}}));
        }
    }

    nanos t = kT0;
    std::unique_ptr<sim::SimFieldbus> bus;
    std::unique_ptr<Controller> ctl;
    double min_sep = 1e9;
    int cut_cycles = 0;
    int exciting_cycles = 0;
};

TEST_F(KeepoutTest, ReportsTheSunAndTheSeparation) {
    make(0, 0);
    const TelemetrySample s = step(5);
    EXPECT_EQ(s.keepout.state, KeepoutState::Active);
    EXPECT_TRUE(s.keepout.has_sun);
    EXPECT_NEAR(s.keepout.sun_az / kDeg, 82.3478, 0.02);
    EXPECT_NEAR(s.keepout.sun_el / kDeg, -9.0871, 0.02);
    EXPECT_NEAR(s.keepout.radius, kRadius, 1e-12);
    EXPECT_NEAR(s.keepout.separation / kDeg, std::acos(std::cos(82.3478 * kDeg) * std::cos(9.0871 * kDeg)) / kDeg, 0.02);
    EXPECT_FALSE(s.keepout.inside);
    EXPECT_EQ(s.keepout.stop, KeepoutStop::None);
}

TEST_F(KeepoutTest, TrajectoryThroughTheSunStopsShortAndLatches) {
    make(0, 0);
    enable();
    move(0, 0, 160, 0, 32.0);  // along the horizon, through az 82 (the Sun 9 deg below)
    TelemetrySample s = step(40000);
    EXPECT_GE(min_sep, kRadius);
    EXPECT_GT(cut_cycles, 0);
    EXPECT_EQ(s.keepout.stop, KeepoutStop::Trajectory);
    EXPECT_GT(s.keepout.stop_t, kT0);
    EXPECT_EQ(s.axes[0].buffered, 0u);  // cut off
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);  // held, not disabled
    EXPECT_EQ(s.axes[0].cmd_vel, 0.0);
    // At rest just outside the edge (az 53.6 on the horizon), not far from it.
    EXPECT_LT(s.axes[0].cmd_pos / kDeg, 53.6);
    EXPECT_GT(s.axes[0].cmd_pos / kDeg, 50.0);
    EXPECT_GE(s.keepout.separation, kRadius);
    EXPECT_LT(s.keepout.separation, kRadius + 3 * kDeg);

    // A new plan into the zone gets no further; one away from it runs.
    const double here = s.axes[0].cmd_pos / kDeg;
    move(here, 0, 120, 0, 10.0);
    s = step(13000);
    EXPECT_GE(min_sep, kRadius);
    EXPECT_NEAR(s.axes[0].cmd_pos / kDeg, here, 0.5);
    move(s.axes[0].cmd_pos / kDeg, 0, 0, 0, 10.0);
    s = step(13000);
    EXPECT_NEAR(s.axes[0].cmd_pos, 0.0, 1e-9);

    // The latched reason stays until FaultReset.
    EXPECT_EQ(s.keepout.stop, KeepoutStop::Trajectory);
    ASSERT_TRUE(ctl->post({CommandType::FaultReset, kAllAxes, {}}));
    s = step(2);
    EXPECT_EQ(s.keepout.stop, KeepoutStop::None);
}

TEST_F(KeepoutTest, NoCommandEntersTheZoneFromAnyDirectionOrSpeed) {
    // Slews at up to the axis limits (az 30 deg/s, 20 deg/s^2) aimed at, across and past the
    // Sun (az 82, el -9 on the horizon's other side of the el axis' range).
    const double moves[][5] = {
        {0, 0, 160, 0, 6.0},     {0, 0, 160, 0, 60.0},    {0, 40, 160, -40, 10.0}, {160, -40, 0, 30, 8.0},
        {82, 60, 82, -40, 12.0}, {40, -30, 120, 10, 5.0}, {0, 15, 160, 15, 7.0},   {150, -20, 20, 5, 9.0},
    };
    for (const auto& m : moves) {
        t = kT0;
        make(m[0], m[1]);
        enable();
        move(m[0], m[1], m[2], m[3], m[4]);
        const TelemetrySample s = step(static_cast<int>((m[4] + 4.0) / kDt));
        EXPECT_GE(min_sep, kRadius) << m[0] << "," << m[1] << " -> " << m[2] << "," << m[3];
        EXPECT_GT(cut_cycles, 0) << m[0] << "," << m[1] << " -> " << m[2] << "," << m[3];
        EXPECT_EQ(s.axes[0].cmd_vel, 0.0);
        EXPECT_EQ(s.axes[1].cmd_vel, 0.0);
        // Stopped near the edge: within the stopping distance plus the margin.
        EXPECT_LT(s.keepout.separation, kRadius + 25 * kDeg);
    }
}

TEST_F(KeepoutTest, ASlewPassingJustOutsideTheZoneRuns) {
    // At el 22 the closest approach (az 82) is 31.1 deg from the Sun; a 6 deg/s slew passes.
    make(0, 22);
    enable();
    move(0, 22, 160, 22, 40.0);
    const TelemetrySample s = step(43000);
    EXPECT_EQ(cut_cycles, 0);
    EXPECT_EQ(s.keepout.stop, KeepoutStop::None);
    EXPECT_GT(min_sep, kRadius + 1.0 * kDeg);
    EXPECT_NEAR(s.axes[0].cmd_pos / kDeg, 160.0, 1e-6);
}

TEST_F(KeepoutTest, OverTheTopIsMappedToTheFlippedSky) {
    // Az axis at 82.35 - 180: el through the zenith comes down on the Sun's side. The flipped
    // pose E points at sky el 180 - E, az 82.35: the zone starts at sky el 30 - 9.09 = 20.9,
    // i.e. E = 159.1.
    make(82.3478 - 180.0, 60);
    enable();
    move(82.3478 - 180.0, 60, 82.3478 - 180.0, 178, 30.0);
    const TelemetrySample s = step(35000);
    EXPECT_GE(min_sep, kRadius);
    EXPECT_EQ(s.keepout.stop, KeepoutStop::Trajectory);
    EXPECT_LT(s.axes[1].cmd_pos / kDeg, 159.1);
    EXPECT_GT(s.axes[1].cmd_pos / kDeg, 150.0);
}

TEST_F(KeepoutTest, TrackingAwayFromTheSunIsUnaffected) {
    // The same moves with the keep-out on and off give identical commands.
    std::vector<double> on, off;
    for (bool enabled : {true, false}) {
        t = kT0;
        make(0, 20, enabled);
        enable();
        move(0, 20, -90, 60, 20.0);
        auto& out = enabled ? on : off;
        for (int i = 0; i < 2300; ++i) {
            const TelemetrySample s = step(10);
            out.push_back(s.axes[0].cmd_pos);
            out.push_back(s.axes[1].cmd_pos);
        }
        EXPECT_EQ(cut_cycles, 0);
        EXPECT_EQ(step(1).keepout.stop, KeepoutStop::None);
    }
    ASSERT_EQ(on.size(), off.size());
    for (std::size_t i = 0; i < on.size(); ++i) ASSERT_EQ(on[i], off[i]) << i;
    EXPECT_NEAR(on[on.size() - 2] / kDeg, -90.0, 1e-6);
}

TEST_F(KeepoutTest, HomingTowardTheSunIsAborted) {
    HomingConfig h;
    h.configured = true;
    h.input_bit = 2;
    h.active_high = true;
    h.active_side = 1;
    h.capture = HomingConfig::Capture::Poll;
    h.fast_vel = 5 * kDeg;
    h.slow_vel = 0.5 * kDeg;
    h.backoff = 2 * kDeg;
    h.max_travel = 300 * kDeg;
    sim::SimSensorParams sp;
    sp.flag = true;
    sp.flag_edge = 150 * kDeg * kCountsPerRad;  // beyond the Sun
    sp.active_side = 1;
    sp.input_bit = 2;
    make(0, 0, true, true, h, &sp);
    ASSERT_TRUE(ctl->post({CommandType::Home, 0, {}}));
    TelemetrySample s = step(20);
    for (int i = 0; i < 600 && s.axes[0].homing != HomingState::Idle; ++i) s = step(100);
    EXPECT_EQ(s.axes[0].homing_result, HomingResult::SunKeepout);
    EXPECT_EQ(s.keepout.stop, KeepoutStop::Homing);
    EXPECT_GE(min_sep, kRadius);
    EXPECT_LT(s.axes[0].cmd_pos / kDeg, 53.6);
    EXPECT_GT(s.axes[0].cmd_pos / kDeg, 50.0);
    EXPECT_FALSE(s.axes[0].flags & axis_flags::Homed);
}

ExcitationSpec excitation() {
    ExcitationSpec e;
    e.amplitude = 1.0 * kDeg;
    e.f_lo_hz = 1;
    e.f_hi_hz = 20;
    e.period_cycles = 1000;
    e.periods = 1;
    return e;
}

TEST_F(KeepoutTest, ExcitationNearTheZoneIsRefused) {
    make(52, 0);  // 31.6 deg from the Sun: closer than radius + twice the amplitude
    enable();
    Command c{CommandType::Excite, 0, {}};
    c.excitation = excitation();
    ASSERT_TRUE(ctl->post(c));
    const TelemetrySample s = step(3000);
    EXPECT_EQ(exciting_cycles, 0);
    EXPECT_EQ(s.keepout.stop, KeepoutStop::Excitation);
    EXPECT_GE(min_sep, kRadius);
}

TEST_F(KeepoutTest, ExcitationAwayFromTheZoneRuns) {
    make(-60, 0);
    enable();
    Command c{CommandType::Excite, 0, {}};
    c.excitation = excitation();
    ASSERT_TRUE(ctl->post(c));
    const TelemetrySample s = step(3000);
    EXPECT_GT(exciting_cycles, 2000);
    EXPECT_EQ(s.keepout.stop, KeepoutStop::None);
}

TEST_F(KeepoutTest, WithoutASiteAzAndElStayOff) {
    make(0, 0, true, false);
    TelemetrySample s = enable();
    EXPECT_EQ(s.keepout.state, KeepoutState::NoSite);
    EXPECT_FALSE(s.keepout.has_sun);
    EXPECT_TRUE(std::isnan(s.keepout.separation));
    s = step(500);
    EXPECT_NE(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_NE(s.axes[1].state, cia402::State::OperationEnabled);
    EXPECT_FALSE(s.enabled);

    Command site{CommandType::SetSite, 0, {}};
    site.site_lat = kLat;
    site.site_lon = kLon;
    ASSERT_TRUE(ctl->post(site));
    s = step(2);
    EXPECT_EQ(s.keepout.state, KeepoutState::Active);
    EXPECT_NEAR(s.keepout.sun_az / kDeg, 82.3478, 0.02);
    enable();
    s = step(500);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_EQ(s.axes[1].state, cia402::State::OperationEnabled);
}

TEST_F(KeepoutTest, DisabledKeepoutNeedsNoSite) {
    make(70, 0, false, false);  // inside the zone, but the keep-out is off
    enable();
    move(70, 0, 90, 0, 5.0);
    const TelemetrySample s = step(8000);
    EXPECT_EQ(s.keepout.state, KeepoutState::Off);
    EXPECT_NEAR(s.axes[0].cmd_pos / kDeg, 90.0, 1e-6);
    EXPECT_EQ(cut_cycles, 0);
}

TEST_F(KeepoutTest, InsideTheZoneOnlyMovesAwayAreAllowed) {
    // Enabled pointing 9 deg from the Sun (as if it had drifted there while the mount held).
    make(82.3478, 0);
    TelemetrySample s = enable();
    EXPECT_TRUE(s.keepout.inside);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);  // holding there is allowed
    // Deeper (down toward the Sun at el -9): refused at once.
    move(82.3478, 0, 82.3478, -5, 5.0);
    s = step(8000);
    EXPECT_EQ(s.keepout.stop, KeepoutStop::Trajectory);
    EXPECT_NEAR(s.axes[1].cmd_pos, 0.0, 1e-3 * kDeg);
    // Away: runs to the end.
    move(82.3478, 0, 20, 10, 10.0);
    s = step(13000);
    EXPECT_NEAR(s.axes[0].cmd_pos / kDeg, 20.0, 1e-6);
    EXPECT_NEAR(s.axes[1].cmd_pos / kDeg, 10.0, 1e-6);
    EXPECT_FALSE(s.keepout.inside);
}

TEST(KeepoutAxes, WithoutAnAzAxisElStaysOff) {
    AxisConfig el;
    el.name = "el";
    el.counts_per_rad = kCountsPerRad;
    el.limits = {-1.0, 3.0, 0.2, 0.2};
    sim::SimFieldbus bus(1, kDt);
    bus.start();
    ControllerConfig cc;
    cc.keepout.enabled = true;
    cc.keepout.el_axis = 0;
    cc.keepout.has_site = true;
    Controller ctl(bus, {el}, cc);
    ASSERT_TRUE(ctl.post({CommandType::Enable, kAllAxes, {}}));
    TelemetrySample last{};
    nanos t = kT0;
    for (int i = 0; i < 500; ++i, t += kPeriod) {
        ctl.cycle(t, kDt);
        while (auto s = ctl.poll_telemetry()) last = *s;
    }
    EXPECT_EQ(last.keepout.state, KeepoutState::NoAxes);
    EXPECT_NE(last.axes[0].state, cia402::State::OperationEnabled);
}

}  // namespace
