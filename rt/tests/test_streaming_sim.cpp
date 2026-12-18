// SPDX-License-Identifier: GPL-3.0-or-later
// End to end on the Mac: Controller -> PvtStreamer -> (random latency) -> simulated PVT drive
// with its own clock -> simulated servo, beside a cyclic axis.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "maxmount/core/controller.hpp"
#include "maxmount/sim/sim_pvt.hpp"

using namespace maxmount;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.001;
constexpr nanos kPeriod = 1'000'000;
constexpr nanos kT0 = 1'800'000'000'000'000'000;
constexpr double kCountsPerRad = 1e7;

struct Profile {
    double A, w;
    double pos(double t) const { return t <= 0 ? 0.0 : A * (1 - std::cos(w * t)); }
    double vel(double t) const { return t <= 0 ? 0.0 : A * w * std::sin(w * t); }
};

class StreamingSimTest : public ::testing::Test {
protected:
    void make(double ppm) {
        std::vector<AxisConfig> axes(2);
        for (auto& a : axes) {
            a.counts_per_rad = kCountsPerRad;
            a.vel_units_per_rad_s = kCountsPerRad;
            a.limits = {-3.0, 3.0, 1.0, 1.0, 0.01};
        }
        axes[0].name = "az";
        axes[1].name = "el";
        sim::SimStreamingParams p;
        p.drive.ppm = ppm;
        bus = std::make_unique<sim::SimStreamingFieldbus>(std::vector<bool>{false, true}, kDt, p);
        bus->start();
        ctl = std::make_unique<Controller>(*bus, axes);
    }
    TelemetrySample step(int n) {
        TelemetrySample last{};
        for (int i = 0; i < n; ++i) {
            ctl->cycle(t, kDt);
            t += kPeriod;
            while (auto s = ctl->poll_telemetry()) last = *s;
        }
        return last;
    }
    void push_profile(const Profile& p, double from_s, double to_s) {
        for (double ts = from_s; ts <= to_s + 1e-9; ts += 0.05) {
            const nanos tn = kT0 + static_cast<nanos>(std::llround(ts * 1e9));
            for (std::uint8_t ax = 0; ax < 2; ++ax) ASSERT_TRUE(ctl->post({CommandType::PushPoint, ax, {tn, p.pos(ts), p.vel(ts)}}));
        }
    }
    std::unique_ptr<sim::SimStreamingFieldbus> bus;
    std::unique_ptr<Controller> ctl;
    nanos t = kT0 - 500 * kPeriod;
};

}  // namespace

// The drive's clock runs 50 ppm fast; the timeline from its boundary emergencies keeps el on
// time: its timing error against the profile stays within 0.1 ms of the cyclic az's.
TEST_F(StreamingSimTest, TracksOnTimeDespiteDriveClockAndLatency) {
    make(50.0);
    const Profile p{0.3, 2 * kPi / 6.0};  // up to 0.31 rad/s
    push_profile(p, 0.0, 12.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(500);
    double sev[2] = {0, 0}, svv[2] = {0, 0}, max_err[2] = {0, 0};
    for (int k = 0; k < 12000; ++k) {
        const double ts = static_cast<double>(t - kT0) * 1e-9;
        const TelemetrySample s = step(1);
        ASSERT_FALSE(s.tripped) << "at " << ts;
        ASSERT_EQ(s.axes[1].state, cia402::State::OperationEnabled) << "at " << ts;
        if (ts < 1.0) continue;
        for (int i = 0; i < 2; ++i) {
            const double e = s.axes[i].act_pos - p.pos(ts), v = p.vel(ts);
            sev[i] += e * v;
            svv[i] += v * v;
            max_err[i] = std::max(max_err[i], std::abs(e));
        }
    }
    const double lag_az = -sev[0] / svv[0], lag_el = -sev[1] / svv[1];  // s: act(t) = pos(t - lag)
    EXPECT_NEAR(lag_el, lag_az, 0.1e-3) << "az lag " << lag_az * 1e3 << " ms, el lag " << lag_el * 1e3 << " ms";
    EXPECT_LT(max_err[1], 1.5e-4);
    const auto& st = bus->streamer(1);
    EXPECT_EQ(st.state(), canopen::PvtStreamer::State::Running);
    EXPECT_GT(st.boundary_events(), 550u);  // one per 20 ms segment
    EXPECT_TRUE(st.timeline().fitted());
    EXPECT_NEAR(st.timeline().rate_ns() / 20e6, 1.0 / (1.0 + 50e-6), 10e-6);  // the timing above is what matters
    EXPECT_EQ(st.late_points(), 0u);
    EXPECT_EQ(bus->quick_stops(1), 0u);
}

TEST_F(StreamingSimTest, DisableDrainsWithoutStarving) {
    make(0.0);
    push_profile(Profile{0.3, 2 * kPi / 6.0}, 0.0, 6.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(500 + 1500);
    ctl->post({CommandType::Disable, kAllAxes, {}});
    TelemetrySample s = step(1500);
    EXPECT_FALSE(s.tripped);
    EXPECT_EQ(s.axes[1].state, cia402::State::SwitchOnDisabled);
    EXPECT_EQ(bus->quick_stops(1), 0u);
    EXPECT_FALSE(bus->pvt(1).status() & canopen::pvt_status::kQuickStopEmpty);
}

// A host that stops sending (a stalled process, a USB hiccup) longer than the buffer lasts:
// the drive empties with a moving last point and quick-stops; the axis then reports a fault,
// latched until a fault reset, after which it can be enabled and streams again.
TEST_F(StreamingSimTest, AStalledHostEndsInALatchedFault) {
    make(0.0);
    push_profile(Profile{0.3, 2 * kPi / 6.0}, 0.0, 9.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(500 + 1000);  // moving
    bus->stall_host(1, 300'000'000);
    TelemetrySample s = step(1000);
    EXPECT_EQ(bus->streamer(1).state(), canopen::PvtStreamer::State::Failed);
    EXPECT_EQ(bus->streamer(1).failure(), canopen::PvtStreamer::Failure::Starved);
    EXPECT_EQ(bus->quick_stops(1), 1u);
    EXPECT_EQ(s.axes[1].state, cia402::State::Fault);
    EXPECT_EQ(s.axes[1].error_code, sim::SimStreamingFieldbus::kStreamFault);
    EXPECT_EQ(bus->inner().drive(1).state(), cia402::State::SwitchOnDisabled);  // power stage off
    s = step(500);
    EXPECT_EQ(s.axes[1].state, cia402::State::Fault);  // stays latched

    ctl->post({CommandType::FaultReset, 0, {}});
    step(50);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    s = step(500);
    EXPECT_EQ(s.axes[1].state, cia402::State::OperationEnabled);
    EXPECT_EQ(bus->streamer(1).state(), canopen::PvtStreamer::State::Running);
}
