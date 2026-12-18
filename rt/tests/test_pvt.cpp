// SPDX-License-Identifier: GPL-3.0-or-later
// PVT point codec, the lower-envelope clock fit, the streamer and the simulated PVT drive.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "maxmount/canopen/linear_clock.hpp"
#include "maxmount/canopen/pvt.hpp"
#include "maxmount/canopen/pvt_streamer.hpp"
#include "maxmount/sim/sim_pvt.hpp"

using namespace maxmount;
using namespace maxmount::canopen;

namespace {
Frame hex(const char* s) {
    Frame f{};
    for (int i = 0; i < 8; ++i) f[i] = static_cast<std::uint8_t>(std::stoi(std::string(s + 2 * i, 2), nullptr, 16));
    return f;
}
std::uint64_t rng = 88172645463325252ull;
double uniform() {
    rng ^= rng << 13;
    rng ^= rng >> 7;
    rng ^= rng << 17;
    return static_cast<double>(rng >> 11) / 9007199254740992.0;
}
}  // namespace

// ------------------------------------------------------------------------------------ codec

TEST(PvtCodec, DecodesAPointSentToEl) {
    // From the el PVT test of 2026-12-18: 285 counts, 14.27 counts/ms, 20 samples, counter 50.
    const PvtPoint p = decode(hex("1d0144000e001464"));
    EXPECT_EQ(p.pos, 285);
    EXPECT_EQ(p.vel, 0x000E44);
    EXPECT_EQ(p.time, 20);
    EXPECT_EQ(p.counter, 50);
    EXPECT_EQ(encode(p), hex("1d0144000e001464"));
}

TEST(PvtCodec, RoundTripsSignedAndExtremeValues) {
    for (const PvtPoint p : {PvtPoint{-1000, -5000, 511, 127}, PvtPoint{kPvtPosMax, kPvtVelMax, 1, 0},
                             PvtPoint{kPvtPosMin, kPvtVelMin, 256, 64}}) {
        ASSERT_TRUE(representable(p));
        EXPECT_EQ(decode(encode(p)), p);
    }
    EXPECT_FALSE(representable(PvtPoint{kPvtPosMax + 1, 0, 20, 0}));
    EXPECT_FALSE(representable(PvtPoint{0, 0, 0, 0}));
    EXPECT_FALSE(representable(PvtPoint{0, 0, 512, 0}));
    EXPECT_FALSE(representable(PvtPoint{0, 0, 20, 128}));
}

TEST(PvtCodec, VelocityUnitsAndStatusEmergencies) {
    EXPECT_EQ(vel_units(14265.625, 0.001), 3652);  // counts/s -> 1/256 counts per 1 ms sample
    EXPECT_EQ(vel_units(-1e12, 0.001), kPvtVelMin);
    const std::uint8_t low[] = {0x01, 0xFF, 0x01, 0x08, 0x40, 0, 0, 0};  // el: low, counter 8
    EXPECT_EQ(pvt_status_from_emcy(low, 8), 0x4008);
    const std::uint8_t guard[] = {0x30, 0x81, 0x11, 0x04, 0x10, 0, 0, 0};  // life guard error
    EXPECT_FALSE(pvt_status_from_emcy(guard, 8));
    EXPECT_EQ(pvt_command::set_low(3), 0x0380);
}

// ------------------------------------------------------------------------------------ clock

TEST(LinearClock, FitsTheLowerEnvelopeThroughLatency) {
    const nanos h0 = 1'800'000'000'000'000'000;
    const double rate = 20e6 * (1 + 50e-6);  // 20 ms segments on a drive 50 ppm slow
    LinearClock c(150'000);
    c.set_prior(h0 + 3'000'000, 20e6);  // 3 ms off, nominal rate
    for (int k = 0; k < 1000; ++k) {    // 20 s of boundaries, latency 0.15-2 ms
        const double lat = 150'000 + uniform() * 1'850'000;
        c.add(k, h0 + static_cast<nanos>(std::llround(rate * k + lat)));
    }
    EXPECT_TRUE(c.fitted());
    EXPECT_NEAR(c.rate_ns() / rate, 1.0, 2e-6);
    for (const double x : {0.0, 500.0, 999.0, 1005.0}) {  // and 100 ms beyond the data
        EXPECT_NEAR(static_cast<double>(c.at(x) - h0), rate * x, 20'000) << "x " << x;
    }
    EXPECT_LT(c.spread_ns(), 400'000);
    EXPECT_NEAR(c.x_at(c.at(321.0)), 321.0, 1e-6);
}

TEST(LinearClock, KeepsThePriorRateUntilTheSpanIsLong) {
    const nanos h0 = 1'000'000'000;
    const double rate = 20e6 * (1 + 50e-6);
    LinearClock c(150'000, 5'000'000'000);
    c.set_prior(h0, 20e6);
    for (int k = 0; k < 150; ++k) c.add(k, h0 + static_cast<nanos>(std::llround(rate * k + 150'000 + uniform() * 1e6)));
    EXPECT_FALSE(c.fitted());  // 3 s of data
    EXPECT_EQ(c.rate_ns(), 20e6);
    // The offset follows the recent observations: within 50 ppm x 2 s of the truth now.
    EXPECT_NEAR(static_cast<double>(c.at(150) - h0), rate * 150, 120'000);
}

TEST(Unwrap32, ExtendsAcrossTheWrap) {
    Unwrap32 u;
    EXPECT_EQ(u.update(0xFFFFFC18u), 0xFFFFFC18ll);
    EXPECT_EQ(u.update(0x000003E8u), 0x1000003E8ll);
}

// ------------------------------------------------------------------------------------ streamer

TEST(PvtStreamer, PointsFollowTheCommandOnTheSegmentGrid) {
    PvtStreamParams p;
    PvtStreamer st(p);
    EXPECT_EQ(st.segment_ns(), 20'000'000);
    EXPECT_EQ(st.lead_ns(), 90'000'000);
    EXPECT_EQ(st.low_threshold(), 3);
    const nanos t0 = 5'000'000'000;
    const auto cmd = [&](nanos t) {  // 1000 + 3000 counts/s from t0 + 30 ms (a ramp)
        const double s = std::max(0.0, static_cast<double>(t - t0 - 30'000'000) * 1e-9);
        return StreamSample{t, 1000.0 + 3000.0 * s, s > 0 ? 3000.0 : 0.0};
    };
    st.begin(t0, 1000, 5);
    Frame f[16];
    std::vector<PvtPoint> pts;
    nanos now = t0;
    for (; now < t0 + 2'000'000; now += 1'000'000) {
        st.push(cmd(now + st.lead_ns()));
        for (std::size_t k = 0, n = st.poll(f, 16); k < n; ++k) pts.push_back(decode(f[k]));
    }
    ASSERT_TRUE(st.ready_to_start());
    EXPECT_EQ(pts.size(), 4u);  // preloaded: depth points
    st.started(t0);             // the prior: boundary 0 = t0 + start latency
    for (; now < t0 + 1'000'000'000; now += 1'000'000) {
        st.push(cmd(now + st.lead_ns()));
        for (std::size_t k = 0, n = st.poll(f, 16); k < n; ++k) {
            pts.push_back(decode(f[k]));
            // Sent mid-segment: depth points ahead of the boundary after this one.
            const double ahead = static_cast<double>(st.boundary_time(st.points_sent()) - now) / 20e6;
            if (st.points_sent() > 5) EXPECT_NEAR(ahead, 4.5, 0.06);
        }
    }
    ASSERT_GT(pts.size(), 40u);
    std::int64_t abs = 1000;
    for (std::size_t m = 0; m < pts.size(); ++m) {
        EXPECT_EQ(pts[m].counter, (5 + m) & 0x7F);
        EXPECT_EQ(pts[m].time, 20);
        abs += pts[m].pos;
        if (m < 4) continue;  // the preload used the pre-start timeline
        const StreamSample want = cmd(st.boundary_time(static_cast<std::uint32_t>(m + 1)));
        EXPECT_NEAR(static_cast<double>(abs), want.pos, 0.51) << "point " << m;
        EXPECT_NEAR(pts[m].vel, want.vel * 0.001 * 256, 1.0);
    }
    EXPECT_EQ(abs, st.sent_counts());
}

TEST(PvtStreamer, FailsOnIntegrityOverflowOrStarvation) {
    for (const auto [status, why] : {std::pair{pvt_status::kIntegrityError, PvtStreamer::Failure::Integrity},
                                     std::pair{pvt_status::kFull, PvtStreamer::Failure::Overflow},
                                     std::pair{pvt_status::kEmpty, PvtStreamer::Failure::Starved},
                                     std::pair{pvt_status::kQuickStopEmpty, PvtStreamer::Failure::Starved}}) {
        PvtStreamer st;
        st.begin(0, 0, 0);
        st.started(0);
        st.on_status(1'000'000, pvt_status::kLow);
        EXPECT_EQ(st.state(), PvtStreamer::State::Running);
        st.on_status(2'000'000, status);
        EXPECT_EQ(st.state(), PvtStreamer::State::Failed);
        EXPECT_EQ(st.failure(), why);
    }
}

// ------------------------------------------------------------------------------------ sim drive

TEST(SimPvtDrive, IntegrityCounterAsMeasuredOnEl) {
    sim::SimPvtDrive d;
    PvtPoint p{0, 0, 20, 0};
    EXPECT_TRUE(d.receive(encode(p)));  // counter 0 = drive's 0
    EXPECT_EQ(d.status(), 0x0001);
    p.counter = 5;  // drive at 1
    EXPECT_FALSE(d.receive(encode(p)));
    EXPECT_EQ(d.status(), 0x1001);
    EXPECT_EQ(d.pop_event(), 0x1001);
    p.counter = 1;
    EXPECT_TRUE(d.receive(encode(p)));  // the correct one clears the error
    EXPECT_EQ(d.status(), 0x0002);
    d.clear();
    EXPECT_EQ(d.status(), 0x8002);  // a clear keeps the counter
    d.set_counter(0);
    EXPECT_EQ(d.status(), 0x8000);
}

TEST(SimPvtDrive, FullAtCapacityAndAnEmergencyPerRefusedPoint) {
    sim::SimPvtParams prm;
    prm.capacity = 7;
    sim::SimPvtDrive d(prm);
    for (std::uint8_t c = 0; c < 7; ++c) ASSERT_TRUE(d.receive(encode(PvtPoint{0, 0, 20, c})));
    EXPECT_TRUE(d.status() & pvt_status::kFull);
    EXPECT_TRUE(d.pop_event());
    EXPECT_FALSE(d.receive(encode(PvtPoint{0, 0, 20, 7})));
    EXPECT_FALSE(d.receive(encode(PvtPoint{0, 0, 20, 7})));
    EXPECT_TRUE(d.pop_event());
    EXPECT_TRUE(d.pop_event());
    EXPECT_FALSE(d.pop_event());
}

TEST(SimPvtDrive, InterpolatesSegmentsAndQuickStopsWhenEmptiedMoving) {
    sim::SimPvtDrive d;
    d.hold(10'000);
    std::uint8_t c = 0;
    for (int m = 0; m < 3; ++m) ASSERT_TRUE(d.receive(encode(PvtPoint{200, 10 * 256, 20, c++})));  // 10 counts/ms
    d.start();
    for (int i = 0; i < 10; ++i) d.step(0.001);
    while (d.pop_event()) {}
    for (int i = 0; i < 30; ++i) d.step(0.001);  // into the second segment: constant 10 counts/ms
    EXPECT_NEAR(static_cast<double>(d.demand()), 10'000 + 200 + 10 * 19.0, 25.0);
    EXPECT_NEAR(d.demand_velocity(), 10'000.0, 1e-6);
    for (int i = 0; i < 40; ++i) d.step(0.001);  // the buffer runs out with v = 10 counts/ms
    EXPECT_TRUE(d.status() & pvt_status::kQuickStopEmpty);
    bool saw = false;
    while (auto e = d.pop_event()) saw = saw || (*e & pvt_status::kQuickStopEmpty);
    EXPECT_TRUE(saw);
    for (int i = 0; i < 200; ++i) d.step(0.001);
    EXPECT_EQ(d.demand_velocity(), 0.0);
}

TEST(SimPvtDrive, LowFlagRisesAtEveryBoundaryWhenKeptAtDepth) {
    sim::SimPvtDrive d;  // low = 3: depth 4
    std::uint8_t c = 0;
    for (int m = 0; m < 4; ++m) d.receive(encode(PvtPoint{0, 0, 20, c++}));
    d.start();
    int lows = 0;
    for (int ms = 0; ms < 400; ++ms) {
        if (ms % 20 == 10) d.receive(encode(PvtPoint{0, 0, 20, c++}));  // mid-segment
        d.step(0.001);
        while (auto e = d.pop_event()) lows += (*e & pvt_status::kLow) != 0;
    }
    EXPECT_EQ(lows, 20);
    EXPECT_EQ(d.buffered(), 4u);  // the run ends after a mid-segment send, before the boundary
}
