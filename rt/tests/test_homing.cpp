// SPDX-License-Identifier: GPL-3.0-or-later
// Homing to a flag (and the reference mark after it) on the simulated drive, whose touch
// probes latch exact positions.
#include <gtest/gtest.h>

#include <memory>

#include "maxmount/core/controller.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"

using namespace maxmount;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kDt = 0.001;
constexpr nanos kPeriod = 1'000'000;
constexpr double kCountsPerRad = 1e7;

HomingConfig homing(bool touch_probe, bool index) {
    HomingConfig h;
    h.configured = true;
    h.input_bit = 2;
    h.active_high = true;
    h.active_side = 1;  // the flag is active above its edge
    h.capture = touch_probe ? HomingConfig::Capture::TouchProbe : HomingConfig::Capture::Poll;
    h.limit_switches_off = touch_probe;
    h.use_index = index;
    h.fast_vel = 5 * kDeg;
    h.slow_vel = 0.5 * kDeg;
    h.backoff = 2 * kDeg;
    h.max_travel = 400 * kDeg;
    h.index_max_travel = 370 * kDeg;
    h.home_pos = 0.0;
    return h;
}

class HomingTest : public ::testing::Test {
protected:
    void make(const HomingConfig& h, double flag_deg, bool flag, double index_phase_deg, bool index) {
        AxisConfig a;
        a.name = "az";
        a.counts_per_rad = kCountsPerRad;
        a.limits = {-3.0, 3.0, 10 * kDeg, 20 * kDeg};
        a.homing = h;
        bus = std::make_unique<sim::SimFieldbus>(1, kDt);
        sim::SimSensorParams s;
        s.flag = flag;
        s.flag_edge = flag_deg * kDeg * kCountsPerRad;
        s.active_side = 1;
        s.input_bit = 2;
        s.flag_on_lsp = h.capture == HomingConfig::Capture::TouchProbe;
        s.index_period = index ? 360 * kDeg * kCountsPerRad : 0.0;
        s.index_phase = index_phase_deg * kDeg * kCountsPerRad;
        bus->set_sensors(0, s);
        bus->start();
        ctl = std::make_unique<Controller>(*bus, std::vector<AxisConfig>{a});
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

    // Runs until homing ends (or max_s); returns the last sample.
    TelemetrySample home(double max_s = 120) {
        EXPECT_TRUE(ctl->post({CommandType::Home, 0, {}}));
        TelemetrySample s = step(20);
        for (int i = 0; i < static_cast<int>(max_s / kDt) && s.axes[0].homing != HomingState::Idle; i += 100) {
            s = step(100);
        }
        return s;
    }

    nanos t = 1'800'000'000'000'000'000;
    std::unique_ptr<sim::SimFieldbus> bus;
    std::unique_ptr<Controller> ctl;
};

TEST_F(HomingTest, FindsTheReferenceMarkAfterTheFlagFromBelow) {
    make(homing(true, true), 30.0, true, 35.0, true);
    const TelemetrySample s = home();
    const AxisTelemetry& a = s.axes[0];
    ASSERT_EQ(a.homing_result, HomingResult::Homed);
    EXPECT_TRUE(a.flags & axis_flags::Homed);
    EXPECT_FALSE(a.flags & axis_flags::Homing);
    // The mark at 35 deg is now 0: the touch probe latched it exactly (to a count).
    EXPECT_NEAR(a.home_offset, -35 * kDeg, 2.0 / kCountsPerRad);
    EXPECT_NEAR(a.act_pos, bus->drive(0).position() / kCountsPerRad - 35 * kDeg, 1e-6);
    EXPECT_EQ(a.state, cia402::State::OperationEnabled);  // still enabled, at rest
    EXPECT_NEAR(a.cmd_pos, a.act_pos, 1e-5);
    // The axis then holds without a jump.
    const TelemetrySample later = step(500);
    EXPECT_NEAR(later.axes[0].cmd_pos, a.cmd_pos, 1e-9);
}

TEST_F(HomingTest, StartingInsideTheFlagLeavesItFirst) {
    // The flag is active above -30 deg, so the axis starts inside it.
    make(homing(true, true), -30.0, true, 5.0, true);
    ASSERT_TRUE(ctl->post({CommandType::Home, 0, {}}));
    bool went_below = false;
    TelemetrySample s = step(20);
    for (int i = 0; i < 120000 && s.axes[0].homing != HomingState::Idle; i += 10) {
        s = step(10);
        went_below = went_below || bus->drive(0).position() < -30 * kDeg * kCountsPerRad;
    }
    EXPECT_TRUE(went_below);
    ASSERT_EQ(s.axes[0].homing_result, HomingResult::Homed);
    EXPECT_NEAR(s.axes[0].home_offset, -5 * kDeg, 2.0 / kCountsPerRad);  // first mark above the edge
}

TEST_F(HomingTest, FlagEdgeAloneByTouchProbe) {
    HomingConfig h = homing(true, false);
    h.home_pos = 90 * kDeg;
    make(h, 30.0, true, 0.0, false);
    const TelemetrySample s = home();
    ASSERT_EQ(s.axes[0].homing_result, HomingResult::Homed);
    EXPECT_NEAR(s.axes[0].home_offset, 60 * kDeg, 2.0 / kCountsPerRad);  // edge 30 deg -> 90 deg
}

TEST_F(HomingTest, FlagEdgeByPollingIsWithinACycleOfTravel) {
    make(homing(false, false), 30.0, true, 0.0, false);
    const TelemetrySample s = home();
    ASSERT_EQ(s.axes[0].homing_result, HomingResult::Homed);
    // The edge as seen in 0x60FD a cycle or two late, at 0.5 deg/s, plus the servo lag.
    EXPECT_NEAR(s.axes[0].home_offset, -30 * kDeg, 0.01 * kDeg);
}

TEST_F(HomingTest, NoFlagFailsWithinMaxTravelAndKeepsTheFrame) {
    HomingConfig h = homing(true, true);
    h.max_travel = 20 * kDeg;
    make(h, 30.0, false, 35.0, true);
    const TelemetrySample s = home();
    EXPECT_EQ(s.axes[0].homing_result, HomingResult::FlagNotFound);
    EXPECT_FALSE(s.axes[0].flags & axis_flags::Homed);
    EXPECT_EQ(s.axes[0].home_offset, 0.0);
    EXPECT_LE(bus->drive(0).position(), 20.001 * kDeg * kCountsPerRad);
}

TEST_F(HomingTest, NoReferenceMarkFails) {
    HomingConfig h = homing(true, true);
    h.index_max_travel = 10 * kDeg;
    make(h, 30.0, true, 0.0, false);
    const TelemetrySample s = home();
    EXPECT_EQ(s.axes[0].homing_result, HomingResult::IndexNotFound);
    EXPECT_FALSE(s.axes[0].flags & axis_flags::Homed);
}

TEST_F(HomingTest, DisableAbortsAndDisables) {
    make(homing(true, true), 30.0, true, 35.0, true);
    ASSERT_TRUE(ctl->post({CommandType::Home, 0, {}}));
    TelemetrySample s = step(2000);
    ASSERT_EQ(s.axes[0].homing, HomingState::Seek);
    ASSERT_TRUE(ctl->post({CommandType::Disable, 0, {}}));
    s = step(3000);
    EXPECT_EQ(s.axes[0].homing, HomingState::Idle);
    EXPECT_EQ(s.axes[0].homing_result, HomingResult::Aborted);
    EXPECT_NE(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_FALSE(s.enabled);
}

TEST_F(HomingTest, QuickStopAborts) {
    make(homing(true, true), 30.0, true, 35.0, true);
    ASSERT_TRUE(ctl->post({CommandType::Home, 0, {}}));
    step(2000);
    ASSERT_TRUE(ctl->post({CommandType::QuickStop, kAllAxes, {}}));
    const TelemetrySample s = step(100);
    EXPECT_EQ(s.axes[0].homing_result, HomingResult::Aborted);
    EXPECT_EQ(s.axes[0].homing, HomingState::Idle);
}

TEST_F(HomingTest, WithoutAHomingSectionNothingMoves) {
    HomingConfig h;  // not configured
    make(h, 30.0, true, 35.0, true);
    ASSERT_TRUE(ctl->post({CommandType::Home, 0, {}}));
    const TelemetrySample s = step(100);
    EXPECT_EQ(s.axes[0].homing_result, HomingResult::NotConfigured);
    EXPECT_FALSE(s.enabled);
}

TEST_F(HomingTest, TouchProbeLimitSwitchBitFollowsTheConfig) {
    make(homing(true, true), 30.0, true, 35.0, true);
    step(5);
    EXPECT_TRUE(bus->outputs(0).touch_probe_function & touch_probe::kLimitSwitchesOff);
    make(homing(false, false), 30.0, true, 35.0, true);
    step(5);
    EXPECT_FALSE(bus->outputs(0).touch_probe_function & touch_probe::kLimitSwitchesOff);
}

}  // namespace

namespace {

// Mark-only homing: the ring's reference mark once a revolution, no flag; a hint picks the turn.
class MarkOnlyTest : public ::testing::Test {
protected:
    // The marks are at drive count angle mark_deg + k x 360; home_deg 0 makes them az 0 (+k turns).
    void make(double mark_deg, sim::SimDriveParams p = {}) {
        AxisConfig a;
        a.name = "az";
        a.counts_per_rad = kCountsPerRad;
        a.limits = {-270 * kDeg, 270 * kDeg, 10 * kDeg, 20 * kDeg};
        HomingConfig& h = a.homing;
        h.configured = true;
        h.flag = false;
        h.use_index = true;
        h.approach_dir = 1;
        h.hint_tolerance = 10 * kDeg;
        h.fast_vel = 5 * kDeg;
        h.slow_vel = 0.5 * kDeg;
        h.backoff = 3 * kDeg;
        h.max_travel = 360 * kDeg;
        h.index_max_travel = 360 * kDeg;
        bus = std::make_unique<sim::SimFieldbus>(1, kDt, p);
        sim::SimSensorParams s;
        s.index_period = 360 * kDeg * kCountsPerRad;
        s.index_phase = mark_deg * kDeg * kCountsPerRad;
        bus->set_sensors(0, s);
        bus->start();
        ctl = std::make_unique<Controller>(*bus, std::vector<AxisConfig>{a});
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

    TelemetrySample home(double hint_deg) {
        Command c{CommandType::Home, 0, {}};
        c.hint_rad = std::isnan(hint_deg) ? hint_deg : hint_deg * kDeg;
        EXPECT_TRUE(ctl->post(c));
        TelemetrySample s = step(20);
        for (int i = 0; i < 300000 && s.axes[0].homing != HomingState::Idle; i += 100) s = step(100);
        return s;
    }

    nanos t = 1'800'000'000'000'000'000;
    std::unique_ptr<sim::SimFieldbus> bus;
    std::unique_ptr<Controller> ctl;
};

TEST_F(MarkOnlyTest, HeadsForTheMarkTheHintPredicts) {
    make(40.0);  // the mark (az 0) is 40 deg above the start, so the start is at az -40
    const TelemetrySample s = home(-38.0);  // 2 deg off: within tolerance
    ASSERT_EQ(s.axes[0].homing_result, HomingResult::Homed);
    EXPECT_NEAR(s.axes[0].home_offset, -40 * kDeg, 2.0 / kCountsPerRad);
    EXPECT_TRUE(s.axes[0].flags & axis_flags::Homed);
}

TEST_F(MarkOnlyTest, TheHintAllowsForTheMotorStartSearch) {
    // The hint is the position when Home is sent; the drive's motor-start search then leaves
    // the axis 20 deg further on (as az's did on the bench), so the mark is 20 deg closer.
    sim::SimDriveParams p;
    p.search_s = 1.0;
    p.search_move = 5 * kDeg * kCountsPerRad;
    p.search_end = 20 * kDeg * kCountsPerRad;
    make(40.0, p);  // the start is at az -40
    const TelemetrySample s = home(-40.0);
    ASSERT_EQ(s.axes[0].homing_result, HomingResult::Homed);
    EXPECT_NEAR(s.axes[0].home_offset, -40 * kDeg, 2.0 / kCountsPerRad);
}

TEST_F(MarkOnlyTest, TheHintPicksTheTurnWithinTheLimits) {
    // At az 320 the nearest mark would be az 360, outside the +-270 limits: it goes to az 0,
    // 320 deg down, where the mark is at drive angle 40 - 360.
    make(40.0);
    const TelemetrySample s = home(320.0);
    ASSERT_EQ(s.axes[0].homing_result, HomingResult::Homed);
    EXPECT_NEAR(s.axes[0].home_offset, 320 * kDeg, 2.0 / kCountsPerRad);
    EXPECT_LT(bus->drive(0).position(), -300 * kDeg * kCountsPerRad);
}

TEST_F(MarkOnlyTest, AMarkNotWhereTheHintPutsItKeepsTheFrame) {
    make(40.0);  // the start is at az -40; a hint of -10 predicts the mark 10 deg away
    const TelemetrySample s = home(-10.0);
    EXPECT_EQ(s.axes[0].homing_result, HomingResult::HintMismatch);
    EXPECT_FALSE(s.axes[0].flags & axis_flags::Homed);
    EXPECT_EQ(s.axes[0].home_offset, 0.0);
    EXPECT_LT(bus->drive(0).position(), 25 * kDeg * kCountsPerRad);  // gave up before the mark
}

TEST_F(MarkOnlyTest, AMarkJustBehindTheStartIsFound) {
    make(-3.0);  // the start is at az +3: the mark is 3 deg behind
    const TelemetrySample s = home(0.0);
    ASSERT_EQ(s.axes[0].homing_result, HomingResult::Homed);
    EXPECT_NEAR(s.axes[0].home_offset, 3 * kDeg, 2.0 / kCountsPerRad);
}

TEST_F(MarkOnlyTest, NoHintNoMotion) {
    make(40.0);
    const TelemetrySample s = home(std::nan(""));
    EXPECT_EQ(s.axes[0].homing_result, HomingResult::NoHint);
    EXPECT_NEAR(bus->drive(0).position(), 0.0, 1.0);
}

TEST_F(MarkOnlyTest, UsesTheSavedHintAndThenItsOwnFrame) {
    make(40.0);
    Command c{CommandType::SetHomeHint, 0, {}};
    c.hint_rad = -41 * kDeg;
    ASSERT_TRUE(ctl->post(c));
    TelemetrySample s = home(std::nan(""));
    ASSERT_EQ(s.axes[0].homing_result, HomingResult::Homed);
    EXPECT_NEAR(s.axes[0].home_hint, -41 * kDeg, 1e-12);
    const double offset = s.axes[0].home_offset;
    // Homing again needs no hint: the homed frame is one, and gives the same answer.
    s = home(std::nan(""));
    ASSERT_EQ(s.axes[0].homing_result, HomingResult::Homed);
    EXPECT_NEAR(s.axes[0].home_offset, offset, 2.0 / kCountsPerRad);
}

}  // namespace

namespace {

// Probe watch (commissioning): touch probe 2 stays armed on the reference mark while the axis
// is not homing, and re-arms after each latch, so every crossing is counted.
class ProbeWatchTest : public ::testing::Test {
protected:
    void make(bool watch) {
        AxisConfig a;
        a.name = "az";
        a.counts_per_rad = kCountsPerRad;
        a.limits = {-3.0, 3.0, 20 * kDeg, 40 * kDeg};
        bus = std::make_unique<sim::SimFieldbus>(1, kDt);
        sim::SimSensorParams s;
        s.index_period = 360 * kDeg * kCountsPerRad;
        s.index_phase = kMarkDeg * kDeg * kCountsPerRad;
        bus->set_sensors(0, s);
        bus->start();
        ControllerConfig cc;
        cc.probe_watch = watch;
        ctl = std::make_unique<Controller>(*bus, std::vector<AxisConfig>{a}, cc);
    }

    // Enabled, then 0 -> 50 -> 0 -> 50 deg at 10 deg/s: three crossings of the mark at 35 deg.
    TelemetrySample run() {
        const nanos t0 = t + 500'000'000;
        const double v = 10 * kDeg;
        for (int k = 0; k <= 300; ++k) {
            const double ts = k * 0.05;                // 15 s, legs of 5 s
            const int leg = std::min(2, static_cast<int>(ts / 5.0));
            const double u = ts - 5.0 * leg;
            const double pos = leg == 1 ? 50 * kDeg - v * u : v * u;
            const double vel = leg == 1 ? -v : v;
            EXPECT_TRUE(ctl->post({CommandType::PushPoint, 0, {t0 + static_cast<nanos>(ts * 1e9), pos, k == 300 ? 0.0 : vel}}));
        }
        EXPECT_TRUE(ctl->post({CommandType::PushPoint, 0, {t0 + 30'000'000'000, 50 * kDeg, 0.0}}));  // hold
        EXPECT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
        TelemetrySample last{};
        for (int i = 0; i < 17000; ++i) {
            ctl->cycle(t, kDt);
            t += kPeriod;
            while (auto s = ctl->poll_telemetry()) last = *s;
        }
        return last;
    }

    static constexpr double kMarkDeg = 35.0;
    nanos t = 1'800'000'000'000'000'000;
    std::unique_ptr<sim::SimFieldbus> bus;
    std::unique_ptr<Controller> ctl;
};

TEST_F(ProbeWatchTest, CountsEveryCrossingOfTheMark) {
    make(true);
    const TelemetrySample s = run();
    EXPECT_FALSE(s.tripped);
    EXPECT_NEAR(s.axes[0].act_pos, 50 * kDeg, 0.1 * kDeg);
    EXPECT_EQ(s.axes[0].probe_latches, 3u);
    EXPECT_NEAR(s.axes[0].probe_last, kMarkDeg * kDeg * kCountsPerRad, 2.0);
    EXPECT_TRUE(bus->outputs(0).touch_probe_function & touch_probe::kEnable2);  // armed again
}

TEST_F(ProbeWatchTest, OffByDefault) {
    make(false);
    const TelemetrySample s = run();
    EXPECT_EQ(s.axes[0].probe_latches, 0u);
    EXPECT_EQ(bus->outputs(0).touch_probe_function, 0);
}

}  // namespace
