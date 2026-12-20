// SPDX-License-Identifier: GPL-3.0-or-later
// End-to-end: controller + simulated bus, driven with simulated (not wall-clock) time.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "maxmount/core/controller.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"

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

class ControllerTest : public ::testing::Test {
protected:
    void SetUp() override {
        std::vector<AxisConfig> axes(2);
        for (auto& a : axes) {
            a.counts_per_rad = kCountsPerRad;
            a.vel_units_per_rad_s = kCountsPerRad;
            a.limits = {-3.0, 3.0, 1.0, 1.0};
        }
        axes[0].name = "az";
        axes[1].name = "el";
        bus = std::make_unique<sim::SimFieldbus>(2, kDt);
        bus->start();
        ctl = std::make_unique<Controller>(*bus, axes);
    }

    // Advance n cycles; returns the last telemetry sample.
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
            for (std::uint8_t ax = 0; ax < 2; ++ax) {
                ASSERT_TRUE(ctl->post({CommandType::PushPoint, ax, {tn, p.pos(ts), p.vel(ts)}}));
            }
        }
    }

    std::unique_ptr<sim::SimFieldbus> bus;
    std::unique_ptr<Controller> ctl;
    nanos t = kT0 - 200 * kPeriod;
};

}  // namespace

TEST_F(ControllerTest, EnablesAndTracksTrajectory) {
    const Profile p{0.3, 2 * kPi / 8.0};
    push_profile(p, 0.0, 6.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});

    TelemetrySample s = step(200);  // reach t = kT0
    for (std::size_t i = 0; i < 2; ++i) {
        EXPECT_EQ(s.axes[i].state, cia402::State::OperationEnabled);
    }

    double max_cmd_err = 0.0;
    double max_act_err = 0.0;
    for (int k = 0; k < 5000; ++k) {
        s = step(1);
        const double ts = ns_to_s(s.t - kT0);
        const double t_cmd = ts + 1e-3;  // command lead = one cycle
        for (std::size_t i = 0; i < 2; ++i) {
            EXPECT_EQ(s.axes[i].flags & axis_flags::Limited, 0) << "t=" << ts;
            max_cmd_err = std::max(max_cmd_err, std::abs(s.axes[i].cmd_pos - p.pos(t_cmd)));
            max_act_err = std::max(max_act_err, std::abs(s.axes[i].act_pos - p.pos(ts)));
        }
    }
    // Setpoints reproduce the 20 Hz trajectory to within Hermite interpolation error.
    EXPECT_LT(max_cmd_err, 1e-7);
    // Actual position is limited by the crude simulated servo (~one internal substep of lag).
    EXPECT_LT(max_act_err, 5e-5);
}

// An inverted axis (negative counts_per_rad) reports the drive's speed and torque in its own
// direction, like its positions: both axes make the same move, so they report the same signs.
TEST(ControllerInvert, SpeedAndTorqueFollowTheAxisDirection) {
    std::vector<AxisConfig> axes(2);
    for (auto& a : axes) a.limits = {-3.0, 3.0, 1.0, 1.0};
    axes[0].name = "az";
    axes[0].counts_per_rad = -kCountsPerRad;  // invert: true
    axes[1].name = "el";
    axes[1].counts_per_rad = kCountsPerRad;
    sim::SimFieldbus bus(2, kDt);
    bus.start();
    Controller ctl(bus, axes);
    nanos t = kT0 - 200 * kPeriod;
    auto step = [&](int n) {
        TelemetrySample last{};
        for (int i = 0; i < n; ++i, t += kPeriod) {
            ctl.cycle(t, kDt);
            while (auto s = ctl.poll_telemetry()) last = *s;
        }
        return last;
    };
    const Profile p{0.3, 2 * kPi / 8.0};
    for (double ts = 0.0; ts <= 6.0 + 1e-9; ts += 0.05) {
        const nanos tn = kT0 + static_cast<nanos>(std::llround(ts * 1e9));
        for (std::uint8_t ax = 0; ax < 2; ++ax) ASSERT_TRUE(ctl.post({CommandType::PushPoint, ax, {tn, p.pos(ts), p.vel(ts)}}));
    }
    ctl.post({CommandType::Enable, kAllAxes, {}});
    step(200);
    int checked = 0;
    for (int k = 0; k < 4000; ++k) {
        const TelemetrySample s = step(1);
        if (std::abs(s.axes[1].velocity_actual) < 1000) continue;  // near a turning point
        EXPECT_GT(s.axes[0].velocity_actual * static_cast<double>(s.axes[1].velocity_actual), 0.0) << k;
        EXPECT_GT(s.axes[0].velocity_actual * s.axes[0].cmd_vel, 0.0) << k;
        if (s.axes[1].torque_actual != 0 && s.axes[0].torque_actual != 0) {
            EXPECT_GT(s.axes[0].torque_actual * s.axes[1].torque_actual, 0) << k;
        }
        ++checked;
    }
    EXPECT_GT(checked, 1000);
}

TEST_F(ControllerTest, StarvationStopsAndHolds) {
    const Profile p{0.3, 2 * kPi / 8.0};
    push_profile(p, 0.0, 1.0);  // only one second of trajectory
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(200 + 1000);
    TelemetrySample s = step(2000);
    for (std::size_t i = 0; i < 2; ++i) {
        EXPECT_NE(s.axes[i].flags & axis_flags::Starved, 0);
        EXPECT_EQ(s.axes[i].state, cia402::State::OperationEnabled);
        EXPECT_EQ(s.axes[i].cmd_vel, 0.0);
    }
}

TEST_F(ControllerTest, DisableDeceleratesThenDisables) {
    const Profile p{0.3, 2 * kPi / 8.0};
    push_profile(p, 0.0, 6.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(200 + 2000);  // moving at speed
    ctl->post({CommandType::Disable, kAllAxes, {}});
    TelemetrySample s = step(2000);
    EXPECT_FALSE(s.enabled);
    for (std::size_t i = 0; i < 2; ++i) {
        EXPECT_EQ(s.axes[i].state, cia402::State::SwitchOnDisabled);  // power stage off
        EXPECT_EQ(s.axes[i].cmd_vel, 0.0);
    }
}

TEST_F(ControllerTest, FollowingErrorFaultNeedsReset) {
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(50);
    bus->drive(0).inject_fault(0x8611);
    TelemetrySample s = step(100);
    EXPECT_EQ(s.axes[0].state, cia402::State::Fault);
    EXPECT_EQ(s.axes[1].state, cia402::State::OperationEnabled);
    ctl->post({CommandType::FaultReset, 0, {}});
    s = step(50);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);  // reset, but not re-enabled
    EXPECT_EQ(s.axes[1].state, cia402::State::OperationEnabled);  // untouched
    ctl->post({CommandType::Enable, 0, {}});
    s = step(50);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
}

// A manual reference (el levelled by eye, latched as 0): only while disabled.
TEST_F(ControllerTest, SetPositionLatchesTheCurrentPositionWhileDisabled) {
    TelemetrySample s = step(10);
    const double before = s.axes[0].act_pos;
    Command c{CommandType::SetPosition, 0, {}};
    c.hint_rad = before + 0.1;
    ctl->post(c);
    s = step(5);
    EXPECT_NEAR(s.axes[0].act_pos, before + 0.1, 1e-9);
    EXPECT_TRUE(s.axes[0].flags & axis_flags::Homed);
    EXPECT_NEAR(s.axes[0].home_offset, 0.1, 1e-9);
    EXPECT_FALSE(s.axes[1].flags & axis_flags::Homed);  // the other axis untouched

    ctl->post({CommandType::Enable, 0, {}});
    s = step(100);
    ASSERT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_NEAR(s.axes[0].cmd_pos, s.axes[0].act_pos, 1e-6);  // enables in place, no jump
    c.hint_rad = 0.0;
    ctl->post(c);  // ignored while enabled
    s = step(5);
    EXPECT_NEAR(s.axes[0].home_offset, 0.1, 1e-9);
}

// The controller must be fed the scheduled cycle time, not the jittered wake-up time: then a
// feasible trajectory passes through the limiter untouched on every cycle.
TEST_F(ControllerTest, FeasibleTrajectoryIsNeverLimited) {
    const Profile p{60 * kPi / 180, 2 * kPi / 20.0};  // the mount-rt demo az profile
    push_profile(p, 0.0, 10.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(200);
    int limited = 0;
    for (int i = 0; i < 8000; ++i) {
        ctl->cycle(t, kDt);
        t += kPeriod;
        while (auto s = ctl->poll_telemetry()) {
            if (s->axes[0].flags & axis_flags::Limited) ++limited;
        }
    }
    EXPECT_EQ(limited, 0);
}

TEST_F(ControllerTest, EnablesOnlyTheRequestedAxis) {
    ctl->post({CommandType::Enable, 1, {}});
    const TelemetrySample s = step(100);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);
    EXPECT_EQ(s.axes[1].state, cia402::State::OperationEnabled);
    EXPECT_TRUE(s.enabled);

    ctl->post({CommandType::Disable, 1, {}});
    const TelemetrySample d = step(100);
    EXPECT_EQ(d.axes[1].state, cia402::State::SwitchOnDisabled);
    EXPECT_FALSE(d.enabled);
}

TEST_F(ControllerTest, FollowingErrorTripQuickStopsAndLatches) {
    // Rebuild with a tiny following-error limit on az so a normal move trips it.
    std::vector<AxisConfig> axes(2);
    for (auto& a : axes) {
        a.counts_per_rad = kCountsPerRad;
        a.limits = {-3.0, 3.0, 1.0, 1.0};
    }
    axes[0].limits.max_following_error = 1e-6;
    ctl = std::make_unique<Controller>(*bus, axes);

    push_profile(Profile{0.3, 2 * kPi / 8.0}, 0.0, 6.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    TelemetrySample s = step(200 + 1000);
    EXPECT_TRUE(s.tripped);
    EXPECT_FALSE(s.enabled);
    EXPECT_TRUE(s.axes[0].flags & axis_flags::FollowingErrorTrip);
    EXPECT_FALSE(s.axes[1].flags & axis_flags::FollowingErrorTrip);
    EXPECT_NE(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_NE(s.axes[1].state, cia402::State::OperationEnabled);

    ctl->post({CommandType::Enable, kAllAxes, {}});  // ignored while latched
    s = step(100);
    EXPECT_FALSE(s.enabled);

    ctl->post({CommandType::FaultReset, 0, {}});
    ctl->post({CommandType::Enable, 1, {}});
    s = step(100);
    EXPECT_FALSE(s.tripped);
    EXPECT_EQ(s.axes[1].state, cia402::State::OperationEnabled);
}

namespace {

// A drive that stays in Quick Stop Active (as a Technosoft drive does with its quick-stop
// option) must not keep torque on indefinitely: mount-rt turns the power stage off of an axis
// with a brake (the brake then holds it).
TEST_F(ControllerTest, QuickStopActiveEndsInDisableVoltage) {
    std::vector<AxisConfig> axes(2);
    for (auto& a : axes) {
        a.counts_per_rad = kCountsPerRad;
        a.limits = {-3.0, 3.0, 1.0, 1.0};
        a.brake.configured = true;
    }
    ctl = std::make_unique<Controller>(*bus, axes);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    TelemetrySample s = step(300);
    ASSERT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    ctl->post({CommandType::QuickStop, kAllAxes, {}});
    s = step(1000);  // 1 s: still decelerating as far as mount-rt knows
    EXPECT_EQ(s.axes[0].state, cia402::State::QuickStopActive);
    s = step(1500);  // past the 2 s allowance
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);
    EXPECT_EQ(s.axes[1].state, cia402::State::SwitchOnDisabled);

    ctl->post({CommandType::Enable, 0, {}});  // a later enable still works
    s = step(300);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
}

// An axis without a brake (el) keeps holding after a quick stop: powered off it would fall.
// A Disable then turns it off; an axis with a brake is turned off as before.
TEST_F(ControllerTest, QuickStopKeepsAnUnbrakedAxisHolding) {
    std::vector<AxisConfig> axes(2);
    for (auto& a : axes) {
        a.counts_per_rad = kCountsPerRad;
        a.limits = {-3.0, 3.0, 1.0, 1.0};
    }
    axes[0].brake.configured = true;  // az: braked
    ctl = std::make_unique<Controller>(*bus, axes);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    TelemetrySample s = step(300);
    ASSERT_EQ(s.axes[1].state, cia402::State::OperationEnabled);
    ctl->post({CommandType::QuickStop, kAllAxes, {}});
    s = step(5000);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);
    EXPECT_EQ(s.axes[1].state, cia402::State::QuickStopActive);

    ctl->post({CommandType::Disable, 1, {}});
    s = step(2500);
    EXPECT_EQ(s.axes[1].state, cia402::State::SwitchOnDisabled);

    ctl->post({CommandType::Enable, 1, {}});
    s = step(300);
    EXPECT_EQ(s.axes[1].state, cia402::State::OperationEnabled);
}

}  // namespace
