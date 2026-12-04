// SPDX-License-Identifier: GPL-3.0-or-later
// The holding brake: released by the drive from Switch On (here the simulated drive, which
// reports it like 0x2102), a manual release without torque, and motion waiting for it.
#include <gtest/gtest.h>

#include <memory>

#include "maxmount/core/controller.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"

using namespace maxmount;

namespace {

constexpr double kDt = 0.001;
constexpr nanos kPeriod = 1'000'000;
constexpr nanos kT0 = 1'800'000'000'000'000'000;
constexpr double kCountsPerRad = 1e7;

class BrakeTest : public ::testing::Test {
protected:
    void make(bool status_mapped) {
        AxisConfig a;
        a.name = "az";
        a.counts_per_rad = kCountsPerRad;
        a.limits = {-3.0, 3.0, 1.0, 1.0, 0.01};
        a.brake.configured = true;
        a.brake.release_s = 0.1;
        a.brake.status_mapped = status_mapped;
        bus = std::make_unique<sim::SimFieldbus>(1, kDt);
        bus->set_brake(0, 0.1);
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
    nanos t = kT0;
    std::unique_ptr<sim::SimFieldbus> bus;
    std::unique_ptr<Controller> ctl;
};

TEST_F(BrakeTest, ReleaseWithoutTorqueAndEngage) {
    make(true);
    TelemetrySample s = step(20);
    EXPECT_EQ(s.axes[0].brake, BrakeState::Applied);
    ASSERT_TRUE(ctl->post({CommandType::ReleaseBrake, 0, {}}));
    s = step(200);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchedOn);  // no torque
    EXPECT_EQ(s.axes[0].brake, BrakeState::Released);
    EXPECT_TRUE(s.axes[0].brake_free);
    EXPECT_FALSE(s.enabled);
    ASSERT_TRUE(ctl->post({CommandType::EngageBrake, kAllAxes, {}}));
    s = step(20);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);
    EXPECT_EQ(s.axes[0].brake, BrakeState::Applied);
    EXPECT_FALSE(s.axes[0].brake_free);
}

TEST_F(BrakeTest, NoReleaseWhileEnabledAndEnableEndsIt) {
    make(true);
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
    TelemetrySample s = step(300);
    ASSERT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    ASSERT_TRUE(ctl->post({CommandType::ReleaseBrake, 0, {}}));
    s = step(10);
    EXPECT_FALSE(s.axes[0].brake_free);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);

    ASSERT_TRUE(ctl->post({CommandType::Disable, 0, {}}));
    step(50);
    ASSERT_TRUE(ctl->post({CommandType::ReleaseBrake, 0, {}}));
    s = step(200);
    ASSERT_TRUE(s.axes[0].brake_free);
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));  // enabling takes the axis over
    s = step(300);
    EXPECT_FALSE(s.axes[0].brake_free);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
}

TEST_F(BrakeTest, MotionWaitsForTheBrakeToOpen) {
    for (const bool mapped : {true, false}) {
        make(mapped);
        // A move that starts at once.
        for (int k = 0; k <= 20; ++k) {
            const nanos tp = kT0 + k * 50'000'000;
            ASSERT_TRUE(ctl->post({CommandType::PushPoint, 0, {tp, 0.0005 * k, 0.01}}));
        }
        ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
        bool moved_braked = false;
        bool saw_releasing = false;
        TelemetrySample s;
        for (int i = 0; i < 400; ++i) {
            s = step(1);
            if (s.axes[0].brake == BrakeState::Releasing) {
                saw_releasing = true;
                moved_braked = moved_braked || s.axes[0].cmd_pos != s.axes[0].act_pos;
            }
        }
        EXPECT_TRUE(saw_releasing) << mapped;
        EXPECT_FALSE(moved_braked) << mapped;  // held where it was until the brake opened
        EXPECT_EQ(s.axes[0].brake, BrakeState::Released) << mapped;
        EXPECT_FALSE(s.tripped) << mapped;
        EXPECT_GT(s.axes[0].act_pos, 0.001) << mapped;  // then it follows
    }
}

TEST_F(BrakeTest, DisableStopsThenTheDriveAppliesTheBrake) {
    make(true);
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
    step(300);
    ASSERT_TRUE(ctl->post({CommandType::Disable, kAllAxes, {}}));
    const TelemetrySample s = step(50);
    EXPECT_NE(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_EQ(s.axes[0].brake, BrakeState::Applied);
    EXPECT_TRUE(bus->drive(0).brake_applied());
}

TEST_F(BrakeTest, QuickStopEndsAManualRelease) {
    make(true);
    ASSERT_TRUE(ctl->post({CommandType::ReleaseBrake, 0, {}}));
    step(200);
    ASSERT_TRUE(ctl->post({CommandType::QuickStop, kAllAxes, {}}));
    const TelemetrySample s = step(50);
    EXPECT_FALSE(s.axes[0].brake_free);
    EXPECT_EQ(s.axes[0].brake, BrakeState::Applied);
}

}  // namespace
