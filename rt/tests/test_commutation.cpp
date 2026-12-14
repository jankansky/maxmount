// SPDX-License-Identifier: GPL-3.0-or-later
// Commutation checks (axes[].commutation): the search watch, the runaway detector and what a
// failed check does, against the simulated drive's motor-start search and reversed commutation;
// and the Hall sector helpers the non-RT check uses.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "maxmount/core/controller.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"

using namespace maxmount;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kDt = 0.001;
constexpr nanos kPeriod = 1'000'000;
constexpr nanos kT0 = 1'800'000'000'000'000'000;
constexpr double kCountsPerRad = 1e7;

class CommutationTest : public ::testing::Test {
protected:
    void make(sim::SimDriveParams p, CommutationCheck c) {
        AxisConfig a;
        a.name = "az";
        a.counts_per_rad = kCountsPerRad;
        a.limits = {-3.0, 3.0, 1.0, 1.0, 0.5};
        a.commutation = c;
        bus = std::make_unique<sim::SimFieldbus>(1, kDt, p);
        bus->start();
        ctl = std::make_unique<Controller>(*bus, std::vector<AxisConfig>{a});
    }
    static CommutationCheck checks() {
        CommutationCheck c;
        c.configured = true;
        c.search_min_s = 1.0;
        c.search_min_move = 0.5 * kDeg;
        c.runaway_torque = 1000;
        c.runaway_acc = 50 * kDeg;
        c.runaway_s = 0.02;
        return c;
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
    void push_move(double to_rad, double over_s) {
        for (double ts = 0; ts <= over_s + 1e-9; ts += 0.05) {
            const double f = ts / over_s;
            const double pos = to_rad * (f - std::sin(2 * kPi * f) / (2 * kPi));  // smooth, at rest at both ends
            const double vel = to_rad / over_s * (1 - std::cos(2 * kPi * f));
            const nanos tn = t + 200 * kPeriod + static_cast<nanos>(std::llround(ts * 1e9));
            ASSERT_TRUE(ctl->post({CommandType::PushPoint, 0, {tn, pos, vel}}));
        }
    }
    nanos t = kT0;
    std::unique_ptr<sim::SimFieldbus> bus;
    std::unique_ptr<Controller> ctl;
};

TEST(CommutationHelpers, HallStateAndSectors) {
    const int bits[3] = {27, 26, 24};
    EXPECT_EQ(hall_state(0x0B100008u, bits), 0b101);  // 0x60FD as seen on the bench
    EXPECT_EQ(hall_state(0x07100008u, bits), 0b011);
    EXPECT_EQ(hall_state(0x04100008u, bits), 0b010);
    // A sector that wraps past 360 deg (state 011: 304..367 deg).
    EXPECT_TRUE(angle_in_sector(350 * kDeg, 304 * kDeg, 367 * kDeg, 0));
    EXPECT_TRUE(angle_in_sector(5 * kDeg, 304 * kDeg, 367 * kDeg, 0));
    EXPECT_FALSE(angle_in_sector(10 * kDeg, 304 * kDeg, 367 * kDeg, 0));
    EXPECT_TRUE(angle_in_sector(10 * kDeg, 304 * kDeg, 367 * kDeg, 5 * kDeg));
    EXPECT_FALSE(angle_in_sector(270 * kDeg, 304 * kDeg, 367 * kDeg, 25 * kDeg));
    EXPECT_TRUE(angle_in_sector(280 * kDeg, 304 * kDeg, 367 * kDeg, 25 * kDeg));
    EXPECT_TRUE(angle_in_sector(100 * kDeg + 4 * kPi, 72 * kDeg, 123 * kDeg, 0));  // any turn
}

TEST_F(CommutationTest, SearchThatMovesIsAccepted) {
    sim::SimDriveParams p;
    p.search_s = 2.0;
    p.search_move = 3 * kDeg * kCountsPerRad;  // out 3 deg and back
    make(p, checks());
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
    TelemetrySample s = step(1500);
    EXPECT_EQ(s.axes[0].commutation, CommutationState::Searching);
    s = step(1500);
    ASSERT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_EQ(s.axes[0].commutation, CommutationState::Searched);
    EXPECT_EQ(s.axes[0].searches, 1u);
    EXPECT_NEAR(s.axes[0].search_move, 3 * kDeg, 0.05 * kDeg);
    EXPECT_FALSE(s.tripped);

    // Moves with correct commutation never look like a runaway.
    push_move(0.2, 2.0);
    s = step(2500);
    EXPECT_EQ(s.axes[0].commutation, CommutationState::Searched);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_NEAR(s.axes[0].act_pos, 0.2, 1e-3);

    // A disable / enable keeps the phasing: no second search.
    ASSERT_TRUE(ctl->post({CommandType::Disable, 0, {}}));
    step(300);
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
    s = step(300);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_EQ(s.axes[0].searches, 1u);
}

TEST_F(CommutationTest, SearchThatHardlyMovesTurnsThePowerStageOff) {
    sim::SimDriveParams p;
    p.search_s = 2.0;
    p.search_move = 0.05 * kDeg * kCountsPerRad;  // friction: the rotor barely moves
    make(p, checks());
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
    TelemetrySample s = step(2200);
    EXPECT_EQ(s.axes[0].commutation, CommutationState::Fault);
    EXPECT_EQ(s.axes[0].commutation_fault, CommutationFault::SearchNoMove);
    EXPECT_TRUE(s.tripped);
    s = step(20);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);  // power stage off, no quick stop

    // Neither a fault reset nor a new enable powers it again.
    ASSERT_TRUE(ctl->post({CommandType::FaultReset, 0, {}}));
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
    s = step(300);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);
    EXPECT_EQ(s.axes[0].commutation, CommutationState::Fault);
    EXPECT_FALSE(s.enabled);
}

TEST_F(CommutationTest, RunawayIsCaughtQuickly) {
    sim::SimDriveParams p;
    p.reversed_commutation = true;
    p.following_error_limit = 1e9;  // let the runaway develop; the check must catch it
    make(p, checks());
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
    step(50);
    // A small move gives the reversed servo something to push against.
    push_move(0.01, 1.0);
    TelemetrySample s{};
    double start = 0;
    bool started = false;
    int n = 0;
    for (; n < 3000; ++n) {
        s = step(1);
        if (!started && s.axes[0].state == cia402::State::OperationEnabled) {
            start = s.axes[0].act_pos;
            started = true;
        }
        if (s.axes[0].commutation == CommutationState::Fault) break;
    }
    ASSERT_EQ(s.axes[0].commutation, CommutationState::Fault);
    EXPECT_EQ(s.axes[0].commutation_fault, CommutationFault::Runaway);
    EXPECT_LT(std::abs(s.axes[0].act_pos - start), 0.05);  // caught within a few degrees
    s = step(20);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);
}

TEST_F(CommutationTest, HallCheckFailurePowersOff) {
    make({}, checks());
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
    TelemetrySample s = step(300);
    ASSERT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_EQ(s.axes[0].commutation, CommutationState::Unknown);  // no search: enabled at once
    ASSERT_TRUE(ctl->post({CommandType::CommutationFault, 0, {}}));
    s = step(20);
    EXPECT_EQ(s.axes[0].commutation, CommutationState::Fault);
    EXPECT_EQ(s.axes[0].commutation_fault, CommutationFault::HallSector);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);
}

TEST_F(CommutationTest, WithoutChecksNothingChanges) {
    sim::SimDriveParams p;
    p.search_s = 2.0;
    p.search_move = 0.0;  // would fail the search watch
    make(p, {});
    ASSERT_TRUE(ctl->post({CommandType::Enable, 0, {}}));
    const TelemetrySample s = step(2500);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_EQ(s.axes[0].commutation, CommutationState::Unknown);
    EXPECT_FALSE(s.tripped);
}

}  // namespace
