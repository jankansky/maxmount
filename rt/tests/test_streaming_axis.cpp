// SPDX-License-Identifier: GPL-3.0-or-later
// A streaming axis (a drive fed time-tagged points ahead of time, as CANopen PVT is) beside a
// cyclic one: the Controller samples it its drive's lead ahead, yet the following-error trip,
// telemetry and disabling behave as on a cyclic axis. MultiFieldbus routing.
#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <memory>

#include "maxmount/core/controller.hpp"
#include "maxmount/fieldbus/multi_fieldbus.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"

using namespace maxmount;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.001;
constexpr nanos kPeriod = 1'000'000;
constexpr nanos kT0 = 1'800'000'000'000'000'000;
constexpr double kCountsPerRad = 1e7;
constexpr nanos kBaseLead = 1'000'000;   // ControllerConfig default
constexpr nanos kStreamLead = 100'000'000;

// Simulated drives where drive 1 is "streaming": its targets reach the drive only when they are
// due (target_time), as points buffered in a PVT drive do; its controlword acts at once.
class StreamingSimBus final : public Fieldbus {
public:
    StreamingSimBus() : sim_(2, kDt) {}
    bool start() override { return sim_.start(); }
    void stop() override { sim_.stop(); }
    std::size_t drive_count() const override { return 2; }
    bool receive() override { return sim_.receive(); }
    bool send() override {
        sim_.outputs(0) = out_[0];
        queue_.push_back(out_[1]);
        const nanos now = out_[1].target_time - kStreamLead;  // this cycle's time
        while (queue_.size() > 1 && queue_[1].target_time <= now + kBaseLead) queue_.pop_front();
        Cia402Outputs o = queue_.front();
        o.controlword = out_[1].controlword;
        sim_.outputs(1) = o;
        return sim_.send();
    }
    const Cia402Inputs& inputs(std::size_t d) const override { return sim_.inputs(d); }
    Cia402Outputs& outputs(std::size_t d) override { return out_[d]; }
    FieldbusStats stats() const override { return sim_.stats(); }
    DriveCaps caps(std::size_t d) const override {
        if (d == 0) return {};
        DriveCaps c;
        c.streaming = true;
        c.command_lead_ns = kStreamLead;
        c.homing = false;
        c.excitation = false;
        c.touch_probe = false;
        return c;
    }
    std::string_view name() const override { return "streaming-sim"; }

private:
    sim::SimFieldbus sim_;
    Cia402Outputs out_[2]{};
    std::deque<Cia402Outputs> queue_;
};

struct Profile {
    double A, w;
    double pos(double t) const { return t <= 0 ? 0.0 : A * (1 - std::cos(w * t)); }
    double vel(double t) const { return t <= 0 ? 0.0 : A * w * std::sin(w * t); }
};

class StreamingAxisTest : public ::testing::Test {
protected:
    void SetUp() override {
        std::vector<AxisConfig> axes(2);
        for (auto& a : axes) {
            a.counts_per_rad = kCountsPerRad;
            a.vel_units_per_rad_s = kCountsPerRad;
            // 0.01 rad: far above the sim servo's lag, far below speed x 100 ms (0.024 rad).
            a.limits = {-3.0, 3.0, 1.0, 1.0, 0.01};
            a.homing.configured = true;
        }
        axes[0].name = "az";
        axes[1].name = "el";
        bus = std::make_unique<StreamingSimBus>();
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
            for (std::uint8_t ax = 0; ax < 2; ++ax) {
                ASSERT_TRUE(ctl->post({CommandType::PushPoint, ax, {tn, p.pos(ts), p.vel(ts)}}));
            }
        }
    }

    double now_s() const { return static_cast<double>(t - kT0) * 1e-9; }

    std::unique_ptr<StreamingSimBus> bus;
    std::unique_ptr<Controller> ctl;
    nanos t = kT0 - 200 * kPeriod;
};

}  // namespace

TEST_F(StreamingAxisTest, TheDriveSetsTheLead) {
    EXPECT_EQ(ctl->axis_lead_ns(0), kBaseLead);
    EXPECT_EQ(ctl->axis_lead_ns(1), kStreamLead);
    EXPECT_TRUE(ctl->axis_caps(1).streaming);
    EXPECT_FALSE(ctl->axis_caps(0).streaming);
}

TEST_F(StreamingAxisTest, TracksOnTimeWithoutTripping) {
    const Profile p{0.3, 2 * kPi / 8.0};  // up to 0.24 rad/s
    push_profile(p, 0.0, 6.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(200);
    double max_act_err[2] = {0, 0}, max_cmd_err[2] = {0, 0};
    for (int k = 0; k < 4000; ++k) {
        const nanos tc = t;
        const TelemetrySample s = step(1);
        const double ts = static_cast<double>(tc - kT0) * 1e-9;
        ASSERT_FALSE(s.tripped) << "at " << ts << " s";
        for (std::size_t i = 0; i < 2; ++i) {
            ASSERT_EQ(s.axes[i].state, cia402::State::OperationEnabled);
            // Telemetry's command is the one for t + 1 ms on both axes.
            max_cmd_err[i] = std::max(max_cmd_err[i], std::abs(s.axes[i].cmd_pos - p.pos(ts + 0.001)));
            if (ts > 0.5) max_act_err[i] = std::max(max_act_err[i], std::abs(s.axes[i].act_pos - p.pos(ts)));
        }
        if (k == 1000) {
            EXPECT_EQ(bus->outputs(1).target_time, tc + kStreamLead);
            EXPECT_EQ(bus->outputs(0).target_time, tc + kBaseLead);
            EXPECT_NEAR(bus->outputs(1).target_velocity, p.vel(ts + 0.1) * kCountsPerRad, 1e-3 * kCountsPerRad);
        }
    }
    for (std::size_t i = 0; i < 2; ++i) {
        EXPECT_LT(max_cmd_err[i], 1e-6) << "axis " << i;
        EXPECT_LT(max_act_err[i], 1e-3) << "axis " << i;  // the streaming axis is on time, not 100 ms late
    }
    EXPECT_NEAR(max_act_err[1], max_act_err[0], 2e-4);
}

// A host that misses cycles (an overrun): the command due now is found by time, so the
// telemetry and the following-error check still compare against the right one.
TEST_F(StreamingAxisTest, SkippedCyclesDoNotShiftTheDueCommand) {
    const Profile p{0.3, 2 * kPi / 8.0};
    push_profile(p, 0.0, 6.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(200);
    double max_cmd_err = 0, max0 = 0;
    for (int k = 0; k < 3000; ++k) {
        const bool gap = k % 50 == 49;
        if (gap) t += 4 * kPeriod;  // four cycles lost; the loop reports the time that passed
        const nanos tc = t;
        ctl->cycle(t, gap ? 5 * kDt : kDt);
        t += kPeriod;
        TelemetrySample s{};
        while (auto x = ctl->poll_telemetry()) s = *x;
        ASSERT_FALSE(s.tripped);
        if (k < 300) continue;  // past the first lead's worth of skips
        max_cmd_err = std::max(max_cmd_err, std::abs(s.axes[1].cmd_pos - p.pos(static_cast<double>(tc - kT0) * 1e-9 + 0.001)));
        max0 = std::max(max0, std::abs(s.axes[0].cmd_pos - p.pos(static_cast<double>(tc - kT0) * 1e-9 + 0.001)));
    }
    EXPECT_LT(max0, 1e-6);
    EXPECT_LT(max_cmd_err, 1e-6);
}

TEST_F(StreamingAxisTest, DisableWaitsForTheBufferedPoints) {
    push_profile(Profile{0.3, 2 * kPi / 8.0}, 0.0, 6.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(200 + 2000);
    ctl->post({CommandType::Disable, kAllAxes, {}});
    int az_off = -1, el_off = -1;
    TelemetrySample s;
    for (int k = 0; k < 3000 && el_off < 0; ++k) {
        s = step(1);
        if (az_off < 0 && s.axes[0].state != cia402::State::OperationEnabled) az_off = k;
        if (el_off < 0 && s.axes[1].state != cia402::State::OperationEnabled) {
            el_off = k;
            // The drive has executed everything it was sent: it is at rest where it stopped.
            EXPECT_NEAR(s.axes[1].act_pos, s.axes[1].cmd_pos, 1e-4);
        }
    }
    ASSERT_GE(az_off, 0);
    ASSERT_GE(el_off, 0);
    EXPECT_NEAR(el_off - az_off, 99, 3);  // lead - base lead, in cycles
    s = step(200);
    EXPECT_FALSE(s.tripped);
    EXPECT_EQ(s.axes[1].state, cia402::State::SwitchOnDisabled);
}

TEST_F(StreamingAxisTest, RefusesHomingAndExcitation) {
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(100);
    ctl->post({CommandType::Home, 1, {}});
    ExcitationSpec e{};
    Command c{CommandType::Excite, 1, {}};
    c.excitation = e;
    ctl->post(c);
    const TelemetrySample s = step(50);
    EXPECT_EQ(s.axes[1].homing_result, HomingResult::NotConfigured);
    EXPECT_EQ(s.axes[1].flags & (axis_flags::Homing | axis_flags::Exciting), 0);
}

// ---------------------------------------------------------------------------------- MultiFieldbus

namespace {
class FakeBus final : public Fieldbus {
public:
    FakeBus(std::size_t n, std::string nm, bool streaming = false) : in_(n), out_(n), name_(std::move(nm)), streaming_(streaming) {}
    bool start() override { return true; }
    void stop() override {}
    std::size_t drive_count() const override { return in_.size(); }
    bool receive() override { return fresh; }
    bool send() override { ++stats_.cycles; return true; }
    const Cia402Inputs& inputs(std::size_t d) const override { return in_[d]; }
    Cia402Outputs& outputs(std::size_t d) override { return out_[d]; }
    FieldbusStats stats() const override { return stats_; }
    DriveCaps caps(std::size_t) const override { DriveCaps c; c.streaming = streaming_; return c; }
    std::string_view name() const override { return name_; }
    nanos cycle_correction_ns() const override { return correction; }
    std::string supervise() override { return report; }

    bool fresh = true;
    nanos correction = 0;
    std::string report;
    FieldbusStats stats_{};
    std::vector<Cia402Inputs> in_;
    std::vector<Cia402Outputs> out_;

private:
    std::string name_;
    bool streaming_;
};
}  // namespace

TEST(MultiFieldbus, RoutesAxesAcrossBuses) {
    auto ecat = std::make_unique<FakeBus>(1, "soem");
    auto can = std::make_unique<FakeBus>(2, "canopen", true);
    FakeBus* e = ecat.get();
    FakeBus* c = can.get();
    e->correction = 1234;
    e->stats_.lost_frames = 2;
    c->stats_.lost_frames = 3;
    std::vector<std::unique_ptr<Fieldbus>> m;
    m.push_back(std::move(ecat));
    m.push_back(std::move(can));
    MultiFieldbus bus(std::move(m), {{0, 0}, {1, 1}, {1, 0}}, 0);

    EXPECT_EQ(bus.drive_count(), 3u);
    bus.outputs(0).target_position = 10;
    bus.outputs(1).target_position = 21;
    bus.outputs(2).target_position = 20;
    EXPECT_EQ(e->out_[0].target_position, 10);
    EXPECT_EQ(c->out_[1].target_position, 21);
    EXPECT_EQ(c->out_[0].target_position, 20);
    EXPECT_EQ(&bus.inputs(2), &c->in_[0]);
    EXPECT_FALSE(bus.caps(0).streaming);
    EXPECT_TRUE(bus.caps(1).streaming);
    EXPECT_EQ(bus.cycle_correction_ns(), 1234);  // the timing bus's
    EXPECT_EQ(bus.stats().lost_frames, 5u);

    EXPECT_TRUE(bus.receive());
    c->fresh = false;
    EXPECT_FALSE(bus.receive());  // any stale member makes the cycle stale
    EXPECT_TRUE(bus.send());
    EXPECT_EQ(e->stats_.cycles, 1u);
    EXPECT_EQ(c->stats_.cycles, 1u);

    EXPECT_EQ(bus.supervise(), "");
    c->report = "node 2 guard lost";
    e->report = "slave 1 left OP";
    EXPECT_EQ(bus.supervise(), "soem: slave 1 left OP; canopen: node 2 guard lost");
}

TEST(MultiFieldbus, RejectsABadMap) {
    const auto two = [] {
        std::vector<std::unique_ptr<Fieldbus>> m;
        m.push_back(std::make_unique<FakeBus>(1, "a"));
        m.push_back(std::make_unique<FakeBus>(1, "b"));
        return m;
    };
    EXPECT_THROW(MultiFieldbus(two(), {{0, 0}}), std::invalid_argument);               // a drive unmapped
    EXPECT_THROW(MultiFieldbus(two(), {{0, 0}, {0, 0}}), std::invalid_argument);       // mapped twice
    EXPECT_THROW(MultiFieldbus(two(), {{0, 0}, {2, 0}}), std::invalid_argument);       // no such bus
    EXPECT_THROW(MultiFieldbus(two(), {{0, 0}, {1, 1}}), std::invalid_argument);       // no such drive
    EXPECT_THROW(MultiFieldbus(two(), {{0, 0}, {1, 0}}, 2), std::invalid_argument);    // no such timing bus
    EXPECT_NO_THROW(MultiFieldbus(two(), {{1, 0}, {0, 0}}, 1));
}
