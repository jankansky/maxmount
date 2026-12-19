// SPDX-License-Identifier: GPL-3.0-or-later
// The CANopen backend against a virtual CAN bus and a simulated node that behaves like el's
// MY-CAN-STO (SDO, NMT, PDOs, life guarding, emergencies, PVT): start-up, the Controller
// driving it, and the failure paths.
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <future>
#include <memory>
#include <thread>

#include "maxmount/canopen/canopen_fieldbus.hpp"
#include "maxmount/canopen/sdo.hpp"
#include "maxmount/core/controller.hpp"
#include "maxmount/sim/virtual_canopen.hpp"

using namespace maxmount;
using namespace maxmount::canopen;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.001;
constexpr nanos kPeriod = 1'000'000;
constexpr nanos kT0 = 1'800'000'000'000'000'000;
constexpr double kCountsPerRad = 25'679'900 / (2 * kPi);  // el's load encoder
constexpr std::int32_t kStart = 4533;                    // el horizontal

struct Profile {
    double A, w;
    double pos(double t) const { return t <= 0 ? 0.0 : A * (1 - std::cos(w * t)); }
    double vel(double t) const { return t <= 0 ? 0.0 : A * w * std::sin(w * t); }
};

class CanopenTest : public ::testing::Test {
protected:
    // The bus reads `t`; the backend's clock also moves it on while no cycles run (start(),
    // stop(), synchronous SDO), so its frames get delivered.
    void make(double ppm = 0.0, std::size_t tx_queue = 100, std::function<void(CanopenDriveConfig&)> tweak = {}) {
        bus = std::make_unique<sim::VirtualCanBus>([this] { return t; }, 150'000, 1'000'000, tx_queue);
        sim::SimPvtParams pp;
        pp.ppm = ppm;
        node = &bus->add(std::make_unique<sim::VirtualCanopenNode>(2, pp, sim::SimDriveParams{}, kStart));
        CanopenConfig c;
        CanopenDriveConfig d;
        d.name = "el";
        d.node = 2;
        if (tweak) tweak(d);
        c.drives = {d};
        c.clock = [this] {
            if (auto_clock) {
                t += 20'000;
                bus->advance();
            }
            return t;
        };
        fb = std::make_unique<CanopenFieldbus>(c, bus->host_port());
    }
    void make_controller() {
        std::vector<AxisConfig> axes(1);
        axes[0].name = "el";
        axes[0].counts_per_rad = kCountsPerRad;
        axes[0].vel_units_per_rad_s = kCountsPerRad;
        axes[0].offset_rad = 0;
        axes[0].limits = {-3.0, 3.0, 1.0, 1.0, 0.01};
        ctl = std::make_unique<Controller>(*fb, axes);
    }
    bool start() {
        auto_clock = true;
        const bool ok = fb->start();
        auto_clock = false;
        stall(5 * kPeriod);  // the last frames (NMT start) reach the drive
        return ok;
    }
    TelemetrySample step(int n) {
        TelemetrySample last{};
        for (int i = 0; i < n; ++i) {
            bus->advance();
            ctl->cycle(t, kDt);
            t += kPeriod;
            while (auto s = ctl->poll_telemetry()) last = *s;
        }
        return last;
    }
    // The bus and drive go on; the host does nothing (a stalled process).
    void stall(nanos d) {
        for (nanos e = 0; e < d; e += kPeriod) {
            t += kPeriod;
            bus->advance();
        }
    }
    void push_profile(const Profile& p, double from_s, double to_s) {
        for (double ts = from_s; ts <= to_s + 1e-9; ts += 0.05) {
            const nanos tn = kT0 + static_cast<nanos>(std::llround(ts * 1e9));
            ASSERT_TRUE(ctl->post({CommandType::PushPoint, 0, {tn, kStart / kCountsPerRad + p.pos(ts), p.vel(ts)}}));
        }
    }
    double rel(const TelemetrySample& s) const { return s.axes[0].act_pos - kStart / kCountsPerRad; }

    nanos t = kT0 - 2'000 * kPeriod;
    bool auto_clock = false;
    std::unique_ptr<sim::VirtualCanBus> bus;
    sim::VirtualCanopenNode* node = nullptr;
    std::unique_ptr<CanopenFieldbus> fb;
    std::unique_ptr<Controller> ctl;
};

}  // namespace

// ------------------------------------------------------------------------------ SDO frames

TEST(Sdo, FramesAndReplies) {
    const CanFrame w = sdo_request(2, {0x2074, 0, true, 0x0380, 2});
    EXPECT_EQ(w.id, 0x602u);
    EXPECT_EQ((std::array<std::uint8_t, 8>{0x2B, 0x74, 0x20, 0x00, 0x80, 0x03, 0x00, 0x00}), w.data);
    const CanFrame r = sdo_request(2, {0x6064, 0, false, 0, 4});
    EXPECT_EQ(r.data[0], 0x40);

    CanFrame rep;
    rep.id = 0x582;
    rep.len = 8;
    rep.data = {0x4B, 0x72, 0x20, 0x00, 0x08, 0x40, 0xAA, 0xBB};  // 2 bytes indicated
    const auto a = sdo_reply({0x2072, 0, false, 0, 2}, rep);
    ASSERT_TRUE(a && a->ok);
    EXPECT_EQ(a->value, 0x4008u);
    EXPECT_FALSE(sdo_reply({0x2073, 0, false, 0, 2}, rep));  // another object's reply

    rep.data = {0x80, 0x74, 0x20, 0x00, 0x00, 0x00, 0x02, 0x06};
    const auto b = sdo_reply({0x2074, 0, true, 1, 2}, rep);
    ASSERT_TRUE(b);
    EXPECT_FALSE(b->ok);
    EXPECT_EQ(b->abort, 0x06020000u);
}

TEST(Sdo, ChannelTimesOutAndDropsLateReplies) {
    struct NullPort : CanPort {
        int sent = 0;
        SendResult send(const CanFrame&) noexcept override { ++sent; return SendResult::Ok; }
        bool recv(CanFrame&, nanos&) noexcept override { return false; }
        std::string describe() const override { return "null"; }
    } port;
    SdoChannel ch(2, 100);
    ASSERT_TRUE(ch.post(SdoChannel::Owner::External, {0x6041, 0, false, 0, 2}));
    EXPECT_FALSE(ch.post(SdoChannel::Owner::Rt, {0x2074, 0, true, 0x8000, 2}));  // busy
    ch.service(port, 1000);
    EXPECT_EQ(port.sent, 1);
    ch.service(port, 1050);
    EXPECT_FALSE(ch.take(SdoChannel::Owner::External));
    ch.service(port, 1200);
    const auto r = ch.take(SdoChannel::Owner::External);
    ASSERT_TRUE(r);
    EXPECT_TRUE(r->timeout);
    CanFrame late;
    late.id = 0x582;
    late.len = 8;
    late.data = {0x4B, 0x41, 0x60, 0, 0x37, 0x02, 0, 0};
    EXPECT_TRUE(ch.on_frame(late));  // consumed, dropped
    EXPECT_FALSE(ch.busy());
}

// ------------------------------------------------------------------------------ start-up

TEST_F(CanopenTest, StartUpConfiguresTheDriveAsOnTheBench) {
    make();
    ASSERT_TRUE(start()) << fb->last_error();
    EXPECT_TRUE(node->operational());
    EXPECT_EQ(node->object(0x6060, 0), 7u);
    EXPECT_EQ(node->object(0x60C0, 0), 0xFFFFu);
    EXPECT_EQ(node->object(0x208E, 0), 0x0000u);
    EXPECT_EQ(node->object(0x605A, 0), 6u);
    EXPECT_EQ(node->object(0x6007, 0), 1u);
    EXPECT_EQ(node->object(0x100C, 0), 100u);
    EXPECT_EQ(node->object(0x100D, 0), 3u);
    EXPECT_EQ(node->object(0x2073, 0), 15u);
    EXPECT_EQ(node->object(0x1403, 1), 0x502u);
    EXPECT_EQ(node->object(0x1603, 1), 0x60C10120u);
    EXPECT_EQ(node->object(0x1401, 1), 0x80000302u);  // RPDO2 off (its default maps 0x607A)
    EXPECT_EQ(node->object(0x1802, 1), 0x382u);
    EXPECT_EQ(node->object(0x1A02, 2), 0x10130020u);
    EXPECT_EQ(fb->inputs(0).position_actual, kStart);
    EXPECT_EQ(fb->caps(0).command_lead_ns, 90'000'000);
    EXPECT_FALSE(fb->caps(0).homing);
}

TEST_F(CanopenTest, StartRefusesWrongGainsOrAnEnabledDrive) {
    make(0.0, 100, [](CanopenDriveConfig& d) { d.expect = {{0x2000, 0, 2, 0x0000, "MER"}, {0x6065, 0, 4, 0x1234, "KPP"}}; });
    EXPECT_FALSE(start());
    EXPECT_NE(fb->last_error().find("KPP"), std::string::npos) << fb->last_error();
    EXPECT_FALSE(node->operational());

    make();
    node->set_object(0x6040, 0, 0);
    auto_clock = true;
    // Enable the node behind mount-rt's back (another master).
    for (const std::uint16_t cw : {0x06, 0x07, 0x0F}) {
        ASSERT_TRUE(fb->write_sdo(0, 0x6040, 0, cw, 2));
        for (int i = 0; i < 300; ++i) fb->read_sdo(0, 0x6041, 0, 2);
    }
    auto_clock = false;
    ASSERT_EQ(node->drive().state(), cia402::State::OperationEnabled);
    EXPECT_FALSE(start());
    EXPECT_NE(fb->last_error().find("enabled"), std::string::npos) << fb->last_error();
}

// ------------------------------------------------------------------------------ motion

TEST_F(CanopenTest, TracksAProfileOnTimeThroughTheDriveClock) {
    make(50.0);
    ASSERT_TRUE(start()) << fb->last_error();
    make_controller();
    const Profile p{0.05, 2 * kPi / 6.0};  // 2.9 deg, up to 3 deg/s
    push_profile(p, 0.0, 12.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(2000);
    double sev = 0, svv = 0, max_err = 0, tsev = 0;
    for (int k = 0; k < 12000; ++k) {
        const double ts = static_cast<double>(t - kT0) * 1e-9;
        const TelemetrySample s = step(1);
        ASSERT_FALSE(s.tripped) << "at " << ts;
        ASSERT_EQ(s.axes[0].state, cia402::State::OperationEnabled) << "at " << ts << ", error " << s.axes[0].error_code;
        if (ts < 1.0 || ts > 11.8) continue;  // within the profile (it ends at 12 s)
        // The axis itself (telemetry's position is a TPDO up to ~6 ms old: inhibit 5 ms + bus).
        const double truth = (node->drive().position() - kStart) / kCountsPerRad;
        const double e = truth - p.pos(ts), v = p.vel(ts);  // the bus moved to ts before the cycle
        sev += e * v;
        tsev += (rel(s) - p.pos(ts)) * v;
        svv += v * v;
        max_err = std::max(max_err, std::abs(e));
    }
    const double lag = -sev / svv;
    EXPECT_LT(std::abs(lag), 0.25e-3) << "lag " << lag * 1e3 << " ms";
    EXPECT_LT(-tsev / svv, 7e-3);  // telemetry: the position PDO's age
    EXPECT_LT(max_err * 206265, 2.5) << "arcsec";
    const auto& st = fb->streamer(0);
    EXPECT_EQ(st.state(), PvtStreamer::State::Running);
    EXPECT_GT(st.boundary_events(), 550u);
    EXPECT_TRUE(st.timeline().fitted());
    EXPECT_EQ(node->integrity_errors(), 0u);
    EXPECT_EQ(fb->can_stats().sdo_timeouts, 0u);
    EXPECT_TRUE(node->life_guarding_active());
}

TEST_F(CanopenTest, DisableDrainsThenAReenableAnchorsAfresh) {
    make();
    ASSERT_TRUE(start()) << fb->last_error();
    make_controller();
    const Profile p{0.01, 2 * kPi / 4.0};
    push_profile(p, 0.0, 3.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(2000 + 1000);
    ctl->post({CommandType::Disable, kAllAxes, {}});
    TelemetrySample s = step(1500);
    EXPECT_FALSE(s.tripped);
    EXPECT_EQ(s.axes[0].state, cia402::State::SwitchOnDisabled);
    EXPECT_FALSE(fb->pvt_status(0) & pvt_status::kQuickStopEmpty);
    const std::uint32_t first = node->points();

    // Again from where it stopped: the buffer is cleared and the stream re-anchored.
    ctl->post({CommandType::ClearTrajectory, kAllAxes, {}});
    const double here = rel(s);
    const nanos t1 = t + 1'000'000'000;
    for (double ts = 0; ts <= 2.0 + 1e-9; ts += 0.05) {
        const nanos tn = t1 + static_cast<nanos>(std::llround(ts * 1e9));
        ctl->post({CommandType::PushPoint, 0, {tn, kStart / kCountsPerRad + here - 0.005 * ts / 2.0, -0.0025}});
    }
    ctl->post({CommandType::Enable, kAllAxes, {}});
    s = step(3500);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_NEAR(rel(s), here - 0.005, 2e-5);
    EXPECT_GT(node->points(), first + 100);
    EXPECT_EQ(node->integrity_errors(), 0u);
}

TEST_F(CanopenTest, AFullTransmitQueueKeepsThePointsInOrder) {
    make(0.0, 2);  // a two-frame queue: the backend has to hold frames back and retry
    ASSERT_TRUE(start()) << fb->last_error();
    make_controller();
    const Profile p{0.01, 2 * kPi / 4.0};
    push_profile(p, 0.0, 4.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    TelemetrySample s = step(2000 + 4000);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_GT(fb->can_stats().tx_retries, 0u);
    EXPECT_EQ(node->integrity_errors(), 0u);
    EXPECT_NEAR(rel(s), p.pos(4.0), 1e-5);
}

// ------------------------------------------------------------------------------ failures

TEST_F(CanopenTest, AStalledHostQuickStopsTheDriveAndLatchesAFault) {
    make();
    ASSERT_TRUE(start()) << fb->last_error();
    make_controller();
    const Profile p{0.02, 2 * kPi / 6.0};
    push_profile(p, 0.0, 12.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(2000 + 1500);  // moving
    stall(150'000'000);  // the buffer (90 ms) runs out; life guarding (300 ms) does not
    TelemetrySample s = step(50);
    EXPECT_TRUE(node->pvt().status() & pvt_status::kQuickStopEmpty);
    EXPECT_EQ(fb->streamer(0).failure(), PvtStreamer::Failure::Starved);
    EXPECT_EQ(s.axes[0].state, cia402::State::Fault);
    EXPECT_EQ(s.axes[0].error_code, CanopenFieldbus::kStreamFault);
    s = step(1500);
    EXPECT_EQ(node->drive().state(), cia402::State::SwitchOnDisabled);  // quick stop, then off
    EXPECT_EQ(s.axes[0].state, cia402::State::Fault);
    EXPECT_NE(fb->supervise().find("ran empty"), std::string::npos);

    ctl->post({CommandType::FaultReset, 0, {}});
    step(100);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    s = step(1000);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    EXPECT_EQ(fb->streamer(0).state(), PvtStreamer::State::Running);
}

TEST_F(CanopenTest, LifeGuardingFaultsTheDriveWhenTheHostStops) {
    make();
    ASSERT_TRUE(start()) << fb->last_error();
    make_controller();
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(1000);
    ASSERT_TRUE(node->life_guarding_active());
    stall(400'000'000);
    EXPECT_EQ(node->drive().state(), cia402::State::Fault);
    const TelemetrySample s = step(20);
    EXPECT_EQ(s.axes[0].state, cia402::State::Fault);
    EXPECT_EQ(s.axes[0].error_code, 0x8130);  // life guard error, from the emergency
}

TEST_F(CanopenTest, ALostBusIsAFaultUntilItIsBack) {
    make();
    ASSERT_TRUE(start()) << fb->last_error();
    make_controller();
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(1000);
    bus->cut(true);
    TelemetrySample s = step(400);
    EXPECT_EQ(s.axes[0].state, cia402::State::Fault);
    EXPECT_EQ(s.axes[0].error_code, CanopenFieldbus::kDriveSilent);
    EXPECT_NE(fb->supervise().find("no frame"), std::string::npos);
    bus->cut(false);
    s = step(200);
    ctl->post({CommandType::FaultReset, 0, {}});
    s = step(200);
    EXPECT_NE(s.axes[0].error_code, CanopenFieldbus::kDriveSilent);  // the drive's own (life guard) remains to reset
}

TEST_F(CanopenTest, ARestartedDriveIsSetUpAgainBySupervise) {
    static_assert(CanopenFieldbus::kDriveRestarted == kDriveRestartedError);
    make();
    ASSERT_TRUE(start()) << fb->last_error();
    make_controller();
    step(500);
    Command sp{CommandType::SetPosition, 0, {}};
    sp.hint_rad = 0.25;
    ctl->post(sp);
    TelemetrySample s = step(5);
    ASSERT_TRUE(s.axes[0].flags & axis_flags::Homed);
    EXPECT_NEAR(s.axes[0].act_pos, 0.25, 1e-6);
    node->reboot();
    s = step(20);
    EXPECT_EQ(s.axes[0].state, cia402::State::Fault);
    EXPECT_EQ(s.axes[0].error_code, CanopenFieldbus::kDriveRestarted);
    EXPECT_FALSE(s.axes[0].flags & axis_flags::Homed);  // its counts started again: the reference is gone
    EXPECT_EQ(s.axes[0].home_offset, 0.0);
    EXPECT_EQ(node->object(0x6060, 0), 1u);  // the RAM settings are gone

    // supervise() runs on another thread while the real-time loop goes on.
    std::atomic<bool> done{false};
    std::string report;
    std::thread sup([&] {
        report = fb->supervise();
        done = true;
    });
    for (int i = 0; i < 200'000 && !done; ++i) {
        step(1);
        std::this_thread::sleep_for(std::chrono::microseconds(20));
    }
    sup.join();
    EXPECT_NE(report.find("re-run"), std::string::npos) << report;
    EXPECT_EQ(node->object(0x6060, 0), 7u);
    EXPECT_TRUE(node->operational());
    ctl->post({CommandType::FaultReset, 0, {}});
    step(100);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    s = step(1000);
    EXPECT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
}

TEST_F(CanopenTest, ServiceSdoFromAnotherThreadWhileRunning) {
    make();
    ASSERT_TRUE(start()) << fb->last_error();
    make_controller();
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(500);
    std::optional<std::uint32_t> got;
    bool wrote = false;
    std::atomic<bool> done{false};
    std::thread svc([&] {
        wrote = fb->write_sdo(0, 0x6065, 0, 71333, 4);  // following-error window
        got = fb->read_sdo(0, 0x6065, 0, 4);
        done = true;
    });
    for (int i = 0; i < 200'000 && !done; ++i) {
        step(1);
        std::this_thread::sleep_for(std::chrono::microseconds(20));
    }
    svc.join();
    EXPECT_TRUE(wrote);
    EXPECT_EQ(got, 71333u);
    EXPECT_EQ(step(1).axes[0].state, cia402::State::OperationEnabled);
}

// The drive's data logger over CAN while the axis moves (service SDOs from another thread, as
// svc drivemem does them): the samples are the drive's own positions, one per drive period.
TEST_F(CanopenTest, DataLoggerOverServiceSdoWhileMoving) {
    make();
    ASSERT_TRUE(start()) << fb->last_error();
    make_controller();
    const Profile p{0.01, 2 * kPi / 4.0};
    push_profile(p, 0.0, 8.0);
    ctl->post({CommandType::Enable, kAllAxes, {}});
    step(2000);
    constexpr std::uint16_t b = 0xC100, n = 400;
    const std::uint16_t hdr[] = {n, 1, 1, static_cast<std::uint16_t>(b + 5 + 4), 0x02C0, 0x02C1, 0x0228, 0x0229, 0};
    auto sel = [](std::uint16_t a, bool b32) {
        return static_cast<std::uint32_t>(a) << 16 | 0x84u | (b32 ? 1u : 0u);
    };
    std::vector<std::uint32_t> raw;
    std::atomic<bool> done{false};
    bool ok = true;
    std::thread svc([&] {
        auto put = [&](std::uint16_t a, std::uint16_t v) {
            ok = ok && fb->write_sdo(0, 0x2064, 0, sel(a, false), 4) && fb->write_sdo(0, 0x2065, 0, v, 4);
        };
        for (std::uint16_t k = 0; k < 9; ++k) put(static_cast<std::uint16_t>(b + k), hdr[k]);
        put(0x0365, b + 1);  // start (position-loop source)
        for (int tries = 0; tries < 10'000 && ok; ++tries) {
            ok = fb->write_sdo(0, 0x2064, 0, sel(b, false), 4);
            const auto left = fb->read_sdo(0, 0x2066, 0, 4);
            if (!left || (*left & 0xFFFF) == 0) break;
        }
        put(0x0365, 0);  // stop
        for (std::uint16_t a = hdr[3]; a < hdr[3] + 4 * n && ok; a += 2) {
            ok = fb->write_sdo(0, 0x2064, 0, sel(a, true), 4);
            const auto v = fb->read_sdo(0, 0x2066, 0, 4);
            ok = ok && v.has_value();
            if (v) raw.push_back(*v);
        }
        done = true;
    });
    for (int i = 0; i < 2'000'000 && !done; ++i) {
        const TelemetrySample s = step(1);
        ASSERT_EQ(s.axes[0].state, cia402::State::OperationEnabled);
    }
    svc.join();
    ASSERT_TRUE(ok);
    ASSERT_EQ(raw.size(), 2u * n);
    double moved = 0;
    for (std::size_t i = 1; i < n; ++i) {
        EXPECT_EQ(raw[2 * i] - raw[2 * (i - 1)], 1u) << i;  // ATIME: one sample per drive period
        moved += std::abs(static_cast<double>(static_cast<std::int32_t>(raw[2 * i + 1]) -
                                              static_cast<std::int32_t>(raw[2 * i - 1])));
    }
    EXPECT_GT(moved, 100.0);  // APOS changed while it logged: the axis was moving
}
