// SPDX-License-Identifier: GPL-3.0-or-later
// System identification support: the multisine generator, the simulated plant and filters, and
// the controller's Excite command.
#include <gtest/gtest.h>

#include <cmath>
#include <complex>
#include <memory>
#include <vector>

#include "maxmount/core/controller.hpp"
#include "maxmount/core/excitation.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"
#include "maxmount/sim/sim_plant.hpp"

using namespace maxmount;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.001;

// DFT of x at harmonic k of a period of n samples.
std::complex<double> bin(const std::vector<double>& x, std::size_t start, std::size_t n, int k) {
    std::complex<double> s = 0.0;
    for (std::size_t i = 0; i < n; ++i) s += x[start + i] * std::polar(1.0, -2 * kPi * k * static_cast<double>(i) / n);
    return s / static_cast<double>(n);
}
}  // namespace

TEST(Multisine, PeriodicBandLimitedAndFinite) {
    Multisine m;
    ExcitationSpec spec{1e-4, 2.0, 200.0, 1000, 3};
    ASSERT_TRUE(m.start(spec, kDt));
    EXPECT_GT(m.tones(), 100);
    std::vector<double> x;
    while (m.running()) x.push_back(m.next());
    ASSERT_EQ(x.size(), 1000u * 5);
    // Steady periods (1..3) repeat exactly.
    for (std::size_t i = 0; i < 1000; ++i) EXPECT_NEAR(x[1000 + i], x[3000 + i], 1e-12);
    // RMS about amplitude / 2, peak not far above the amplitude.
    double ss = 0, peak = 0;
    for (std::size_t i = 1000; i < 4000; ++i) {
        ss += x[i] * x[i];
        peak = std::max(peak, std::abs(x[i]));
    }
    EXPECT_NEAR(std::sqrt(ss / 3000), 0.5e-4, 0.05e-4);
    EXPECT_LT(peak, 1.3e-4);
    // Energy only at the excited harmonics (2 Hz .. 200 Hz at 1 Hz resolution).
    EXPECT_GT(std::abs(bin(x, 1000, 1000, 50)), 1e-6);
    EXPECT_LT(std::abs(bin(x, 1000, 1000, 1)), 1e-12);
    EXPECT_LT(std::abs(bin(x, 1000, 1000, 300)), 1e-12);
    // Fades in from zero and back out to zero.
    EXPECT_LT(std::abs(x[0]), 1e-12);
    EXPECT_LT(std::abs(x.back()), 1e-6);
    EXPECT_EQ(m.next(), 0.0);
}

TEST(Multisine, LogSpacedWhenManyHarmonics) {
    Multisine m;
    ASSERT_TRUE(m.start({1e-4, 0.5, 450.0, 4000, 2}, kDt));
    EXPECT_EQ(m.tones(), Multisine::kMaxTones);
    for (int i = 1; i < m.tones(); ++i) EXPECT_GT(m.harmonic(i), m.harmonic(i - 1));
    EXPECT_FALSE(m.start({1e-4, 600.0, 700.0, 1000, 2}, kDt));  // above Nyquist
}

TEST(SimPlant, NotchMatchesTheIposCoefficients) {
    // hardware/easymotion/can-f514i/maxmount_az_notched: 211 Hz, Q 0.95 at the 1 kHz slow loop.
    const sim::Biquad b = sim::biquad_notch(211.0, 0.95, 1000.0);
    EXPECT_NEAR(b.a1, -0.32120, 1e-5);
    EXPECT_NEAR(b.a2, 0.32398, 1e-5);
    EXPECT_NEAR(b.b0, 0.66199, 1e-5);
    EXPECT_NEAR(b.b1, b.a1, 1e-12);
    EXPECT_NEAR(b.b2, b.b0, 1e-12);
}

TEST(SimPlant, TwoMassModeAndHold) {
    sim::SimPlantParams p;
    // Load antiresonance 40 Hz, resonance 40 x sqrt(11) = 133 Hz.
    sim::add_two_mass(p, 0.025, 0.25, 15791.0, 0.03);
    ASSERT_EQ(p.modes.size(), 1u);
    EXPECT_NEAR(p.modes[0].freq_hz, std::sqrt(15791.0 * 0.275 / (0.025 * 0.25)) / (2 * kPi), 1e-9);
    EXPECT_NEAR(p.modes[0].motor, 10.0, 1e-9);
    p.counts_per_rad = 1e6;
    p.motor_counts_per_rad = 5e6;
    p.kp_pos = 10;
    p.kv = 6;
    p.ki_speed = 10;
    p.filters.push_back(sim::biquad_lowpass(40.0, 0.707, 1000.0));  // 80 Hz destabilises the 133 Hz mode
    sim::SimPlant plant(p, kDt);
    plant.reset(0.0);
    // A 1 mrad step settles without oscillating.
    for (int i = 0; i < 3000; ++i) plant.servo(1000.0);
    EXPECT_NEAR(plant.load_counts(), 1000.0, 1.0);
    EXPECT_NEAR(plant.motor_counts(), 5000.0, 5.0);
    double lo = 1e9, hi = -1e9;
    for (int i = 0; i < 500; ++i) {
        plant.servo(1000.0);
        lo = std::min(lo, plant.load_counts());
        hi = std::max(hi, plant.load_counts());
    }
    EXPECT_LT(hi - lo, 0.5);
}

class ExciteTest : public ::testing::Test {
protected:
    void SetUp() override {
        std::vector<AxisConfig> axes(1);
        axes[0].name = "el";
        axes[0].counts_per_rad = 1e6;
        axes[0].limits = {-3.0, 3.0, 1.0, 1.0, 0.01};
        bus = std::make_unique<sim::SimFieldbus>(1, kDt);
        sim::SimPlantParams p;
        p.inertia = 0.3;
        p.counts_per_rad = 1e6;
        p.kp_pos = 20;
        p.kv = 10;
        bus->set_plant(0, p);
        bus->start();
        ctl = std::make_unique<Controller>(*bus, axes);
    }
    TelemetrySample step(int n, std::vector<TelemetrySample>* all = nullptr) {
        TelemetrySample last{};
        for (int i = 0; i < n; ++i) {
            ctl->cycle(t, kDt);
            t += 1'000'000;
            while (auto s = ctl->poll_telemetry()) {
                last = *s;
                if (all) all->push_back(*s);
            }
        }
        return last;
    }
    std::unique_ptr<sim::SimFieldbus> bus;
    std::unique_ptr<Controller> ctl;
    nanos t = 1'800'000'000'000'000'000;
};

TEST_F(ExciteTest, RunsOnlyWhileEnabledAndEndsByItself) {
    Command e{CommandType::Excite, 0, {}, {2e-4, 2.0, 100.0, 500, 2}};
    ctl->post(e);
    TelemetrySample s = step(50);
    EXPECT_EQ(s.axes[0].flags & axis_flags::Exciting, 0);  // not enabled: ignored

    ctl->post({CommandType::Enable, 0, {}});
    step(50);
    ctl->post(e);
    std::vector<TelemetrySample> all;
    step(500 * 4 + 20, &all);
    int exciting = 0;
    double peak = 0;
    for (const auto& x : all) {
        if (x.axes[0].flags & axis_flags::Exciting) ++exciting;
        peak = std::max(peak, std::abs(x.axes[0].excitation));
        // The excitation is part of the command, and the plant follows it (torque reported).
    }
    EXPECT_EQ(exciting, 500 * 4);
    EXPECT_GT(peak, 1e-4);
    EXPECT_EQ(all.back().axes[0].excitation, 0.0);
    EXPECT_NE(all[1000].axes[0].torque_actual, 0);

    // Disabling ends a running excitation.
    ctl->post(e);
    step(100);
    ctl->post({CommandType::Disable, 0, {}});
    s = step(5);
    EXPECT_EQ(s.axes[0].flags & axis_flags::Exciting, 0);
}

TEST_F(ExciteTest, StopExcitation) {
    ctl->post({CommandType::Enable, 0, {}});
    step(50);
    ctl->post({CommandType::Excite, 0, {}, {2e-4, 2.0, 100.0, 500, 10}});
    EXPECT_NE(step(100).axes[0].flags & axis_flags::Exciting, 0);
    ctl->post({CommandType::StopExcitation, kAllAxes, {}});
    EXPECT_EQ(step(2).axes[0].flags & axis_flags::Exciting, 0);
}

TEST(SimPlant, ServoUpdateIsTakenUpOnTheNextCycle) {
    sim::SimPlantParams p;
    p.inertia = 0.3;
    p.counts_per_rad = 1e6;
    p.kp_pos = 20;
    p.kv = 10;
    sim::SimPlant plant(p, kDt);
    plant.reset(0.0);
    sim::SimServoUpdate u;
    u.kp_pos = 5;
    u.kv = 2;
    u.ki_speed = 3;
    u.accel_ff = 0.5;
    u.speed_on_load = true;
    u.n_filters = 2;
    u.filters[0] = sim::biquad_notch(100, 1, 1000);
    u.filters[1] = sim::biquad_lowpass(200, 0.7, 1000);
    ASSERT_TRUE(plant.request_servo(u));
    EXPECT_FALSE(plant.request_servo(u));  // the first one has not been taken yet
    plant.servo(0.0);
    EXPECT_EQ(plant.params().kp_pos, 5);
    EXPECT_EQ(plant.params().kv, 2);
    EXPECT_NEAR(plant.params().accel_ff, 0.5 / 0.3, 1e-12);  // absolute in the update
    EXPECT_EQ(plant.params().filters.size(), 2u);
    EXPECT_TRUE(plant.params().speed_on_load);
    EXPECT_NEAR(plant.params().filters[0].a1, sim::biquad_notch(100, 1, 1000).a1, 1e-15);
    EXPECT_TRUE(plant.request_servo(u));
}
