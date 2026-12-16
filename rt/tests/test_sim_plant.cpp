// SPDX-License-Identifier: GPL-3.0-or-later
// The simulated plant's bearing friction (Dahl): a spring of stiffness sigma for small motions,
// the Coulomb level Fc when sliding.
#include <gtest/gtest.h>

#include <cmath>

#include "maxmount/sim/sim_plant.hpp"

using namespace maxmount::sim;

namespace {
constexpr double kDt = 0.001;

SimPlantParams az(double fc) {
    SimPlantParams p;
    p.inertia = 0.5;
    p.kp_pos = 12;
    p.kv = 34;
    p.ki_speed = 12;
    p.accel_ff = 0;
    p.torque_limit = 7;
    p.rated_torque = 1;
    p.counts_per_rad = 1e6;
    p.friction_coulomb = fc;
    p.friction_stiffness = 1e5;
    return p;
}
}  // namespace

TEST(SimPlantFriction, SlidesAtTheCoulombLevel) {
    for (double v : {0.05, -0.05}) {  // rad/s, ~3 deg/s
        SimPlant s(az(0.37), kDt);
        s.reset(0);
        double t = 0;
        for (int k = 1; k <= 3000; ++k) s.servo(v * k * kDt * 1e6);
        for (int k = 3001; k <= 4000; ++k) {
            s.servo(v * k * kDt * 1e6);
            t += s.torque();
        }
        EXPECT_NEAR(t / 1000, std::copysign(0.37, v), 0.01) << v;
        EXPECT_NEAR(s.friction(), std::copysign(0.37, v), 1e-3) << v;
    }
}

TEST(SimPlantFriction, IsASpringBeforeItSlides) {
    // Holding, a small step: the friction takes the torque as a spring (deflection << Fc /
    // sigma = 3.7 urad) and the axis settles without slipping. Without friction the integral
    // has to do it.
    SimPlant s(az(0.37), kDt);
    s.reset(0);
    for (int k = 0; k < 2000; ++k) s.servo(0.5);  // 0.5 urad = 0.1"
    EXPECT_NEAR(s.friction(), s.torque(), 1e-3);
    EXPECT_LT(std::abs(s.friction()), 0.37 * 0.5);
}

TEST(SimPlantFriction, OffByDefault) {
    SimPlant s(az(0.0), kDt);
    s.reset(0);
    for (int k = 1; k <= 2000; ++k) s.servo(0.05 * k * kDt * 1e6);
    EXPECT_EQ(s.friction(), 0.0);
}
