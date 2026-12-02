// SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>

#include <cstring>

#include "maxmount/sim/sim_memory.hpp"

using namespace maxmount::sim;

namespace {
std::uint32_t bits(float f) {
    std::uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}
float to_float(std::uint32_t u) {
    float f;
    std::memcpy(&f, &u, 4);
    return f;
}
// 0x2064: address, no auto-increment, data memory, 16 or 32 bits.
std::uint32_t cfg(std::uint16_t addr, bool b32, bool inc = false) {
    return static_cast<std::uint32_t>(addr) << 16 | (inc ? 0 : 0x80) | 0x04 | (b32 ? 1 : 0);
}
}  // namespace

TEST(SimDriveMemory, FiltersAndGainsAsOnTheIpos) {
    SimServoUpdate base;
    base.kp_pos = 12;
    base.kv = 34;
    base.ki_speed = 12;
    base.n_filters = 2;
    base.filters[0] = biquad_notch(211, 0.95, 1000);
    base.filters[1] = biquad_lowpass(400, 0.707, 1000);
    SimDriveMemory m(base);
    bool changed = false;

    ASSERT_TRUE(m.write_sdo(0x2064, 0, cfg(SimDriveMemory::kBqCount, false), 4, changed));
    EXPECT_EQ(*m.read_sdo(0x2066, 0, 4), 2u);
    // Filter 1: A1 A2 B0 B1 B2, read with auto-increment.
    ASSERT_TRUE(m.write_sdo(0x2064, 0, cfg(SimDriveMemory::kBqBase, true, true), 4, changed));
    const float a1 = to_float(*m.read_sdo(0x2066, 0, 4));
    const float a2 = to_float(*m.read_sdo(0x2066, 0, 4));
    const float b0 = to_float(*m.read_sdo(0x2066, 0, 4));
    EXPECT_FLOAT_EQ(a1, static_cast<float>(base.filters[0].a1));
    EXPECT_FLOAT_EQ(a2, static_cast<float>(base.filters[0].a2));
    EXPECT_FLOAT_EQ(b0, static_cast<float>(base.filters[0].b0));
    EXPECT_EQ(*m.read_sdo(0x2064, 0, 4) >> 16, SimDriveMemory::kBqBase + 6u);

    // Notch 1 to passthrough, speed gain halved.
    const std::uint16_t a = SimDriveMemory::kBqBase;
    const std::pair<std::uint16_t, float> w[] = {{a + 4, 1.f}, {a + 6, 0.f}, {a + 8, 0.f}, {a + 0, 0.f}, {a + 2, 0.f}};
    for (const auto& [addr, v] : w) {
        ASSERT_TRUE(m.write_sdo(0x2064, 0, cfg(addr, true), 4, changed));
        ASSERT_TRUE(m.write_sdo(0x2065, 0, bits(v), 4, changed));
        EXPECT_TRUE(changed);
    }
    ASSERT_TRUE(m.write_sdo(0x2064, 0, cfg(SimDriveMemory::kKPS, false), 4, changed));
    ASSERT_TRUE(m.write_sdo(0x2065, 0, 0x2000, 4, changed));
    ASSERT_TRUE(m.write_sdo(0x2064, 0, cfg(SimDriveMemory::kKIS, false), 4, changed));
    ASSERT_TRUE(m.write_sdo(0x2065, 0, 0x2000, 4, changed));
    const SimServoUpdate u = m.servo();
    EXPECT_EQ(u.n_filters, 2);
    EXPECT_DOUBLE_EQ(u.filters[0].b0, 1.0);
    EXPECT_DOUBLE_EQ(u.filters[0].a1, 0.0);
    EXPECT_NEAR(u.filters[1].b0, base.filters[1].b0, 1e-7);
    EXPECT_DOUBLE_EQ(u.kv, 17.0);
    EXPECT_DOUBLE_EQ(u.ki_speed, 12.0);  // the PI's corner stays where it was
    EXPECT_DOUBLE_EQ(u.kp_pos, 12.0);

    // Only data memory; the simulator has no EEPROM.
    ASSERT_TRUE(m.write_sdo(0x2064, 0, (SimDriveMemory::kKPS << 16) | 0x88, 4, changed));
    EXPECT_FALSE(m.write_sdo(0x2065, 0, 1, 4, changed));
    EXPECT_FALSE(m.read_sdo(0x2066, 0, 4).has_value());

    m.rebase(base);
    EXPECT_EQ(m.word(SimDriveMemory::kKPS), 0x4000);
    EXPECT_NEAR(m.servo().filters[0].a1, base.filters[0].a1, 1e-7);
}
