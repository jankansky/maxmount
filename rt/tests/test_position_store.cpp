// SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>

#include <filesystem>

#include "maxmount/config/position_store.hpp"

using maxmount::config::PositionStore;

namespace {
constexpr long long kS = 1'000'000'000;

std::string temp_dir(const char* name) {
    const auto d = std::filesystem::temp_directory_path() / name;
    std::filesystem::remove_all(d);
    return d.string();
}
}  // namespace

TEST(PositionStore, KeepsTheLastHomedPosition) {
    const std::string dir = temp_dir("maxmount_position_store_a");
    {
        PositionStore s(dir, "bench");
        EXPECT_FALSE(s.load("az"));
        EXPECT_TRUE(s.update("az", 1.0, false, false, 1 * kS));  // not homed: not saved
        EXPECT_FALSE(s.load("az"));
        EXPECT_TRUE(s.update("az", 1.25, true, false, 2 * kS));  // at rest: saved at once
        ASSERT_TRUE(s.load("az"));
        EXPECT_NEAR(*s.load("az"), 1.25, 1e-9);
        EXPECT_TRUE(s.update("az", 1.30, true, true, 2 * kS + kS / 2));  // moving: at most once a second
        EXPECT_NEAR(*s.load("az"), 1.25, 1e-9);
        EXPECT_TRUE(s.update("az", 1.35, true, true, 3 * kS + kS / 2));
        EXPECT_NEAR(*s.load("az"), 1.35, 1e-9);
        EXPECT_TRUE(s.update("az", 1.40, true, true, 3 * kS + kS / 2 + 1));  // pending ...
    }
    PositionStore again(dir, "bench");  // ... and written on the way out
    ASSERT_TRUE(again.load("az"));
    EXPECT_NEAR(*again.load("az"), 1.40, 1e-9);
    EXPECT_FALSE(again.load("el"));
    EXPECT_FALSE(PositionStore(dir, "other").load("az"));  // per system
    std::filesystem::remove_all(dir);
}
