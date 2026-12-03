// SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>

#include "maxmount/fieldbus/hybrid_fieldbus.hpp"

using namespace maxmount;

namespace {
// A SimFieldbus stands in for the real bus; its drives are told apart by their positions.
struct Bench {
    sim::SimFieldbus* real;
    sim::SimFieldbus* sim;
    std::unique_ptr<HybridFieldbus> bus;
};

Bench make(std::vector<bool> simulated) {
    std::size_t ns = 0;
    for (bool s : simulated) ns += s;
    auto real = std::make_unique<sim::SimFieldbus>(simulated.size() - ns, 0.001);
    auto sim = std::make_unique<sim::SimFieldbus>(ns, 0.001);
    Bench b{real.get(), sim.get(), nullptr};
    b.bus = std::make_unique<HybridFieldbus>(std::move(real), std::move(sim), simulated);
    return b;
}
}  // namespace

TEST(HybridFieldbus, MapsAxesToTheirBusInOrder) {
    Bench b = make({false, true, false});
    ASSERT_TRUE(b.bus->start());
    EXPECT_EQ(b.bus->drive_count(), 3u);
    EXPECT_EQ(b.real->drive_count(), 2u);
    EXPECT_EQ(b.sim->drive_count(), 1u);

    b.bus->outputs(0).target_position = 100;
    b.bus->outputs(1).target_position = 200;
    b.bus->outputs(2).target_position = 300;
    EXPECT_EQ(b.real->outputs(0).target_position, 100);
    EXPECT_EQ(b.sim->outputs(0).target_position, 200);
    EXPECT_EQ(b.real->outputs(1).target_position, 300);
    EXPECT_EQ(&b.bus->inputs(1), &b.sim->inputs(0));
    EXPECT_EQ(&b.bus->inputs(2), &b.real->inputs(1));

    EXPECT_FALSE(b.bus->sim_index(0));
    EXPECT_EQ(b.bus->sim_index(1), 0u);
    EXPECT_FALSE(b.bus->sim_index(7));

    EXPECT_TRUE(b.bus->receive());
    EXPECT_TRUE(b.bus->send());
    EXPECT_EQ(b.bus->stats().cycles, b.real->stats().cycles);
    b.bus->stop();
    EXPECT_FALSE(b.bus->receive());  // the real bus decides
}

TEST(HybridFieldbus, RejectsAMismatchedMap) {
    EXPECT_THROW(HybridFieldbus(std::make_unique<sim::SimFieldbus>(2, 0.001), std::make_unique<sim::SimFieldbus>(1, 0.001),
                                std::vector<bool>{false, true}),
                 std::invalid_argument);
}
