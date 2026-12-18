// SPDX-License-Identifier: GPL-3.0-or-later
// A bench fieldbus: some axes on the real bus, the others simulated (axes[].simulated in the
// system file), e.g. the az drive alone on EtherCAT with el simulated so the full stack runs.
// Controller axis i maps to drive i of the real bus or of the simulated one, in axis order.
// The two-member case of MultiFieldbus, with the real bus as the timing bus.
#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "maxmount/fieldbus/multi_fieldbus.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"

namespace maxmount {

class HybridFieldbus final : public MultiFieldbus {
public:
    // simulated[i]: axis i is on `sim` (else on `real`). real must have as many drives as there
    // are false entries, sim as many as there are true ones.
    HybridFieldbus(std::unique_ptr<Fieldbus> real, std::unique_ptr<sim::SimFieldbus> sim, std::vector<bool> simulated);

    std::string_view name() const override { return "hybrid"; }
    // The real bus's report only (the simulated drives never leave OP).
    std::string supervise() override { return member(0).supervise(); }

    // The simulated bus and axis i's drive index on it (nullopt: axis i is real).
    sim::SimFieldbus& sim() { return *sim_; }
    std::optional<std::size_t> sim_index(std::size_t drive) const;

private:
    sim::SimFieldbus* sim_;  // owned by the base (member 1)
    std::vector<bool> simulated_;
};

}  // namespace maxmount
