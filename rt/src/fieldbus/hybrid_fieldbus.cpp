// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/fieldbus/hybrid_fieldbus.hpp"

#include <stdexcept>

namespace maxmount {

namespace {
std::vector<std::unique_ptr<Fieldbus>> pair(std::unique_ptr<Fieldbus> real, std::unique_ptr<sim::SimFieldbus> sim) {
    if (!real || !sim) throw std::invalid_argument("HybridFieldbus: needs a real and a simulated bus");
    std::vector<std::unique_ptr<Fieldbus>> v;
    v.push_back(std::move(real));
    v.push_back(std::move(sim));
    return v;
}

std::vector<MultiFieldbus::Slot> slots(const std::vector<bool>& simulated) {
    std::vector<MultiFieldbus::Slot> map;
    std::size_t nr = 0, ns = 0;
    for (const bool s : simulated) map.push_back({s ? 1u : 0u, s ? ns++ : nr++});
    return map;
}
}  // namespace

HybridFieldbus::HybridFieldbus(std::unique_ptr<Fieldbus> real, std::unique_ptr<sim::SimFieldbus> sim,
                               std::vector<bool> simulated)
    : MultiFieldbus(pair(std::move(real), std::move(sim)), slots(simulated), 0),
      sim_(static_cast<sim::SimFieldbus*>(&member(1))),  // pair() put the simulated bus second
      simulated_(std::move(simulated)) {}

std::optional<std::size_t> HybridFieldbus::sim_index(std::size_t drive) const {
    if (drive >= simulated_.size() || !simulated_[drive]) return std::nullopt;
    return slot(drive).drive;
}

}  // namespace maxmount
