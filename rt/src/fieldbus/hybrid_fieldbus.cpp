// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/fieldbus/hybrid_fieldbus.hpp"

#include <stdexcept>

namespace maxmount {

HybridFieldbus::HybridFieldbus(std::unique_ptr<Fieldbus> real, std::unique_ptr<sim::SimFieldbus> sim,
                               std::vector<bool> simulated)
    : real_(std::move(real)), sim_(std::move(sim)) {
    if (!real_ || !sim_) throw std::invalid_argument("HybridFieldbus: needs a real and a simulated bus");
    std::size_t nr = 0, ns = 0;
    for (const bool s : simulated) map_.push_back({s, s ? ns++ : nr++});
    if (nr != real_->drive_count() || ns != sim_->drive_count()) {
        throw std::invalid_argument("HybridFieldbus: drive counts do not match the axis map");
    }
}

bool HybridFieldbus::start() { return real_->start() && sim_->start(); }

void HybridFieldbus::stop() {
    sim_->stop();
    real_->stop();
}

bool HybridFieldbus::receive() {
    sim_->receive();
    return real_->receive();
}

bool HybridFieldbus::send() {
    sim_->send();
    return real_->send();
}

const Cia402Inputs& HybridFieldbus::inputs(std::size_t drive) const { return bus(drive).inputs(map_[drive].index); }

Cia402Outputs& HybridFieldbus::outputs(std::size_t drive) { return bus(drive).outputs(map_[drive].index); }

std::optional<std::uint32_t> HybridFieldbus::read_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex,
                                                      std::size_t bytes) {
    return bus(drive).read_sdo(map_[drive].index, index, subindex, bytes);
}

bool HybridFieldbus::write_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex, std::uint32_t value,
                               std::size_t bytes) {
    return bus(drive).write_sdo(map_[drive].index, index, subindex, value, bytes);
}

std::optional<std::size_t> HybridFieldbus::sim_index(std::size_t drive) const {
    if (drive >= map_.size() || !map_[drive].simulated) return std::nullopt;
    return map_[drive].index;
}

}  // namespace maxmount
