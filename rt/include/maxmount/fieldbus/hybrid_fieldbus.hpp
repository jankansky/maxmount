// SPDX-License-Identifier: GPL-3.0-or-later
// A bench fieldbus: some axes on the real bus, the others simulated (axes[].simulated in the
// system file), e.g. the az drive alone on EtherCAT with el simulated so the full stack runs.
// Controller axis i maps to drive i of the real bus or of the simulated one, in axis order.
#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "maxmount/fieldbus/fieldbus.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"

namespace maxmount {

class HybridFieldbus final : public Fieldbus {
public:
    // simulated[i]: axis i is on `sim` (else on `real`). real must have as many drives as there
    // are false entries, sim as many as there are true ones.
    HybridFieldbus(std::unique_ptr<Fieldbus> real, std::unique_ptr<sim::SimFieldbus> sim, std::vector<bool> simulated);

    bool start() override;
    void stop() override;
    std::size_t drive_count() const override { return map_.size(); }
    // The real bus decides whether the cycle's inputs are fresh; the simulated drives always are.
    bool receive() override;
    bool send() override;
    const Cia402Inputs& inputs(std::size_t drive) const override;
    Cia402Outputs& outputs(std::size_t drive) override;
    FieldbusStats stats() const override { return real_->stats(); }
    std::string_view name() const override { return "hybrid"; }
    std::string supervise() override { return real_->supervise(); }
    nanos cycle_correction_ns() const override { return real_->cycle_correction_ns(); }
    std::optional<std::uint32_t> read_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex,
                                          std::size_t bytes) override;
    bool write_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex, std::uint32_t value,
                   std::size_t bytes) override;

    // The simulated bus and axis i's drive index on it (nullopt: axis i is real).
    sim::SimFieldbus& sim() { return *sim_; }
    std::optional<std::size_t> sim_index(std::size_t drive) const;

private:
    struct Slot {
        bool simulated;
        std::size_t index;  // on its bus
    };
    Fieldbus& bus(std::size_t drive) { return map_[drive].simulated ? static_cast<Fieldbus&>(*sim_) : *real_; }
    const Fieldbus& bus(std::size_t drive) const {
        return map_[drive].simulated ? static_cast<const Fieldbus&>(*sim_) : *real_;
    }

    std::unique_ptr<Fieldbus> real_;
    std::unique_ptr<sim::SimFieldbus> sim_;
    std::vector<Slot> map_;
};

}  // namespace maxmount
