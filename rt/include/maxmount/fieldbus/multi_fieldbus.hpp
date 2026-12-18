// SPDX-License-Identifier: GPL-3.0-or-later
// Several buses behind one Fieldbus: e.g. az on EtherCAT (SOEM, CSP) and el on CAN (CANopen,
// PVT), with simulated axes beside either. Controller axis i maps to (member bus, drive) in the
// order given. One member is the timing bus: its distributed clock phase-locks the loop and its
// frame counters head the statistics.
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "maxmount/fieldbus/fieldbus.hpp"

namespace maxmount {

class MultiFieldbus : public Fieldbus {
public:
    struct Slot {
        std::size_t bus;    // index into the member list
        std::size_t drive;  // drive index on that bus
    };

    // Every drive of every member must appear exactly once in map.
    MultiFieldbus(std::vector<std::unique_ptr<Fieldbus>> members, std::vector<Slot> map, std::size_t timing_bus = 0);

    bool start() override;
    void stop() override;
    std::size_t drive_count() const override { return map_.size(); }
    // False if any member could not refresh its inputs this cycle.
    bool receive() override;
    bool send() override;
    const Cia402Inputs& inputs(std::size_t drive) const override;
    Cia402Outputs& outputs(std::size_t drive) override;
    // The timing bus's counters, with lost frames and working-counter errors summed over all.
    FieldbusStats stats() const override;
    DriveCaps caps(std::size_t drive) const override;
    std::string_view name() const override { return "multi"; }
    nanos cycle_correction_ns() const override { return members_[timing_]->cycle_correction_ns(); }
    std::optional<std::uint32_t> read_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex,
                                          std::size_t bytes) override;
    bool write_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex, std::uint32_t value,
                   std::size_t bytes) override;
    // Each member's report, prefixed with its name; empty when all are well.
    std::string supervise() override;

    std::size_t member_count() const { return members_.size(); }
    Fieldbus& member(std::size_t i) { return *members_.at(i); }
    const Slot& slot(std::size_t drive) const { return map_.at(drive); }

private:
    Fieldbus& bus(std::size_t drive) { return *members_[map_[drive].bus]; }
    const Fieldbus& bus(std::size_t drive) const { return *members_[map_[drive].bus]; }

    std::vector<std::unique_ptr<Fieldbus>> members_;
    std::vector<Slot> map_;
    std::size_t timing_;
};

}  // namespace maxmount
