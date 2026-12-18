// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/fieldbus/multi_fieldbus.hpp"

#include <stdexcept>

namespace maxmount {

MultiFieldbus::MultiFieldbus(std::vector<std::unique_ptr<Fieldbus>> members, std::vector<Slot> map,
                             std::size_t timing_bus)
    : members_(std::move(members)), map_(std::move(map)), timing_(timing_bus) {
    if (members_.empty()) throw std::invalid_argument("MultiFieldbus: no member buses");
    if (timing_ >= members_.size()) throw std::invalid_argument("MultiFieldbus: no such timing bus");
    std::vector<std::vector<bool>> used(members_.size());
    for (std::size_t b = 0; b < members_.size(); ++b) {
        if (!members_[b]) throw std::invalid_argument("MultiFieldbus: null member bus");
        used[b].assign(members_[b]->drive_count(), false);
    }
    for (const Slot& s : map_) {
        if (s.bus >= members_.size() || s.drive >= used[s.bus].size() || used[s.bus][s.drive]) {
            throw std::invalid_argument("MultiFieldbus: the axis map does not match the buses' drives");
        }
        used[s.bus][s.drive] = true;
    }
    for (const auto& u : used) {
        for (const bool b : u) {
            if (!b) throw std::invalid_argument("MultiFieldbus: a drive is not mapped to any axis");
        }
    }
}

bool MultiFieldbus::start() {
    for (auto& m : members_) {
        if (!m->start()) return false;
    }
    return true;
}

void MultiFieldbus::stop() {
    for (auto it = members_.rbegin(); it != members_.rend(); ++it) (*it)->stop();
}

bool MultiFieldbus::receive() {
    bool fresh = true;
    for (auto& m : members_) fresh = m->receive() && fresh;  // every member, even after a stale one
    return fresh;
}

bool MultiFieldbus::send() {
    bool ok = true;
    for (auto& m : members_) ok = m->send() && ok;
    return ok;
}

const Cia402Inputs& MultiFieldbus::inputs(std::size_t drive) const { return bus(drive).inputs(map_[drive].drive); }

Cia402Outputs& MultiFieldbus::outputs(std::size_t drive) { return bus(drive).outputs(map_[drive].drive); }

FieldbusStats MultiFieldbus::stats() const {
    FieldbusStats s = members_[timing_]->stats();
    for (std::size_t b = 0; b < members_.size(); ++b) {
        if (b == timing_) continue;
        const FieldbusStats o = members_[b]->stats();
        s.lost_frames += o.lost_frames;
        s.working_counter_errors += o.working_counter_errors;
    }
    return s;
}

DriveCaps MultiFieldbus::caps(std::size_t drive) const { return bus(drive).caps(map_[drive].drive); }

std::optional<std::uint32_t> MultiFieldbus::read_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex,
                                                     std::size_t bytes) {
    return bus(drive).read_sdo(map_[drive].drive, index, subindex, bytes);
}

bool MultiFieldbus::write_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex, std::uint32_t value,
                              std::size_t bytes) {
    return bus(drive).write_sdo(map_[drive].drive, index, subindex, value, bytes);
}

std::string MultiFieldbus::supervise() {
    std::string out;
    for (auto& m : members_) {
        const std::string r = m->supervise();
        if (r.empty()) continue;
        if (!out.empty()) out += "; ";
        out += std::string(m->name()) + ": " + r;
    }
    return out;
}

}  // namespace maxmount
