// SPDX-License-Identifier: GPL-3.0-or-later
// Saves each homed axis's position to a small file, so homing on a reference mark that repeats
// every revolution can pick the right turn at the next start (HomingConfig.flag = false): the
// axis position at power-off, held there by the brake, is the hint.
#pragma once

#include <cmath>
#include <map>
#include <optional>
#include <string>

#include "maxmount/common/time.hpp"

namespace maxmount::config {

class PositionStore {
public:
    // Files <dir>/<system>-<axis>-position.yaml. An empty dir: the default state directory
    // ($XDG_STATE_HOME/maxmount, else ~/.local/state/maxmount).
    PositionStore(std::string dir, std::string system);
    ~PositionStore();  // writes what is pending
    PositionStore(const PositionStore&) = delete;
    PositionStore& operator=(const PositionStore&) = delete;

    std::optional<double> load(const std::string& axis) const;  // rad
    // One telemetry sample's position of a homed axis (others are ignored: their frame is not
    // trusted). Written when it has changed, at once if at rest, else at most once a second.
    // Returns false if a write failed.
    bool update(const std::string& axis, double pos_rad, bool homed, bool moving, nanos now);
    bool flush();
    std::string path(const std::string& axis) const;

private:
    struct Entry {
        double saved = std::nan("");
        double pending = std::nan("");
        nanos last_write = 0;
        bool dirty = false;
    };
    bool write(const std::string& axis, Entry& e, nanos now);

    std::string dir_;
    std::string system_;
    std::map<std::string, Entry> entries_;
};

}  // namespace maxmount::config
