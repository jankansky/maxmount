// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/config/position_store.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <system_error>

namespace maxmount::config {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMinChange = 1e-5;  // rad, 2 arcsec
constexpr nanos kWhileMoving = 1'000'000'000;

std::string default_dir() {
    if (const char* x = std::getenv("XDG_STATE_HOME"); x && *x) return std::string(x) + "/maxmount";
    if (const char* h = std::getenv("HOME"); h && *h) return std::string(h) + "/.local/state/maxmount";
    return ".";
}
}  // namespace

PositionStore::PositionStore(std::string dir, std::string system)
    : dir_(dir.empty() ? default_dir() : std::move(dir)), system_(system.empty() ? "system" : std::move(system)) {}

PositionStore::~PositionStore() { flush(); }

std::string PositionStore::path(const std::string& axis) const {
    return dir_ + "/" + system_ + "-" + axis + "-position.yaml";
}

std::optional<double> PositionStore::load(const std::string& axis) const {
    try {
        const YAML::Node n = YAML::LoadFile(path(axis));
        if (!n["position_deg"]) return std::nullopt;
        const double deg = n["position_deg"].as<double>();
        if (!std::isfinite(deg)) return std::nullopt;
        return deg * kPi / 180.0;
    } catch (const std::exception&) {
        return std::nullopt;  // none saved, or unreadable
    }
}

bool PositionStore::update(const std::string& axis, double pos_rad, bool homed, bool moving, nanos now) {
    if (!homed || !std::isfinite(pos_rad)) return true;
    Entry& e = entries_[axis];
    e.pending = pos_rad;
    if (!(std::abs(pos_rad - e.saved) <= kMinChange)) e.dirty = true;  // also when nothing is saved yet
    if (!e.dirty) return true;
    if (moving && now - e.last_write < kWhileMoving) return true;
    return write(axis, e, now);
}

bool PositionStore::flush() {
    bool ok = true;
    for (auto& [axis, e] : entries_) {
        if (e.dirty) ok = write(axis, e, e.last_write) && ok;
    }
    return ok;
}

bool PositionStore::write(const std::string& axis, Entry& e, nanos now) {
    std::error_code ec;
    std::filesystem::create_directories(dir_, ec);
    const std::string p = path(axis);
    const std::string tmp = p + ".tmp";
    {
        std::ofstream f(tmp, std::ios::trunc);
        if (!f) return false;
        char buf[160];
        std::snprintf(buf, sizeof buf,
                      "# mount-rt: last position of a homed axis (the hint for homing on its reference mark)\n"
                      "axis: %s\nposition_deg: %.9f\nt_ns: %lld\n",
                      axis.c_str(), e.pending * 180.0 / kPi, static_cast<long long>(now));
        f << buf;
        f.flush();
        if (!f) return false;
    }
    std::filesystem::rename(tmp, p, ec);  // atomic: a power cut leaves the old file or the new one
    if (ec) return false;
    e.saved = e.pending;
    e.last_write = now;
    e.dirty = false;
    return true;
}

}  // namespace maxmount::config
