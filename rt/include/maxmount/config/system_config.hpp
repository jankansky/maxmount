// SPDX-License-Identifier: GPL-3.0-or-later
// Complete system configuration (config/systems/<name>/system.yaml): fieldbus, real-time
// settings and, per axis, its drive descriptor, bus position, scaling and limits.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "maxmount/axis/axis.hpp"
#include "maxmount/common/time.hpp"
#include "maxmount/fieldbus/drive_descriptor.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"
#include "maxmount/sim/sim_plant.hpp"

namespace maxmount::config {

struct AxisEntry {
    AxisConfig axis;              // scaling (counts per radian, sign = direction) and limits
    std::string drive;            // descriptor name, config/drives/<drive>.yaml
    int bus_position = 0;         // 0-based position on the EtherCAT segment
    // The bus the axis's drive is on: "soem" (EtherCAT), "canopen" or "sim". Default: the
    // fieldbus backend. A canopen axis has a node id and a canopen_pvt drive descriptor.
    std::string bus;
    int node = 0;
    // `simulated: true` (soem backend): the axis runs on a simulated drive while the others are
    // on the bus, e.g. a bench with one drive connected. Always true with the sim backend.
    bool simulated = false;
    DriveDescriptor descriptor;
    bool scaled = false;          // false while counts_per_rev is unknown (axis not commissioned)
    double counts_per_rev = 0.0;  // as configured (unsigned); 0 when unknown
    // Optional `sim:` section: the simulated axis mechanics and drive servo (simulator only).
    bool has_sim = false;
    sim::SimPlantParams sim;
    // From sim.home_flag_deg / sim.index_every_deg (and the homing section): the simulated
    // flag and reference mark, in drive counts.
    sim::SimSensorParams sim_sensors;
    // Optional `sim.streaming` (sim backend): the axis's simulated drive is fed PVT points over
    // a simulated CAN link, as el on the MY-CAN-STO, instead of cyclic set points.
    bool sim_streaming = false;
    double sim_stream_ppm = 0.0;           // drive clock rate error
    double sim_stream_latency_min_s = 150e-6;
    double sim_stream_latency_max_s = 2e-3;
};

// Optional `zenoh:` section. Without it mount-rt runs without the Zenoh bridge.
struct ZenohConfig {
    bool enabled = false;
    std::string site = "default";       // keys live under maxmount/<site>/
    std::string config_file;            // optional Zenoh JSON5 config; overrides the fields below
    std::string mode = "peer";          // peer, client or router
    std::vector<std::string> connect;   // e.g. tcp/192.168.1.10:7447
    std::vector<std::string> listen;
    bool multicast_scouting = true;
    bool publish_raw = true;            // every-cycle telemetry on mount/telemetry/raw
};

// Sun keep-out zone in mount-rt (docs/design.md, "Safety and autonomy"): `sun_keepout:` switches
// it (on unless `enabled: false`), the radius is tracking.sun_min_sep_deg (the value mount-svc
// plans with), the site comes from `site:`.
struct SunKeepoutSettings {
    bool enabled = true;
    double radius = 30.0 * 3.14159265358979323846 / 180.0;  // rad
    bool has_site = false;        // site.latitude_deg / site.longitude_deg
    double latitude = 0.0;        // rad
    double longitude = 0.0;       // rad, east positive
    // site.source: gpsd: the position mount-svc caches from the GNSS receiver (gnss.py), read
    // from gnss_cache (sun_keepout.site_file; empty = default_gnss_cache_path()).
    bool site_from_gnss = false;
    std::string gnss_cache;
};

struct SystemConfig {
    std::string name;
    std::string kinematics;       // e.g. altaz_over_the_top; empty if not given
    SunKeepoutSettings sun_keepout;
    std::string backend = "sim";  // "sim", "soem" or "canopen"
    std::string interface;        // the backend's interface (EtherCAT: eth0; CANopen: can0)
    // A CAN bus beside EtherCAT (fieldbus.canopen.interface), or the backend's when canopen.
    std::string can_interface;
    nanos cycle = 1'000'000;
    int rt_cpu = -1;
    int rt_priority = 80;
    nanos command_lead = 1'000'000;
    std::vector<AxisEntry> axes;  // controller axis i is drive i on the bus, in this order
    ZenohConfig zenoh;

    const AxisEntry* find_axis(const std::string& name) const;
};

// Throw std::runtime_error with a readable message on any error. Drive descriptors are loaded
// from <drives_dir>/<drive>.yaml. load_system_config defaults drives_dir to the "drives"
// directory next to the "systems" directory that holds the file
// (config/systems/<name>/system.yaml -> config/drives).
SystemConfig parse_system_config(const std::string& yaml_text, const std::string& drives_dir);
SystemConfig load_system_config(const std::string& path, std::string drives_dir = {});

// mount-svc's cached GNSS position (svc gnss.py: $XDG_CACHE_HOME/maxmount/site-gnss.json, else
// ~/.cache/maxmount/site-gnss.json), a JSON object with latitude_deg, longitude_deg and
// time_unix.
struct GnssSite {
    double latitude = 0.0;   // rad
    double longitude = 0.0;  // rad, east positive
    double time_unix = 0.0;  // when the fix was averaged
};
std::string default_gnss_cache_path();
// nullopt if the file is missing, unreadable or out of range.
std::optional<GnssSite> load_gnss_site(const std::string& path);

// Keeps only the named axes (in system order), e.g. a test bench with one drive connected.
// Throws if a name is unknown. Bus positions are left as configured.
SystemConfig select_axes(const SystemConfig& sys, const std::vector<std::string>& names);

}  // namespace maxmount::config
