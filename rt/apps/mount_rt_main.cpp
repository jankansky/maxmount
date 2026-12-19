// SPDX-License-Identifier: GPL-3.0-or-later
// mount-rt: real-time mount controller.
//
// The system comes from --system FILE (config/systems/<name>/system.yaml); without it a
// built-in two-axis simulation is used. Modes:
//   --monitor   bring the bus up and report drive state; drives are NEVER enabled.
//               Default for EtherCAT systems.
//   --demo      follow a demonstration trajectory. Simulation only; default there.
//   --jog AXIS --by DEG
//               supervised point-to-point move of one axis (enables only that axis), then
//               disable. Asks for confirmation on hardware unless --yes.
//   --serve     accept trajectories and commands over Zenoh (mount-svc, GUI) until Ctrl-C.
// With a `zenoh:` section in the system file (and -DMAXMOUNT_WITH_ZENOH=ON) telemetry is
// published in every mode; only --serve accepts commands.
// Ctrl-C: first press decelerates and disables the drives, a second press quick-stops them.
// The real-time loop keeps running until the drives are disabled.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "maxmount/config/drive_descriptor_yaml.hpp"
#include "maxmount/config/position_store.hpp"
#include "maxmount/config/system_config.hpp"
#include "maxmount/core/controller.hpp"
#include "maxmount/core/realtime.hpp"
#include "maxmount/canopen/canopen_fieldbus.hpp"
#include "maxmount/fieldbus/multi_fieldbus.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"
#include "maxmount/sim/sim_pvt.hpp"
#include "maxmount/trajectory/move_profile.hpp"
#if defined(MAXMOUNT_HAVE_ZENOH)
#include "maxmount/bridge/zenoh_bridge.hpp"
#endif
#if defined(MAXMOUNT_HAVE_SOEM)
#include "maxmount/fieldbus/soem_fieldbus.hpp"
#endif

namespace {

using namespace maxmount;

std::atomic<int> g_interrupts{0};
void on_signal(int) { g_interrupts.fetch_add(1); }

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kArcsec = kDeg / 3600.0;
constexpr nanos kSecond = 1'000'000'000;

enum class Mode { Default, Monitor, Demo, Jog, Serve };

struct Options {
    std::string system_path;
    std::vector<std::string> axes;  // empty = all
    Mode mode = Mode::Default;
    double duration_s = -1;  // < 0: mode default; 0: until Ctrl-C
    std::optional<int> period_us, rt_priority, rt_cpu;
    // jog
    std::string jog_axis;
    std::optional<double> jog_by_deg, jog_vel_deg_s, jog_acc_deg_s2;
    bool yes = false;
    bool no_zenoh = false;
    bool probe_watch = false;
    std::string state_dir;  // homed-axis positions (PositionStore); empty = the default
    // ad-hoc EtherCAT monitor without a system file
    std::string soem_interface, descriptor_path;
    int drives = 1;
};

void usage() {
    std::puts(
        "usage: mount-rt [--system FILE] [--axes A,B] [mode] [options]\n"
        "modes:\n"
        "  --monitor             report drive state, never enable (default for EtherCAT)\n"
        "  --demo                demonstration trajectory (simulation only; default there)\n"
        "  --jog AXIS --by DEG   move one axis by DEG, then disable\n"
        "      --vel DEG_S       jog speed (default 1, capped by the axis limit)\n"
        "      --acc DEG_S2      jog acceleration (default 2, capped by the axis limit)\n"
        "      --yes             skip the confirmation prompt\n"
        "  --serve               accept trajectories and commands over Zenoh until Ctrl-C\n"
        "  --no-zenoh            do not start the Zenoh bridge even if configured\n"
        "  --probe-watch         keep touch probe 2 armed on the reference mark when not homing;\n"
        "                        the report shows each axis's latches (count, last position)\n"
        "options:\n"
        "  --system FILE         system configuration (default: built-in simulation)\n"
        "  --axes A,B            use only these axes, e.g. a test bench with one drive\n"
        "  --duration S          monitor/demo run time (0 = until Ctrl-C)\n"
        "  --period-us N         override the cycle period\n"
        "  --rt-prio P           override SCHED_FIFO priority (0 = none)\n"
        "  --rt-cpu C            override the CPU the RT thread is pinned to\n"
        "  --state-dir DIR       where homed-axis positions are kept (default ~/.local/state/maxmount)\n"
        "ad-hoc EtherCAT monitor without a system file:\n"
        "  --soem IFNAME --descriptor FILE [--drives N]");
}

std::vector<std::string> split_list(const std::string& s) {
    std::vector<std::string> out;
    std::stringstream ss(s);
    for (std::string item; std::getline(ss, item, ',');) {
        if (!item.empty()) out.push_back(item);
    }
    return out;
}

Options parse(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) {
                usage();
                std::exit(2);
            }
            return argv[++i];
        };
        auto num = [&]() {
            const std::string v = next();
            try {
                return std::stod(v);
            } catch (const std::exception&) {
                std::fprintf(stderr, "%s: '%s' is not a number\n", a.c_str(), v.c_str());
                std::exit(2);
            }
        };
        if (a == "--system") o.system_path = next();
        else if (a == "--axes") o.axes = split_list(next());
        else if (a == "--monitor") o.mode = Mode::Monitor;
        else if (a == "--demo") o.mode = Mode::Demo;
        else if (a == "--serve") o.mode = Mode::Serve;
        else if (a == "--no-zenoh") o.no_zenoh = true;
        else if (a == "--probe-watch") o.probe_watch = true;
        else if (a == "--state-dir") o.state_dir = next();
        else if (a == "--jog") { o.mode = Mode::Jog; o.jog_axis = next(); }
        else if (a == "--by") o.jog_by_deg = num();
        else if (a == "--vel") o.jog_vel_deg_s = num();
        else if (a == "--acc") o.jog_acc_deg_s2 = num();
        else if (a == "--yes") o.yes = true;
        else if (a == "--duration") o.duration_s = num();
        else if (a == "--period-us") o.period_us = static_cast<int>(num());
        else if (a == "--rt-prio") o.rt_priority = static_cast<int>(num());
        else if (a == "--rt-cpu") o.rt_cpu = static_cast<int>(num());
        else if (a == "--soem") o.soem_interface = next();
        else if (a == "--descriptor") o.descriptor_path = next();
        else if (a == "--drives") o.drives = static_cast<int>(num());
        else {
            usage();
            std::exit(a == "-h" || a == "--help" ? 0 : 2);
        }
    }
    return o;
}

// Built-in simulation, equivalent to config/systems/sim-altaz.
config::SystemConfig builtin_simulation() {
    config::SystemConfig s;
    s.name = "builtin-sim";
    s.backend = "sim";
    s.sun_keepout.enabled = false;  // no site, no optics: pure simulation
    const double counts_per_rad = 16777216.0 / (2 * kPi);
    const char* names[] = {"az", "el"};
    const AxisLimits limits[] = {{-270 * kDeg, 270 * kDeg, 30 * kDeg, 20 * kDeg, 1 * kDeg},
                                 {-45 * kDeg, 180 * kDeg, 10 * kDeg, 10 * kDeg, 1 * kDeg}};
    for (int i = 0; i < 2; ++i) {
        config::AxisEntry e;
        e.axis.name = names[i];
        e.axis.counts_per_rad = counts_per_rad;
        e.axis.limits = limits[i];
        e.drive = "sim_cia402";
        e.bus_position = i;
        e.scaled = true;
        e.counts_per_rev = 16777216.0;
        s.axes.push_back(e);
    }
    return s;
}

// Ad-hoc monitor: N identical drives at bus positions 0..N-1, unscaled.
config::SystemConfig adhoc_soem(const Options& o) {
    if (o.descriptor_path.empty() || o.drives < 1 || o.drives > static_cast<int>(kMaxAxes)) {
        throw std::runtime_error("--soem needs --descriptor FILE and --drives 1.." + std::to_string(kMaxAxes));
    }
    config::SystemConfig s;
    s.name = "adhoc";
    s.backend = "soem";
    s.interface = o.soem_interface;
    const DriveDescriptor d = config::load_drive_descriptor(o.descriptor_path);
    for (int i = 0; i < o.drives; ++i) {
        config::AxisEntry e;
        e.axis.name = "drive" + std::to_string(i);
        e.drive = o.descriptor_path;
        e.bus_position = i;
        e.descriptor = d;
        s.axes.push_back(e);
    }
    return s;
}

// CiA 402 / CiA 301 error code classes (the high byte is standardised; details are
// manufacturer-specific, see the drive manual).
const char* error_class(std::uint16_t code) {
    if (code == 0) return "no error";
    if (code == 0x8611) return "following error";
    switch (code >> 12) {
        case 0x2: return "current";
        case 0x3: return "voltage";
        case 0x4: return "temperature";
        case 0x5: return "device hardware";
        case 0x6: return "device software";
        case 0x7: return (code >> 8) == 0x73 ? "sensor / feedback" : "additional modules";
        case 0x8: return (code >> 8) == 0x81 ? "communication" : "monitoring";
        case 0x9: return "external error";
        case 0xF: return "manufacturer-specific / additional functions";
        default: return "unclassified";
    }
}

class App {
public:
    App(const Options& opt, config::SystemConfig sys) : opt_(opt), sys_(std::move(sys)) {}

    int run() {
        if (const int rc = check_mode(); rc != 0) return rc;
        if (!start_bus()) return 1;

        std::vector<AxisConfig> axes;
        for (const auto& a : sys_.axes) axes.push_back(a.axis);
        ControllerConfig cc;
        cc.command_lead_ns = sys_.command_lead;
        cc.probe_watch = opt_.probe_watch;
        cc.keepout = keepout_config();
        controller_ = std::make_unique<Controller>(*bus_, axes, cc);
        // The last position of each homed axis: the hint for homing on a reference mark.
        if (std::any_of(sys_.axes.begin(), sys_.axes.end(), [](const config::AxisEntry& a) {
                return a.axis.homing.configured;
            })) {
            positions_ = std::make_unique<config::PositionStore>(opt_.state_dir, sys_.name);
            for (std::size_t i = 0; i < sys_.axes.size(); ++i) {
                if (!sys_.axes[i].axis.homing.configured) continue;
                const auto hint = positions_->load(sys_.axes[i].axis.name);
                if (!hint) continue;
                Command c{CommandType::SetHomeHint, static_cast<std::uint8_t>(i), {}};
                c.hint_rad = *hint;
                controller_->post(c);
                std::printf("%s: last homed position %.4f deg (%s)\n", sys_.axes[i].axis.name.c_str(), *hint / kDeg,
                            positions_->path(sys_.axes[i].axis.name).c_str());
            }
        }
        start_rt_thread();
        // Keep this thread, and the Zenoh threads it starts, off the real-time core.
        if (!avoid_cpu(sys_.rt_cpu)) std::printf("note: could not move non-RT threads off CPU %d\n", sys_.rt_cpu);
        if (!start_bridge()) {
            shutdown();
            return 1;
        }

        int rc = 0;
        switch (mode_) {
            case Mode::Monitor: rc = run_monitor(); break;
            case Mode::Demo: rc = run_demo(); break;
            case Mode::Jog: rc = run_jog(); break;
            case Mode::Serve: rc = run_serve(); break;
            case Mode::Default: break;
        }
        if (!shutdown()) rc = rc ? rc : 1;
        return rc;
    }

private:
    bool hardware() const { return sys_.backend != "sim"; }

    // The Sun keep-out (system.yaml sun_keepout; docs/design.md, "Safety and autonomy"), with
    // loud start-up messages when it is off or cannot work yet. The site's coordinates are not
    // printed.
    SunKeepoutConfig keepout_config() {
        const config::SunKeepoutSettings& k = sys_.sun_keepout;
        SunKeepoutConfig c;
        c.enabled = k.enabled;
        c.radius = k.radius;
        for (std::size_t i = 0; i < sys_.axes.size(); ++i) {
            if (sys_.axes[i].axis.name == "az") c.az_axis = static_cast<int>(i);
            if (sys_.axes[i].axis.name == "el") c.el_axis = static_cast<int>(i);
        }
        keepout_az_ = c.az_axis;
        keepout_el_ = c.el_axis;
        if (!k.enabled) {
            std::printf(
                "!! ============================================================================\n"
                "!! SUN KEEP-OUT IS OFF (system file: sun_keepout: {enabled: false}).\n"
                "!! mount-rt will point the axes at the Sun if told to. Only for systems without\n"
                "!! optics or cameras on the mount.\n"
                "!! ============================================================================\n");
            return c;
        }
        if (c.az_axis < 0 || c.el_axis < 0) {
            std::printf("!! sun keep-out: no axis named %s, so the pointing direction is unknown: the %s axis cannot be "
                        "enabled or homed (sun_keepout: {enabled: false} for a bench without optics)\n",
                        c.az_axis < 0 ? "az" : "el", c.az_axis < 0 ? "el" : "az");
        }
        if (hardware()) {
            for (int i : {c.az_axis, c.el_axis}) {
                if (i >= 0 && sys_.axes[static_cast<std::size_t>(i)].simulated) {
                    std::printf("!! sun keep-out: axis '%s' is simulated: the keep-out takes the simulator's angle for "
                                "it, not where the real optics point\n",
                                sys_.axes[static_cast<std::size_t>(i)].axis.name.c_str());
                }
            }
        }
        if (k.has_site) {
            c.has_site = true;
            c.latitude = k.latitude;
            c.longitude = k.longitude;
            std::printf("sun keep-out: %.0f deg around the Sun, site from the system file\n", k.radius / kDeg);
        } else if (k.site_from_gnss) {
            gnss_cache_ = k.gnss_cache.empty() ? config::default_gnss_cache_path() : k.gnss_cache;
            if (const auto g = fresh_gnss_site()) {
                c.has_site = true;
                c.latitude = g->latitude;
                c.longitude = g->longitude;
                gnss_time_ = g->time_unix;
                std::printf("sun keep-out: %.0f deg around the Sun, site from the GNSS fix in %s (%.1f days old)\n",
                            k.radius / kDeg, gnss_cache_.c_str(), (ns_to_s(realtime_ns()) - g->time_unix) / 86400.0);
            } else {
                std::printf("!! sun keep-out: no GNSS position in %s yet (mount-svc saves it from gpsd): az and el "
                            "cannot be enabled until it is there (checked every %d s)\n",
                            gnss_cache_.c_str(), kGnssPollS);
            }
        } else {
            std::printf("!! sun keep-out: the system file has no site (site: latitude_deg/longitude_deg, or source: "
                        "gpsd): az and el cannot be enabled\n");
        }
        return c;
    }

    // mount-svc's cached GNSS fix, if there is one no older than mount-svc accepts (30 days).
    std::optional<config::GnssSite> fresh_gnss_site() const {
        auto g = config::load_gnss_site(gnss_cache_);
        if (g && ns_to_s(realtime_ns()) - g->time_unix > kGnssMaxAgeDays * 86400.0) {
            if (!gnss_stale_warned_) {
                gnss_stale_warned_ = true;
                std::printf("!! sun keep-out: the GNSS position in %s is more than %d days old: not used\n",
                            gnss_cache_.c_str(), kGnssMaxAgeDays);
            }
            return std::nullopt;
        }
        return g;
    }

    // Non-RT, from pump(): a new GNSS fix goes to the controller; keep-out stops are reported.
    void keepout_housekeeping() {
        if (!gnss_cache_.empty() && monotonic_ns() >= next_gnss_poll_) {
            next_gnss_poll_ = monotonic_ns() + kGnssPollS * kSecond;
            if (const auto g = fresh_gnss_site(); g && g->time_unix != gnss_time_) {
                const bool first = gnss_time_ == 0.0;
                gnss_time_ = g->time_unix;
                Command c{CommandType::SetSite, 0, {}};
                c.site_lat = g->latitude;
                c.site_lon = g->longitude;
                controller_->post(c);
                std::printf("sun keep-out: %s GNSS fix in %s\n", first ? "site from the" : "site updated to a new",
                            gnss_cache_.c_str());
            }
        }
        if (!have_telemetry_) return;
        const KeepoutTelemetry& k = last_.keepout;
        if (k.stop != KeepoutStop::None && k.stop_t != keepout_reported_t_) {
            keepout_reported_t_ = k.stop_t;
            const char* what = k.stop == KeepoutStop::Trajectory ? "the trajectory was cut off; az and el hold at the edge"
                               : k.stop == KeepoutStop::Homing   ? "homing was aborted at the edge"
                                                                 : "excitation was refused or stopped";
            std::printf("!! sun keep-out: %s (%.1f deg from the Sun, zone %.0f deg)\n", what, k.separation / kDeg,
                        k.radius / kDeg);
        }
        if (k.inside != keepout_inside_reported_) {
            keepout_inside_reported_ = k.inside;
            if (k.inside) {
                std::printf("!! sun keep-out: the mount points %.1f deg from the Sun, inside the %.0f deg zone: only "
                            "moves away from the Sun are allowed\n",
                            k.separation / kDeg, k.radius / kDeg);
            } else {
                std::printf("sun keep-out: the mount points outside the zone again\n");
            }
        }
    }

    // Why the keep-out refuses to enable or home an axis now (empty = it does not).
    std::string keepout_refusal(std::size_t i, const TelemetrySample& last) const {
        if (static_cast<int>(i) != keepout_az_ && static_cast<int>(i) != keepout_el_) return {};
        switch (last.keepout.state) {
            case KeepoutState::NoSite:
                return "Sun keep-out: the site is unknown (no GNSS position yet, or none in the system file)";
            case KeepoutState::NoAxes:
                return "Sun keep-out: the system has no az or no el axis, so the pointing direction is unknown";
            case KeepoutState::Off:
            case KeepoutState::Active:
                break;
        }
        return {};
    }
    double dt() const { return ns_to_s(sys_.cycle); }

    int check_mode() {
        mode_ = opt_.mode == Mode::Default ? (hardware() ? Mode::Monitor : Mode::Demo) : opt_.mode;
        if (mode_ == Mode::Demo && hardware()) {
            std::fprintf(stderr, "--demo is simulation-only; use --jog for supervised moves on hardware\n");
            return 2;
        }
        if (mode_ == Mode::Serve) {
#if !defined(MAXMOUNT_HAVE_ZENOH)
            std::fprintf(stderr, "--serve needs mount-rt built with -DMAXMOUNT_WITH_ZENOH=ON\n");
            return 2;
#else
            if (!sys_.zenoh.enabled || opt_.no_zenoh) {
                std::fprintf(stderr, "--serve needs a zenoh: section in the system file\n");
                return 2;
            }
#endif
        }
        if (mode_ == Mode::Demo && sys_.axes.size() > 2) {
            std::fprintf(stderr, "--demo supports at most 2 axes\n");
            return 2;
        }
        if (mode_ != Mode::Jog) return 0;

        jog_index_ = -1;
        for (std::size_t i = 0; i < sys_.axes.size(); ++i) {
            if (sys_.axes[i].axis.name == opt_.jog_axis) jog_index_ = static_cast<int>(i);
        }
        if (jog_index_ < 0) {
            std::fprintf(stderr, "--jog: no axis named '%s' (check --axes)\n", opt_.jog_axis.c_str());
            return 2;
        }
        const config::AxisEntry& a = sys_.axes[static_cast<std::size_t>(jog_index_)];
        if (!opt_.jog_by_deg || *opt_.jog_by_deg == 0.0) {
            std::fprintf(stderr, "--jog needs --by DEG (non-zero)\n");
            return 2;
        }
        if (!a.scaled) {
            std::fprintf(stderr,
                         "--jog: axis '%s' has no counts_per_rev in the system file; commission the "
                         "axis and set it first\n",
                         a.axis.name.c_str());
            return 2;
        }
        const AxisLimits& l = a.axis.limits;
        jog_vel_ = opt_.jog_vel_deg_s.value_or(1.0) * kDeg;
        jog_acc_ = opt_.jog_acc_deg_s2.value_or(2.0) * kDeg;
        if (!(jog_vel_ > 0) || !(jog_acc_ > 0)) {
            std::fprintf(stderr, "--vel and --acc must be > 0\n");
            return 2;
        }
        if (jog_vel_ > l.max_vel || jog_acc_ > l.max_acc) {
            std::fprintf(stderr, "--vel/--acc exceed the axis limits (%.2f deg/s, %.2f deg/s^2)\n",
                         l.max_vel / kDeg, l.max_acc / kDeg);
            return 2;
        }
        if (hardware() && std::isinf(l.max_following_error)) {
            std::fprintf(stderr, "--jog on hardware needs limits.max_following_error_deg for axis '%s'\n",
                         a.axis.name.c_str());
            return 2;
        }
        return 0;
    }

    bool start_bus() {
        if (!hardware()) {
            std::vector<bool> streaming;
            sim::SimStreamingParams sp;
            bool any = false;
            for (const auto& a : sys_.axes) {
                streaming.push_back(a.sim_streaming);
                if (a.sim_streaming && !any) {  // one simulated CAN link: the first streaming axis sets it
                    sp.drive.ppm = a.sim_stream_ppm;
                    sp.latency_min_ns = static_cast<nanos>(a.sim_stream_latency_min_s * 1e9);
                    sp.latency_max_ns = static_cast<nanos>(a.sim_stream_latency_max_s * 1e9);
                }
                any = any || a.sim_streaming;
            }
            std::unique_ptr<sim::SimStreamingFieldbus> streambus;
            sim::SimFieldbus* simbus = nullptr;
            std::unique_ptr<sim::SimFieldbus> plain;
            if (any) {
                streambus = std::make_unique<sim::SimStreamingFieldbus>(streaming, dt(), sp);
                simbus = &streambus->inner();
            } else {
                plain = std::make_unique<sim::SimFieldbus>(sys_.axes.size(), dt());
                simbus = plain.get();
            }
            for (std::size_t i = 0; i < sys_.axes.size(); ++i) {
                if (sys_.axes[i].has_sim) simbus->set_plant(i, sys_.axes[i].sim);
                simbus->set_sensors(i, sys_.axes[i].sim_sensors);
                if (sys_.axes[i].axis.brake.configured) simbus->set_brake(i, sys_.axes[i].axis.brake.release_s);
                if (sys_.axes[i].sim_streaming) {
                    std::printf("axis '%s' streams PVT points to its simulated drive (lead %.1f ms)\n",
                                sys_.axes[i].axis.name.c_str(), static_cast<double>(streambus->caps(i).command_lead_ns) * 1e-6);
                }
            }
            if (any) bus_ = std::move(streambus);
            else bus_ = std::move(plain);
            bus_->start();
            return true;
        }
        // Hardware: drives on EtherCAT and/or CAN, simulated axes beside them (axes[].simulated).
        std::vector<std::unique_ptr<Fieldbus>> members;
        std::vector<MultiFieldbus::Slot> map(sys_.axes.size());
        std::vector<std::size_t> on_soem, on_can, on_sim;
        for (std::size_t i = 0; i < sys_.axes.size(); ++i) {
            const std::string& b = sys_.axes[i].bus;
            (b == "soem" ? on_soem : b == "canopen" ? on_can : on_sim).push_back(i);
        }
        if (!on_soem.empty()) {
#if defined(MAXMOUNT_HAVE_SOEM)
            SoemConfig sc;
            sc.interface = sys_.interface;
            sc.cycle = sys_.cycle;
            for (const std::size_t i : on_soem) sc.drives.push_back({sys_.axes[i].bus_position, sys_.axes[i].descriptor});
            auto soem = std::make_unique<SoemFieldbus>(sc);
            if (!soem->start()) {
                std::fprintf(stderr, "EtherCAT start failed: %s\n", soem->last_error().c_str());
                return false;
            }
            std::printf("EtherCAT bus is OP on %s with %zu drive(s)\n", sc.interface.c_str(), sc.drives.size());
            for (std::size_t k = 0; k < on_soem.size(); ++k) map[on_soem[k]] = {members.size(), k};
            members.push_back(std::move(soem));
#else
            std::fprintf(stderr, "built without SOEM support (configure with -DMAXMOUNT_WITH_SOEM=ON on Linux)\n");
            return false;
#endif
        }
        if (!on_can.empty()) {
            canopen::CanopenConfig cc;
            cc.interface = sys_.can_interface;
            for (const std::size_t i : on_can) {
                const config::AxisEntry& a = sys_.axes[i];
                canopen::CanopenDriveConfig dc;
                dc.name = a.axis.name;
                dc.node = static_cast<std::uint8_t>(a.node);
                for (const SdoWrite& w : a.descriptor.startup_sdo) {
                    dc.settings.push_back({w.index, w.subindex, static_cast<std::uint8_t>(size_of(w.type)),
                                           static_cast<std::uint32_t>(w.value)});
                }
                for (const SdoWrite& w : a.descriptor.expect) {
                    char nm[24];
                    std::snprintf(nm, sizeof nm, "0x%04X:%u", w.index, w.subindex);
                    dc.expect.push_back({w.index, w.subindex, static_cast<std::uint8_t>(size_of(w.type)),
                                         static_cast<std::uint32_t>(w.value), nm});
                }
                cc.drives.push_back(dc);
            }
            auto can = std::make_unique<canopen::CanopenFieldbus>(cc);
            if (!can->start()) {
                std::fprintf(stderr, "CANopen start failed: %s\n", can->last_error().c_str());
                return false;
            }
            std::printf("CANopen bus is up on %s with %zu drive(s), PVT lead %.0f ms\n", cc.interface.c_str(),
                        cc.drives.size(), static_cast<double>(can->caps(0).command_lead_ns) * 1e-6);
            canopen_ = can.get();
            for (std::size_t k = 0; k < on_can.size(); ++k) map[on_can[k]] = {members.size(), k};
            members.push_back(std::move(can));
        }
        if (!on_sim.empty()) {
            auto simbus = std::make_unique<sim::SimFieldbus>(on_sim.size(), dt());
            for (std::size_t k = 0; k < on_sim.size(); ++k) {
                const config::AxisEntry& a = sys_.axes[on_sim[k]];
                if (a.has_sim) simbus->set_plant(k, a.sim);
                simbus->set_sensors(k, a.sim_sensors);
                if (a.axis.brake.configured) simbus->set_brake(k, a.axis.brake.release_s);
                std::printf("axis '%s' is simulated\n", a.axis.name.c_str());
                map[on_sim[k]] = {members.size(), k};
            }
            simbus->start();
            members.push_back(std::move(simbus));
        }
        if (members.size() == 1) {  // one bus in axis order: no routing needed
            bus_ = std::move(members.front());
            return true;
        }
        // The EtherCAT bus, when there is one, is first: its distributed clock times the loop.
        bus_ = std::make_unique<MultiFieldbus>(std::move(members), map, 0);
        return true;
    }

    void start_rt_thread() {
        loop_ = std::make_unique<CyclicLoop>(sys_.cycle);
        // CAN receive times are on CLOCK_MONOTONIC; the Controller's time is this much ahead.
        const nanos mono_to_utc = realtime_ns() - monotonic_ns();
        if (canopen_) canopen_->set_time_offset(mono_to_utc);
        rt_thread_ = std::thread([this, mono_to_utc] {
            const RealtimeSetup rs = configure_realtime_thread(sys_.rt_priority, sys_.rt_cpu);
            std::printf("rt thread: %s\n", rs.message.c_str());
            // Commands are evaluated at the scheduled cycle time on the UTC (CLOCK_REALTIME)
            // scale. The offset is fixed at start-up; tying it to the drives' distributed
            // clock and PPS-disciplined UTC is a later step.
            const double step = dt();
            loop_->run(rt_stop_, [&](nanos scheduled) -> nanos {
                controller_->cycle(scheduled + mono_to_utc, step);
                return bus_->cycle_correction_ns();
            });
        });
    }

    // Drains telemetry into last_, tracks per-axis max |actual - previous command| and reads
    // the error code (by SDO) of any drive that has entered Fault.
    // Why an axis may not be enabled from Zenoh (empty = allowed).
    // Why an axis may not be powered after a failed commutation check (empty = it may).
    std::string commutation_refusal(std::size_t i, const TelemetrySample& last) const {
        if (i >= last.n_axes || last.axes[i].commutation != CommutationState::Fault) return {};
        return "axis '" + sys_.axes[i].axis.name + "': " + commutation_fault_text(last.axes[i].commutation_fault) +
               "; the power stage stays off: power-cycle the drive, then restart mount-rt";
    }

    static const char* commutation_fault_text(CommutationFault f) {
        switch (f) {
            case CommutationFault::SearchNoMove: return "the motor-start search hardly moved the axis";
            case CommutationFault::Runaway: return "runaway (torque against the acceleration: wrong commutation angle)";
            case CommutationFault::HallSector: return "the drive's commutation angle is outside the Hall sector";
            case CommutationFault::None: break;
        }
        return "commutation check failed";
    }

    std::string enable_refusal(std::size_t i) const {
        const config::AxisEntry& a = sys_.axes[i];
        if (!a.scaled) return "axis '" + a.axis.name + "' has no counts_per_rev (not commissioned)";
        if (hardware() && std::isinf(a.axis.limits.max_following_error)) {
            return "axis '" + a.axis.name + "' has no max_following_error_deg";
        }
        return {};
    }

    bool start_bridge() {
        if (!sys_.zenoh.enabled || opt_.no_zenoh) return true;
#if defined(MAXMOUNT_HAVE_ZENOH)
        bridge::BridgeOptions o;
        o.zenoh = sys_.zenoh;
        for (const auto& a : sys_.axes) o.axis_names.push_back(a.axis.name);
        o.cycle = sys_.cycle;
        o.accept_commands = mode_ == Mode::Serve;
        o.reject_reason = "mount-rt is not in serve mode";
        // Runs on a Zenoh thread: reads only immutable configuration and the sample passed in.
        o.validate = [this](const Command& c, const TelemetrySample& last) -> std::string {
            if (c.type == CommandType::Home) {
                if (c.axis >= sys_.axes.size()) return "Home: no such axis";
                const HomingConfig& h = sys_.axes[c.axis].axis.homing;
                if (!h.configured) {
                    return "axis '" + sys_.axes[c.axis].axis.name + "' has no homing section";
                }
                if (last.axes[c.axis].homing != HomingState::Idle) return "already homing";
                if (std::string why = commutation_refusal(c.axis, last); !why.empty()) return why;
                if (std::string why = keepout_refusal(c.axis, last); !why.empty()) return why;
                if (!h.flag && std::isnan(c.hint_rad) && !(last.axes[c.axis].flags & axis_flags::Homed) &&
                    std::isnan(last.axes[c.axis].home_hint)) {
                    return "axis '" + sys_.axes[c.axis].axis.name +
                           "' has no saved position: give its approximate position (within " +
                           std::to_string(static_cast<int>(h.hint_tolerance / kDeg)) + " deg)";
                }
            } else if (c.type == CommandType::SetPosition) {
                if (c.axis >= sys_.axes.size()) return "SetPosition: no such axis";
                const std::string& nm = sys_.axes[c.axis].axis.name;
                if (sys_.axes[c.axis].axis.homing.configured) {
                    return "axis '" + nm + "' homes to its own reference: use Home";
                }
                const cia402::State st = last.axes[c.axis].state;
                if (st == cia402::State::OperationEnabled || st == cia402::State::QuickStopActive ||
                    (last.axes[c.axis].flags & axis_flags::Homing)) {
                    return "axis '" + nm + "' is enabled: disable it first";
                }
                if (st == cia402::State::Fault || st == cia402::State::FaultReactionActive) {
                    return "axis '" + nm + "' is in fault: reset it first";
                }
            } else if (c.type == CommandType::ReleaseBrake) {
                if (c.axis >= sys_.axes.size()) return "ReleaseBrake: no such axis";
                const std::string& nm = sys_.axes[c.axis].axis.name;
                if (!sys_.axes[c.axis].axis.brake.configured) return "axis '" + nm + "' has no brake section";
                if (std::string why = commutation_refusal(c.axis, last); !why.empty()) return why;
                if (last.tripped) return "trip latched; send FaultReset first";
                const cia402::State st = last.axes[c.axis].state;
                if (st == cia402::State::OperationEnabled || (last.axes[c.axis].flags & axis_flags::Homing)) {
                    return "axis '" + nm + "' is enabled: disable it first";
                }
                if (st == cia402::State::Fault || st == cia402::State::FaultReactionActive) {
                    return "axis '" + nm + "' is in Fault; send FaultReset first";
                }
                return {};
            } else if (c.type != CommandType::Enable) {
                return {};
            }
            for (std::size_t i = 0; i < sys_.axes.size(); ++i) {
                if (c.axis != kAllAxes && c.axis != i) continue;
                if (std::string why = commutation_refusal(i, last); !why.empty()) return why;
            }
            if (last.tripped) return "trip latched; send FaultReset first";
            for (std::size_t i = 0; i < sys_.axes.size(); ++i) {
                if (c.axis != kAllAxes && c.axis != i) continue;
                if (std::string why = enable_refusal(i); !why.empty()) return why;
                if (std::string why = keepout_refusal(i, last); !why.empty()) return why;
                if (last.axes[i].state == cia402::State::Fault) {
                    return "axis '" + sys_.axes[i].axis.name + "' is in Fault; send FaultReset first";
                }
            }
            return {};
        };
        if (!hardware() ||
            std::any_of(sys_.axes.begin(), sys_.axes.end(), [](const config::AxisEntry& a) { return a.simulated; })) {
            // Zenoh thread: the plant takes the update up on its next cycle (lock-free).
            o.sim_servo = [this](int axis, const sim::SimServoUpdate& u) -> std::string {
                if (axis < 0 || static_cast<std::size_t>(axis) >= sys_.axes.size()) return "no such simulated axis";
                const auto i = static_cast<std::size_t>(axis);
                sim::SimFieldbus* simbus = dynamic_cast<sim::SimFieldbus*>(bus_.get());
                if (auto* sb = dynamic_cast<sim::SimStreamingFieldbus*>(bus_.get())) simbus = &sb->inner();
                std::optional<std::size_t> k = i;
                if (auto* multi = dynamic_cast<MultiFieldbus*>(bus_.get())) {
                    const MultiFieldbus::Slot sl = multi->slot(i);
                    simbus = dynamic_cast<sim::SimFieldbus*>(&multi->member(sl.bus));
                    k = sl.drive;
                }
                if (!simbus || !k) return "axis '" + sys_.axes[i].axis.name + "' is not simulated";
                if (!sys_.axes[i].has_sim) return "axis '" + sys_.axes[i].axis.name + "' has no sim plant";
                return simbus->request_servo(*k, u) ? "" : "previous update still pending";
            };
        }
        // Zenoh thread: service SDO access, limited to what the axis's descriptor lists.
        o.sdo = [this](int axis, const bridge::SdoRequest& r, const TelemetrySample& last) -> bridge::SdoReply {
            if (axis < 0 || static_cast<std::size_t>(axis) >= sys_.axes.size()) return {false, "Sdo: no such axis", {}};
            const auto st = last.axes[axis].state;
            const bool enabled = st == cia402::State::OperationEnabled || st == cia402::State::QuickStopActive ||
                                 st == cia402::State::FaultReactionActive;
            const auto i = static_cast<std::size_t>(axis);
            std::lock_guard<std::mutex> lk(sdo_mu_);
            const auto last_written = [&](std::uint16_t index) -> std::optional<std::uint32_t> {
                const auto it = sdo_written_[i].find(index);
                return it == sdo_written_[i].end() ? std::nullopt : std::optional<std::uint32_t>(it->second);
            };
            const std::string why = check_service_sdo(sys_.axes[axis].descriptor, r.index, r.subindex, r.size, r.write,
                                                      r.value, enabled, last_written);
            if (!why.empty()) return {false, "Sdo: " + why, {}};
            if (r.write) {
                if (!service_write(i, r.index, r.subindex, r.value, r.size)) return {false, "Sdo: the write failed", {}};
                return {true, "written", {}};
            }
            const auto v = bus_->read_sdo(i, r.index, r.subindex, r.size);
            if (!v) return {false, "Sdo: the read failed", {}};
            return {true, "read", *v};
        };
        try {
            bridge_ = std::make_unique<bridge::ZenohBridge>(o);
            bridge_->start();
        } catch (const std::exception& e) {
            std::fprintf(stderr, "Zenoh bridge failed to start: %s\n", e.what());
            return false;
        }
        std::printf("zenoh: %s on %s* (%s)\n", mode_ == Mode::Serve ? "serving" : "publishing telemetry",
                    bridge_->key("").c_str(), sys_.zenoh.mode.c_str());
#else
        std::printf("note: system file has a zenoh section but mount-rt was built without Zenoh\n");
#endif
        return true;
    }

    void pump() {
#if defined(MAXMOUNT_HAVE_ZENOH)
        if (bridge_) bridge_->forward(*controller_);
        const bridge::LoopSnapshot loop{loop_->stats().cycles.load(), loop_->stats().overruns.load(),
                                        loop_->stats().max_wake_latency_ns.load()};
#endif
        while (auto s = controller_->poll_telemetry()) {
            // Fault diagnostics read by SDO (below) ride along with telemetry while the
            // drive stays in Fault.
            for (std::size_t i = 0; i < s->n_axes; ++i) {
                if (s->axes[i].state != cia402::State::Fault) continue;
                if (s->axes[i].error_code == 0) s->axes[i].error_code = fault_code_[i];
                s->axes[i].vendor_error = fault_vendor_[i];
            }
#if defined(MAXMOUNT_HAVE_ZENOH)
            if (bridge_) bridge_->on_telemetry(*s, loop);
#endif
            if (!s->inputs_fresh) ++stale_;
            for (std::size_t i = 0; i < s->n_axes; ++i) {
                if (s->axes[i].state == cia402::State::OperationEnabled) {
                    max_err_[i] = std::max(max_err_[i], std::abs(s->axes[i].act_pos - prev_cmd_[i]));
                }
                prev_cmd_[i] = s->axes[i].cmd_pos;
            }
            if (positions_) {
                for (std::size_t i = 0; i < s->n_axes; ++i) {
                    const AxisTelemetry& a = s->axes[i];
                    const bool moving = a.cmd_vel != 0.0 || a.state == cia402::State::OperationEnabled;
                    if (!positions_->update(sys_.axes[i].axis.name, a.act_pos, (a.flags & axis_flags::Homed) != 0,
                                            moving, s->t) &&
                        !position_warned_) {
                        position_warned_ = true;
                        std::printf("!! could not save the homed position to %s\n",
                                    positions_->path(sys_.axes[i].axis.name).c_str());
                    }
                }
            }
            last_ = *s;
            have_telemetry_ = true;
        }
        for (std::size_t i = 0; i < last_.n_axes; ++i) {
            const bool fault = last_.axes[i].state == cia402::State::Fault;
            if (fault && !fault_reported_[i]) {
                fault_reported_[i] = true;
                const auto code = last_.axes[i].error_code ? std::optional<std::uint32_t>(last_.axes[i].error_code)
                                                           : bus_->read_sdo(i, 0x603F, 0, 2);
                fault_code_[i] = code ? static_cast<std::uint16_t>(*code) : 0;
                if (code) {
                    std::printf("!! %s: drive fault, error code 0x%04X (%s)", sys_.axes[i].axis.name.c_str(),
                                *code, error_class(static_cast<std::uint16_t>(*code)));
                } else {
                    std::printf("!! %s: drive fault (error code could not be read)", sys_.axes[i].axis.name.c_str());
                }
                fault_vendor_[i] = 0;
                if (const auto& er = sys_.axes[i].descriptor.error_register) {
                    if (const auto v = bus_->read_sdo(i, er->index, er->subindex, er->size)) {
                        fault_vendor_[i] = *v;
                        std::printf(", %s 0x%0*X", er->name.empty() ? "error register" : er->name.c_str(),
                                    2 * er->size, *v);
                    }
                }
                std::printf("\n");
            }
            if (!fault) {
                fault_reported_[i] = false;
                fault_code_[i] = 0;
                fault_vendor_[i] = 0;
            }
        }
        for (std::size_t i = 0; i < last_.n_axes; ++i) check_commutation(i);
        keepout_housekeeping();
        if (last_.tripped && !trip_reported_) {
            trip_reported_ = true;
            for (std::size_t i = 0; i < last_.n_axes; ++i) {
                if (last_.axes[i].flags & axis_flags::FollowingErrorTrip) {
                    std::printf("!! %s: following error above %.3f deg: all axes quick-stopped\n",
                                sys_.axes[i].axis.name.c_str(), sys_.axes[i].axis.limits.max_following_error / kDeg);
                }
            }
        }
    }

    // Commutation checks, non-RT side: logs the controller's search watch, and after each search
    // compares the drive's commutation angle with the Hall sector (axes[].commutation.hall).
    void check_commutation(std::size_t i) {
        const AxisTelemetry& a = last_.axes[i];
        const char* nm = sys_.axes[i].axis.name.c_str();
        if (a.commutation != commutation_seen_[i]) {
            commutation_seen_[i] = a.commutation;
            switch (a.commutation) {
                case CommutationState::Searching:
                    std::printf("%s: the drive is searching for the rotor angle\n", nm);
                    break;
                case CommutationState::Searched:
                    std::printf("%s: the search moved the axis %.2f deg\n", nm, a.search_move / kDeg);
                    break;
                case CommutationState::Fault:
                    std::printf("!! %s: %s (search moved %.2f deg): power stage off; power-cycle the drive, then "
                                "restart mount-rt\n",
                                nm, commutation_fault_text(a.commutation_fault), a.search_move / kDeg);
                    break;
                case CommutationState::Unknown:
                    break;
            }
        }
        const CommutationCheck& cc = sys_.axes[i].axis.commutation;
        if (!cc.hall || !hardware() || sys_.axes[i].simulated) return;
        if (a.searches == hall_checked_[i] || a.commutation != CommutationState::Searched ||
            a.state != cia402::State::OperationEnabled) {
            return;
        }
        hall_checked_[i] = a.searches;
        const int hs = hall_state(a.digital_inputs, cc.hall_bits);
        const auto fail = [&](const std::string& why) {
            std::printf("!! %s: Hall check: %s\n", nm, why.c_str());
            controller_->post({CommandType::CommutationFault, static_cast<std::uint8_t>(i), {}});
        };
        const std::string hall = std::to_string((hs >> 2) & 1) + std::to_string((hs >> 1) & 1) + std::to_string(hs & 1);
        if (!cc.sector_set[hs]) {
            fail("Hall state " + hall + " is not in the sector table (000 or 111: check the Hall wiring)");
            return;
        }
        // Technosoft drive memory: the address (and 16-bit, data memory, no auto-increment) to
        // 0x2064, then the word from 0x2066, as svc/drivemem.py does it; both under the service
        // lock, so a tool's access through mount-rt's service SDO cannot come between them.
        constexpr std::uint32_t kCfgData = 0x04, kCfgNoInc = 0x80;
        const std::uint32_t cfg = (static_cast<std::uint32_t>(cc.theta_address) << 16) | kCfgNoInc | kCfgData;
        std::optional<std::uint32_t> v;
        {
            std::lock_guard<std::mutex> lk(sdo_mu_);
            if (service_write(i, 0x2064, 0, cfg, 4)) v = bus_->read_sdo(i, 0x2066, 0, 4);
        }
        if (!v) {
            fail("cannot read the commutation angle (drive memory 0x" + hex4(cc.theta_address) + ")");
            return;
        }
        const double theta = static_cast<double>(*v & 0xFFFF) / 65536.0 * 2 * kPi;
        const double lo = cc.sector_lo[hs], hi = cc.sector_hi[hs];
        char msg[200];
        std::snprintf(msg, sizeof msg, "angle %.1f deg, Hall %s (%.0f..%.0f deg, margin %.0f)", theta / kDeg, hall.c_str(),
                      lo / kDeg, hi / kDeg, cc.margin_rad / kDeg);
        if (angle_in_sector(theta, lo, hi, cc.margin_rad)) {
            std::printf("%s: Hall check OK: %s\n", nm, msg);
        } else {
            fail(std::string("outside the sector: ") + msg);
        }
    }

    static std::string hex4(unsigned v) {
        char b[8];
        std::snprintf(b, sizeof b, "%04X", v);
        return b;
    }

    // Brings back a slave that left OP; logs what happened when it changes.
    void supervise_bus() {
        const std::string what = bus_->supervise();
        if (what != last_supervise_) {
            if (!what.empty()) std::printf("!! bus: %s\n", what.c_str());
            else std::printf("bus: every slave in OP again\n");
            last_supervise_ = what;
        }
    }

    void report(nanos t0) {
        std::printf("t=%6.1fs  max-lat %6.1f us  overruns %llu", ns_to_s(realtime_ns() - t0),
                    ns_to_s(loop_->stats().max_wake_latency_ns.exchange(0)) * 1e6,
                    static_cast<unsigned long long>(loop_->stats().overruns.load()));
        if (hardware()) {
            std::printf("  stale %llu lost %llu wkc-err %llu (wkc %d/%d)", static_cast<unsigned long long>(stale_),
                        static_cast<unsigned long long>(last_.bus_lost_frames),
                        static_cast<unsigned long long>(last_.bus_wkc_errors), last_.bus_wkc_last,
                        last_.bus_wkc_expected);
        }
        std::printf(" |");
        for (std::size_t i = 0; i < sys_.axes.size(); ++i) {
            const AxisTelemetry& a = last_.axes[i];
            const config::AxisEntry& e = sys_.axes[i];
            std::printf(" %s %-17s", e.axis.name.c_str(), cia402::to_string(a.state));
            if (hardware()) std::printf(" sw 0x%04x", a.statusword);
            if (e.scaled) {
                std::printf(" act %9.4f deg err %7.2f\"", a.act_pos / kDeg, max_err_[i] / kArcsec);
            } else {
                std::printf(" pos %11.0f cnt", a.act_pos);
            }
            if (hardware()) std::printf(" ferr %6d di 0x%08x", a.following_error, a.digital_inputs);
            if (opt_.probe_watch) {
                std::printf(" tp 0x%04x marks %u last %d", a.probe_status, a.probe_latches, a.probe_last);
            }
            std::printf(" flags 0x%02x |", a.flags);
            max_err_[i] = 0.0;
        }
        std::printf("\n");
        std::fflush(stdout);
    }

    // Runs until the deadline or Ctrl-C, reporting once a second. extra() runs every pass.
    template <typename Extra>
    void loop_until(nanos deadline, nanos t0, Extra&& extra) {
        nanos next_report = realtime_ns() + kSecond;
        while (g_interrupts.load() == 0 && realtime_ns() < deadline) {
            pump();
            if (!extra()) break;
            if (realtime_ns() >= next_report) {
                next_report += kSecond;
                if (hardware()) supervise_bus();
                report(t0);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(mode_ == Mode::Serve ? 5 : 20));
        }
    }

    nanos deadline_from(double default_s) const {
        const double s = opt_.duration_s < 0 ? default_s : opt_.duration_s;
        return s > 0 ? realtime_ns() + static_cast<nanos>(s * 1e9) : INT64_MAX;
    }

    int run_serve() {
        std::printf("serving: waiting for trajectories and commands (Ctrl-C to stop)\n");
        const nanos t0 = realtime_ns();
        loop_until(deadline_from(0), t0, [] { return true; });
#if defined(MAXMOUNT_HAVE_ZENOH)
        if (bridge_) {
            const auto st = bridge_->stats();
            std::printf("zenoh: %llu trajectories, %llu commands, %llu rejected, %llu telemetry messages\n",
                        static_cast<unsigned long long>(st.trajectories), static_cast<unsigned long long>(st.commands),
                        static_cast<unsigned long long>(st.rejected), static_cast<unsigned long long>(st.published));
        }
#endif
        return 0;
    }

    int run_monitor() {
        std::printf("monitoring only: drives are not enabled\n");
        const nanos t0 = realtime_ns();
        loop_until(deadline_from(0), t0, [] { return true; });
        return 0;
    }

    int run_demo() {
        struct DemoAxis {
            double amplitude_rad, period_s;
            double pos(double t) const { return amplitude_rad * (1.0 - std::cos(2 * kPi * t / period_s)); }
            double vel(double t) const { return amplitude_rad * (2 * kPi / period_s) * std::sin(2 * kPi * t / period_s); }
        };
        const DemoAxis demo[] = {{60 * kDeg, 20.0}, {30 * kDeg, 30.0}};
        const nanos t0 = realtime_ns() + 500'000'000;
        const double run_s = opt_.duration_s < 0 ? 10.0 : opt_.duration_s;
        const nanos t_end = run_s > 0 ? t0 + static_cast<nanos>(run_s * 1e9) : INT64_MAX;
        nanos next_point = t0;
        controller_->post({CommandType::Enable, kAllAxes, {}});
        loop_until(t_end == INT64_MAX ? INT64_MAX : t_end + 500'000'000, t0, [&] {
            while (next_point <= realtime_ns() + kSecond && next_point <= t_end) {
                const double t = ns_to_s(next_point - t0);
                for (std::size_t i = 0; i < sys_.axes.size(); ++i) {
                    controller_->post({CommandType::PushPoint, static_cast<std::uint8_t>(i),
                                       {next_point, demo[i].pos(t), demo[i].vel(t)}});
                }
                next_point += 50'000'000;  // 20 Hz trajectory points
            }
            return !last_.tripped;
        });
        return last_.tripped ? 1 : 0;
    }

    // Waits up to timeout for pred(), pumping telemetry. False on timeout, Ctrl-C or trip.
    template <typename Pred>
    bool wait_for(nanos timeout, Pred&& pred) {
        const nanos end = realtime_ns() + timeout;
        while (realtime_ns() < end) {
            pump();
            if (have_telemetry_ && pred()) return true;
            if (g_interrupts.load() > 0 || last_.tripped) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return false;
    }

    int run_jog() {
        const auto j = static_cast<std::size_t>(jog_index_);
        const config::AxisEntry& a = sys_.axes[j];
        const AxisLimits& l = a.axis.limits;

        // Settle: fresh inputs and no faults before anything is enabled.
        if (!wait_for(2 * kSecond, [&] { return last_.inputs_fresh; })) {
            std::fprintf(stderr, "jog: no process data from the drives\n");
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        pump();
        for (std::size_t i = 0; i < last_.n_axes; ++i) {
            if (last_.axes[i].state == cia402::State::Fault) {
                std::fprintf(stderr, "jog: %s is in Fault; fix the cause, then power-cycle or reset the drive\n",
                             sys_.axes[i].axis.name.c_str());
                return 1;
            }
        }

        if (std::string why = keepout_refusal(j, last_); !why.empty()) {
            std::fprintf(stderr, "jog: %s\n", why.c_str());
            return 1;
        }

        const double start = last_.axes[j].act_pos;
        const double target = start + *opt_.jog_by_deg * kDeg;
        if (target < l.min_pos || target > l.max_pos) {
            std::fprintf(stderr, "jog: target %.4f deg is outside the soft limits [%.1f, %.1f] deg\n",
                         target / kDeg, l.min_pos / kDeg, l.max_pos / kDeg);
            return 1;
        }
        const MoveProfile move(start, target, jog_vel_, jog_acc_);
        std::printf("jog %s: %.4f -> %.4f deg (%+.4f deg), %.2f deg/s, %.2f deg/s^2, %.1f s; "
                    "following-error trip %.3f deg\n",
                    a.axis.name.c_str(), start / kDeg, target / kDeg, *opt_.jog_by_deg, move.peak_velocity() / kDeg,
                    jog_acc_ / kDeg, move.duration(), l.max_following_error / kDeg);

        if (hardware() && !opt_.yes) {
            std::printf("Only axis '%s' will be enabled. Keep clear of the mount and be ready to cut motor "
                        "power.\nType 'yes' to move: ",
                        a.axis.name.c_str());
            std::fflush(stdout);
            std::string answer;
            std::getline(std::cin, answer);
            if (answer != "yes") {
                std::printf("cancelled\n");
                return 0;
            }
        }

        controller_->post({CommandType::ClearTrajectory, kAllAxes, {}});
        controller_->post({CommandType::Enable, static_cast<std::uint8_t>(j), {}});
        if (!wait_for(3 * kSecond, [&] { return last_.axes[j].state == cia402::State::OperationEnabled; })) {
            std::fprintf(stderr, "jog: %s did not reach Operation Enabled (state %s)\n", a.axis.name.c_str(),
                         cia402::to_string(last_.axes[j].state));
            return 1;
        }

        // Re-read the start: the axis may have settled while enabling. Abort on a jump.
        pump();
        const double start2 = last_.axes[j].act_pos;
        if (std::abs(start2 - start) > l.max_following_error) {
            std::fprintf(stderr, "jog: %s moved %.4f deg while enabling; aborting\n", a.axis.name.c_str(),
                         (start2 - start) / kDeg);
            return 1;
        }

        const nanos t0 = realtime_ns() + 300'000'000;
        const nanos t_end = t0 + static_cast<nanos>(move.duration() * 1e9);
        for (nanos t = t0;; t += 50'000'000) {
            const nanos tp = std::min(t, t_end);
            const auto s = move.at(ns_to_s(tp - t0));
            controller_->post({CommandType::PushPoint, static_cast<std::uint8_t>(j), {tp, s.pos, s.vel}});
            if (tp == t_end) break;
        }
        // Hold the target briefly after the move.
        controller_->post({CommandType::PushPoint, static_cast<std::uint8_t>(j), {t_end + kSecond, target, 0.0}});

        double max_err = 0;
        loop_until(t_end + kSecond, t0, [&] {
            max_err = std::max(max_err, max_err_[j]);
            return !last_.tripped && last_.axes[j].state == cia402::State::OperationEnabled;
        });
        max_err = std::max(max_err, max_err_[j]);
        pump();

        if (last_.tripped || last_.axes[j].state != cia402::State::OperationEnabled) {
            std::fprintf(stderr, "jog: aborted (state %s)\n", cia402::to_string(last_.axes[j].state));
            return 1;
        }
        if (g_interrupts.load() > 0) {
            std::printf("jog interrupted: %s at %.4f deg\n", a.axis.name.c_str(), last_.axes[j].act_pos / kDeg);
            return 1;
        }
        std::printf("jog done: %s at %.4f deg (target %.4f, error %.2f\"), max |act - cmd| %.2f\"\n",
                    a.axis.name.c_str(), last_.axes[j].act_pos / kDeg, target / kDeg,
                    (last_.axes[j].act_pos - target) / kArcsec, max_err / kArcsec);
        return 0;
    }

    // Disable (controlled stop), quick-stop if that fails or on a second Ctrl-C, then stop
    // the RT thread and the bus. True if the drives ended disabled.
    bool shutdown() {
        const int interrupts_at_start = g_interrupts.load();
#if defined(MAXMOUNT_HAVE_ZENOH)
        // Stop taking commands first so nothing can re-enable the drives while stopping.
        if (bridge_) {
            bridge_->stop();
            bridge_.reset();
        }
#endif
        pump();
        bool ok = true;
        if (last_.enabled) {
            std::printf("disabling drives...\n");
            controller_->post({CommandType::Disable, kAllAxes, {}});
            const nanos end = realtime_ns() + 10 * kSecond;
            while (realtime_ns() < end && last_.enabled && g_interrupts.load() <= std::max(interrupts_at_start, 1)) {
                pump();
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            if (last_.enabled) {
                std::printf("quick stop\n");
                controller_->post({CommandType::QuickStop, kAllAxes, {}});
                ok = false;
            }
        }
        // Let the drives see the disable / quick stop before the bus goes down.
        const nanos end = realtime_ns() + 2 * kSecond;
        while (realtime_ns() < end) {
            pump();
            bool any_op = false;
            for (std::size_t i = 0; i < last_.n_axes; ++i) {
                any_op = any_op || last_.axes[i].state == cia402::State::OperationEnabled;
            }
            if (!any_op) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        rt_stop_.store(true);
        if (rt_thread_.joinable()) rt_thread_.join();
        bus_->stop();
        std::printf("stopped after %llu cycles, %llu overruns\n",
                    static_cast<unsigned long long>(loop_->stats().cycles.load()),
                    static_cast<unsigned long long>(loop_->stats().overruns.load()));
        return ok;
    }

    const Options& opt_;
    config::SystemConfig sys_;
    Mode mode_ = Mode::Default;
    int jog_index_ = -1;
    double jog_vel_ = 0, jog_acc_ = 0;

    std::unique_ptr<Fieldbus> bus_;
    canopen::CanopenFieldbus* canopen_ = nullptr;  // in bus_, when there is a CAN bus
    std::unique_ptr<Controller> controller_;
    std::unique_ptr<config::PositionStore> positions_;
    bool position_warned_ = false;
    std::unique_ptr<CyclicLoop> loop_;
    std::thread rt_thread_;
    std::atomic<bool> rt_stop_{false};

#if defined(MAXMOUNT_HAVE_ZENOH)
    std::unique_ptr<bridge::ZenohBridge> bridge_;
#endif
    TelemetrySample last_{};
    bool have_telemetry_ = false;
    std::uint64_t stale_ = 0;
    std::string last_supervise_;
    std::array<double, kMaxAxes> prev_cmd_{}, max_err_{};
    std::array<bool, kMaxAxes> fault_reported_{};
    std::array<CommutationState, kMaxAxes> commutation_seen_{};
    std::array<std::uint32_t, kMaxAxes> hall_checked_{};  // search count last Hall-checked
    std::array<std::uint16_t, kMaxAxes> fault_code_{};
    // Service SDO access (Zenoh thread, and the Hall check): one SDO at a time, with the last
    // value written to each object per axis kept consistent with what the drive holds
    // (check_service_sdo's while_enabled: a data write on an enabled axis is checked against
    // the address select actually in the drive). A client's select-then-access pair is still
    // two requests: another client may come between them.
    std::mutex sdo_mu_;
    std::array<std::map<std::uint16_t, std::uint32_t>, kMaxAxes> sdo_written_{};

    // Under sdo_mu_: a service write, remembered (forgotten if it failed: the drive's value is
    // then unknown).
    bool service_write(std::size_t i, std::uint16_t index, std::uint8_t sub, std::uint32_t value, std::uint8_t size) {
        const bool ok = bus_->write_sdo(i, index, sub, value, size);
        if (sub == 0 && ok) sdo_written_[i][index] = value;
        else if (sub == 0) sdo_written_[i].erase(index);
        return ok;
    }
    std::array<std::uint32_t, kMaxAxes> fault_vendor_{};
    bool trip_reported_ = false;
    // Sun keep-out (keepout_config, keepout_housekeeping).
    static constexpr int kGnssPollS = 10;
    static constexpr int kGnssMaxAgeDays = 30;  // as mount-svc (gnss.site_fix)
    int keepout_az_ = -1, keepout_el_ = -1;
    std::string gnss_cache_;  // empty unless site.source is gpsd
    double gnss_time_ = 0.0;  // time_unix of the fix the controller has
    nanos next_gnss_poll_ = 0;
    mutable bool gnss_stale_warned_ = false;
    nanos keepout_reported_t_ = 0;
    bool keepout_inside_reported_ = false;
};

}  // namespace

int main(int argc, char** argv) {
    const Options opt = parse(argc, argv);
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    config::SystemConfig sys;
    try {
        if (!opt.system_path.empty()) {
            sys = config::load_system_config(opt.system_path);
        } else if (!opt.soem_interface.empty()) {
            sys = adhoc_soem(opt);
        } else {
            sys = builtin_simulation();
        }
        if (!opt.axes.empty()) sys = config::select_axes(sys, opt.axes);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
    if (opt.period_us) sys.cycle = static_cast<nanos>(*opt.period_us) * 1000;
    if (opt.rt_priority) sys.rt_priority = *opt.rt_priority;
    if (opt.rt_cpu) sys.rt_cpu = *opt.rt_cpu;

    try {
        App app(opt, std::move(sys));
        return app.run();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "mount-rt: %s\n", e.what());
        return 1;
    }
}
