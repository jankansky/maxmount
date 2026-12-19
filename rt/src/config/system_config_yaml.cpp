// SPDX-License-Identifier: GPL-3.0-or-later
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>

#include "maxmount/config/drive_descriptor_yaml.hpp"
#include "maxmount/config/system_config.hpp"

namespace maxmount::config {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr std::size_t kMaxSystemAxes = 4;  // matches maxmount::kMaxAxes

[[noreturn]] void fail(const std::string& msg) { throw std::runtime_error("system config: " + msg); }

double to_double(const YAML::Node& n, const std::string& what) {
    if (!n || !n.IsScalar()) fail(what + " must be a number");
    try {
        return n.as<double>();
    } catch (const YAML::Exception&) {
        fail(what + ": '" + n.Scalar() + "' is not a number");
    }
}

long long to_int(const YAML::Node& n, const std::string& what) {
    if (!n || !n.IsScalar()) fail(what + " must be an integer");
    try {
        return n.as<long long>();
    } catch (const YAML::Exception&) {
        fail(what + ": '" + n.Scalar() + "' is not an integer");
    }
}

std::string to_string(const YAML::Node& n, const std::string& what) {
    if (!n || !n.IsScalar()) fail(what + " must be a string");
    return n.Scalar();
}

AxisLimits parse_limits(const YAML::Node& n, const std::string& axis) {
    const std::string p = "axis '" + axis + "' limits.";
    if (!n || !n.IsMap()) fail("axis '" + axis + "' needs a limits mapping");
    AxisLimits l;
    l.min_pos = to_double(n["min_deg"], p + "min_deg") * kDeg;
    l.max_pos = to_double(n["max_deg"], p + "max_deg") * kDeg;
    l.max_vel = to_double(n["max_vel_deg_s"], p + "max_vel_deg_s") * kDeg;
    l.max_acc = to_double(n["max_acc_deg_s2"], p + "max_acc_deg_s2") * kDeg;
    if (n["max_following_error_deg"]) {
        l.max_following_error = to_double(n["max_following_error_deg"], p + "max_following_error_deg") * kDeg;
        if (!(l.max_following_error > 0)) fail(p + "max_following_error_deg must be > 0");
    }
    if (!(l.min_pos < l.max_pos)) fail(p + "min_deg must be below max_deg");
    if (!(l.max_vel > 0) || !(l.max_acc > 0)) fail(p + "max_vel_deg_s and max_acc_deg_s2 must be > 0");
    return l;
}

bool maps(const std::vector<PdoEntry>& list, PdoField f) {
    for (const auto& e : list) {
        if (e.field == f) return true;
    }
    return false;
}

// axes[].homing: see HomingConfig (axis.hpp). Angles in degrees.
HomingConfig parse_homing(const YAML::Node& n, const std::string& axis) {
    const std::string p = "axis '" + axis + "' homing.";
    if (!n.IsMap()) fail("axis '" + axis + "' homing must be a mapping");
    HomingConfig h;
    h.configured = true;
    const YAML::Node f = n["flag"];
    if (f && f.IsScalar() && f.Scalar() == "none") {
        // The reference mark alone; a position hint picks the turn.
        h.flag = false;
        h.use_index = true;
        const std::string dir = n["approach"] ? to_string(n["approach"], p + "approach") : "positive";
        if (dir != "positive" && dir != "negative") fail(p + "approach must be positive or negative");
        h.approach_dir = dir == "positive" ? 1 : -1;
        h.hint_tolerance = n["hint_tolerance_deg"] ? to_double(n["hint_tolerance_deg"], p + "hint_tolerance_deg") * kDeg
                                                   : 10.0 * kDeg;
        if (!(h.hint_tolerance > 0) || !(h.hint_tolerance < 170.0 * kDeg)) {
            fail(p + "hint_tolerance_deg must be in (0, 170): beyond, a wrong turn could pass");
        }
        h.fast_vel = to_double(n["fast_deg_s"], p + "fast_deg_s") * kDeg;
        h.slow_vel = to_double(n["slow_deg_s"], p + "slow_deg_s") * kDeg;
        h.backoff = to_double(n["backoff_deg"], p + "backoff_deg") * kDeg;
        h.max_travel = 360.0 * kDeg;  // not used: the hint bounds the search
        h.index_max_travel = 360.0 * kDeg;
        h.home_pos = n["home_deg"] ? to_double(n["home_deg"], p + "home_deg") * kDeg : 0.0;
        if (!(h.fast_vel > 0) || !(h.slow_vel > 0) || h.slow_vel > h.fast_vel) {
            fail(p + "need 0 < slow_deg_s <= fast_deg_s");
        }
        if (!(h.backoff > 0)) fail(p + "need backoff_deg > 0");
        return h;
    }
    if (!f || !f.IsMap()) fail(p + "flag must be none or a mapping (input_bit, active, active_side, capture)");
    h.input_bit = static_cast<int>(to_int(f["input_bit"], p + "flag.input_bit"));
    if (h.input_bit < 0 || h.input_bit > 31) fail(p + "flag.input_bit must be 0..31");
    const std::string active = f["active"] ? to_string(f["active"], p + "flag.active") : "high";
    if (active != "high" && active != "low") fail(p + "flag.active must be high or low");
    h.active_high = active == "high";
    const std::string side = to_string(f["active_side"], p + "flag.active_side");
    if (side != "positive" && side != "negative") fail(p + "flag.active_side must be positive or negative");
    h.active_side = side == "positive" ? 1 : -1;
    const std::string cap = f["capture"] ? to_string(f["capture"], p + "flag.capture") : "poll";
    if (cap == "touch_probe") h.capture = HomingConfig::Capture::TouchProbe;
    else if (cap != "poll") fail(p + "flag.capture must be poll or touch_probe");
    if (h.capture == HomingConfig::Capture::TouchProbe && !h.active_high) {
        fail(p + "flag.capture touch_probe needs flag.active high (the probe latches the rising edge)");
    }
    // A flag on LSP must not make the drive quick-stop: limit switches off by default then.
    h.limit_switches_off = h.capture == HomingConfig::Capture::TouchProbe;
    if (n["limit_switches_off"]) h.limit_switches_off = n["limit_switches_off"].as<bool>();
    h.use_index = n["index"] && n["index"].as<bool>();
    h.fast_vel = to_double(n["fast_deg_s"], p + "fast_deg_s") * kDeg;
    h.slow_vel = to_double(n["slow_deg_s"], p + "slow_deg_s") * kDeg;
    h.backoff = to_double(n["backoff_deg"], p + "backoff_deg") * kDeg;
    h.max_travel = to_double(n["max_travel_deg"], p + "max_travel_deg") * kDeg;
    h.index_max_travel = n["index_max_travel_deg"]
                             ? to_double(n["index_max_travel_deg"], p + "index_max_travel_deg") * kDeg
                             : 370.0 * kDeg;
    h.home_pos = n["home_deg"] ? to_double(n["home_deg"], p + "home_deg") * kDeg : 0.0;
    if (!(h.fast_vel > 0) || !(h.slow_vel > 0) || h.slow_vel > h.fast_vel) {
        fail(p + "need 0 < slow_deg_s <= fast_deg_s");
    }
    if (!(h.backoff > 0) || !(h.max_travel > h.backoff) || !(h.index_max_travel > 0)) {
        fail(p + "need backoff_deg > 0, max_travel_deg > backoff_deg and index_max_travel_deg > 0");
    }
    return h;
}

// axes[].sim: simulated mechanics and drive servo (load-side units). See sim_plant.hpp.
// axes[].commutation: checks on the drive's motor-start phasing (see CommutationCheck).
CommutationCheck parse_commutation(const YAML::Node& n, const std::string& axis) {
    const std::string p = "axis '" + axis + "' commutation.";
    if (!n.IsMap()) fail("axis '" + axis + "' commutation must be a mapping");
    CommutationCheck c;
    c.configured = true;
    if (n["search_min_s"]) c.search_min_s = to_double(n["search_min_s"], p + "search_min_s");
    if (n["search_min_move_deg"]) c.search_min_move = to_double(n["search_min_move_deg"], p + "search_min_move_deg") * kDeg;
    if (n["runaway_torque"]) c.runaway_torque = static_cast<int>(to_int(n["runaway_torque"], p + "runaway_torque"));
    if (n["runaway_acc_deg_s2"]) c.runaway_acc = to_double(n["runaway_acc_deg_s2"], p + "runaway_acc_deg_s2") * kDeg;
    if (n["runaway_ms"]) c.runaway_s = to_double(n["runaway_ms"], p + "runaway_ms") / 1000.0;
    if (!(c.search_min_s > 0) || !(c.search_min_move >= 0) || c.runaway_torque < 0 || !(c.runaway_acc >= 0) ||
        !(c.runaway_s > 0)) {
        fail(p + "search_min_s and runaway_ms must be > 0, the other values >= 0");
    }
    if (c.runaway_torque > 0 && !(c.runaway_acc > 0)) fail(p + "runaway_torque needs runaway_acc_deg_s2 > 0");
    if (const YAML::Node h = n["hall"]; h && !h.IsNull()) {
        const std::string q = p + "hall.";
        if (!h.IsMap()) fail(p + "hall must be a mapping (bits, theta_address, margin_deg, sectors)");
        const YAML::Node b = h["bits"];
        if (!b || !b.IsSequence() || b.size() != 3) fail(q + "bits must list three 0x60FD bits, most significant first");
        for (std::size_t k = 0; k < 3; ++k) {
            c.hall_bits[k] = static_cast<int>(to_int(b[k], q + "bits"));
            if (c.hall_bits[k] < 0 || c.hall_bits[k] > 31) fail(q + "bits must be 0..31");
        }
        const long long addr = to_int(h["theta_address"], q + "theta_address");
        if (addr <= 0 || addr > 0xFFFF) fail(q + "theta_address must be a 16-bit drive memory address");
        c.theta_address = static_cast<std::uint16_t>(addr);
        c.margin_rad = to_double(h["margin_deg"], q + "margin_deg") * kDeg;
        if (!(c.margin_rad >= 0) || c.margin_rad > kPi / 2) fail(q + "margin_deg must be 0..90");
        const YAML::Node s = h["sectors"];
        if (!s || !s.IsMap()) fail(q + "sectors must map Hall states (\"010\") to [from_deg, to_deg]");
        for (const auto& kv : s) {
            const std::string key = kv.first.Scalar();
            if (key.size() != 3 || key.find_first_not_of("01") != std::string::npos) {
                fail(q + "sectors: '" + key + "' is not a 3-bit Hall state such as \"010\"");
            }
            const int st = std::stoi(key, nullptr, 2);
            const YAML::Node r = kv.second;
            if (!r.IsSequence() || r.size() != 2) fail(q + "sectors." + key + " must be [from_deg, to_deg]");
            const double lo = to_double(r[0], q + "sectors." + key), hi = to_double(r[1], q + "sectors." + key);
            if (!(hi > lo) || hi - lo > 180) fail(q + "sectors." + key + ": need from < to, at most 180 deg apart");
            c.sector_set[st] = true;
            c.sector_lo[st] = lo * kDeg;
            c.sector_hi[st] = hi * kDeg;
        }
        c.hall = true;
    }
    return c;
}

sim::SimPlantParams parse_sim(const YAML::Node& n, const std::string& axis, const AxisEntry& e, nanos cycle) {
    const std::string p = "axis '" + axis + "' sim.";
    if (!n.IsMap()) fail(p.substr(0, p.size() - 1) + " must be a mapping");
    sim::SimPlantParams s;
    if (n["inertia"]) s.inertia = to_double(n["inertia"], p + "inertia");
    if (n["viscous"]) s.viscous = to_double(n["viscous"], p + "viscous");
    if (const YAML::Node f = n["friction"]) {
        if (f["coulomb"]) s.friction_coulomb = to_double(f["coulomb"], p + "friction.coulomb");
        if (f["stiffness"]) s.friction_stiffness = to_double(f["stiffness"], p + "friction.stiffness");
        if (!(s.friction_coulomb >= 0) || !(s.friction_stiffness > 0)) {
            fail(p + "friction: coulomb >= 0 and stiffness > 0");
        }
    }
    if (const YAML::Node t = n["two_mass"]) {
        sim::add_two_mass(s, to_double(t["motor_inertia"], p + "two_mass.motor_inertia"),
                          to_double(t["load_inertia"], p + "two_mass.load_inertia"),
                          to_double(t["stiffness"], p + "two_mass.stiffness"),
                          t["zeta"] ? to_double(t["zeta"], p + "two_mass.zeta") : 0.02);
    }
    if (!(s.inertia > 0)) fail(p + "inertia must be > 0");
    if (const YAML::Node ms = n["modes"]; ms && !ms.IsNull()) {
        if (!ms.IsSequence()) fail(p + "modes must be a list");
        for (const auto& m : ms) {
            sim::SimMode mode;
            mode.freq_hz = to_double(m["freq_hz"], p + "modes.freq_hz");
            if (m["zeta"]) mode.zeta = to_double(m["zeta"], p + "modes.zeta");
            if (m["motor"]) mode.motor = to_double(m["motor"], p + "modes.motor");
            if (m["load"]) mode.load = to_double(m["load"], p + "modes.load");
            if (!(mode.freq_hz > 0) || !(mode.zeta >= 0 && mode.zeta < 1)) fail(p + "modes: freq_hz > 0 and 0 <= zeta < 1");
            s.modes.push_back(mode);
        }
    }
    if (const YAML::Node v = n["servo"]) {
        if (v["kp_pos"]) s.kp_pos = to_double(v["kp_pos"], p + "servo.kp_pos");
        if (v["kv"]) s.kv = to_double(v["kv"], p + "servo.kv");
        if (v["ki_speed"]) s.ki_speed = to_double(v["ki_speed"], p + "servo.ki_speed");
        if (v["accel_ff"]) s.accel_ff = to_double(v["accel_ff"], p + "servo.accel_ff");
        if (v["speed_feedback"]) {
            const std::string fb = to_string(v["speed_feedback"], p + "servo.speed_feedback");
            if (fb != "motor" && fb != "load") fail(p + "servo.speed_feedback must be motor or load");
            s.speed_on_load = fb == "load";
        }
        if (v["torque_limit"]) s.torque_limit = to_double(v["torque_limit"], p + "servo.torque_limit");
        if (v["rated_torque"]) s.rated_torque = to_double(v["rated_torque"], p + "servo.rated_torque");
        if (!(s.torque_limit > 0) || !(s.rated_torque > 0)) fail(p + "servo: torque_limit and rated_torque must be > 0");
    }
    const double fs = 1e9 / static_cast<double>(cycle);
    if (const YAML::Node fs_node = n["filters"]; fs_node && !fs_node.IsNull()) {
        if (!fs_node.IsSequence()) fail(p + "filters must be a list");
        for (const auto& f : fs_node) {
            const std::string type = to_string(f["type"], p + "filters.type");
            const double hz = to_double(f["freq_hz"], p + "filters.freq_hz");
            const double q = f["q"] ? to_double(f["q"], p + "filters.q") : 0.707;
            if (!(hz > 0 && hz < fs / 2) || !(q > 0)) fail(p + "filters: 0 < freq_hz < fs/2 and q > 0");
            if (type == "notch") s.filters.push_back(sim::biquad_notch(hz, q, fs));
            else if (type == "lowpass") s.filters.push_back(sim::biquad_lowpass(hz, q, fs));
            else fail(p + "filters.type must be notch or lowpass");
        }
    }
    s.counts_per_rad = std::abs(e.axis.counts_per_rad);
    if (n["motor_counts_per_rev"]) {
        s.motor_counts_per_rad = to_double(n["motor_counts_per_rev"], p + "motor_counts_per_rev") / (2 * kPi);
    }
    if (n["substeps"]) s.substeps = static_cast<int>(to_int(n["substeps"], p + "substeps"));
    if (const YAML::Node z = n["noise"]) {
        if (z["encoder_counts"]) s.encoder_noise_counts = to_double(z["encoder_counts"], p + "noise.encoder_counts");
        if (z["motor_encoder_counts"]) {
            s.motor_encoder_noise_counts = to_double(z["motor_encoder_counts"], p + "noise.motor_encoder_counts");
        }
        if (z["torque"]) s.torque_noise = to_double(z["torque"], p + "noise.torque");
    }
    s.seed = std::hash<std::string>{}(axis) | 1;
    return s;
}

// `sun_keepout:` (on by default), its radius from tracking.sun_min_sep_deg and its site from
// `site:` (the sections mount-svc reads; mount-rt only takes what the keep-out needs).
void parse_sun_keepout(const YAML::Node& root, SystemConfig& sys) {
    SunKeepoutSettings& k = sys.sun_keepout;
    if (const YAML::Node n = root["sun_keepout"]; n && !n.IsNull()) {
        if (!n.IsMap()) fail("sun_keepout must be a mapping (enabled, site_file)");
        if (n["enabled"]) k.enabled = n["enabled"].as<bool>();
        if (n["site_file"] && !n["site_file"].IsNull()) k.gnss_cache = to_string(n["site_file"], "sun_keepout.site_file");
    }
    if (const YAML::Node t = root["tracking"]; t && t.IsMap() && t["sun_min_sep_deg"]) {
        k.radius = to_double(t["sun_min_sep_deg"], "tracking.sun_min_sep_deg") * kDeg;
    }
    if (!(k.radius > 0.0) || !(k.radius <= 80.0 * kDeg)) fail("tracking.sun_min_sep_deg must be in (0, 80]");
    if (const YAML::Node s = root["site"]; s && s.IsMap()) {
        if (s["source"] && s["source"].IsScalar() && s["source"].Scalar() == "gpsd") {
            k.site_from_gnss = true;  // as mount-svc: a fix from gpsd replaces any coordinates given
        } else if (s["latitude_deg"] && !s["latitude_deg"].IsNull() && s["longitude_deg"] &&
                   !s["longitude_deg"].IsNull()) {
            const double lat = to_double(s["latitude_deg"], "site.latitude_deg");
            const double lon = to_double(s["longitude_deg"], "site.longitude_deg");
            if (!(std::abs(lat) <= 90.0) || !(std::abs(lon) <= 360.0)) fail("site latitude/longitude out of range");
            k.has_site = true;
            k.latitude = lat * kDeg;
            k.longitude = lon * kDeg;
        }
    }
    if (k.enabled && !sys.kinematics.empty() && sys.kinematics != "altaz" && sys.kinematics != "altaz_over_the_top") {
        fail("sun_keepout supports kinematics altaz and altaz_over_the_top, not '" + sys.kinematics +
             "' (sun_keepout: {enabled: false} to run without it)");
    }
}

}  // namespace

std::string default_gnss_cache_path() {
    if (const char* x = std::getenv("XDG_CACHE_HOME"); x && *x) return std::string(x) + "/maxmount/site-gnss.json";
    if (const char* h = std::getenv("HOME"); h && *h) return std::string(h) + "/.cache/maxmount/site-gnss.json";
    return {};
}

std::optional<GnssSite> load_gnss_site(const std::string& path) {
    if (path.empty()) return std::nullopt;
    try {
        const YAML::Node n = YAML::LoadFile(path);  // JSON is YAML
        if (!n.IsMap() || !n["latitude_deg"] || !n["longitude_deg"]) return std::nullopt;
        GnssSite g;
        const double lat = n["latitude_deg"].as<double>();
        const double lon = n["longitude_deg"].as<double>();
        if (!(std::abs(lat) <= 90.0) || !(std::abs(lon) <= 360.0)) return std::nullopt;
        g.latitude = lat * kDeg;
        g.longitude = lon * kDeg;
        g.time_unix = n["time_unix"] ? n["time_unix"].as<double>() : 0.0;
        return g;
    } catch (const YAML::Exception&) {
        return std::nullopt;
    }
}

const AxisEntry* SystemConfig::find_axis(const std::string& axis_name) const {
    for (const auto& a : axes) {
        if (a.axis.name == axis_name) return &a;
    }
    return nullptr;
}

SystemConfig parse_system_config(const std::string& yaml_text, const std::string& drives_dir) {
    YAML::Node root;
    try {
        root = YAML::Load(yaml_text);
    } catch (const YAML::Exception& e) {
        fail(std::string("YAML syntax error: ") + e.what());
    }
    if (!root.IsMap()) fail("top level must be a mapping");

    SystemConfig sys;
    sys.name = root["system"] ? to_string(root["system"], "system") : "";

    const YAML::Node fb = root["fieldbus"];
    if (!fb || !fb.IsMap()) fail("missing fieldbus section");
    sys.backend = to_string(fb["backend"], "fieldbus.backend");
    if (sys.backend != "sim" && sys.backend != "soem" && sys.backend != "canopen") {
        fail("fieldbus.backend must be 'sim', 'soem' or 'canopen'");
    }
    if (sys.backend != "sim") sys.interface = to_string(fb["interface"], "fieldbus.interface");
    if (sys.backend == "canopen") sys.can_interface = sys.interface;
    if (const YAML::Node c = fb["canopen"]; c && !c.IsNull()) {  // a CAN bus beside EtherCAT
        if (sys.backend != "soem") fail("fieldbus.canopen is for a CAN bus beside EtherCAT (backend soem)");
        sys.can_interface = to_string(c["interface"], "fieldbus.canopen.interface");
    }
    if (fb["cycle_us"]) {
        const long long us = to_int(fb["cycle_us"], "fieldbus.cycle_us");
        if (us < 100 || us > 100'000) fail("fieldbus.cycle_us must be 100..100000");
        sys.cycle = us * 1000;
    }

    if (const YAML::Node rt = root["realtime"]) {
        if (rt["cpu"]) sys.rt_cpu = static_cast<int>(to_int(rt["cpu"], "realtime.cpu"));
        if (rt["priority"]) sys.rt_priority = static_cast<int>(to_int(rt["priority"], "realtime.priority"));
        if (rt["command_lead_us"]) sys.command_lead = to_int(rt["command_lead_us"], "realtime.command_lead_us") * 1000;
    }

    if (const YAML::Node z = root["zenoh"]; z && !z.IsNull()) {
        if (!z.IsMap()) fail("zenoh must be a mapping");
        ZenohConfig& zc = sys.zenoh;
        zc.enabled = z["enabled"] ? z["enabled"].as<bool>() : true;
        if (z["site"]) zc.site = to_string(z["site"], "zenoh.site");
        if (zc.site.empty() || zc.site.find_first_of("/*$?#") != std::string::npos) {
            fail("zenoh.site must be a non-empty name without / * $ ? #");
        }
        if (z["config"] && !z["config"].IsNull()) zc.config_file = to_string(z["config"], "zenoh.config");
        if (z["mode"]) zc.mode = to_string(z["mode"], "zenoh.mode");
        if (zc.mode != "peer" && zc.mode != "client" && zc.mode != "router") {
            fail("zenoh.mode must be peer, client or router");
        }
        auto list = [](const YAML::Node& n, const char* what) {
            std::vector<std::string> out;
            if (!n || n.IsNull()) return out;
            if (!n.IsSequence()) fail(std::string(what) + " must be a list");
            for (const auto& e : n) out.push_back(to_string(e, what));
            return out;
        };
        zc.connect = list(z["connect"], "zenoh.connect");
        zc.listen = list(z["listen"], "zenoh.listen");
        if (z["multicast_scouting"]) zc.multicast_scouting = z["multicast_scouting"].as<bool>();
        if (z["publish_raw"]) zc.publish_raw = z["publish_raw"].as<bool>();
    }

    if (root["kinematics"]) sys.kinematics = to_string(root["kinematics"], "kinematics");
    parse_sun_keepout(root, sys);

    const YAML::Node axes = root["axes"];
    if (!axes || !axes.IsSequence() || axes.size() == 0) fail("axes must be a non-empty list");
    if (axes.size() > kMaxSystemAxes) fail("at most 4 axes are supported");

    std::set<std::string> names;
    std::set<int> positions;
    std::set<int> nodes;
    std::size_t simulated = 0;
    for (const auto& n : axes) {
        AxisEntry e;
        e.axis.name = to_string(n["name"], "axis name");
        const std::string& nm = e.axis.name;
        if (!names.insert(nm).second) fail("duplicate axis name '" + nm + "'");

        e.drive = to_string(n["drive"], "axis '" + nm + "' drive");
        e.simulated = sys.backend == "sim" || (n["simulated"] && n["simulated"].as<bool>());
        if (e.simulated && sys.backend != "sim") ++simulated;
        e.bus = e.simulated ? "sim" : n["bus"] ? to_string(n["bus"], "axis '" + nm + "' bus") : sys.backend;
        if (e.bus != "sim" && e.bus != sys.backend && !(e.bus == "canopen" && !sys.can_interface.empty())) {
            fail("axis '" + nm + "' bus '" + e.bus + "' is not configured (fieldbus.backend, fieldbus.canopen)");
        }
        if (e.bus == "soem" || n["bus_position"]) {
            e.bus_position = static_cast<int>(to_int(n["bus_position"], "axis '" + nm + "' bus_position"));
            if (e.bus_position < 0) fail("axis '" + nm + "' bus_position must be >= 0");
        }
        if (e.bus == "soem" && !positions.insert(e.bus_position).second) {
            fail("axis '" + nm + "' shares a bus_position with another axis");
        }
        if (e.bus == "canopen") {
            e.node = static_cast<int>(to_int(n["node"], "axis '" + nm + "' node"));
            if (e.node < 1 || e.node > 127) fail("axis '" + nm + "' node must be 1..127");
            if (!nodes.insert(e.node).second) fail("axis '" + nm + "' shares a CANopen node id with another axis");
        }

        if (const YAML::Node c = n["counts_per_rev"]; c && !c.IsNull()) {
            e.counts_per_rev = to_double(c, "axis '" + nm + "' counts_per_rev");
            if (!(e.counts_per_rev > 0)) fail("axis '" + nm + "' counts_per_rev must be > 0");
            e.scaled = true;
        }
        const bool invert = n["invert"] && n["invert"].as<bool>();
        // Unscaled axes report raw drive counts as if they were radians (monitor mode only).
        e.axis.counts_per_rad = (e.scaled ? e.counts_per_rev / (2 * kPi) : 1.0) * (invert ? -1.0 : 1.0);
        if (n["offset_deg"]) e.axis.offset_rad = to_double(n["offset_deg"], "axis '" + nm + "' offset_deg") * kDeg;
        e.axis.limits = parse_limits(n["limits"], nm);
        e.axis.vel_units_per_rad_s = 0.0;  // velocity feedforward is not configured yet
        if (const YAML::Node h = n["homing"]; h && !h.IsNull()) e.axis.homing = parse_homing(h, nm);
        if (const YAML::Node b = n["brake"]; b && !b.IsNull()) {
            // The drive operates the brake (its setup assigns the output and delays); mount-rt
            // waits release_ms after Operation Enabled before moving, and can release it alone.
            if (!b.IsMap()) fail("axis '" + nm + "' brake must be a mapping (release_ms)");
            e.axis.brake.configured = true;
            if (b["release_ms"]) e.axis.brake.release_s = to_double(b["release_ms"], "axis '" + nm + "' brake.release_ms") / 1000.0;
            if (!(e.axis.brake.release_s >= 0) || e.axis.brake.release_s > 5.0) {
                fail("axis '" + nm + "' brake.release_ms must be 0..5000");
            }
        }
        if (const YAML::Node c = n["commutation"]; c && !c.IsNull()) {
            e.axis.commutation = parse_commutation(c, nm);
        }
        if (const YAML::Node s = n["sim"]; s && !s.IsNull()) {
            e.sim = parse_sim(s, nm, e, sys.cycle);
            e.has_sim = true;
            if (const YAML::Node st = s["streaming"]; st && !st.IsNull()) {
                const std::string p = "axis '" + nm + "' sim.streaming";
                if (sys.backend != "sim") fail(p + " needs fieldbus.backend 'sim'");
                if (!st.IsMap()) fail(p + " must be a mapping");
                e.sim_streaming = true;
                if (st["clock_ppm"]) e.sim_stream_ppm = to_double(st["clock_ppm"], p + ".clock_ppm");
                if (const YAML::Node l = st["latency_ms"]) {
                    if (!l.IsSequence() || l.size() != 2) fail(p + ".latency_ms must be [min, max]");
                    e.sim_stream_latency_min_s = to_double(l[0], p + ".latency_ms") * 1e-3;
                    e.sim_stream_latency_max_s = to_double(l[1], p + ".latency_ms") * 1e-3;
                    if (!(e.sim_stream_latency_min_s >= 0) || !(e.sim_stream_latency_max_s >= e.sim_stream_latency_min_s) ||
                        e.sim_stream_latency_max_s > 0.02) {
                        fail(p + ".latency_ms must be 0 <= min <= max <= 20");
                    }
                }
                if (!(std::abs(e.sim_stream_ppm) <= 1000)) fail(p + ".clock_ppm must be within +-1000");
            }
            // The simulated flag and reference mark (drive counts, so through the axis scaling).
            const auto counts = [&](double deg) { return (deg * kDeg - e.axis.offset_rad) * e.axis.counts_per_rad; };
            const HomingConfig& hc = e.axis.homing;
            if (s["home_flag_deg"]) {
                if (!hc.configured || !hc.flag) {
                    fail("axis '" + nm + "' sim.home_flag_deg needs a homing section with a flag");
                }
                sim::SimSensorParams& ss = e.sim_sensors;
                ss.flag = true;
                ss.flag_edge = counts(to_double(s["home_flag_deg"], "axis '" + nm + "' sim.home_flag_deg"));
                ss.active_side = (hc.active_side > 0) == (e.axis.counts_per_rad > 0) ? 1 : -1;
                ss.input_bit = hc.input_bit;
                ss.active_high = hc.active_high;
                ss.flag_on_lsp = hc.capture == HomingConfig::Capture::TouchProbe;
            }
            if (s["index_every_deg"]) {
                const double every = to_double(s["index_every_deg"], "axis '" + nm + "' sim.index_every_deg");
                if (!(every > 0)) fail("axis '" + nm + "' sim.index_every_deg must be > 0");
                e.sim_sensors.index_period = std::abs(every * kDeg * e.axis.counts_per_rad);
                const double phase = s["index_phase_deg"] ? to_double(s["index_phase_deg"], "axis '" + nm + "' sim.index_phase_deg") : 0.0;
                e.sim_sensors.index_phase = counts(phase);
            }
        }

        const std::string path = (std::filesystem::path(drives_dir) / (e.drive + ".yaml")).string();
        e.descriptor = load_drive_descriptor(path);
        if (e.bus == "canopen" && !e.descriptor.canopen_pvt) {
            fail("axis '" + nm + "' is on the CAN bus: drive '" + e.drive + "' needs profile canopen_pvt");
        }
        if (e.bus == "soem" && e.descriptor.canopen_pvt) {
            fail("axis '" + nm + "' is on EtherCAT: drive '" + e.drive + "' is a CANopen (canopen_pvt) descriptor");
        }
        if (e.bus == "canopen" && e.axis.homing.configured) {
            fail("axis '" + nm + "': homing is not available on CANopen axes yet");
        }
        // The drive's own brake report (0x2102) if it is in the PDOs; the simulator has it.
        e.axis.brake.status_mapped = e.axis.brake.configured &&
                                     (e.simulated || maps(e.descriptor.tx_pdo, PdoField::BrakeStatus));
        // Homing reads the flag from 0x60FD and, with touch probes, 0x60B8-0x60BC: a drive whose
        // PDOs are configured must map them (the simulator exchanges every object).
        if (e.axis.homing.configured && e.bus == "soem") {
            const DriveDescriptor& d = e.descriptor;
            const HomingConfig& hc = e.axis.homing;
            std::string missing;
            if (hc.flag && !maps(d.tx_pdo, PdoField::DigitalInputs)) missing += " digital_inputs";
            const bool probe1 = hc.capture == HomingConfig::Capture::TouchProbe;
            if (probe1 || hc.use_index || hc.limit_switches_off) {
                if (!maps(d.rx_pdo, PdoField::TouchProbeFunction)) missing += " touch_probe_function";
            }
            if (probe1 || hc.use_index) {
                if (!maps(d.tx_pdo, PdoField::TouchProbeStatus)) missing += " touch_probe_status";
            }
            if (probe1 && !maps(d.tx_pdo, PdoField::TouchProbe1)) missing += " touch_probe_1";
            if (hc.use_index && !maps(d.tx_pdo, PdoField::TouchProbe2)) missing += " touch_probe_2";
            if (!missing.empty()) {
                fail("axis '" + nm + "' homing needs these PDO fields in drive '" + e.drive + "':" + missing);
            }
        }
        sys.axes.push_back(std::move(e));
    }
    if (sys.backend != "sim" && simulated == sys.axes.size()) {
        fail("every axis is simulated: use fieldbus.backend sim");
    }
    return sys;
}

SystemConfig load_system_config(const std::string& path, std::string drives_dir) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("system config: cannot open " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    if (drives_dir.empty()) {
        const auto systems = std::filesystem::absolute(path).parent_path().parent_path();
        drives_dir = (systems.parent_path() / "drives").string();
    }
    try {
        return parse_system_config(ss.str(), drives_dir);
    } catch (const std::runtime_error& e) {
        throw std::runtime_error(path + ": " + e.what());
    }
}

SystemConfig select_axes(const SystemConfig& sys, const std::vector<std::string>& names) {
    for (const auto& n : names) {
        if (!sys.find_axis(n)) fail("no axis named '" + n + "'");
    }
    SystemConfig out = sys;
    out.axes.clear();
    for (const auto& a : sys.axes) {
        for (const auto& n : names) {
            if (a.axis.name == n) {
                out.axes.push_back(a);
                break;
            }
        }
    }
    return out;
}

}  // namespace maxmount::config
