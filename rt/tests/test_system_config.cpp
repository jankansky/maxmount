// SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "maxmount/config/system_config.hpp"

using namespace maxmount;
using namespace maxmount::config;

namespace {
constexpr double kPi = 3.14159265358979323846;
const std::string kDrives = MAXMOUNT_CONFIG_DIR "/drives";

const char* kTwoAxes = R"(
system: test
fieldbus: {backend: soem, interface: eth0, cycle_us: 1000}
realtime: {cpu: 3, priority: 70, command_lead_us: 1500}
axes:
  - name: az
    drive: technosoft_ipos4808_bx_cat
    bus_position: 0
    counts_per_rev: 1000000
    invert: true
    offset_deg: 90
    limits: {min_deg: -270, max_deg: 270, max_vel_deg_s: 30, max_acc_deg_s2: 20, max_following_error_deg: 0.5}
  - name: el
    drive: sim_cia402
    bus_position: 1
    counts_per_rev: null
    limits: {min_deg: -45, max_deg: 180, max_vel_deg_s: 10, max_acc_deg_s2: 10}
)";
}  // namespace

TEST(SystemConfig, ParsesAxesScalingAndDescriptors) {
    const SystemConfig s = parse_system_config(kTwoAxes, kDrives);
    EXPECT_EQ(s.name, "test");
    EXPECT_EQ(s.backend, "soem");
    EXPECT_EQ(s.interface, "eth0");
    EXPECT_EQ(s.cycle, 1'000'000);
    EXPECT_EQ(s.rt_cpu, 3);
    EXPECT_EQ(s.rt_priority, 70);
    EXPECT_EQ(s.command_lead, 1'500'000);
    ASSERT_EQ(s.axes.size(), 2u);

    const AxisEntry& az = s.axes[0];
    EXPECT_TRUE(az.scaled);
    EXPECT_NEAR(az.axis.counts_per_rad, -1e6 / (2 * kPi), 1e-6);  // inverted
    EXPECT_NEAR(az.axis.offset_rad, kPi / 2, 1e-12);
    EXPECT_NEAR(az.axis.limits.max_vel, 30 * kPi / 180, 1e-12);
    EXPECT_NEAR(az.axis.limits.max_following_error, 0.5 * kPi / 180, 1e-12);
    EXPECT_EQ(az.descriptor.vendor_id, 0x000001A3u);

    const AxisEntry& el = s.axes[1];
    EXPECT_FALSE(el.scaled);
    EXPECT_DOUBLE_EQ(el.axis.counts_per_rad, 1.0);
    EXPECT_TRUE(std::isinf(el.axis.limits.max_following_error));
    EXPECT_EQ(el.bus_position, 1);

    EXPECT_EQ(s.find_axis("el"), &s.axes[1]);
    EXPECT_EQ(s.find_axis("ra"), nullptr);
}

TEST(SystemConfig, SelectAxesKeepsSystemOrder) {
    const SystemConfig s = parse_system_config(kTwoAxes, kDrives);
    const SystemConfig one = select_axes(s, {"el"});
    ASSERT_EQ(one.axes.size(), 1u);
    EXPECT_EQ(one.axes[0].axis.name, "el");
    EXPECT_EQ(select_axes(s, {"el", "az"}).axes[0].axis.name, "az");
    EXPECT_THROW(select_axes(s, {"ha"}), std::runtime_error);
}

TEST(SystemConfig, SimulatedAxesBesideTheBus) {
    std::string y = kTwoAxes;
    y.replace(y.find("    bus_position: 1\n"), 20, "    bus_position: 0\n    simulated: true\n");
    const SystemConfig s = parse_system_config(y, kDrives);  // a simulated axis may share a position
    EXPECT_FALSE(s.axes[0].simulated);
    EXPECT_TRUE(s.axes[1].simulated);

    std::string all = y;
    all.replace(all.find("    bus_position: 0\n"), 20, "    bus_position: 0\n    simulated: true\n");
    EXPECT_THROW(parse_system_config(all, kDrives), std::runtime_error);  // nothing left on the bus

    std::string sim = kTwoAxes;
    sim.replace(sim.find("backend: soem, interface: eth0"), 30, "backend: sim");
    const SystemConfig ss = parse_system_config(sim, kDrives);
    EXPECT_TRUE(ss.axes[0].simulated && ss.axes[1].simulated);
}

TEST(SystemConfig, RejectsMistakes) {
    auto bad = [](const std::string& yaml) {
        EXPECT_THROW(parse_system_config(yaml, kDrives), std::runtime_error) << yaml;
    };
    const std::string axis =
        "  - {name: az, drive: sim_cia402, bus_position: 0, limits: {min_deg: -1, max_deg: 1, "
        "max_vel_deg_s: 1, max_acc_deg_s2: 1}}\n";
    EXPECT_NO_THROW(parse_system_config("fieldbus: {backend: sim}\naxes:\n" + axis, kDrives));
    bad("fieldbus: {backend: can}\naxes:\n" + axis);
    bad("fieldbus: {backend: soem}\naxes:\n" + axis);  // no interface
    bad("fieldbus: {backend: sim}\naxes: []\n");
    bad("fieldbus: {backend: sim}\naxes:\n" + axis + axis);  // duplicate name
    bad("fieldbus: {backend: sim}\naxes:\n  - {name: az, drive: no_such_drive, bus_position: 0, limits: "
        "{min_deg: -1, max_deg: 1, max_vel_deg_s: 1, max_acc_deg_s2: 1}}\n");
    bad("fieldbus: {backend: sim}\naxes:\n  - {name: az, drive: sim_cia402, bus_position: 0, limits: "
        "{min_deg: 1, max_deg: -1, max_vel_deg_s: 1, max_acc_deg_s2: 1}}\n");
}

TEST(SystemConfig, RepositorySystemsLoad) {
    const SystemConfig ref = load_system_config(MAXMOUNT_CONFIG_DIR "/systems/maxmount-reference/system.yaml");
    EXPECT_EQ(ref.backend, "soem");
    ASSERT_EQ(ref.axes.size(), 2u);
    EXPECT_EQ(ref.axes[0].axis.name, "az");
    const SystemConfig sim = load_system_config(MAXMOUNT_CONFIG_DIR "/systems/sim-altaz/system.yaml");
    EXPECT_EQ(sim.backend, "sim");
    EXPECT_TRUE(sim.axes[0].scaled);
    for (const char* name : {"bench-el-can", "bench-el-vcan", "bench-mixed"}) {
        const SystemConfig b = load_system_config(std::string(MAXMOUNT_CONFIG_DIR "/systems/") + name + "/system.yaml");
        EXPECT_EQ(b.find_axis("el")->bus, "canopen") << name;
        EXPECT_EQ(b.find_axis("el")->node, 2) << name;
    }
    EXPECT_EQ(load_system_config(MAXMOUNT_CONFIG_DIR "/systems/bench-el-vcan/system.yaml").can_interface, "vcan0");
}

TEST(SystemConfig, SunKeepout) {
    // Default: on, 30 deg, no site.
    const SystemConfig plain = parse_system_config(kTwoAxes, kDrives);
    EXPECT_TRUE(plain.sun_keepout.enabled);
    EXPECT_NEAR(plain.sun_keepout.radius, 30 * kPi / 180, 1e-12);
    EXPECT_FALSE(plain.sun_keepout.has_site);
    EXPECT_FALSE(plain.sun_keepout.site_from_gnss);

    // Made-up site; radius from tracking.sun_min_sep_deg.
    const SystemConfig fixed = parse_system_config(
        std::string(kTwoAxes) + "kinematics: altaz_over_the_top\nsite: {latitude_deg: -12.5, longitude_deg: 33.0}\n"
                                "tracking: {sun_min_sep_deg: 40}\n",
        kDrives);
    EXPECT_EQ(fixed.kinematics, "altaz_over_the_top");
    EXPECT_TRUE(fixed.sun_keepout.has_site);
    EXPECT_NEAR(fixed.sun_keepout.latitude, -12.5 * kPi / 180, 1e-12);
    EXPECT_NEAR(fixed.sun_keepout.longitude, 33.0 * kPi / 180, 1e-12);
    EXPECT_NEAR(fixed.sun_keepout.radius, 40 * kPi / 180, 1e-12);

    const SystemConfig gnss = parse_system_config(
        std::string(kTwoAxes) + "site: {source: gpsd, gpsd_host: localhost}\nsun_keepout: {site_file: /x/site.json}\n",
        kDrives);
    EXPECT_TRUE(gnss.sun_keepout.site_from_gnss);
    EXPECT_FALSE(gnss.sun_keepout.has_site);
    EXPECT_EQ(gnss.sun_keepout.gnss_cache, "/x/site.json");

    const SystemConfig off = parse_system_config(std::string(kTwoAxes) + "sun_keepout: {enabled: false}\n", kDrives);
    EXPECT_FALSE(off.sun_keepout.enabled);

    EXPECT_THROW(parse_system_config(std::string(kTwoAxes) + "kinematics: equatorial\n", kDrives), std::runtime_error);
    EXPECT_NO_THROW(parse_system_config(std::string(kTwoAxes) + "kinematics: equatorial\nsun_keepout: {enabled: false}\n",
                                        kDrives));
    EXPECT_THROW(parse_system_config(std::string(kTwoAxes) + "tracking: {sun_min_sep_deg: 0}\n", kDrives),
                 std::runtime_error);
    EXPECT_THROW(parse_system_config(std::string(kTwoAxes) + "site: {latitude_deg: 95, longitude_deg: 0}\n", kDrives),
                 std::runtime_error);

    // Every system in the repository has a site or gpsd, and the keep-out on.
    for (const char* name : {"maxmount-reference", "bench-az", "bench-el", "bench-optics", "sim-altaz"}) {
        const SystemConfig s = load_system_config(std::string(MAXMOUNT_CONFIG_DIR "/systems/") + name + "/system.yaml");
        EXPECT_TRUE(s.sun_keepout.enabled) << name;
        EXPECT_TRUE(s.sun_keepout.has_site || s.sun_keepout.site_from_gnss) << name;
        EXPECT_NEAR(s.sun_keepout.radius, 30 * kPi / 180, 1e-12) << name;
    }
}

TEST(SystemConfig, GnssSiteCache) {
    const auto dir = std::filesystem::temp_directory_path() / "maxmount-test-gnss";
    std::filesystem::create_directories(dir);
    const std::string path = (dir / "site-gnss.json").string();
    {
        std::ofstream f(path);
        f << R"({"latitude_deg": 12.5, "longitude_deg": -45.25, "height_m": 3.0, "n_fixes": 10,
                 "eph_m": 2.5, "time_unix": 1800000000.5, "source": "gpsd"})";
    }
    const auto g = load_gnss_site(path);
    ASSERT_TRUE(g.has_value());
    EXPECT_NEAR(g->latitude, 12.5 * kPi / 180, 1e-12);
    EXPECT_NEAR(g->longitude, -45.25 * kPi / 180, 1e-12);
    EXPECT_DOUBLE_EQ(g->time_unix, 1800000000.5);
    EXPECT_FALSE(load_gnss_site((dir / "missing.json").string()).has_value());
    {
        std::ofstream f(path);
        f << "{\"latitude_deg\": 123, \"longitude_deg\": 0}";
    }
    EXPECT_FALSE(load_gnss_site(path).has_value());
    std::filesystem::remove_all(dir);
}

TEST(SystemConfig, ParsesZenohSection) {
    const std::string axis =
        "axes:\n  - {name: az, drive: sim_cia402, bus_position: 0, limits: {min_deg: -1, max_deg: 1, "
        "max_vel_deg_s: 1, max_acc_deg_s2: 1}}\n";
    const SystemConfig none = parse_system_config("fieldbus: {backend: sim}\n" + axis, kDrives);
    EXPECT_FALSE(none.zenoh.enabled);

    const SystemConfig z = parse_system_config(
        "fieldbus: {backend: sim}\nzenoh: {site: lab, mode: client, connect: [tcp/10.0.0.2:7447], "
        "multicast_scouting: false, publish_raw: false}\n" + axis,
        kDrives);
    EXPECT_TRUE(z.zenoh.enabled);
    EXPECT_EQ(z.zenoh.site, "lab");
    EXPECT_EQ(z.zenoh.mode, "client");
    ASSERT_EQ(z.zenoh.connect.size(), 1u);
    EXPECT_EQ(z.zenoh.connect[0], "tcp/10.0.0.2:7447");
    EXPECT_FALSE(z.zenoh.multicast_scouting);
    EXPECT_FALSE(z.zenoh.publish_raw);

    EXPECT_THROW(parse_system_config("fieldbus: {backend: sim}\nzenoh: {site: a/b}\n" + axis, kDrives),
                 std::runtime_error);
    EXPECT_THROW(parse_system_config("fieldbus: {backend: sim}\nzenoh: {mode: mesh}\n" + axis, kDrives),
                 std::runtime_error);
}

TEST(SystemConfig, HomingAndItsSimulatedSensors) {
    constexpr double kDeg = kPi / 180.0;
    const SystemConfig s = load_system_config(MAXMOUNT_CONFIG_DIR "/systems/sim-altaz/system.yaml");
    const AxisEntry& az = *s.find_axis("az");
    const HomingConfig& h = az.axis.homing;
    ASSERT_TRUE(h.configured);
    EXPECT_FALSE(h.flag);  // the reference mark alone
    EXPECT_TRUE(h.use_index);
    EXPECT_EQ(h.approach_dir, 1);
    EXPECT_NEAR(h.hint_tolerance, 10 * kDeg, 1e-12);
    EXPECT_FALSE(h.limit_switches_off);
    EXPECT_NEAR(h.slow_vel, 0.5 * kDeg, 1e-12);
    const double cpr = az.counts_per_rev / (2 * kPi);
    EXPECT_FALSE(az.sim_sensors.flag);
    EXPECT_NEAR(az.sim_sensors.index_period, az.counts_per_rev, 1e-6);
    EXPECT_NEAR(az.sim_sensors.index_phase, 4 * kDeg * cpr, 1e-6);
    EXPECT_FALSE(s.find_axis("el")->axis.homing.configured);

    // An inverted axis: the flag's side and edge in drive counts follow the sign.
    std::string y = R"(
fieldbus: {backend: sim}
axes:
  - name: az
    drive: sim_cia402
    bus_position: 0
    counts_per_rev: 3600
    invert: true
    offset_deg: 10
    limits: {min_deg: -270, max_deg: 270, max_vel_deg_s: 30, max_acc_deg_s2: 20}
    homing:
      flag: {input_bit: 2, active_side: positive}
      fast_deg_s: 5
      slow_deg_s: 1
      backoff_deg: 2
      max_travel_deg: 300
    sim: {home_flag_deg: 40}
)";
    const SystemConfig inv = parse_system_config(y, kDrives);
    const AxisEntry& a = inv.axes[0];
    EXPECT_EQ(a.axis.homing.capture, HomingConfig::Capture::Poll);
    EXPECT_FALSE(a.axis.homing.limit_switches_off);
    EXPECT_FALSE(a.axis.homing.use_index);
    EXPECT_NEAR(a.sim_sensors.flag_edge, -300.0, 1e-9);  // (40 - 10) deg x -10 counts/deg
    EXPECT_EQ(a.sim_sensors.active_side, -1);
}

TEST(SystemConfig, HomingMistakes) {
    const std::string head =
        "fieldbus: {backend: sim}\naxes:\n  - name: az\n    drive: sim_cia402\n    bus_position: 0\n"
        "    limits: {min_deg: -1, max_deg: 1, max_vel_deg_s: 1, max_acc_deg_s2: 1}\n";
    const std::string ok = "    homing: {flag: {input_bit: 2, active_side: negative}, fast_deg_s: 2, slow_deg_s: 1, "
                           "backoff_deg: 1, max_travel_deg: 90}\n";
    EXPECT_NO_THROW(parse_system_config(head + ok, kDrives));
    auto bad = [&](const std::string& homing) {
        EXPECT_THROW(parse_system_config(head + homing, kDrives), std::runtime_error) << homing;
    };
    bad("    homing: {fast_deg_s: 2, slow_deg_s: 1, backoff_deg: 1, max_travel_deg: 90}\n");  // no flag
    bad("    homing: {flag: {input_bit: 2, active_side: up}, fast_deg_s: 2, slow_deg_s: 1, backoff_deg: 1, "
        "max_travel_deg: 90}\n");
    bad("    homing: {flag: {input_bit: 2, active_side: positive}, fast_deg_s: 1, slow_deg_s: 2, backoff_deg: 1, "
        "max_travel_deg: 90}\n");  // slow > fast
    bad("    homing: {flag: {input_bit: 2, active_side: positive, active: low, capture: touch_probe}, fast_deg_s: 2, "
        "slow_deg_s: 1, backoff_deg: 1, max_travel_deg: 90}\n");  // the probe latches rising edges
    bad("    sim: {home_flag_deg: 3}\n");  // a simulated flag without homing
    bad("    homing: {flag: none, fast_deg_s: 2, slow_deg_s: 1, backoff_deg: 1, hint_tolerance_deg: 200}\n");
    bad("    homing: {flag: none, approach: up, fast_deg_s: 2, slow_deg_s: 1, backoff_deg: 1}\n");
    EXPECT_NO_THROW(parse_system_config(
        head + "    homing: {flag: none, approach: negative, fast_deg_s: 2, slow_deg_s: 1, backoff_deg: 1}\n", kDrives));

    // A real drive must map the objects homing uses: the dual-loop BX-CAT descriptor has no
    // touch probes, so touch-probe capture is refused there, polling 0x60FD is not.
    const std::string real =
        "fieldbus: {backend: soem, interface: eth0}\naxes:\n  - name: az\n    drive: technosoft_ipos4808_bx_cat_dual\n"
        "    bus_position: 0\n    limits: {min_deg: -1, max_deg: 1, max_vel_deg_s: 1, max_acc_deg_s2: 1}\n";
    EXPECT_NO_THROW(parse_system_config(real + ok, kDrives));
    EXPECT_THROW(parse_system_config(real + "    homing: {flag: {input_bit: 1, active_side: positive, capture: "
                                            "touch_probe}, fast_deg_s: 2, slow_deg_s: 1, backoff_deg: 1, "
                                            "max_travel_deg: 90}\n",
                                     kDrives),
                 std::runtime_error);
}

TEST(SystemConfig, Brake) {
    const SystemConfig s = load_system_config(MAXMOUNT_CONFIG_DIR "/systems/sim-altaz/system.yaml");
    const BrakeConfig& b = s.find_axis("az")->axis.brake;
    EXPECT_TRUE(b.configured);
    EXPECT_NEAR(b.release_s, 0.1, 1e-12);
    EXPECT_TRUE(b.status_mapped);  // the simulator reports it
    EXPECT_FALSE(s.find_axis("el")->axis.brake.configured);
    // The BX-CAT descriptor maps 0x2102: mount-rt uses the drive's report.
    const SystemConfig bench = load_system_config(MAXMOUNT_CONFIG_DIR "/systems/bench-az/system.yaml");
    EXPECT_TRUE(bench.find_axis("az")->axis.brake.configured);
    EXPECT_TRUE(bench.find_axis("az")->axis.brake.status_mapped);
    const std::string bad =
        "fieldbus: {backend: sim}\naxes:\n  - name: az\n    drive: sim_cia402\n    bus_position: 0\n"
        "    limits: {min_deg: -1, max_deg: 1, max_vel_deg_s: 1, max_acc_deg_s2: 1}\n    brake: {release_ms: -5}\n";
    EXPECT_THROW(parse_system_config(bad, kDrives), std::runtime_error);
}

TEST(SystemConfig, CommutationChecks) {
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    const SystemConfig bench = load_system_config(MAXMOUNT_CONFIG_DIR "/systems/bench-az/system.yaml");
    const CommutationCheck& c = bench.find_axis("az")->axis.commutation;
    EXPECT_TRUE(c.configured);
    EXPECT_NEAR(c.search_min_move, 1.0 * kDeg, 1e-12);
    EXPECT_EQ(c.runaway_torque, 2000);
    EXPECT_NEAR(c.runaway_acc, 50 * kDeg, 1e-12);
    EXPECT_NEAR(c.runaway_s, 0.02, 1e-12);
    EXPECT_TRUE(c.hall);
    EXPECT_EQ(c.hall_bits[0], 27);
    EXPECT_EQ(c.hall_bits[2], 24);
    EXPECT_EQ(c.theta_address, 0x0224);
    EXPECT_NEAR(c.margin_rad, 15 * kDeg, 1e-12);
    EXPECT_TRUE(c.sector_set[0b011]);
    EXPECT_NEAR(c.sector_hi[0b011], 374 * kDeg, 1e-12);  // bench-az Hall table of 2026-12-15
    EXPECT_FALSE(c.sector_set[0b000]);
    EXPECT_FALSE(bench.find_axis("el")->axis.commutation.configured);

    const std::string head =
        "fieldbus: {backend: sim}\naxes:\n  - name: az\n    drive: sim_cia402\n    bus_position: 0\n"
        "    limits: {min_deg: -1, max_deg: 1, max_vel_deg_s: 1, max_acc_deg_s2: 1}\n";
    EXPECT_THROW(parse_system_config(head + "    commutation: {runaway_torque: 100}\n", kDrives), std::runtime_error);
    EXPECT_THROW(parse_system_config(head + "    commutation: {hall: {bits: [1, 2], theta_address: 1, margin_deg: 5, "
                                            "sectors: {\"010\": [0, 60]}}}\n",
                                     kDrives),
                 std::runtime_error);
    EXPECT_THROW(parse_system_config(head + "    commutation: {hall: {bits: [1, 2, 3], theta_address: 1, margin_deg: 5, "
                                            "sectors: {\"012\": [0, 60]}}}\n",
                                     kDrives),
                 std::runtime_error);
    EXPECT_NO_THROW(parse_system_config(head + "    commutation: {search_min_move_deg: 1}\n", kDrives));
}

// az on EtherCAT and el on CAN in one system (bench-mixed), and the mistakes it guards.
TEST(SystemConfig, MixedEtherCatAndCanopenAxes) {
    const std::string fb = "fieldbus: {backend: soem, interface: eth0, canopen: {interface: can0}}\n";
    const std::string az = "  - {name: az, drive: technosoft_ipos4808_bx_cat, bus_position: 0, counts_per_rev: 1000, limits: {min_deg: -10, max_deg: 10, max_vel_deg_s: 2, max_acc_deg_s2: 2}}\n";
    const std::string el = "  - {name: el, drive: technosoft_ipos4808_my_can_sto, bus: canopen, node: 2, counts_per_rev: 1000, limits: {min_deg: -10, max_deg: 10, max_vel_deg_s: 2, max_acc_deg_s2: 2}}\n";
    const SystemConfig s = parse_system_config(fb + "axes:\n" + az + el, kDrives);
    EXPECT_EQ(s.can_interface, "can0");
    EXPECT_EQ(s.axes[0].bus, "soem");
    EXPECT_EQ(s.axes[1].bus, "canopen");
    EXPECT_EQ(s.axes[1].node, 2);
    EXPECT_TRUE(s.axes[1].descriptor.canopen_pvt);

    const SystemConfig c = parse_system_config("fieldbus: {backend: canopen, interface: can0}\naxes:\n" +
                                                   std::string("  - {name: el, drive: technosoft_ipos4808_my_can_sto, node: 2, limits: {min_deg: -10, max_deg: 10, max_vel_deg_s: 2, max_acc_deg_s2: 2}}\n"),
                                               kDrives);
    EXPECT_EQ(c.axes[0].bus, "canopen");
    EXPECT_EQ(c.can_interface, "can0");

    for (const std::string& bad : std::vector<std::string>{
             // a CAN axis without a CAN bus
             "fieldbus: {backend: soem, interface: eth0}\naxes:\n" + az + el,
             // no node id; a node id out of range; two axes on one node
             fb + "axes:\n" + az + "  - {name: el, drive: technosoft_ipos4808_my_can_sto, bus: canopen, limits: {min_deg: -10, max_deg: 10, max_vel_deg_s: 2, max_acc_deg_s2: 2}}\n",
             fb + "axes:\n" + az + "  - {name: el, drive: technosoft_ipos4808_my_can_sto, bus: canopen, node: 128, limits: {min_deg: -10, max_deg: 10, max_vel_deg_s: 2, max_acc_deg_s2: 2}}\n",
             std::string("fieldbus: {backend: canopen, interface: can0}\naxes:\n  - {name: a, drive: technosoft_ipos4808_my_can_sto, node: 2, limits: {min_deg: -10, max_deg: 10, max_vel_deg_s: 2, max_acc_deg_s2: 2}}\n"
                         "  - {name: b, drive: technosoft_ipos4808_my_can_sto, node: 2, limits: {min_deg: -10, max_deg: 10, max_vel_deg_s: 2, max_acc_deg_s2: 2}}\n"),
             // an EtherCAT descriptor on CAN, and a CAN descriptor on EtherCAT
             fb + "axes:\n" + az + "  - {name: el, drive: technosoft_ipos4808_bx_cat, bus: canopen, node: 2, limits: {min_deg: -10, max_deg: 10, max_vel_deg_s: 2, max_acc_deg_s2: 2}}\n",
             fb + "axes:\n" + "  - {name: az, drive: technosoft_ipos4808_my_can_sto, bus_position: 0, limits: {min_deg: -10, max_deg: 10, max_vel_deg_s: 2, max_acc_deg_s2: 2}}\n" + el,
             // a second CAN bus needs EtherCAT beside it
             "fieldbus: {backend: canopen, interface: can0, canopen: {interface: can1}}\naxes:\n" + el,
         }) {
        EXPECT_THROW(parse_system_config(bad, kDrives), std::runtime_error) << bad;
    }
}
