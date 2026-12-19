// SPDX-License-Identifier: GPL-3.0-or-later
// canopen-node-sim: mount-rt's simulated CANopen PVT drive (VirtualCanopenNode, the one the
// tests use) on a real SocketCAN interface, normally vcan0 on the Pi. With it mount-rt runs
// unchanged against the kernel's CAN stack, on the Pi's own scheduling, before el's drive is
// involved (tools/bench_el_can.py, step "rehearse").
//
//   sudo modprobe vcan; sudo ip link add vcan0 type vcan; sudo ip link set vcan0 up
//   canopen-node-sim --interface vcan0 --node 2 --position 4533 --ppm 50
//
// SIGUSR1 simulates a drive power cycle (RAM settings back to defaults, boot-up message), to
// see mount-rt latch "drive restarted". It never touches a real drive: on an interface with a
// real node it refuses to start if it sees that node's traffic.
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <thread>

#include "maxmount/canopen/can_port.hpp"
#include "maxmount/common/time.hpp"
#include "maxmount/sim/virtual_canopen.hpp"

using namespace maxmount;

namespace {
std::atomic<int> g_stop{0};
std::atomic<int> g_reboot{0};
void on_int(int) { g_stop.fetch_add(1); }
void on_usr1(int) { g_reboot.fetch_add(1); }

void usage() {
    std::fprintf(stderr,
                 "usage: canopen-node-sim [--interface IF] [--node N] [--position COUNTS] [--ppm PPM]\n"
                 "                        [--capacity N] [--duration S]\n"
                 "  --interface IF   SocketCAN interface (default vcan0)\n"
                 "  --node N         node id (default 2)\n"
                 "  --position C     initial position, counts (default 0)\n"
                 "  --ppm PPM        drive clock rate error against the host (default 0)\n"
                 "  --capacity N     PVT buffer points (default 15)\n"
                 "  --duration S     stop after S seconds (default: until Ctrl-C)\n"
                 "SIGUSR1: simulate a drive power cycle.\n");
}
}  // namespace

int main(int argc, char** argv) {
    std::string iface = "vcan0";
    int node_id = 2, capacity = 15;
    double position = 0, ppm = 0, duration_s = 0;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> const char* {
            if (i + 1 >= argc) {
                usage();
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--interface") iface = next();
        else if (a == "--node") node_id = std::atoi(next());
        else if (a == "--position") position = std::atof(next());
        else if (a == "--ppm") ppm = std::atof(next());
        else if (a == "--capacity") capacity = std::atoi(next());
        else if (a == "--duration") duration_s = std::atof(next());
        else {
            usage();
            return 2;
        }
    }
    if (node_id < 1 || node_id > 127 || capacity < 2) {
        usage();
        return 2;
    }
    std::string err;
    auto port = canopen::open_socketcan(iface, {}, err);
    if (!port) {
        std::fprintf(stderr, "canopen-node-sim: %s: %s\n", iface.c_str(), err.c_str());
        return 1;
    }
    // A real node with this id already on the bus would answer alongside: look for its traffic
    // (anything it transmits: 0x080/0x180..0x480/0x580/0x700 + id) for half a second.
    const nanos look_end = monotonic_ns() + 500'000'000;
    while (monotonic_ns() < look_end) {
        canopen::CanFrame f;
        nanos t;
        while (port->recv(f, t)) {
            const std::uint32_t fn = f.id & 0x780, id = f.id & 0x7F;
            if (id == static_cast<std::uint32_t>(node_id) && (fn == 0x080 || fn == 0x180 || fn == 0x280 || fn == 0x380 ||
                                                              fn == 0x480 || fn == 0x580 || fn == 0x700)) {
                std::fprintf(stderr, "canopen-node-sim: node %d already answers on %s (id 0x%03X): refusing\n", node_id,
                             iface.c_str(), f.id);
                return 1;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    sim::SimPvtParams pp;
    pp.capacity = capacity;
    pp.ppm = ppm;
    sim::VirtualCanopenNode node(static_cast<std::uint8_t>(node_id), pp, sim::SimDriveParams{}, position);
    std::signal(SIGINT, on_int);
    std::signal(SIGTERM, on_int);
    std::signal(SIGUSR1, on_usr1);
    std::printf("canopen-node-sim: node %d on %s, position %.0f counts, clock %+.1f ppm, PVT buffer %d\n", node_id,
                iface.c_str(), position, ppm, capacity);
    std::fflush(stdout);

    // 1 ms steps on CLOCK_MONOTONIC (the node models a 1 ms drive cycle on top of host time).
    std::deque<canopen::CanFrame> pending;  // refused by a full transmit queue, sent in order
    std::uint64_t rx = 0, tx = 0, refused = 0;
    const nanos t0 = monotonic_ns();
    const nanos end = duration_s > 0 ? t0 + static_cast<nanos>(duration_s * 1e9) : INT64_MAX;
    nanos next = t0, last = t0, next_report = t0 + 5 * kNsPerSec;
    while (g_stop.load() == 0 && next < end) {
        next += 1'000'000;
        const timespec ts = to_timespec(next);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR && g_stop.load() == 0) {
        }
        const nanos now = monotonic_ns();
        if (g_reboot.exchange(0) > 0) {
            std::printf("canopen-node-sim: power cycle\n");
            node.reboot();
        }
        canopen::CanFrame f;
        nanos t;
        while (port->recv(f, t)) {
            node.on_frame(f, t);
            ++rx;
        }
        node.step(now, now - last);
        last = now;
        for (const auto& o : node.outbox()) pending.push_back(o);
        node.outbox().clear();
        while (!pending.empty()) {
            const auto r = port->send(pending.front());
            if (r == canopen::SendResult::WouldBlock) {
                ++refused;
                break;
            }
            if (r == canopen::SendResult::Error) {
                std::fprintf(stderr, "canopen-node-sim: send failed on %s\n", iface.c_str());
                return 1;
            }
            pending.pop_front();
            ++tx;
        }
        if (now >= next_report) {
            next_report += 5 * kNsPerSec;
            std::printf("t %6.1f s  %s  cw 0x%04X  pos %.0f  points %u  integrity errors %u  frames rx %llu tx %llu "
                        "(queue full %llu)\n",
                        ns_to_s(now - t0), node.operational() ? "operational" : "not operational", node.controlword(),
                        node.drive().position(), node.points(), node.integrity_errors(),
                        static_cast<unsigned long long>(rx), static_cast<unsigned long long>(tx),
                        static_cast<unsigned long long>(refused));
            std::fflush(stdout);
        }
    }
    std::printf("canopen-node-sim: stopped\n");
    return 0;
}
