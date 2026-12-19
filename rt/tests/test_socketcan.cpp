// SPDX-License-Identifier: GPL-3.0-or-later
// The SocketCAN port on a virtual CAN interface. Runs only where one is up (the Pi:
// `sudo modprobe vcan; sudo ip link add vcan0 type vcan; sudo ip link set vcan0 up`); skipped
// elsewhere. MAXMOUNT_TEST_CAN names another interface (never a bus with real drives on it:
// the test sends frames with identifiers 0x7E0-0x7E2, which no CANopen node uses).
#include <gtest/gtest.h>

#include <cstdlib>
#include <thread>

#include "maxmount/canopen/can_port.hpp"
#include "maxmount/common/time.hpp"

using namespace maxmount;
using namespace maxmount::canopen;

namespace {

std::string iface() {
    const char* e = std::getenv("MAXMOUNT_TEST_CAN");
    return e && *e ? e : "vcan0";
}

std::unique_ptr<CanPort> open_or_skip(const std::vector<std::uint32_t>& ids = {}) {
    std::string err;
    auto p = open_socketcan(iface(), ids, err);
    return p;
}

bool recv_within(CanPort& p, CanFrame& f, nanos& t, nanos timeout) {
    const nanos end = monotonic_ns() + timeout;
    while (monotonic_ns() < end) {
        if (p.recv(f, t)) return true;
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    return false;
}

void drain(CanPort& p) {
    CanFrame f;
    nanos t;
    while (recv_within(p, f, t, 20'000'000)) {
    }
}

}  // namespace

TEST(SocketCan, RoundTripWithMonotonicTimestamp) {
    auto a = open_or_skip(), b = open_or_skip();
    if (!a || !b) GTEST_SKIP() << "no " << iface() << " (vcan not set up)";
    drain(*b);
    CanFrame f;
    f.id = 0x7E0;
    f.len = 5;
    f.data = {1, 2, 3, 4, 5, 0, 0, 0};
    const nanos before = monotonic_ns();
    ASSERT_EQ(a->send(f), SendResult::Ok);
    CanFrame g;
    nanos t = 0;
    ASSERT_TRUE(recv_within(*b, g, t, 100'000'000));
    const nanos after = monotonic_ns();
    EXPECT_EQ(g.id, 0x7E0u);
    EXPECT_EQ(g.len, 5);
    EXPECT_FALSE(g.rtr);
    for (int i = 0; i < 5; ++i) EXPECT_EQ(g.data[i], i + 1);
    // The receive time is on CLOCK_MONOTONIC, between the send and the read.
    EXPECT_GE(t, before - 1'000'000);
    EXPECT_LE(t, after + 1'000'000);
}

TEST(SocketCan, RemoteFrame) {
    auto a = open_or_skip(), b = open_or_skip();
    if (!a || !b) GTEST_SKIP() << "no " << iface();
    drain(*b);
    CanFrame f;
    f.id = 0x7E1;
    f.rtr = true;
    ASSERT_EQ(a->send(f), SendResult::Ok);
    CanFrame g;
    nanos t;
    ASSERT_TRUE(recv_within(*b, g, t, 100'000'000));
    EXPECT_EQ(g.id, 0x7E1u);
    EXPECT_TRUE(g.rtr);
}

TEST(SocketCan, FilterPassesOnlyItsIds) {
    auto a = open_or_skip(), b = open_or_skip({0x7E2});
    if (!a || !b) GTEST_SKIP() << "no " << iface();
    drain(*b);
    CanFrame f;
    f.len = 1;
    f.id = 0x7E0;
    ASSERT_EQ(a->send(f), SendResult::Ok);
    f.id = 0x7E2;
    ASSERT_EQ(a->send(f), SendResult::Ok);
    CanFrame g;
    nanos t;
    ASSERT_TRUE(recv_within(*b, g, t, 100'000'000));
    EXPECT_EQ(g.id, 0x7E2u);
    EXPECT_FALSE(recv_within(*b, g, t, 20'000'000));
}

TEST(SocketCan, OwnFramesAreNotReceived) {
    auto a = open_or_skip();
    if (!a) GTEST_SKIP() << "no " << iface();
    drain(*a);
    CanFrame f;
    f.id = 0x7E0;
    ASSERT_EQ(a->send(f), SendResult::Ok);
    CanFrame g;
    nanos t;
    EXPECT_FALSE(recv_within(*a, g, t, 20'000'000));  // mount-rt must not see its own requests
}
