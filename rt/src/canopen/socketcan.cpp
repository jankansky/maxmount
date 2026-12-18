// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/canopen/can_port.hpp"

#if defined(__linux__)
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#endif

namespace maxmount::canopen {

#if defined(__linux__)
namespace {

class SocketCanPort final : public CanPort {
public:
    SocketCanPort(int fd, std::string ifname) : fd_(fd), ifname_(std::move(ifname)) {}
    ~SocketCanPort() override { ::close(fd_); }

    SendResult send(const CanFrame& f) noexcept override {
        can_frame cf{};
        cf.can_id = (f.id & CAN_SFF_MASK) | (f.rtr ? CAN_RTR_FLAG : 0u);
        cf.can_dlc = f.len;
        std::memcpy(cf.data, f.data.data(), 8);
        const ssize_t n = ::send(fd_, &cf, sizeof cf, MSG_DONTWAIT);
        if (n == static_cast<ssize_t>(sizeof cf)) return SendResult::Ok;
        if (n < 0 && (errno == ENOBUFS || errno == EAGAIN || errno == EWOULDBLOCK)) return SendResult::WouldBlock;
        return SendResult::Error;
    }

    bool recv(CanFrame& f, nanos& t) noexcept override {
        can_frame cf{};
        iovec iov{&cf, sizeof cf};
        alignas(cmsghdr) char ctrl[CMSG_SPACE(sizeof(timespec))];
        msghdr msg{};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = ctrl;
        msg.msg_controllen = sizeof ctrl;
        const ssize_t n = ::recvmsg(fd_, &msg, MSG_DONTWAIT);
        if (n != static_cast<ssize_t>(sizeof cf)) return false;
        // The kernel stamps on CLOCK_REALTIME; convert with the offset now (slewing between
        // the two reads is far below the stamps' own jitter).
        nanos rx_real = 0;
        for (cmsghdr* c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
            if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SO_TIMESTAMPNS) {
                timespec ts{};
                std::memcpy(&ts, CMSG_DATA(c), sizeof ts);
                rx_real = to_ns(ts);
            }
        }
        const nanos mono = monotonic_ns();
        t = rx_real ? rx_real - (realtime_ns() - mono) : mono;
        if (t > mono) t = mono;
        f.id = cf.can_id & CAN_SFF_MASK;
        f.rtr = (cf.can_id & CAN_RTR_FLAG) != 0;
        f.len = cf.can_dlc > 8 ? 8 : cf.can_dlc;
        std::memcpy(f.data.data(), cf.data, 8);
        return !(cf.can_id & CAN_ERR_FLAG);
    }

    std::string describe() const override { return "socketcan " + ifname_; }

private:
    int fd_;
    std::string ifname_;
};

}  // namespace

std::unique_ptr<CanPort> open_socketcan(const std::string& interface, const std::vector<std::uint32_t>& ids,
                                        std::string& error) {
    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        error = std::string("socket(PF_CAN): ") + std::strerror(errno);
        return nullptr;
    }
    const auto fail = [&](const char* what) -> std::unique_ptr<CanPort> {
        error = interface + ": " + what + ": " + std::strerror(errno);
        ::close(fd);
        return nullptr;
    };
    if (!ids.empty()) {
        std::vector<can_filter> filters;
        for (const std::uint32_t id : ids) filters.push_back({id, CAN_SFF_MASK | CAN_EFF_FLAG});
        if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
                         static_cast<socklen_t>(filters.size() * sizeof(can_filter))) < 0) {
            return fail("CAN_RAW_FILTER");
        }
    }
    const int one = 1;
    if (::setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &one, sizeof one) < 0) return fail("SO_TIMESTAMPNS");
    const int rcvbuf = 1 << 18;
    (void)::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof rcvbuf);
    ifreq ifr{};
    std::strncpy(ifr.ifr_name, interface.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) return fail("no such interface");
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) < 0) return fail("bind");
    return std::make_unique<SocketCanPort>(fd, interface);
}

#else

std::unique_ptr<CanPort> open_socketcan(const std::string& interface, const std::vector<std::uint32_t>&,
                                        std::string& error) {
    error = interface + ": SocketCAN is only available on Linux";
    return nullptr;
}

#endif

}  // namespace maxmount::canopen
