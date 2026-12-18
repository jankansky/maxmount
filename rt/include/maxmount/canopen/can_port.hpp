// SPDX-License-Identifier: GPL-3.0-or-later
// A raw CAN port as the CANopen backend needs it: non-blocking send and receive of classic
// frames with receive timestamps. SocketCAN on Linux; an in-memory pair for tests.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "maxmount/common/time.hpp"

namespace maxmount::canopen {

struct CanFrame {
    std::uint32_t id = 0;  // 11-bit identifier
    std::uint8_t len = 0;
    bool rtr = false;
    std::array<std::uint8_t, 8> data{};
};

enum class SendResult : std::uint8_t {
    Ok,
    WouldBlock,  // the transmit queue is full (ENOBUFS / EAGAIN): try again next cycle
    Error,
};

class CanPort {
public:
    virtual ~CanPort() = default;
    // Never blocks.
    virtual SendResult send(const CanFrame& f) noexcept = 0;
    // Never blocks: false when nothing is queued. `t` is the receive time on CLOCK_MONOTONIC
    // (the kernel's time stamp where there is one, converted).
    virtual bool recv(CanFrame& f, nanos& t) noexcept = 0;
    virtual std::string describe() const = 0;
};

// SocketCAN raw socket bound to `interface` (Linux only; nullptr with `error` set elsewhere or
// on failure). Receives only the identifiers in `ids` (empty: everything).
std::unique_ptr<CanPort> open_socketcan(const std::string& interface, const std::vector<std::uint32_t>& ids,
                                        std::string& error);

}  // namespace maxmount::canopen
