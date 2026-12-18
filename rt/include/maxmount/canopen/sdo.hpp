// SPDX-License-Identifier: GPL-3.0-or-later
// Expedited SDO (1, 2 or 4 bytes) as a non-blocking channel per node. The real-time thread
// owns the CAN port and moves the channel along (service() / on_frame()); any thread may post
// a job and collect its result. One job is in flight per node at a time.
#pragma once

#include <atomic>
#include <cstdint>
#include <optional>

#include "maxmount/canopen/can_port.hpp"

namespace maxmount::canopen {

struct SdoJob {
    std::uint16_t index = 0;
    std::uint8_t subindex = 0;
    bool write = false;
    std::uint32_t value = 0;  // written value (low `size` bytes)
    std::uint8_t size = 4;    // 1, 2 or 4 (for a read: the expected size, 0 = any)
};

struct SdoResult {
    bool ok = false;
    std::uint32_t value = 0;  // read value, zero-extended
    std::uint32_t abort = 0;  // SDO abort code, 0 if none
    bool timeout = false;
};

CanFrame sdo_request(std::uint8_t node, const SdoJob& j) noexcept;
// The reply to `j` in `f` (a frame on 0x580 + node), or nullopt if it is not one.
std::optional<SdoResult> sdo_reply(const SdoJob& j, const CanFrame& f) noexcept;

class SdoChannel {
public:
    enum class Owner : std::uint8_t { None, Rt, External };

    explicit SdoChannel(std::uint8_t node = 0, nanos timeout_ns = 100'000'000) : node_(node), timeout_ns_(timeout_ns) {}
    void set_node(std::uint8_t node) noexcept { node_ = node; }

    // Any thread: claims the idle channel for `who`. False while another job is pending.
    bool post(Owner who, const SdoJob& j) noexcept;
    // The poster: the result once the job is finished (the channel is then idle again).
    std::optional<SdoResult> take(Owner who) noexcept;
    // The poster gives up on its job (its result, if one comes, is dropped).
    void cancel(Owner who) noexcept;
    bool busy() const noexcept { return state_.load(std::memory_order_acquire) != State::Idle; }

    // Real-time side: transmits a posted job, times out one in flight.
    void service(CanPort& port, nanos now) noexcept;
    // Real-time side: true if `f` was this node's SDO reply (consumed).
    bool on_frame(const CanFrame& f) noexcept;

    std::uint64_t timeouts() const noexcept { return timeouts_; }

private:
    enum class State : std::uint8_t { Idle, Posted, InFlight, Done, Cancelled };
    std::uint8_t node_;
    nanos timeout_ns_;
    std::atomic<State> state_{State::Idle};
    std::atomic<Owner> owner_{Owner::None};
    SdoJob job_{};
    SdoResult result_{};
    nanos sent_at_ = 0;
    bool sent_ = false;  // real-time side: the posted job's request is on the bus
    std::uint64_t timeouts_ = 0;
};

}  // namespace maxmount::canopen
