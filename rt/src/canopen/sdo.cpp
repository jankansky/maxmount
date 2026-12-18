// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/canopen/sdo.hpp"

namespace maxmount::canopen {

CanFrame sdo_request(std::uint8_t node, const SdoJob& j) noexcept {
    CanFrame f;
    f.id = 0x600u + node;
    f.len = 8;
    if (j.write) {
        f.data[0] = j.size == 1 ? 0x2F : j.size == 2 ? 0x2B : 0x23;
        for (int i = 0; i < 4; ++i) f.data[4 + i] = i < j.size ? static_cast<std::uint8_t>(j.value >> (8 * i)) : 0;
    } else {
        f.data[0] = 0x40;
    }
    f.data[1] = static_cast<std::uint8_t>(j.index);
    f.data[2] = static_cast<std::uint8_t>(j.index >> 8);
    f.data[3] = j.subindex;
    return f;
}

std::optional<SdoResult> sdo_reply(const SdoJob& j, const CanFrame& f) noexcept {
    if (f.rtr || f.len < 8) return std::nullopt;
    if (f.data[1] != static_cast<std::uint8_t>(j.index) || f.data[2] != static_cast<std::uint8_t>(j.index >> 8) ||
        f.data[3] != j.subindex) {
        return std::nullopt;
    }
    const std::uint32_t payload = f.data[4] | f.data[5] << 8 | f.data[6] << 16 | static_cast<std::uint32_t>(f.data[7]) << 24;
    SdoResult r;
    const std::uint8_t cs = f.data[0];
    if (cs == 0x80) {
        r.abort = payload;
        return r;
    }
    if (j.write) {
        if (cs != 0x60) return std::nullopt;
        r.ok = true;
        return r;
    }
    if ((cs & 0xE0) != 0x40) return std::nullopt;
    if (!(cs & 0x02)) {  // a segmented upload: not supported (nothing we read is longer than 4 bytes)
        r.abort = 0x06070010;
        return r;
    }
    const int n = (cs & 0x01) ? 4 - ((cs >> 2) & 3) : 4;
    r.value = n == 4 ? payload : payload & ((1u << (8 * n)) - 1u);
    r.ok = true;
    return r;
}

bool SdoChannel::post(Owner who, const SdoJob& j) noexcept {
    Owner none = Owner::None;
    if (!owner_.compare_exchange_strong(none, who, std::memory_order_acq_rel)) return false;
    // The owner slot is ours: the state is Idle (an owner is released only after Idle).
    job_ = j;
    result_ = {};
    state_.store(State::Posted, std::memory_order_release);
    return true;
}

std::optional<SdoResult> SdoChannel::take(Owner who) noexcept {
    if (owner_.load(std::memory_order_acquire) != who) return std::nullopt;
    if (state_.load(std::memory_order_acquire) != State::Done) return std::nullopt;
    const SdoResult r = result_;
    state_.store(State::Idle, std::memory_order_release);
    owner_.store(Owner::None, std::memory_order_release);
    return r;
}

void SdoChannel::cancel(Owner who) noexcept {
    if (owner_.load(std::memory_order_acquire) != who) return;
    State s = state_.load(std::memory_order_acquire);
    for (;;) {
        if (s == State::Done) {  // finished meanwhile: just release it
            state_.store(State::Idle, std::memory_order_release);
            owner_.store(Owner::None, std::memory_order_release);
            return;
        }
        if (state_.compare_exchange_weak(s, State::Cancelled, std::memory_order_acq_rel)) return;
    }
}

void SdoChannel::service(CanPort& port, nanos now) noexcept {
    State s = state_.load(std::memory_order_acquire);
    if (s == State::Posted || (s == State::Cancelled && !sent_)) {
        if (s == State::Cancelled) {  // never sent: release at once
            state_.store(State::Idle, std::memory_order_release);
            owner_.store(Owner::None, std::memory_order_release);
            return;
        }
        if (port.send(sdo_request(node_, job_)) != SendResult::Ok) return;  // again next cycle
        sent_at_ = now;
        sent_ = true;
        // Posted -> InFlight unless cancelled meanwhile (then it stays Cancelled, waiting for the reply).
        state_.compare_exchange_strong(s, State::InFlight, std::memory_order_acq_rel);
        return;
    }
    if ((s == State::InFlight || s == State::Cancelled) && now - sent_at_ > timeout_ns_) {
        ++timeouts_;
        sent_ = false;
        if (s == State::Cancelled) {
            state_.store(State::Idle, std::memory_order_release);
            owner_.store(Owner::None, std::memory_order_release);
            return;
        }
        result_ = {};
        result_.timeout = true;
        state_.compare_exchange_strong(s, State::Done, std::memory_order_acq_rel);
    }
}

bool SdoChannel::on_frame(const CanFrame& f) noexcept {
    if (f.id != 0x580u + node_) return false;
    State s = state_.load(std::memory_order_acquire);
    if (s != State::InFlight && s != State::Cancelled) return true;  // stray (a late reply): dropped
    const auto r = sdo_reply(job_, f);
    if (!r) return true;
    sent_ = false;
    if (s == State::Cancelled) {
        state_.store(State::Idle, std::memory_order_release);
        owner_.store(Owner::None, std::memory_order_release);
        return true;
    }
    result_ = *r;
    state_.compare_exchange_strong(s, State::Done, std::memory_order_acq_rel);
    return true;
}

}  // namespace maxmount::canopen
