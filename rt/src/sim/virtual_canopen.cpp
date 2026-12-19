// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/sim/virtual_canopen.hpp"

#include <algorithm>
#include <cmath>

#include "maxmount/canopen/pvt.hpp"
#include "maxmount/cia402/cia402.hpp"

namespace maxmount::sim {

using canopen::CanFrame;

namespace {
constexpr std::uint32_t kAbortNoObject = 0x06020000;
constexpr std::uint32_t kAbortReadOnly = 0x06010002;
constexpr std::uint32_t kAbortMapping = 0x06040043;  // general parameter incompatibility
}  // namespace

VirtualCanopenNode::VirtualCanopenNode(std::uint8_t node, SimPvtParams pvt, SimDriveParams drive, double initial_position)
    : node_(node), pvt_params_(pvt), drive_params_(drive), drive_(drive, initial_position), pvt_(pvt) {
    defaults();
    pvt_.hold(static_cast<std::int64_t>(std::llround(initial_position)));
}

void VirtualCanopenNode::defaults() {
    od_.clear();
    const std::uint32_t n = node_;
    od_[key(0x1000, 0)] = 0x00020192;
    od_[key(0x100C, 0)] = 0;
    od_[key(0x100D, 0)] = 0;
    od_[key(0x6007, 0)] = 1;
    od_[key(0x605A, 0)] = 2;
    od_[key(0x208E, 0)] = 0x0100;
    od_[key(0x60C0, 0)] = 0;
    od_[key(0x2073, 0)] = 7;
    od_[key(0x2000, 0)] = 0;
    od_[key(0x6065, 0)] = 0xFFFFFFFF;
    od_[key(0x6066, 0)] = 0;
    // el's power-up PDO set (docs/design.md, el survey): RPDO1 controlword + mode, ...
    for (std::uint32_t k = 0; k < 4; ++k) {
        od_[key(static_cast<std::uint16_t>(0x1400 + k), 1)] = 0x200 + 0x100 * k + n;
        od_[key(static_cast<std::uint16_t>(0x1400 + k), 2)] = 255;
        od_[key(static_cast<std::uint16_t>(0x1800 + k), 1)] = (k >= 2 ? 0x80000000u : 0u) | (0x180 + 0x100 * k + n);
        od_[key(static_cast<std::uint16_t>(0x1800 + k), 2)] = 255;
        od_[key(static_cast<std::uint16_t>(0x1800 + k), 3)] = 300;
        od_[key(static_cast<std::uint16_t>(0x1800 + k), 5)] = 0;
    }
    od_[key(0x1600, 0)] = 2, od_[key(0x1600, 1)] = 0x60400010, od_[key(0x1600, 2)] = 0x60600008;
    od_[key(0x1601, 0)] = 2, od_[key(0x1601, 1)] = 0x60400010, od_[key(0x1601, 2)] = 0x607A0020;
    od_[key(0x1602, 0)] = 2, od_[key(0x1602, 1)] = 0x60400010, od_[key(0x1602, 2)] = 0x60FF0020;
    od_[key(0x1603, 0)] = 0;
    od_[key(0x1A00, 0)] = 2, od_[key(0x1A00, 1)] = 0x60410010, od_[key(0x1A00, 2)] = 0x60610008;
    od_[key(0x1A01, 0)] = 2, od_[key(0x1A01, 1)] = 0x60410010, od_[key(0x1A01, 2)] = 0x60640020;
    od_[key(0x1A02, 0)] = 2, od_[key(0x1A02, 1)] = 0x60410010, od_[key(0x1A02, 2)] = 0x606C0020;
    od_[key(0x1A03, 0)] = 0;
}

std::optional<std::uint32_t> VirtualCanopenNode::object(std::uint16_t index, std::uint8_t sub) const { return read(index, sub); }

std::optional<std::uint32_t> VirtualCanopenNode::read(std::uint16_t index, std::uint8_t sub) const {
    const Cia402Inputs& in = drive_.inputs();
    switch (index) {
        case 0x6041: return in.statusword;
        case 0x6064: return static_cast<std::uint32_t>(in.position_actual);
        case 0x60F4: return static_cast<std::uint32_t>(in.following_error);
        case 0x606C: return static_cast<std::uint32_t>(std::lround(drive_.velocity()));
        case 0x6077: return static_cast<std::uint16_t>(in.torque_actual);
        case 0x6062: return static_cast<std::uint32_t>(static_cast<std::int32_t>(pvt_.demand()));
        case 0x1013: return pvt_.timestamp_us();
        case 0x2072: return pvt_.status();
        case 0x6040: return cw_;
        case 0x2064: case 0x2066: return mem_.read_sdo(index, sub, 4);
        case 0x6060:
        case 0x6061: return static_cast<std::uint8_t>(mode_);
        case 0x603F: return drive_.error_code();
        default: break;
    }
    const auto it = od_.find(key(index, sub));
    if (it == od_.end()) return std::nullopt;
    return it->second;
}

std::uint32_t VirtualCanopenNode::write(std::uint16_t index, std::uint8_t sub, std::uint32_t v) {
    switch (index) {
        case 0x6041: case 0x6064: case 0x60F4: case 0x606C: case 0x6077: case 0x6062: case 0x1013: case 0x2072:
        case 0x6061: case 0x603F:
            return kAbortReadOnly;
        case 0x6040: cw_ = static_cast<std::uint16_t>(v); return 0;
        case 0x2064: case 0x2065: {
            bool changed = false;
            return mem_.write_sdo(index, sub, v, 4, changed) ? 0 : kAbortMapping;
        }
        case 0x6060: mode_ = static_cast<std::int8_t>(v); return 0;
        case 0x2074:  // one operation per write (verified on el: a combined write acted on the clear only)
            if (v & canopen::pvt_command::kClear) pvt_.clear();
            else if (v & canopen::pvt_command::kSetCounter) pvt_.set_counter(static_cast<std::uint8_t>(v & 0x7F));
            else if (v & canopen::pvt_command::kChangeLow) pvt_.set_low(static_cast<int>((v >> 8) & 0xF));
            return 0;
        case 0x2073: pvt_.set_capacity(static_cast<int>(v)); od_[key(index, sub)] = v; return 0;
        default: break;
    }
    // PDO mapping: entries only while sub 0 is 0, and sub 0 only while the PDO is invalid.
    if ((index >= 0x1600 && index <= 0x1603) || (index >= 0x1A00 && index <= 0x1A03)) {
        const std::uint16_t comm = static_cast<std::uint16_t>(index - 0x200);
        if (sub == 0 && !(od_[key(comm, 1)] & 0x80000000u)) return kAbortMapping;
        if (sub != 0 && od_[key(index, 0)] != 0) return kAbortMapping;
    }
    od_[key(index, sub)] = v;
    return 0;
}

void VirtualCanopenNode::emit(std::uint32_t id, std::initializer_list<std::uint8_t> data) {
    CanFrame f;
    f.id = id;
    f.len = static_cast<std::uint8_t>(data.size());
    std::copy(data.begin(), data.end(), f.data.begin());
    outbox_.push_back(f);
}

void VirtualCanopenNode::emcy(std::uint16_t code, std::uint16_t info) {
    emit(0x080u + node_, {static_cast<std::uint8_t>(code), static_cast<std::uint8_t>(code >> 8), static_cast<std::uint8_t>(code ? 1 : 0),
                          static_cast<std::uint8_t>(info), static_cast<std::uint8_t>(info >> 8), 0, 0, 0});
}

void VirtualCanopenNode::fault(std::uint16_t code) {
    drive_.inject_fault(code);
    emcy(code, 0);
}

void VirtualCanopenNode::reboot() {
    const double pos = drive_.position();
    defaults();
    drive_ = SimCia402Drive(drive_params_, pos);
    pvt_ = SimPvtDrive(pvt_params_);
    pvt_.hold(static_cast<std::int64_t>(std::llround(pos)));
    mem_ = SimDriveMemory(SimServoUpdate{});
    nmt_ = 0x7F;
    cw_ = 0;
    mode_ = 1;
    guard_active_ = false;
    tpdo_ = {};
    prev_state_ = cia402::State::NotReadyToSwitchOn;
    emit(0x700u + node_, {0x00});
}

void VirtualCanopenNode::on_frame(const CanFrame& f, nanos t) {
    const std::uint32_t n = node_;
    if (f.id == 0x000 && f.len >= 2 && (f.data[1] == n || f.data[1] == 0)) {
        switch (f.data[0]) {
            case 0x01: nmt_ = 0x05; break;
            case 0x02: nmt_ = 0x04; break;
            case 0x80: nmt_ = 0x7F; break;
            case 0x81:
            case 0x82: reboot(); break;
            default: break;
        }
        return;
    }
    if (f.id == 0x700 + n && f.rtr) {
        emit(0x700u + n, {static_cast<std::uint8_t>(nmt_ | (guard_toggle_ ? 0x80 : 0))});
        guard_toggle_ = !guard_toggle_;
        last_guard_ = t;
        if (read(0x100C, 0).value_or(0) * read(0x100D, 0).value_or(0) > 0) guard_active_ = true;
        return;
    }
    if (f.id == 0x600 + n && f.len == 8 && nmt_ != 0x04) {
        const std::uint16_t index = static_cast<std::uint16_t>(f.data[1] | f.data[2] << 8);
        const std::uint8_t sub = f.data[3];
        const std::uint8_t cs = f.data[0];
        std::uint32_t abort = 0;
        std::uint32_t value = 0;
        if (cs == 0x40) {
            const auto v = read(index, sub);
            if (v) value = *v;
            else abort = kAbortNoObject;
        } else if (cs == 0x2F || cs == 0x2B || cs == 0x23) {
            const int size = cs == 0x2F ? 1 : cs == 0x2B ? 2 : 4;
            const std::uint32_t raw = f.data[4] | f.data[5] << 8 | f.data[6] << 16 | static_cast<std::uint32_t>(f.data[7]) << 24;
            abort = write(index, sub, size == 4 ? raw : raw & ((1u << (8 * size)) - 1u));
        } else {
            abort = 0x05040001;  // command specifier not valid
        }
        const std::uint32_t p = abort ? abort : value;
        emit(0x580u + n, {static_cast<std::uint8_t>(abort ? 0x80 : cs == 0x40 ? 0x43 : 0x60), f.data[1], f.data[2], sub,
                          static_cast<std::uint8_t>(cs == 0x40 || abort ? p : 0), static_cast<std::uint8_t>(cs == 0x40 || abort ? p >> 8 : 0),
                          static_cast<std::uint8_t>(cs == 0x40 || abort ? p >> 16 : 0), static_cast<std::uint8_t>(cs == 0x40 || abort ? p >> 24 : 0)});
        return;
    }
    if (nmt_ != 0x05 || f.rtr) return;
    for (int k = 0; k < 4; ++k) {
        const std::uint32_t cob = od_[key(static_cast<std::uint16_t>(0x1400 + k), 1)];
        if (!(cob & 0x80000000u) && (cob & 0x7FF) == f.id) {
            rpdo(k, f);
            return;
        }
    }
}

void VirtualCanopenNode::rpdo(int k, const CanFrame& f) {
    const std::uint16_t map = static_cast<std::uint16_t>(0x1600 + k);
    const std::uint32_t count = od_[key(map, 0)];
    if (count == 2 && od_[key(map, 1)] == 0x60C10120 && od_[key(map, 2)] == 0x60C10220) {
        // A PVT point: loaded only in Operation Enabled, mode 7 (as on el).
        if (mode_ == 7 && drive_.state() == cia402::State::OperationEnabled) {
            if (pvt_.receive(f.data)) ++points_;
            else if (pvt_.status() & canopen::pvt_status::kIntegrityError) ++integrity_errors_;
        }
        return;
    }
    int bit = 0;
    for (std::uint32_t i = 1; i <= count; ++i) {
        const std::uint32_t e = od_[key(map, static_cast<std::uint8_t>(i))];
        const int len = static_cast<int>(e & 0xFF);
        std::uint32_t v = 0;
        for (int b = 0; b < len; b += 8) v |= static_cast<std::uint32_t>(f.data[(bit + b) / 8]) << b;
        bit += len;
        if ((e >> 16) == 0x6040) {
            const std::uint16_t prev = cw_;
            cw_ = static_cast<std::uint16_t>(v);
            const bool rise = (cw_ & 0x10) && !(prev & 0x10);
            if (rise && mode_ == 7 && drive_.state() == cia402::State::OperationEnabled) pvt_.start();
            if (!(cw_ & 0x10) && (prev & 0x10)) pvt_.stop();
        } else if ((e >> 16) == 0x6060) {
            mode_ = static_cast<std::int8_t>(v);
        }
    }
}

void VirtualCanopenNode::tpdos(nanos t) {
    for (int k = 0; k < 4; ++k) {
        const std::uint32_t cob = od_[key(static_cast<std::uint16_t>(0x1800 + k), 1)];
        if (cob & 0x80000000u) continue;
        const std::uint16_t map = static_cast<std::uint16_t>(0x1A00 + k);
        std::array<std::uint8_t, 8> d{};
        int bit = 0;
        for (std::uint32_t i = 1; i <= od_[key(map, 0)] && bit < 64; ++i) {
            const std::uint32_t e = od_[key(map, static_cast<std::uint8_t>(i))];
            const int len = static_cast<int>(e & 0xFF);
            const std::uint32_t v = read(static_cast<std::uint16_t>(e >> 16), static_cast<std::uint8_t>(e >> 8)).value_or(0);
            for (int b = 0; b < len && bit + b < 64; b += 8) d[(bit + b) / 8] = static_cast<std::uint8_t>(v >> b);
            bit += len;
        }
        Tpdo& p = tpdo_[k];
        const nanos inhibit = static_cast<nanos>(od_[key(static_cast<std::uint16_t>(0x1800 + k), 3)]) * 100'000;
        const nanos event = static_cast<nanos>(od_[key(static_cast<std::uint16_t>(0x1800 + k), 5)]) * 1'000'000;
        const bool changed = !p.sent || d != p.data;
        if ((changed && t - p.last >= inhibit) || (event > 0 && t - p.last >= event)) {
            CanFrame f;
            f.id = cob & 0x7FF;
            f.len = static_cast<std::uint8_t>((bit + 7) / 8);
            f.data = d;
            outbox_.push_back(f);
            p.last = t;
            p.data = d;
            p.sent = true;
        }
    }
}

void VirtualCanopenNode::step(nanos t, nanos dt) {
    pvt_.step(static_cast<double>(dt) * 1e-9);
    ms_acc_ += dt;
    while (ms_acc_ >= 1'000'000) {
        ms_acc_ -= 1'000'000;
        const cia402::State st = drive_.state();
        if (st != cia402::State::OperationEnabled && pvt_.interpolating()) pvt_.stop();
        if (!pvt_.interpolating() && st != cia402::State::OperationEnabled) {
            pvt_.hold(static_cast<std::int64_t>(std::llround(drive_.position())));
        }
        Cia402Outputs out;
        out.controlword = cw_;
        out.mode = static_cast<std::int8_t>(cia402::Mode::CyclicSyncPosition);
        out.target_position = static_cast<std::int32_t>(pvt_.demand());
        out.velocity_offset = pvt_.interpolating() ? static_cast<std::int32_t>(std::llround(pvt_.demand_velocity())) : 0;
        drive_.step(out, 0.001);
        mem_.step(drive_.inputs().position_actual, out.target_position, drive_.inputs().torque_actual);
        const cia402::State now = drive_.state();
        if (now == cia402::State::FaultReactionActive && prev_state_ != cia402::State::FaultReactionActive &&
            prev_state_ != cia402::State::Fault) {
            emcy(drive_.error_code(), 0);
        }
        if (prev_state_ == cia402::State::Fault && now != cia402::State::Fault) emcy(0, 0);  // error reset
        prev_state_ = now;
    }
    // Life guarding (the drive watches the host's guard requests).
    const nanos life = static_cast<nanos>(read(0x100C, 0).value_or(0)) * read(0x100D, 0).value_or(0) * 1'000'000;
    if (guard_active_ && life > 0 && t - last_guard_ > life) {
        guard_active_ = false;
        if (read(0x6007, 0).value_or(1) != 0) fault(0x8130);
    }
    while (const auto e = pvt_.pop_event()) emcy(0xFF01, *e);
    if (nmt_ == 0x05) tpdos(t);
}

// ------------------------------------------------------------------------------------------

class VirtualHostPort final : public canopen::CanPort {
public:
    explicit VirtualHostPort(VirtualCanBus& bus) : bus_(bus) {}
    canopen::SendResult send(const CanFrame& f) noexcept override { return bus_.host_send(f); }
    bool recv(CanFrame& f, nanos& t) noexcept override { return bus_.host_recv(f, t); }
    std::string describe() const override { return "virtual CAN bus"; }

private:
    VirtualCanBus& bus_;
};

VirtualCanBus::VirtualCanBus(std::function<nanos()> clock, nanos latency_min, nanos latency_max, std::size_t tx_queue,
                             std::uint32_t seed)
    : clock_(std::move(clock)), lat_min_(latency_min), lat_max_(latency_max), tx_queue_(tx_queue),
      rng_(0x2545F4914F6CDD1Dull ^ (static_cast<std::uint64_t>(seed) << 17)) {}

VirtualCanopenNode& VirtualCanBus::add(std::unique_ptr<VirtualCanopenNode> n) {
    nodes_.push_back(std::move(n));
    return *nodes_.back();
}

std::unique_ptr<canopen::CanPort> VirtualCanBus::host_port() { return std::make_unique<VirtualHostPort>(*this); }

nanos VirtualCanBus::latency() noexcept {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 7;
    rng_ ^= rng_ << 17;
    const double u = static_cast<double>(rng_ >> 11) * (1.0 / 9007199254740992.0);
    return lat_min_ + static_cast<nanos>(u * static_cast<double>(lat_max_ - lat_min_));
}

canopen::SendResult VirtualCanBus::host_send(const CanFrame& f) {
    if (cut_) return canopen::SendResult::Error;
    const nanos now = clock_();
    std::size_t pending = 0;
    for (const Timed& x : to_nodes_) pending += x.at > now ? 1 : 0;
    if (pending >= tx_queue_) return canopen::SendResult::WouldBlock;
    const nanos at = std::max(now + latency(), last_to_nodes_);
    last_to_nodes_ = at;
    to_nodes_.push_back({at, f});
    ++host_sent_;
    return canopen::SendResult::Ok;
}

bool VirtualCanBus::host_recv(CanFrame& f, nanos& t) {
    if (to_host_.empty() || to_host_.front().at > clock_()) return false;
    f = to_host_.front().f;
    t = to_host_.front().at;
    to_host_.pop_front();
    return true;
}

void VirtualCanBus::advance() {
    const nanos target = clock_();
    if (now_ < 0) now_ = target;
    constexpr nanos kStep = 100'000;
    while (now_ < target) {
        const nanos dt = std::min(kStep, target - now_);
        const nanos s = now_ + dt;
        while (!to_nodes_.empty() && to_nodes_.front().at <= s) {
            const Timed x = to_nodes_.front();
            to_nodes_.pop_front();
            if (cut_) continue;
            for (auto& n : nodes_) n->on_frame(x.f, x.at);
        }
        for (auto& n : nodes_) {
            n->step(s, dt);
            for (const CanFrame& f : n->outbox()) {
                if (cut_) continue;
                const nanos at = std::max(s + latency(), last_to_host_);
                last_to_host_ = at;
                to_host_.push_back({at, f});
            }
            n->outbox().clear();
        }
        now_ = s;
    }
}

}  // namespace maxmount::sim
