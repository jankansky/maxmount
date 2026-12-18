// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/canopen/canopen_fieldbus.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <thread>

#include "maxmount/axis/axis.hpp"
#include "maxmount/cia402/cia402.hpp"
#include "maxmount/canopen/pvt.hpp"

namespace maxmount::canopen {

namespace {

constexpr std::uint32_t kNmtId = 0x000;
constexpr std::uint8_t kNmtStart = 0x01;
constexpr std::uint8_t kNmtPreOperational = 0x80;

constexpr std::uint32_t le32(const std::uint8_t* p) noexcept {
    return p[0] | p[1] << 8 | p[2] << 16 | static_cast<std::uint32_t>(p[3]) << 24;
}
constexpr std::uint16_t le16(const std::uint8_t* p) noexcept { return static_cast<std::uint16_t>(p[0] | p[1] << 8); }

std::string hex(std::uint32_t v, int digits) {
    char b[16];
    std::snprintf(b, sizeof b, "0x%0*X", digits, v);
    return b;
}

}  // namespace

struct CanopenFieldbus::Drive {
    explicit Drive(const CanopenDriveConfig& c, const PvtStreamParams& sp, nanos sdo_timeout)
        : cfg(c), sdo(c.node, sdo_timeout), streamer(sp) {}

    enum class Phase : std::uint8_t { Off, Clearing, Streaming };

    CanopenDriveConfig cfg;
    SdoChannel sdo;
    PvtStreamer streamer;
    PositionUnwrapper unwrap;  // of the Controller's targets
    std::int64_t last_target = 0;
    bool has_target = false;

    Cia402Inputs in{};    // as the drive reports it
    Cia402Inputs view{};  // what the Controller sees (Fault while mount-rt holds the drive)
    Cia402Outputs out{};
    std::uint16_t pvt = pvt_status::kEmpty;
    std::int32_t demand = 0;
    std::uint32_t drive_time_us = 0;
    std::uint16_t emcy_code = 0;  // the newest error emergency (0: none or reset)

    nanos last_rx = 0;
    nanos last_guard_tx = 0;
    nanos cw_at = 0;
    std::uint32_t cw_sent = 0x10000;  // none yet
    std::uint16_t prev_cw = 0;

    Phase phase = Phase::Off;
    int clear_step = 0;
    std::uint8_t clear_counter = 0;
    bool start_bit = false;

    std::uint16_t latched = 0;  // kStreamFault / kDriveRestarted / kDriveSilent, until a fault reset
    nanos latched_at = 0;
    std::atomic<bool> restarted{false};  // boot-up seen; supervise() re-runs the set-up
    std::string note;                    // for supervise(): what happened (real-time side writes it once)
    std::atomic<bool> note_ready{false};
    std::atomic<std::uint8_t> pending_nmt{0};  // an NMT command for the real-time thread to send

    void latch(std::uint16_t code, nanos now, const std::string& why) {
        if (latched == 0) {
            latched = code;
            latched_at = now;
            if (!note_ready.load(std::memory_order_acquire)) {
                note = why;
                note_ready.store(true, std::memory_order_release);
            }
        }
    }
};

CanopenFieldbus::CanopenFieldbus(CanopenConfig cfg, std::unique_ptr<CanPort> port)
    : cfg_(std::move(cfg)), port_(std::move(port)) {
    if (!cfg_.clock) cfg_.clock = [] { return monotonic_ns(); };
    for (const auto& dc : cfg_.drives) drives_.push_back(std::make_unique<Drive>(dc, cfg_.stream, cfg_.sdo_timeout_ns));
    txq_.reserve(256);
}

CanopenFieldbus::~CanopenFieldbus() = default;

const Cia402Inputs& CanopenFieldbus::inputs(std::size_t d) const { return drives_.at(d)->view; }
Cia402Outputs& CanopenFieldbus::outputs(std::size_t d) { return drives_.at(d)->out; }
const PvtStreamer& CanopenFieldbus::streamer(std::size_t d) const { return drives_.at(d)->streamer; }
std::uint16_t CanopenFieldbus::pvt_status(std::size_t d) const { return drives_.at(d)->pvt; }

FieldbusStats CanopenFieldbus::stats() const { return stats_; }

DriveCaps CanopenFieldbus::caps(std::size_t d) const {
    DriveCaps c;
    c.streaming = true;
    c.command_lead_ns = drives_.at(d)->streamer.lead_ns();
    c.homing = false;
    c.excitation = false;
    c.touch_probe = false;
    return c;
}

// ------------------------------------------------------------------------------ bus traffic

void CanopenFieldbus::tx(const CanFrame& f) {
    if (!txq_.empty()) {  // keep the order: PVT points must arrive in sequence
        txq_.push_back(f);
        ++can_stats_.tx_retries;
        return;
    }
    switch (port_->send(f)) {
        case SendResult::Ok: ++can_stats_.tx_frames; break;
        case SendResult::WouldBlock:
            txq_.push_back(f);
            ++can_stats_.tx_retries;
            break;
        case SendResult::Error: ++can_stats_.tx_errors; break;
    }
}

void CanopenFieldbus::flush() {
    std::size_t i = 0;
    for (; i < txq_.size(); ++i) {
        const SendResult r = port_->send(txq_[i]);
        if (r == SendResult::WouldBlock) break;
        if (r == SendResult::Ok) ++can_stats_.tx_frames;
        else ++can_stats_.tx_errors;
    }
    txq_.erase(txq_.begin(), txq_.begin() + static_cast<std::ptrdiff_t>(i));
}

void CanopenFieldbus::nmt(std::uint8_t command, std::uint8_t node) {
    CanFrame f;
    f.id = kNmtId;
    f.len = 2;
    f.data[0] = command;
    f.data[1] = node;
    tx(f);
}

void CanopenFieldbus::handle(const CanFrame& f, nanos t) {
    ++can_stats_.rx_frames;
    const nanos tc = t + offset_;
    for (auto& dp : drives_) {
        Drive& d = *dp;
        const std::uint32_t n = d.cfg.node;
        const std::uint32_t id = f.id;
        if (id != 0x080 + n && id != 0x180 + n && id != 0x280 + n && id != 0x380 + n && id != 0x480 + n &&
            id != 0x580 + n && id != 0x700 + n) {
            continue;
        }
        d.last_rx = t;
        if (f.rtr) return;
        const std::uint8_t* b = f.data.data();
        if (id == 0x580 + n) {
            d.sdo.on_frame(f);
        } else if (id == 0x180 + n && f.len >= 4) {
            d.in.statusword = le16(b);
            d.pvt = le16(b + 2);
        } else if (id == 0x280 + n && f.len >= 8) {
            d.in.position_actual = static_cast<std::int32_t>(le32(b));
            d.in.following_error = static_cast<std::int32_t>(le32(b + 4));
        } else if (id == 0x380 + n && f.len >= 8) {
            d.demand = static_cast<std::int32_t>(le32(b));
            d.drive_time_us = le32(b + 4);
        } else if (id == 0x480 + n && f.len >= 6) {
            d.in.velocity_actual = static_cast<std::int32_t>(le32(b));
            d.in.torque_actual = static_cast<std::int16_t>(le16(b + 4));
        } else if (id == 0x080 + n) {
            ++can_stats_.emergencies;
            if (const auto st = pvt_status_from_emcy(b, f.len)) {
                d.pvt = *st;
                if (d.phase == Drive::Phase::Streaming) d.streamer.on_status(tc, *st);
            } else if (f.len >= 2) {
                d.emcy_code = le16(b);  // 0 = error reset / no error
            }
        } else if (id == 0x700 + n && f.len >= 1) {
            if ((b[0] & 0x7F) == 0x00) {  // boot-up: the drive restarted, its RAM settings are gone
                d.restarted.store(true, std::memory_order_release);
                d.latch(kDriveRestarted, tc, d.cfg.name + ": drive restarted (boot-up message); set-up to be re-run");
            } else {
                ++can_stats_.guard_replies;
            }
        }
        return;
    }
}

// ------------------------------------------------------------------------------ real time

bool CanopenFieldbus::receive() {
    rt_active_.store(true, std::memory_order_release);
    ++stats_.cycles;
    CanFrame f;
    nanos t = 0;
    for (int k = 0; k < 1024 && port_->recv(f, t); ++k) handle(f, t);
    const nanos now = host_now();
    bool fresh = true;
    for (auto& dp : drives_) {
        Drive& d = *dp;
        if (now - d.last_rx > cfg_.silent_after_ns) {
            fresh = false;
            d.latch(kDriveSilent, now + offset_, d.cfg.name + ": no frame for " +
                                                     std::to_string((now - d.last_rx) / 1'000'000) + " ms (bus or adapter lost?)");
        }
        d.view = d.in;
        d.view.error_code = d.emcy_code;
        if (d.latched) {
            d.view.statusword = cia402::encode(cia402::State::Fault);
            d.view.error_code = d.latched;
        }
    }
    if (!fresh) ++stats_.lost_frames;
    return fresh;
}

bool CanopenFieldbus::send() {
    const nanos host = host_now();
    const nanos now = host + offset_;
    for (auto& dp : drives_) {
        Drive& d = *dp;
        const Cia402Outputs& o = d.out;
        const cia402::State st = cia402::decode(d.in.statusword);

        // A fault reset (rising bit 7) also clears mount-rt's own latch, once the cause is gone.
        const bool reset_edge = (o.controlword & cia402::cw::FaultReset) && !(d.prev_cw & cia402::cw::FaultReset);
        d.prev_cw = o.controlword;
        if (d.latched && reset_edge) {
            const bool cause_gone = (d.latched != kDriveRestarted || !d.restarted.load(std::memory_order_acquire)) &&
                                    (d.latched != kDriveSilent || host - d.last_rx <= cfg_.silent_after_ns);
            if (cause_gone) d.latched = 0;
        }

        // The stream: from Operation Enabled, clear the buffer, anchor, preload, start.
        const bool enabled = st == cia402::State::OperationEnabled && d.latched == 0;
        if (!enabled) {
            if (d.phase == Drive::Phase::Clearing) d.sdo.cancel(SdoChannel::Owner::Rt);
            if (d.phase != Drive::Phase::Off) d.streamer.end();
            d.phase = Drive::Phase::Off;
            d.start_bit = false;
            d.has_target = false;
        } else if (d.phase == Drive::Phase::Off) {
            if (d.sdo.post(SdoChannel::Owner::Rt, {0x2074, 0, true, pvt_command::kClear, 2})) {
                d.phase = Drive::Phase::Clearing;
                d.clear_step = 0;
            }
        } else if (d.phase == Drive::Phase::Clearing) {
            if (const auto r = d.sdo.take(SdoChannel::Owner::Rt)) {
                if (!r->ok) {
                    d.latch(kStreamFault, now, d.cfg.name + ": PVT buffer set-up failed at step " + std::to_string(d.clear_step) +
                                                   (r->timeout ? " (no reply)" : " (abort " + hex(r->abort, 8) + ")"));
                } else if (d.clear_step == 0) {
                    d.clear_step = 1;
                    d.sdo.post(SdoChannel::Owner::Rt,
                               {0x2074, 0, true, pvt_command::set_low(d.streamer.low_threshold()), 2});
                } else if (d.clear_step == 1) {
                    d.clear_step = 2;
                    d.sdo.post(SdoChannel::Owner::Rt, {0x2072, 0, false, 0, 2});
                } else if (d.clear_step == 2) {
                    d.clear_counter = static_cast<std::uint8_t>(r->value & pvt_status::kCounterMask);
                    d.pvt = static_cast<std::uint16_t>(r->value);
                    d.clear_step = 3;
                    d.sdo.post(SdoChannel::Owner::Rt, {0x6062, 0, false, 0, 4});
                } else {
                    // The demand position, extended next to the Controller's targets.
                    const auto dem = static_cast<std::int32_t>(r->value);
                    const std::int64_t ref = d.has_target ? d.last_target : dem;
                    const std::int64_t anchor =
                        ref + static_cast<std::int32_t>(static_cast<std::uint32_t>(dem) - static_cast<std::uint32_t>(ref));
                    d.streamer.begin(now, anchor, d.clear_counter);
                    d.phase = Drive::Phase::Streaming;
                }
            }
        }
        if (d.phase != Drive::Phase::Off && o.target_time != 0) {
            d.last_target = d.unwrap.update(o.target_position);
            d.has_target = true;
        }
        if (d.phase == Drive::Phase::Streaming) {
            d.streamer.push({o.target_time, static_cast<double>(d.last_target), o.target_velocity});
            Frame frames[16];
            const std::size_t n = d.streamer.poll(frames, 16);
            for (std::size_t k = 0; k < n; ++k) {
                CanFrame f;
                f.id = 0x500u + d.cfg.node;
                f.len = 8;
                f.data = frames[k];
                tx(f);
            }
            if (d.streamer.ready_to_start() && !d.start_bit) {
                d.start_bit = true;
                d.streamer.started(now);
            }
            if (d.streamer.state() == PvtStreamer::State::Failed) {
                static constexpr const char* kWhy[] = {"none", "integrity error", "buffer overflow", "buffer ran empty",
                                                       "point out of range", "unexpected status"};
                d.latch(kStreamFault, now, d.cfg.name + ": PVT stream failed: " + kWhy[static_cast<int>(d.streamer.failure())]);
                d.streamer.end();
                d.phase = Drive::Phase::Off;
                d.start_bit = false;
            }
        }

        // Controlword: the Controller's, or quick stop then power off while latched.
        std::uint16_t cw = o.controlword;
        if (d.latched) {
            const bool powered = st == cia402::State::OperationEnabled || st == cia402::State::QuickStopActive;
            cw = powered && now - d.latched_at < cfg_.quick_stop_hold_ns ? cia402::cw::QuickStop : cia402::cw::DisableVoltage;
            if (reset_edge) cw |= cia402::cw::FaultReset;
        }
        cw |= 0x0040;  // relative PVT positions
        if (d.start_bit) cw |= 0x0010;
        if (cw != d.cw_sent || host - d.cw_at >= cfg_.controlword_refresh_ns) {
            CanFrame f;
            f.id = 0x200u + d.cfg.node;
            f.len = 2;
            f.data[0] = static_cast<std::uint8_t>(cw);
            f.data[1] = static_cast<std::uint8_t>(cw >> 8);
            tx(f);
            d.cw_sent = cw;
            d.cw_at = host;
        }

        // Node guarding (the drive's life guarding watches these).
        if (d.cfg.guard_time_ms > 0 && host - d.last_guard_tx >= cfg_.guard_period_ns) {
            CanFrame f;
            f.id = 0x700u + d.cfg.node;
            f.len = 1;
            f.rtr = true;
            tx(f);
            d.last_guard_tx = host;
        }
        if (const std::uint8_t c = d.pending_nmt.load(std::memory_order_acquire)) {
            nmt(c, d.cfg.node);
            d.pending_nmt.store(0, std::memory_order_release);
        }
        d.sdo.service(*port_, host);
    }
    flush();
    std::uint64_t to = 0;
    for (auto& dp : drives_) to += dp->sdo.timeouts();
    can_stats_.sdo_timeouts = to;
    return true;
}

// ------------------------------------------------------------------------------ SDO, set-up

void CanopenFieldbus::pump() {
    CanFrame f;
    nanos t = 0;
    while (port_->recv(f, t)) handle(f, t);
    const nanos host = host_now();
    for (auto& d : drives_) d->sdo.service(*port_, host);
    flush();
}

bool CanopenFieldbus::sdo_sync(Drive& d, const SdoJob& j, SdoResult& r) {
    const bool rt = rt_active_.load(std::memory_order_acquire);
    const nanos t0 = host_now();
    const nanos limit = cfg_.sdo_timeout_ns * 5;
    while (!d.sdo.post(SdoChannel::Owner::External, j)) {
        if (host_now() - t0 > limit) {
            error_ = d.cfg.name + ": SDO channel busy";
            return false;
        }
        if (rt) std::this_thread::sleep_for(std::chrono::microseconds(500));
        else pump();
    }
    for (;;) {
        if (const auto res = d.sdo.take(SdoChannel::Owner::External)) {
            r = *res;
            if (!r.ok) {
                error_ = d.cfg.name + ": SDO " + (j.write ? "write " : "read ") + hex(j.index, 4) + ":" +
                         std::to_string(j.subindex) + (r.timeout ? ": no reply" : ": abort " + hex(r.abort, 8));
            }
            return r.ok;
        }
        if (host_now() - t0 > limit) {
            d.sdo.cancel(SdoChannel::Owner::External);
            error_ = d.cfg.name + ": SDO " + hex(j.index, 4) + ": no result";
            return false;
        }
        if (rt) std::this_thread::sleep_for(std::chrono::microseconds(200));
        else pump();
    }
}

bool CanopenFieldbus::sdo_write(Drive& d, std::uint16_t index, std::uint8_t sub, std::uint32_t value, std::uint8_t size) {
    SdoResult r;
    return sdo_sync(d, {index, sub, true, value, size}, r);
}

std::optional<std::uint32_t> CanopenFieldbus::sdo_read(Drive& d, std::uint16_t index, std::uint8_t sub) {
    SdoResult r;
    if (!sdo_sync(d, {index, sub, false, 0, 0}, r)) return std::nullopt;
    return r.value;
}

bool CanopenFieldbus::map_pdo(Drive& d, std::uint16_t comm, std::uint16_t map, std::uint32_t cob, bool tx_pdo,
                              const std::vector<std::uint32_t>& entries, std::uint16_t inhibit, std::uint16_t event_ms) {
    if (!sdo_write(d, comm, 1, 0x80000000u | cob, 4)) return false;  // invalid while remapping
    if (entries.empty()) return true;                                // left disabled
    if (!sdo_write(d, map, 0, 0, 1)) return false;
    for (std::size_t i = 0; i < entries.size(); ++i) {
        if (!sdo_write(d, map, static_cast<std::uint8_t>(i + 1), entries[i], 4)) return false;
    }
    if (!sdo_write(d, map, 0, static_cast<std::uint32_t>(entries.size()), 1)) return false;
    if (!sdo_write(d, comm, 2, 255, 1)) return false;  // asynchronous (on change / timer)
    if (tx_pdo) {
        if (!sdo_write(d, comm, 3, inhibit, 2)) return false;
        if (!sdo_write(d, comm, 5, event_ms, 2)) return false;
    }
    return sdo_write(d, comm, 1, cob, 4);
}

bool CanopenFieldbus::setup_drive(Drive& d) {
    const std::uint32_t n = d.cfg.node;
    const auto sw = sdo_read(d, 0x6041, 0);
    if (!sw) return false;
    const cia402::State st = cia402::decode(static_cast<std::uint16_t>(*sw));
    if (st == cia402::State::OperationEnabled || st == cia402::State::QuickStopActive) {
        error_ = d.cfg.name + ": drive is enabled (statusword " + hex(*sw, 4) + "); another master? refusing to set it up";
        return false;
    }
    for (const SdoExpect& e : d.cfg.expect) {
        const auto v = sdo_read(d, e.index, e.subindex);
        if (!v) return false;
        const std::uint32_t mask = e.size >= 4 ? 0xFFFFFFFFu : (1u << (8 * e.size)) - 1u;
        if ((*v & mask) != (e.value & mask)) {
            error_ = d.cfg.name + ": " + (e.name.empty() ? hex(e.index, 4) : e.name) + " reads " + hex(*v & mask, 2 * e.size) +
                     ", expected " + hex(e.value & mask, 2 * e.size) + " (store the commissioned settings in the drive first)";
            return false;
        }
    }
    request_nmt(d, kNmtPreOperational);  // PDOs may be remapped only here
    // Receive PDOs: RPDO1 = controlword, RPDO4 = the PVT point; 2 and 3 off.
    if (!map_pdo(d, 0x1400, 0x1600, 0x200 + n, false, {0x60400010}, 0, 0)) return false;
    if (!map_pdo(d, 0x1401, 0x1601, 0x300 + n, false, {}, 0, 0)) return false;
    if (!map_pdo(d, 0x1402, 0x1602, 0x400 + n, false, {}, 0, 0)) return false;
    if (!map_pdo(d, 0x1403, 0x1603, 0x500 + n, false, {0x60C10120, 0x60C10220}, 0, 0)) return false;
    // Transmit PDOs.
    const auto& c = d.cfg;
    if (!map_pdo(d, 0x1800, 0x1A00, 0x180 + n, true, {0x60410010, 0x20720010}, c.status_inhibit, c.status_event_ms)) return false;
    if (!map_pdo(d, 0x1801, 0x1A01, 0x280 + n, true, {0x60640020, 0x60F40020}, c.position_inhibit, c.position_event_ms)) return false;
    if (!map_pdo(d, 0x1802, 0x1A02, 0x380 + n, true, {0x60620020, 0x10130020}, c.demand_inhibit, c.demand_event_ms)) return false;
    if (!map_pdo(d, 0x1803, 0x1A03, 0x480 + n, true, {0x606C0020, 0x60770010}, c.torque_inhibit, c.torque_event_ms)) return false;
    // Interpolated position, PVT, relative; the buffer; stops and communication loss.
    const auto r208e = sdo_read(d, 0x208E, 0);
    if (!r208e) return false;
    if (!sdo_write(d, 0x208E, 0, *r208e & ~0x0100u, 2)) return false;  // new-style PT/PVT
    if (!sdo_write(d, 0x6060, 0, 7, 1)) return false;
    if (!sdo_write(d, 0x60C0, 0, 0xFFFF, 2)) return false;  // -1: PVT
    if (!sdo_write(d, 0x2073, 0, static_cast<std::uint32_t>(cfg_.stream.capacity), 2)) return false;
    if (!sdo_write(d, 0x2074, 0, pvt_command::kClear, 2)) return false;
    if (!sdo_write(d, 0x2074, 0, pvt_command::kSetCounter, 2)) return false;  // counter 0
    if (!sdo_write(d, 0x2074, 0, pvt_command::set_low(d.streamer.low_threshold()), 2)) return false;
    if (!sdo_write(d, 0x605A, 0, c.quick_stop_option, 2)) return false;
    if (!sdo_write(d, 0x6007, 0, c.comm_loss_option, 2)) return false;
    for (const SdoSetting& s : c.settings) {
        if (!sdo_write(d, s.index, s.subindex, s.value, s.size)) return false;
    }
    // Life guarding: starts with the first guard request (from the real-time loop).
    if (!sdo_write(d, 0x100C, 0, c.guard_time_ms, 2)) return false;
    if (!sdo_write(d, 0x100D, 0, c.life_time_factor, 1)) return false;
    // The current state, before the PDOs report changes.
    const auto sw2 = sdo_read(d, 0x6041, 0);
    const auto pos = sdo_read(d, 0x6064, 0);
    const auto pvt = sdo_read(d, 0x2072, 0);
    const auto dem = sdo_read(d, 0x6062, 0);
    if (!sw2 || !pos || !pvt || !dem) return false;
    if (!rt_active_.load(std::memory_order_acquire)) {  // else the PDOs bring them
        d.in.statusword = static_cast<std::uint16_t>(*sw2);
        d.in.position_actual = static_cast<std::int32_t>(*pos);
        d.pvt = static_cast<std::uint16_t>(*pvt);
        d.demand = static_cast<std::int32_t>(*dem);
        d.view = d.in;
        d.last_rx = host_now();
    }
    request_nmt(d, kNmtStart);
    return true;
}

void CanopenFieldbus::request_nmt(Drive& d, std::uint8_t command) {
    if (!rt_active_.load(std::memory_order_acquire)) {
        nmt(command, d.cfg.node);
        for (int i = 0; i < 20; ++i) pump();
        return;
    }
    d.pending_nmt.store(command, std::memory_order_release);
    for (int i = 0; i < 200 && d.pending_nmt.load(std::memory_order_acquire) != 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));  // the drive changes state
}

bool CanopenFieldbus::start() {
    error_.clear();
    if (!port_) {
        std::vector<std::uint32_t> ids{kNmtId};
        for (const auto& d : cfg_.drives) {
            for (const std::uint32_t base : {0x080u, 0x180u, 0x280u, 0x380u, 0x480u, 0x580u, 0x700u}) ids.push_back(base + d.node);
        }
        port_ = open_socketcan(cfg_.interface, ids, error_);
        if (!port_) return false;
    }
    rt_active_.store(false, std::memory_order_release);
    for (auto& d : drives_) {
        if (!setup_drive(*d)) return false;
    }
    for (int i = 0; i < 20; ++i) pump();
    return true;
}

void CanopenFieldbus::stop() {
    rt_active_.store(false, std::memory_order_release);
    if (!port_) return;
    for (auto& dp : drives_) {
        Drive& d = *dp;
        // Off, then no life guarding (else the drive faults once the guard requests stop), then
        // the PDOs quiet.
        CanFrame f;
        f.id = 0x200u + d.cfg.node;
        f.len = 2;
        tx(f);
        (void)sdo_write(d, 0x100C, 0, 0, 2);
        nmt(kNmtPreOperational, d.cfg.node);
    }
    for (int i = 0; i < 20; ++i) pump();
}

std::optional<std::uint32_t> CanopenFieldbus::read_sdo(std::size_t d, std::uint16_t index, std::uint8_t subindex,
                                                       std::size_t bytes) {
    if (d >= drives_.size() || !port_) return std::nullopt;
    std::lock_guard<std::mutex> lock(sdo_mutex_);
    SdoResult r;
    if (!sdo_sync(*drives_[d], {index, subindex, false, 0, static_cast<std::uint8_t>(bytes)}, r)) return std::nullopt;
    return r.value;
}

bool CanopenFieldbus::write_sdo(std::size_t d, std::uint16_t index, std::uint8_t subindex, std::uint32_t value,
                                std::size_t bytes) {
    if (d >= drives_.size() || !port_ || (bytes != 1 && bytes != 2 && bytes != 4)) return false;
    std::lock_guard<std::mutex> lock(sdo_mutex_);
    SdoResult r;
    return sdo_sync(*drives_[d], {index, subindex, true, value, static_cast<std::uint8_t>(bytes)}, r);
}

std::string CanopenFieldbus::supervise() {
    std::string report;
    const auto add = [&](const std::string& s) { report += (report.empty() ? "" : "; ") + s; };
    for (auto& dp : drives_) {
        Drive& d = *dp;
        if (d.note_ready.load(std::memory_order_acquire)) {
            add(d.note);
            d.note.clear();
            d.note_ready.store(false, std::memory_order_release);
        }
        if (d.restarted.load(std::memory_order_acquire)) {
            std::lock_guard<std::mutex> lock(sdo_mutex_);
            if (setup_drive(d)) {
                d.restarted.store(false, std::memory_order_release);
                add(d.cfg.name + ": set-up re-run after the restart; fault reset to continue");
            } else {
                add(d.cfg.name + ": set-up after the restart failed: " + error_);
            }
        }
    }
    return report;
}

}  // namespace maxmount::canopen
