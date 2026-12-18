// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/sim/sim_pvt.hpp"

#include <algorithm>
#include <cmath>

namespace maxmount::sim {

namespace ps = canopen::pvt_status;

SimPvtDrive::SimPvtDrive(Params p) : p_(p) {}

void SimPvtDrive::set_flags(std::uint16_t bits) noexcept {
    const std::uint16_t rising = static_cast<std::uint16_t>(bits & ~flags_);
    flags_ |= bits;
    if (rising && ev_count_ < events_.size()) {
        events_[(ev_head_ + ev_count_++) % events_.size()] = status();
    }
}

std::uint16_t SimPvtDrive::status() const noexcept { return static_cast<std::uint16_t>(flags_ | counter_); }

std::optional<std::uint16_t> SimPvtDrive::pop_event() noexcept {
    if (ev_count_ == 0) return std::nullopt;
    const std::uint16_t e = events_[ev_head_];
    ev_head_ = (ev_head_ + 1) % events_.size();
    --ev_count_;
    return e;
}

void SimPvtDrive::hold(std::int64_t demand) noexcept {
    if (running_) return;
    demand_ = static_cast<double>(demand);
    demand_vel_ = 0.0;
}

void SimPvtDrive::clear() noexcept {
    head_ = count_ = 0;
    flags_ = ps::kEmpty;
}

void SimPvtDrive::set_counter(std::uint8_t c) noexcept { counter_ = c & 0x7F; }

bool SimPvtDrive::receive(const canopen::Frame& f) noexcept {
    const canopen::PvtPoint pt = canopen::decode(f);
    if (p_.integrity && pt.counter != counter_) {
        set_flags(ps::kIntegrityError);
        return false;
    }
    if (static_cast<int>(count_) >= p_.capacity) {
        flags_ &= static_cast<std::uint16_t>(~ps::kFull);  // an emergency for every refused point
        set_flags(ps::kFull);
        return false;
    }
    buf_[(head_ + count_) % buf_.size()] = pt;
    ++count_;
    counter_ = (counter_ + 1) & 0x7F;
    flags_ &= static_cast<std::uint16_t>(~(ps::kIntegrityError | ps::kEmpty));
    if (static_cast<int>(count_) > p_.low) flags_ &= static_cast<std::uint16_t>(~ps::kLow);
    if (static_cast<int>(count_) >= p_.capacity) set_flags(ps::kFull);
    return true;
}

void SimPvtDrive::start() noexcept {
    if (running_) return;
    running_ = true;
    stopping_ = false;
    in_segment_ = false;
    v1_ = 0.0;  // from rest
}

void SimPvtDrive::stop() noexcept {
    running_ = false;
    stopping_ = false;
    in_segment_ = false;
    demand_vel_ = 0.0;
}

std::uint32_t SimPvtDrive::timestamp_us() const noexcept {
    const auto ms = static_cast<std::uint64_t>(std::floor(clock_s_ * 1000.0));
    return static_cast<std::uint32_t>(ms * 1000u);
}

void SimPvtDrive::step(double host_dt) noexcept {
    const double end = clock_s_ + host_dt * (1.0 + p_.ppm * 1e-6);
    if (next_sample_s_ <= clock_s_) next_sample_s_ = (std::floor(clock_s_ / p_.sample_s) + 1.0) * p_.sample_s;
    while (next_sample_s_ <= end) {
        clock_s_ = next_sample_s_;
        sample();
        next_sample_s_ += p_.sample_s;
    }
    clock_s_ = end;
    evaluate();
}

// At a boundary: the next point starts here, or the buffer is empty.
bool SimPvtDrive::next_segment() noexcept {
    if (count_ == 0) {
        in_segment_ = false;
        if (v1_ != 0.0) {
            set_flags(ps::kEmpty | ps::kQuickStopEmpty);
            stopping_ = true;
            demand_vel_ = v1_ / p_.sample_s;
        } else {
            set_flags(ps::kEmpty);
            demand_vel_ = 0.0;
        }
        return false;
    }
    const canopen::PvtPoint pt = buf_[head_];
    head_ = (head_ + 1) % buf_.size();
    --count_;
    p0_ = demand_;
    v0_ = v1_;
    p1_ = p0_ + pt.pos;
    v1_ = pt.vel / 256.0;
    n_ = std::max<int>(1, pt.time);
    k_ = 0;
    seg_start_s_ = clock_s_;
    in_segment_ = true;
    if (static_cast<int>(count_) <= p_.low) set_flags(ps::kLow);
    return true;
}

void SimPvtDrive::sample() noexcept {
    if (!running_) return;
    if (stopping_) {
        const double dv = p_.quick_stop_decel * p_.sample_s;
        demand_vel_ = demand_vel_ > 0 ? std::max(0.0, demand_vel_ - dv) : std::min(0.0, demand_vel_ + dv);
        demand_ += demand_vel_ * p_.sample_s;
        return;
    }
    if (in_segment_ && ++k_ < n_) return;
    if (in_segment_) {  // the segment ends at this sample: its end values exactly
        demand_ = p1_;
        in_segment_ = false;
    }
    next_segment();
}

void SimPvtDrive::evaluate() noexcept {
    if (!running_ || stopping_ || !in_segment_) return;
    const double dur = n_ * p_.sample_s;
    const double s = std::clamp((clock_s_ - seg_start_s_) / dur, 0.0, 1.0), s2 = s * s, s3 = s2 * s;
    const double m0 = v0_ * n_, m1 = v1_ * n_;
    demand_ = (2 * s3 - 3 * s2 + 1) * p0_ + (s3 - 2 * s2 + s) * m0 + (-2 * s3 + 3 * s2) * p1_ + (s3 - s2) * m1;
    const double ds = (6 * s2 - 6 * s) * p0_ + (3 * s2 - 4 * s + 1) * m0 + (-6 * s2 + 6 * s) * p1_ + (3 * s2 - 2 * s) * m1;
    demand_vel_ = ds / dur;
}

// ------------------------------------------------------------------------------------------

SimStreamingFieldbus::SimStreamingFieldbus(std::vector<bool> streaming, double cycle_s, SimStreamingParams p,
                                           SimDriveParams drive)
    : streaming_(std::move(streaming)), cycle_s_(cycle_s), p_(p), inner_(streaming_.size(), cycle_s, drive),
      out_(streaming_.size()), view_(streaming_.size()), rng_(0x9E3779B97F4A7C15ull ^ p.seed) {
    p_.drive.low = p_.stream.depth - 1;
    p_.drive.capacity = p_.stream.capacity;
    p_.drive.sample_s = p_.stream.sample_s;
    for (const bool s : streaming_) {
        if (!s) {
            axes_.push_back(nullptr);
            continue;
        }
        auto a = std::make_unique<Axis>(Axis{SimPvtDrive(p_.drive), canopen::PvtStreamer(p_.stream), {}, {}, {}});
        a->to_drive.reserve(256);
        a->to_host.reserve(256);
        axes_.push_back(std::move(a));
    }
}

bool SimStreamingFieldbus::start() { return inner_.start(); }

bool SimStreamingFieldbus::receive() {
    const bool fresh = inner_.receive();
    for (std::size_t d = 0; d < view_.size(); ++d) {
        view_[d] = inner_.inputs(d);
        if (axes_[d] && axes_[d]->faulted) {
            view_[d].statusword = cia402::encode(cia402::State::Fault);
            view_[d].error_code = kStreamFault;
        }
    }
    return fresh;
}
void SimStreamingFieldbus::stop() { inner_.stop(); }

DriveCaps SimStreamingFieldbus::caps(std::size_t d) const {
    if (!axes_.at(d)) return {};
    DriveCaps c;
    c.streaming = true;
    c.command_lead_ns = axes_[d]->streamer.lead_ns();
    c.homing = false;
    c.excitation = false;
    c.touch_probe = false;
    return c;
}

nanos SimStreamingFieldbus::latency() noexcept {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 7;
    rng_ ^= rng_ << 17;
    const double u = static_cast<double>(rng_ >> 11) * (1.0 / 9007199254740992.0);
    return p_.latency_min_ns + static_cast<nanos>(u * static_cast<double>(p_.latency_max_ns - p_.latency_min_ns));
}

void SimStreamingFieldbus::deliver(Axis& a, nanos until) noexcept {
    std::size_t i = 0;
    for (; i < a.to_drive.size() && a.to_drive[i].at <= until; ++i) {
        const Msg& m = a.to_drive[i];
        switch (m.kind) {
            case Msg::Kind::Point: a.drive.receive(m.frame); break;
            case Msg::Kind::Start: a.drive.start(); break;
            case Msg::Kind::Stop:
                a.drive.stop();
                a.drive.clear();
                break;
            case Msg::Kind::Status: break;
        }
    }
    a.to_drive.erase(a.to_drive.begin(), a.to_drive.begin() + static_cast<std::ptrdiff_t>(i));
    i = 0;
    for (; i < a.to_host.size() && a.to_host[i].at <= until; ++i) a.streamer.on_status(a.to_host[i].at, a.to_host[i].status);
    a.to_host.erase(a.to_host.begin(), a.to_host.begin() + static_cast<std::ptrdiff_t>(i));
}

bool SimStreamingFieldbus::send() {
    // This cycle's host time, from a streaming axis's command time (else one cycle on).
    nanos now = last_now_ + static_cast<nanos>(std::llround(cycle_s_ * 1e9));
    for (std::size_t d = 0; d < axes_.size(); ++d) {
        if (axes_[d] && out_[d].target_time != 0) {
            now = out_[d].target_time - axes_[d]->streamer.lead_ns();
            break;
        }
    }
    // The drives' clocks run in host time: a late cycle (an overrun on a host without real-time
    // scheduling) advances them by as much, as the real drive's clock does not wait for the host.
    const nanos nominal = static_cast<nanos>(std::llround(cycle_s_ * 1e9));
    const nanos dt = last_now_ == 0 ? nominal : std::clamp<nanos>(now - last_now_, 0, 100 * nominal);
    for (std::size_t d = 0; d < axes_.size(); ++d) {
        Cia402Outputs& o = out_[d];
        if (!axes_[d]) {
            inner_.outputs(d) = o;
            continue;
        }
        Axis& a = *axes_[d];
        const cia402::State inner_state = inner_.drive(d).state();
        const bool enabled = inner_state == cia402::State::OperationEnabled;
        using S = canopen::PvtStreamer::State;
        const bool reset_edge = (o.controlword & cia402::cw::FaultReset) && !(a.prev_cw & cia402::cw::FaultReset);
        a.prev_cw = o.controlword;
        if (a.faulted && reset_edge) {
            a.faulted = false;
            a.streamer.end();
        }
        const auto post = [&](std::vector<Msg>& q, nanos& last, Msg m) {
            m.at = std::max(m.at, last);  // CAN and USB keep frames in order
            last = m.at;
            q.push_back(m);
        };
        if (a.faulted) {
            // Waiting for a fault reset; the stream has ended.
        } else if (a.streamer.state() == S::Idle) {
            a.drive.hold(static_cast<std::int64_t>(std::llround(inner_.drive(d).position())));
            if (enabled) {
                a.drive.clear();
                a.streamer.begin(now, a.drive.demand(), a.drive.counter());
                a.start_sent = false;
            }
        } else if (!enabled) {
            a.streamer.end();
            post(a.to_drive, a.last_to_drive, {now + latency(), Msg::Kind::Stop});
        }
        if (!a.faulted && a.streamer.state() != S::Idle) {
            const double pos = static_cast<double>(a.unwrap.update(o.target_position));
            a.streamer.push({o.target_time, pos, o.target_velocity});
            if (now >= a.stall_until) {
                canopen::Frame frames[16];
                const std::size_t n = a.streamer.poll(frames, 16);
                for (std::size_t k = 0; k < n; ++k) {
                    Msg m{now + latency(), Msg::Kind::Point};
                    m.frame = frames[k];
                    post(a.to_drive, a.last_to_drive, m);
                }
                if (a.streamer.ready_to_start() && !a.start_sent) {
                    post(a.to_drive, a.last_to_drive, {now + latency(), Msg::Kind::Start});
                    a.streamer.started(now);
                    a.start_sent = true;
                }
            }
            if (a.streamer.state() == S::Failed) {
                a.faulted = true;
                ++a.quick_stops;
                post(a.to_drive, a.last_to_drive, {now + latency(), Msg::Kind::Stop});
            }
        }
        // The drive side, in sub-steps so frames and status arrive at their own times.
        constexpr int kSub = 10;
        for (int s = 1; s <= kSub; ++s) {
            const nanos ts = now + dt * s / kSub;
            deliver(a, ts);
            a.drive.step(static_cast<double>(dt) * 1e-9 / kSub);
            while (auto e = a.drive.pop_event()) {
                Msg m{ts + latency(), Msg::Kind::Status};
                m.status = *e;
                post(a.to_host, a.last_to_host, m);
            }
        }
        Cia402Outputs& io = inner_.outputs(d);
        io = o;
        if (a.faulted) {  // quick stop, then the power stage off once the drive has stopped
            const bool moving = inner_state == cia402::State::OperationEnabled || inner_state == cia402::State::QuickStopActive;
            io.controlword = moving && std::abs(inner_.drive(d).velocity()) > 0.0 ? cia402::cw::QuickStop : cia402::cw::DisableVoltage;
        }
        io.mode = static_cast<std::int8_t>(cia402::Mode::CyclicSyncPosition);
        io.target_position = static_cast<std::int32_t>(static_cast<std::uint32_t>(a.drive.demand() & 0xFFFFFFFF));
        io.velocity_offset = static_cast<std::int32_t>(std::llround(a.drive.demand_velocity()));
    }
    last_now_ = now;
    return inner_.send();
}

}  // namespace maxmount::sim
