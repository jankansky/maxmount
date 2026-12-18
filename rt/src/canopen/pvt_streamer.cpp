// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/canopen/pvt_streamer.hpp"

#include <cmath>

namespace maxmount::canopen {

PvtStreamer::PvtStreamer(PvtStreamParams p) : p_(p), timeline_(p.min_latency_ns, p.timeline_span_ns) {}

nanos PvtStreamer::segment_ns() const noexcept {
    return static_cast<nanos>(std::llround(p_.segment_samples * p_.sample_s * 1e9));
}

nanos PvtStreamer::lead_ns() const noexcept {
    return static_cast<nanos>(std::llround((p_.depth + 0.5) * static_cast<double>(segment_ns())));
}

void PvtStreamer::begin(nanos now, std::int64_t anchor, std::uint8_t counter) noexcept {
    state_ = State::Preloading;
    failure_ = Failure::None;
    sent_ = 0;
    sent_counts_ = anchor;
    counter_ = counter & 0x7F;
    late_ = 0;
    events_ = 0;
    // Until interpolation starts, assume it starts about now.
    timeline_.reset();
    timeline_.set_prior(now, static_cast<double>(segment_ns()));
}

void PvtStreamer::end() noexcept {
    state_ = State::Idle;
    n_ = head_ = 0;
}

void PvtStreamer::fail(Failure f) noexcept {
    if (state_ == State::Failed) return;
    state_ = State::Failed;
    failure_ = f;
}

void PvtStreamer::push(const StreamSample& s) noexcept {
    samples_[head_] = s;
    head_ = (head_ + 1) % kSamples;
    n_ = n_ < kSamples ? n_ + 1 : kSamples;
}

bool PvtStreamer::evaluate(nanos t, double& pos, double& vel) noexcept {
    if (n_ == 0) return false;
    const auto at = [&](std::size_t back) -> const StreamSample& { return samples_[(head_ + kSamples - 1 - back) % kSamples]; };
    if (at(0).t < t) return false;  // not covered yet
    std::size_t i = 0;              // at(i + 1).t <= t <= at(i).t
    while (i + 1 < n_ && at(i + 1).t > t) ++i;
    if (i + 1 >= n_) {  // older than every sample kept (the preload: before the first sample, at rest)
        if (state_ == State::Running) ++late_;
        pos = at(n_ - 1).pos;
        vel = at(n_ - 1).vel;
        return true;
    }
    const StreamSample& a = at(i + 1);
    const StreamSample& b = at(i);
    const double h = static_cast<double>(b.t - a.t) * 1e-9;
    if (h <= 0.0) {
        pos = b.pos;
        vel = b.vel;
        return true;
    }
    const double s = static_cast<double>(t - a.t) * 1e-9 / h;
    const double s2 = s * s, s3 = s2 * s;
    pos = (2 * s3 - 3 * s2 + 1) * a.pos + (s3 - 2 * s2 + s) * h * a.vel + (-2 * s3 + 3 * s2) * b.pos + (s3 - s2) * h * b.vel;
    vel = ((6 * s2 - 6 * s) * a.pos + (3 * s2 - 4 * s + 1) * h * a.vel + (-6 * s2 + 6 * s) * b.pos + (3 * s2 - 2 * s) * h * b.vel) / h;
    return true;
}

std::size_t PvtStreamer::poll(Frame* out, std::size_t max) noexcept {
    std::size_t k = 0;
    while (k < max && (state_ == State::Preloading || state_ == State::Running)) {
        if (state_ == State::Preloading && sent_ >= static_cast<std::uint32_t>(p_.depth)) break;
        const nanos t_end = timeline_.at(static_cast<double>(sent_ + 1));
        double pos = 0, vel = 0;
        if (!evaluate(t_end, pos, vel)) break;
        // Host time per drive sample, from the timeline: the drive's clock rate included.
        const double sample_host_s = timeline_.rate_ns() * 1e-9 / p_.segment_samples;
        const auto abs = static_cast<std::int64_t>(std::llround(pos));
        PvtPoint pt;
        const std::int64_t delta = abs - sent_counts_;
        if (delta < kPvtPosMin || delta > kPvtPosMax) {
            fail(Failure::Range);
            break;
        }
        pt.pos = static_cast<std::int32_t>(delta);
        pt.vel = vel_units(vel, sample_host_s);
        pt.time = static_cast<std::uint16_t>(p_.segment_samples);
        pt.counter = counter_;
        out[k++] = encode(pt);
        sent_counts_ = abs;
        counter_ = (counter_ + 1) & 0x7F;
        ++sent_;
    }
    return k;
}

void PvtStreamer::started(nanos sent_at) noexcept {
    if (state_ != State::Preloading) return;
    state_ = State::Running;
    timeline_.reset();
    timeline_.set_prior(sent_at + p_.start_latency_ns, timeline_.rate_ns());
}

void PvtStreamer::on_status(nanos rx, std::uint16_t st) noexcept {
    namespace ps = pvt_status;
    if (state_ == State::Idle || state_ == State::Failed) return;
    if (st & ps::kIntegrityError) return fail(Failure::Integrity);
    if (st & ps::kFull) return fail(Failure::Overflow);
    if (st & ps::kQuickStopEmpty) return fail(Failure::Starved);
    if (state_ != State::Running) return;
    if (st & ps::kEmpty) return fail(Failure::Starved);
    if (st & ps::kLow) {
        // The drive has just started point j at boundary j; the emergency is late by the
        // transport latency (well under half a segment).
        const nanos at = rx - p_.event_offset_ns;
        const double j = std::floor(timeline_.x_at(at) + 0.4);
        if (j < 0) return;
        timeline_.add(j, at);
        ++events_;
    }
}

}  // namespace maxmount::canopen
