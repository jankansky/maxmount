// SPDX-License-Identifier: GPL-3.0-or-later
// Host side of one PVT axis (docs/design.md, "Integration with the Controller"). The Controller
// hands the axis's command every cycle, sampled `lead_ns()` ahead (StreamSample: host time,
// counts, counts/s). The streamer turns that stream into relative PVT points on a fixed grid
// of segment boundaries in drive time and keeps a timeline of where those boundaries fall in
// host time.
//
// Timing: point m runs from boundary m to m+1 and is sent once the samples cover boundary m+1,
// i.e. lead_ns() = (depth + 0.5) segments before it ends: in the middle of a segment, so the
// drive holds depth-1 points after each boundary and depth after each send. With the drive's
// low threshold at depth-1 its "buffer low" flag then rises at every boundary, and its status
// emergency is a timestamp of that boundary (late by the transport latency, never early). The
// timeline is the lower-envelope fit of those arrivals (LinearClock), seeded when interpolation
// starts. Bench check outstanding: that the low flag clears when the buffer is refilled.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "maxmount/canopen/linear_clock.hpp"
#include "maxmount/canopen/pvt.hpp"
#include "maxmount/common/time.hpp"

namespace maxmount::canopen {

struct StreamSample {
    nanos t = 0;       // host time the command is for
    double pos = 0.0;  // counts (64-bit range)
    double vel = 0.0;  // counts/s
};

struct PvtStreamParams {
    int segment_samples = 20;            // drive samples per segment
    double sample_s = 0.001;             // the drive's sample (slow loop) period
    int depth = 4;                       // points buffered after each send
    int capacity = 15;                   // the drive's buffer (0x2073)
    nanos min_latency_ns = 150'000;      // shortest event-to-host-timestamp delay of the link
    nanos start_latency_ns = 500'000;    // controlword with bit 4 to the drive's first sample
    // From a segment boundary (where the previous point's end values apply) to the drive
    // raising its status for the next point: 0 in the simulated drive, which loads the next
    // point at the boundary sample; to be measured on el against the demand position (0x6062
    // with 0x1013 in one TPDO).
    nanos event_offset_ns = 0;
    nanos timeline_span_ns = 5'000'000'000;  // observations needed before the slope is fitted
};

class PvtStreamer {
public:
    enum class State : std::uint8_t { Idle, Preloading, Running, Failed };
    enum class Failure : std::uint8_t { None, Integrity, Overflow, Starved, Range, Unexpected };

    explicit PvtStreamer(PvtStreamParams p = {});

    const PvtStreamParams& params() const noexcept { return p_; }
    // How far ahead the Controller must sample this axis.
    nanos lead_ns() const noexcept;
    nanos segment_ns() const noexcept;
    // The low threshold to give the drive (0x2074).
    int low_threshold() const noexcept { return p_.depth - 1; }

    // A new stream from rest: the drive's demand position (64-bit counts) and its integrity
    // counter. Points are then produced for preloading; start interpolation (controlword bit 4)
    // when ready_to_start(), and call started() with the time that controlword was sent.
    void begin(nanos now, std::int64_t anchor, std::uint8_t counter) noexcept;
    void end() noexcept;
    void push(const StreamSample& s) noexcept;
    // The points due now, at most max (none unless Preloading or Running).
    std::size_t poll(Frame* out, std::size_t max) noexcept;
    bool ready_to_start() const noexcept { return state_ == State::Preloading && sent_ >= static_cast<std::uint32_t>(p_.depth); }
    void started(nanos sent_at) noexcept;
    // A PVT status emergency (0x2072) received at host time rx.
    void on_status(nanos rx, std::uint16_t status) noexcept;

    State state() const noexcept { return state_; }
    Failure failure() const noexcept { return failure_; }
    std::uint32_t points_sent() const noexcept { return sent_; }
    std::int64_t sent_counts() const noexcept { return sent_counts_; }
    std::uint8_t counter() const noexcept { return counter_; }
    std::uint32_t late_points() const noexcept { return late_; }  // computed from too-old samples
    std::uint32_t boundary_events() const noexcept { return events_; }
    // Host time of segment boundary k (boundary 0: interpolation start).
    nanos boundary_time(std::uint32_t k) const noexcept { return timeline_.at(static_cast<double>(k)); }
    const LinearClock& timeline() const noexcept { return timeline_; }

private:
    void fail(Failure f) noexcept;
    // The command at host time t: cubic Hermite between the bracketing samples.
    bool evaluate(nanos t, double& pos, double& vel) noexcept;

    PvtStreamParams p_;
    State state_ = State::Idle;
    Failure failure_ = Failure::None;
    LinearClock timeline_;
    static constexpr std::size_t kSamples = 512;
    std::array<StreamSample, kSamples> samples_{};
    std::size_t n_ = 0, head_ = 0;  // head_: next slot
    std::uint32_t sent_ = 0;
    std::int64_t sent_counts_ = 0;
    std::uint8_t counter_ = 0;
    std::uint32_t late_ = 0;
    std::uint32_t events_ = 0;
};

}  // namespace maxmount::canopen
