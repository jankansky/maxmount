// SPDX-License-Identifier: GPL-3.0-or-later
// A simulated Technosoft PVT drive (interpolated position, relative, cubic) with its own
// clock, and a simulated bus whose streaming axes run through the real host-side code
// (canopen::PvtStreamer) with random transport latency both ways. The drive follows what was
// measured on el (docs/design.md): a buffer of `capacity` points; the integrity counter must
// equal the drive's, which then increments; status flags empty/low/full/integrity error/quick
// stop on an empty buffer with a moving last point, and an emergency when one goes 0 -> 1;
// segments timed by the drive's own samples, the next point loaded (and the low flag raised)
// at the boundary sample itself. Assumed, still to check on el: the low flag
// clears when a received point takes the buffer above the threshold.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "maxmount/axis/axis.hpp"
#include "maxmount/canopen/pvt.hpp"
#include "maxmount/canopen/pvt_streamer.hpp"
#include "maxmount/fieldbus/fieldbus.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"

namespace maxmount::sim {

struct SimPvtParams {
    int capacity = 15;
    int low = 3;
    double sample_s = 0.001;
    double ppm = 0.0;                 // drive clock rate error against the host
    bool integrity = true;
    double quick_stop_decel = 2.0e8;  // counts/s^2 after emptying with a moving last point
};

class SimPvtDrive {
public:
    using Params = SimPvtParams;

    explicit SimPvtDrive(Params p = {});

    void hold(std::int64_t demand) noexcept;   // not interpolating: the demand to keep
    void clear() noexcept;                     // 0x2074 bit 15: empty the buffer
    void set_counter(std::uint8_t c) noexcept; // 0x2074 bit 13
    void set_low(int points) noexcept { p_.low = points; }           // 0x2074 bit 7
    void set_capacity(int points) noexcept { p_.capacity = std::min(points, 64); }  // 0x2073
    bool receive(const canopen::Frame& f) noexcept;
    void start() noexcept;                     // controlword bit 4 rising
    void stop() noexcept;                      // bit 4 falling
    void step(double host_dt) noexcept;        // advance the drive's clock

    // The demand at the drive's current time: the segment's cubic evaluated continuously (the
    // real drive's interpolator and position loop share its sample, so no sample-and-hold lag).
    std::int64_t demand() const noexcept { return static_cast<std::int64_t>(std::llround(demand_)); }
    double demand_velocity() const noexcept { return demand_vel_; }  // counts per drive second
    std::uint16_t status() const noexcept;
    std::uint8_t counter() const noexcept { return counter_; }
    bool interpolating() const noexcept { return running_; }
    std::uint32_t timestamp_us() const noexcept;  // 0x1013: 1 ms steps
    std::size_t buffered() const noexcept { return count_; }
    // Status emergencies raised since the last call (flags that went 0 -> 1), oldest first.
    std::optional<std::uint16_t> pop_event() noexcept;

private:
    void set_flags(std::uint16_t bits) noexcept;
    void sample() noexcept;    // one drive sample: segment bookkeeping and flags
    bool next_segment() noexcept;  // load the next point at a boundary
    void evaluate() noexcept;  // demand_ at clock_s_

    Params p_;
    std::array<canopen::PvtPoint, 64> buf_{};
    std::size_t head_ = 0, count_ = 0;
    std::uint8_t counter_ = 0;
    std::uint16_t flags_ = canopen::pvt_status::kEmpty;
    bool running_ = false;
    bool stopping_ = false;   // quick stop after emptying with a moving last point
    double clock_s_ = 0.0;    // drive time
    double next_sample_s_ = 0.0;
    // The segment being executed (absolute counts; velocities in counts per sample).
    bool in_segment_ = false;
    double p0_ = 0, p1_ = 0, v0_ = 0, v1_ = 0;
    int n_ = 0, k_ = 0;
    double seg_start_s_ = 0.0;  // drive time of the segment's start boundary
    double demand_ = 0.0, demand_vel_ = 0.0;
    std::array<std::uint16_t, 64> events_{};
    std::size_t ev_head_ = 0, ev_count_ = 0;
};

struct SimStreamingParams {
    canopen::PvtStreamParams stream{};
    SimPvtParams drive{};
    nanos latency_min_ns = 150'000;   // each way, uniform between these
    nanos latency_max_ns = 2'000'000;
    std::uint32_t seed = 1;
};

// Simulated drives; those flagged streaming are fed by a PvtStreamer through a SimPvtDrive.
// A failed stream (integrity error, overflow, starvation) is the backend's fault, as the real
// CANopen backend will treat it: the drive is quick-stopped, then its power stage turned off,
// and the axis reports Fault (error code kStreamFault) until a fault reset (controlword bit 7).
class SimStreamingFieldbus final : public Fieldbus {
public:
    SimStreamingFieldbus(std::vector<bool> streaming, double cycle_s, SimStreamingParams p = {},
                         SimDriveParams drive = {});

    bool start() override;
    void stop() override;
    std::size_t drive_count() const override { return streaming_.size(); }
    static constexpr std::uint16_t kStreamFault = 0xFF01;

    bool receive() override;
    bool send() override;
    const Cia402Inputs& inputs(std::size_t d) const override { return view_[d]; }
    Cia402Outputs& outputs(std::size_t d) override { return out_[d]; }
    FieldbusStats stats() const override { return inner_.stats(); }
    DriveCaps caps(std::size_t d) const override;
    std::string_view name() const override { return "sim-streaming"; }

    SimFieldbus& inner() { return inner_; }
    SimPvtDrive& pvt(std::size_t d) { return axes_.at(d)->drive; }
    canopen::PvtStreamer& streamer(std::size_t d) { return axes_.at(d)->streamer; }
    // Test hook: the host sends nothing for this long (a stalled process or USB link).
    void stall_host(std::size_t d, nanos duration) { axes_.at(d)->stall_until = last_now_ + duration; }
    std::uint32_t quick_stops(std::size_t d) const { return axes_.at(d)->quick_stops; }

private:
    struct Msg {
        nanos at;
        enum class Kind : std::uint8_t { Point, Start, Stop, Status } kind;
        canopen::Frame frame{};
        std::uint16_t status = 0;
    };
    struct Axis {
        SimPvtDrive drive;
        canopen::PvtStreamer streamer;
        PositionUnwrapper unwrap;
        std::vector<Msg> to_drive, to_host;  // ordered by delivery time
        nanos last_to_drive = 0, last_to_host = 0;
        bool start_sent = false;
        nanos stall_until = 0;
        std::uint32_t quick_stops = 0;
        bool faulted = false;       // a failed stream, latched until a fault reset
        std::uint16_t prev_cw = 0;
    };
    nanos latency() noexcept;
    void deliver(Axis& a, nanos until) noexcept;

    std::vector<bool> streaming_;
    double cycle_s_;
    SimStreamingParams p_;
    SimFieldbus inner_;
    std::vector<Cia402Outputs> out_;
    std::vector<Cia402Inputs> view_;  // the inner drives' inputs, with Fault while faulted
    std::vector<std::unique_ptr<Axis>> axes_;  // null for cyclic drives
    std::uint64_t rng_;
    nanos last_now_ = 0;
};

}  // namespace maxmount::sim
