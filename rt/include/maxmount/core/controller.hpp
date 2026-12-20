// SPDX-License-Identifier: GPL-3.0-or-later
// The mount controller: one cycle() call per fieldbus period. Commands enter and telemetry
// leaves through lock-free SPSC rings, so cycle() never blocks or allocates.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "maxmount/axis/axis.hpp"
#include "maxmount/cia402/cia402.hpp"
#include "maxmount/common/spsc_ring.hpp"
#include "maxmount/common/time.hpp"
#include "maxmount/core/excitation.hpp"
#include "maxmount/core/sun_keepout.hpp"
#include "maxmount/fieldbus/fieldbus.hpp"
#include "maxmount/trajectory/trajectory.hpp"

namespace maxmount {

inline constexpr std::size_t kMaxAxes = 4;
inline constexpr std::uint8_t kAllAxes = 0xFF;

enum class CommandType : std::uint8_t {
    Enable,           // axis = index or kAllAxes: Operation Enabled, follow the trajectory
    Disable,          // axis = index or kAllAxes: decelerate to rest, then disable
    QuickStop,        // all axes: drive-side quick stop
    FaultReset,       // all axes: request a fault reset; also clears a following-error trip.
                      // Faulted or tripped axes come back disabled (a new Enable re-enables).
    ClearTrajectory,  // axis = index or kAllAxes
    PushPoint,        // append point to axis
    Excite,           // axis = index: add a multisine to the axis's command (system identification)
    StopExcitation,   // axis = index or kAllAxes
    Home,             // axis = index: enable it and home it (axes[].homing); hint_rad optional
    SetHomeHint,      // axis = index: the axis position before homing, e.g. saved at the last run
    ReleaseBrake,     // axis = index, not enabled: Switched On, brake released, no torque
    EngageBrake,      // axis = index or kAllAxes: end ReleaseBrake (the drive applies the brake)
    CommutationFault, // axis = index: the non-RT Hall sector check failed (power stage off)
    SetPosition,      // axis = index, disabled: the current position becomes hint_rad (a manual
                      // reference, e.g. el levelled with a bubble level); marks the axis homed
    SetSite,          // site_lat / site_lon (rad): the site for the Sun keep-out (e.g. a GNSS fix)
};

// Inputs' error_code when the fieldbus saw the drive restart (CanopenFieldbus::kDriveRestarted):
// its position counts started again, so a reference taken before (SetPosition) is gone.
inline constexpr std::uint16_t kDriveRestartedError = 0xFF02;

// The drive's motor-start phasing as mount-rt sees it (axes[].commutation).
enum class CommutationState : std::uint8_t {
    Unknown,    // no search seen since mount-rt started (or no checks configured)
    Searching,  // enabled, the drive is still finding the rotor angle
    Searched,   // a search ended and its motion was enough; the Hall check follows (if set up)
    Fault,      // a check failed: power stage off until the drive is reset and mount-rt restarted
};

enum class CommutationFault : std::uint8_t {
    None,
    SearchNoMove,  // the search hardly moved the axis: its angle is not trustworthy
    Runaway,       // torque and acceleration of opposite sign: the angle is wrong
    HallSector,    // the drive's angle is outside the Hall sector
};

enum class BrakeState : std::uint8_t {
    None,       // no brake configured
    Applied,
    Releasing,  // the drive is releasing it; motion waits
    Released,
};

// Homing progress (AxisTelemetry.homing).
enum class HomingState : std::uint8_t {
    Idle,       // never homed, or the last homing finished (see HomingResult)
    Starting,   // waiting for Operation Enabled
    Seek,       // fast search for the flag edge
    BackOff,    // to the inactive side of the edge
    Approach,   // slowly into the flag from the inactive side
    SeekIndex,  // slowly on to the first reference mark
    Stopping,   // decelerating after the reference was found (or before giving up)
};

enum class HomingResult : std::uint8_t {
    None,           // not homed yet
    Homed,          // the axis frame is set from the home reference
    Aborted,        // disable, quick stop, fault or trip during homing
    FlagNotFound,   // no flag edge within max_travel (or where the search found it before)
    IndexNotFound,  // no reference mark within index_max_travel
    NotConfigured,  // the axis has no homing section
    NoHint,         // mark only: no position hint (none saved, none given)
    HintMismatch,   // mark only: the mark is not where the hint puts it (the axis moved?)
    SunKeepout,     // stopped short of the Sun keep-out zone
};

struct Command {
    CommandType type = CommandType::Enable;
    std::uint8_t axis = 0;
    TrajPoint point{};
    ExcitationSpec excitation{};  // Excite
    double hint_rad = std::numeric_limits<double>::quiet_NaN();  // Home, SetHomeHint, SetPosition
    double site_lat = 0.0;  // SetSite: rad, geodetic
    double site_lon = 0.0;  // SetSite: rad, east positive
};

namespace axis_flags {
inline constexpr std::uint16_t Limited = 1u << 0;
inline constexpr std::uint16_t Starved = 1u << 1;
inline constexpr std::uint16_t Holding = 1u << 2;
inline constexpr std::uint16_t BeforeStart = 1u << 3;
inline constexpr std::uint16_t FollowingErrorTrip = 1u << 4;  // this axis caused the trip
inline constexpr std::uint16_t Exciting = 1u << 5;            // a multisine is being added
inline constexpr std::uint16_t Homing = 1u << 6;              // homing in progress
inline constexpr std::uint16_t Homed = 1u << 7;               // the axis frame comes from homing
inline constexpr std::uint16_t SunKeepout = 1u << 8;          // the keep-out cut this cycle's motion
}  // namespace axis_flags

struct AxisTelemetry {
    // rad, commanded for t + ControllerConfig::command_lead_ns. An axis sampled further ahead
    // (a streaming drive) reports its command from that many cycles ago, so cmd_pos - act_pos
    // means the same on every axis.
    double cmd_pos = 0.0;
    double cmd_vel = 0.0;  // rad/s
    double act_pos = 0.0;  // rad, actual at t
    std::uint16_t statusword = 0;
    std::uint16_t error_code = 0;
    std::uint32_t vendor_error = 0;    // descriptor's error_register, read by SDO on a fault
    std::int32_t following_error = 0;  // drive counts, if mapped
    std::uint32_t digital_inputs = 0;  // raw 0x60FD, if mapped
    double excitation = 0.0;           // rad, included in cmd_pos (system identification)
    std::int32_t motor_position = 0;   // raw motor encoder (0x2088), if mapped
    std::int32_t velocity_actual = 0;  // 0x606C if mapped, in drive units, negated on an inverted axis
    std::int16_t torque_actual = 0;    // 0x6077 if mapped, in drive units, negated on an inverted axis
    HomingState homing = HomingState::Idle;
    HomingResult homing_result = HomingResult::None;
    BrakeState brake = BrakeState::None;
    bool brake_free = false;           // released by ReleaseBrake: the axis turns freely
    double home_offset = 0.0;          // rad added to the configured frame by homing
    double home_hint = std::numeric_limits<double>::quiet_NaN();  // saved hint (mark-only homing)
    std::uint16_t probe_status = 0;    // raw 0x60B9, if mapped
    std::uint32_t probe_latches = 0;   // probe watch: reference marks latched so far
    std::int32_t probe_last = 0;       // probe watch: raw position of the last one (0x60BC)
    CommutationState commutation = CommutationState::Unknown;
    CommutationFault commutation_fault = CommutationFault::None;
    std::uint32_t searches = 0;        // motor-start searches seen since mount-rt started
    double search_move = 0.0;          // rad: how far the last search moved the axis (max - min)
    cia402::State state = cia402::State::Unknown;
    std::uint16_t flags = 0;
    std::uint32_t buffered = 0;
};

// The Sun keep-out zone (see sun_keepout.hpp).
struct KeepoutTelemetry {
    KeepoutState state = KeepoutState::Off;
    double radius = 0.0;      // rad
    bool has_sun = false;     // the site is known
    double sun_az = 0.0;      // rad, observed
    double sun_el = 0.0;
    // From the commanded az/el direction (the actual one for a disabled axis) to the Sun, rad;
    // NaN without the Sun or without az and el axes.
    double separation = std::numeric_limits<double>::quiet_NaN();
    bool inside = false;      // separation < radius: the Sun has come to a held mount
    KeepoutStop stop = KeepoutStop::None;  // latched: the last motion cut off; FaultReset clears
    nanos stop_t = 0;
};

struct TelemetrySample {
    nanos t = 0;
    std::uint64_t cycle = 0;
    std::uint8_t n_axes = 0;
    bool enabled = false;       // any axis enabled
    bool tripped = false;       // following-error or commutation trip latched; needs FaultReset
                                // to re-enable (an axis with a failed commutation check stays off)
    bool inputs_fresh = false;  // fieldbus delivered new inputs this cycle
    std::uint64_t bus_lost_frames = 0;
    std::uint64_t bus_wkc_errors = 0;
    int bus_wkc_last = 0;       // working counter of the last frame
    int bus_wkc_expected = 0;   // what a frame with every slave in OP returns
    std::array<AxisTelemetry, kMaxAxes> axes{};
    KeepoutTelemetry keepout{};
};

struct ControllerConfig {
    // Commanded position is for t + lead (bus/drive delay). Per axis, AxisConfig and the drive's
    // DriveCaps can raise it (a streaming drive is fed ~100 ms ahead).
    nanos command_lead_ns = 1'000'000;
    std::uint32_t telemetry_decimation = 1;
    // Keep touch probe 2 armed on the encoder's reference mark while an axis is not homing,
    // re-arming after each latch (commissioning: check the mark by turning an axis by hand).
    bool probe_watch = false;
    SunKeepoutConfig keepout{};  // off unless enabled here (mount-rt: system.yaml sun_keepout)
};

class Controller {
public:
    Controller(Fieldbus& bus, std::vector<AxisConfig> axes, ControllerConfig cfg = {});

    // Non-RT side: exactly one producer thread for post(), one consumer for poll_telemetry().
    bool post(const Command& c) noexcept { return commands_.try_push(c); }
    std::optional<TelemetrySample> poll_telemetry() noexcept { return telemetry_.try_pop(); }

    // RT side: receive inputs, compute outputs, send.
    void cycle(nanos t_now, double dt) noexcept;

    std::size_t axis_count() const noexcept { return axes_.size(); }
    const AxisConfig& axis_config(std::size_t i) const { return axes_[i].cfg; }
    // How far ahead of now axis i is sampled, and what its drive can do.
    nanos axis_lead_ns(std::size_t i) const { return axes_[i].lead; }
    const DriveCaps& axis_caps(std::size_t i) const { return axes_[i].caps; }

private:
    // The longest extra lead an axis may have over ControllerConfig::command_lead_ns.
    static constexpr nanos kMaxExtraLeadNs = 1'000'000'000;

    struct AxisRuntime {
        AxisConfig cfg;
        DriveCaps caps;
        nanos lead = 0;  // the command is sampled at t + lead
        // The commands of recent cycles, each tagged with the cycle time it is due at (its own
        // cycle's time + the axis's extra lead), so the one due now can be found for an axis
        // sampled further ahead: the following-error trip and telemetry use it. By time, not by
        // cycle count, so late or skipped cycles do not shift it. Emptied whenever the axis is
        // not under position control.
        static constexpr int kPast = 2048;
        std::array<LimiterOutput, kPast> past{};
        std::array<nanos, kPast> past_due{};
        int past_n = 0, past_i = 0;
        nanos rest_since = -1;  // stopping: when the command came to rest (a streaming drive drains first)
        cia402::Master master;
        TrajectoryBuffer traj;
        MotionLimiter limiter;
        PositionUnwrapper unwrap;
        bool enabled = false;
        bool stopping = false;
        bool tripped = false;  // this axis exceeded max_following_error
        double last_cmd = 0.0;  // the command due now, as of the last cycle
        Multisine excitation;
        double excite_amp = 0.0;  // the running excitation's amplitude
        bool excite_pending = false;
        ExcitationSpec excite_spec{};
        // Homing (see home_cycle). home_offset shifts the configured frame once homed.
        double home_offset = 0.0;
        HomingState homing = HomingState::Idle;
        HomingResult homing_result = HomingResult::None;
        HomingResult homing_pending = HomingResult::None;  // the result once Stopping ends
        MotionLimiter home_limiter;
        double home_start = 0.0;
        double home_edge = 0.0;      // coarse edge (Seek), then the precise one (Approach)
        double home_target = 0.0;    // BackOff target
        double home_ref = 0.0;       // the home reference, in the frame before homing
        double home_dir = 0.0;       // Seek direction (+1 / -1)
        double home_true = 0.0;      // the reference's axis angle once homed
        double home_expected = 0.0;  // mark only: predicted travel from the start to the mark
        double hint_saved = std::numeric_limits<double>::quiet_NaN();
        double hint_cmd = std::numeric_limits<double>::quiet_NaN();
        // The position when Home was sent (first cycle after it, before the drive is enabled):
        // a hint describes that position, and the motor-start search may move the axis before
        // homing starts.
        double hint_act = std::numeric_limits<double>::quiet_NaN();
        bool homed = false;          // home_offset comes from a successful homing (or SetPosition)
        double set_pos = std::numeric_limits<double>::quiet_NaN();  // SetPosition, applied in cycle()
        bool free = false;           // ReleaseBrake: Switched On without torque
        bool qs_off = false;         // Disable after a quick stop: power off even without a brake
        int on_cycles = 0;           // cycles in Switched On / Operation Enabled (brake release)
        int off_cycles = 0;          // cycles the drive kept torque on after being told to stop
        std::uint16_t probe = 0;     // 0x60B8 probe bits sent this cycle
        bool probe_ready = false;    // the probe was seen switched off, so it can be armed afresh
        std::uint32_t probe_latches = 0;  // probe watch
        std::int32_t probe_last = 0;
        // Commutation checks (axes[].commutation).
        CommutationState commutation = CommutationState::Unknown;
        CommutationFault commutation_fault = CommutationFault::None;
        bool search_tracking = false;     // enabled, not yet Operation Enabled
        int search_cycles = 0;
        std::int64_t search_min = 0, search_max = 0;
        std::uint32_t searches = 0;
        double search_move = 0.0;
        static constexpr int kHist = 64;  // recent positions (counts) for the acceleration
        std::int64_t hist[kHist] = {};
        int hist_n = 0, hist_i = 0;
        int runaway_cycles = 0;
    };

    // What moved an axis's command this cycle, for the keep-out.
    enum class Source : std::uint8_t {
        None,   // not under position control (the command follows the actual position)
        Hold,   // decelerating or at rest: always allowed
        Track,  // following the trajectory
        Home,   // a homing move
    };
    // One axis's cycle between computing its command and sending it.
    struct AxisStep {
        LimiterOutput o{};
        std::uint16_t flags = 0;
        std::uint16_t controlword = 0;
        double act = 0.0;
        BrakeState brake = BrakeState::None;
        bool brake_ok = false;
        Source source = Source::None;
        MotionLimiter prev;  // the limiter that produced o, as it was before this cycle
        bool homing = false; // o came from the homing limiter (other bounds than the soft limits)
    };

    void apply(const Command& c) noexcept;
    // Cuts off motion of the az and el axes that could no longer stop outside the Sun keep-out
    // zone, and excitation near it.
    void keepout_guard(std::array<AxisStep, kMaxAxes>& steps, nanos t, double dt) noexcept;
    KeepoutAxis keepout_axis(std::size_t i, const AxisStep& s, bool before) const noexcept;
    // One cycle of homing for an axis under position control; returns the command.
    LimiterOutput home_cycle(AxisRuntime& ax, const Cia402Inputs& in, std::int64_t counts, double act,
                             double dt) noexcept;
    void abort_homing(AxisRuntime& ax) noexcept;
    // Turns the axis's power stage off for good (this mount-rt run) and disables every axis.
    void commutation_trip(AxisRuntime& ax, CommutationFault why) noexcept;
    // Search watch and runaway detection for one axis, once per cycle.
    void check_commutation(AxisRuntime& ax, const Cia402Inputs& in, std::int64_t counts, cia402::State st,
                           double dt) noexcept;
    LimiterOutput start_mark_only(AxisRuntime& ax, double act, double dt) noexcept;
    static BrakeState brake_state(const AxisRuntime& ax, const Cia402Inputs& in, double dt) noexcept;
    // Cycles between the command for t + ax.lead and the one due now.
    nanos extra_lead(const AxisRuntime& ax) const noexcept;  // beyond the Controller's lead
    static void remember(AxisRuntime& ax, const LimiterOutput& o, nanos due_at) noexcept;
    static LimiterOutput due(const AxisRuntime& ax, nanos t_now) noexcept;
    static double to_axis(const AxisRuntime& ax, std::int64_t counts) noexcept;
    static std::int32_t to_counts(const AxisRuntime& ax, double rad) noexcept;
    static std::int32_t to_velocity_units(const AxisRuntime& ax, double rad_s) noexcept;

    Fieldbus& bus_;
    ControllerConfig cfg_;
    std::vector<AxisRuntime> axes_;
    bool quick_stop_ = false;
    bool trip_latched_ = false;
    SunKeepout keepout_;
    KeepoutStop keepout_stop_ = KeepoutStop::None;
    nanos keepout_stop_t_ = 0;
    std::uint64_t cycle_ = 0;
    SpscRing<Command, 4096> commands_;
    SpscRing<TelemetrySample, 4096> telemetry_;
};

}  // namespace maxmount
