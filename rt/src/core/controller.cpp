// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/core/controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace maxmount {

namespace {
// How long a drive may keep torque on after mount-rt asked it to stop (its own disable ramp or
// a quick stop) before mount-rt turns the power stage off with Disable Voltage. Long enough
// for a quick stop from full speed (30 deg/s at the drive's quick-stop deceleration).
constexpr double kForceOffAfterS = 2.0;
}  // namespace

Controller::Controller(Fieldbus& bus, std::vector<AxisConfig> axes, ControllerConfig cfg)
    : bus_(bus), cfg_(cfg) {
    if (axes.empty() || axes.size() > kMaxAxes) {
        throw std::invalid_argument("Controller: axis count must be 1..kMaxAxes");
    }
    if (axes.size() > bus.drive_count()) {
        throw std::invalid_argument("Controller: more axes than drives on the bus");
    }
    axes_.reserve(axes.size());
    for (std::size_t i = 0; i < axes.size(); ++i) {
        AxisConfig& a = axes[i];
        AxisRuntime rt;
        rt.limiter = MotionLimiter(a.limits);
        rt.caps = bus.caps(i);
        const nanos base = a.command_lead_ns > 0 ? a.command_lead_ns : cfg_.command_lead_ns;
        rt.lead = std::max(base, rt.caps.command_lead_ns);
        if (rt.lead - cfg_.command_lead_ns > kMaxExtraLeadNs) {
            throw std::invalid_argument("Controller: axis '" + a.name + "' command lead is too long");
        }
        rt.cfg = std::move(a);
        axes_.push_back(std::move(rt));
    }
    const SunKeepoutConfig& k = cfg_.keepout;
    if (k.az_axis >= static_cast<int>(axes_.size()) || k.el_axis >= static_cast<int>(axes_.size()) ||
        (k.az_axis >= 0 && k.az_axis == k.el_axis)) {
        throw std::invalid_argument("Controller: keepout az/el axis indices out of range");
    }
    if (k.enabled && !(k.radius > 0.0 && k.radius < 1.5)) {
        throw std::invalid_argument("Controller: keepout radius must be in (0, 86) deg");
    }
    keepout_.configure(k);
}

nanos Controller::extra_lead(const AxisRuntime& ax) const noexcept {
    return std::max<nanos>(0, ax.lead - cfg_.command_lead_ns);
}

void Controller::remember(AxisRuntime& ax, const LimiterOutput& o, nanos due_at) noexcept {
    ax.past[ax.past_i] = o;
    ax.past_due[ax.past_i] = due_at;
    ax.past_i = (ax.past_i + 1) % AxisRuntime::kPast;
    ax.past_n = std::min(ax.past_n + 1, AxisRuntime::kPast);
}

// The remembered command due at t_now: interpolated between the two that bracket it (a gap
// after missed cycles), else the nearest (the oldest while none is due yet).
LimiterOutput Controller::due(const AxisRuntime& ax, nanos t_now) noexcept {
    if (ax.past_n == 0) return {};
    const auto at = [&](int k) { return (ax.past_i - 1 - k + 2 * AxisRuntime::kPast) % AxisRuntime::kPast; };
    int k = 0;
    for (; k < ax.past_n - 1; ++k) {
        if (ax.past_due[at(k)] <= t_now) break;
    }
    const int i = at(k);
    if (k == 0 || ax.past_due[i] > t_now) return ax.past[i];
    const int j = at(k - 1);  // the next newer one, due after t_now
    const double f = static_cast<double>(t_now - ax.past_due[i]) / static_cast<double>(ax.past_due[j] - ax.past_due[i]);
    LimiterOutput o = ax.past[i];
    o.pos += (ax.past[j].pos - o.pos) * f;
    o.vel += (ax.past[j].vel - o.vel) * f;
    return o;
}

double Controller::to_axis(const AxisRuntime& ax, std::int64_t counts) noexcept {
    return static_cast<double>(counts) / ax.cfg.counts_per_rad + ax.cfg.offset_rad + ax.home_offset;
}

std::int32_t Controller::to_counts(const AxisRuntime& ax, double rad) noexcept {
    const auto counts = static_cast<std::int64_t>(
        std::llround((rad - ax.cfg.offset_rad - ax.home_offset) * ax.cfg.counts_per_rad));
    // The drive's 32-bit position wraps modulo 2^32, consistent with PositionUnwrapper.
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(counts & 0xFFFFFFFF));
}

std::int32_t Controller::to_velocity_units(const AxisRuntime& ax, double rad_s) noexcept {
    if (ax.cfg.vel_units_per_rad_s == 0.0) return 0;
    const double v = rad_s * ax.cfg.vel_units_per_rad_s;
    constexpr double lo = std::numeric_limits<std::int32_t>::min();
    constexpr double hi = std::numeric_limits<std::int32_t>::max();
    return static_cast<std::int32_t>(std::llround(std::clamp(v, lo, hi)));
}

void Controller::abort_homing(AxisRuntime& ax) noexcept {
    if (ax.homing == HomingState::Idle) return;
    ax.homing = HomingState::Idle;
    ax.homing_result = HomingResult::Aborted;
    ax.probe = 0;
}

void Controller::apply(const Command& c) noexcept {
    switch (c.type) {
        case CommandType::Enable:
            if (trip_latched_) break;  // a following-error trip must be acknowledged first
            quick_stop_ = false;
            for (std::size_t i = 0; i < axes_.size(); ++i) {
                if (axes_[i].commutation == CommutationState::Fault) continue;  // off until restart
                // Sun keep-out on but unable to check (no site, no az or el axis): az and el stay off.
                if (keepout_.blocks() && keepout_.is_role_axis(i)) continue;
                if (c.axis == kAllAxes || c.axis == i) {
                    axes_[i].enabled = true;
                    axes_[i].stopping = false;
                    axes_[i].free = false;
                }
            }
            break;
        case CommandType::Disable:
            for (std::size_t i = 0; i < axes_.size(); ++i) {
                if (c.axis == kAllAxes || c.axis == i) {
                    axes_[i].free = false;
                    axes_[i].qs_off = true;
                }
                if ((c.axis == kAllAxes || c.axis == i) && axes_[i].enabled) {
                    axes_[i].stopping = true;
                    AxisRuntime& ax = axes_[i];
                    if (ax.homing == HomingState::Starting) {
                        abort_homing(ax);
                    } else if (ax.homing != HomingState::Idle && ax.homing != HomingState::Stopping) {
                        ax.homing = HomingState::Stopping;  // decelerate, then give up
                        ax.homing_pending = HomingResult::Aborted;
                        ax.probe = 0;
                    }
                }
            }
            break;
        case CommandType::QuickStop:
            quick_stop_ = true;
            for (auto& ax : axes_) {
                ax.enabled = false;
                ax.stopping = false;
                ax.free = false;
                ax.qs_off = false;
                abort_homing(ax);
            }
            break;
        case CommandType::FaultReset:
            for (auto& ax : axes_) {
                // A faulted or tripped axis comes back disabled: it is enabled again only by a
                // new Enable, never by the reset itself (an axis without a brake would otherwise
                // start holding wherever it sagged to, with no one asking).
                if (ax.tripped || ax.master.state() == cia402::State::Fault ||
                    ax.master.state() == cia402::State::FaultReactionActive) {
                    ax.enabled = false;
                    ax.stopping = false;
                    ax.free = false;
                }
                ax.master.request_fault_reset();
                ax.tripped = false;
            }
            trip_latched_ = false;
            keepout_stop_ = KeepoutStop::None;
            break;
        case CommandType::ClearTrajectory:
            for (std::size_t i = 0; i < axes_.size(); ++i) {
                if (c.axis == kAllAxes || c.axis == i) axes_[i].traj.clear();
            }
            break;
        case CommandType::PushPoint:
            if (c.axis < axes_.size()) axes_[c.axis].traj.push(c.point);
            break;
        case CommandType::Excite:
            // Not through a streaming drive: its points band-limit the multisine (design.md).
            if (c.axis < axes_.size() && axes_[c.axis].caps.excitation) {
                axes_[c.axis].excite_pending = true;  // started in cycle(), which knows dt
                axes_[c.axis].excite_spec = c.excitation;
            }
            break;
        case CommandType::StopExcitation:
            for (std::size_t i = 0; i < axes_.size(); ++i) {
                if (c.axis == kAllAxes || c.axis == i) {
                    axes_[i].excitation.stop();
                    axes_[i].excite_pending = false;
                }
            }
            break;
        case CommandType::Home: {
            if (c.axis >= axes_.size()) break;
            AxisRuntime& ax = axes_[c.axis];
            if (!ax.cfg.homing.configured || !ax.caps.homing) {
                ax.homing_result = HomingResult::NotConfigured;
                break;
            }
            if (trip_latched_ || ax.homing != HomingState::Idle || ax.commutation == CommutationState::Fault) break;
            if (keepout_.blocks() && keepout_.is_role_axis(c.axis)) break;
            quick_stop_ = false;
            ax.enabled = true;
            ax.stopping = false;
            ax.free = false;
            ax.traj.clear();
            ax.excitation.stop();
            ax.excite_pending = false;
            ax.homing = HomingState::Starting;
            ax.homing_pending = HomingResult::None;
            ax.hint_cmd = c.hint_rad;
            ax.hint_act = std::numeric_limits<double>::quiet_NaN();
            ax.probe = 0;
            break;
        }
        case CommandType::SetHomeHint:
            if (c.axis < axes_.size()) axes_[c.axis].hint_saved = c.hint_rad;
            break;
        case CommandType::SetPosition:
            // Applied in cycle(), where the position is known; only a disabled axis at rest.
            if (c.axis < axes_.size() && std::isfinite(c.hint_rad)) axes_[c.axis].set_pos = c.hint_rad;
            break;
        case CommandType::ReleaseBrake:
            // Only a disabled axis with a brake, and not after a trip or quick stop.
            if (c.axis < axes_.size() && axes_[c.axis].cfg.brake.configured && !axes_[c.axis].enabled &&
                !trip_latched_ && !quick_stop_ && axes_[c.axis].commutation != CommutationState::Fault) {
                axes_[c.axis].free = true;
            }
            break;
        case CommandType::EngageBrake:
            for (std::size_t i = 0; i < axes_.size(); ++i) {
                if (c.axis == kAllAxes || c.axis == i) axes_[i].free = false;
            }
            break;
        case CommandType::CommutationFault:
            if (c.axis < axes_.size()) commutation_trip(axes_[c.axis], CommutationFault::HallSector);
            break;
        case CommandType::SetSite:
            if (std::isfinite(c.site_lat) && std::isfinite(c.site_lon) && std::abs(c.site_lat) <= 1.5707963267948966) {
                keepout_.set_site(c.site_lat, c.site_lon);  // the Sun follows in cycle()
            }
            break;
    }
}

void Controller::commutation_trip(AxisRuntime& ax, CommutationFault why) noexcept {
    if (ax.commutation == CommutationState::Fault) return;
    ax.commutation = CommutationState::Fault;
    ax.commutation_fault = why;
    ax.free = false;
    // Latch like a following-error trip, but no quick stop: with a wrong angle the drive's own
    // deceleration pushes the wrong way too. This axis's power stage goes off at once (cycle());
    // the others decelerate and disable.
    trip_latched_ = true;
    for (auto& other : axes_) {
        if (&other != &ax && other.enabled) {
            other.stopping = true;
            continue;
        }
        other.enabled = false;
        other.stopping = false;
    }
}

void Controller::check_commutation(AxisRuntime& ax, const Cia402Inputs& in, std::int64_t counts, cia402::State st,
                                   double dt) noexcept {
    const CommutationCheck& c = ax.cfg.commutation;
    if (!c.configured || ax.commutation == CommutationState::Fault) return;
    const double per_rad = std::abs(ax.cfg.counts_per_rad);

    // Search watch: enable requested, not yet Operation Enabled. A long wait is a search; when it
    // ends, the axis must have moved at least search_min_move during it.
    const bool waiting = ax.enabled && st != cia402::State::OperationEnabled && st != cia402::State::Fault &&
                         st != cia402::State::FaultReactionActive;
    if (waiting) {
        if (!ax.search_tracking) {
            ax.search_tracking = true;
            ax.search_cycles = 0;
            ax.search_min = ax.search_max = counts;
        }
        ++ax.search_cycles;
        ax.search_min = std::min(ax.search_min, counts);
        ax.search_max = std::max(ax.search_max, counts);
        if (ax.search_cycles * dt > c.search_min_s) ax.commutation = CommutationState::Searching;
    } else if (ax.search_tracking) {
        ax.search_tracking = false;
        const bool searched = ax.search_cycles * dt > c.search_min_s;
        if (searched && st == cia402::State::OperationEnabled) {
            ++ax.searches;
            ax.search_move = static_cast<double>(ax.search_max - ax.search_min) / per_rad;
            ax.commutation = CommutationState::Searched;
            if (ax.search_move < c.search_min_move) {
                commutation_trip(ax, CommutationFault::SearchNoMove);
                return;
            }
        } else if (ax.commutation == CommutationState::Searching) {
            ax.commutation = CommutationState::Unknown;  // abandoned (disabled, fault)
        }
    }

    // Runaway: torque and acceleration (second difference of the position over ~10 ms windows)
    // of opposite sign, both large, for runaway_s.
    ax.hist[ax.hist_i] = counts;
    ax.hist_i = (ax.hist_i + 1) % AxisRuntime::kHist;
    ax.hist_n = std::min(ax.hist_n + 1, AxisRuntime::kHist);
    const bool torque_on = st == cia402::State::OperationEnabled || st == cia402::State::QuickStopActive;
    if (c.runaway_torque <= 0 || !torque_on) {
        ax.runaway_cycles = 0;
        return;
    }
    const int w = std::clamp(static_cast<int>(std::lround(0.01 / dt)), 1, (AxisRuntime::kHist - 1) / 2);
    if (ax.hist_n <= 2 * w) return;
    const auto at = [&](int back) { return ax.hist[(ax.hist_i - 1 - back + 2 * AxisRuntime::kHist) % AxisRuntime::kHist]; };
    const double span = w * dt;
    const double acc = static_cast<double>(at(0) - 2 * at(w) + at(2 * w)) / (span * span);  // counts/s^2
    const double acc_lim = c.runaway_acc * per_rad;
    const int tq = in.torque_actual;
    const bool against = (tq >= c.runaway_torque && acc <= -acc_lim) || (tq <= -c.runaway_torque && acc >= acc_lim);
    ax.runaway_cycles = against ? ax.runaway_cycles + 1 : 0;
    if (ax.runaway_cycles * dt >= c.runaway_s) commutation_trip(ax, CommutationFault::Runaway);
}

// The brake as the drive operates it: its own report if mapped, else from the state (released
// from Switch On, after the release time).
BrakeState Controller::brake_state(const AxisRuntime& ax, const Cia402Inputs& in, double dt) noexcept {
    const BrakeConfig& b = ax.cfg.brake;
    if (!b.configured) return BrakeState::None;
    if (b.status_mapped) {
        if (in.brake_status == 0) return BrakeState::Released;
        return ax.on_cycles > 0 ? BrakeState::Releasing : BrakeState::Applied;
    }
    if (ax.on_cycles == 0) return BrakeState::Applied;
    return ax.on_cycles * dt >= b.release_s ? BrakeState::Released : BrakeState::Releasing;
}

// Mark-only homing, first cycle: pick the mark from the hint and plan the search.
LimiterOutput Controller::start_mark_only(AxisRuntime& ax, double act, double dt) noexcept {
    constexpr double kTwoPi = 6.283185307179586;
    const HomingConfig& h = ax.cfg.homing;
    // The best hint: the operator's, else this run's own frame once homed, else the saved one.
    double hint = ax.hint_cmd;
    if (hint == hint || !ax.homed) {
        if (hint != hint) hint = ax.hint_saved;
        // The operator's or the saved hint describes the position before the drive was enabled;
        // the motor-start search can have moved the axis since (az: 21 deg on 2026-12-19).
        if (ax.hint_act == ax.hint_act) hint += act - ax.hint_act;
    } else {
        hint = act;
    }
    if (hint != hint) {
        ax.homing = HomingState::Idle;
        ax.homing_result = HomingResult::NoHint;
        MotionLimiter hold(ax.cfg.limits);
        hold.reset(act);
        return hold.stop(dt);
    }
    // The marks are at home_pos + k turns: the one nearest the hint that lies within the soft
    // limits (as the hint frame has them).
    const double k0 = std::round((hint - h.home_pos) / kTwoPi);
    double best = std::numeric_limits<double>::quiet_NaN();
    for (double k = k0 - 1; k <= k0 + 1; k += 1) {
        const double m = h.home_pos + k * kTwoPi;
        if (m < ax.cfg.limits.min_pos || m > ax.cfg.limits.max_pos) continue;
        if (best != best || std::abs(m - hint) < std::abs(best - hint)) best = m;
    }
    if (best != best) {
        ax.homing = HomingState::Idle;
        ax.homing_result = HomingResult::IndexNotFound;
        MotionLimiter hold(ax.cfg.limits);
        hold.reset(act);
        return hold.stop(dt);
    }
    ax.home_true = best;
    ax.home_dir = best >= hint ? 1.0 : -1.0;
    ax.home_expected = std::abs(best - hint);
    // Bounds: the search window around the prediction, and the back-off past the mark.
    AxisLimits l = ax.cfg.limits;
    const double reach = ax.home_expected + h.hint_tolerance + 2.0 * h.backoff;
    l.min_pos = act - reach;
    l.max_pos = act + reach;
    l.max_vel = std::min(l.max_vel, std::max(h.fast_vel, h.slow_vel));
    ax.home_limiter = MotionLimiter(l);
    ax.home_limiter.reset(act);
    ax.home_start = act;
    ax.home_edge = std::numeric_limits<double>::quiet_NaN();
    ax.probe = 0;
    ax.probe_ready = false;
    if (ax.home_expected < h.hint_tolerance) {
        // The mark may be just behind: first back up to the start of the search window.
        ax.home_target = act - ax.home_dir * (h.hint_tolerance - ax.home_expected);
        ax.home_start = ax.home_target;
        ax.home_expected = h.hint_tolerance;
        ax.homing = HomingState::BackOff;
    } else {
        ax.homing = HomingState::Seek;
    }
    return ax.home_limiter.stop(dt);
}

// Homing, once per cycle while the axis is under position control. All positions are in the
// frame before this homing; the frame moves only when the axis is at rest at the end.
LimiterOutput Controller::home_cycle(AxisRuntime& ax, const Cia402Inputs& in, std::int64_t counts, double act,
                                     double dt) noexcept {
    namespace tp = touch_probe;
    const HomingConfig& h = ax.cfg.homing;
    const double s = h.active_side >= 0 ? 1.0 : -1.0;
    const double a = h.approach_dir >= 0 ? 1.0 : -1.0;  // mark only
    const bool flag = (((in.digital_inputs >> h.input_bit) & 1u) != 0) == h.active_high;
    // A touch-probe position (the drive's raw 32-bit position) in this frame.
    const auto probe_pos = [&](std::int32_t raw) {
        const auto delta = static_cast<std::int32_t>(static_cast<std::uint32_t>(raw) -
                                                     static_cast<std::uint32_t>(in.position_actual));
        return to_axis(ax, counts + delta);
    };
    const auto run = [&](double v) {
        return ax.home_limiter.track(ax.home_limiter.position() + v * dt, v, dt);
    };
    // Arms a probe afresh: off until the drive reports it off, then on. Returns true once a
    // position has been stored since arming.
    const auto probe = [&](std::uint16_t bits, std::uint16_t enabled_bit, std::uint16_t stored_bit) {
        if (!ax.probe_ready) {
            ax.probe = 0;
            ax.probe_ready = (in.touch_probe_status & enabled_bit) == 0;
            return false;
        }
        ax.probe = bits;
        return (in.touch_probe_status & enabled_bit) != 0 && (in.touch_probe_status & stored_bit) != 0;
    };
    const auto give_up = [&](HomingResult r) {
        ax.homing = HomingState::Stopping;
        ax.homing_pending = r;
        ax.probe = 0;
        return ax.home_limiter.stop(dt);
    };
    const double moved = ax.home_limiter.position() - ax.home_start;

    switch (ax.homing) {
        case HomingState::Idle:
            break;
        case HomingState::Starting: {
            if (!h.flag) return start_mark_only(ax, act, dt);
            AxisLimits l = ax.cfg.limits;  // the frame is not trusted yet: only travel bounds it
            l.min_pos = act - h.max_travel;
            l.max_pos = act + h.max_travel;
            l.max_vel = std::min(l.max_vel, std::max(h.fast_vel, h.slow_vel));
            ax.home_limiter = MotionLimiter(l);
            ax.home_limiter.reset(act);
            ax.home_start = act;
            ax.home_dir = flag ? -s : s;  // out of the flag, or into it
            ax.home_true = h.home_pos;
            ax.probe = 0;
            ax.probe_ready = false;
            ax.homing = HomingState::Seek;
            return ax.home_limiter.stop(dt);
        }
        case HomingState::Seek: {
            if (!h.flag) {
                // Fast to the first mark, which must be where the hint puts it.
                if (probe(tp::kEnable2 | tp::kZeroImpulse2 | tp::kPositiveEdge2, tp::kEnable2, tp::kStored2)) {
                    const double mark = probe_pos(in.touch_probe_2);
                    const double d = (mark - ax.home_start) * ax.home_dir;
                    if (std::abs(d - ax.home_expected) > h.hint_tolerance) return give_up(HomingResult::HintMismatch);
                    ax.home_edge = mark;
                    ax.home_target = mark - a * h.backoff;
                    ax.homing = HomingState::BackOff;
                    ax.probe = 0;
                    ax.probe_ready = false;
                    return ax.home_limiter.track(ax.home_target, 0.0, dt);
                }
                if ((ax.home_limiter.position() - ax.home_start) * ax.home_dir >= ax.home_expected + h.hint_tolerance) {
                    return give_up(HomingResult::HintMismatch);
                }
                return run(ax.home_dir * h.fast_vel);
            }
            const bool found = ax.home_dir == s ? flag : !flag;
            if (found) {
                ax.home_edge = act;
                ax.home_target = act - s * h.backoff;
                ax.homing = HomingState::BackOff;
                return ax.home_limiter.track(ax.home_target, 0.0, dt);
            }
            if (std::abs(moved) >= h.max_travel * (1.0 - 1e-9)) return give_up(HomingResult::FlagNotFound);
            return run(ax.home_dir * h.fast_vel);
        }
        case HomingState::BackOff: {
            LimiterOutput o = ax.home_limiter.track(ax.home_target, 0.0, dt);
            if (std::abs(o.pos - ax.home_target) < 1e-9 && std::abs(ax.home_limiter.velocity()) < 1e-9) {
                if (h.flag && flag) return give_up(HomingResult::FlagNotFound);  // backoff_deg too short
                // Mark only, starting within tolerance of the prediction: this was the move to
                // before the search window; the search follows.
                ax.homing = !h.flag && ax.home_edge != ax.home_edge ? HomingState::Seek : HomingState::Approach;
                ax.probe_ready = false;
            }
            return o;
        }
        case HomingState::Approach: {
            if (!h.flag) {
                // Slowly over the mark again, always in approach_dir, for the precise latch.
                if (probe(tp::kEnable2 | tp::kZeroImpulse2 | tp::kPositiveEdge2, tp::kEnable2, tp::kStored2)) {
                    ax.home_ref = probe_pos(in.touch_probe_2);
                    return give_up(HomingResult::Homed);
                }
                if ((ax.home_limiter.position() - ax.home_target) * a > 2.0 * h.backoff) {
                    return give_up(HomingResult::IndexNotFound);
                }
                return run(a * h.slow_vel);
            }
            bool found = false;
            double edge = act;
            if (h.capture == HomingConfig::Capture::TouchProbe) {
                if (probe(tp::kEnable1 | tp::kPositiveEdge1, tp::kEnable1, tp::kStored1)) {
                    found = true;
                    edge = probe_pos(in.touch_probe_1);
                }
            } else {
                found = flag;
            }
            if (found) {
                ax.home_edge = edge;
                if (!h.use_index) {
                    ax.home_ref = edge;
                    return give_up(HomingResult::Homed);
                }
                ax.homing = HomingState::SeekIndex;
                ax.probe = 0;
                ax.probe_ready = false;
                return run(s * h.slow_vel);
            }
            // Expected within the backoff distance; allow the same again for the edge's play.
            if ((ax.home_limiter.position() - ax.home_target) * s > 2.0 * h.backoff) {
                return give_up(HomingResult::FlagNotFound);
            }
            if (std::abs(moved) >= h.max_travel * (1.0 - 1e-9)) return give_up(HomingResult::FlagNotFound);
            return run(s * h.slow_vel);
        }
        case HomingState::SeekIndex: {
            if (probe(tp::kEnable2 | tp::kZeroImpulse2 | tp::kPositiveEdge2, tp::kEnable2, tp::kStored2)) {
                ax.home_ref = probe_pos(in.touch_probe_2);
                return give_up(HomingResult::Homed);
            }
            if ((ax.home_limiter.position() - ax.home_edge) * s > h.index_max_travel ||
                std::abs(moved) >= h.max_travel * (1.0 - 1e-9)) {
                return give_up(HomingResult::IndexNotFound);
            }
            return run(s * h.slow_vel);
        }
        case HomingState::Stopping: {
            LimiterOutput o = ax.home_limiter.stop(dt);
            ax.probe = 0;
            if (ax.home_limiter.velocity() == 0.0) {
                if (ax.homing_pending == HomingResult::Homed) {
                    const double delta = ax.home_true - ax.home_ref;
                    ax.home_offset += delta;
                    ax.homed = true;
                    o.pos += delta;
                }
                ax.homing = HomingState::Idle;
                ax.homing_result = ax.homing_pending;
                ax.traj.clear();
            }
            return o;
        }
    }
    return ax.home_limiter.stop(dt);
}

KeepoutAxis Controller::keepout_axis(std::size_t i, const AxisStep& s, bool before) const noexcept {
    const AxisRuntime& ax = axes_[i];
    if (s.source == Source::None) return {s.act, 0.0, 1.0};  // not commanded: where it is
    const bool moving = s.source == Source::Track || s.source == Source::Home;
    const AxisLimits& l = s.homing ? ax.home_limiter.limits() : ax.limiter.limits();
    KeepoutAxis k{s.o.pos, s.o.vel, ax.cfg.limits.max_acc, l.min_pos, l.max_pos};
    if (before && moving) {
        k.pos = s.prev.position();
        k.vel = s.prev.velocity();
    }
    return k;
}

// The Sun keep-out, once per cycle after every axis has its command and before any is sent.
// Invariant: from every command sent, the az and el axes can stop (each at its max_acc) without
// the pointing direction entering the zone. A new command that breaks it is replaced by a stop
// from the previous command, whose stop was checked last cycle, so the axes come to rest just
// outside the zone. Stops and holds are never refused. A trajectory that is cut off is cleared
// (the axes hold until new points come; they are checked the same way); homing is aborted.
//
// When the direction is already inside (the Sun drifted on to a held mount, or the axes were
// enabled there), moves that take it away from the Sun are allowed, and nothing else: no
// automatic escape. Telemetry shows the separation and `inside`.
void Controller::keepout_guard(std::array<AxisStep, kMaxAxes>& st, nanos t, double dt) noexcept {
    if (!keepout_.active()) return;
    const auto ia = static_cast<std::size_t>(keepout_.config().az_axis);
    const auto ie = static_cast<std::size_t>(keepout_.config().el_axis);
    const std::size_t role[2] = {ia, ie};
    const auto latch = [&](KeepoutStop why) {
        keepout_stop_ = why;
        keepout_stop_t_ = t;
    };
    const double need = keepout_.config().radius + SunKeepout::kMargin;

    // Excitation adds up to about its amplitude to the command (the peak can exceed it a
    // little): it must keep twice that from the zone, or it is refused / stopped.
    double exc = 0.0;
    for (std::size_t i : role) {
        const AxisRuntime& ax = axes_[i];
        if (ax.excitation.running()) exc += 2.0 * ax.excite_amp;
        if (ax.excite_pending) exc += 2.0 * std::abs(ax.excite_spec.amplitude);
    }
    if (exc > 0.0) {
        const KeepoutAxis a = keepout_axis(ia, st[ia], false), e = keepout_axis(ie, st[ie], false);
        if (keepout_.stop_path(a, e, dt, need + exc).bound < need + exc) {
            for (std::size_t i : role) {
                AxisRuntime& ax = axes_[i];
                if (ax.excitation.running() || ax.excite_pending) st[i].flags |= axis_flags::SunKeepout;
                ax.excitation.stop();
                ax.excite_pending = false;
            }
            latch(KeepoutStop::Excitation);
        }
    }

    const auto moving = [&](std::size_t i) { return st[i].source == Source::Track || st[i].source == Source::Home; };
    if (!moving(ia) && !moving(ie)) return;
    const KeepoutAxis a = keepout_axis(ia, st[ia], false), e = keepout_axis(ie, st[ie], false);
    const SunKeepout::StopPath path = keepout_.stop_path(a, e, dt, need);
    if (path.bound >= need) return;
    // Near the edge or inside (the bound is conservative): allowed if neither the new command
    // nor any sampled point of its stop is closer to the Sun than the previous command, so a
    // move away from the Sun always runs. Between samples a path can come closer only by about
    // L^2 / (8 x separation) for a segment of length L, a few thousandths of a degree.
    const KeepoutAxis a0 = keepout_axis(ia, st[ia], true), e0 = keepout_axis(ie, st[ie], true);
    const double s0 = keepout_.separation(a0.pos, e0.pos);
    if (path.sampled && path.nearest >= s0) return;

    for (std::size_t i : role) {
        AxisRuntime& ax = axes_[i];
        AxisStep& s = st[i];
        if (s.source == Source::Track) {
            ax.limiter = s.prev;
            s.o = ax.limiter.stop(dt);
            ax.traj.clear();
            latch(KeepoutStop::Trajectory);
        } else if (s.source == Source::Home) {
            ax.home_limiter = s.prev;
            s.o = ax.home_limiter.stop(dt);
            ax.homing = HomingState::Stopping;
            ax.homing_pending = HomingResult::SunKeepout;
            ax.probe = 0;
            ax.limiter.reset(s.o.pos);
            latch(KeepoutStop::Homing);
        } else {
            continue;
        }
        s.source = Source::Hold;
        s.flags = static_cast<std::uint16_t>((s.flags & ~axis_flags::Limited) | axis_flags::SunKeepout);
    }
}

void Controller::cycle(nanos t_now, double dt) noexcept {
    const bool inputs_fresh = bus_.receive();
    for (int n = 0; n < 256; ++n) {
        const auto c = commands_.try_pop();
        if (!c) break;
        apply(*c);
    }
    keepout_.update(t_now);  // the Sun's direction, once a second (at once after SetSite)

    TelemetrySample ts;
    ts.t = t_now;
    ts.cycle = cycle_;
    ts.n_axes = static_cast<std::uint8_t>(axes_.size());
    ts.inputs_fresh = inputs_fresh;
    const FieldbusStats bs = bus_.stats();
    ts.bus_lost_frames = bs.lost_frames;
    ts.bus_wkc_errors = bs.working_counter_errors;
    ts.bus_wkc_last = bs.last_working_counter;
    ts.bus_wkc_expected = bs.expected_working_counter;

    // First every axis's command; the keep-out then sees them all before any is sent.
    std::array<AxisStep, kMaxAxes> steps;
    for (std::size_t i = 0; i < axes_.size(); ++i) {
        AxisRuntime& ax = axes_[i];
        const nanos extra = extra_lead(ax);
        AxisStep& step = steps[i];
        const Cia402Inputs& in = bus_.inputs(i);

        const std::int64_t counts = ax.unwrap.update(in.position_actual);
        if (in.error_code == kDriveRestartedError && ax.homed && !ax.cfg.homing.configured) {
            // A manual reference (SetPosition) does not survive the drive's restart.
            ax.home_offset = 0.0;
            ax.homed = false;
        }
        if (!std::isnan(ax.set_pos)) {
            const cia402::State st = ax.master.state();
            if (!ax.enabled && !ax.free && ax.homing == HomingState::Idle && st != cia402::State::OperationEnabled &&
                st != cia402::State::QuickStopActive) {
                ax.home_offset += ax.set_pos - to_axis(ax, counts);
                ax.homed = true;
            }
            ax.set_pos = std::numeric_limits<double>::quiet_NaN();
        }
        const double act = to_axis(ax, counts);
        step.act = act;

        // Following-error trip. last_cmd (the command due now, as of the last cycle; for an axis
        // sampled further ahead, the one sent that much earlier) was for (t - dt + lead), so the measured error also
        // contains velocity x (lead + transport delay), about v x 3 ms: keep the limit well
        // above that at the highest speed. The drive's own following-error protection is the
        // primary guard; this one catches a mis-scaled or mis-signed axis.
        if (ax.enabled && ax.master.state() == cia402::State::OperationEnabled &&
            std::abs(act - ax.last_cmd) > ax.cfg.limits.max_following_error) {
            ax.tripped = true;
            trip_latched_ = true;
            quick_stop_ = true;
            for (auto& other : axes_) {
                other.enabled = false;
                other.stopping = false;
                other.qs_off = false;
            }
        }

        // A trip or quick stop also ends a manual brake release.
        if (quick_stop_ || trip_latched_ || ax.master.state() == cia402::State::Fault) ax.free = false;
        const auto target = ax.enabled ? cia402::Master::Target::Enabled
                            : ax.free  ? cia402::Master::Target::SwitchedOn
                                       : cia402::Master::Target::Off;
        std::uint16_t controlword = ax.master.update(in.statusword, target, quick_stop_);
        const cia402::State st_now = ax.master.state();
        // Told to stop (disable or quick stop) but the drive still has torque on: a drive that
        // never finishes its own disable-operation ramp or stays in Quick Stop Active (seen with
        // an axis oscillating at full current) gets Disable Voltage, which turns the power
        // stage off at once (the drive then applies the brake).
        // Not after a quick stop on an axis without a brake: turning its power stage off lets it
        // fall (el, 2026-12-19: released 2 s after a quick stop at 34 deg, it swung to 59 deg).
        // It holds in Quick Stop Active until a Disable, an Enable or a FaultReset; the
        // commutation checks still turn it off on a runaway.
        const bool torque_on = st_now == cia402::State::OperationEnabled || st_now == cia402::State::QuickStopActive;
        const bool hold_unbraked =
            quick_stop_ && !ax.qs_off && !ax.cfg.brake.configured && st_now == cia402::State::QuickStopActive;
        ax.off_cycles = target == cia402::Master::Target::Off && torque_on && !hold_unbraked
                            ? std::min(ax.off_cycles + 1, 1 << 30)
                            : 0;
        if (ax.off_cycles * dt > kForceOffAfterS) controlword = cia402::cw::DisableVoltage;
        // Commutation checks; after a failed one the power stage stays off.
        check_commutation(ax, in, counts, st_now, dt);
        if (ax.commutation == CommutationState::Fault) controlword = cia402::cw::DisableVoltage;
        ax.on_cycles = (st_now == cia402::State::SwitchedOn || st_now == cia402::State::OperationEnabled)
                           ? std::min(ax.on_cycles + 1, 1 << 30)
                           : 0;
        const BrakeState brake = brake_state(ax, in, dt);
        const bool brake_ok = brake == BrakeState::None || brake == BrakeState::Released;
        step.controlword = controlword;
        step.brake = brake;
        step.brake_ok = brake_ok;

        LimiterOutput o{};
        std::uint16_t flags = ax.tripped ? axis_flags::FollowingErrorTrip : 0;
        step.prev = ax.limiter;
        if (ax.master.state() != cia402::State::OperationEnabled || !ax.enabled) {
            // Not under position control: keep the command glued to the actual position so
            // enabling never causes a jump.
            ax.limiter.reset(act);
            o.pos = act;
            flags |= axis_flags::Holding;
            ax.past_n = 0;  // nothing earlier is still on its way to the drive
            step.source = Source::None;
            // Homing waits for Operation Enabled; anything else ends it.
            if (ax.homing == HomingState::Starting && ax.hint_act != ax.hint_act) ax.hint_act = act;
            const cia402::State st = ax.master.state();
            if (ax.homing != HomingState::Idle &&
                (ax.homing != HomingState::Starting || !ax.enabled || quick_stop_ ||
                 st == cia402::State::Fault || st == cia402::State::FaultReactionActive)) {
                abort_homing(ax);
            }
        } else if (!brake_ok && !ax.stopping) {
            // Operation Enabled, but the brake is still releasing: hold the position it was
            // enabled at (the limiter was set to it while disabled). Not the actual position
            // each cycle: a target that follows the axis gives the drive no position reference,
            // and its feedforward from the target's changes then feeds the motion back.
            o = ax.limiter.stop(dt);
            flags |= axis_flags::Holding;
            step.source = Source::Hold;
        } else if (ax.homing != HomingState::Idle) {
            // Starting and Stopping only hold or decelerate; the other states move the axis.
            const bool homing_move = ax.homing != HomingState::Starting && ax.homing != HomingState::Stopping;
            step.prev = ax.home_limiter;
            step.homing = true;
            o = home_cycle(ax, in, counts, act, dt);
            o.limited = false;
            ax.limiter.reset(o.pos);  // hand over without a jump in position
            step.source = homing_move && ax.homing != HomingState::Idle ? Source::Home : Source::Hold;
        } else if (ax.stopping) {
            o = ax.limiter.stop(dt);
            flags |= axis_flags::Holding;
            step.source = Source::Hold;
            // At rest: disable operation from the next cycle; a streaming drive first executes
            // the points it already holds (the commands of the last `extra` nanoseconds).
            if (o.vel != 0.0) ax.rest_since = -1;
            else if (ax.rest_since < 0) ax.rest_since = t_now;
            if (ax.rest_since >= 0 && t_now - ax.rest_since >= extra) {
                ax.stopping = false;
                ax.enabled = false;
                ax.rest_since = -1;
            }
        } else {
            const BufferedSample s = ax.traj.sample(t_now + ax.lead);
            step.source = Source::Hold;
            switch (s.status) {
                case SampleStatus::Ok:
                    o = ax.limiter.track(s.s.pos, s.s.vel, dt);
                    step.source = Source::Track;
                    break;
                case SampleStatus::Starved:
                    flags |= axis_flags::Starved;
                    o = ax.limiter.stop(dt);
                    break;
                case SampleStatus::BeforeStart:
                    flags |= axis_flags::BeforeStart;
                    o = ax.limiter.stop(dt);
                    break;
                case SampleStatus::Empty:
                    flags |= axis_flags::Holding;
                    o = ax.limiter.stop(dt);
                    break;
            }
        }
        if (o.limited) flags |= axis_flags::Limited;
        step.o = o;
        step.flags = flags;
    }

    keepout_guard(steps, t_now, dt);

    for (std::size_t i = 0; i < axes_.size(); ++i) {
        AxisRuntime& ax = axes_[i];
        AxisStep& step = steps[i];
        const Cia402Inputs& in = bus_.inputs(i);
        Cia402Outputs& out = bus_.outputs(i);
        LimiterOutput& o = step.o;
        std::uint16_t flags = step.flags;
        const bool brake_ok = step.brake_ok;
        const nanos extra = extra_lead(ax);

        // Excitation rides on the command only while the axis is following under position
        // control; anything else (disable, stop, trip, fault) ends it.
        const bool can_excite = ax.enabled && !ax.stopping && !ax.tripped && ax.homing == HomingState::Idle && brake_ok &&
                                ax.master.state() == cia402::State::OperationEnabled;
        if (ax.excite_pending) {
            ax.excite_pending = false;
            if (can_excite && ax.excitation.start(ax.excite_spec, dt)) ax.excite_amp = std::abs(ax.excite_spec.amplitude);
        }
        double exc = 0.0;
        if (ax.excitation.running()) {
            if (can_excite) {
                exc = ax.excitation.next();
                flags |= axis_flags::Exciting;
            } else {
                ax.excitation.stop();
            }
        }
        o.pos += exc;
        remember(ax, o, t_now + extra);
        const LimiterOutput now_cmd = due(ax, t_now);
        ax.last_cmd = now_cmd.pos;
        if (!ax.stopping) ax.rest_since = -1;
        if (ax.enabled) ts.enabled = true;

        out.controlword = step.controlword;
        out.mode = static_cast<std::int8_t>(cia402::Mode::CyclicSyncPosition);
        out.target_position = to_counts(ax, o.pos);
        out.velocity_offset = to_velocity_units(ax, o.vel);
        out.torque_offset = 0;
        out.target_time = t_now + ax.lead;
        out.target_velocity = o.vel * ax.cfg.counts_per_rad;
        if (cfg_.probe_watch && ax.caps.touch_probe && ax.homing == HomingState::Idle) {
            // Off until the drive reports the probe off, then armed until it stores a position.
            namespace tp = touch_probe;
            if (!ax.probe_ready) {
                ax.probe = 0;
                ax.probe_ready = (in.touch_probe_status & tp::kEnable2) == 0;
            } else {
                ax.probe = tp::kEnable2 | tp::kZeroImpulse2 | tp::kPositiveEdge2;
                if ((in.touch_probe_status & tp::kEnable2) != 0 && (in.touch_probe_status & tp::kStored2) != 0) {
                    ++ax.probe_latches;
                    ax.probe_last = in.touch_probe_2;
                    ax.probe_ready = false;
                }
            }
        }
        out.touch_probe_function =
            static_cast<std::uint16_t>((ax.cfg.homing.limit_switches_off ? touch_probe::kLimitSwitchesOff : 0) | ax.probe);
        if (ax.homing != HomingState::Idle) flags |= axis_flags::Homing;
        if (ax.homed) flags |= axis_flags::Homed;

        AxisTelemetry& at = ts.axes[i];
        at.cmd_pos = now_cmd.pos;
        at.cmd_vel = now_cmd.vel;
        at.act_pos = step.act;
        at.statusword = in.statusword;
        at.error_code = in.error_code;
        at.following_error = in.following_error;
        at.digital_inputs = in.digital_inputs;
        at.excitation = exc;
        at.motor_position = in.motor_position;
        // In the axis's direction, like the positions: an inverted axis (invert: true, negative
        // counts_per_rad) reports the drive's speed and torque negated. Before 2026-12-16 they
        // were raw, which put a 180 deg error into the plant identified on bench-az.
        const bool inverted = ax.cfg.counts_per_rad < 0;
        at.velocity_actual = inverted ? (in.velocity_actual == std::numeric_limits<std::int32_t>::min() ? std::numeric_limits<std::int32_t>::max() : -in.velocity_actual)
                                      : in.velocity_actual;
        at.torque_actual = inverted ? static_cast<std::int16_t>(in.torque_actual == std::numeric_limits<std::int16_t>::min() ? std::numeric_limits<std::int16_t>::max() : -in.torque_actual)
                                    : in.torque_actual;
        at.probe_status = in.touch_probe_status;
        at.probe_latches = ax.probe_latches;
        at.probe_last = ax.probe_last;
        at.homing = ax.homing;
        at.homing_result = ax.homing_result;
        at.home_offset = ax.home_offset;
        at.home_hint = ax.hint_saved;
        at.brake = step.brake;
        at.brake_free = ax.free;
        at.commutation = ax.commutation;
        at.commutation_fault = ax.commutation_fault;
        at.searches = ax.searches;
        at.search_move = ax.search_move;
        at.state = ax.master.state();
        at.flags = flags;
        at.buffered = static_cast<std::uint32_t>(ax.traj.size());
    }

    ts.tripped = trip_latched_;
    KeepoutTelemetry& kt = ts.keepout;
    kt.state = keepout_.state();
    kt.radius = keepout_.config().radius;
    kt.has_sun = keepout_.has_sun();
    kt.stop = keepout_stop_;
    kt.stop_t = keepout_stop_t_;
    if (kt.has_sun) {
        kt.sun_az = keepout_.sun_azel().az;
        kt.sun_el = keepout_.sun_azel().el;
        const int ia = keepout_.config().az_axis, ie = keepout_.config().el_axis;
        if (ia >= 0 && ie >= 0) {
            kt.separation = keepout_.separation(ts.axes[static_cast<std::size_t>(ia)].cmd_pos,
                                                ts.axes[static_cast<std::size_t>(ie)].cmd_pos);
            kt.inside = kt.separation < kt.radius;
        }
    }

    if (cfg_.telemetry_decimation <= 1 || cycle_ % cfg_.telemetry_decimation == 0) {
        telemetry_.try_push(ts);  // dropped if the consumer falls behind
    }

    bus_.send();
    ++cycle_;
}

}  // namespace maxmount
