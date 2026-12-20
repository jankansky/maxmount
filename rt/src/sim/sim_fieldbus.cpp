// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/sim/sim_fieldbus.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

namespace maxmount::sim {

using cia402::Command;
using cia402::State;

SimCia402Drive::SimCia402Drive(SimDriveParams params, double initial_position)
    : p_(params), pos_(initial_position) {
    publish(static_cast<std::int8_t>(cia402::Mode::CyclicSyncPosition));
}

void SimCia402Drive::set_plant(const SimPlantParams& plant, double dt_s) {
    plant_ = std::make_unique<SimPlant>(plant, dt_s);
    plant_->reset(pos_);
}

void SimCia402Drive::enter(State s) noexcept {
    state_ = s;
    state_cycles_ = 0;
}

void SimCia402Drive::inject_fault(std::uint16_t error_code) noexcept {
    error_code_ = error_code;
    enter(State::FaultReactionActive);
}

void SimCia402Drive::decelerate(double dt_s) noexcept {
    const double dv = p_.quick_stop_decel * dt_s;
    vel_ = std::abs(vel_) <= dv ? 0.0 : vel_ - std::copysign(dv, vel_);
    pos_ += vel_ * dt_s;
}

void SimCia402Drive::step(const Cia402Outputs& out, double dt_s) noexcept {
    const double before = pos_;
    struct Sense {  // runs on every exit path, after the position has moved
        SimCia402Drive& d;
        double before;
        std::uint16_t probe;
        ~Sense() { d.sense(before, d.pos_, probe); }
    } sense_on_exit{*this, before, out.touch_probe_function};
    const bool reset_edge = (out.controlword & cia402::cw::FaultReset) != 0 &&
                            (prev_controlword_ & cia402::cw::FaultReset) == 0;
    prev_controlword_ = out.controlword;
    const Command c = cia402::decode_command(out.controlword);
    ++state_cycles_;

    switch (state_) {
        case State::NotReadyToSwitchOn:
            if (state_cycles_ >= p_.boot_cycles) enter(State::SwitchOnDisabled);
            break;
        case State::SwitchOnDisabled:
            if (c == Command::Shutdown) enter(State::ReadyToSwitchOn);
            break;
        case State::ReadyToSwitchOn:
            if (c == Command::DisableVoltage || c == Command::QuickStop) enter(State::SwitchOnDisabled);
            else if (c == Command::SwitchOn || c == Command::EnableOperation) enter(State::SwitchedOn);
            break;
        case State::SwitchedOn:
            if (c == Command::DisableVoltage || c == Command::QuickStop) {
                enter(State::SwitchOnDisabled);
            } else if (c == Command::Shutdown) {
                enter(State::ReadyToSwitchOn);
            } else if (c == Command::EnableOperation) {
                if (p_.search_s > 0 && !searched_) {
                    // The motor-start search: out by search_move and back (a triangle), then on.
                    if (search_t_ == 0.0) search_origin_ = pos_;
                    search_t_ += dt_s;
                    const double f = std::min(1.0, search_t_ / p_.search_s);
                    pos_ = search_origin_ + p_.search_move * (1.0 - std::abs(2.0 * f - 1.0)) + p_.search_end * f;
                    if (f >= 1.0) {
                        searched_ = true;
                        enter(State::OperationEnabled);
                    }
                } else {
                    enter(State::OperationEnabled);
                }
            }
            break;
        case State::OperationEnabled:
            if (c == Command::DisableVoltage) enter(State::SwitchOnDisabled);
            else if (c == Command::QuickStop) enter(State::QuickStopActive);
            else if (c == Command::Shutdown) enter(State::ReadyToSwitchOn);
            else if (c == Command::SwitchOn) enter(State::SwitchedOn);
            break;
        case State::QuickStopActive:
            if (c == Command::DisableVoltage) enter(State::SwitchOnDisabled);
            break;
        case State::FaultReactionActive:
            if (state_cycles_ >= p_.fault_reaction_cycles && vel_ == 0.0) enter(State::Fault);
            break;
        case State::Fault:
            if (reset_edge) {
                error_code_ = 0;
                following_error_ = false;
                enter(State::SwitchOnDisabled);
            }
            break;
        case State::Unknown:
            break;
    }

    const bool csp = out.mode == static_cast<std::int8_t>(cia402::Mode::CyclicSyncPosition);
    // The brake: released from Switch On after the release time, applied otherwise.
    on_s_ = (state_ == State::SwitchedOn || state_ == State::OperationEnabled) ? on_s_ + dt_s : 0.0;
    const bool braked = has_brake_ && !(on_s_ > 0.0 && on_s_ >= brake_release_s_);
    in_.brake_status = braked ? 1 : 0;
    if (plant_) {
        if (state_ == State::OperationEnabled && csp && !braked) {
            const double target = static_cast<double>(out.target_position);
            plant_->servo(target);
            pos_ = plant_->load_counts();
            vel_ = plant_->velocity_counts_per_s();
            if (std::abs(target - pos_) > p_.following_error_limit) {
                following_error_ = true;
                error_code_ = 0x8611;
                enter(State::FaultReactionActive);
            }
        } else {
            plant_->brake();  // quick stop, fault reaction or disabled: stop at once
            pos_ = plant_->load_counts();
            vel_ = 0.0;
        }
        publish(out.mode);
        return;
    }
    if (state_ == State::OperationEnabled && csp && braked) {
        vel_ = 0.0;  // held by the brake
        prev_target_ = pos_;
    } else if (state_ == State::OperationEnabled && csp) {
        // Like a real CSP drive, interpolate from the previous target to the new one over the
        // cycle and run the servo loops at a faster internal rate.
        const double target = static_cast<double>(out.target_position);
        const double ff = static_cast<double>(out.velocity_offset);
        const int n = std::max(1, p_.servo_substeps);
        const double h = dt_s / n;
        const double alpha = std::min(1.0, h / p_.velocity_tau_s);
        for (int k = 1; k <= n; ++k) {
            const double setpoint = prev_target_ + (target - prev_target_) * k / n;
            const double v_cmd = ff + p_.kp_per_s * (setpoint - pos_);
            torque_ = (v_cmd - vel_) * p_.torque_per_count_s;
            // A wrong commutation angle turns the servo's push around; the runaway then grows
            // over ~0.1 s, as on the bench (a reversed 2 ms loop would explode in milliseconds).
            if (p_.reversed_commutation) {
                vel_ -= (v_cmd - vel_) * std::min(1.0, h / (50 * p_.velocity_tau_s));
            } else {
                vel_ += (v_cmd - vel_) * alpha;
            }
            pos_ += vel_ * h;
        }
        prev_target_ = target;
        if (std::abs(target - pos_) > p_.following_error_limit) {
            following_error_ = true;
            error_code_ = 0x8611;  // CiA 402: following error
            enter(State::FaultReactionActive);
        }
    } else if (state_ == State::QuickStopActive || state_ == State::FaultReactionActive) {
        decelerate(dt_s);
    } else {
        vel_ = 0.0;  // power stage off or unsupported mode: brake holds the axis
    }
    if (state_ != State::OperationEnabled) {
        prev_target_ = pos_;
    }

    publish(out.mode);
}

// Flag input and touch probes for a move from `from` to `to` (counts) during this cycle.
void SimCia402Drive::sense(double from, double to, std::uint16_t fn) noexcept {
    namespace tp = touch_probe;
    const SimSensorParams& s = sensors_;
    const auto flag_active = [&](double p) { return s.active_side >= 0 ? p >= s.flag_edge : p < s.flag_edge; };
    const auto level = [&](double p) { return flag_active(p) == s.active_high; };  // input signal high
    if (s.flag) {
        const std::uint32_t bit = 1u << s.input_bit;
        in_.digital_inputs = level(to) ? (in_.digital_inputs | bit) : (in_.digital_inputs & ~bit);
    }

    // Arming (enable 0 -> 1) clears what a probe stored; switching it off clears its status.
    std::uint16_t st = in_.touch_probe_status;
    const auto arm = [&](std::uint16_t en, std::uint16_t stored) {
        if (!(fn & en)) st &= static_cast<std::uint16_t>(~(en | stored));
        else if (!(prev_probe_ & en)) st = static_cast<std::uint16_t>((st | en) & ~stored);
    };
    arm(tp::kEnable1, tp::kStored1);
    arm(tp::kEnable2, tp::kStored2);
    prev_probe_ = fn;

    // A rising edge of the probe's source between from and to: the flag edge if it is wired to
    // LSP / LSN, or the first reference mark crossed.
    const auto rising_at = [&](bool zero_impulse, double& at) -> bool {
        if (from == to) return false;
        if (zero_impulse) {
            if (s.index_period <= 0) return false;
            const double lo = std::min(from, to), hi = std::max(from, to);
            const double k0 = std::ceil((lo - s.index_phase) / s.index_period);
            const double k1 = std::floor((hi - s.index_phase) / s.index_period);
            if (k0 > k1) return false;
            at = s.index_phase + (to > from ? k0 : k1) * s.index_period;
            return true;
        }
        if (!s.flag || !s.flag_on_lsp) return false;
        if (level(from) || !level(to)) return false;
        at = s.flag_edge;
        return true;
    };
    const auto capture = [&](std::uint16_t en, std::uint16_t zi, std::uint16_t pos_edge, std::uint16_t stored,
                             std::int32_t& value) {
        double at = 0.0;
        if ((fn & en) && (fn & pos_edge) && !(st & stored) && rising_at((fn & zi) != 0, at)) {
            value = static_cast<std::int32_t>(static_cast<std::int64_t>(std::llround(at)) & 0xFFFFFFFF);
            st |= stored;
        }
    };
    capture(tp::kEnable1, tp::kZeroImpulse1, tp::kPositiveEdge1, tp::kStored1, in_.touch_probe_1);
    capture(tp::kEnable2, tp::kZeroImpulse2, tp::kPositiveEdge2, tp::kStored2, in_.touch_probe_2);
    in_.touch_probe_status = st;
}

void SimCia402Drive::publish(std::int8_t mode) noexcept {
    in_.statusword = static_cast<std::uint16_t>(cia402::encode(state_) | cia402::sw::Remote |
                                                (following_error_ ? cia402::sw::FollowingError : 0));
    in_.mode_display = mode;
    in_.position_actual = static_cast<std::int32_t>(std::llround(pos_));
    in_.velocity_actual = static_cast<std::int32_t>(std::llround(vel_));
    in_.torque_actual = state_ == State::OperationEnabled
                            ? static_cast<std::int16_t>(std::clamp(std::lround(torque_), -32767L, 32767L))
                            : 0;
    in_.motor_position = in_.position_actual;
    if (plant_) {
        in_.torque_actual = static_cast<std::int16_t>(std::clamp(std::lround(plant_->torque_permille()), -32768L, 32767L));
        in_.motor_position = static_cast<std::int32_t>(static_cast<std::int64_t>(std::llround(plant_->motor_counts())) & 0xFFFFFFFF);
    }
    in_.error_code = error_code_;
}

SimFieldbus::SimFieldbus(std::size_t drive_count, double cycle_s, SimDriveParams params)
    : cycle_s_(cycle_s), outputs_(drive_count), mem_(drive_count) {
    drives_.reserve(drive_count);
    for (std::size_t i = 0; i < drive_count; ++i) drives_.emplace_back(params);
}

bool SimFieldbus::start() {
    running_ = true;
    return true;
}

void SimFieldbus::stop() { running_ = false; }

bool SimFieldbus::send() {
    if (!running_) return false;
    for (std::size_t i = 0; i < drives_.size(); ++i) {
        drives_[i].step(outputs_[i], cycle_s_);
    }
    {
        // Drive memory (the logger and the variables it samples): one position-loop period.
        std::lock_guard lock(mem_mu_);
        for (std::size_t i = 0; i < drives_.size(); ++i) {
            if (!mem_[i]) continue;
            const Cia402Inputs& in = drives_[i].inputs();
            mem_[i]->step(in.position_actual, outputs_[i].target_position, in.torque_actual);
        }
    }
    ++stats_.cycles;
    return true;
}

void SimFieldbus::set_plant(std::size_t i, const SimPlantParams& p) {
    drives_.at(i).set_plant(p, cycle_s_);
    SimServoUpdate u;
    u.kp_pos = p.kp_pos;
    u.kv = p.kv;
    u.ki_speed = p.ki_speed;
    u.accel_ff = p.accel_ff * p.inertia;
    u.speed_on_load = p.speed_on_load;
    u.n_filters = static_cast<int>(std::min<std::size_t>(p.filters.size(), SimServoUpdate::kMaxFilters));
    for (int k = 0; k < u.n_filters; ++k) u.filters[k] = p.filters[k];
    std::lock_guard lock(mem_mu_);
    mem_[i] = std::make_unique<SimDriveMemory>(u);
}

bool SimFieldbus::request_servo(std::size_t i, const SimServoUpdate& u) {
    if (i >= drives_.size() || !drives_[i].request_servo(u)) return false;
    std::lock_guard lock(mem_mu_);
    if (mem_[i]) mem_[i]->rebase(u);
    return true;
}

std::optional<std::uint32_t> SimFieldbus::read_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex,
                                                   std::size_t bytes) {
    if (drive >= drives_.size()) return std::nullopt;
    if (index == 0x603F && subindex == 0) return drives_[drive].error_code();
    std::lock_guard lock(mem_mu_);
    if (!mem_[drive]) return std::nullopt;
    return mem_[drive]->read_sdo(index, subindex, bytes);
}

bool SimFieldbus::write_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex, std::uint32_t value,
                            std::size_t bytes) {
    if (drive >= drives_.size()) return false;
    SimServoUpdate u;
    {
        std::lock_guard lock(mem_mu_);
        if (!mem_[drive]) return false;
        bool changed = false;
        if (!mem_[drive]->write_sdo(index, subindex, value, bytes, changed)) return false;
        if (!changed) return true;
        u = mem_[drive]->servo();
    }
    // The plant takes one update per cycle: wait for the previous one (an SDO takes longer
    // than a cycle on a real drive too).
    for (int tries = 0; tries < 200; ++tries) {
        if (drives_[drive].request_servo(u)) return true;
        if (!running_) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

}  // namespace maxmount::sim
