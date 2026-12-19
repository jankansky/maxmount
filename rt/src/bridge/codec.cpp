// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/bridge/codec.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "maxmount/v1/mount.pb.h"

namespace maxmount::bridge {

namespace pb = ::maxmount::v1;

namespace {

// Axis name -> controller index; "" -> kAllAxes when allow_all. -1 if unknown.
int axis_index(const std::string& name, const std::vector<std::string>& names, bool allow_all) {
    if (name.empty()) return allow_all ? kAllAxes : -1;
    for (std::size_t i = 0; i < names.size(); ++i) {
        if (names[i] == name) return static_cast<int>(i);
    }
    return -1;
}

pb::DriveState to_pb(cia402::State s) {
    using S = cia402::State;
    switch (s) {
        case S::NotReadyToSwitchOn: return pb::DRIVE_STATE_NOT_READY_TO_SWITCH_ON;
        case S::SwitchOnDisabled: return pb::DRIVE_STATE_SWITCH_ON_DISABLED;
        case S::ReadyToSwitchOn: return pb::DRIVE_STATE_READY_TO_SWITCH_ON;
        case S::SwitchedOn: return pb::DRIVE_STATE_SWITCHED_ON;
        case S::OperationEnabled: return pb::DRIVE_STATE_OPERATION_ENABLED;
        case S::QuickStopActive: return pb::DRIVE_STATE_QUICK_STOP_ACTIVE;
        case S::FaultReactionActive: return pb::DRIVE_STATE_FAULT_REACTION_ACTIVE;
        case S::Fault: return pb::DRIVE_STATE_FAULT;
        case S::Unknown: break;
    }
    return pb::DRIVE_STATE_UNKNOWN;
}

void fill(pb::MountTelemetry& m, const TelemetrySample& s, const std::vector<std::string>& names) {
    m.set_t_ns(s.t);
    m.set_cycle(s.cycle);
    m.set_enabled(s.enabled);
    m.set_tripped(s.tripped);
    m.set_inputs_fresh(s.inputs_fresh);
    m.mutable_bus()->set_lost_frames(s.bus_lost_frames);
    m.mutable_bus()->set_working_counter_errors(s.bus_wkc_errors);
    pb::SunKeepout* k = m.mutable_sun_keepout();
    k->set_state(static_cast<std::uint32_t>(s.keepout.state));
    k->set_radius_rad(s.keepout.radius);
    k->set_has_sun(s.keepout.has_sun);
    k->set_sun_az_rad(s.keepout.sun_az);
    k->set_sun_el_rad(s.keepout.sun_el);
    k->set_has_separation(std::isfinite(s.keepout.separation));
    if (std::isfinite(s.keepout.separation)) k->set_separation_rad(s.keepout.separation);
    k->set_inside(s.keepout.inside);
    k->set_stop_reason(static_cast<std::uint32_t>(s.keepout.stop));
    k->set_stop_t_ns(s.keepout.stop_t);
    for (std::size_t i = 0; i < s.n_axes; ++i) {
        const AxisTelemetry& a = s.axes[i];
        pb::AxisTelemetry* p = m.add_axes();
        p->set_axis(i < names.size() ? names[i] : std::string());
        p->set_cmd_position_rad(a.cmd_pos);
        p->set_cmd_velocity_rad_s(a.cmd_vel);
        p->set_act_position_rad(a.act_pos);
        p->set_state(to_pb(a.state));
        p->set_statusword(a.statusword);
        p->set_error_code(a.error_code);
        p->set_vendor_error_register(a.vendor_error);
        p->set_flags(a.flags);
        p->set_buffered_points(a.buffered);
        p->set_following_error_counts(a.following_error);
        p->set_digital_inputs(a.digital_inputs);
        p->set_excitation_rad(a.excitation);
        p->set_motor_position_counts(a.motor_position);
        p->set_velocity_actual(a.velocity_actual);
        p->set_torque_actual(a.torque_actual);
        p->set_homing_state(static_cast<std::uint32_t>(a.homing));
        p->set_homing_result(static_cast<std::uint32_t>(a.homing_result));
        p->set_home_offset_rad(a.home_offset);
        p->set_brake_state(static_cast<std::uint32_t>(a.brake));
        p->set_brake_free(a.brake_free);
        p->set_commutation_state(static_cast<std::uint32_t>(a.commutation));
        p->set_commutation_fault(static_cast<std::uint32_t>(a.commutation_fault));
        p->set_searches(a.searches);
        p->set_search_move_rad(a.search_move);
        p->set_has_home_hint(std::isfinite(a.home_hint));
        if (std::isfinite(a.home_hint)) p->set_home_hint_rad(a.home_hint);
    }
}

}  // namespace

Decoded decode_trajectory(std::string_view bytes, const std::vector<std::string>& axis_names) {
    Decoded d;
    pb::TrajectoryUpdate u;
    if (!u.ParseFromArray(bytes.data(), static_cast<int>(bytes.size()))) {
        d.error = "TrajectoryUpdate: cannot parse";
        return d;
    }
    for (const pb::AxisTrajectory& at : u.axes()) {
        const int idx = axis_index(at.axis(), axis_names, false);
        if (idx < 0) {
            d.error = "TrajectoryUpdate: unknown axis '" + at.axis() + "'";
            d.commands.clear();
            return d;
        }
        std::int64_t prev_t = 0;
        bool first = true;
        for (const pb::TrajectoryPoint& p : at.points()) {
            if (!std::isfinite(p.position_rad()) || !std::isfinite(p.velocity_rad_s())) {
                d.error = "TrajectoryUpdate: non-finite value for axis '" + at.axis() + "'";
            } else if (!first && p.t_ns() <= prev_t) {
                d.error = "TrajectoryUpdate: times must strictly increase for axis '" + at.axis() + "'";
            }
            if (!d.ok()) {
                d.commands.clear();
                return d;
            }
            Command c;
            c.type = CommandType::PushPoint;
            c.axis = static_cast<std::uint8_t>(idx);
            c.point = {p.t_ns(), p.position_rad(), p.velocity_rad_s()};
            d.commands.push_back(c);
            prev_t = p.t_ns();
            first = false;
        }
    }
    return d;
}

Decoded decode_command(std::string_view bytes, const std::vector<std::string>& axis_names) {
    Decoded d;
    pb::MountCommand m;
    if (!m.ParseFromArray(bytes.data(), static_cast<int>(bytes.size()))) {
        d.error = "MountCommand: cannot parse";
        return d;
    }
    Command c;
    std::string axis;
    switch (m.command_case()) {
        case pb::MountCommand::kEnable:
            c.type = CommandType::Enable;
            axis = m.enable().axis();
            break;
        case pb::MountCommand::kDisable:
            c.type = CommandType::Disable;
            axis = m.disable().axis();
            break;
        case pb::MountCommand::kQuickStop:
            c.type = CommandType::QuickStop;
            break;
        case pb::MountCommand::kFaultReset:
            c.type = CommandType::FaultReset;
            break;
        case pb::MountCommand::kClearTrajectory:
            c.type = CommandType::ClearTrajectory;
            axis = m.clear_trajectory().axis();
            break;
        case pb::MountCommand::kExcite: {
            const pb::Excite& e = m.excite();
            c.type = CommandType::Excite;
            axis = e.axis();
            if (axis.empty()) {
                d.error = "Excite: an axis is required";
                return d;
            }
            constexpr double kMaxAmplitude = 0.017453292519943295;  // 1 deg
            if (!(e.amplitude_rad() > 0.0) || !(e.amplitude_rad() <= kMaxAmplitude)) {
                d.error = "Excite: amplitude_rad must be in (0, 1 deg]";
                return d;
            }
            if (e.period_cycles() < 64 || e.period_cycles() > 65536) {
                d.error = "Excite: period_cycles must be 64..65536";
                return d;
            }
            if (e.periods() < 1 || e.periods() > 200) {
                d.error = "Excite: periods must be 1..200";
                return d;
            }
            if (!(e.f_lo_hz() > 0.0) || !(e.f_hi_hz() >= e.f_lo_hz()) || !std::isfinite(e.f_hi_hz())) {
                d.error = "Excite: need 0 < f_lo_hz <= f_hi_hz";
                return d;
            }
            c.excitation.amplitude = e.amplitude_rad();
            c.excitation.f_lo_hz = e.f_lo_hz();
            c.excitation.f_hi_hz = e.f_hi_hz();
            c.excitation.period_cycles = e.period_cycles();
            c.excitation.periods = e.periods();
            c.excitation.corner_hz = std::max(0.0, e.corner_hz());
            break;
        }
        case pb::MountCommand::kSimServo: {
            const pb::SimServo& s = m.sim_servo();
            const int idx = axis_index(s.axis(), axis_names, false);
            if (idx < 0) {
                d.error = "SimServo: unknown axis '" + s.axis() + "'";
                return d;
            }
            if (s.filters_size() > sim::SimServoUpdate::kMaxFilters) {
                d.error = "SimServo: at most 10 filters";
                return d;
            }
            const double vals[] = {s.kp_pos(), s.kv(), s.ki_speed(), s.accel_ff()};
            for (double v : vals) {
                if (!std::isfinite(v) || v < 0) {
                    d.error = "SimServo: gains must be finite and >= 0";
                    return d;
                }
            }
            d.is_sim_servo = true;
            d.sim_axis = idx;
            d.sim_servo.kp_pos = s.kp_pos();
            d.sim_servo.kv = s.kv();
            d.sim_servo.ki_speed = s.ki_speed();
            d.sim_servo.accel_ff = s.accel_ff();
            d.sim_servo.speed_on_load = s.speed_on_load();
            d.sim_servo.n_filters = s.filters_size();
            for (int i = 0; i < s.filters_size(); ++i) {
                const pb::BiquadCoeffs& b = s.filters(i);
                d.sim_servo.filters[i] = {b.b0(), b.b1(), b.b2(), b.a1(), b.a2()};
            }
            return d;
        }
        case pb::MountCommand::kSdo: {
            const pb::Sdo& q = m.sdo();
            const int idx = axis_index(q.axis(), axis_names, false);
            if (idx < 0) {
                d.error = "Sdo: unknown axis '" + q.axis() + "'";
                return d;
            }
            if (q.index() > 0xFFFF || q.subindex() > 0xFF || (q.size() != 1 && q.size() != 2 && q.size() != 4)) {
                d.error = "Sdo: index must be 16-bit, subindex 8-bit and size 1, 2 or 4 bytes";
                return d;
            }
            d.is_sdo = true;
            d.sdo_axis = idx;
            d.sdo.index = static_cast<std::uint16_t>(q.index());
            d.sdo.subindex = static_cast<std::uint8_t>(q.subindex());
            d.sdo.size = static_cast<std::uint8_t>(q.size());
            d.sdo.write = q.write();
            d.sdo.value = q.value();
            return d;
        }
        case pb::MountCommand::kStopExcitation:
            c.type = CommandType::StopExcitation;
            axis = m.stop_excitation().axis();
            break;
        case pb::MountCommand::kBrake:
            c.type = m.brake().release() ? CommandType::ReleaseBrake : CommandType::EngageBrake;
            axis = m.brake().axis();
            if (axis.empty() && m.brake().release()) {
                d.error = "Brake: releasing needs an axis";
                return d;
            }
            break;
        case pb::MountCommand::kHome:
            c.type = CommandType::Home;
            axis = m.home().axis();
            if (axis.empty()) {
                d.error = "Home: an axis is required";
                return d;
            }
            if (m.home().has_hint()) {
                if (!std::isfinite(m.home().hint_rad())) {
                    d.error = "Home: hint_rad must be finite";
                    return d;
                }
                c.hint_rad = m.home().hint_rad();
            }
            break;
        case pb::MountCommand::kSetPosition:
            c.type = CommandType::SetPosition;
            axis = m.set_position().axis();
            if (axis.empty()) {
                d.error = "SetPosition: an axis is required";
                return d;
            }
            if (!std::isfinite(m.set_position().position_rad())) {
                d.error = "SetPosition: position_rad must be finite";
                return d;
            }
            c.hint_rad = m.set_position().position_rad();
            break;
        case pb::MountCommand::COMMAND_NOT_SET:
            d.error = "MountCommand: no command set";
            return d;
    }
    const int idx = axis_index(axis, axis_names, true);
    if (idx < 0) {
        d.error = "MountCommand: unknown axis '" + axis + "'";
        return d;
    }
    c.axis = static_cast<std::uint8_t>(idx);
    d.commands.push_back(c);
    return d;
}

std::string encode_reply(bool accepted, const std::string& message, std::optional<std::uint32_t> value) {
    pb::CommandReply r;
    r.set_accepted(accepted);
    r.set_message(message);
    if (value) {
        r.set_has_value(true);
        r.set_value(*value);
    }
    return r.SerializeAsString();
}

std::string encode_telemetry(const TelemetrySample& s, const std::vector<std::string>& axis_names,
                             const LoopSnapshot* loop) {
    pb::MountTelemetry m;
    fill(m, s, axis_names);
    if (loop) {
        m.mutable_loop()->set_cycles(loop->cycles);
        m.mutable_loop()->set_overruns(loop->overruns);
        m.mutable_loop()->set_max_wake_latency_ns(loop->max_wake_latency_ns);
    }
    return m.SerializeAsString();
}

struct BatchEncoder::Impl {
    std::vector<std::string> names;
    pb::MountTelemetryBatch batch;
};

BatchEncoder::BatchEncoder(std::vector<std::string> axis_names) : impl_(std::make_unique<Impl>()) {
    impl_->names = std::move(axis_names);
}
BatchEncoder::~BatchEncoder() = default;

void BatchEncoder::add(const TelemetrySample& s) { fill(*impl_->batch.add_samples(), s, impl_->names); }
std::size_t BatchEncoder::size() const noexcept { return static_cast<std::size_t>(impl_->batch.samples_size()); }

std::string BatchEncoder::take() {
    std::string out = impl_->batch.SerializeAsString();
    impl_->batch.Clear();
    return out;
}

}  // namespace maxmount::bridge
