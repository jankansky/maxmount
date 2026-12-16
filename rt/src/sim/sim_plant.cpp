// SPDX-License-Identifier: GPL-3.0-or-later
#include "maxmount/sim/sim_plant.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace maxmount::sim {

namespace {
constexpr double kTwoPi = 6.283185307179586;
}

Biquad biquad_notch(double f_hz, double q, double fs_hz) {
    const double w = kTwoPi * f_hz / fs_hz;
    const double alpha = std::sin(w) / (2.0 * q);
    const double a0 = 1.0 + alpha;
    return {1.0 / a0, -2.0 * std::cos(w) / a0, 1.0 / a0, -2.0 * std::cos(w) / a0, (1.0 - alpha) / a0};
}

Biquad biquad_lowpass(double f_hz, double q, double fs_hz) {
    const double w = kTwoPi * f_hz / fs_hz;
    const double alpha = std::sin(w) / (2.0 * q);
    const double c = std::cos(w);
    const double a0 = 1.0 + alpha;
    return {(1.0 - c) / 2.0 / a0, (1.0 - c) / a0, (1.0 - c) / 2.0 / a0, -2.0 * c / a0, (1.0 - alpha) / a0};
}

void add_two_mass(SimPlantParams& p, double jm, double jl, double k, double zeta) {
    if (!(jm > 0) || !(jl > 0) || !(k > 0)) throw std::invalid_argument("two_mass: inertias and stiffness must be > 0");
    p.inertia = jm + jl;
    SimMode m;
    m.freq_hz = std::sqrt(k * (jm + jl) / (jm * jl)) / kTwoPi;
    m.zeta = zeta;
    m.motor = jl / jm;
    m.load = -1.0;
    p.modes.push_back(m);
}

SimPlant::SimPlant(SimPlantParams p, double dt) : p_(std::move(p)), dt_(dt) {
    if (!(p_.inertia > 0)) throw std::invalid_argument("sim plant: inertia must be > 0");
    if (!(dt_ > 0)) throw std::invalid_argument("sim plant: dt must be > 0");
    if (!(p_.friction_coulomb >= 0) || (p_.friction_coulomb > 0 && !(p_.friction_stiffness > 0))) {
        throw std::invalid_argument("sim plant: friction needs coulomb >= 0 and stiffness > 0");
    }
    const int n = std::max(1, p_.substeps);
    h_ = dt_ / n;
    for (const SimMode& m : p_.modes) {
        if (!(m.freq_hz > 0) || !(m.zeta >= 0 && m.zeta < 1)) throw std::invalid_argument("sim plant: bad mode");
        ModeState s;
        const double w = kTwoPi * m.freq_hz;
        const double sg = m.zeta * w;
        const double wd = w * std::sqrt(1.0 - m.zeta * m.zeta);
        const double e = std::exp(-sg * h_);
        const double c = std::cos(wd * h_), sn = std::sin(wd * h_);
        s.phi = {e * (c + sg / wd * sn), e * sn / wd, -w * w * e * sn / wd, e * (c - sg / wd * sn)};
        s.gamma = {(1.0 - s.phi[0]) / (w * w), -s.phi[2] / (w * w)};
        modes_.push_back(s);
    }
    fstate_.assign(p_.filters.size(), {0.0, 0.0, 0.0, 0.0});
    // Room for a servo update without allocating on the real-time thread.
    p_.filters.reserve(SimServoUpdate::kMaxFilters);
    fstate_.reserve(SimServoUpdate::kMaxFilters);
    rng_ = p_.seed ? p_.seed : 1;
    measure();
}

double SimPlant::load_angle() const noexcept {
    double a = th_;
    for (std::size_t i = 0; i < modes_.size(); ++i) a += p_.modes[i].load * modes_[i].q;
    return a;
}

double SimPlant::motor_angle() const noexcept {
    double a = th_;
    for (std::size_t i = 0; i < modes_.size(); ++i) a += p_.modes[i].motor * modes_[i].q;
    return a;
}

double SimPlant::gauss() noexcept {
    // xorshift64* -> two uniforms -> Box-Muller (no allocation, deterministic per seed)
    auto uni = [this]() {
        rng_ ^= rng_ >> 12;
        rng_ ^= rng_ << 25;
        rng_ ^= rng_ >> 27;
        return ((rng_ * 0x2545F4914F6CDD1DULL) >> 11) * (1.0 / 9007199254740992.0) + 1e-300;
    };
    const double u1 = uni(), u2 = uni();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
}

void SimPlant::measure() noexcept {
    const double en = p_.encoder_noise_counts;
    meas_load_ = load_angle() * p_.counts_per_rad + (en > 0 ? en * gauss() : 0.0);
    if (p_.motor_counts_per_rad != 0.0) {
        const double mn = p_.motor_encoder_noise_counts;
        meas_motor_ = motor_angle() * p_.motor_counts_per_rad + (mn > 0 ? mn * gauss() : 0.0);
    } else {
        meas_motor_ = meas_load_;
    }
}

void SimPlant::reset(double load_counts) {
    th_ = load_counts / p_.counts_per_rad;
    w_ = 0.0;
    z_ = 0.0;
    for (auto& m : modes_) m.q = m.qd = 0.0;
    for (auto& f : fstate_) f = {0.0, 0.0, 0.0, 0.0};
    have_target_ = false;
    measure();
    prev_motor_ = (p_.motor_counts_per_rad != 0.0 && !p_.speed_on_load) ? meas_motor_ / p_.motor_counts_per_rad
                                                                        : meas_load_ / p_.counts_per_rad;
    vel_meas_ = 0.0;
    integ_ = 0.0;
    torque_ = 0.0;
}

void SimPlant::brake() noexcept {
    take_pending();  // settings change with the power stage off too (drive memory writes)
    w_ = 0.0;
    z_ = 0.0;
    for (auto& m : modes_) m.q = m.qd = 0.0;
    for (auto& f : fstate_) f = {0.0, 0.0, 0.0, 0.0};
    have_target_ = false;
    measure();
    prev_motor_ = (p_.motor_counts_per_rad != 0.0 && !p_.speed_on_load) ? meas_motor_ / p_.motor_counts_per_rad
                                                                        : meas_load_ / p_.counts_per_rad;
    vel_meas_ = 0.0;
    integ_ = 0.0;
    torque_ = 0.0;
}

void SimPlant::propagate(double torque) noexcept {
    const int n = std::max(1, p_.substeps);
    const double u = torque / p_.inertia;
    for (int k = 0; k < n; ++k) {
        const double acc = (torque - p_.viscous * w_ - p_.friction_stiffness * z_) / p_.inertia;
        const double w0 = w_;
        th_ += w_ * h_ + 0.5 * acc * h_ * h_;
        w_ += acc * h_;
        if (p_.friction_coulomb > 0) {
            // Dahl, with the speed held over the substep and z' = w - a z solved exactly (an
            // explicit step is unstable when sliding: a h reaches ~1 at a few deg/s).
            const double w = 0.5 * (w0 + w_);
            const double a = p_.friction_stiffness * std::abs(w) / p_.friction_coulomb;
            if (a * h_ < 1e-9) z_ += w * h_;
            else {
                const double zss = w / a;
                z_ = zss + (z_ - zss) * std::exp(-a * h_);
            }
        }
        for (auto& m : modes_) {
            const double q = m.phi[0] * m.q + m.phi[1] * m.qd + m.gamma[0] * u;
            const double qd = m.phi[2] * m.q + m.phi[3] * m.qd + m.gamma[1] * u;
            m.q = q;
            m.qd = qd;
        }
    }
}

bool SimPlant::request_servo(const SimServoUpdate& u) noexcept {
    if (has_pending_.load(std::memory_order_acquire)) return false;
    pending_ = u;
    has_pending_.store(true, std::memory_order_release);
    return true;
}

void SimPlant::take_pending() noexcept {
    if (!has_pending_.load(std::memory_order_acquire)) return;
    const SimServoUpdate& u = pending_;
    p_.kp_pos = u.kp_pos;
    p_.kv = u.kv;
    p_.ki_speed = u.ki_speed;
    p_.accel_ff = u.accel_ff / p_.inertia;  // stored as a fraction of the inertia
    p_.speed_on_load = u.speed_on_load;
    p_.filters.clear();
    fstate_.clear();
    for (int i = 0; i < std::min(u.n_filters, SimServoUpdate::kMaxFilters); ++i) {
        p_.filters.push_back(u.filters[i]);  // within the reserved capacity: no allocation
        fstate_.push_back({0.0, 0.0, 0.0, 0.0});
    }
    has_pending_.store(false, std::memory_order_release);
}

void SimPlant::servo(double target_counts) noexcept {
    take_pending();
    const double target = target_counts / p_.counts_per_rad;
    if (!have_target_) {
        prev_target_ = target;
        prev_vff_ = 0.0;
        have_target_ = true;
    }
    const double v_ff = (target - prev_target_) / dt_;
    const double a_ff = (v_ff - prev_vff_) / dt_;
    prev_target_ = target;
    prev_vff_ = v_ff;

    // Slow loop on the encoder readings: position P on the load encoder, speed PI on the motor
    // encoder (load-equivalent radians).
    const double motor = (p_.motor_counts_per_rad != 0.0 && !p_.speed_on_load) ? meas_motor_ / p_.motor_counts_per_rad
                                                                                : meas_load_ / p_.counts_per_rad;
    vel_meas_ = (motor - prev_motor_) / dt_;
    prev_motor_ = motor;
    const double v_ref = p_.kp_pos * (target - meas_load_ / p_.counts_per_rad) + v_ff;
    const double ev = v_ref - vel_meas_;
    integ_ += p_.kv * p_.ki_speed * ev * dt_;
    integ_ = std::clamp(integ_, -p_.torque_limit, p_.torque_limit);
    double t = p_.kv * ev + integ_ + p_.accel_ff * p_.inertia * a_ff;
    for (std::size_t i = 0; i < p_.filters.size(); ++i) {
        const Biquad& b = p_.filters[i];
        auto& s = fstate_[i];
        const double y = b.b0 * t + b.b1 * s[0] + b.b2 * s[1] - b.a1 * s[2] - b.a2 * s[3];
        s = {t, s[0], y, s[2]};
        t = y;
    }
    torque_ = std::clamp(t, -p_.torque_limit, p_.torque_limit);
    propagate(torque_ + (p_.torque_noise > 0 ? p_.torque_noise * gauss() : 0.0));
    measure();
}

}  // namespace maxmount::sim
