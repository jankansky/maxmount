// SPDX-License-Identifier: GPL-3.0-or-later
// Simulated axis mechanics and drive servo, for developing system identification and tuning
// without hardware (system.yaml: axes[].sim).
//
// Mechanics: a rigid inertia plus lightly damped modes (modal superposition, load-side units).
//   rigid   J th'' = T - c th' - F
//   mode i  q_i'' + 2 zeta_i w_i q_i' + w_i^2 q_i = T / J
//   motor angle = th + sum motor_i q_i;  load angle = th + sum load_i q_i
// A two-mass belt drive (motor inertia Jm reflected to the load, load inertia Jl, stiffness k)
// is one mode: w^2 = k (Jm + Jl) / (Jm Jl), motor = Jl / Jm, load = -1 (two_mass()).
// F is bearing friction, a Dahl model: F = sigma z, z' = w - sigma |w| z / Fc. At rest and for
// small motions it is a spring of stiffness sigma (pre-sliding: the bearings deflect without
// slipping); after a travel of a few Fc / sigma it slides at the Coulomb level Fc. The bench
// az showed this: a standstill frequency response with a ~70 Hz "mode" that is the friction
// spring against the inertia (hardware/commissioning.md). Fc = 0 disables it.
// Modes are propagated exactly (zero-order hold on torque) at `substeps` per bus cycle.
//
// Drive (like the iPOS slow loop, once per bus cycle): CSP target -> position P on the load
// encoder plus velocity feedforward from successive targets -> speed PI on the motor encoder
// (or the load encoder: speed_on_load),
// plus acceleration feedforward -> BiQuad filters on the torque reference -> torque limit.
// The current loop is ideal.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <vector>

namespace maxmount::sim {

// y = b0 x + b1 x1 + b2 x2 - a1 y1 - a2 y2 (a0 normalised to 1).
struct Biquad {
    double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
};

// RBJ cookbook designs at sample rate fs (the same notch the iPOS stores, see hardware/README.md).
Biquad biquad_notch(double f_hz, double q, double fs_hz);
Biquad biquad_lowpass(double f_hz, double q, double fs_hz);

struct SimMode {
    double freq_hz = 100.0;
    double zeta = 0.02;
    double motor = 0.0;  // participation in the motor-encoder angle
    double load = 0.0;   // participation in the load-encoder angle
};

struct SimPlantParams {
    double inertia = 0.5;  // kg m^2, total, load side
    double viscous = 0.0;  // N m s / rad
    double friction_coulomb = 0.0;    // N m, Fc (0 = no friction)
    double friction_stiffness = 1e5;  // N m / rad, sigma: the pre-sliding stiffness
    std::vector<SimMode> modes;
    // Servo, load-side units.
    double kp_pos = 20.0;        // 1/s
    double kv = 30.0;            // N m s / rad
    double ki_speed = 10.0;      // 1/s: integral corner of the speed PI
    double accel_ff = 1.0;       // acceleration feedforward, x inertia (iPOS KFFA; 0 = off)
    // Speed feedback from the load encoder instead of the motor encoder: with a large inertia
    // ratio (a small motor behind a reduction) a motor-side speed loop cannot reach the load,
    // and the drive runs, in effect, a PID on the load position (iPOS position control without
    // a speed loop).
    bool speed_on_load = false;
    double torque_limit = 8.0;   // N m
    double rated_torque = 2.0;   // N m: torque_actual is per mille of this
    std::vector<Biquad> filters; // on the torque reference
    // Encoders: counts per load radian. motor_counts_per_rad = 0: no separate motor encoder
    // (the speed loop uses the load encoder and 0x2088 reports the load position).
    double counts_per_rad = 1.0;
    double motor_counts_per_rad = 0.0;
    int substeps = 20;
    // Noise (Gaussian, per bus cycle): on the load encoder reading (an interpolated sin/cos or
    // tape encoder has some; it also dithers its quantization, which a noiseless simulation
    // repeats exactly every period), on the motor encoder (a digital incremental encoder has
    // none, so 0 by default), in counts; and a torque disturbance (N m) the drive does not see.
    double encoder_noise_counts = 0.0;
    double motor_encoder_noise_counts = 0.0;
    double torque_noise = 0.0;
    std::uint64_t seed = 1;
};

// New servo settings for a running plant (controller design trials in the simulator).
// accel_ff here is absolute (N m per rad/s^2): a design knows the identified inertia, not the
// simulator's.
struct SimServoUpdate {
    static constexpr int kMaxFilters = 10;  // like the iPOS
    double kp_pos = 0.0, kv = 0.0, ki_speed = 0.0, accel_ff = 0.0;
    bool speed_on_load = false;
    int n_filters = 0;
    std::array<Biquad, kMaxFilters> filters{};
};

// Adds a two-mass belt mode (and its inertia) to p.
void add_two_mass(SimPlantParams& p, double motor_inertia, double load_inertia, double stiffness, double zeta);

class SimPlant {
public:
    SimPlant(SimPlantParams p, double dt);

    void reset(double load_counts);  // at rest at this position
    void servo(double target_counts) noexcept;  // one bus cycle under position control
    void brake() noexcept;                      // power stage off: the brake holds the axis
    // Any thread: queue new servo settings, taken up at the start of the next servo() call
    // (lock-free; false if the previous update has not been taken yet).
    bool request_servo(const SimServoUpdate& u) noexcept;

    // Encoder readings (with noise) as the drive sees them at the end of the last cycle.
    double load_counts() const noexcept { return meas_load_; }
    double motor_counts() const noexcept { return meas_motor_; }
    double velocity_counts_per_s() const noexcept { return vel_meas_ * p_.counts_per_rad; }
    double torque() const noexcept { return torque_; }
    double friction() const noexcept { return p_.friction_stiffness * z_; }
    double torque_permille() const noexcept { return 1000.0 * torque_ / p_.rated_torque; }
    const SimPlantParams& params() const noexcept { return p_; }

private:
    struct ModeState {
        double q = 0.0, qd = 0.0;
        std::array<double, 4> phi{};  // [p11 p12 p21 p22]
        std::array<double, 2> gamma{};
    };
    double load_angle() const noexcept;
    double motor_angle() const noexcept;
    void propagate(double torque) noexcept;
    void measure() noexcept;
    double gauss() noexcept;

    SimPlantParams p_;
    double dt_;
    double h_;
    double th_ = 0.0, w_ = 0.0;
    double z_ = 0.0;  // friction state (rad): F = sigma z
    std::vector<ModeState> modes_;
    std::vector<std::array<double, 4>> fstate_;  // x1 x2 y1 y2 per filter
    double prev_target_ = 0.0;
    double prev_vff_ = 0.0;
    bool have_target_ = false;
    double prev_motor_ = 0.0;
    double vel_meas_ = 0.0;
    double integ_ = 0.0;
    double torque_ = 0.0;
    double meas_load_ = 0.0, meas_motor_ = 0.0;
    std::uint64_t rng_ = 1;
    SimServoUpdate pending_{};
    std::atomic<bool> has_pending_{false};
    void take_pending() noexcept;
};

}  // namespace maxmount::sim
