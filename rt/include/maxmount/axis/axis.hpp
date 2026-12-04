// SPDX-License-Identifier: GPL-3.0-or-later
// Axis configuration, unit conversion, encoder unwrapping and the safety motion limiter.
#pragma once

#include <cstdint>
#include <limits>
#include <string>

namespace maxmount {

struct AxisLimits {
    double min_pos = -std::numeric_limits<double>::infinity();  // rad
    double max_pos = std::numeric_limits<double>::infinity();   // rad
    double max_vel = 1.0;                                        // rad/s
    double max_acc = 1.0;                                        // rad/s^2
    // |actual - commanded| above this while enabled quick-stops every axis (rad).
    double max_following_error = std::numeric_limits<double>::infinity();
};

// Homing (system.yaml axes[].homing), run by the controller in CSP. Two kinds:
//  - To a flag: a vane whose input is active on one side of its edge, so the input's state
//    says which way the edge is. The edge is approached slowly from the inactive side;
//    optionally the encoder's next reference mark after it is the home reference.
//  - To the reference mark alone (flag = false): the marks repeat every revolution, so a
//    position hint picks the turn (the axis position saved before, or one an operator gives).
//    The search heads for the mark nearest the hint, and fails if the mark is not within
//    hint_tolerance of where the hint puts it (the axis was moved, or the hint is wrong). The
//    mark is then approached slowly in approach_dir and latched by touch probe 2.
struct HomingConfig {
    enum class Capture : std::uint8_t {
        Poll,        // the flag edge from 0x60FD, read every cycle (to within slow_vel x cycle)
        TouchProbe,  // the flag is wired to LSP: touch probe 1 latches the position at the edge
    };
    bool configured = false;
    bool flag = true;               // false: the reference mark alone, with a position hint
    int approach_dir = 1;           // mark only: final approach direction (+1 / -1)
    double hint_tolerance = 0.0;    // rad, mark only: how far the mark may be from its prediction
    int input_bit = 2;              // flag input in 0x60FD
    bool active_high = true;        // input level while the flag is active
    int active_side = 1;            // +1: the flag is active above its edge (axis frame), -1 below
    Capture capture = Capture::Poll;
    bool limit_switches_off = false;  // 0x60B8 bit 6: the drive does not quick-stop on LSP/LSN
    bool use_index = false;         // home on the first reference mark after the edge (touch probe 2)
    double fast_vel = 0.0;          // rad/s, search
    double slow_vel = 0.0;          // rad/s, final approach and reference-mark search
    double backoff = 0.0;           // rad: how far past the edge to back off before approaching
    double max_travel = 0.0;        // rad from the start: farther fails (nothing found)
    double index_max_travel = 0.0;  // rad past the edge to find the reference mark
    double home_pos = 0.0;          // axis angle of the home reference (mark only: of each mark,
                                    // modulo a revolution)
};

// A holding brake the drive operates (system.yaml axes[].brake; the drive setup assigns its
// output and delays). Technosoft: released from the Switch On command, applied when the power
// stage turns off after the setup's apply delay.
struct BrakeConfig {
    bool configured = false;
    double release_s = 0.1;      // wait after Operation Enabled before moving
    bool status_mapped = false;  // the drive reports it (0x2102 in the PDOs); else from the state
};

struct AxisConfig {
    std::string name;
    double counts_per_rad = 1.0;       // drive position units per axis radian (sign = direction)
    double offset_rad = 0.0;           // axis angle at drive position 0 (before homing)
    double vel_units_per_rad_s = 0.0;  // velocity-offset units per rad/s; 0 disables feedforward
    AxisLimits limits{};
    HomingConfig homing{};
    BrakeConfig brake{};
};

// Extends the drive's 32-bit position to 64 bits across wrap-arounds.
class PositionUnwrapper {
public:
    std::int64_t update(std::int32_t raw) noexcept {
        if (!initialized_) {
            initialized_ = true;
            accumulated_ = raw;
        } else {
            const auto delta = static_cast<std::int32_t>(static_cast<std::uint32_t>(raw) -
                                                         static_cast<std::uint32_t>(last_));
            accumulated_ += delta;
        }
        last_ = raw;
        return accumulated_;
    }

private:
    bool initialized_ = false;
    std::int32_t last_ = 0;
    std::int64_t accumulated_ = 0;
};

struct LimiterOutput {
    double pos = 0.0;
    double vel = 0.0;
    double acc = 0.0;
    bool limited = false;  // true when the request had to be modified
};

// Last line of defence between the trajectory and the drive. Enforces soft position limits
// (with a braking envelope), velocity and acceleration limits. A trajectory that respects the
// limits passes through unchanged.
class MotionLimiter {
public:
    explicit MotionLimiter(AxisLimits limits = {}) : lim_(limits) {}

    void reset(double pos) noexcept {
        p_ = pos;
        v_ = 0.0;
    }

    // Follow a target position with feedforward velocity.
    LimiterOutput track(double target_pos, double target_vel, double dt) noexcept;

    // Decelerate to rest at max acceleration and hold.
    LimiterOutput stop(double dt) noexcept;

    double position() const noexcept { return p_; }
    double velocity() const noexcept { return v_; }
    const AxisLimits& limits() const noexcept { return lim_; }

private:
    LimiterOutput finish(double v_des, double dt) noexcept;

    AxisLimits lim_;
    double p_ = 0.0;
    double v_ = 0.0;
};

}  // namespace maxmount
