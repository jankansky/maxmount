// SPDX-License-Identifier: GPL-3.0-or-later
// Sun keep-out zone (system.yaml sun_keepout; radius tracking.sun_min_sep_deg): a cone around
// the Sun that the telescope's optical axis must not enter. The controller checks every
// cycle, whatever moves the axes (streamed trajectory, homing, excitation), that the axes can
// still stop outside the zone: the check is on the stopping path from the new command (each
// axis decelerating at its max_acc), so a move toward the Sun is cut off where a stop just ends
// at the edge, and no position inside the zone is ever commanded. See Controller::keepout_guard.
//
// The pointing direction comes from the az and el axis angles through the alt-az kinematics
// (over the top included, see sun::axes_to_enu), in the axes' current frame. The pointing model
// (a few arcmin) is not applied. Before an axis is homed its frame is the configured one (or
// where the last homing left it), so the zone is only as right as that frame.
#pragma once

#include <cstddef>
#include <cstdint>

#include "maxmount/common/time.hpp"
#include "maxmount/core/sun.hpp"

namespace maxmount {

struct SunKeepoutConfig {
    // Off by default for the Controller (unit tests, ad-hoc tools); the system file's default is
    // on (config::SystemConfig::sun_keepout), and mount-rt passes it here.
    bool enabled = false;
    double radius = 30.0 * 3.14159265358979323846 / 180.0;  // rad
    int az_axis = -1;  // controller axis indices; -1 = no such axis
    int el_axis = -1;
    bool has_site = false;  // else motion of az and el is refused until Command SetSite
    double latitude = 0.0;   // rad, geodetic
    double longitude = 0.0;  // rad, east positive
};

enum class KeepoutState : std::uint8_t {
    Off,      // disabled in the system file: nothing is checked
    NoSite,   // the site is unknown: az and el may not be enabled or homed
    NoAxes,   // no az or no el axis: the pointing direction is unknown; the other may not move
    Active,
};

// Latched cause of the last cut-off (TelemetrySample.keepout.stop); FaultReset clears it.
enum class KeepoutStop : std::uint8_t {
    None,
    Trajectory,  // a streamed trajectory headed into the zone: cut off, axes held at its edge
    Homing,      // homing would have entered the zone: aborted (HomingResult::SunKeepout)
    Excitation,  // excitation refused or stopped near the zone
};

// One axis's commanded state, for the stopping path.
struct KeepoutAxis {
    double pos = 0.0;  // rad, without excitation
    double vel = 0.0;  // rad/s
    double acc = 1.0;  // rad/s^2, the deceleration of a stop
    double min_pos = -1e300;
    double max_pos = 1e300;
};

class SunKeepout {
public:
    // Extra clearance the check keeps beyond the radius (discrete-time stops, the Sun's motion
    // during a stop: 0.004 deg/s).
    static constexpr double kMargin = 0.1 * 3.14159265358979323846 / 180.0;
    static constexpr nanos kSunUpdate = kNsPerSec;  // the Sun moves 0.004 deg per second

    void configure(const SunKeepoutConfig& c) noexcept;
    void set_site(double latitude, double longitude) noexcept;
    // Recomputes the Sun's direction at most every kSunUpdate (always when `force`).
    void update(nanos t, bool force = false) noexcept;

    KeepoutState state() const noexcept;
    bool active() const noexcept { return state() == KeepoutState::Active; }
    // True if az/el may not be enabled or homed (enabled in the system file but not active).
    bool blocks() const noexcept { return cfg_.enabled && !active(); }
    bool is_role_axis(std::size_t i) const noexcept {
        return static_cast<int>(i) == cfg_.az_axis || static_cast<int>(i) == cfg_.el_axis;
    }
    const SunKeepoutConfig& config() const noexcept { return cfg_; }
    bool has_sun() const noexcept { return have_sun_; }
    const sun::Horizontal& sun_azel() const noexcept { return sun_; }

    // Angle from the direction of the axes (a, e) to the Sun (rad); requires has_sun().
    double separation(double a, double e) const noexcept;
    // The path the two axes take if they start a stop now (one more cycle at their speed, then
    // each decelerating at its acc): `bound` is a lower bound on its separation from the Sun,
    // `nearest` the smallest separation at its start, its end and the points sampled between. Once a
    // quick bound shows the path stays farther than `need`, that bound is returned without
    // sampling (sampled = false).
    struct StopPath {
        double bound = 0.0;
        double nearest = 0.0;
        bool sampled = false;
    };
    StopPath stop_path(const KeepoutAxis& az, const KeepoutAxis& el, double dt, double need) const noexcept;

private:
    SunKeepoutConfig cfg_{};
    bool have_sun_ = false;
    nanos next_update_ = 0;
    sun::Horizontal sun_{};
    sun::Enu sun_enu_{};
};

}  // namespace maxmount
