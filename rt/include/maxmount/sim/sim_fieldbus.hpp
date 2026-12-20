// SPDX-License-Identifier: GPL-3.0-or-later
// Simulated CiA 402 drives and fieldbus, so the full stack runs without hardware.
#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include "maxmount/cia402/cia402.hpp"
#include "maxmount/fieldbus/fieldbus.hpp"
#include "maxmount/sim/sim_memory.hpp"
#include "maxmount/sim/sim_plant.hpp"

namespace maxmount::sim {

struct SimDriveParams {
    double kp_per_s = 400.0;               // position loop gain [1/s]
    double velocity_tau_s = 0.002;         // velocity loop time constant [s]
    int servo_substeps = 10;               // internal servo steps per bus cycle
    double quick_stop_decel = 2.0e8;       // [counts/s^2]
    double following_error_limit = 2.0e5;  // [counts]
    int boot_cycles = 5;                   // cycles spent in Not Ready To Switch On
    int fault_reaction_cycles = 10;        // minimum cycles in Fault Reaction Active
    // Motor-start search (like a Technosoft a/b start): at the first Enable Operation after
    // boot the drive stays in Switched On for search_s while it moves the axis by search_move
    // counts and back, ending search_end counts from where it started (a real search can leave
    // the axis tens of degrees away). 0 = no search.
    double search_s = 0.0;
    double search_move = 0.0;
    double search_end = 0.0;
    // A wrong commutation angle: the simple servo pushes the other way (a runaway). Either way
    // the simple model reports a torque, (velocity command - velocity) x torque_per_count_s,
    // with the sign the servo asked for.
    bool reversed_commutation = false;
    double torque_per_count_s = 0.05;
};

// Simulated homing sensors, in drive counts (load position): a flag input active on one side
// of an edge, and an encoder zero impulse (reference mark) every `index_period` counts. The
// drive's touch probes latch the exact count at an edge, as a real drive's capture does to
// within its sampling.
struct SimSensorParams {
    bool flag = false;
    double flag_edge = 0.0;     // counts
    int active_side = 1;        // +1: active above the edge (in counts)
    int input_bit = 2;          // in 0x60FD
    bool active_high = true;
    bool flag_on_lsp = false;   // the flag drives LSP (touch probe 1's input)
    double index_period = 0.0;  // counts; 0 = no reference mark
    double index_phase = 0.0;   // counts: a mark at index_phase + k x index_period
};

// A CSP-capable servo drive with a simple position/velocity loop model, or, with a plant
// (set_plant), the axis mechanics and drive servo of sim_plant.hpp.
class SimCia402Drive {
public:
    explicit SimCia402Drive(SimDriveParams params = {}, double initial_position = 0.0);
    SimCia402Drive(SimCia402Drive&&) noexcept = default;
    SimCia402Drive& operator=(SimCia402Drive&&) noexcept = default;

    void set_plant(const SimPlantParams& plant, double dt_s);
    void set_sensors(const SimSensorParams& s) noexcept { sensors_ = s; }
    // A holding brake released from Switch On after release_s (reported in 0x2102); while it
    // is applied the axis does not move.
    void set_brake(double release_s) noexcept {
        has_brake_ = true;
        brake_release_s_ = release_s;
    }
    bool brake_applied() const noexcept { return in_.brake_status != 0; }
    const SimPlant* plant() const noexcept { return plant_.get(); }
    bool request_servo(const SimServoUpdate& u) noexcept { return plant_ && plant_->request_servo(u); }

    void step(const Cia402Outputs& out, double dt_s) noexcept;
    void inject_fault(std::uint16_t error_code) noexcept;

    const Cia402Inputs& inputs() const noexcept { return in_; }
    std::uint16_t error_code() const noexcept { return error_code_; }
    cia402::State state() const noexcept { return state_; }
    double position() const noexcept { return pos_; }
    double velocity() const noexcept { return vel_; }

private:
    void enter(cia402::State s) noexcept;
    void decelerate(double dt_s) noexcept;
    void publish(std::int8_t mode) noexcept;
    void sense(double from, double to, std::uint16_t probe_function) noexcept;

    SimDriveParams p_;
    cia402::State state_ = cia402::State::NotReadyToSwitchOn;
    int state_cycles_ = 0;
    double pos_ = 0.0;
    double vel_ = 0.0;
    double prev_target_ = 0.0;
    std::uint16_t prev_controlword_ = 0;
    std::uint16_t error_code_ = 0;
    bool following_error_ = false;
    Cia402Inputs in_{};
    std::unique_ptr<SimPlant> plant_;
    SimSensorParams sensors_{};
    std::uint16_t prev_probe_ = 0;
    bool has_brake_ = false;
    double brake_release_s_ = 0.0;
    double on_s_ = 0.0;  // time in Switched On / Operation Enabled
    bool searched_ = false;      // the motor-start search ran since boot
    double search_t_ = 0.0;      // time into it
    double search_origin_ = 0.0;
    double torque_ = 0.0;        // simple model: the servo's torque command
};

class SimFieldbus final : public Fieldbus {
public:
    SimFieldbus(std::size_t drive_count, double cycle_s, SimDriveParams params = {});

    bool start() override;
    void stop() override;
    std::size_t drive_count() const override { return drives_.size(); }
    bool receive() override { return running_; }
    bool send() override;
    const Cia402Inputs& inputs(std::size_t drive) const override { return drives_[drive].inputs(); }
    Cia402Outputs& outputs(std::size_t drive) override { return outputs_[drive]; }
    FieldbusStats stats() const override { return stats_; }
    std::string_view name() const override { return "sim"; }
    // The error code (0x603F) and, for a drive with a plant, the Technosoft drive-memory
    // objects 0x2064 / 0x2065 / 0x2066 (sim_memory.hpp): writes to the servo's gains and
    // BiQuads take effect on the simulated drive. Non-RT threads.
    std::optional<std::uint32_t> read_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex,
                                          std::size_t bytes) override;
    bool write_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex, std::uint32_t value,
                   std::size_t bytes) override;

    SimCia402Drive& drive(std::size_t i) { return drives_[i]; }
    void set_plant(std::size_t i, const SimPlantParams& plant);
    void set_sensors(std::size_t i, const SimSensorParams& s) { drives_.at(i).set_sensors(s); }
    void set_brake(std::size_t i, double release_s) { drives_.at(i).set_brake(release_s); }
    // Any thread: new servo settings for drive i's plant (false: no plant, or one is pending).
    bool request_servo(std::size_t i, const SimServoUpdate& u);

private:
    double cycle_s_;
    bool running_ = false;
    std::vector<SimCia402Drive> drives_;
    std::vector<Cia402Outputs> outputs_;
    FieldbusStats stats_{};
    std::mutex mem_mu_;
    std::vector<std::unique_ptr<SimDriveMemory>> mem_;  // per drive; null without a plant
};

}  // namespace maxmount::sim
