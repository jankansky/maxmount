// SPDX-License-Identifier: GPL-3.0-or-later
// CANopen backend for Technosoft iPOS drives in interpolated position mode (PVT), over
// SocketCAN. The Controller's time-tagged commands become PVT points (PvtStreamer); the drive
// interpolates them on its own clock. See docs/design.md, "CANopen backend with drive-side PVT".
//
// Threads: start() and stop() run before and after the real-time loop. receive() and send()
// are the real-time thread's: they never block (non-blocking socket, drain what is queued).
// read_sdo(), write_sdo() and supervise() may run on another thread meanwhile: SDO jobs are
// posted to a per-node channel that the real-time thread moves along.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "maxmount/canopen/can_port.hpp"
#include "maxmount/canopen/pvt_streamer.hpp"
#include "maxmount/canopen/sdo.hpp"
#include "maxmount/fieldbus/fieldbus.hpp"

namespace maxmount::canopen {

// An object value the drive must hold before mount-rt will run it, e.g. the gains stored in
// its EEPROM (mount-rt does not write gains).
struct SdoExpect {
    std::uint16_t index = 0;
    std::uint8_t subindex = 0;
    std::uint8_t size = 2;
    std::uint32_t value = 0;
    std::string name;
};

struct SdoSetting {
    std::uint16_t index = 0;
    std::uint8_t subindex = 0;
    std::uint8_t size = 2;
    std::uint32_t value = 0;
};

struct CanopenDriveConfig {
    std::string name;  // for messages
    std::uint8_t node = 1;
    std::uint16_t quick_stop_option = 6;   // 0x605A: 6 = ramp, then hold powered (verified on el)
    std::uint16_t comm_loss_option = 1;    // 0x6007: 1 = fault (verified on el)
    std::uint16_t guard_time_ms = 100;     // 0x100C; 0 = no life guarding
    std::uint8_t life_time_factor = 3;     // 0x100D
    // TPDO inhibit times (100 us units) and event timers (ms).
    std::uint16_t status_inhibit = 10, status_event_ms = 100;   // TPDO1: 0x6041, 0x2072
    std::uint16_t position_inhibit = 50, position_event_ms = 20; // TPDO2: 0x6064, 0x60F4
    std::uint16_t demand_inhibit = 100, demand_event_ms = 50;    // TPDO3: 0x6062, 0x1013
    std::uint16_t torque_inhibit = 100, torque_event_ms = 50;    // TPDO4: 0x606C, 0x6077
    std::vector<SdoSetting> settings;  // more start-up writes (following-error window, limits, ...)
    std::vector<SdoExpect> expect;     // checked at start; a mismatch refuses the start
};

struct CanopenConfig {
    std::string interface = "can0";
    std::vector<CanopenDriveConfig> drives;
    PvtStreamParams stream{};
    nanos guard_period_ns = 50'000'000;     // node-guard requests (life guarding on the drive)
    nanos controlword_refresh_ns = 100'000'000;
    nanos silent_after_ns = 300'000'000;    // no frame from a drive this long: treated as lost
    nanos quick_stop_hold_ns = 1'000'000'000;  // after a failed stream: quick stop, then power off
    nanos sdo_timeout_ns = 100'000'000;
    // The host clock (CLOCK_MONOTONIC by default; tests substitute their own). The Controller's
    // time is this plus set_time_offset().
    std::function<nanos()> clock;
};

struct CanopenStats {
    std::uint64_t rx_frames = 0;
    std::uint64_t tx_frames = 0;
    std::uint64_t tx_retries = 0;    // the transmit queue was full; sent on a later cycle
    std::uint64_t tx_errors = 0;
    std::uint64_t emergencies = 0;
    std::uint64_t guard_replies = 0;
    std::uint64_t sdo_timeouts = 0;
};

class CanopenFieldbus final : public Fieldbus {
public:
    // Error codes reported in Cia402Inputs::error_code while mount-rt holds a drive in Fault.
    static constexpr std::uint16_t kStreamFault = 0xFF01;    // the PVT stream failed (see failure())
    static constexpr std::uint16_t kDriveRestarted = 0xFF02; // boot-up seen: its RAM settings are gone
    static constexpr std::uint16_t kDriveSilent = 0xFF03;    // no frame from it for silent_after_ns

    // Without a port, start() opens SocketCAN on cfg.interface.
    explicit CanopenFieldbus(CanopenConfig cfg, std::unique_ptr<CanPort> port = nullptr);
    ~CanopenFieldbus() override;

    bool start() override;
    void stop() override;
    std::size_t drive_count() const override { return drives_.size(); }
    bool receive() override;
    bool send() override;
    const Cia402Inputs& inputs(std::size_t d) const override;
    Cia402Outputs& outputs(std::size_t d) override;
    FieldbusStats stats() const override;
    DriveCaps caps(std::size_t d) const override;
    std::string_view name() const override { return "canopen"; }
    std::optional<std::uint32_t> read_sdo(std::size_t d, std::uint16_t index, std::uint8_t subindex,
                                          std::size_t bytes) override;
    bool write_sdo(std::size_t d, std::uint16_t index, std::uint8_t subindex, std::uint32_t value,
                   std::size_t bytes) override;
    std::string supervise() override;

    // Controller time = host clock + offset (mount-rt: its CLOCK_MONOTONIC -> UTC offset).
    void set_time_offset(nanos offset) noexcept { offset_ = offset; }
    const std::string& last_error() const { return error_; }
    CanopenStats can_stats() const noexcept { return can_stats_; }
    const PvtStreamer& streamer(std::size_t d) const;
    std::uint16_t pvt_status(std::size_t d) const;

    struct Drive;

private:
    nanos host_now() const { return cfg_.clock(); }
    // Synchronous SDO for start()/stop() (no real-time thread) or from another thread while
    // it runs; false with error_ set on failure.
    bool sdo_sync(Drive& d, const SdoJob& j, SdoResult& r);
    bool sdo_write(Drive& d, std::uint16_t index, std::uint8_t sub, std::uint32_t value, std::uint8_t size);
    std::optional<std::uint32_t> sdo_read(Drive& d, std::uint16_t index, std::uint8_t sub);
    bool setup_drive(Drive& d);
    bool map_pdo(Drive& d, std::uint16_t comm, std::uint16_t map, std::uint32_t cob, bool tx,
                 const std::vector<std::uint32_t>& entries, std::uint16_t inhibit, std::uint16_t event_ms);
    void pump();  // without the real-time thread: what receive()+send() do for the bus
    void handle(const CanFrame& f, nanos t);
    void tx(const CanFrame& f);
    void flush();
    void nmt(std::uint8_t command, std::uint8_t node);
    void request_nmt(Drive& d, std::uint8_t command);  // via the real-time thread while it runs

    CanopenConfig cfg_;
    std::unique_ptr<CanPort> port_;
    std::vector<std::unique_ptr<Drive>> drives_;
    std::vector<CanFrame> txq_;  // frames refused by a full transmit queue, in order
    std::atomic<bool> rt_active_{false};
    std::mutex sdo_mutex_;  // serialises non-real-time SDO callers
    nanos offset_ = 0;
    FieldbusStats stats_{};
    CanopenStats can_stats_{};
    std::string error_;
};

}  // namespace maxmount::canopen
