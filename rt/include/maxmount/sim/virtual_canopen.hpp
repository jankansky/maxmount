// SPDX-License-Identifier: GPL-3.0-or-later
// A virtual CAN bus with simulated CANopen nodes that behave like el's iPOS4808 MY-CAN-STO as
// measured on the bench (docs/design.md): expedited SDO on an object dictionary, NMT, PDOs as
// mapped, life guarding, emergencies, and interpolated position (PVT) through SimPvtDrive in
// front of a simulated CiA 402 drive. For testing the CANopen backend without hardware.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <vector>

#include "maxmount/canopen/can_port.hpp"
#include "maxmount/sim/sim_fieldbus.hpp"
#include "maxmount/sim/sim_memory.hpp"
#include "maxmount/sim/sim_pvt.hpp"

namespace maxmount::sim {

class VirtualCanBus;

class VirtualCanopenNode {
public:
    VirtualCanopenNode(std::uint8_t node, SimPvtParams pvt = {}, SimDriveParams drive = {}, double initial_position = 0);

    std::uint8_t node() const noexcept { return node_; }
    // Bus side.
    void on_frame(const canopen::CanFrame& f, nanos t);
    void step(nanos t, nanos dt);  // advance to t (dt since the last step)
    std::vector<canopen::CanFrame>& outbox() noexcept { return outbox_; }

    // Test access.
    std::optional<std::uint32_t> object(std::uint16_t index, std::uint8_t sub) const;
    void set_object(std::uint16_t index, std::uint8_t sub, std::uint32_t value) { od_[key(index, sub)] = value; }
    bool operational() const noexcept { return nmt_ == 0x05; }
    void reboot();  // power cycle: RAM settings to defaults, boot-up message
    SimCia402Drive& drive() noexcept { return drive_; }
    SimPvtDrive& pvt() noexcept { return pvt_; }
    std::uint16_t controlword() const noexcept { return cw_; }
    std::uint32_t integrity_errors() const noexcept { return integrity_errors_; }
    std::uint32_t points() const noexcept { return points_; }
    bool life_guarding_active() const noexcept { return guard_active_; }

private:
    static std::uint32_t key(std::uint16_t i, std::uint8_t s) noexcept { return static_cast<std::uint32_t>(i) << 8 | s; }
    void defaults();
    std::optional<std::uint32_t> read(std::uint16_t index, std::uint8_t sub) const;
    std::uint32_t write(std::uint16_t index, std::uint8_t sub, std::uint32_t value);  // 0 or an abort code
    void emit(std::uint32_t id, std::initializer_list<std::uint8_t> data);
    void emcy(std::uint16_t code, std::uint16_t info);
    void fault(std::uint16_t code);
    void rpdo(int k, const canopen::CanFrame& f);
    void tpdos(nanos t);

    std::uint8_t node_;
    SimPvtParams pvt_params_;
    SimDriveParams drive_params_;
    std::map<std::uint32_t, std::uint32_t> od_;
    SimCia402Drive drive_;
    SimPvtDrive pvt_;
    mutable SimDriveMemory mem_{SimServoUpdate{}};  // 0x2064 / 0x2065 / 0x2066 and the data logger
    std::uint8_t nmt_ = 0x7F;  // pre-operational
    std::uint16_t cw_ = 0;
    std::int8_t mode_ = 1;
    bool guard_toggle_ = false;
    bool guard_active_ = false;
    nanos last_guard_ = 0;
    nanos ms_acc_ = 0;  // host time towards the next 1 ms drive cycle
    std::uint32_t integrity_errors_ = 0, points_ = 0;
    struct Tpdo {
        nanos last = -1'000'000'000'000;
        std::array<std::uint8_t, 8> data{};
        std::uint8_t len = 0;
        bool sent = false;
    };
    std::array<Tpdo, 4> tpdo_{};
    cia402::State prev_state_ = cia402::State::NotReadyToSwitchOn;
    std::vector<canopen::CanFrame> outbox_;
};

// The bus: frames from the host reach the nodes, and the nodes' frames the host, after a
// random latency (USB adapter), in order. The host side's transmit queue holds at most
// `tx_queue` frames (beyond that send() reports WouldBlock, as SocketCAN's ENOBUFS).
class VirtualCanBus {
public:
    VirtualCanBus(std::function<nanos()> clock, nanos latency_min = 150'000, nanos latency_max = 1'000'000,
                  std::size_t tx_queue = 100, std::uint32_t seed = 1);
    VirtualCanopenNode& add(std::unique_ptr<VirtualCanopenNode> n);
    std::unique_ptr<canopen::CanPort> host_port();
    // Moves the bus and its nodes on to the clock's time (in 100 us steps).
    void advance();
    // Test hooks.
    void set_tx_queue(std::size_t n) noexcept { tx_queue_ = n; }
    void cut(bool cut) noexcept { cut_ = cut; }  // nothing gets through (adapter unplugged)
    std::uint64_t host_frames_sent() const noexcept { return host_sent_; }

private:
    friend class VirtualHostPort;
    struct Timed {
        nanos at;
        canopen::CanFrame f;
    };
    nanos latency() noexcept;
    canopen::SendResult host_send(const canopen::CanFrame& f);
    bool host_recv(canopen::CanFrame& f, nanos& t);

    std::function<nanos()> clock_;
    nanos lat_min_, lat_max_;
    std::size_t tx_queue_;
    std::uint64_t rng_;
    std::vector<std::unique_ptr<VirtualCanopenNode>> nodes_;
    std::deque<Timed> to_nodes_, to_host_;
    nanos last_to_nodes_ = 0, last_to_host_ = 0;
    nanos now_ = -1;
    bool cut_ = false;
    std::uint64_t host_sent_ = 0;
};

}  // namespace maxmount::sim
