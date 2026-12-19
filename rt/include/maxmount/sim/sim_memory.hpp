// SPDX-License-Identifier: GPL-3.0-or-later
// The Technosoft iPOS drive-memory objects for the simulated drive, so the tuning service's
// filter and gain access (svc drivemem.py) runs against the simulator:
//   0x2064  read/write configuration register: address (bits 31..16), no auto-increment
//           (bit 7), memory type (bits 3..2: 01 = data memory; the simulator has no other),
//           32-bit access (bit 0); default 0x84
//   0x2065  write the data at that address (16 or 32 bits; 32: low word at the address)
//   0x2066  read the data at that address
// (iPOS CoE Programming manual P091.064, 16.2). The data memory holds the variables at the
// addresses of the archived F514I setups (hardware/easymotion/can-f514i parameters.cfg),
// listed in config/drives/sim_cia402.yaml memory:
//   KPP 0x025E, KIP 0x0260, KPS 0x0267, KIS 0x0269   gains (16-bit; 0x4000 = the simulated
//                                                     servo's configured gain)
//   IQREF_BQ_INI 0x080D                                number of active BiQuads
//   0xBF00 + 0xC k: A1 A2 B0 B1 B2                     BiQuad k (float32, a0 = 1)
// Other addresses read 0 and keep what is written.
//
// Also the drive's data logger, as decoded from EasyMotion (hardware/commissioning.md, "The
// drive's data logger"): writing LOG_PTR (0x0365) = B + source with a header at B starts it;
// every position-loop period (step()) it takes one sample of the listed words every
// [B+2] periods at [B+3] onwards, counting [B+0] down to 0. Both sources sample at the
// position-loop rate here (on the drive, source 1 is the 1 kHz position loop and source 2 the
// 10 kHz current loop). step() also keeps ATIME (0x02C0, periods since start), APOS
// (0x0228), TPOS (0x02B2) and IQREF (0x022F, the drive's torque in its units) current.
#pragma once

#include <cstdint>
#include <map>
#include <optional>

#include "maxmount/sim/sim_plant.hpp"

namespace maxmount::sim {

class SimDriveMemory {
public:
    static constexpr std::uint16_t kKPP = 0x025E, kKIP = 0x0260, kKPS = 0x0267, kKIS = 0x0269;
    static constexpr std::uint16_t kBqCount = 0x080D, kBqBase = 0xBF00, kBqStride = 0x0C;
    static constexpr std::int16_t kGainUnit = 0x4000;
    static constexpr std::uint16_t kLogPtr = 0x0365, kAtime = 0x02C0, kApos = 0x0228, kTpos = 0x02B2, kIqref = 0x022F;

    explicit SimDriveMemory(const SimServoUpdate& base);

    // New baseline (a SimServo command): gains back to kGainUnit, the filters from it.
    void rebase(const SimServoUpdate& base);

    std::optional<std::uint32_t> read_sdo(std::uint16_t index, std::uint8_t subindex, std::size_t bytes);
    // changed: the write touched a servo variable (gains, filter count or coefficients).
    bool write_sdo(std::uint16_t index, std::uint8_t subindex, std::uint32_t value, std::size_t bytes,
                   bool& changed);

    // The servo settings the memory image describes.
    SimServoUpdate servo() const;

    std::uint16_t word(std::uint16_t addr) const;

    // One position-loop period (1 ms): the variables above, then the logger.
    void step(std::int32_t apos, std::int32_t tpos, std::int16_t iqref);

private:
    bool data_memory() const noexcept { return ((cfg_ >> 2) & 0x3) == 0x1; }
    std::uint16_t address() const noexcept { return static_cast<std::uint16_t>(cfg_ >> 16); }
    void advance() noexcept;
    void put_float(std::uint16_t addr, double v);
    double get_float(std::uint16_t addr) const;
    static bool is_servo(std::uint16_t addr) noexcept;

    void put32(std::uint16_t addr, std::uint32_t v);
    void arm_logger();

    std::map<std::uint16_t, std::uint16_t> words_;
    std::uint32_t atime_ = 0;
    std::uint16_t log_ptr_ = 0;   // LOG_PTR as last armed
    std::uint16_t log_wp_ = 0;    // where the next sample goes
    std::uint16_t log_sub_ = 0;   // periods since the last sample
    std::uint32_t cfg_ = 0x84;
    SimServoUpdate base_{};
};

}  // namespace maxmount::sim
