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

private:
    bool data_memory() const noexcept { return ((cfg_ >> 2) & 0x3) == 0x1; }
    std::uint16_t address() const noexcept { return static_cast<std::uint16_t>(cfg_ >> 16); }
    void advance() noexcept;
    void put_float(std::uint16_t addr, double v);
    double get_float(std::uint16_t addr) const;
    static bool is_servo(std::uint16_t addr) noexcept;

    std::map<std::uint16_t, std::uint16_t> words_;
    std::uint32_t cfg_ = 0x84;
    SimServoUpdate base_{};
};

}  // namespace maxmount::sim
