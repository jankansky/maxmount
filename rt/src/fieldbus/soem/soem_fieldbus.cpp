// SPDX-License-Identifier: GPL-3.0-or-later
// SOEM 2.x backend. Start-up sequence:
//   ecx_init -> ecx_config_init (scan) -> identity checks -> ecx_configdc
//   -> ecx_config_map_group, which calls our PRE-OP->SAFE-OP hook per drive (startup SDOs,
//      PDO mapping, DC SYNC0) and then requests SAFE-OP
//   -> check process-image sizes against the descriptors -> OP
// Cyclic: receive() reads the frame sent by the previous send(); DC time from that frame
// drives a PI loop that phase-locks the host cycle to SYNC0.
#include "maxmount/fieldbus/soem_fieldbus.hpp"

#include <array>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>

extern "C" {
#include "soem/soem.h"
}

namespace maxmount {

namespace {
constexpr std::size_t kIoMapSize = 4096;

// Reads a one-line sysfs attribute; empty if unavailable.
std::string read_sysfs(const std::string& path) {
    std::string out;
    if (std::FILE* f = std::fopen(path.c_str(), "r")) {
        char buf[64];
        if (std::fgets(buf, sizeof(buf), f)) out = buf;
        std::fclose(f);
    }
    while (!out.empty() && (out.back() == '\n' || out.back() == ' ')) out.pop_back();
    return out;
}

// Empty if the interface is up with a carrier; otherwise a description of what is wrong.
std::string check_link(const std::string& ifname) {
    const std::string base = "/sys/class/net/" + ifname + "/";
    const std::string flags = read_sysfs(base + "flags");
    if (flags.empty()) return "network interface " + ifname + " does not exist";
    if ((std::strtoul(flags.c_str(), nullptr, 16) & 0x1) == 0) {  // IFF_UP
        return "network interface " + ifname + " is down; bring it up with: sudo ip link set " +
               ifname + " up";
    }
    if (read_sysfs(base + "carrier") != "1") {
        return "no link on " + ifname + ": check the cable to the first drive's EtherCAT IN port";
    }
    return {};
}

std::string hex32(std::uint32_t v) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "0x%08" PRIX32, v);
    return buf;
}
}  // namespace

struct SoemFieldbus::Impl {
    std::mutex sdo_mu;  // service SDOs come from more than one non-RT thread
    explicit Impl(SoemConfig c) : cfg(std::move(c)) {
        for (const auto& d : cfg.drives) codecs.emplace_back(d.descriptor);
        inputs.resize(cfg.drives.size());
        outputs.resize(cfg.drives.size());
    }

    SoemConfig cfg;
    ecx_contextt ctx{};
    alignas(8) std::array<std::uint8_t, kIoMapSize> iomap{};
    std::vector<PdoCodec> codecs;
    std::vector<Cia402Inputs> inputs;
    std::vector<Cia402Outputs> outputs;
    FieldbusStats stats{};
    bool opened = false;
    bool frame_pending = false;
    std::int64_t dc_integral = 0;
    nanos correction = 0;
    std::string error;

    std::uint16_t slave_of(std::size_t drive) const {
        return static_cast<std::uint16_t>(cfg.drives[drive].bus_position + 1);  // SOEM is 1-based
    }

    const SoemDriveConfig* drive_at_slave(std::uint16_t slave) const {
        for (const auto& d : cfg.drives) {
            if (d.bus_position + 1 == slave) return &d;
        }
        return nullptr;
    }

    bool sdo_write(std::uint16_t slave, const SdoWrite& w) {
        std::uint8_t buf[4] = {};
        const auto size = static_cast<int>(size_of(w.type));
        write_le(buf, static_cast<std::uint64_t>(w.value), static_cast<std::size_t>(size));
        const int wkc = ecx_SDOwrite(&ctx, slave, w.index, w.subindex, FALSE, size, buf, EC_TIMEOUTRXM);
        if (wkc <= 0) {
            char msg[96];
            std::snprintf(msg, sizeof(msg), "slave %u: SDO write 0x%04X:%02X = 0x%llX failed", slave,
                          w.index, w.subindex, static_cast<unsigned long long>(w.value));
            error += msg;
            // The drive's SDO abort code says why (e.g. "object cannot be mapped to the PDO").
            if (ecx_iserror(&ctx)) {
                std::string why = ecx_elist2string(&ctx);
                while (!why.empty() && (why.back() == '\n' || why.back() == ' ')) why.pop_back();
                error += ": " + why;
            }
            error += "; ";
            return false;
        }
        return true;
    }

    // Runs inside ecx_config_map_group, before the slave is requested to SAFE-OP.
    void configure_slave(std::uint16_t slave) {
        const SoemDriveConfig* d = drive_at_slave(slave);
        if (!d) return;
        for (const auto& w : d->descriptor.startup_sdo) {
            if (!sdo_write(slave, w)) return;
        }
        for (const auto& w : pdo_mapping_sdos(d->descriptor)) {
            if (!sdo_write(slave, w)) return;
        }
        if (d->descriptor.distributed_clocks) {
            ecx_dcsync0(&ctx, slave, TRUE, static_cast<uint32>(cfg.cycle),
                        static_cast<int32>(cfg.sync0_shift));
        }
    }

    static int po2so_hook(ecx_contextt* context, uint16 slave) {
        static_cast<Impl*>(context->userdata)->configure_slave(slave);
        return 1;
    }

    void roundtrip() {
        ecx_send_processdata(&ctx);
        ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
    }

    void describe_states() {
        ecx_readstate(&ctx);
        for (int i = 1; i <= ctx.slavecount; ++i) {
            const ec_slavet& s = ctx.slavelist[i];
            char msg[160];
            std::snprintf(msg, sizeof(msg), "slave %d (%s): state 0x%02X AL 0x%04X %s; ", i, s.name,
                          s.state, s.ALstatuscode, ec_ALstatuscode2string(s.ALstatuscode));
            error += msg;
        }
    }

    // PI loop from SOEM's ec_sample: keep frame transmission master_sync_offset after SYNC0.
    void dc_sync(std::int64_t reftime) {
        const std::int64_t cycle = cfg.cycle;
        std::int64_t delta = (reftime - cfg.master_sync_offset) % cycle;
        if (delta > cycle / 2) delta -= cycle;
        const std::int64_t err = -delta;
        dc_integral += err;
        correction = static_cast<nanos>(static_cast<double>(err) * 0.01 +
                                        static_cast<double>(dc_integral) * 0.00002);
    }

    bool start() {
        error.clear();
        for (std::size_t i = 0; i < cfg.drives.size(); ++i) {
            if (const std::string e = validate(cfg.drives[i].descriptor); !e.empty()) {
                error = "drive " + std::to_string(i) + ": " + e;
                return false;
            }
            if (codecs[i].output_size() == 0 || codecs[i].input_size() == 0) {
                error = "drive " + std::to_string(i) + ": descriptor maps no process data";
                return false;
            }
        }

        // SOEM opens a raw socket on a down interface without complaint and then finds no
        // slaves, so check the link first. An interface excluded from NetworkManager is not
        // brought up at boot (see deploy/README.md).
        if (const std::string e = check_link(cfg.interface); !e.empty()) {
            error = e;
            return false;
        }

        std::memset(&ctx, 0, sizeof(ctx));  // large C struct: avoid a stack temporary
        ctx.userdata = this;
        if (!ecx_init(&ctx, cfg.interface.c_str())) {
            // SOEM opens a raw socket (CAP_NET_RAW) and sets promiscuous mode (CAP_NET_ADMIN).
            error = "cannot open " + cfg.interface +
                    " (needs root, or CAP_NET_RAW and CAP_NET_ADMIN: sudo setcap "
                    "cap_net_raw,cap_net_admin,cap_sys_nice,cap_ipc_lock+ep mount-rt)";
            return false;
        }
        opened = true;

        if (ecx_config_init(&ctx) <= 0) {
            error = "no EtherCAT slaves found on " + cfg.interface;
            return false;
        }

        bool any_dc = false;
        for (std::size_t i = 0; i < cfg.drives.size(); ++i) {
            const std::uint16_t slave = slave_of(i);
            if (slave > ctx.slavecount) {
                error = "drive " + std::to_string(i) + ": bus position " +
                        std::to_string(cfg.drives[i].bus_position) + " but only " +
                        std::to_string(ctx.slavecount) + " slaves found";
                return false;
            }
            ec_slavet& s = ctx.slavelist[slave];
            const DriveDescriptor& d = cfg.drives[i].descriptor;
            if (d.vendor_id && *d.vendor_id != s.eep_man) {
                error = "slave " + std::to_string(slave) + " (" + s.name + "): vendor id " +
                        hex32(s.eep_man) + " does not match descriptor " + hex32(*d.vendor_id);
                return false;
            }
            if (d.product_code && *d.product_code != s.eep_id) {
                error = "slave " + std::to_string(slave) + " (" + s.name + "): product code " +
                        hex32(s.eep_id) + " does not match descriptor " + hex32(*d.product_code);
                return false;
            }
            s.PO2SOconfig = &Impl::po2so_hook;
            any_dc = any_dc || d.distributed_clocks;
        }

        if (any_dc && !ecx_configdc(&ctx)) {
            error = "distributed clocks requested but no DC-capable slave found";
            return false;
        }

        ecx_config_map_group(&ctx, iomap.data(), 0);
        const ec_groupt& grp = ctx.grouplist[0];
        if (grp.Obytes + grp.Ibytes > kIoMapSize) {
            error = "process image exceeds the I/O map";
            return false;
        }
        if (!error.empty()) return false;  // an SDO write in the hook failed

        for (std::size_t i = 0; i < cfg.drives.size(); ++i) {
            const ec_slavet& s = ctx.slavelist[slave_of(i)];
            if (s.Obytes != codecs[i].output_size() || s.Ibytes != codecs[i].input_size()) {
                error = "slave " + std::to_string(slave_of(i)) + ": process image is " +
                        std::to_string(s.Obytes) + " out / " + std::to_string(s.Ibytes) +
                        " in bytes, descriptor maps " + std::to_string(codecs[i].output_size()) +
                        " / " + std::to_string(codecs[i].input_size());
                return false;
            }
        }

        if (ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4) != EC_STATE_SAFE_OP) {
            error = "not all slaves reached SAFE-OP: ";
            describe_states();
            return false;
        }
        stats.expected_working_counter = grp.outputsWKC * 2 + grp.inputsWKC;

        // Outputs are all zero here: controlword 0 keeps every drive disabled.
        for (std::size_t i = 0; i < cfg.drives.size(); ++i) {
            outputs[i] = Cia402Outputs{};
            codecs[i].encode(outputs[i], ctx.slavelist[slave_of(i)].outputs);
        }
        roundtrip();

        ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
        ecx_writestate(&ctx, 0);
        for (int attempt = 0; attempt < 200; ++attempt) {
            roundtrip();
            if (ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, 10'000) == EC_STATE_OPERATIONAL) {
                frame_pending = false;
                return true;
            }
        }
        error = "not all slaves reached OP: ";
        describe_states();
        return false;
    }

    void stop() {
        if (!opened) return;
        ctx.slavelist[0].state = EC_STATE_INIT;
        ecx_writestate(&ctx, 0);
        ecx_close(&ctx);
        opened = false;
        frame_pending = false;
    }

    bool receive() {
        if (!frame_pending) return false;
        frame_pending = false;
        const int wkc = ecx_receive_processdata(&ctx, cfg.receive_timeout_us);
        stats.last_working_counter = wkc;
        if (wkc <= 0) {
            ++stats.lost_frames;
            return false;
        }
        for (std::size_t i = 0; i < codecs.size(); ++i) {
            codecs[i].decode(ctx.slavelist[slave_of(i)].inputs, inputs[i]);
        }
        if (ctx.slavelist[0].hasdc) dc_sync(ctx.DCtime);
        if (wkc < stats.expected_working_counter) {
            ++stats.working_counter_errors;
            return false;
        }
        return true;
    }

    bool send() {
        if (!opened) return false;
        for (std::size_t i = 0; i < codecs.size(); ++i) {
            codecs[i].encode(outputs[i], ctx.slavelist[slave_of(i)].outputs);
        }
        ecx_send_processdata(&ctx);
        frame_pending = true;
        ++stats.cycles;
        return true;
    }
};

SoemFieldbus::SoemFieldbus(SoemConfig cfg) : impl_(std::make_unique<Impl>(std::move(cfg))) {}
SoemFieldbus::~SoemFieldbus() { impl_->stop(); }

bool SoemFieldbus::start() { return impl_->start(); }
void SoemFieldbus::stop() { impl_->stop(); }
std::size_t SoemFieldbus::drive_count() const { return impl_->cfg.drives.size(); }
bool SoemFieldbus::receive() { return impl_->receive(); }
bool SoemFieldbus::send() { return impl_->send(); }
const Cia402Inputs& SoemFieldbus::inputs(std::size_t drive) const { return impl_->inputs[drive]; }
Cia402Outputs& SoemFieldbus::outputs(std::size_t drive) { return impl_->outputs[drive]; }
FieldbusStats SoemFieldbus::stats() const { return impl_->stats; }
nanos SoemFieldbus::cycle_correction_ns() const { return impl_->correction; }

// SOEM keeps mailbox and process-data frames apart (separate buffer indexes under a mutex),
// so a non-RT thread may read SDOs while the RT thread exchanges process data, as in SOEM's
// own samples.
std::optional<std::uint32_t> SoemFieldbus::read_sdo(std::size_t drive, std::uint16_t index,
                                                    std::uint8_t subindex, std::size_t bytes) {
    if (!impl_->opened || drive >= impl_->cfg.drives.size() || (bytes != 1 && bytes != 2 && bytes != 4)) {
        return std::nullopt;
    }
    std::uint8_t buf[4] = {};
    int size = static_cast<int>(bytes);
    std::lock_guard lock(impl_->sdo_mu);
    const int wkc = ecx_SDOread(&impl_->ctx, impl_->slave_of(drive), index, subindex, FALSE, &size, buf,
                                EC_TIMEOUTRXM);
    if (wkc <= 0 || size <= 0 || size > 4) return std::nullopt;
    std::uint32_t v = 0;
    for (int i = 0; i < size; ++i) v |= static_cast<std::uint32_t>(buf[i]) << (8 * i);
    return v;
}
bool SoemFieldbus::write_sdo(std::size_t drive, std::uint16_t index, std::uint8_t subindex, std::uint32_t value,
                             std::size_t bytes) {
    if (!impl_->opened || drive >= impl_->cfg.drives.size() || (bytes != 1 && bytes != 2 && bytes != 4)) {
        return false;
    }
    std::uint8_t buf[4] = {};
    write_le(buf, value, bytes);
    std::lock_guard lock(impl_->sdo_mu);
    const int wkc = ecx_SDOwrite(&impl_->ctx, impl_->slave_of(drive), index, subindex, FALSE, static_cast<int>(bytes),
                                 buf, EC_TIMEOUTRXM);
    return wkc > 0;
}
const std::string& SoemFieldbus::last_error() const { return impl_->error; }

// As SOEM's ecatcheck: a slave that left OP (e.g. a drive dropping to SAFE-OP + ERROR with a
// sync error just after power-up) keeps answering the process-data frame with its inputs but
// ignores the outputs, so the working counter stays below the expected one.
std::string SoemFieldbus::supervise() {
    Impl& m = *impl_;
    if (!m.opened) return {};
    std::lock_guard lock(m.sdo_mu);
    ecx_readstate(&m.ctx);
    std::string out;
    for (int i = 1; i <= m.ctx.slavecount; ++i) {
        ec_slavet& s = m.ctx.slavelist[i];
        if (s.state == EC_STATE_OPERATIONAL) continue;
        char msg[200];
        std::snprintf(msg, sizeof(msg), "slave %d (%s) in state 0x%02X, AL status 0x%04X (%s): ", i, s.name, s.state,
                      s.ALstatuscode, ec_ALstatuscode2string(s.ALstatuscode));
        out += msg;
        if (s.state == EC_STATE_SAFE_OP + EC_STATE_ERROR) {
            s.state = EC_STATE_SAFE_OP + EC_STATE_ACK;
            ecx_writestate(&m.ctx, static_cast<uint16>(i));
            out += "acknowledged the error; ";
        } else if (s.state == EC_STATE_SAFE_OP) {
            s.state = EC_STATE_OPERATIONAL;
            ecx_writestate(&m.ctx, static_cast<uint16>(i));
            out += "requested OP; ";
        } else {
            out += "not recoverable here (restart mount-rt); ";
        }
    }
    return out;
}

}  // namespace maxmount
