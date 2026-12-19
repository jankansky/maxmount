// SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>

#include <algorithm>

#include <array>
#include <stdexcept>

#include "maxmount/config/drive_descriptor_yaml.hpp"
#include "maxmount/fieldbus/drive_descriptor.hpp"

using namespace maxmount;

namespace {

DriveDescriptor csp_descriptor() {
    DriveDescriptor d;
    d.rx_pdo = {{0x6040, 0, DataType::U16, PdoField::Controlword},
                {0x6060, 0, DataType::I8, PdoField::Mode},
                {0x607A, 0, DataType::I32, PdoField::TargetPosition},
                {0x60B1, 0, DataType::I32, PdoField::VelocityOffset}};
    d.tx_pdo = {{0x6041, 0, DataType::U16, PdoField::Statusword},
                {0x6064, 0, DataType::I32, PdoField::PositionActual},
                {0x2000, 0, DataType::U8, PdoField::None},  // vendor object, ignored by core
                {0x603F, 0, DataType::U16, PdoField::ErrorCode}};
    return d;
}

}  // namespace

TEST(PdoCodec, LayoutAndLittleEndianEncoding) {
    const PdoCodec codec(csp_descriptor());
    EXPECT_EQ(codec.output_size(), 2u + 1 + 4 + 4);
    EXPECT_EQ(codec.input_size(), 2u + 4 + 1 + 2);

    Cia402Outputs out;
    out.controlword = 0x000F;
    out.mode = 8;
    out.target_position = -2;            // 0xFFFFFFFE
    out.velocity_offset = 0x01020304;
    std::array<std::uint8_t, 11> buf{};
    codec.encode(out, buf.data());
    const std::array<std::uint8_t, 11> expected = {0x0F, 0x00, 0x08, 0xFE, 0xFF, 0xFF, 0xFF,
                                                   0x04, 0x03, 0x02, 0x01};
    EXPECT_EQ(buf, expected);
}

TEST(PdoCodec, DecodesSignedAndSkipsUnmapped) {
    const PdoCodec codec(csp_descriptor());
    const std::array<std::uint8_t, 9> buf = {0x37, 0x02, 0x00, 0x00, 0x00, 0x80, 0xAA, 0x11, 0x86};
    Cia402Inputs in;
    codec.decode(buf.data(), in);
    EXPECT_EQ(in.statusword, 0x0237);
    EXPECT_EQ(in.position_actual, INT32_MIN);
    EXPECT_EQ(in.error_code, 0x8611);
}

TEST(DriveDescriptor, PdoMappingSdoSequence) {
    const auto w = pdo_mapping_sdos(csp_descriptor());
    // rx: 2 disables + 4 entries + count + assign + enable = 9; tx likewise = 9
    ASSERT_EQ(w.size(), 18u);
    EXPECT_EQ(w[0].index, 0x1C12);
    EXPECT_EQ(w[0].value, 0);
    EXPECT_EQ(w[2].index, 0x1600);
    EXPECT_EQ(w[2].subindex, 1);
    EXPECT_EQ(w[2].type, DataType::U32);
    EXPECT_EQ(w[2].value, 0x60400010);  // 0x6040:00, 16 bits
    EXPECT_EQ(w[4].value, 0x607A0020);  // 0x607A:00, 32 bits
    EXPECT_EQ(w[6].index, 0x1600);
    EXPECT_EQ(w[6].value, 4);           // entry count
    EXPECT_EQ(w[7].index, 0x1C12);
    EXPECT_EQ(w[7].value, 0x1600);
    EXPECT_EQ(w[9].index, 0x1C13);
    EXPECT_EQ(w[13].value, 0x20000008);  // padding entry still mapped
}

TEST(DriveDescriptor, ValidationCatchesMistakes) {
    auto d = csp_descriptor();
    EXPECT_EQ(validate(d), "");

    auto missing = d;
    missing.rx_pdo.erase(missing.rx_pdo.begin());  // no controlword
    EXPECT_NE(validate(missing), "");

    auto wrong_dir = d;
    wrong_dir.tx_pdo.push_back({0x607A, 0, DataType::I32, PdoField::TargetPosition});
    EXPECT_NE(validate(wrong_dir).find("0x607A"), std::string::npos);
}

TEST(DriveDescriptorYaml, ParsesHexAndFields) {
    const auto d = config::parse_drive_descriptor(R"(
vendor: Example
profile: cia402
identity: {vendor_id: 0x000001A3, product_code: null}
pdo_mapping: {configure: true, rx_index: 0x1601}
rx_pdo:
  - {index: 0x6040, type: u16, field: controlword}
  - {index: 0x607A, sub: 0, type: i32, field: target_position}
tx_pdo:
  - {index: 0x6041, type: u16, field: statusword}
  - {index: 0x6064, type: i32, field: position_actual}
startup_sdo:
  - {index: 0x60C2, sub: 1, type: u8, value: 1}
)");
    EXPECT_EQ(d.vendor, "Example");
    ASSERT_TRUE(d.vendor_id.has_value());
    EXPECT_EQ(*d.vendor_id, 0x1A3u);
    EXPECT_FALSE(d.product_code.has_value());
    EXPECT_EQ(d.rx_mapping_index, 0x1601);
    ASSERT_EQ(d.rx_pdo.size(), 2u);
    EXPECT_EQ(d.rx_pdo[1].index, 0x607A);
    EXPECT_EQ(d.rx_pdo[1].field, PdoField::TargetPosition);
    ASSERT_EQ(d.startup_sdo.size(), 1u);
    EXPECT_EQ(d.startup_sdo[0].index, 0x60C2);
}

TEST(DriveDescriptorYaml, RejectsBadInput) {
    EXPECT_THROW(config::parse_drive_descriptor("rx_pdo: [{index: 0x6040, type: u17, field: controlword}]"),
                 std::runtime_error);
    EXPECT_THROW(config::parse_drive_descriptor("rx_pdo: [{index: 0x16040, type: u16, field: controlword}]"),
                 std::runtime_error);
    EXPECT_THROW(config::parse_drive_descriptor("rx_pdo: [{index: 0x6040, type: u16, field: speed}]"),
                 std::runtime_error);
}

TEST(DriveDescriptorYaml, RepositoryDescriptorsLoad) {
    const auto ipos = config::load_drive_descriptor(MAXMOUNT_CONFIG_DIR "/drives/technosoft_ipos4808_bx_cat.yaml");
    EXPECT_EQ(ipos.rx_pdo.size(), 4u);  // with the touch probe function
    EXPECT_EQ(ipos.tx_pdo.size(), 11u);  // touch probe status and positions, brake status
    // The drive has four TxPDOs: the inputs must split into at most four 64-bit PDOs.
    EXPECT_LE(split_pdos(ipos.tx_pdo, ipos.max_pdo_bits, ipos.max_pdo_entries).size(), 4u);
    const auto dual = config::load_drive_descriptor(MAXMOUNT_CONFIG_DIR "/drives/technosoft_ipos4808_bx_cat_dual.yaml");
    EXPECT_LE(split_pdos(dual.tx_pdo, dual.max_pdo_bits, dual.max_pdo_entries).size(), 4u);
    EXPECT_EQ(ipos.startup_sdo.size(), 2u);
    EXPECT_EQ(ipos.vendor_id, 0x000001A3u);  // read from the drive with slaveinfo
    EXPECT_EQ(ipos.product_code, 0x019F418Du);
    EXPECT_EQ(PdoCodec(ipos).output_size(), 9u);
    EXPECT_EQ(PdoCodec(ipos).input_size(), 32u);
    ASSERT_TRUE(ipos.error_register.has_value());
    EXPECT_EQ(ipos.error_register->index, 0x2000);
    EXPECT_EQ(ipos.error_register->size, 2u);
    EXPECT_EQ(ipos.error_register->decode, "technosoft_mer");

    const auto sim = config::load_drive_descriptor(MAXMOUNT_CONFIG_DIR "/drives/sim_cia402.yaml");
    EXPECT_FALSE(sim.configure_pdo_mapping);
    EXPECT_FALSE(sim.error_register.has_value());
    EXPECT_THROW(config::parse_drive_descriptor("diagnostics: {error_register: {index: 0x2000, size: 5}}"),
                 std::runtime_error);
}

TEST(PdoCodec, DecodesFollowingErrorAndDigitalInputs) {
    const auto d = config::parse_drive_descriptor(R"(
rx_pdo:
  - {index: 0x6040, type: u16, field: controlword}
  - {index: 0x607A, type: i32, field: target_position}
tx_pdo:
  - {index: 0x6041, type: u16, field: statusword}
  - {index: 0x6064, type: i32, field: position_actual}
  - {index: 0x60F4, type: i32, field: following_error}
  - {index: 0x60FD, type: u32, field: digital_inputs}
)");
    const PdoCodec codec(d);
    ASSERT_EQ(codec.input_size(), 14u);
    const std::array<std::uint8_t, 14> buf = {0x37, 0x02, 0, 0, 0, 0,
                                              0xF6, 0xFF, 0xFF, 0xFF,   // -10
                                              0x05, 0x00, 0x01, 0x80};  // 0x80010005
    Cia402Inputs in;
    codec.decode(buf.data(), in);
    EXPECT_EQ(in.following_error, -10);
    EXPECT_EQ(in.digital_inputs, 0x80010005u);
}

TEST(DriveDescriptor, SplitsMappingAcrossPdosAtBitLimit) {
    auto d = csp_descriptor();
    d.tx_pdo = {{0x6041, 0, DataType::U16, PdoField::Statusword},
                {0x6061, 0, DataType::I8, PdoField::ModeDisplay},
                {0x6064, 0, DataType::I32, PdoField::PositionActual},   // 56 bits
                {0x606C, 0, DataType::I32, PdoField::VelocityActual},
                {0x6077, 0, DataType::I16, PdoField::TorqueActual},     // 48 bits
                {0x60F4, 0, DataType::I32, PdoField::FollowingError},
                {0x60FD, 0, DataType::U32, PdoField::DigitalInputs}};  // 64 bits
    d.max_pdo_bits = 64;
    ASSERT_EQ(validate(d), "");

    const auto pdos = split_pdos(d.tx_pdo, 64, 0);
    ASSERT_EQ(pdos.size(), 3u);
    EXPECT_EQ(pdos[0].size(), 3u);
    EXPECT_EQ(pdos[1].size(), 2u);
    EXPECT_EQ(pdos[2].size(), 2u);
    EXPECT_EQ(split_pdos(d.tx_pdo, 0, 2).size(), 4u);  // entry-count limit

    // Collect the TxPDO writes (everything from the first 0x1C13 write on).
    const auto w = pdo_mapping_sdos(d);
    std::size_t i = 0;
    while (w[i].index != 0x1C13) ++i;
    std::vector<SdoWrite> tx(w.begin() + static_cast<std::ptrdiff_t>(i), w.end());
    EXPECT_EQ(tx.front().value, 0);  // assignment disabled first
    for (std::uint16_t map : {0x1A00, 0x1A01, 0x1A02}) {
        const auto count = std::find_if(tx.rbegin(), tx.rend(), [&](const SdoWrite& s) {
            return s.index == map && s.subindex == 0;
        });
        ASSERT_NE(count, tx.rend());
        EXPECT_EQ(count->value, map == 0x1A00 ? 3 : 2);
    }
    // Assignment lists the three objects in order, then enables them.
    const std::size_t n = tx.size();
    EXPECT_EQ(tx[n - 4].index, 0x1C13);
    EXPECT_EQ(tx[n - 4].value, 0x1A00);
    EXPECT_EQ(tx[n - 3].value, 0x1A01);
    EXPECT_EQ(tx[n - 2].value, 0x1A02);
    EXPECT_EQ(tx[n - 1].subindex, 0);
    EXPECT_EQ(tx[n - 1].value, 3);
    // The process-image layout is unchanged by the split.
    EXPECT_EQ(PdoCodec(d).input_size(), 21u);

    auto too_big = d;
    too_big.max_pdo_bits = 16;  // a 32-bit entry can never fit
    EXPECT_NE(validate(too_big), "");
}

TEST(ServiceSdo, ParsedAndChecked) {
    const DriveDescriptor d = config::parse_drive_descriptor(R"(
descriptor_version: 1
profile: cia402
pdo_mapping: {configure: false}
service_sdo:
  - {index: 0x2064, size: 4, access: rw, mask: 0x0C, equals: 0x04}
  - {index: 0x2065, size: 4, access: w, disabled_only: true}
  - {index: 0x2066, size: 4, access: r}
)");
    ASSERT_EQ(d.service_sdo.size(), 3u);
    // The address register: data memory only.
    EXPECT_EQ(check_service_sdo(d, 0x2064, 0, 4, true, 0xBF000085, true), "");
    EXPECT_NE(check_service_sdo(d, 0x2064, 0, 4, true, 0xBF000089, false), "");  // EEPROM
    EXPECT_NE(check_service_sdo(d, 0x2064, 0, 4, true, 0xBF000081, false), "");  // program memory
    EXPECT_EQ(check_service_sdo(d, 0x2064, 0, 4, false, 0, true), "");
    // Data writes only with the axis disabled.
    EXPECT_NE(check_service_sdo(d, 0x2065, 0, 4, true, 1, true), "");
    EXPECT_EQ(check_service_sdo(d, 0x2065, 0, 4, true, 1, false), "");
    EXPECT_NE(check_service_sdo(d, 0x2065, 0, 4, false, 0, false), "");  // write-only
    EXPECT_EQ(check_service_sdo(d, 0x2066, 0, 4, false, 0, true), "");
    EXPECT_NE(check_service_sdo(d, 0x2066, 0, 4, true, 0, false), "");  // read-only
    EXPECT_NE(check_service_sdo(d, 0x2066, 0, 2, false, 0, false), "");  // wrong size
    EXPECT_NE(check_service_sdo(d, 0x2067, 0, 4, true, 0, false), "");   // not listed
    EXPECT_NE(check_service_sdo(d, 0x6040, 0, 2, true, 0, false), "");
}

TEST(ServiceSdo, WhileEnabledOnlyAfterTheListedSelect) {
    const DriveDescriptor d = config::parse_drive_descriptor(R"(
descriptor_version: 1
profile: cia402
pdo_mapping: {configure: false}
service_sdo:
  - {index: 0x2064, size: 4, access: rw, mask: 0x0C, equals: 0x04}
  - {index: 0x2065, size: 4, access: w, disabled_only: true, while_enabled: {after: 0x2064, values: [0x03650084]}}
)");
    std::map<std::uint16_t, std::uint32_t> written;
    const auto last = [&](std::uint16_t i) -> std::optional<std::uint32_t> {
        const auto it = written.find(i);
        return it == written.end() ? std::nullopt : std::optional<std::uint32_t>(it->second);
    };
    // Nothing selected yet, or no history at all: refused while enabled, allowed disabled.
    EXPECT_NE(check_service_sdo(d, 0x2065, 0, 4, true, 0xC102, true, last), "");
    EXPECT_NE(check_service_sdo(d, 0x2065, 0, 4, true, 0xC102, true), "");
    EXPECT_EQ(check_service_sdo(d, 0x2065, 0, 4, true, 0xC102, false, last), "");
    // LOG_PTR selected exactly as listed: allowed while enabled.
    written[0x2064] = 0x03650084;
    EXPECT_EQ(check_service_sdo(d, 0x2065, 0, 4, true, 0xC102, true, last), "");
    // Another address, auto-increment, or 32-bit access: refused.
    for (const std::uint32_t sel : {0x025E0084u, 0x03650004u, 0x03650085u}) {
        written[0x2064] = sel;
        EXPECT_NE(check_service_sdo(d, 0x2065, 0, 4, true, 0xC102, true, last), "") << std::hex << sel;
    }
    // while_enabled without disabled_only, or without values, is a mistake.
    EXPECT_THROW(config::parse_drive_descriptor(R"(
descriptor_version: 1
profile: cia402
pdo_mapping: {configure: false}
service_sdo:
  - {index: 0x2065, size: 4, access: w, while_enabled: {after: 0x2064, values: [1]}}
)"),
                 std::exception);
    EXPECT_THROW(config::parse_drive_descriptor(R"(
descriptor_version: 1
profile: cia402
pdo_mapping: {configure: false}
service_sdo:
  - {index: 0x2065, size: 4, access: w, disabled_only: true, while_enabled: {after: 0x2064, values: []}}
)"),
                 std::exception);
}
