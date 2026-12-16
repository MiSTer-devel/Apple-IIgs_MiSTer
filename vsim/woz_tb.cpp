// SPDX-License-Identifier: GPL-3.0-or-later
//
// Standalone BRAM-Reclamation & WOZ Floppy Controller Unit Testbench (`make woztest`):
//   1. TransWarp GS 0-BRAM $BE/$BF diagnostic window model (`rtl/twgs_card.sv`):
//      - `Check_Cache_Size`: non-aliasing $BF0912..13 vs $BF2912..13 probes (32 KB detect).
//      - `Test_Cache_RAM`: 18 upward fill & march passes across $BF0200..$7FFF.
//      - `Test_Cache_Flush`: $BE tag fill, data-read (`VDA & ~VPA`) allocation invalidation,
//        and 1 MHz `$BC0000` (`CYAREG.7=0`) hardware flush invalidation.
//   2. WOZ Floppy Controller 16 KB buffer + FLUX ping-pong & write safety (`rtl/woz_floppy_controller.sv`):
//      - WOZ1 256-byte unaligned track writeback preserving header, TMAP, footer, and Track 1.
//      - Latched `img_readonly` write guard across multi-slot mount flag changes.
//      - WOZ v3 `FLUX` track write-protection guard and large `TRKS`-skip chunk scan.
//      - >16 KB (35,000-byte = 5-chunk) `2x8 KB` FLUX ping-pong streaming across 2 revolutions.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vwoz_top.h"
#include "verilated.h"

static Vwoz_top* dut = nullptr;
static int failures = 0;
static uint64_t checks_run = 0;
static uint64_t sim_ticks = 0;

#define CHECK(cond, fmt, ...) do { \
    checks_run++; \
    if (!(cond)) { \
        if (failures < 30) { \
            std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        } \
        failures++; \
    } \
} while (0)

static std::vector<uint8_t> sd_disk;
static std::vector<uint8_t> sd_disk35;

static uint32_t calc_ieee_crc32(const uint8_t* data, size_t len) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        c ^= data[i];
        for (int b = 0; b < 8; b++)
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
    }
    return ~c;
}

static void tick() {
    dut->iwm_clk_7m_en = (sim_ticks & 1ULL) ? 1 : 0;
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
    sim_ticks++;
}

// Service any pending SD block read/write from dut_woz / dut_woz35 against in-memory images.
// Models hps_io's 1-block-per-ack response (as used by Main's IIgs disk layer).
static void step_with_sd() {
    if ((dut->woz_sd_rd || dut->woz_sd_wr) && !dut->woz_sd_ack) {
        bool is_wr = dut->woz_sd_wr != 0;
        uint32_t lba = dut->woz_sd_lba;
        tick();
        tick();
        dut->woz_sd_ack = 1;
        tick();
        for (int b = 0; b < 512; b++) {
            uint32_t off = lba * 512u + uint32_t(b);
            dut->woz_sd_buff_blk = 0;
            dut->woz_sd_buff_addr = b;
            if (!is_wr) {
                dut->woz_sd_buff_dout = (off < sd_disk.size()) ? sd_disk[off] : 0;
                dut->woz_sd_buff_wr = 1;
                tick();
                dut->woz_sd_buff_wr = 0;
            } else {
                tick();
                tick();
                if (off < sd_disk.size()) sd_disk[off] = dut->woz_sd_buff_din;
            }
        }
        dut->woz_sd_ack = 0;
        tick();
    } else if ((dut->woz35_sd_rd || dut->woz35_sd_wr) && !dut->woz35_sd_ack) {
        bool is_wr = dut->woz35_sd_wr != 0;
        uint32_t lba = dut->woz35_sd_lba;
        tick();
        tick();
        dut->woz35_sd_ack = 1;
        tick();
        for (int b = 0; b < 512; b++) {
            uint32_t off = lba * 512u + uint32_t(b);
            dut->woz35_sd_buff_blk = 0;
            dut->woz35_sd_buff_addr = b;
            if (!is_wr) {
                dut->woz35_sd_buff_dout = (off < sd_disk35.size()) ? sd_disk35[off] : 0;
                dut->woz35_sd_buff_wr = 1;
                tick();
                dut->woz35_sd_buff_wr = 0;
            } else {
                tick();
                tick();
                if (off < sd_disk35.size()) sd_disk35[off] = dut->woz35_sd_buff_din;
            }
        }
        dut->woz35_sd_ack = 0;
        tick();
    } else {
        tick();
    }
}

// --- TransWarp GS CPU bus helpers ---
static void tw_write(uint8_t bank, uint16_t addr, uint8_t val, bool cyareg7 = true) {
    dut->tw_bank    = bank;
    dut->tw_addr    = addr;
    dut->tw_wr_data = val;
    dut->tw_we      = 1;
    dut->tw_vda     = 1;
    dut->tw_vpa     = 0;
    dut->tw_cyareg7 = cyareg7 ? 1 : 0;
    dut->tw_phi2    = 1;
    tick();
    dut->tw_phi2    = 0;
    dut->tw_we      = 0;
    dut->tw_vda     = 0;
    tick();
}

static uint8_t tw_read(uint8_t bank, uint16_t addr, bool is_ifetch = false) {
    dut->tw_bank = bank;
    dut->tw_addr = addr;
    dut->tw_we   = 0;
    dut->tw_vda  = 1;
    dut->tw_vpa  = is_ifetch ? 1 : 0;
    dut->tw_phi2 = 1;
    tick();
    uint8_t v = dut->tw_dout;
    dut->tw_phi2 = 0;
    dut->tw_vda  = 0;
    dut->tw_vpa  = 0;
    tick();
    return v;
}

static void test_twgs_zero_bram_windows() {
    dut->reset = 1;
    dut->tw_enable = 1;
    dut->tw_phi2 = 0;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 4; i++) tick();

    // 1. Check_Cache_Size: write distinct 16-bit values to $BF:0912..13 and $BF:2912..13
    //    and verify non-aliasing readback (32 KB cache size detection).
    tw_write(0xBF, 0x0912, 0x12);
    tw_write(0xBF, 0x0913, 0x34);
    tw_write(0xBF, 0x2912, 0x56);
    tw_write(0xBF, 0x2913, 0x78);
    CHECK(tw_read(0xBF, 0x0912) == 0x12 && tw_read(0xBF, 0x0913) == 0x34, "TWGS $BF:0912..13 probe mismatch");
    CHECK(tw_read(0xBF, 0x2912) == 0x56 && tw_read(0xBF, 0x2913) == 0x78, "TWGS $BF:2912..13 probe mismatch");

    // 2. Test_Cache_RAM: run upward fill + 18 upward read-verify-overwrite march passes
    //    across $BF:0200..$7FFF (sampled with stride 0x0100 + boundary bytes for speed,
    //    exercising exact upward monotonic split tracking).
    const uint8_t patterns[19] = {
        0x00, 0x55, 0xAA, 0xFF, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20,
        0x40, 0x80, 0xFE, 0xFD, 0xFB, 0xF7, 0xEF, 0xDF, 0xBF
    };
    std::vector<uint16_t> addrs;
    addrs.push_back(0x0200);
    addrs.push_back(0x0201);
    for (uint32_t a = 0x0300; a < 0x7FFF; a += 0x0100) addrs.push_back(uint16_t(a));
    addrs.push_back(0x7FFE);
    addrs.push_back(0x7FFF);

    for (uint16_t a : addrs) tw_write(0xBF, a, patterns[0]);
    for (int p = 1; p < 19; p++) {
        for (uint16_t a : addrs) {
            uint8_t prev = tw_read(0xBF, a);
            CHECK(prev == patterns[p - 1], "TWGS march pass %d @ $BF:%04X got %02X exp %02X",
                  p, a, prev, patterns[p - 1]);
            tw_write(0xBF, a, patterns[p]);
        }
    }
    for (uint16_t a : addrs) {
        CHECK(tw_read(0xBF, a) == patterns[18], "TWGS final verify @ $BF:%04X mismatch", a);
    }

    // 3. Test_Cache_Flush: fill $BE with $AA, verify instruction fetches (VDA & VPA) do NOT
    //    invalidate it, data reads outside $BE/$BF (VDA & ~VPA) DO invalidate it, and
    //    1 MHz $BC0000 control writes (CYAREG.7=0) flush it.
    tw_write(0xBE, 0x0200, 0xAA);
    CHECK(tw_read(0xBE, 0x0400) == 0xAA, "TWGS $BE fill should retain $AA");
    (void)tw_read(0xBC, 0x8000, /*is_ifetch=*/true);
    CHECK(tw_read(0xBE, 0x0400) == 0xAA, "Instruction fetch must not dirty $BE tag window");
    (void)tw_read(0xBC, 0x8250, /*is_ifetch=*/false);
    CHECK(tw_read(0xBE, 0x0400) != 0xAA, "MVN data read must allocate/invalidate $BE tag window");

    tw_write(0xBE, 0x0200, 0x55);
    CHECK(tw_read(0xBE, 0x0400) == 0x55, "TWGS $BE fill should retain $55");
    tw_write(0xBC, 0x0000, 0x02, /*cyareg7=*/false);
    CHECK(tw_read(0xBE, 0x0400) != 0x55, "1 MHz $BC0000 write must hardware-flush $BE tag window");

    std::printf("  PASS: TransWarp GS 0-BRAM $BE/$BF diagnostic windows (32 KB size, 18-pass march & flush)\n");
}

static void build_woz1_image() {
    sd_disk.assign(32 * 512, 0xEE);
    const uint8_t hdr[12] = {'W','O','Z','1', 0xFF,0x0A,0x0D,0x0A, 0x12,0x34,0x56,0x78};
    std::memcpy(&sd_disk[0], hdr, 12);

    auto put_u32 = [](uint8_t* p, uint32_t v) {
        p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
    };
    std::memcpy(&sd_disk[12], "INFO", 4); put_u32(&sd_disk[16], 60);
    std::memset(&sd_disk[20], 0, 60);
    sd_disk[20] = 1; // WOZ v1
    sd_disk[21] = 1; // 5.25"
    sd_disk[22] = 0; // writable

    std::memcpy(&sd_disk[80], "TMAP", 4); put_u32(&sd_disk[84], 160);
    std::memset(&sd_disk[88], 0xFF, 160);
    sd_disk[88 + 0] = 0;
    sd_disk[88 + 4] = 1;

    std::memcpy(&sd_disk[248], "TRKS", 4); put_u32(&sd_disk[252], 2 * 6656);
    for (int t = 0; t < 2; t++) {
        uint32_t base = 256 + t * 6656;
        for (int i = 0; i < 6648; i++) sd_disk[base + i] = uint8_t((t ? 0xB0 : 0x40) ^ (i & 0x3F));
        sd_disk[base + 6646] = 0xF6; sd_disk[base + 6647] = 0x19;
        sd_disk[base + 6648] = 0x00; sd_disk[base + 6649] = 0xC8; // 51200 bits
        sd_disk[base + 6650] = 0xFF; sd_disk[base + 6651] = 0xFF;
        sd_disk[base + 6652] = 0xAA; sd_disk[base + 6653] = 0x55;
        sd_disk[base + 6654] = 0xCC; sd_disk[base + 6655] = 0x33;
    }
}

static void build_woz3_flux_image(uint32_t flux_bytes = 500) {
    uint16_t flux_blocks = uint16_t((flux_bytes + 511u) / 512u);
    uint32_t flux_chunk_off = (3u + flux_blocks) * 512u;
    sd_disk.assign(flux_chunk_off + 1024u, 0x00);
    const uint8_t hdr[12] = {'W','O','Z','2', 0xFF,0x0A,0x0D,0x0A, 0,0,0,0};
    std::memcpy(&sd_disk[0], hdr, 12);
    auto put_u32 = [](uint8_t* p, uint32_t v) {
        p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
    };
    std::memcpy(&sd_disk[12], "INFO", 4); put_u32(&sd_disk[16], 60);
    sd_disk[20] = 3;  // INFO v3
    sd_disk[21] = 1;  // 5.25"
    sd_disk[22] = 0;  // writable in header -> FLUX guard must still protect it
    sd_disk[20 + 46] = 3; sd_disk[20 + 47] = 0; // flux_block = 3

    std::memcpy(&sd_disk[80], "TMAP", 4); put_u32(&sd_disk[84], 160);
    std::memset(&sd_disk[88], 0xFF, 160);

    std::memcpy(&sd_disk[248], "TRKS", 4); put_u32(&sd_disk[252], 1280u + uint32_t(flux_blocks) * 512u);
    sd_disk[256 + 0] = 3; sd_disk[256 + 1] = 0;
    sd_disk[256 + 2] = flux_blocks & 0xFF; sd_disk[256 + 3] = (flux_blocks >> 8) & 0xFF;
    put_u32(&sd_disk[256 + 4], flux_bytes);
    for (uint32_t i = 0; i < uint32_t(flux_blocks) * 512u; i++) {
        sd_disk[1536u + i] = uint8_t(((i >> 13) * 37u) ^ (i & 0xFFu) ^ ((i >> 8) * 11u));
    }

    std::memcpy(&sd_disk[flux_chunk_off], "FLUX", 4); put_u32(&sd_disk[flux_chunk_off + 4], 160);
    std::memset(&sd_disk[flux_chunk_off + 8], 0xFF, 160);
    sd_disk[flux_chunk_off + 8 + 0] = 0;
}

static void test_woz_controller() {
    // (a) WOZ1 256-byte offset read + modify + motor-off save round-trip
    build_woz1_image();
    std::vector<uint8_t> orig_disk = sd_disk;

    dut->reset = 1;
    dut->woz_img_mounted = 0;
    dut->woz_img_readonly = 0;
    dut->woz_img_size = sd_disk.size();
    dut->woz_track_id = 0;
    dut->woz_active = 0;
    dut->woz_bit_we = 0;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 8; i++) tick();

    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    int guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1, "WOZ1 track 0 failed to become ready");
    CHECK(dut->woz_bit_count == 51200, "WOZ1 bit_count=%u (exp 51200)", dut->woz_bit_count);
    CHECK(dut->woz_wp == 0, "Writable WOZ1 should have wp=0");

    dut->woz_bit_addr = 0; tick(); tick();
    CHECK(dut->woz_bit_data == orig_disk[256 + 0], "WOZ1 byte 0 mismatch: %02X", dut->woz_bit_data);

    auto write_trk_byte = [](uint16_t off, uint8_t val) {
        dut->woz_bit_wr_addr = off;
        dut->woz_bit_data_in = val;
        dut->woz_bit_we = 1;
        step_with_sd();
        dut->woz_bit_we = 0;
        step_with_sd();
    };
    write_trk_byte(0,    0xDE);
    write_trk_byte(100,  0xAD);
    write_trk_byte(6647, 0xBE);

    dut->woz_active = 0;
    step_with_sd(); step_with_sd();
    guard = 0;
    while (dut->woz_busy && guard < 200000) { step_with_sd(); guard++; }
    CHECK(!dut->woz_busy, "WOZ1 motor-off save timed out");

    uint32_t exp_woz1_crc = calc_ieee_crc32(&sd_disk[12], sd_disk.size() - 12);
    int corrupt = 0;
    for (size_t i = 0; i < sd_disk.size(); i++) {
        uint8_t exp = orig_disk[i];
        if (i >= 8 && i <= 11)    exp = uint8_t((exp_woz1_crc >> ((i - 8) * 8)) & 0xFFu);
        else if (i == 256 + 0)    exp = 0xDE;
        else if (i == 256 + 100)  exp = 0xAD;
        else if (i == 256 + 6647) exp = 0xBE;
        if (sd_disk[i] != exp) corrupt++;
    }
    CHECK(corrupt == 0, "WOZ1 writeback corrupted %d bytes (header/CRC32/footer/Track1 check)!", corrupt);

    // (b) Remount with img_readonly = 1: verify wp == 1 and writes are blocked
    dut->woz_img_mounted = 0;
    step_with_sd(); step_with_sd();
    orig_disk = sd_disk;
    dut->woz_img_readonly = 1;
    dut->woz_img_mounted = 1;
    step_with_sd(); step_with_sd();
    dut->woz_img_readonly = 0;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1 && dut->woz_wp == 1, "Latched img_readonly must assert woz_wp=1");
    write_trk_byte(0, 0x11);
    dut->woz_active = 0;
    for (int i = 0; i < 64; i++) step_with_sd();
    CHECK(sd_disk == orig_disk, "Read-only WOZ image was modified despite img_readonly=1!");

    // (c) WOZ v3 FLUX image write-protection guard
    dut->woz_img_mounted = 0;
    step_with_sd(); step_with_sd();
    build_woz3_flux_image();
    orig_disk = sd_disk;
    dut->woz_img_size = sd_disk.size();
    dut->woz_img_readonly = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1 && dut->woz_is_flux == 1, "WOZ3 FLUX track failed to load as flux");
    CHECK(dut->woz_wp == 1, "FLUX track must report write-protected to prevent bitstream corruption");
    write_trk_byte(0, 0x99);
    dut->woz_active = 0;
    for (int i = 0; i < 64; i++) step_with_sd();
    CHECK(sd_disk == orig_disk, "WOZ3 FLUX track was corrupted by bitstream write!");

    // (d) >16 KB (35,000-byte = 5-chunk, including TRKS-skip to FLUX block 72 and chunk 4->0 wrap)
    //     2x8 KB FLUX ping-pong streaming across 2 full revolutions!
    dut->woz_img_mounted = 0;
    step_with_sd(); step_with_sd();
    const uint32_t kBigFlux = 35000;
    build_woz3_flux_image(kBigFlux);
    dut->woz_img_size = sd_disk.size();
    dut->woz_bit_addr = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 400000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1 && dut->woz_is_flux == 1, "Big 35KB FLUX track failed initial load");

    int stream_mismatches = 0;
    for (int rev = 0; rev < 2; rev++) {
        for (uint32_t pos = 0; pos < kBigFlux; pos++) {
            dut->woz_bit_addr = uint16_t(pos);
            for (int c = 0; c < 12; c++) step_with_sd();
            uint8_t got = dut->woz_bit_data;
            uint8_t exp = sd_disk[1536u + pos];
            if (got != exp) stream_mismatches++;
        }
    }
    CHECK(stream_mismatches == 0, "35KB FLUX 2x8KB ping-pong had %d mismatches!", stream_mismatches);

    std::printf("  PASS: WOZ1 256B-offset save, img_readonly, FLUX write guard & 35KB 2x8KB FLUX ping-pong\n");
}

static uint8_t iwm_bus_rd(uint8_t off) {
    dut->iwm_addr = 0xC0E0u | (off & 0x0Fu);
    dut->iwm_wr_cycle = 1; // read
    dut->iwm_dev_sel = 1;
    dut->iwm_ph2 = 1;
    step_with_sd();
    uint8_t v = dut->iwm_dout;
    dut->iwm_ph2 = 0;
    dut->iwm_dev_sel = 0;
    step_with_sd();
    return v;
}

static void iwm_bus_wr(uint8_t off, uint8_t val) {
    dut->iwm_addr = 0xC0E0u | (off & 0x0Fu);
    dut->iwm_din = val;
    dut->iwm_wr_cycle = 0; // write
    dut->iwm_dev_sel = 1;
    dut->iwm_ph2 = 1;
    step_with_sd();
    dut->iwm_ph2 = 0;
    dut->iwm_dev_sel = 0;
    step_with_sd();
}

static void build_blank_woz2_image(std::vector<uint8_t>& img, bool is_35, uint32_t data_blocks, bool with_meta_tail) {
    auto put_u32 = [](uint8_t* p, uint32_t v) {
        p[0] = v & 0xFFu; p[1] = (v >> 8) & 0xFFu; p[2] = (v >> 16) & 0xFFu; p[3] = (v >> 24) & 0xFFu;
    };
    uint32_t trks_bytes = 1280u + data_blocks * 512u;
    uint32_t meta_off = 256u + trks_bytes; // == (3 + data_blocks) * 512
    uint32_t total_sz = with_meta_tail ? (meta_off + 8u + 37u) : meta_off; // intentionally non-512 multiple!
    img.assign(total_sz, 0x00);
    const uint8_t hdr[12] = {'W','O','Z','2', 0xFF,0x0A,0x0D,0x0A, 0,0,0,0};
    std::memcpy(&img[0], hdr, 12);
    std::memcpy(&img[12], "INFO", 4); put_u32(&img[16], 60);
    img[20] = 2;                 // WOZ v2
    img[21] = is_35 ? 2 : 1;     // 2 = 3.5", 1 = 5.25"
    img[22] = 0;                 // writable
    img[20 + 37] = is_35 ? 2 : 1;// sides
    img[20 + 39] = is_35 ? 16 : 32;
    std::memcpy(&img[80], "TMAP", 4); put_u32(&img[84], 160);
    std::memset(&img[88], 0xFF, 160); // 100% unmapped blank disk!
    std::memcpy(&img[248], "TRKS", 4); put_u32(&img[252], trks_bytes);
    if (with_meta_tail) {
        std::memcpy(&img[meta_off], "META", 4); put_u32(&img[meta_off + 4], 37);
        const char* m = "title\tBlank Test Disk\ncreator\tMiSTer\n";
        std::memcpy(&img[meta_off + 8], m, 37);
    }
    uint32_t crc = calc_ieee_crc32(&img[12], img.size() - 12);
    put_u32(&img[8], crc);
}

static void test_iwm_flux_and_woz_format() {
    dut->reset = 1;
    dut->ext_flux_en = 0;
    dut->ext_flux_pulse = 0;
    dut->woz_img_mounted = 0;
    dut->woz35_img_mounted = 0;
    dut->woz_flush_req = 0;
    dut->woz35_flush_req = 0;
    dut->iwm_dev_sel = 0;
    dut->iwm_ph2 = 0;
    dut->iwm_disk35 = 0;
    dut->probe_mode = 0;
    dut->probe_is35 = 0;
    dut->probe_cen = 0;
    dut->probe_rd = 0;
    dut->probe_addr = 0;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 8; i++) tick();

    // (a) IWM Mode Register Odd-Offset Write & Odd/Even Address Read Decode
    iwm_bus_rd(0x08); // motor off
    iwm_bus_rd(0x0D); // Q6 = 1
    iwm_bus_wr(0x0F, 0x17); // Q7 = 1, odd write -> mode_reg = 0x17
    CHECK(iwm_bus_rd(0x0F) == 0xFF, "Read with Q7=1,Q6=1 ($C0EF) must return 0xFF");
    uint8_t st = iwm_bus_rd(0x0E); // Q7 <= 0, Q6 == 1 -> status_reg
    CHECK((st & 0x1F) == 0x17, "Status mode bits after $C0EF mode write: got %02X exp 17", st & 0x1F);
    CHECK((iwm_bus_rd(0x0D) & 0x1F) == 0x17, "Read $C0ED (Q6=1,Q7=0) must return status_reg");
    CHECK((iwm_bus_rd(0x01) & 0x1F) == 0x17, "Read $C0E1 (phase0 touch while Q6=1,Q7=0) must return status_reg");

    iwm_bus_rd(0x0F); // Q7 <= 1 (Q6 still 1)
    iwm_bus_wr(0x01, 0x0B); // ODD phase address $C0E1 while Q6=1,Q7=1,!active -> writes mode_reg = 0x0B
    st = iwm_bus_rd(0x0E);
    CHECK((st & 0x1F) == 0x0B, "Mode write via odd $C0E1 failed: got %02X exp 0B", st & 0x1F);

    iwm_bus_rd(0x0F); // Q7 <= 1 (Q6=1)
    iwm_bus_wr(0x09, 0x1F); // $C0E9 sets motor active FIRST, so 0x1F is a DATA write, NOT a mode_reg write
    st = iwm_bus_rd(0x0E);
    CHECK((st & 0x20) != 0, "Status bit 5 (motor_active) must be 1 after $C0E9");
    CHECK((st & 0x1F) == 0x0B, "$C0E9 write must not clobber mode_reg: got %02X exp 0B", st & 0x1F);
    iwm_bus_rd(0x08);
    for (int i = 0; i < 9000; i++) tick();
    iwm_bus_rd(0x0D);
    iwm_bus_wr(0x0F, 0x0F);

    // (b) latch_hold_cnt 8-Bit-Time Countdown (Outside DEBUG_VERBOSE)
    dut->probe_is35 = 1;
    dut->probe_mode = 0x0B; // fast(2us=28clk) + async + latch_mode(bit0=1)
    dut->probe_addr = 0x0C;
    for (int i = 0; i < 40; i++) tick();
    const uint8_t test_nibble = 0xD5;
    for (int bit = 7; bit >= 0; bit--) {
        if ((test_nibble >> bit) & 1) {
            dut->ext_flux_pulse = 1;
            tick();
            dut->ext_flux_pulse = 0;
            for (int c = 0; c < 27; c++) tick();
        } else {
            for (int c = 0; c < 28; c++) tick();
        }
    }
    for (int c = 0; c < 20 && dut->probe_latch_hold_cnt == 0; c++) tick();
    CHECK(dut->probe_latch_hold_cnt == 8, "latch_hold_cnt failed to load 8 on byte completion (got %u)",
          dut->probe_latch_hold_cnt);
    for (int c = 0; c < 270; c++) tick();
    CHECK(dut->probe_latch_hold_cnt == 0,
          "latch_hold_cnt stuck at %u", dut->probe_latch_hold_cnt);

    // (c) 5.25" Edge-Synced Data-Separator PLL: Boundary Anti-Phase & +-5.4% Speed
    dut->probe_is35 = 0;
    dut->probe_mode = 0x00;
    for (int i = 0; i < 20; i++) tick();

    while (dut->probe_sr525_timer != 1) tick();
    uint8_t timer_at_last_edge = 0;
    for (int p = 0; p < 16; p++) {
        timer_at_last_edge = dut->probe_sr525_timer;
        dut->ext_flux_pulse = 1;
        tick();
        dut->ext_flux_pulse = 0;
        for (int c = 0; c < 55; c++) tick();
    }
    CHECK(timer_at_last_edge >= 26 && timer_at_last_edge <= 30,
          "5.25\" PLL failed to walk edge from boundary(1) to mid-cell(28): timer=%u", timer_at_last_edge);

    for (int cell_clks : {53, 59}) {
        std::vector<int> stream_bits;
        for (int s = 0; s < 5; s++) {
            for (int b = 7; b >= 0; b--) stream_bits.push_back(1);
            stream_bits.push_back(0); stream_bits.push_back(0);
        }
        const uint8_t seq[5] = {0xD5, 0xAA, 0x96, 0xB5, 0xAD};
        for (uint8_t byte_v : seq)
            for (int b = 7; b >= 0; b--) stream_bits.push_back((byte_v >> b) & 1);
        stream_bits.push_back(1);

        std::vector<uint8_t> decoded;
        auto step_probe = [&]() {
            bool bv = dut->probe_byte_valid != 0;
            tick();
            if (bv) decoded.push_back(dut->probe_dout);
        };
        for (int bit : stream_bits) {
            if (bit) {
                dut->ext_flux_pulse = 1;
                step_probe();
                dut->ext_flux_pulse = 0;
                for (int c = 0; c < cell_clks - 1; c++) step_probe();
            } else {
                for (int c = 0; c < cell_clks; c++) step_probe();
            }
        }
        bool found_seq = false;
        for (size_t i = 0; i + 5 <= decoded.size(); i++) {
            if (decoded[i] == 0xD5 && decoded[i+1] == 0xAA && decoded[i+2] == 0x96 &&
                decoded[i+3] == 0xB5 && decoded[i+4] == 0xAD) {
                found_seq = true;
                break;
            }
        }
        CHECK(found_seq, "5.25\" PLL failed to decode D5 AA 96 B5 AD at %d clocks/cell (got %zu bytes)",
              cell_clks, decoded.size());
    }

    // (d) WOZ 2.1 FLUX 0xFF 255-Tick No-Flux Accumulation & Multi-0xFF Weak Noise
    dut->reset = 1;
    dut->woz_img_mounted = 0;
    dut->woz_active = 0;
    dut->ext_flux_en = 1;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 8; i++) tick();

    build_woz3_flux_image(64);
    for (int i = 0; i < 64; i++) sd_disk[1536 + i] = 0x20;
    sd_disk[1536 + 0] = 0x20;
    sd_disk[1536 + 1] = 0x20;
    sd_disk[1536 + 2] = 0xFF; // 255-tick silent extension
    sd_disk[1536 + 3] = 0x20; // +32 = 287 ticks deterministic
    sd_disk[1536 + 4] = 0x20;
    sd_disk[1536 + 5] = 0xFF; // 3x consecutive 0xFF = 765 ticks -> weak-bit noise after 320 ticks
    sd_disk[1536 + 6] = 0xFF;
    sd_disk[1536 + 7] = 0xFF;
    sd_disk[1536 + 8] = 0x20;

    dut->woz_img_size = sd_disk.size();
    dut->woz_img_readonly = 0;
    dut->woz_track_id = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    int guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready && dut->woz_is_flux, "FLUX 0xFF test image failed to mount");

    dut->iwm_disk35 = 0x00;
    iwm_bus_rd(0x0D);
    iwm_bus_wr(0x0F, 0x00);
    iwm_bus_rd(0x0E);
    iwm_bus_rd(0x0C);
    iwm_bus_rd(0x0A);
    iwm_bus_rd(0x09);
    for (int i = 0; i < 1010; i++) step_with_sd();

    std::vector<uint64_t> pulse_times;
    int prev_p = 0;
    for (int i = 0; i < 5000; i++) {
        step_with_sd();
        int p = dut->flux525_transition_out;
        if (p && !prev_p) pulse_times.push_back(sim_ticks);
        prev_p = p;
    }
    bool found_287_tick_gap = false;
    int normal_32_gaps = 0;
    for (size_t i = 1; i < pulse_times.size(); i++) {
        uint64_t dt = pulse_times[i] - pulse_times[i - 1];
        if (dt >= 505 && dt <= 523) found_287_tick_gap = true;
        if (dt >= 54 && dt <= 61) normal_32_gaps++;
    }
    CHECK(found_287_tick_gap,
          "WOZ 2.1 FLUX [0xFF, 0x20] failed to accumulate 255+32=287 ticks (~514 clks)! pulses=%zu",
          pulse_times.size());
    CHECK(normal_32_gaps >= 4, "Expected normal 0x20 (32-tick) FLUX intervals alongside multi-0xFF noise");
    iwm_bus_rd(0x08);
    dut->ext_flux_en = 0;
    dut->woz_img_mounted = 0;
    dut->woz_active = 0;
    for (int i = 0; i < 16; i++) step_with_sd();

    // (e) Formatting Unmapped (TMAP=$FF) WOZ1 & WOZ2 5.25" Tracks + Pre-Swap flush_req + CRC32
    build_woz1_image();
    sd_disk.resize(256 + 3 * 6656, 0x77);
    dut->woz_img_size = sd_disk.size();
    dut->woz_track_id = 8; // Track 2 (TMAP[8] == 0xFF)
    dut->woz_img_readonly = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1 && dut->woz_bit_count == 0, "Unmapped WOZ1 track should start with bit_count=0");

    auto write_woz525_byte = [](uint16_t off, uint8_t val) {
        dut->woz_bit_wr_addr = off;
        dut->woz_bit_data_in = val;
        dut->woz_bit_we = 1;
        step_with_sd();
        dut->woz_bit_we = 0;
        step_with_sd();
    };
    write_woz525_byte(0,    0xD5);
    write_woz525_byte(1,    0xAA);
    write_woz525_byte(2,    0x96);
    write_woz525_byte(6335, 0xDE);
    for (int i = 0; i < 40; i++) step_with_sd();
    CHECK(dut->woz_bit_count == 51200, "Formatting unmapped WOZ1 track must allocate bit_count=51200 (got %u)",
          dut->woz_bit_count);

    dut->woz_flush_req = 1;
    step_with_sd(); step_with_sd();
    guard = 0;
    while (dut->woz_busy && guard < 300000) { step_with_sd(); guard++; }
    dut->woz_flush_req = 0;
    CHECK(!dut->woz_busy, "WOZ1 pre-swap flush_req timed out");
    CHECK(sd_disk[88 + 8] == 2 && sd_disk[88 + 7] == 2 && sd_disk[88 + 9] == 2,
          "WOZ1 TMAP[7..9] not updated to TRKS slot 2: %02X %02X %02X",
          sd_disk[88+7], sd_disk[88+8], sd_disk[88+9]);
    uint32_t t2_base = 256 + 2 * 6656;
    CHECK(sd_disk[t2_base + 0] == 0xD5 && sd_disk[t2_base + 1] == 0xAA &&
          sd_disk[t2_base + 2] == 0x96 && sd_disk[t2_base + 6335] == 0xDE,
          "WOZ1 formatted Track 2 payload mismatch");
    CHECK(sd_disk[t2_base + 6648] == 0x00 && sd_disk[t2_base + 6649] == 0xC8,
          "WOZ1 formatted Track 2 51200-bit footer missing");
    uint32_t got_crc = sd_disk[8] | (uint32_t(sd_disk[9]) << 8) |
                       (uint32_t(sd_disk[10]) << 16) | (uint32_t(sd_disk[11]) << 24);
    uint32_t exp_crc = calc_ieee_crc32(&sd_disk[12], sd_disk.size() - 12);
    CHECK(got_crc == exp_crc, "WOZ1 header CRC32 mismatch after format: got %08X exp %08X", got_crc, exp_crc);

    // (e2) Blank WOZ2 5.25" with non-512-aligned trailing META chunk
    dut->woz_img_mounted = 0;
    dut->woz_active = 0;
    for (int i = 0; i < 8; i++) step_with_sd();
    build_blank_woz2_image(sd_disk, /*is_35=*/false, /*data_blocks=*/39, /*with_meta_tail=*/true);
    std::vector<uint8_t> saved_meta_tail(sd_disk.end() - 45, sd_disk.end());
    dut->woz_img_size = sd_disk.size();
    dut->woz_track_id = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready && dut->woz_bit_count == 0, "Blank WOZ2 5.25\" Track 0 must start with bit_count=0");
    write_woz525_byte(0, 0xD5);
    write_woz525_byte(1, 0xAA);
    write_woz525_byte(2, 0xAD);
    for (int i = 0; i < 40; i++) step_with_sd();
    CHECK(dut->woz_bit_count == 51200, "Formatted WOZ2 5.25\" Track 0 bit_count=%u", dut->woz_bit_count);
    dut->woz_active = 0;
    step_with_sd(); step_with_sd();
    guard = 0;
    while (dut->woz_busy && guard < 400000) { step_with_sd(); guard++; }
    CHECK(!dut->woz_busy, "WOZ2 5.25\" format flush timed out");
    CHECK(sd_disk[88 + 0] == 0 && sd_disk[88 + 1] == 0, "WOZ2 5.25\" TMAP[0..1] not mapped to entry 0");
    CHECK(sd_disk[256 + 0] == 3 && sd_disk[256 + 2] == 13, "WOZ2 TRKS[0] start_blk=3/blk_cnt=13 mismatch");
    CHECK(sd_disk[1536 + 0] == 0xD5 && sd_disk[1536 + 1] == 0xAA && sd_disk[1536 + 2] == 0xAD,
          "WOZ2 5.25\" formatted data missing at block 3");
    CHECK(std::equal(saved_meta_tail.begin(), saved_meta_tail.end(), sd_disk.end() - 45),
          "Trailing META chunk was altered during WOZ2 format!");
    got_crc = sd_disk[8] | (uint32_t(sd_disk[9]) << 8) |
              (uint32_t(sd_disk[10]) << 16) | (uint32_t(sd_disk[11]) << 24);
    exp_crc = calc_ieee_crc32(&sd_disk[12], sd_disk.size() - 12);
    CHECK(got_crc == exp_crc, "WOZ2 5.25\" non-512-multiple CRC32 mismatch: got %08X exp %08X", got_crc, exp_crc);

    // (f) 3.5" Sony HDSEL ($C031[7]) Live Side-0 -> Side-1 Format Without Read + CRC32
    build_blank_woz2_image(sd_disk35, /*is_35=*/true, /*data_blocks=*/40, /*with_meta_tail=*/true);
    dut->woz35_img_size = sd_disk35.size();
    dut->woz35_img_readonly = 0;
    dut->woz35_img_mounted = 1;
    guard = 0;
    while (!dut->woz35_ready && guard < 300000) { step_with_sd(); guard++; }
    CHECK(dut->woz35_ready == 1, "Blank 3.5\" WOZ2 failed initial empty load");

    dut->iwm_disk35 = 0x40;
    iwm_bus_rd(0x0A);
    iwm_bus_rd(0x08);
    iwm_bus_rd(0x0D);
    iwm_bus_wr(0x0F, 0x0F);
    iwm_bus_rd(0x00); iwm_bus_rd(0x03); iwm_bus_rd(0x04);
    iwm_bus_rd(0x07); iwm_bus_rd(0x06);
    iwm_bus_rd(0x09);
    guard = 0;
    while (guard < 3000000) {
        step_with_sd();
        guard++;
        if ((guard & 0x3FFF) == 0) {
            dut->iwm_disk35 = 0xC0;
            iwm_bus_rd(0x03); iwm_bus_rd(0x00); iwm_bus_rd(0x05);
            iwm_bus_rd(0x0D);
            if ((iwm_bus_rd(0x0E) & 0x80) == 0) break;
        }
    }
    CHECK(guard < 3000000, "Sony 3.5\" drive failed to reach /READY");

    dut->iwm_disk35 = 0x40; // HDSEL = 0 (Side 0)
    iwm_bus_rd(0x0D);
    iwm_bus_wr(0x0F, 0xFF);
    CHECK(dut->iwm_35_stable_side == 0, "stable_side must be 0 during Side 0 write");
    for (uint8_t wb : {uint8_t(0xD5), uint8_t(0xAA), uint8_t(0x96), uint8_t(0x96)}) {
        int pguard = 0;
        while (((iwm_bus_rd(0x0C) & 0x80) == 0) && pguard < 2000) pguard++;
        CHECK(pguard < 2000, "3.5\" Side 0 write handshake timeout");
        iwm_bus_wr(0x0D, wb);
    }
    for (int i = 0; i < 800; i++) step_with_sd();
    iwm_bus_rd(0x0E);
    iwm_bus_rd(0x0C);

    dut->iwm_disk35 = 0xC0; // HDSEL = 1 (Side 1)
    iwm_bus_rd(0x0D);
    iwm_bus_wr(0x0F, 0xFF);
    CHECK(dut->iwm_35_stable_side == 1,
          "3.5\" HDSEL Side-1 latch failed on write/format pass (stable_side stayed 0)!");
    for (uint8_t wb : {uint8_t(0xD5), uint8_t(0xAA), uint8_t(0xAD), uint8_t(0xAD)}) {
        int pguard = 0;
        while (((iwm_bus_rd(0x0C) & 0x80) == 0) && pguard < 2000) pguard++;
        CHECK(pguard < 2000, "3.5\" Side 1 write handshake timeout");
        iwm_bus_wr(0x0D, wb);
    }
    for (int i = 0; i < 800; i++) step_with_sd();
    iwm_bus_rd(0x0E);

    dut->woz35_flush_req = 1;
    step_with_sd(); step_with_sd();
    guard = 0;
    while (dut->woz35_busy && guard < 500000) { step_with_sd(); guard++; }
    dut->woz35_flush_req = 0;
    CHECK(!dut->woz35_busy, "3.5\" WOZ2 format flush timed out");
    CHECK(sd_disk35[88 + 0] == 0 && sd_disk35[88 + 1] == 1,
          "3.5\" TMAP[0]=%02X TMAP[1]=%02X (expected 00 and 01 for Side 0 & Side 1)",
          sd_disk35[88 + 0], sd_disk35[88 + 1]);
    uint16_t s0_blk = sd_disk35[256 + 0] | (uint16_t(sd_disk35[256 + 1]) << 8);
    uint16_t s0_cnt = sd_disk35[256 + 2] | (uint16_t(sd_disk35[256 + 3]) << 8);
    uint16_t s1_blk = sd_disk35[256 + 8] | (uint16_t(sd_disk35[256 + 9]) << 8);
    uint16_t s1_cnt = sd_disk35[256 + 10] | (uint16_t(sd_disk35[256 + 11]) << 8);
    CHECK(s0_blk == 3 && s0_cnt == 19 && s1_blk == 22 && s1_cnt == 19,
          "3.5\" Zone 0 TRKS allocation mismatch: s0=(%u,%u) s1=(%u,%u)", s0_blk, s0_cnt, s1_blk, s1_cnt);
    bool s0_nonzero = false, s1_nonzero = false;
    for (uint32_t i = 3 * 512; i < 22 * 512; i++) if (sd_disk35[i] != 0) s0_nonzero = true;
    for (uint32_t i = 22 * 512; i < 41 * 512; i++) if (sd_disk35[i] != 0) s1_nonzero = true;
    CHECK(s0_nonzero && s1_nonzero,
          "3.5\" format data missing on Side 0 (%d) or Side 1 (%d)", int(s0_nonzero), int(s1_nonzero));
    got_crc = sd_disk35[8] | (uint32_t(sd_disk35[9]) << 8) |
              (uint32_t(sd_disk35[10]) << 16) | (uint32_t(sd_disk35[11]) << 24);
    exp_crc = calc_ieee_crc32(&sd_disk35[12], sd_disk35.size() - 12);
    CHECK(got_crc == exp_crc, "3.5\" WOZ2 header CRC32 mismatch: got %08X exp %08X", got_crc, exp_crc);

    std::printf("  PASS: IWM odd/even decode, latch_hold_cnt, 5.25\" PLL, FLUX 0xFF 255-tick & WOZ1/WOZ2 5.25\"/3.5\" unmapped format + CRC32\n");
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vwoz_top;
    dut->clk = 0; dut->reset = 1;
    dut->tw_enable = 0; dut->tw_bank = 0; dut->tw_addr = 0; dut->tw_we = 0;
    dut->tw_phi2 = 0; dut->tw_vda = 0; dut->tw_vpa = 0; dut->tw_wr_data = 0; dut->tw_cyareg7 = 1;
    dut->woz_sd_ack = 0; dut->woz_sd_buff_addr = 0; dut->woz_sd_buff_blk = 0;
    dut->woz_sd_buff_dout = 0; dut->woz_sd_buff_wr = 0;
    dut->woz_img_mounted = 0; dut->woz_img_readonly = 0; dut->woz_img_size = 0;
    dut->woz_track_id = 0; dut->woz_active = 0; dut->woz_flush_req = 0; dut->woz_bit_addr = 0;
    dut->woz_bit_data_in = 0; dut->woz_bit_we = 0; dut->woz_bit_wr_addr = 0;
    dut->woz35_sd_ack = 0; dut->woz35_sd_buff_addr = 0; dut->woz35_sd_buff_blk = 0;
    dut->woz35_sd_buff_dout = 0; dut->woz35_sd_buff_wr = 0;
    dut->woz35_img_mounted = 0; dut->woz35_img_readonly = 0; dut->woz35_img_size = 0;
    dut->woz35_flush_req = 0;
    dut->iwm_clk_7m_en = 0; dut->iwm_ph2 = 0; dut->iwm_dev_sel = 0; dut->iwm_wr_cycle = 1;
    dut->iwm_addr = 0; dut->iwm_din = 0; dut->iwm_disk35 = 0;
    dut->ext_flux_en = 0; dut->ext_flux_pulse = 0;
    dut->probe_mode = 0; dut->probe_is35 = 0; dut->probe_cen = 0; dut->probe_rd = 0; dut->probe_addr = 0;

    std::printf("Running standalone TWGS 0-BRAM, IWM/Flux & WOZ controller/format unit tests...\n");
    test_twgs_zero_bram_windows();
    test_woz_controller();
    test_iwm_flux_and_woz_format();

    delete dut;
    std::printf("woz_tb: TOTAL %llu checks, %d failures -> %s\n",
                (unsigned long long)checks_run, failures, failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
