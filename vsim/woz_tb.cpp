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

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vwoz_top.h"
#include "verilated.h"
#include "sim/iigs_fmt.h"

static Vwoz_top* dut = nullptr;
static int failures = 0;
static uint64_t checks_run = 0;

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

static void tick() {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
}

// Service any pending SD block read/write from dut_woz against in-memory sd_disk.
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
    dut->tw_phi2 = 0;
    tick();
    dut->tw_phi2 = 1;
    dut->eval();
    uint8_t v = dut->tw_dout;
    tick();
    dut->tw_phi2 = 0;
    dut->tw_vda  = 0;
    dut->tw_vpa  = 0;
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

    // 4. Xicor X2444 M10K serial NVRAM ($BC4000/$BC4001) + backup port + OSD startup bits
    dut->tw_host_gfx = 1;
    dut->tw_host_snd = 1;
    dut->tw_bk_wr    = 0;
    auto nv_send_cmd = [&](uint8_t cmd_b) {
        for (int b = 7; b >= 0; --b)
            tw_write(0xBC, 0x4000, ((cmd_b >> b) & 1) ? 0x80 : 0x00);
    };
    // WREN: [1][0000][100] = 0x84
    tw_write(0xBC, 0x4001, 0x80);
    nv_send_cmd(0x84);
    tw_write(0xBC, 0x4001, 0x00);
    // WRITE word 6 = $A5AE (low byte $AE, high byte $A5): cmd = [1][0110][011] = 0xB3
    tw_write(0xBC, 0x4001, 0x80);
    nv_send_cmd(0xB3);
    nv_send_cmd(0xAE);
    nv_send_cmd(0xA5);
    tw_write(0xBC, 0x4001, 0x00);
    tick(); tick();
    // READ word 6 via NVRAM_Send_Cmd_and_Read ([1][0110][111] = 0xB7)
    tw_write(0xBC, 0x4001, 0x80);
    nv_send_cmd(0xB7);
    uint8_t rd_lo = 0, rd_hi = 0;
    for (int b = 7; b >= 0; --b) rd_lo |= ((tw_read(0xBC, 0x4000) >> 7) & 1) << b;
    for (int b = 7; b >= 0; --b) rd_hi |= ((tw_read(0xBC, 0x4000) >> 7) & 1) << b;
    tw_write(0xBC, 0x4001, 0x00);
    CHECK(rd_lo == 0xAE && rd_hi == 0xA5, "TWGS X2444 serial R/W mismatch: got %02X%02X", rd_hi, rd_lo);
    // Backup readback of word 6 (bytes 12 & 13)
    dut->tw_bk_addr = 12; tick(); tick();
    CHECK(dut->tw_bk_q == 0xAE, "TWGS bk_q[12] expected 0xAE, got 0x%02X", dut->tw_bk_q);
    dut->tw_bk_addr = 13; tick(); tick();
    CHECK(dut->tw_bk_q == 0xA5, "TWGS bk_q[13] expected 0xA5, got 0x%02X", dut->tw_bk_q);

    std::printf("  PASS: TransWarp GS 0-BRAM $BE/$BF diagnostic windows & 1-M10K X2444 NVRAM\n");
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

    // Compute expected IEEE CRC-32 over bytes 12..EOF (updated on flush by S_CALC_CRC / S_WRITE_CRC)
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 12; i < sd_disk.size(); i++) {
        uint8_t b = orig_disk[i];
        if (i == 256 + 0)         b = 0xDE;
        else if (i == 256 + 100)  b = 0xAD;
        else if (i == 256 + 6647) b = 0xBE;
        crc ^= b;
        for (int bit = 0; bit < 8; bit++)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
    crc ^= 0xFFFFFFFFu;

    int corrupt = 0;
    for (size_t i = 0; i < sd_disk.size(); i++) {
        uint8_t exp = orig_disk[i];
        if (i >= 8 && i <= 11)    exp = uint8_t((crc >> ((i - 8) * 8)) & 0xFFu);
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

    // (d2) Wave 4: Real-sized (69-block >= 13-block) WOZ3 FLUX -> BITS Track Write Promotion!
    //      Verify woz_wp == 0 on the 69-block FLUX track, writing promotes Track 0 in-place
    //      (is_flux -> 0, TMAP[0] -> 0, FLUX[0] -> 0xFF while untouched FLUX[4] stays intact,
    //       TRKS[0] -> 13 blocks / 51,200 bits, and header IEEE CRC-32 updates validly on flush)!
    // Also tag FLUX[4] = 1 (a second untouched FLUX track) and trailing META bytes in the FLUX LBA
    // before remounting so we prove untouched FLUX entries and trailing META bytes survive intact!
    dut->woz_img_mounted = 0;
    step_with_sd(); step_with_sd();
    build_woz3_flux_image(kBigFlux);
    const size_t flux_hdr_off = 1536u + 69u * 512u; // block 72 (start of FLUX chunk)
    sd_disk[flux_hdr_off + 8 + 4] = 0x05;           // untouched FLUX[4] = TRKS[5]
    sd_disk[flux_hdr_off + 200]   = 0x4D;           // 'M' trailing byte in same 512B LBA
    sd_disk[flux_hdr_off + 201]   = 0x45;           // 'E'
    sd_disk[flux_hdr_off + 511]   = 0x5A;           // last byte of FLUX LBA
    dut->woz_img_size = sd_disk.size();
    dut->woz_track_id = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 400000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1 && dut->woz_is_flux == 1 && dut->woz_wp == 0,
          "69-block WOZ3 FLUX track must be writable for FLUX->BITS promotion (is_flux=%d wp=%d)",
          dut->woz_is_flux, dut->woz_wp);

    write_trk_byte(0,    0xD5);
    write_trk_byte(1,    0xAA);
    write_trk_byte(2,    0x96);
    write_trk_byte(6399, 0xDE);
    for (int i = 0; i < 64; i++) step_with_sd();
    CHECK(dut->woz_is_flux == 0, "Track 0 must switch woz_is_flux -> 0 immediately upon FLUX->BITS write!");

    // Motor-off flush -> saves 13-block BITS track + LBA 0..2 (TMAP/TRKS) + LBA 72 (FLUX map) + IEEE CRC-32!
    dut->woz_active = 0;
    for (int i = 0; i < 64; i++) step_with_sd();
    guard = 0;
    while (dut->woz_busy && guard < 600000) { step_with_sd(); guard++; }
    CHECK(dut->woz_busy == 0, "WOZ3 FLUX->BITS flush timed out!");

    CHECK(sd_disk[88 + 0] == 0x00, "Promoted TMAP[0] must be 0x00 (got 0x%02X)", sd_disk[88 + 0]);
    CHECK(sd_disk[flux_hdr_off + 8 + 0] == 0xFF, "Promoted FLUX[0] must be cleared to 0xFF (got 0x%02X)",
          sd_disk[flux_hdr_off + 8 + 0]);
    CHECK(sd_disk[flux_hdr_off + 8 + 4] == 0x05, "Untouched FLUX[4] was clobbered (got 0x%02X, exp 0x05)!",
          sd_disk[flux_hdr_off + 8 + 4]);
    CHECK(sd_disk[flux_hdr_off + 200] == 0x4D && sd_disk[flux_hdr_off + 201] == 0x45 && sd_disk[flux_hdr_off + 511] == 0x5A,
          "Trailing bytes in FLUX chunk LBA were clobbered!");
    CHECK(sd_disk[1536 + 0] == 0xD5 && sd_disk[1536 + 1] == 0xAA && sd_disk[1536 + 2] == 0x96 && sd_disk[1536 + 6399] == 0xDE,
          "Promoted BITS payload missing from TRKS[0] blocks!");
    uint32_t w3_crc = 0xFFFFFFFFu;
    for (size_t i = 12; i < sd_disk.size(); i++) {
        w3_crc ^= sd_disk[i];
        for (int bit = 0; bit < 8; bit++)
            w3_crc = (w3_crc & 1u) ? ((w3_crc >> 1) ^ 0xEDB88320u) : (w3_crc >> 1);
    }
    w3_crc ^= 0xFFFFFFFFu;
    uint32_t got_w3_crc = uint32_t(sd_disk[8]) | (uint32_t(sd_disk[9]) << 8) |
                          (uint32_t(sd_disk[10]) << 16) | (uint32_t(sd_disk[11]) << 24);
    CHECK(got_w3_crc == w3_crc, "Promoted WOZ3 CRC-32 mismatch: got %08X exp %08X", got_w3_crc, w3_crc);

    // (e) Phase 3: Quarter-track TMAP cache hit (TMAP[0]=0, TMAP[1]=0) completes with ZERO SD reads!
    dut->woz_img_mounted = 0;
    step_with_sd(); step_with_sd();
    build_woz1_image();
    sd_disk[88 + 0] = 0; // Track 0.00 -> TRKS[0]
    sd_disk[88 + 1] = 0; // Track 0.25 -> TRKS[0] (same physical track!)
    dut->woz_img_size = sd_disk.size();
    dut->woz_track_id = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1, "Initial Track 0.00 load failed");
    // Step quarter-track 0 -> 1 (TMAP[1] == 0 == cached_trks_idx_side0) and count SD block requests!
    uint32_t sd_reqs_on_qtrack_hit = 0;
    dut->woz_track_id = 1;
    for (int i = 0; i < 60000; i++) {
        if (dut->woz_sd_rd && !dut->woz_sd_ack) sd_reqs_on_qtrack_hit++;
        step_with_sd();
        if (dut->woz_ready) break;
    }
    CHECK(dut->woz_ready == 1 && sd_reqs_on_qtrack_hit == 0,
          "Quarter-track TMAP cache hit (0->1) issued %u SD reads instead of 0! (ready=%d)",
          sd_reqs_on_qtrack_hit, dut->woz_ready);

    std::printf("  PASS: WOZ1 256B-offset save, quarter-track 0-SD cache hit, FLUX write guard & 35KB ping-pong\n");
}

static void test_woz_sync_phase_and_400k_35() {
    // 1) Verify INFO[3] (synchronized == 1 vs 0) parsing in woz_floppy_controller
    dut->woz_img_mounted = 0;
    step_with_sd(); step_with_sd();
    build_woz1_image();
    sd_disk[20 + 3] = 1; // INFO chunk starts at offset 20 (12 + 8): byte 3 = synchronized
    dut->woz_img_size = sd_disk.size();
    dut->woz_track_id = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    int guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1 && dut->woz_sync == 1,
          "INFO[3]==1 failed to assert disk_synchronized (ready=%d sync=%d)", dut->woz_ready, dut->woz_sync);

    dut->woz_img_mounted = 0;
    step_with_sd(); step_with_sd();
    sd_disk[20 + 3] = 0;
    dut->woz_img_mounted = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1 && dut->woz_sync == 0,
          "INFO[3]==0 failed to clear disk_synchronized (sync=%d)", dut->woz_sync);

    // 2) Verify flux_drive 0-DSP proportional cross-track angular phase scaling + unmapped half-track persistence
    dut->reset = 1;
    dut->fd_motor_on = 0; dut->fd_sync_en = 1;
    dut->fd_track_loaded = 1; dut->fd_load_complete = 0; dut->fd_bit_count = 50200;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    dut->fd_motor_on = 1;
    // Spin up 5.25" drive until fd_drive_ready rises (resets bit_position to 0)
    guard = 0;
    while (!dut->fd_drive_ready && guard < 4000000) { tick(); guard++; }
    CHECK(dut->fd_drive_ready == 1, "flux_drive failed to reach drive_ready");
    // Advance spindle to ~75% of Track A (37,650 / 50,200 bits; 56 clocks/bit)
    guard = 0;
    while (dut->fd_bit_pos < 37650 && guard < 3000000) { tick(); guard++; }
    CHECK(dut->fd_bit_pos == 37650, "Expected fd_bit_pos=37650, got %u", dut->fd_bit_pos);

    // Simulate stepping across an unmapped half-track (TRACK_BIT_COUNT=0, TRACK_LOADED=0) for 10 bit cells (560 clks)
    dut->fd_track_loaded = 0;
    dut->fd_bit_count = 0;
    for (int i = 0; i < 560; i++) tick();
    uint32_t pos_mid_seek = dut->fd_bit_pos;
    CHECK(pos_mid_seek >= 37659 && pos_mid_seek <= 37661,
          "Spindle froze during !TRACK_LOADED unmapped seek: pos=%u (exp ~37660)", pos_mid_seek);

    // Arrive on synchronized Track B with different bit count (51,400 bits/rev)
    dut->fd_bit_count = 51400;
    dut->fd_track_loaded = 1;
    dut->fd_load_complete = 1;
    tick();
    dut->fd_load_complete = 0;
    // Allow 36 clocks (< 1 bit cell) for the 34-clock 0-DSP proportional divider to finish
    for (int i = 0; i < 36; i++) tick();
    uint32_t exp_scaled = (uint32_t)(((uint64_t)pos_mid_seek * 51400ULL) / 50200ULL);
    int32_t diff = (int32_t)dut->fd_bit_pos - (int32_t)exp_scaled;
    CHECK(diff >= 0 && diff <= 2,
          "INFO[3] proportional cross-track phase mismatch: got %u exp %u (unscaled would be %u)",
          dut->fd_bit_pos, exp_scaled, pos_mid_seek);

    // 3) Verify 400K single-sided 3.5" (409,600 B, INFO[37]=1, GCR fmt=0x02, Side 1 TMAP=0xFF) encode/decode/classify
    std::vector<uint8_t> po400(A2_35_SS_IMAGE_SIZE);
    for (size_t b = 0; b < 800; b++)
        for (size_t j = 0; j < 512; j++)
            po400[b * 512 + j] = (uint8_t)((b * 37 + j * 13 + 0x5A) & 0xFF);

    CHECK(iigs_classify(po400.data(), po400.size(), po400.size(), "dsk") == DC_FLOPPY_35,
          "Raw 400K image did not classify as DC_FLOPPY_35");
    std::vector<uint8_t> dc400(84 + A2_35_SS_IMAGE_SIZE);
    size_t dc_len = dc42_build(dc400.data(), dc400.size(), po400.data(), A2_35_SS_IMAGE_SIZE, 0x02, "SS400K");
    CHECK(dc_len == 84 + A2_35_SS_IMAGE_SIZE &&
          iigs_classify(dc400.data(), 128, dc_len, "dc42") == DC_FLOPPY_35,
          "400K DC42 image failed build/classify");

    std::vector<uint8_t> woz400(1536 * 1024);
    size_t w400_sz = a2_po_to_woz35_sized(woz400.data(), woz400.size(), po400.data(), po400.size());
    CHECK(w400_sz > 1536, "a2_po_to_woz35_sized failed on 400K image");
    // INFO[37] (offset 20 + 37 = 57) == 1 (single-sided); TMAP (offset 88) even=0..79, odd=0xFF
    CHECK(woz400[20 + 37] == 1, "400K WOZ2 INFO[37] disk_sides=%u (exp 1)", woz400[20 + 37]);
    bool tmap_ok = true;
    for (int t = 0; t < 80; t++) {
        if (woz400[88 + 2 * t] != (uint8_t)t || woz400[88 + 2 * t + 1] != 0xFF) tmap_ok = false;
    }
    CHECK(tmap_ok, "400K WOZ2 TMAP did not leave Side 1 (odd tracks) unmapped (0xFF)");

    std::vector<uint8_t> roundtrip400(A2_35_SS_IMAGE_SIZE, 0);
    CHECK(a2_woz35_to_po(roundtrip400.data(), woz400.data(), w400_sz) == 1 &&
          memcmp(roundtrip400.data(), po400.data(), A2_35_SS_IMAGE_SIZE) == 0,
          "400K single-sided WOZ2 -> ProDOS round-trip mismatch!");

    std::printf("  PASS: WOZ INFO[3] synchronized cross-track phase scaling & 400K single-sided 3.5\" GCR ($02) round-trip\n");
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
    dut->woz_track_id = 0; dut->woz_active = 0; dut->woz_bit_addr = 0;
    dut->woz_bit_data_in = 0; dut->woz_bit_we = 0; dut->woz_bit_wr_addr = 0;
    dut->fd_motor_on = 0; dut->fd_sync_en = 0; dut->fd_track_loaded = 0;
    dut->fd_load_complete = 0; dut->fd_bit_count = 0;

    std::printf("Running standalone TWGS 0-BRAM & WOZ 16KB/ping-pong unit tests...\n");
    test_twgs_zero_bram_windows();
    test_woz_controller();
    test_woz_sync_phase_and_400k_35();

    delete dut;
    std::printf("woz_tb: TOTAL %llu checks, %d failures -> %s\n",
                (unsigned long long)checks_run, failures, failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
