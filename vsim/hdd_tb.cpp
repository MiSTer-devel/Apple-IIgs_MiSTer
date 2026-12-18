// Standalone Verilator hardware unit test for rtl/hdd.v (Slot 7 ProDOS +
// SmartPort + Extended SmartPort HDD Controller).
//
// Verifies:
//  1. Empty-slot ($FF) vs mounted ($C701=$20,$C703=$00,$C705=$03,$C707=$00,
//     $C7FB=$80, $C7FE=$BF, $C7FF=$0A) ROM visibility.
//  2. Exact-32 MiB (65,536 blocks) wrap fix & >32 MB / >8 GB 32-bit block counts
//     across ProDOS ($FFFF saturation), Std SmartPort (24-bit), and Ext SmartPort (32-bit).
//  3. 4-unit & sparse-unit SmartPort STATUS (unit 0 controller status, unit 1..4
//     device status & 25/26-byte DIB, offline vs write-protected general status bits).
//  4. Std SmartPort (24-bit LBA) & Ext SmartPort (32-bit LBA, 24-bit parmListPtr,
//     24-bit cross-bank dataBufferPtr 05:FF80..06:017F, PBR=$E0 inline call) DMA R/W.
//  5. Error & write-safety guards ($01 BADCMD, $04 BADPCNT, $11 BADUNIT, $21 BADCTL,
//     $27 IOERR, $28 NODRIVE, $2B NOWRITE, $2D BADBLOCK, $2F OFFLINE) + $C0F2 upper-LBA clear.

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

#include "Vhdd.h"
#include "verilated.h"

struct HddHarness {
    Vhdd dut;
    // 16 MB flat 24-bit RAM (banks $00..$FF via map of 64KB pages on demand)
    std::map<uint32_t, uint8_t> ram;
    // Backing store per unit: map of (unit, lba32) -> 512B sector
    std::map<uint64_t, std::vector<uint8_t>> disk;
    uint8_t dmareg = 0x00;

    int sd_busy_unit = -1;
    bool sd_is_write = false;
    int sd_phase = 0; // 0=idle, 1=wait_before_ack, 2=xfer(0..511), 3=post_ack
    int sd_cnt = 0;
    uint32_t latched_lba = 0;
    uint32_t sd_rd_count[4] = {0, 0, 0, 0};
    uint32_t sd_wr_count[4] = {0, 0, 0, 0};

    uint8_t mem_read(uint8_t bank, uint16_t addr) const {
        auto it = ram.find(((uint32_t)bank << 16) | addr);
        return (it == ram.end()) ? 0x00 : it->second;
    }
    void mem_write(uint8_t bank, uint16_t addr, uint8_t val) {
        ram[((uint32_t)bank << 16) | addr] = val;
    }

    HddHarness() {
        dut.CLK_14M = 0;
        dut.phi0 = 0;
        dut.IO_SELECT = 0;
        dut.DEVICE_SELECT = 0;
        dut.RESET = 1;
        dut.A = 0;
        dut.RD = 1;
        dut.D_IN = 0;
        dut.img_mounted = 0;
        dut.img_readonly = 0;
        dut.img_size = 0;
        dut.hps_ram_addr = 0;
        dut.ram_di = 0;
        dut.ram_we = 0;
        dut.sd_ack = 0;
        for (int i = 0; i < 10; i++) tick(i == 4);
        dut.RESET = 0;
        for (int i = 0; i < 10; i++) tick(i % 5 == 4);
    }

    std::vector<uint8_t>& sector_ref(int unit, uint32_t lba) {
        uint64_t key = ((uint64_t)unit << 32) | lba;
        auto& v = disk[key];
        if (v.empty()) {
            v.resize(512);
            for (int i = 0; i < 512; i++)
                v[i] = (uint8_t)((unit * 0x37) ^ (lba * 0x1D) ^ (lba >> 16) ^ i);
        }
        return v;
    }

    void service_sd() {
        dut.ram_we = 0;
        if (sd_phase == 0) {
            for (int u = 0; u < 4; u++) {
                bool rd = (dut.sd_rd >> u) & 1;
                bool wr = (dut.sd_wr >> u) & 1;
                if (rd || wr) {
                    sd_busy_unit = u;
                    sd_is_write = wr;
                    latched_lba = dut.sector;
                    if (rd) sd_rd_count[u]++;
                    if (wr) sd_wr_count[u]++;
                    sd_phase = 1;
                    sd_cnt = 3;
                    break;
                }
            }
        } else if (sd_phase == 1) {
            if (--sd_cnt <= 0) {
                dut.sd_ack = (1u << sd_busy_unit);
                sd_phase = 2;
                sd_cnt = 0;
                if (sd_is_write) {
                    dut.hps_ram_addr = 0;
                }
            }
        } else if (sd_phase == 2) {
            auto& sec = sector_ref(sd_busy_unit, latched_lba);
            if (!sd_is_write) {
                dut.hps_ram_addr = sd_cnt;
                dut.ram_di = sec[sd_cnt];
                dut.ram_we = 1;
                sd_cnt++;
                if (sd_cnt == 512) {
                    sd_phase = 3;
                    sd_cnt = 2;
                }
            } else {
                // ram_do has 1-cycle registered latency from hps_ram_addr
                if (sd_cnt >= 2) {
                    sec[sd_cnt - 2] = dut.ram_do;
                }
                if (sd_cnt < 512) {
                    dut.hps_ram_addr = sd_cnt;
                }
                sd_cnt++;
                if (sd_cnt == 514) {
                    sd_phase = 3;
                    sd_cnt = 2;
                }
            }
        } else if (sd_phase == 3) {
            dut.sd_ack = 0;
            if (--sd_cnt <= 0) {
                sd_phase = 0;
                sd_busy_unit = -1;
            }
        }
    }

    // One CLK_14M cycle; if phi0_en is true, models a 2.8 MHz CPU/DMA bus commit edge.
    void tick(bool phi0_en, bool cpu_driving = false) {
        dut.phi0 = phi0_en ? 1 : 0;
        dut.eval();
        if (dut.DMA && !cpu_driving) {
            uint8_t bank = dut.DMA_BANK_EN ? dut.DMA_BANK : dmareg;
            if (!dut.DMA_WE) {
                dut.D_IN = mem_read(bank, dut.DMA_ADDR);
            }
        }
        dut.eval();
        if (phi0_en && dut.DMA && dut.DMA_WE) {
            uint8_t bank = dut.DMA_BANK_EN ? dut.DMA_BANK : dmareg;
            mem_write(bank, dut.DMA_ADDR, dut.D_OUT);
        }
        service_sd();
        dut.CLK_14M = 1;
        dut.eval();
        dut.CLK_14M = 0;
        dut.phi0 = 0;
        dut.eval();
    }

    void run_dma_to_idle() {
        int guard = 0;
        while (dut.DMA) {
            for (int t = 0; t < 4; t++) tick(false);
            tick(true);
            assert(++guard < 20000 && "DMA timed out");
        }
    }

    void mount_unit(int u, uint64_t size_bytes, bool ro = false) {
        dut.img_size = size_bytes;
        dut.img_readonly = ro ? 1 : 0;
        dut.img_mounted = (1u << u);
        for (int k = 0; k < 8; k++) tick(false);
        dut.img_mounted = 0;
        tick(false);
        if (dut.DMA) run_dma_to_idle();
    }

    uint8_t read_rom(uint8_t off) {
        dut.IO_SELECT = 1;
        dut.DEVICE_SELECT = 0;
        dut.RD = 1;
        dut.A = 0xC700 | off;
        for (int t = 0; t < 4; t++) tick(false, true);
        if (dut.DMA) {
            dut.IO_SELECT = 0;
            run_dma_to_idle();
            dut.IO_SELECT = 1;
            for (int t = 0; t < 4; t++) tick(false, true);
        }
        dut.eval();
        uint8_t v = dut.D_OUT;
        tick(true, true);
        dut.IO_SELECT = 0;
        return v;
    }

    uint8_t io_read(uint8_t reg) {
        dut.IO_SELECT = 0;
        dut.DEVICE_SELECT = 1;
        dut.RD = 1;
        dut.A = 0xC0F0 | (reg & 0xF);
        for (int t = 0; t < 4; t++) tick(false, true);
        if (dut.DMA) {
            dut.DEVICE_SELECT = 0;
            run_dma_to_idle();
            dut.DEVICE_SELECT = 1;
            for (int t = 0; t < 4; t++) tick(false, true);
        }
        dut.eval();
        uint8_t v = dut.D_OUT;
        tick(true, true);
        dut.DEVICE_SELECT = 0;
        if (dut.DMA) run_dma_to_idle();
        return v;
    }

    void io_write(uint8_t reg, uint8_t val) {
        dut.IO_SELECT = 0;
        dut.DEVICE_SELECT = 1;
        dut.RD = 0;
        dut.A = 0xC0F0 | (reg & 0xF);
        dut.D_IN = val;
        for (int t = 0; t < 4; t++) tick(false, true);
        if (dut.DMA) {
            dut.DEVICE_SELECT = 0;
            run_dma_to_idle();
            dut.DEVICE_SELECT = 1;
            dut.D_IN = val;
            for (int t = 0; t < 4; t++) tick(false, true);
        }
        tick(true, true);
        dut.DEVICE_SELECT = 0;
        if (dut.DMA) run_dma_to_idle();
    }

    struct SpResult {
        uint8_t err;
        uint16_t new_ret;
        uint16_t cnt;
    };

    // Simulate JSR $C70D at pbr:call_site (so stacked ret_addr = call_site + 2,
    // inline bytes start at pbr:(call_site + 3) = ret_addr + 1).
    SpResult smartport_call(uint8_t pbr, uint16_t ret_addr) {
        io_write(0x3, pbr);
        io_write(0x4, ret_addr & 0xFF);
        io_write(0x5, (ret_addr >> 8) & 0xFF);
        io_write(0xF, 0x00); // triggers DMA and runs to completion
        SpResult r;
        r.new_ret = (uint16_t)io_read(0xB) | ((uint16_t)io_read(0xC) << 8);
        r.cnt     = (uint16_t)io_read(0xD) | ((uint16_t)io_read(0xE) << 8);
        r.err     = io_read(0xF);
        return r;
    }
};

static int g_pass = 0;
#define CHECK(cond, ...) do { \
    if (!(cond)) { fprintf(stderr, "FAIL [%s:%d]: ", __FILE__, __LINE__); fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); return 1; } \
} while (0)

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    HddHarness h;

    // -------------------------------------------------------------------------
    // Test 1: Empty slot ($FF) vs sparse mount ROM signature
    // -------------------------------------------------------------------------
    CHECK(h.read_rom(0x01) == 0xFF && h.read_rom(0x07) == 0xFF, "Unmounted slot must return $FF");

    // Mount ONLY Unit 1 (Drive 2, exact 32 MiB = 65536 blocks = 33,554,432 bytes!) while Unit 0 is unmounted
    h.mount_unit(1, 33554432ULL, false);
    CHECK(h.read_rom(0x01) == 0x20, "$C701 == $20");
    CHECK(h.read_rom(0x03) == 0x00, "$C703 == $00");
    CHECK(h.read_rom(0x05) == 0x03, "$C705 == $03");
    CHECK(h.read_rom(0x07) == 0x00, "$C707 == $00 (SmartPort signature)");
    CHECK(h.read_rom(0xFB) == 0x80, "$C7FB == $80 (Extended SmartPort ID)");
    CHECK(h.read_rom(0xFE) == 0xBF, "$C7FE == $BF (4 volumes, R/W/Fmt/Status)");
    CHECK(h.read_rom(0xFF) == 0x0A, "$C7FF == $0A (ProDOS entry)");
    printf("PASS 1: Slot 7 SmartPort / Extended SmartPort ROM ID bytes & empty-slot hide\n");
    g_pass++;

    // -------------------------------------------------------------------------
    // Test 2: Exact-32 MiB wrap bug fix + sparse unit enumeration
    // -------------------------------------------------------------------------
    // Unit 0 is unmounted, Unit 1 is exact 32 MiB (65536 blocks = 0x010000).
    // ProDOS STATUS on Unit 0 ($70) -> $28 NODEV, size 0
    h.io_write(0x2, 0x00); // STATUS
    h.io_write(0x3, 0x70); // Unit 0
    CHECK(h.io_read(0x0) == 0x28, "ProDOS unmounted Unit 0 returns $28 NODEV");
    CHECK(h.io_read(0x9) == 0x00 && h.io_read(0xA) == 0x00, "Unmounted size == 0");

    // ProDOS STATUS on Unit 1 ($F0) -> $00 OK, size saturated at $FFFF (NOT wrapped to $0000!)
    h.io_write(0x3, 0xF0); // Unit 1
    CHECK(h.io_read(0x0) == 0x00, "ProDOS mounted Unit 1 returns $00 OK");
    CHECK(h.io_read(0x9) == 0xFF && h.io_read(0xA) == 0xFF, "Exact 32 MiB saturates ProDOS size to $FFFF");

    // SmartPort Controller STATUS (unit=0, code=0) with sparse mount (Unit 1 empty, Unit 2 = 32 MiB)
    // Inline at 00:1001: cmd=$00, parm=0x1100
    h.mem_write(0x00, 0x1001, 0x00);
    h.mem_write(0x00, 0x1002, 0x00);
    h.mem_write(0x00, 0x1003, 0x11);
    // Parm at 00:1100: pcount=3, unit=0, buf=0x1200, code=0x00
    h.mem_write(0x00, 0x1100, 0x03);
    h.mem_write(0x00, 0x1101, 0x00);
    h.mem_write(0x00, 0x1102, 0x00);
    h.mem_write(0x00, 0x1103, 0x12);
    h.mem_write(0x00, 0x1104, 0x00);
    auto r = h.smartport_call(0x00, 0x1000);
    CHECK(r.err == 0x00 && r.new_ret == 0x1003 && r.cnt == 8, "Controller STATUS returns 8 bytes, ret+3");
    CHECK(h.mem_read(0x00, 0x1200) == 0x02, "Sparse Unit 2 mount reports num_devices == 2");

    // SmartPort Unit 1 STATUS (offline gap!) -> $00 OK, gen_status = $E8 (bit 4=0 offline), blocks=0
    h.mem_write(0x00, 0x1101, 0x01);
    r = h.smartport_call(0x00, 0x1000);
    CHECK(r.err == 0x00 && r.cnt == 4, "Offline Unit 1 STATUS succeeds with 4 bytes");
    CHECK(h.mem_read(0x00, 0x1200) == 0xE8, "Offline Unit 1 general status == $E8");
    CHECK(h.mem_read(0x00, 0x1201) == 0 && h.mem_read(0x00, 0x1202) == 0 && h.mem_read(0x00, 0x1203) == 0,
          "Offline Unit 1 block count == 0");

    // SmartPort Unit 2 STATUS -> $00 OK, gen_status = $F8, 24-bit blocks = 0x010000 (exact 32 MiB!)
    h.mem_write(0x00, 0x1101, 0x02);
    r = h.smartport_call(0x00, 0x1000);
    CHECK(r.err == 0x00 && r.cnt == 4, "Unit 2 STATUS returns 4 bytes");
    CHECK(h.mem_read(0x00, 0x1200) == 0xF8, "Online RW Unit 2 general status == $F8");
    CHECK(h.mem_read(0x00, 0x1201) == 0x00 && h.mem_read(0x00, 0x1202) == 0x00 && h.mem_read(0x00, 0x1203) == 0x01,
          "Exact 32 MiB SmartPort block count == 0x010000");
    printf("PASS 2: Exact-32 MiB wrap fix & sparse-unit SmartPort enumeration\n");
    g_pass++;

    // -------------------------------------------------------------------------
    // Test 3: All 4 units mounted (800 KB, 32 MiB, 100 MiB RO, 12 GiB >24-bit!) + Std/Ext DIB
    // -------------------------------------------------------------------------
    h.mount_unit(0, 819200ULL, false);              // Unit 1: 1,600 blocks (0x00000640)
    h.mount_unit(2, 100ULL * 1024 * 1024, true);    // Unit 3: 204,800 blocks (0x00032000), Read-Only!
    h.mount_unit(3, 12ULL * 1024 * 1024 * 1024, false); // Unit 4: 25,165,824 blocks (0x01800000, >8 GiB!)

    // Controller status -> num_devices == 4
    h.mem_write(0x00, 0x1101, 0x00);
    r = h.smartport_call(0x00, 0x1000);
    CHECK(r.err == 0x00 && h.mem_read(0x00, 0x1200) == 0x04, "4 mounted drives -> num_devices == 4");

    // Standard DIB (cmd=$00, code=$03) on Unit 3 (Read-Only 100 MiB)
    h.mem_write(0x00, 0x1101, 0x03);
    h.mem_write(0x00, 0x1104, 0x03); // DIB
    r = h.smartport_call(0x00, 0x1000);
    CHECK(r.err == 0x00 && r.cnt == 25, "Standard DIB returns 25 ($19) bytes");
    CHECK(h.mem_read(0x00, 0x1200) == 0xFC, "Read-Only Unit 3 general status == $FC (bit 2 WP set)");
    CHECK(h.mem_read(0x00, 0x1201) == 0x00 && h.mem_read(0x00, 0x1202) == 0x20 && h.mem_read(0x00, 0x1203) == 0x03,
          "100 MiB 24-bit block count == 0x032000");
    CHECK(h.mem_read(0x00, 0x1204) == 0x08, "DIB ID string length == 8");
    char id_str[17];
    for (int i = 0; i < 16; i++) id_str[i] = (char)h.mem_read(0x00, 0x1205 + i);
    id_str[16] = 0;
    CHECK(strcmp(id_str, "HARDDISK        ") == 0, "DIB ID string == 'HARDDISK        '");
    CHECK(h.mem_read(0x00, 0x1215) == 0x02 && h.mem_read(0x00, 0x1216) == 0x20 &&
          h.mem_read(0x00, 0x1217) == 0x00 && h.mem_read(0x00, 0x1218) == 0x01,
          "DIB type=$02, subtype=$20, version=$0100");

    // Standard STATUS on Unit 4 (12 GiB = 0x01800000 blocks) -> saturates 24-bit to 0xFFFFFF!
    h.mem_write(0x00, 0x1101, 0x04);
    h.mem_write(0x00, 0x1104, 0x00);
    r = h.smartport_call(0x00, 0x1000);
    CHECK(r.err == 0x00 && r.cnt == 4, "Unit 4 Std STATUS returns 4 bytes");
    CHECK(h.mem_read(0x00, 0x1201) == 0xFF && h.mem_read(0x00, 0x1202) == 0xFF && h.mem_read(0x00, 0x1203) == 0xFF,
          "12 GiB drive saturates 24-bit Std SmartPort STATUS to 0xFFFFFF");

    // Extended DIB (cmd=$40, code=$03) on Unit 4 from PBR=$E0, parmList in Bank $03, output in Bank $07!
    // Inline at E0:2001..2005: cmd=$40, parmPtr = 03:4000 (00 40 03 00)
    h.mem_write(0xE0, 0x2001, 0x40);
    h.mem_write(0xE0, 0x2002, 0x00);
    h.mem_write(0xE0, 0x2003, 0x40);
    h.mem_write(0xE0, 0x2004, 0x03);
    h.mem_write(0xE0, 0x2005, 0x00);
    // Ext Parm at 03:4000: pcount=3, unit=4, statusPtr=07:5000 (00 50 07 00), code=$03
    h.mem_write(0x03, 0x4000, 0x03);
    h.mem_write(0x03, 0x4001, 0x04);
    h.mem_write(0x03, 0x4002, 0x00);
    h.mem_write(0x03, 0x4003, 0x50);
    h.mem_write(0x03, 0x4004, 0x07);
    h.mem_write(0x03, 0x4005, 0x00);
    h.mem_write(0x03, 0x4006, 0x03);
    r = h.smartport_call(0xE0, 0x2000);
    CHECK(r.err == 0x00 && r.new_ret == 0x2005 && r.cnt == 26, "Extended DIB returns 26 ($1A) bytes, ret+5");
    CHECK(h.mem_read(0x07, 0x5000) == 0xF8, "Extended DIB gen_status == $F8");
    uint32_t blk32 = (uint32_t)h.mem_read(0x07, 0x5001)
                   | ((uint32_t)h.mem_read(0x07, 0x5002) << 8)
                   | ((uint32_t)h.mem_read(0x07, 0x5003) << 16)
                   | ((uint32_t)h.mem_read(0x07, 0x5004) << 24);
    CHECK(blk32 == 0x01800000U, "Extended DIB reports exact 32-bit block count 0x01800000 (12 GiB)");
    CHECK(h.mem_read(0x07, 0x5005) == 0x08 && h.mem_read(0x07, 0x5019) == 0x01, "Extended DIB tail shifted +1 cleanly");
    printf("PASS 3: 4-unit Standard & Extended SmartPort STATUS/DIB (up to 12 GiB 32-bit blocks)\n");
    g_pass++;

    // -------------------------------------------------------------------------
    // Test 4: Extended SmartPort 32-bit LBA WRITE_BLOCK & READ_BLOCK across bank boundary (05:FF80..06:017F)
    // -------------------------------------------------------------------------
    const uint32_t hi_lba = 0x01234567U; // ~9.5 GiB LBA on Unit 4!
    for (int i = 0; i < 512; i++) {
        uint32_t lin = 0x05FF80U + i;
        h.mem_write((lin >> 16) & 0xFF, lin & 0xFFFF, (uint8_t)((i * 7 + 0xA5) & 0xFF));
    }
    // Inline at 00:3001..3005: cmd=$42 (Ext WRITE_BLOCK), parmPtr=04:3450
    h.mem_write(0x00, 0x3001, 0x42);
    h.mem_write(0x00, 0x3002, 0x50);
    h.mem_write(0x00, 0x3003, 0x34);
    h.mem_write(0x00, 0x3004, 0x04);
    h.mem_write(0x00, 0x3005, 0x00);
    // Ext Parm at 04:3450: pcount=3, unit=4, bufPtr=05:FF80, blk=0x01234567
    h.mem_write(0x04, 0x3450, 0x03);
    h.mem_write(0x04, 0x3451, 0x04);
    h.mem_write(0x04, 0x3452, 0x80);
    h.mem_write(0x04, 0x3453, 0xFF);
    h.mem_write(0x04, 0x3454, 0x05);
    h.mem_write(0x04, 0x3455, 0x00);
    h.mem_write(0x04, 0x3456, 0x67);
    h.mem_write(0x04, 0x3457, 0x45);
    h.mem_write(0x04, 0x3458, 0x23);
    h.mem_write(0x04, 0x3459, 0x01);
    r = h.smartport_call(0x00, 0x3000);
    CHECK(r.err == 0x00 && r.new_ret == 0x3005 && r.cnt == 512, "Ext WRITE_BLOCK 0x01234567 succeeded");

    // Read it back via Ext READ_BLOCK ($41) into 08:FF00..09:00FF!
    h.mem_write(0x00, 0x3001, 0x41);
    h.mem_write(0x04, 0x3452, 0x00);
    h.mem_write(0x04, 0x3453, 0xFF);
    h.mem_write(0x04, 0x3454, 0x08);
    r = h.smartport_call(0x00, 0x3000);
    CHECK(r.err == 0x00 && r.new_ret == 0x3005 && r.cnt == 512, "Ext READ_BLOCK 0x01234567 succeeded");
    for (int i = 0; i < 512; i++) {
        uint32_t lin = 0x08FF00U + i;
        uint8_t got = h.mem_read((lin >> 16) & 0xFF, lin & 0xFFFF);
        uint8_t exp = (uint8_t)((i * 7 + 0xA5) & 0xFF);
        if (got != exp) {
            fprintf(stderr, "Mismatch at byte %d: got %02X exp %02X\n", i, got, exp);
            return 1;
        }
    }

    // Also verify Standard SmartPort 24-bit LBA (>32 MB: block 0x02ABCD on Unit 3 RO) READ_BLOCK ($01)
    h.mem_write(0x00, 0x3101, 0x01);
    h.mem_write(0x00, 0x3102, 0x00);
    h.mem_write(0x00, 0x3103, 0x32);
    h.mem_write(0x00, 0x3200, 0x03);
    h.mem_write(0x00, 0x3201, 0x03); // Unit 3 (100 MiB = 0x032000 blocks)
    h.mem_write(0x00, 0x3202, 0x00);
    h.mem_write(0x00, 0x3203, 0x60); // 00:6000
    h.mem_write(0x00, 0x3204, 0xCD);
    h.mem_write(0x00, 0x3205, 0xAB);
    h.mem_write(0x00, 0x3206, 0x02); // LBA 0x02ABCD
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x00 && r.new_ret == 0x3103 && r.cnt == 512, "Std READ_BLOCK 24-bit LBA 0x02ABCD succeeded");
    auto& exp_sec = h.sector_ref(2, 0x02ABCDU);
    for (int i = 0; i < 512; i++) {
        CHECK(h.mem_read(0x00, 0x6000 + i) == exp_sec[i], "Std READ_BLOCK 24-bit data matches");
    }

    // Verify legacy 16-bit ProDOS $C0F2 write clears upper LBA bits [31:16] left by SmartPort!
    h.io_write(0x2, 0x01); // PRODOS_COMMAND_READ (must zero reg_block_2/3!)
    h.io_write(0x3, 0x70); // Unit 0
    h.io_write(0x4, 0x00);
    h.io_write(0x5, 0x70);
    h.io_write(0x6, 0x05);
    h.io_write(0x7, 0x00); // Block 0x0005 (NOT 0x01020005!)
    CHECK(h.io_read(0x0) == 0x00, "ProDOS READ block 5 after 32-bit SmartPort succeeds");
    auto& exp_p5 = h.sector_ref(0, 0x00000005U);
    for (int i = 0; i < 512; i++) {
        CHECK(h.mem_read(0x00, 0x7000 + i) == exp_p5[i], "ProDOS READ cleared upper LBA bits cleanly");
    }
    printf("PASS 4: 24/32-bit LBA R/W, cross-bank 24-bit DMA, and $C0F2 upper-LBA clear\n");
    g_pass++;

    // -------------------------------------------------------------------------
    // Test 5: Write-protection, bounds checks, and full SmartPort error matrix
    // -------------------------------------------------------------------------
    uint32_t wr_before = h.sd_wr_count[2];
    // Write to Read-Only Unit 3 via SmartPort ($02) -> $2B NOWRITE, zero SD writes!
    h.mem_write(0x00, 0x3101, 0x02); // WRITE_BLOCK
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x2B && h.sd_wr_count[2] == wr_before, "SmartPort WRITE to RO Unit 3 returns $2B NOWRITE");

    // FORMAT on Read-Only Unit 3 ($03) -> $2B NOWRITE; on RW Unit 1 -> $00 OK
    h.mem_write(0x00, 0x3101, 0x03);
    h.mem_write(0x00, 0x3200, 0x01); // parmCount = 1
    h.mem_write(0x00, 0x3201, 0x03); // Unit 3 (RO)
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x2B, "SmartPort FORMAT on RO Unit 3 returns $2B NOWRITE");
    h.mem_write(0x00, 0x3201, 0x01); // Unit 1 (RW)
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x00, "SmartPort FORMAT on RW Unit 1 returns $00 OK");

    // Out-of-range block on Unit 1 (1,600 blocks = 0x0640 -> block 0x0640 is out of bounds!)
    h.mem_write(0x00, 0x3101, 0x01);
    h.mem_write(0x00, 0x3200, 0x03);
    h.mem_write(0x00, 0x3201, 0x01);
    h.mem_write(0x00, 0x3204, 0x40);
    h.mem_write(0x00, 0x3205, 0x06);
    h.mem_write(0x00, 0x3206, 0x00);
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x2D, "SmartPort out-of-range LBA returns $2D BADBLOCK");

    // ProDOS out-of-range block on Unit 0 -> $27 IOERR
    h.io_write(0x2, 0x01);
    h.io_write(0x3, 0x70);
    h.io_write(0x6, 0x40);
    h.io_write(0x7, 0x06);
    CHECK(h.io_read(0x0) == 0x27, "ProDOS out-of-range block returns $27 IOERR");

    // Unit 0 on READ_BLOCK -> $11 BADUNIT; Unit 5 -> $28 NODRIVE
    h.mem_write(0x00, 0x3201, 0x00);
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x11, "SmartPort READ on unit 0 returns $11 BADUNIT");
    h.mem_write(0x00, 0x3201, 0x05);
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x28, "SmartPort READ on unit 5 returns $28 NODRIVE");

    // Bad parmCount -> $04 BADPCNT
    h.mem_write(0x00, 0x3200, 0x02);
    h.mem_write(0x00, 0x3201, 0x01);
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x04, "Wrong parmCount returns $04 BADPCNT");

    // Bad cmdNum ($06 Std, $47 Ext) -> $01 BADCMD, while still advancing ret_addr by +3 / +5!
    h.mem_write(0x00, 0x3101, 0x06);
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x01 && r.new_ret == 0x3103, "Std unknown cmd $06 returns $01 BADCMD, ret+3");
    h.mem_write(0x00, 0x3101, 0x47);
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x01 && r.new_ret == 0x3105, "Ext unknown cmd $47 returns $01 BADCMD, ret+5");

    // CONTROL ($04) code=$00 -> $00 OK, code=$99 -> $21 BADCTL; INIT ($05) -> $00 OK
    h.mem_write(0x00, 0x3101, 0x04);
    h.mem_write(0x00, 0x3200, 0x03);
    h.mem_write(0x00, 0x3201, 0x01);
    h.mem_write(0x00, 0x3204, 0x00);
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x00, "CONTROL code $00 returns $00 OK");
    h.mem_write(0x00, 0x3204, 0x99);
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x21, "CONTROL code $99 returns $21 BADCTL");

    h.mem_write(0x00, 0x3101, 0x05); // INIT
    h.mem_write(0x00, 0x3200, 0x01);
    h.mem_write(0x00, 0x3201, 0x00);
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x00, "INIT returns $00 OK");

    printf("PASS 5: Full SmartPort & ProDOS error / write-protect / bounds matrix\n");
    g_pass++;

    // -------------------------------------------------------------------------
    // Group 6: Wave 3 Phase 4 — Hot-Swap disk_switched Latch & 16-bit SmartPort DMAREG ($C037)
    // -------------------------------------------------------------------------
    // (a) Remount Unit 0 (SmartPort unit 1) -> STATUS code $00 reports disk_switched (bit 0 = 1) ONCE, then clears!
    h.dut.img_readonly = 0;
    h.dut.img_size = 2000ULL * 512ULL;
    h.dut.img_mounted = 0x01;
    h.tick(false);
    h.dut.img_mounted = 0x00;
    h.tick(false);

    h.mem_write(0x00, 0x3100, 0x20);
    h.mem_write(0x00, 0x3101, 0x00); // Std SmartPort STATUS ($00)
    h.mem_write(0x00, 0x3102, 0x00);
    h.mem_write(0x00, 0x3103, 0x32); // parm list at $3200
    h.mem_write(0x00, 0x3200, 0x03);
    h.mem_write(0x00, 0x3201, 0x01); // unit 1
    h.mem_write(0x00, 0x3202, 0x00);
    h.mem_write(0x00, 0x3203, 0x34); // status buf at $3400
    h.mem_write(0x00, 0x3204, 0x00); // code $00
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x00 && (h.mem_read(0x00, 0x3400) & 0x01) == 0x01,
          "Hot-swap remount must assert SmartPort disk_switched bit 0 (got %02X)", h.mem_read(0x00, 0x3400));
    r = h.smartport_call(0x00, 0x3100);
    CHECK(r.err == 0x00 && (h.mem_read(0x00, 0x3400) & 0x01) == 0x00,
          "Second SmartPort STATUS must see disk_switched cleared (got %02X)", h.mem_read(0x00, 0x3400));

    // (b) Standard 16-bit SmartPort READ_BLOCK ($01) with DMAREG ($C037) = $03 writes sector + reads parm list in Bank $03!
    h.dmareg = 0x03;
    // Inline header right after JSR $C70D still lives in caller PBR ($E0:$3101..$3103)!
    h.mem_write(0xE0, 0x3101, 0x01); // Std READ_BLOCK ($01)
    h.mem_write(0xE0, 0x3102, 0x00);
    h.mem_write(0xE0, 0x3103, 0x32); // parm list at $03:3200 (via DMAREG=$03!)
    h.mem_write(0x03, 0x3200, 0x03);
    h.mem_write(0x03, 0x3201, 0x01); // unit 1
    h.mem_write(0x03, 0x3202, 0x00);
    h.mem_write(0x03, 0x3203, 0x40); // data buffer at $03:4000 (via DMAREG=$03!)
    h.mem_write(0x03, 0x3204, 0x07); // LBA 7
    h.mem_write(0x03, 0x3205, 0x00);
    h.mem_write(0x03, 0x3206, 0x00);
    r = h.smartport_call(0xE0, 0x3100);
    const auto& exp7 = h.sector_ref(0, 7);
    CHECK(r.err == 0x00 && h.mem_read(0x03, 0x4000) == exp7[0] && h.mem_read(0x03, 0x41FF) == exp7[511],
          "Std 16-bit SmartPort READ_BLOCK failed to honor DMAREG=$03 (err=%02X b0=%02X exp=%02X)",
          r.err, h.mem_read(0x03, 0x4000), exp7[0]);
    h.dmareg = 0x00;

    printf("PASS 6: Hot-swap disk_switched latch & Standard 16-bit SmartPort DMAREG ($C037) routing\n");
    g_pass++;

    // -------------------------------------------------------------------------
    // Group 7: Hardware Apple Partition Map (APM) Multi-Partition CD-ROM & ISO-9660 Scanner
    // -------------------------------------------------------------------------
    for (int u = 0; u < 4; u++) h.mount_unit(u, 0);
    h.disk.clear();

    auto write_be32 = [](std::vector<uint8_t>& b, size_t off, uint32_t v) {
        b[off + 0] = (v >> 24) & 0xFF;
        b[off + 1] = (v >> 16) & 0xFF;
        b[off + 2] = (v >> 8)  & 0xFF;
        b[off + 3] = v & 0xFF;
    };
    auto make_pm_entry = [&](uint32_t lba512, uint32_t map_cnt, uint32_t pstart, uint32_t pcnt,
                             const char* pname, const char* ptype) {
        auto& s = h.sector_ref(0, lba512);
        std::fill(s.begin(), s.end(), 0);
        s[0] = 'P'; s[1] = 'M';
        write_be32(s, 4,  map_cnt);
        write_be32(s, 8,  pstart);
        write_be32(s, 12, pcnt);
        std::strncpy(reinterpret_cast<char*>(&s[16]), pname, 32);
        std::strncpy(reinterpret_cast<char*>(&s[48]), ptype, 32);
    };

    // (a) 2048-byte block ("ER" sbBlkSize=0x0800 -> 4x 512B scale) multi-partition CD-ROM on Unit 0:
    //     Entry 1 (LBA 4):  Apple_partition_map
    //     Entry 2 (LBA 8):  Apple_HFS    start=10  (LBA 40)   cnt=200 (800  512B blks)
    //     Entry 3 (LBA 12): Apple_ProDOS start=250 (LBA 1000) cnt=300 (1200 512B blks)
    //     Entry 4 (LBA 16): Apple_PRODOS start=600 (LBA 2400) cnt=150 (600  512B blks)
    {
        auto& er = h.sector_ref(0, 0);
        std::fill(er.begin(), er.end(), 0);
        er[0] = 'E'; er[1] = 'R';
        er[2] = 0x08; er[3] = 0x00; // 2048-byte logical blocks
        write_be32(er, 4, 1000);
        make_pm_entry(4,  4, 1,   4,   "Apple",       "Apple_partition_map");
        make_pm_entry(8,  4, 10,  200, "Mac_HFS",     "Apple_HFS");
        make_pm_entry(12, 4, 250, 300, "GO_ProDOS_1", "Apple_ProDOS");
        make_pm_entry(16, 4, 600, 150, "GO_ProDOS_2", "Apple_PRODOS");
    }
    // Mount with img_readonly=0: hardware APM scanner must still force read-only ($FC) on parent + children!
    h.mount_unit(0, 4000ULL * 512ULL, /*ro=*/false);

    auto check_sp_status = [&](uint8_t sp_unit, uint8_t& out_stat, uint32_t& out_blks) -> uint8_t {
        h.mem_write(0x00, 0x3100, 0x20);
        h.mem_write(0x00, 0x3101, 0x40); // Ext STATUS ($40)
        h.mem_write(0x00, 0x3102, 0x00);
        h.mem_write(0x00, 0x3103, 0x32);
        h.mem_write(0x00, 0x3104, 0x00);
        h.mem_write(0x00, 0x3105, 0x00);
        h.mem_write(0x00, 0x3200, 0x03);
        h.mem_write(0x00, 0x3201, sp_unit);
        h.mem_write(0x00, 0x3202, 0x00);
        h.mem_write(0x00, 0x3203, 0x34);
        h.mem_write(0x00, 0x3204, 0x00);
        h.mem_write(0x00, 0x3205, 0x00);
        h.mem_write(0x00, 0x3206, 0x00); // code $00
        auto sr = h.smartport_call(0x00, 0x3100);
        out_stat = h.mem_read(0x00, 0x3400);
        out_blks = (uint32_t)h.mem_read(0x00, 0x3401) |
                   ((uint32_t)h.mem_read(0x00, 0x3402) << 8) |
                   ((uint32_t)h.mem_read(0x00, 0x3403) << 16) |
                   ((uint32_t)h.mem_read(0x00, 0x3404) << 24);
        return sr.err;
    };

    uint8_t st1 = 0, st2 = 0, st3 = 0, st4 = 0;
    uint32_t bk1 = 0, bk2 = 0, bk3 = 0, bk4 = 0;
    CHECK(check_sp_status(1, st1, bk1) == 0x00 && (st1 & 0xFE) == 0xFC && bk1 == 1200,
          "APM Unit 1 expected ProDOS_1 (RO $FC, 1200 blks), got stat=%02X blks=%u", st1, bk1);
    CHECK(check_sp_status(2, st2, bk2) == 0x00 && (st2 & 0xFE) == 0xFC && bk2 == 600,
          "APM Unit 2 (virtual child) expected ProDOS_2 (RO $FC, 600 blks), got stat=%02X blks=%u", st2, bk2);
    CHECK(check_sp_status(3, st3, bk3) == 0x00 && (st3 & 0xFE) == 0xFC && bk3 == 800,
          "APM Unit 3 (virtual child) expected HFS (RO $FC, 800 blks), got stat=%02X blks=%u", st3, bk3);
    CHECK(check_sp_status(4, st4, bk4) == 0x28,
          "APM Unit 4 (> sp_num_devices=3) expected $28 NODRIVE");

    // Verify SmartPort READ_BLOCK across parent (Unit 1) and virtual children (Units 2 & 3)
    // all route to physical SD 0 with their respective 512B LBA offsets (1000, 2400, 40)!
    auto sp_read_u = [&](uint8_t sp_unit, uint32_t lba) -> uint8_t {
        h.mem_write(0x00, 0x3101, 0x01); // Std READ_BLOCK ($01)
        h.mem_write(0x00, 0x3102, 0x00);
        h.mem_write(0x00, 0x3103, 0x32);
        h.mem_write(0x00, 0x3200, 0x03);
        h.mem_write(0x00, 0x3201, sp_unit);
        h.mem_write(0x00, 0x3202, 0x00);
        h.mem_write(0x00, 0x3203, 0x42); // buf $00:4200
        h.mem_write(0x00, 0x3204, lba & 0xFF);
        h.mem_write(0x00, 0x3205, (lba >> 8) & 0xFF);
        h.mem_write(0x00, 0x3206, (lba >> 16) & 0xFF);
        return h.smartport_call(0x00, 0x3100).err;
    };
    uint32_t rd1_before = h.sd_rd_count[1], rd2_before = h.sd_rd_count[2];
    const auto& exp_u1 = h.sector_ref(0, 1000 + 5);
    const auto& exp_u2 = h.sector_ref(0, 2400 + 9);
    const auto& exp_u3 = h.sector_ref(0, 40 + 3);
    CHECK(sp_read_u(1, 5) == 0x00 && h.mem_read(0x00, 0x4200) == exp_u1[0] && h.mem_read(0x00, 0x43FF) == exp_u1[511],
          "APM Unit 1 LBA 5 failed to map to physical SD 0 LBA 1005");
    CHECK(sp_read_u(2, 9) == 0x00 && h.mem_read(0x00, 0x4200) == exp_u2[0] && h.mem_read(0x00, 0x43FF) == exp_u2[511],
          "APM child Unit 2 LBA 9 failed to map to physical SD 0 LBA 2409");
    CHECK(sp_read_u(3, 3) == 0x00 && h.mem_read(0x00, 0x4200) == exp_u3[0] && h.mem_read(0x00, 0x43FF) == exp_u3[511],
          "APM child Unit 3 LBA 3 failed to map to physical SD 0 LBA 43");
    CHECK(h.sd_rd_count[1] == rd1_before && h.sd_rd_count[2] == rd2_before,
          "Virtual child reads leaked sd_rd onto physical SD 1/2!");

    // Verify partition boundary enforcement & read-only lock on virtual child Unit 2
    CHECK(sp_read_u(2, 600) == 0x2D, "APM child Unit 2 out-of-range LBA 600 must return $2D BADBLOCK");
    h.mem_write(0x00, 0x3101, 0x02); // Std WRITE_BLOCK ($02)
    h.mem_write(0x00, 0x3201, 0x02); // Unit 2
    h.mem_write(0x00, 0x3204, 0x00);
    h.mem_write(0x00, 0x3205, 0x00);
    h.mem_write(0x00, 0x3206, 0x00);
    CHECK(h.smartport_call(0x00, 0x3100).err == 0x2B, "APM child Unit 2 WRITE_BLOCK must return $2B NOWRITE");

    // Mount real 500-block RW image on Unit 3 (SmartPort Unit 4), then unmount parent Unit 0:
    // Units 1..3 must go offline ($E8) while Unit 4 stays online RW ($F8, 500 blocks)!
    h.mount_unit(3, 500ULL * 512ULL, /*ro=*/false);
    h.mount_unit(0, 0);
    CHECK(check_sp_status(1, st1, bk1) == 0x00 && (st1 & 0xFE) == 0xE8 && bk1 == 0, "Unmounted APM parent Unit 1 not offline");
    CHECK(check_sp_status(2, st2, bk2) == 0x00 && (st2 & 0xFE) == 0xE8 && bk2 == 0, "Detached APM child Unit 2 not offline");
    CHECK(check_sp_status(3, st3, bk3) == 0x00 && (st3 & 0xFE) == 0xE8 && bk3 == 0, "Detached APM child Unit 3 not offline");
    CHECK(check_sp_status(4, st4, bk4) == 0x00 && (st4 & 0xFE) == 0xF8 && bk4 == 500, "Unrelated real Unit 4 disturbed by parent unmount");

    // (b) Pure ISO-9660 image ("\x01CD001" at LBA 64, non-APM) mounted with ro=false -> auto-locked RO ($FC)!
    h.mount_unit(3, 0);
    h.disk.clear();
    {
        auto& pvd = h.sector_ref(0, 64);
        pvd[0] = 0x01; pvd[1] = 'C'; pvd[2] = 'D'; pvd[3] = '0'; pvd[4] = '0'; pvd[5] = '1';
    }
    h.mount_unit(0, 200ULL * 512ULL, /*ro=*/false);
    CHECK(check_sp_status(1, st1, bk1) == 0x00 && (st1 & 0xFE) == 0xFC && bk1 == 200,
          "ISO-9660 PVD image must auto-lock read-only ($FC, 200 blks), got stat=%02X blks=%u", st1, bk1);
    CHECK(check_sp_status(2, st2, bk2) == 0x28,
          "ISO-9660 non-APM image must not create virtual child units (sp_num_devices=1)");

    printf("PASS 7: Hardware APM 2048B/512B multi-partition virtual child routing & ISO-9660 read-only lock\n");
    g_pass++;

    printf("\nALL %d HDD / EXTENDED SMARTPORT UNIT TEST GROUPS PASSED!\n", g_pass);
    return 0;
}
