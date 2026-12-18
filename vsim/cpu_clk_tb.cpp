#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include "Vcpu_clk_top.h"
#include "verilated.h"

static int g_failures = 0;
#define CHECK(cond, fmt, ...) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        g_failures++; \
    } \
} while (0)

struct CpuClkHarness {
    Vcpu_clk_top dut;
    uint8_t ram[1 << 24];

    CpuClkHarness() {
        std::memset(&ram[0], 0, sizeof(ram));
        dut.clk = 0;
        dut.reset = 1;
        dut.cpu_cold_rst = 1;
        dut.cpu_ce = 1;
        dut.cpu_rdy = 1;
        dut.cpu_irq_n = 1;
        dut.cpu_nmi_n = 1;
        dut.cpu_abort_n = 1;
        dut.cpu_din = 0;
        dut.cd_cyareg = 0x80;
        dut.cd_bank = 0x00;
        dut.cd_shadow = 0x08;
        dut.cd_addr = 0x1000;
        dut.cd_io = 0;
        dut.cd_we = 0;
        dut.cd_valid = 1;
        dut.cd_rom = 0;
        dut.cd_rom_sel = 0;
        dut.cd_fast_thresh = 4;
        dut.cd_dma = 0;
        dut.cd_slot = 0;
        dut.cd_zipfast = 0;
        dut.zip_wr_stb = 0;
        dut.zip_wr_addr = 0;
        dut.zip_wr_data = 0;
        dut.zip_rd_addr = 0;
        dut.zip_delay_active = 0;
        dut.zip_host_speed = 0;
    }

    void step_cpu() {
        dut.clk = 0;
        dut.eval();
        uint32_t a = dut.cpu_addr & 0xFFFFFF;
        bool valid = dut.cpu_vpa || dut.cpu_vda;
        bool is_wr = !dut.cpu_we_n;
        uint8_t wdata = dut.cpu_dout;
        dut.cpu_din = ram[a];
        dut.eval();
        if (valid && is_wr) {
            ram[a] = wdata;
        }
        dut.clk = 1;
        dut.eval();
    }

    void step_raw() {
        dut.clk = 0;
        dut.eval();
        dut.clk = 1;
        dut.eval();
    }

    void reset_all(bool cold = true) {
        dut.reset = 1;
        dut.cpu_cold_rst = cold ? 1 : 0;
        for (int i = 0; i < 8; i++) step_cpu();
        dut.reset = 0;
        dut.cpu_cold_rst = 0;
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* hp = new CpuClkHarness();
    auto& h = *hp;

    // -------------------------------------------------------------------------
    // Test 1: 65C816 Emulation Mode (E=1, DL=0) Direct-Page Wrapping:
    //   - LDA ($FF)    [$B2 $FF] MUST read pointer from $00FF and $0000 (NOT $0100!)
    //   - LDA ($FF),Y  [$B1 $FF] MUST read pointer from $00FF and $0000 (NOT $0100!)
    //   - LDA [$FF]    [$A7 $FF] MUST read 24-bit pointer from $00FF, $0100, $0101!
    //   - LDA [$FF],Y  [$B7 $FF] MUST read 24-bit pointer from $00FF, $0100, $0101!
    //   - Bruce Clark 65C816 Decimal SBC invalid BCD: 0x00 - 0x0B (C=1) == 0x9F!
    // -------------------------------------------------------------------------
    h.ram[0x00FFFC] = 0x00;
    h.ram[0x00FFFD] = 0x80; // Reset vector -> $8000

    // Set up DP pointer bytes:
    // $00FF = $00, $0000 = $20 (wrapped 16-bit target = $2000 -> holds $5A)
    // $0100 = $30, $0101 = $02 (unwrapped 16-bit = $3000 -> holds $EE; 24-bit = $02:3000 -> holds $C3)
    h.ram[0x0000FF] = 0x00;
    h.ram[0x000000] = 0x20;
    h.ram[0x000100] = 0x30;
    h.ram[0x000101] = 0x02;
    h.ram[0x002000] = 0x5A;
    h.ram[0x002001] = 0x6B;
    h.ram[0x003000] = 0xEE;
    h.ram[0x023000] = 0xC3;
    h.ram[0x023001] = 0xD4;

    uint16_t pc = 0x8000;
    auto emit = [&](uint8_t b) { h.ram[pc++] = b; };
    emit(0xA0); emit(0x01);             // LDY #$01
    emit(0xB2); emit(0xFF);             // LDA ($FF)    -> [$2000] = $5A
    emit(0x8D); emit(0x00); emit(0x40); // STA $4000
    emit(0xB1); emit(0xFF);             // LDA ($FF),Y  -> [$2001] = $6B
    emit(0x8D); emit(0x01); emit(0x40); // STA $4001
    emit(0xA7); emit(0xFF);             // LDA [$FF]    -> [$02:3000] = $C3
    emit(0x8D); emit(0x02); emit(0x40); // STA $4002
    emit(0xB7); emit(0xFF);             // LDA [$FF],Y  -> [$02:3001] = $D4
    emit(0x8D); emit(0x03); emit(0x40); // STA $4003
    // Bruce Clark 65C816 invalid BCD SBC: SED; SEC; LDA #$00; SBC #$0B -> $9F; CLD
    emit(0xF8);                         // SED
    emit(0x38);                         // SEC
    emit(0xA9); emit(0x00);             // LDA #$00
    emit(0xE9); emit(0x0B);             // SBC #$0B
    emit(0x8D); emit(0x04); emit(0x40); // STA $4004
    emit(0xD8);                         // CLD
    emit(0xEA); emit(0xEA);             // NOP; NOP (test VPA=0 on cycle 2 even with IRQ pending!)
    emit(0x4C); emit(0x22); emit(0x80); // JMP self

    h.reset_all();
    for (int i = 0; i < 120; i++) h.step_cpu();

    CHECK(h.ram[0x4000] == 0x5A, "E=1 DL=0 LDA ($FF) failed to wrap to $0000: got 0x%02X", h.ram[0x4000]);
    CHECK(h.ram[0x4001] == 0x6B, "E=1 DL=0 LDA ($FF),Y failed to wrap to $0000: got 0x%02X", h.ram[0x4001]);
    CHECK(h.ram[0x4002] == 0xC3, "E=1 DL=0 LDA [$FF] falsely wrapped: got 0x%02X", h.ram[0x4002]);
    CHECK(h.ram[0x4003] == 0xD4, "E=1 DL=0 LDA [$FF],Y falsely wrapped: got 0x%02X", h.ram[0x4003]);
    CHECK(h.ram[0x4004] == 0x9F, "65C816 BCD 0x00 - 0x0B expected 0x9F, got 0x%02X", h.ram[0x4004]);

    // Test VPA/VDA on NOP cycle 2 while IRQ_N=0 and I=0: cycle 2 of NOP MUST have VPA=0, VDA=0!
    pc = 0x8100;
    h.ram[0x00FFFC] = 0x00; h.ram[0x00FFFD] = 0x81;
    h.ram[0x00FFFE] = 0x50; h.ram[0x00FFFF] = 0x81;
    emit(0x58); // CLI
    emit(0xEA); // NOP
    emit(0xEA); // NOP
    h.ram[0x8150] = 0x40; // RTI
    h.dut.cpu_irq_n = 1;
    h.reset_all();
    // Run reset sequence (8 cycles) + CLI fetch (1) + CLI internal (1)
    while (!(h.dut.cpu_vpa && h.dut.cpu_vda && (h.dut.cpu_addr & 0xFFFF) == 0x8101)) h.step_cpu();
    // Assert IRQ_N=0 during NOP opcode fetch at $8101 so IRQ_ACTIVE is 1 during NOP cycle 2!
    h.dut.cpu_irq_n = 0;
    h.step_cpu(); // completes NOP opcode fetch, enters NOP cycle 2
    CHECK(h.dut.cpu_vpa == 0 && h.dut.cpu_vda == 0,
          "NOP cycle 2 with pending IRQ falsely asserted VPA=%d VDA=%d!",
          h.dut.cpu_vpa, h.dut.cpu_vda);
    h.step_cpu(); // completes NOP cycle 2, enters Hardware IRQ Cycle 1 (GotInterrupt=1, STATE=0)
    CHECK(h.dut.cpu_vpa == 0 && h.dut.cpu_vda == 0,
          "Hardware IRQ cycle 1 falsely asserted VPA=%d VDA=%d!",
          h.dut.cpu_vpa, h.dut.cpu_vda);
    h.dut.cpu_irq_n = 1;

    // -------------------------------------------------------------------------
    // Test 2: Clock Divider Hardware Accuracy
    //   - CYAREG[4]=1 (all-bank shadow) slows $02:$C03D I/O and $02:$0400 TXT1 write to 1 MHz sync
    //   - shadow[6]=1 inhibits $02:$C03D I/O slowdown (fast RAM!)
    //   - ROM1 (rom_select=1) does NOT slow down $00:$0800 TXT2 writes
    //   - External slot access (cd_slot=1) slows to 1 MHz even at native 2.86 MHz
    //   - 14.32 MHz (fast_thresh=0) -> native (fast_thresh=4) combinational downshift suppresses 1-tick fire!
    // -------------------------------------------------------------------------
    auto measure_cycle_ticks = [&]() -> int {
        int ticks = 0;
        for (int i = 0; i < 40; i++) {
            h.step_raw();
            ticks++;
            if (h.dut.cd_ph2_en) return ticks;
        }
        return -1;
    };

    h.dut.reset = 1; h.step_raw(); h.step_raw(); h.dut.reset = 0;
    // Settle 1 fast cycle
    h.dut.cd_cyareg = 0x80; h.dut.cd_bank = 0x02; h.dut.cd_addr = 0x1000;
    h.dut.cd_shadow = 0x08; h.dut.cd_we = 0; h.dut.cd_valid = 1; h.dut.cd_slot = 0;
    h.dut.cd_fast_thresh = 4; h.dut.cd_rom_sel = 0;
    CHECK(measure_cycle_ticks() == 5, "Expected 5-tick fast cycle");

    // Bank $02:$C03D with CYAREG[4]=1 and shadow[6]=0 -> MUST sync to 1 MHz (>= 14 ticks)
    h.dut.cd_cyareg = 0x90; h.dut.cd_bank = 0x02; h.dut.cd_addr = 0xC03D; h.dut.cd_shadow = 0x08;
    int t_cya4_io = measure_cycle_ticks();
    CHECK(t_cya4_io >= 14, "CYAREG[4]=1 bank $02 $C03D failed to sync to 1 MHz (took %d ticks)", t_cya4_io);

    // Bank $02:$C03D with CYAREG[4]=1 and shadow[6]=1 (IOLC inhibited) -> MUST run fast (5 ticks)
    h.dut.cd_shadow = 0x48;
    int t_cya4_inh = measure_cycle_ticks();
    CHECK(t_cya4_inh == 5, "CYAREG[4]=1 + shadow[6]=1 bank $02 $C03D should be fast 5 ticks, got %d", t_cya4_inh);

    // ROM1 (rom_select=1) write to $00:$0800 with shadow[5]=0 -> MUST run fast (5 ticks), whereas ROM3 syncs!
    h.dut.cd_cyareg = 0x80; h.dut.cd_bank = 0x00; h.dut.cd_addr = 0x0800;
    h.dut.cd_shadow = 0x08; h.dut.cd_we = 1; h.dut.cd_rom_sel = 1;
    int t_rom1_txt2 = measure_cycle_ticks();
    CHECK(t_rom1_txt2 == 5, "ROM1 write to $0800 TXT2 falsely slowed down (%d ticks)", t_rom1_txt2);
    h.dut.cd_rom_sel = 0;
    int t_rom3_txt2 = measure_cycle_ticks();
    CHECK(t_rom3_txt2 >= 14, "ROM3 write to $0800 TXT2 failed to sync (%d ticks)", t_rom3_txt2);

    // External slot ROM (cd_slot=1) at native 2.86 MHz -> MUST sync to 1 MHz (>= 14 ticks)
    h.dut.cd_we = 0; h.dut.cd_addr = 0xC700; h.dut.cd_slot = 1;
    int t_slot_nat = measure_cycle_ticks();
    CHECK(t_slot_nat >= 14, "Native external slot ROM failed to sync to 1 MHz (%d ticks)", t_slot_nat);
    h.dut.cd_slot = 0;

    // 14.32 MHz (fast_thresh=0) -> combinational downshift to native (fast_thresh=4, e.g. entering TWGS $BC BRAM)
    h.dut.cd_addr = 0x1000; h.dut.cd_fast_thresh = 0;
    measure_cycle_ticks(); // latches eff_thresh = 0
    CHECK(measure_cycle_ticks() == 1, "Expected 1-tick cycle at 14.32 MHz");
    // Now right after ph2_en, combinational fast_thresh drops to 4 (TWGS BRAM entry): MUST NOT complete in 1 tick!
    h.dut.cd_fast_thresh = 4;
    int t_downshift = measure_cycle_ticks();
    CHECK(t_downshift >= 5, "14.32 MHz -> native downshift completed in %d tick(s) (stale BRAM hazard!)", t_downshift);

    // -------------------------------------------------------------------------
    // Test 3: ZipGS Software Enable ($C05B) & Consecutive $5A Unlock
    // -------------------------------------------------------------------------
    h.dut.reset = 1; h.step_raw(); h.step_raw(); h.dut.reset = 0;
    auto zip_write = [&](uint8_t addr, uint8_t data) {
        h.dut.zip_wr_addr = addr & 7;
        h.dut.zip_wr_data = data;
        h.dut.zip_wr_stb = 1;
        h.step_raw();
        h.dut.zip_wr_stb = 0;
        h.step_raw();
    };
    // 3x $5A interrupted by $00 must reset unlock counter (require 4 CONSECUTIVE $5A writes)
    zip_write(2, 0x5A); zip_write(2, 0x5A); zip_write(2, 0x5A);
    zip_write(2, 0x00);
    zip_write(2, 0x5A);
    CHECK(h.dut.zip_unlocked == 0, "Non-consecutive $5A writes unlocked ZipGS!");
    // 3 more consecutive $5A writes (total 4 consecutive) -> unlocked!
    zip_write(2, 0x5A); zip_write(2, 0x5A); zip_write(2, 0x5A);
    CHECK(h.dut.zip_unlocked == 1, "4 consecutive $5A writes failed to unlock ZipGS!");
    // Default OSD speed is 0 (disabled): writing $C05B (addr 3) MUST enable 7.16 MHz (speed_code == 3)!
    CHECK(h.dut.zip_speed_code == 0, "Expected disabled speed_code == 0");
    zip_write(3, 0x00);
    CHECK(h.dut.zip_accel_en == 1 && h.dut.zip_speed_code == 3,
          "ZipGS $C05B enable stayed at speed_code=%d instead of 3 (7.16 MHz)!", h.dut.zip_speed_code);

    // Verify ZipGS $C05B[3] delay_active & $C05C[7:4] CYAREG[3:0] motor override readback
    h.dut.zip_delay_active = 1;
    h.dut.zip_rd_addr = 3; // $C05B
    h.dut.eval();
    CHECK((h.dut.zip_rd_data & 0x08) == 0x08, "ZipGS $C05B bit 3 must report delay_active=1!");
    h.dut.zip_delay_active = 0;
    h.dut.eval();
    CHECK((h.dut.zip_rd_data & 0x08) == 0x00, "ZipGS $C05B bit 3 must report delay_active=0!");
    zip_write(4, 0x03); // $C05C = Slot 1 + Speaker
    h.dut.cd_cyareg = 0x84; // CYAREG[2] = Slot 6 motor detect enabled -> bit 6 of $C05C
    h.dut.zip_rd_addr = 4; // $C05C
    h.dut.eval();
    CHECK(h.dut.zip_rd_data == 0x43, "ZipGS $C05C read expected 0x43 (with CYAREG[2]), got 0x%02X", h.dut.zip_rd_data);

    // -------------------------------------------------------------------------
    // Test 4: FPI Exact 50-Tick (9-PH2-Cycle) Fast-RAM Refresh, Zero fast_stretch,
    //         Hidden Refresh on ROM & Internal (valid=0) Cycles, and External-Slot Motor Detect
    // -------------------------------------------------------------------------
    h.dut.reset = 1; h.step_raw(); h.step_raw(); h.dut.reset = 0;
    h.dut.cd_cyareg = 0x80; h.dut.cd_bank = 0x00; h.dut.cd_addr = 0x2000;
    h.dut.cd_shadow = 0x08; h.dut.cd_we = 0; h.dut.cd_valid = 1; h.dut.cd_rom = 0;
    h.dut.cd_slot = 0; h.dut.cd_fast_thresh = 4; h.dut.cd_rom_sel = 0;

    // Warm up until the first 10-tick Fast-RAM refresh cycle fires so phase is anchored
    int warm_found = 0;
    for (int i = 0; i < 20; i++) {
        int t = measure_cycle_ticks();
        if (t == 10) { warm_found = 1; break; }
    }
    CHECK(warm_found == 1, "Failed to observe initial 10-tick Fast-RAM refresh cycle");

    // Measure 90 consecutive Fast-RAM cycles (spanning >1000 ticks, crossing a full 912-tick scanline!):
    // MUST be strictly 8x 5-tick + 1x 10-tick = 50 ticks every 9 cycles (total 10 * 50 = 500 ticks),
    // with ZERO 7-tick or 12-tick fast_stretch anomalies!
    int total_ticks_90 = 0;
    bool cadence_ok = true;
    for (int c = 1; c <= 90; c++) {
        int t = measure_cycle_ticks();
        total_ticks_90 += t;
        int expected = (c % 9 == 0) ? 10 : 5;
        if (t != expected) {
            cadence_ok = false;
            CHECK(false, "Fast-RAM cycle %d expected %d ticks, got %d", c, expected, t);
            break;
        }
    }
    CHECK(cadence_ok && total_ticks_90 == 500,
          "90 Fast-RAM cycles expected 500 ticks (exact 50-tick/9-cycle FPI cadence), got %d", total_ticks_90);

    // Hidden refresh on motherboard ROM (cd_rom=1):
    // 40 consecutive ROM cycles (200 ticks = 4 refresh intervals) MUST all take 5 ticks (zero 10-tick stalls)!
    for (int c = 0; c < 40; c++) {
        h.dut.cd_rom   = 1;
        h.dut.cd_valid = (c & 1) ? 1 : 0;
        int t = measure_cycle_ticks();
        if (t != 5) {
            CHECK(false, "Hidden refresh failed on cycle %d (rom=%d valid=%d): took %d ticks",
                  c, h.dut.cd_rom, h.dut.cd_valid, t);
            break;
        }
    }
    h.dut.cd_rom = 0; h.dut.cd_valid = 1;

    // External-slot ("Your Card", cd_io=0) Disk II motor-on detect ($C0E9 on, $C0E8 off with CYAREG[2]=1)
    h.dut.cd_cyareg = 0x84; h.dut.cd_io = 0; h.dut.cd_bank = 0x00; h.dut.cd_addr = 0xC0E9;
    measure_cycle_ticks();
    h.dut.cd_addr = 0x2000;
    int t_motor_slow = measure_cycle_ticks();
    CHECK(h.dut.cd_slow == 1 && t_motor_slow >= 14,
          "External-slot $C0E9 (IO=0) failed to trigger FPI 1 MHz motor slowdown (slow=%d ticks=%d)",
          h.dut.cd_slow, t_motor_slow);
    h.dut.cd_addr = 0xC0E8;
    measure_cycle_ticks();
    h.dut.cd_addr = 0x2000;
    measure_cycle_ticks(); // transition cycle
    CHECK(h.dut.cd_slow == 0 && measure_cycle_ticks() == 5, "External-slot $C0E8 failed to restore 2.8 MHz");

    for (int phase = 0; phase < 28; phase++) {
        h.dut.cd_cyareg = 0x84;
        h.dut.cd_addr = 0xC036;
        h.dut.cd_rom = 1;
        for (int n = 0; n <= (phase % 14); n++) {
            int tf = measure_cycle_ticks();
            CHECK(tf == 5, "Pre-transition fast $C036 cycle expected 5 ticks, got %d", tf);
        }
        h.dut.cd_cyareg = 0x04;
        h.dut.cd_addr = 0xFCB2;
        int t_trans = measure_cycle_ticks();
        CHECK(t_trans >= 8 && t_trans <= 23,
              "Fast->Slow CYAREG[7] transition emitted runt/out-of-range %d-tick cycle at phase %d!",
              t_trans, phase);
        int t_steady = measure_cycle_ticks();
        CHECK(t_steady == 14 || t_steady == 16,
              "Steady 1 MHz cycle after Fast->Slow transition expected 14/16 ticks, got %d", t_steady);
        h.dut.cd_cyareg = 0x84;
        int t_back = measure_cycle_ticks();
        CHECK(t_back >= 5, "Slow->Fast CYAREG[7] transition emitted runt %d-tick cycle!", t_back);
        h.dut.cd_rom = 0;
    }

    // -------------------------------------------------------------------------
    // Test 5: 65C816 Exact Cycle-Level Bus Behavior (WDC W65C816S Table 5-7)
    //   - RTI ($40) in E=1 (6 cycles: 11, 00, 00, 10, 10, 10) & E=0 (7 cycles: 11, 00, 00, 10, 10, 10, 10)
    //   - 8-bit vs 16-bit RMW internal modify cycle address ($2345 vs $2346)
    //   - E=1 page-crossing taken branch cycle-4 unadjusted PCH ({OldPCH, NewPCL})
    //   - Hardware ABORT_N inhibiting write/reg commit and vectoring to $FFF8/$FFE8 with opcode PC
    // -------------------------------------------------------------------------
    h.dut.cpu_ce = 1; h.dut.cpu_rdy = 1; h.dut.cpu_irq_n = 1; h.dut.cpu_nmi_n = 1; h.dut.cpu_abort_n = 1;

    // 5A. Emulation-mode (E=1) RTI cycle-by-cycle check
    std::memset(&h.ram[0], 0, sizeof(h.ram));
    h.ram[0x00FFFC] = 0x00; h.ram[0x00FFFD] = 0x90;
    // At $9000: LDX #$FC; TXS; RTI (stack $01FD=P($35), $01FE=PCL($34), $01FF=PCH($12), $0100=canary $77)
    h.ram[0x01FD] = 0x35; h.ram[0x01FE] = 0x34; h.ram[0x01FF] = 0x12; h.ram[0x0100] = 0x77;
    pc = 0x9000;
    emit(0xA2); emit(0xFC); // LDX #$FC
    emit(0x9A);             // TXS
    emit(0x40);             // RTI @ $9003 -> should land at $00:1234!
    h.ram[0x1234] = 0xEA;   // NOP @ $1234
    h.reset_all();
    while (!((h.dut.cpu_vpa && h.dut.cpu_vda) && (h.dut.cpu_addr & 0xFFFFFF) == 0x009003)) h.step_cpu();
    // Now on Cycle 1 of E=1 RTI ($9003): record 6 cycles + Cycle 1 of next instruction ($1234)
    const uint8_t exp_rti_e1_va[6] = {3, 0, 0, 2, 2, 2};
    for (int c = 0; c < 6; c++) {
        uint8_t va = (h.dut.cpu_vda << 1) | h.dut.cpu_vpa;
        CHECK(va == exp_rti_e1_va[c], "E=1 RTI cycle %d expected VDA:VPA=%d, got %d (addr=0x%06X)",
              c + 1, exp_rti_e1_va[c], va, h.dut.cpu_addr);
        h.step_cpu();
    }
    CHECK(h.dut.cpu_vda == 1 && h.dut.cpu_vpa == 1 && h.dut.cpu_addr == 0x001234,
          "E=1 RTI did not complete in 6 cycles to $00:1234 (addr=0x%06X va=%d%d)",
          h.dut.cpu_addr, h.dut.cpu_vda, h.dut.cpu_vpa);

    // 5B. Native-mode (E=0) RTI cycle-by-cycle check (7 cycles, returning to $02:5678!)
    std::memset(&h.ram[0], 0, sizeof(h.ram));
    h.ram[0x00FFFC] = 0x00; h.ram[0x00FFFD] = 0x91;
    // Stack $01FC=P($30), $01FD=PCL($78), $01FE=PCH($56), $01FF=PBR($02)
    h.ram[0x01FC] = 0x30; h.ram[0x01FD] = 0x78; h.ram[0x01FE] = 0x56; h.ram[0x01FF] = 0x02;
    pc = 0x9100;
    emit(0xA2); emit(0xFB); // LDX #$FB (in E=1, TXS sets SP=$01FB!)
    emit(0x9A);             // TXS -> SP=$01FB
    emit(0x18);             // CLC
    emit(0xFB);             // XCE (E=0, SP remains $01FB)
    emit(0x40);             // RTI @ $9105 -> should land at $02:5678 in 7 cycles!
    h.ram[0x025678] = 0xEA;
    h.reset_all();
    while (!((h.dut.cpu_vpa && h.dut.cpu_vda) && h.dut.cpu_addr == 0x009105)) h.step_cpu();
    const uint8_t exp_rti_e0_va[7] = {3, 0, 0, 2, 2, 2, 2};
    for (int c = 0; c < 7; c++) {
        uint8_t va = (h.dut.cpu_vda << 1) | h.dut.cpu_vpa;
        CHECK(va == exp_rti_e0_va[c], "E=0 RTI cycle %d expected VDA:VPA=%d, got %d (addr=0x%06X)",
              c + 1, exp_rti_e0_va[c], va, h.dut.cpu_addr);
        h.step_cpu();
    }
    CHECK(h.dut.cpu_vda == 1 && h.dut.cpu_vpa == 1 && h.dut.cpu_addr == 0x025678,
          "E=0 RTI did not complete in 7 cycles to $02:5678 (addr=0x%06X va=%d%d)",
          h.dut.cpu_addr, h.dut.cpu_vda, h.dut.cpu_vpa);

    // 5C. 8-bit RMW internal modify cycle address ($2345, NOT $2346) & E=1 page-crossing branch cycle-4 OldPCH
    std::memset(&h.ram[0], 0, sizeof(h.ram));
    h.ram[0x00FFFC] = 0xF8; h.ram[0x00FFFD] = 0x80; // start at $80F8
    h.ram[0x2345] = 0x41;
    pc = 0x80F8;
    emit(0xEE); emit(0x45); emit(0x23); // $80F8: INC $2345 (6 cycles in 8-bit: C1 op, C2 aal, C3 aah, C4 rd $2345, C5 IO $2345, C6 wr $2345)
    emit(0x80); emit(0x14);             // $80FB: BRA +$14 -> PC+2=$80FD, target=$8111 (crosses $80->$81 in E=1 -> 4 cycles; C4 addr=$8011!)
    h.ram[0x8111] = 0xEA;
    h.reset_all();
    while (!((h.dut.cpu_vpa && h.dut.cpu_vda) && h.dut.cpu_addr == 0x0080F8)) h.step_cpu();
    h.step_cpu(); // C2: AAL
    h.step_cpu(); // C3: AAH
    h.step_cpu(); // C4: Read $2345
    CHECK(h.dut.cpu_vda == 1 && h.dut.cpu_addr == 0x002345, "INC $2345 C4 read addr mismatch: 0x%06X", h.dut.cpu_addr);
    h.step_cpu(); // C5: Internal modify cycle (VDA=0, VPA=0) -> MUST hold $002345, NOT $002346!
    CHECK(h.dut.cpu_vda == 0 && h.dut.cpu_vpa == 0 && h.dut.cpu_addr == 0x002345,
          "8-bit INC $2345 internal cycle C5 drove 0x%06X instead of 0x002345!", h.dut.cpu_addr);
    h.step_cpu(); // C6: Write $2345
    h.step_cpu(); // BRA C1 ($80FB)
    CHECK(h.ram[0x2345] == 0x42 && h.dut.cpu_addr == 0x0080FB, "INC $2345 write/next PC failed");
    h.step_cpu(); // BRA C2 ($80FC, offset)
    h.step_cpu(); // BRA C3 ($80FD, internal)
    h.step_cpu(); // BRA C4 (E=1 page-cross internal: MUST drive unadjusted PCH $80 with new PCL $11 = $008011!)
    CHECK(h.dut.cpu_vda == 0 && h.dut.cpu_vpa == 0 && h.dut.cpu_addr == 0x008011,
          "E=1 page-cross BRA C4 drove 0x%06X instead of unadjusted 0x008011!", h.dut.cpu_addr);
    h.step_cpu(); // Next C1 ($8111)
    CHECK(h.dut.cpu_vda == 1 && h.dut.cpu_vpa == 1 && h.dut.cpu_addr == 0x008111,
          "E=1 page-cross BRA did not land on 0x008111 (got 0x%06X)", h.dut.cpu_addr);

    // 5D. Hardware ABORT_N mid-instruction test (aborts STA $4500: memory untouched, pushes $9202, vectors to $FFF8!)
    std::memset(&h.ram[0], 0, sizeof(h.ram));
    h.ram[0x00FFFC] = 0x00; h.ram[0x00FFFD] = 0x92;
    h.ram[0x00FFF8] = 0x80; h.ram[0x00FFF9] = 0x92; // E=1 ABORT vector -> $9280
    h.ram[0x4500] = 0xAA; // sentinel — must NOT be overwritten by aborted STA $4500!
    pc = 0x9200;
    emit(0xA9); emit(0x55);             // $9200: LDA #$55
    emit(0x8D); emit(0x00); emit(0x45); // $9202: STA $4500 (will be ABORTed!)
    h.ram[0x9280] = 0x68;               // $9280: PLA (P)
    h.ram[0x9281] = 0x68;               // $9281: PLA (PCL -> should be $02!)
    h.ram[0x9282] = 0x8D;  h.ram[0x9283] = 0x10; h.ram[0x9284] = 0x45; // STA $4510
    h.ram[0x9285] = 0x68;               // $9285: PLA (PCH -> should be $92!)
    h.ram[0x9286] = 0x8D;  h.ram[0x9287] = 0x11; h.ram[0x9288] = 0x45; // STA $4511
    h.ram[0x9289] = 0x4C;  h.ram[0x928A] = 0x89; h.ram[0x928B] = 0x92; // JMP self
    h.reset_all();
    while (!((h.dut.cpu_vpa && h.dut.cpu_vda) && h.dut.cpu_addr == 0x009202)) h.step_cpu();
    // Step into cycle 2 of STA $4500 and pulse ABORT_N low!
    h.step_cpu();
    h.dut.cpu_abort_n = 0;
    h.step_cpu();
    h.dut.cpu_abort_n = 1;
    for (int i = 0; i < 40; i++) h.step_cpu();
    CHECK(h.ram[0x4500] == 0xAA, "ABORTed STA $4500 modified memory (got 0x%02X)!", h.ram[0x4500]);
    CHECK(h.ram[0x4510] == 0x02 && h.ram[0x4511] == 0x92,
          "ABORT pushed PC 0x%02X%02X instead of aborted opcode 0x9202!", h.ram[0x4511], h.ram[0x4510]);

    // 5E. Phase 2: Warm /RES register preservation (WDC Table 7-1: A/B, XL, YL, SL, N/V/Z/C preserved;
    //     XH=0, YH=0, SH=$01, D=0, PBR=0, DBR=0, E=1, M=1, X=1, D_flag=0, I_flag=1)
    //     AND 3-cycle WAI ($CB) wakeup when IRQ_N=0 is already asserted (with I=1)!
    std::memset(&h.ram[0], 0, sizeof(h.ram));
    h.ram[0x00FFFC] = 0x00; h.ram[0x00FFFD] = 0x93;
    pc = 0x9300;
    emit(0x18); emit(0xFB);             // CLC; XCE (E=0)
    emit(0xC2); emit(0x30);             // REP #$30 (M=0, X=0)
    emit(0xA9); emit(0x34); emit(0x12); // LDA #$1234
    emit(0xA2); emit(0x78); emit(0x56); // LDX #$5678
    emit(0xA0); emit(0xBC); emit(0x9A); // LDY #$9ABC
    emit(0x5B);                         // TCD (D=$1234)
    emit(0xA9); emit(0xEF); emit(0x02); // LDA #$02EF
    emit(0x1B);                         // TCS (SP=$02EF)
    emit(0xA9); emit(0xAD); emit(0xDE); // LDA #$DEAD (N=1)
    emit(0x38);                         // SEC (C=1)
    emit(0x4C); emit(0x15); emit(0x93); // JMP self
    h.reset_all(/*cold=*/true);
    for (int i = 0; i < 60; i++) h.step_cpu();
    // Now point reset vector to $9350 which saves A, B, X, Y, S, P, D to $4600..$4607 after WARM reset!
    h.ram[0x00FFFC] = 0x50; h.ram[0x00FFFD] = 0x93;
    pc = 0x9350;
    emit(0x8D); emit(0x00); emit(0x46); // STA $4600 (expect $AD)
    emit(0xEB);                         // XBA
    emit(0x8D); emit(0x01); emit(0x46); // STA $4601 (expect $DE!)
    emit(0x8E); emit(0x02); emit(0x46); // STX $4602 (expect $78)
    emit(0x8C); emit(0x03); emit(0x46); // STY $4603 (expect $BC)
    emit(0xBA);                         // TSX (loads SL=$EF - 3 = $EC after 3 read-only /RES dummy stack cycles!)
    emit(0x8E); emit(0x04); emit(0x46); // STX $4604 (expect $EC!)
    emit(0x0B);                         // PHD @ $9361 (pushes D=$0000 to $01EC/$01EB!)
    emit(0xCB);                         // WAI @ $9362!
    emit(0xEA);                         // NOP @ $9363
    h.reset_all(/*cold=*/false);        // WARM /RES!
    while (!((h.dut.cpu_vpa && h.dut.cpu_vda) && h.dut.cpu_addr == 0x009362)) h.step_cpu();
    CHECK(h.ram[0x4600] == 0xAD && h.ram[0x4601] == 0xDE &&
          h.ram[0x4602] == 0x78 && h.ram[0x4603] == 0xBC && h.ram[0x4604] == 0xEC,
          "Warm /RES failed to preserve A/B/XL/YL/SL(-3): got A=%02X%02X X=%02X Y=%02X S=%02X",
          h.ram[0x4601], h.ram[0x4600], h.ram[0x4602], h.ram[0x4603], h.ram[0x4604]);
    CHECK(h.ram[0x01EC] == 0x00 && h.ram[0x01EB] == 0x00, "Warm /RES must force SH=$01 and D=$0000");

    // Now on Cycle 1 of WAI ($9362) with I=1 and IRQ_N=0 already asserted: MUST wake in 3 cycles to $9363!
    h.dut.cpu_irq_n = 0;
    h.step_cpu(); // completes WAI C1 (opcode fetch), enters C2 (IO)
    h.step_cpu(); // completes WAI C2 (IO), enters C3 (IO)
    h.step_cpu(); // completes WAI C3 (IO) -> enters next opcode fetch $9363!
    CHECK(h.dut.cpu_vpa == 1 && h.dut.cpu_vda == 1 && h.dut.cpu_addr == 0x009363,
          "WAI with IRQ_N=0 already asserted took != 3 cycles (addr=0x%06X va=%d%d)",
          h.dut.cpu_addr, h.dut.cpu_vda, h.dut.cpu_vpa);
    h.dut.cpu_irq_n = 1;

    // 5F. Clock divider Phase 2 checks:
    //   - $E0:$C036, $E0:$C071 read, and $E0:$C100 internal ROM read run FAST (5 ticks),
    //     while $00:$C071 WRITE and $E0:$0400 RAM sync to 1 MHz (>= 14 ticks)!
    h.dut.reset = 1; h.step_raw(); h.step_raw(); h.dut.reset = 0;
    h.dut.cd_cyareg = 0x80; h.dut.cd_shadow = 0x00; h.dut.cd_fast_thresh = 4;
    h.dut.cd_valid = 1; h.dut.cd_rom = 1; h.dut.cd_slot = 0;
    h.dut.cd_bank = 0xE0; h.dut.cd_we = 0; h.dut.cd_addr = 0xC036;
    CHECK(measure_cycle_ticks() == 5, "$E0:$C036 should run fast (5 ticks)");
    h.dut.cd_addr = 0xC075;
    CHECK(measure_cycle_ticks() == 5, "$E0:$C075 IRQ ROM read should run fast (5 ticks)");
    h.dut.cd_addr = 0xC300;
    CHECK(measure_cycle_ticks() == 5, "$E0:$C300 internal slot ROM read should run fast (5 ticks)");
    h.dut.cd_bank = 0x00; h.dut.cd_we = 1; h.dut.cd_addr = 0xC075;
    CHECK(measure_cycle_ticks() >= 14, "$00:$C075 write must sync to 1 MHz");
    // Wave 3 Phase 4: $00:$C300 / $01:$C800 WRITE with I/O mapped (!shadow[6]) MUST sync to 1 MHz even when slot_access=0!
    h.dut.cd_bank = 0x00; h.dut.cd_we = 1; h.dut.cd_addr = 0xC300;
    CHECK(measure_cycle_ticks() >= 14, "$00:$C300 write with I/O enabled must sync to 1 MHz");
    h.dut.cd_bank = 0x01; h.dut.cd_we = 1; h.dut.cd_addr = 0xC800;
    CHECK(measure_cycle_ticks() >= 14, "$01:$C800 write with I/O enabled must sync to 1 MHz");
    h.dut.cd_we = 0;

    // 5G. Wave 4: Exhaustive WDC W65C816S (Bruce Clark cputype=2) 8-bit (131,072 cases) + 16-bit
    //     Decimal ADC & SBC verification (A, N, V, Z, C across valid and $A-$F invalid BCD nibbles)!
    {
        auto bcd_adc8_ref = [](uint8_t n1, uint8_t n2, int c_in, uint8_t& out_a, uint8_t& out_nvzc) {
            int al = (n1 & 0x0F) + (n2 & 0x0F) + c_in;
            int c0 = 0;
            if (al >= 0x0A) { al = (al + 6) & 0x0F; c0 = 1; }
            int ah_bin = (n1 >> 4) + (n2 >> 4) + c0;
            int s8_pre = ((n1 & 0xF0) + (n2 & 0xF0) + (c0 << 4));
            int v = ((~((n1 ^ n2) & 0x80)) & ((n1 ^ s8_pre) & 0x80)) ? 1 : 0;
            int c_out = 0;
            int ah = ah_bin;
            if (ah >= 0x0A) { ah = (ah + 6) & 0x0F; c_out = 1; }
            out_a = uint8_t((ah << 4) | (al & 0x0F));
            int n = (out_a & 0x80) ? 1 : 0;
            int z = (out_a == 0) ? 1 : 0;
            out_nvzc = uint8_t((n << 7) | (v << 6) | (z << 1) | c_out);
        };
        auto bcd_sbc8_ref = [](uint8_t n1, uint8_t n2, int c_in, uint8_t& out_a, uint8_t& out_nvzc) {
            int bin_diff = int(n1) + int(uint8_t(~n2)) + c_in;
            int c_out = (bin_diff >= 0x100) ? 1 : 0;
            uint8_t ha = uint8_t(bin_diff & 0xFF);
            int v = (((n1 ^ n2) & 0x80) && ((n1 ^ ha) & 0x80)) ? 1 : 0;
            int al = (n1 & 0x0F) + ((~n2) & 0x0F) + c_in;
            int c0 = (al >= 0x10) ? 1 : 0;
            if (!c0) al = (al + 10) & 0x0F; else al &= 0x0F;
            int ah = (n1 >> 4) + ((~n2) & 0xF0) / 16 + c0;
            if (ah < 0x10) ah = (ah + 10) & 0x0F; else ah &= 0x0F;
            out_a = uint8_t((ah << 4) | al);
            int n = (out_a & 0x80) ? 1 : 0;
            int z = (out_a == 0) ? 1 : 0;
            out_nvzc = uint8_t((n << 7) | (v << 6) | (z << 1) | c_out);
        };

        // Run a tight 65C816 machine-code loop in RAM executing SED + ADC/SBC and storing A & PHP!
        // Loop at $9400 (E=1):
        //   $9400: F8        SED
        //   $9401: A9 xx     LDA #c_seed ($00 or $FF) -> LSR A sets C!
        //   $9403: 4A        LSR A
        //   $9404: A9 n1     LDA #n1
        //   $9406: 69/E9 n2  ADC #n2 / SBC #n2
        //   $9408: 8D 00 47  STA $4700
        //   $940B: 08        PHP
        //   $940C: 68        PLA
        //   $940D: 8D 01 47  STA $4701
        //   $9410: D8        CLD
        //   $9411: 4C 00 94  JMP $9400
        h.ram[0x00FFFC] = 0x00; h.ram[0x00FFFD] = 0x94;
        uint8_t prog[] = {
            0xF8, 0xA9, 0x00, 0x4A, 0xA9, 0x00, 0x69, 0x00,
            0x8D, 0x00, 0x47, 0x08, 0x68, 0x8D, 0x01, 0x47,
            0xD8, 0x4C, 0x00, 0x94
        };
        for (size_t i = 0; i < sizeof(prog); i++) h.ram[0x9400 + i] = prog[i];
        h.reset_all(/*cold=*/true);
        while (!((h.dut.cpu_vpa && h.dut.cpu_vda) && h.dut.cpu_addr == 0x009400)) h.step_cpu();

        int bcd_mismatches = 0;
        for (int is_sbc = 0; is_sbc <= 1; is_sbc++) {
            h.ram[0x9406] = is_sbc ? 0xE9 : 0x69;
            for (int c_in = 0; c_in <= 1; c_in++) {
                h.ram[0x9402] = uint8_t(c_in);
                for (int n1 = 0; n1 < 256; n1++) {
                    h.ram[0x9405] = uint8_t(n1);
                    for (int n2 = 0; n2 < 256; n2++) {
                        h.ram[0x9407] = uint8_t(n2);
                        // Step through one iteration ($9400 -> next $9400)
                        do { h.step_cpu(); } while (!((h.dut.cpu_vpa && h.dut.cpu_vda) && h.dut.cpu_addr == 0x009400));
                        uint8_t exp_a = 0, exp_f = 0;
                        if (!is_sbc) bcd_adc8_ref(uint8_t(n1), uint8_t(n2), c_in, exp_a, exp_f);
                        else         bcd_sbc8_ref(uint8_t(n1), uint8_t(n2), c_in, exp_a, exp_f);
                        uint8_t got_a = h.ram[0x4700];
                        uint8_t got_f = h.ram[0x4701] & 0xC3;
                        if (got_a != exp_a || got_f != exp_f) {
                            if (bcd_mismatches < 5) {
                                std::fprintf(stderr, "BCD8 %s mismatch n1=%02X n2=%02X c=%d: got A=%02X NVZC=%02X exp A=%02X NVZC=%02X\n",
                                             is_sbc ? "SBC" : "ADC", n1, n2, c_in, got_a, got_f, exp_a, exp_f);
                            }
                            bcd_mismatches++;
                        }
                    }
                }
            }
        }
        CHECK(bcd_mismatches == 0, "W65C816S exhaustive 262,144-case 8-bit BCD ADC/SBC had %d mismatches!", bcd_mismatches);

        // Verify iconic W65C816S vs 65C02 distinguishing case in 16-bit Native M=0 mode too:
        // $0000 - $000B (C=1) MUST produce $999F (C=0) on W65C816S (not $998F as on 65C02)!
        uint8_t prog16[] = {
            0x18, 0xFB,             // CLC; XCE (native mode)
            0xC2, 0x30,             // REP #$30 (16-bit A/X/Y)
            0xF8, 0x38,             // SED; SEC
            0xA9, 0x00, 0x00,       // LDA #$0000
            0xE9, 0x0B, 0x00,       // SBC #$000B
            0x8D, 0x10, 0x47,       // STA $4710..$4711
            0x08, 0xE2, 0x20,       // PHP; SEP #$20
            0x68, 0x8D, 0x12, 0x47, // PLA; STA $4712
            0xD8, 0xCB              // CLD; WAI
        };
        for (size_t i = 0; i < sizeof(prog16); i++) h.ram[0x9440 + i] = prog16[i];
        h.ram[0x00FFFC] = 0x40; h.ram[0x00FFFD] = 0x94;
        h.reset_all(/*cold=*/true);
        for (int i = 0; i < 80; i++) h.step_cpu();
        uint16_t got16 = uint16_t(h.ram[0x4710]) | (uint16_t(h.ram[0x4711]) << 8);
        uint8_t  got16f = h.ram[0x4712] & 0xC3;
        CHECK(got16 == 0x999F && got16f == 0x80,
              "16-bit W65C816S BCD SBC $0000-$000B mismatch: got A=%04X NVZC=%02X (exp 999F / 80)", got16, got16f);
    }

    delete hp;
    if (g_failures == 0) {
        std::printf("cpu_clk_tb: ALL TESTS PASSED (0 failures)\n");
        return 0;
    }
    std::fprintf(stderr, "cpu_clk_tb: %d FAILURES\n", g_failures);
    return 1;
}
