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
        dut.cpu_ce = 1;
        dut.cpu_rdy = 1;
        dut.cpu_irq_n = 1;
        dut.cpu_nmi_n = 1;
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

    void reset_all() {
        dut.reset = 1;
        for (int i = 0; i < 8; i++) step_cpu();
        dut.reset = 0;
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

    delete hp;
    if (g_failures == 0) {
        std::printf("cpu_clk_tb: ALL TESTS PASSED (0 failures)\n");
        return 0;
    }
    std::fprintf(stderr, "cpu_clk_tb: %d FAILURES\n", g_failures);
    return 1;
}
