// Standalone Verilator unit test for Applied Engineering / ReActiveMicro Phasor
// 12-Voice Stereo Sound Card (rtl/phasor.sv, rtl/via6522.sv, rtl/ay8913.sv,
// and Milestone 2 rtl/ssi263.sv).
//
// Milestone 1 Coverage:
//  1. Rockwell R6522 cycle-exact semantics:
//     - Power-on vs warm /RES register state (T1L preserved across warm /RES,
//       T1C/T2C free-running every PH0, IRB/IRA=$FF passive pull-ups, IER=$80).
//     - T1 one-shot & free-running N+2 PH0 period, $0000->$FFFF underflow &
//       IFR[6] timing, N=0 2-cycle alternation, PB7 (ACR[7]) output toggle,
//       T1C_L/T1C_H/T1L_H/IFR clear rules, and same-cycle (k=N+2) fire-wins race.
//     - T2 one-shot & PB6 pulse-count underflow, 16-bit free-running wraparound
//       without latch reload, and same-cycle (k=N+2) fire-wins race.
//     - IER set/clear, IRA vs IRA_NH, IRB mixed input/output readback.
//  2. GI AY-3-8913 PSG semantics:
//     - Authentic readback masks (R7=0x3F, R14=0x0E, R15=0x0F, R1/3/5/13=0x0F,
//       R6/8/9/10=0x1F), reset-to-zero + invalidated address latch, ORB[2]=0
//       direct dual-AY reset regardless of /CS or mode, and INACTIVE (2'b00)
//       transition gating + immediate Hi-Z release.
//     - Tone, noise, and 16-step GI envelope waveform synthesis + exact 2x
//       frequency doubling in Phasor Native (2.045 MHz q3_en) vs MB/Echo+ (1.023 MHz).
//  3. PH1/PH2 GAL mode decode, GH#1192 sequences A-F, & stereo/Echo+ mixer:
//     - All $C0n0-$C0nF mode transitions ($C0C8, $C0C5, $C0C7, $C0CD, $C0CF),
//       DIP-switch mode locks, $Cn00-$CnFF decode ($Cn0x float, $Cn9x broadcast
//       write & bitwise-OR read, Echo+ VIA2 mirror + unmapped VIA1 IRQ).
//     - All 6 AppleWin GH#1192 Phasor PH2 GAL chip-select latch sequences A-F
//       (including dual-AY OR-read $22|$11=$33 and BOTH LATCH / BOTH WRITE).
//     - Stereo channel separation vs Echo+ dual-mono routing and OSD volume trim.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "Vphasor.h"
#include "verilated.h"

static int g_checks = 0;

#define CHECK(cond, ...) do { \
    ++g_checks; \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: ", __FILE__, __LINE__); \
        fprintf(stderr, __VA_ARGS__); \
        fprintf(stderr, "\n"); \
        std::exit(1); \
    } \
} while (0)

struct PhasorHarness {
    Vphasor* dut;
    uint64_t tick14 = 0;
    int      ph0_sub = 0;
    int      scan_ph0 = 0; // 0..64 (64th cycle is 16 ticks, 0..63 are 14 ticks)

    PhasorHarness() {
        dut = new Vphasor;
        dut->clk        = 0;
        dut->reset      = 1;
        dut->cold_reset = 1;
        dut->ph0_en     = 0;
        dut->q3_en      = 0;
        dut->bus_ce     = 0;
        dut->card_mode  = 1; // Phasor SW-selectable
        dut->vol_sel    = 0; // 100%
        dut->io_sel     = 0;
        dut->dev_sel    = 0;
        dut->we         = 0;
        dut->addr       = 0;
        dut->din        = 0;
        dut->float_bus  = 0xA5;
        dut->eval();
    }

    ~PhasorHarness() {
        delete dut;
    }

    // Advance one 14.31818 MHz tick, generating authentic ph0_en & q3_en
    // (including the 65th-cycle 16-tick stretch = 912 ticks/scanline).
    void step_14m(bool drive_bus_on_ph0 = false) {
        int limit = (scan_ph0 == 64) ? 15 : 13;
        int next_sub = (ph0_sub >= limit) ? 0 : (ph0_sub + 1);
        if (ph0_sub >= limit) {
            scan_ph0 = (scan_ph0 == 64) ? 0 : (scan_ph0 + 1);
        }
        ph0_sub = next_sub;

        dut->ph0_en = (ph0_sub == 0) ? 1 : 0;
        dut->q3_en  = (ph0_sub == 0 || ph0_sub == 7) ? 1 : 0;
        dut->bus_ce = (drive_bus_on_ph0 && ph0_sub == 0) ? 1 : 0;
        dut->eval();

        dut->clk = 1;
        dut->eval();
        dut->clk = 0;
        dut->eval();
        ++tick14;
    }

    // Step one complete 1.023 MHz PHI0 cycle (14 or 16 CLK_14M ticks),
    // ending right AFTER the ph0_en=1 posedge (end of PHI2).
    void step_ph0_idle() {
        dut->io_sel  = 0;
        dut->dev_sel = 0;
        dut->we      = 0;
        do {
            step_14m(false);
        } while (dut->ph0_en == 0);
    }

    void cold_reset_card(int ph0_cycles = 4) {
        dut->cold_reset = 1;
        dut->reset      = 1;
        for (int i = 0; i < ph0_cycles; ++i) step_ph0_idle();
        dut->cold_reset = 0;
        dut->reset      = 0;
        dut->eval();
    }

    void warm_reset_card(int ph0_cycles = 4) {
        dut->cold_reset = 0;
        dut->reset      = 1;
        for (int i = 0; i < ph0_cycles; ++i) step_ph0_idle();
        dut->reset      = 0;
        dut->eval();
    }

    // Execute one 1 MHz /IOSEL ($Cn00-$CnFF) read cycle; returns {dout_oe, val}
    uint8_t io_read(uint8_t off, bool* oe_out = nullptr, uint8_t fbus = 0x5A) {
        dut->io_sel    = 1;
        dut->dev_sel   = 0;
        dut->we        = 0;
        dut->addr      = off;
        dut->float_bus = fbus;
        // Advance up to the ph0_en=1 tick and sample dout BEFORE the posedge commits side-effects
        while (true) {
            int limit = (scan_ph0 == 64) ? 15 : 13;
            int next_sub = (ph0_sub >= limit) ? 0 : (ph0_sub + 1);
            if (ph0_sub >= limit) {
                scan_ph0 = (scan_ph0 == 64) ? 0 : (scan_ph0 + 1);
            }
            ph0_sub = next_sub;
            dut->ph0_en = (ph0_sub == 0) ? 1 : 0;
            dut->q3_en  = (ph0_sub == 0 || ph0_sub == 7) ? 1 : 0;
            dut->bus_ce = (ph0_sub == 0) ? 1 : 0;
            dut->eval();

            if (ph0_sub == 0) {
                uint8_t val = dut->dout_oe ? dut->dout : fbus;
                if (oe_out) *oe_out = (dut->dout_oe != 0);
                dut->clk = 1;
                dut->eval();
                dut->clk = 0;
                dut->eval();
                ++tick14;
                dut->io_sel = 0;
                dut->bus_ce = 0;
                dut->eval();
                return val;
            }

            dut->clk = 1;
            dut->eval();
            dut->clk = 0;
            dut->eval();
            ++tick14;
        }
    }

    void io_write(uint8_t off, uint8_t val) {
        dut->io_sel  = 1;
        dut->dev_sel = 0;
        dut->we      = 1;
        dut->addr    = off;
        dut->din     = val;
        do {
            step_14m(true);
        } while (dut->ph0_en == 0);
        dut->io_sel = 0;
        dut->we     = 0;
        dut->bus_ce = 0;
        dut->eval();
    }

    uint8_t dev_read(uint8_t off, bool* oe_out = nullptr, uint8_t fbus = 0x3C) {
        dut->io_sel    = 0;
        dut->dev_sel   = 1;
        dut->we        = 0;
        dut->addr      = off & 0x0F;
        dut->float_bus = fbus;
        while (true) {
            int limit = (scan_ph0 == 64) ? 15 : 13;
            int next_sub = (ph0_sub >= limit) ? 0 : (ph0_sub + 1);
            if (ph0_sub >= limit) {
                scan_ph0 = (scan_ph0 == 64) ? 0 : (scan_ph0 + 1);
            }
            ph0_sub = next_sub;
            dut->ph0_en = (ph0_sub == 0) ? 1 : 0;
            dut->q3_en  = (ph0_sub == 0 || ph0_sub == 7) ? 1 : 0;
            dut->bus_ce = (ph0_sub == 0) ? 1 : 0;
            dut->eval();

            if (ph0_sub == 0) {
                uint8_t val = dut->dout_oe ? dut->dout : fbus;
                if (oe_out) *oe_out = (dut->dout_oe != 0);
                dut->clk = 1;
                dut->eval();
                dut->clk = 0;
                dut->eval();
                ++tick14;
                dut->dev_sel = 0;
                dut->bus_ce  = 0;
                dut->eval();
                return val;
            }

            dut->clk = 1;
            dut->eval();
            dut->clk = 0;
            dut->eval();
            ++tick14;
        }
    }

    void dev_write(uint8_t off, uint8_t val = 0x00) {
        dut->io_sel  = 0;
        dut->dev_sel = 1;
        dut->we      = 1;
        dut->addr    = off & 0x0F;
        dut->din     = val;
        do {
            step_14m(true);
        } while (dut->ph0_en == 0);
        dut->dev_sel = 0;
        dut->we      = 0;
        dut->bus_ce  = 0;
        dut->eval();
    }

    // AY-3-8913 helpers through VIA at base_off ($00, $10, or $80)
    // cs_bits: 0x08 = AY1 (~PB4=1, ~PB3=0), 0x10 = AY2 (~PB4=0, ~PB3=1),
    //          0x00 = BOTH (~PB4=1, ~PB3=1), 0x18 = NONE (~PB4=0, ~PB3=0)
    void ay_init_via(uint8_t base_off, uint8_t ddrb = 0x1F) {
        io_write(base_off + 0x02, ddrb); // DDRB
        io_write(base_off + 0x03, 0xFF); // DDRA = output
        io_write(base_off + 0x00, 0x00); // /RESET = 0
        io_write(base_off + 0x00, 0x04); // /RESET = 1, INACTIVE
    }

    void ay_latch(uint8_t base_off, uint8_t cs_bits, uint8_t reg) {
        io_write(base_off + 0x03, 0xFF);
        io_write(base_off + 0x01, reg);
        io_write(base_off + 0x00, cs_bits | 0x04 | 0x03); // LATCH
        io_write(base_off + 0x00, cs_bits | 0x04 | 0x00); // INACTIVE
    }

    void ay_write_data(uint8_t base_off, uint8_t cs_bits, uint8_t val) {
        io_write(base_off + 0x03, 0xFF);
        io_write(base_off + 0x01, val);
        io_write(base_off + 0x00, cs_bits | 0x04 | 0x02); // WRITE
        io_write(base_off + 0x00, cs_bits | 0x04 | 0x00); // INACTIVE
    }

    uint8_t ay_read_data(uint8_t base_off, uint8_t cs_bits) {
        io_write(base_off + 0x03, 0x00);                  // DDRA = input
        io_write(base_off + 0x00, cs_bits | 0x04 | 0x01); // READ
        uint8_t v = io_read(base_off + 0x01);
        io_write(base_off + 0x00, cs_bits | 0x04 | 0x00); // INACTIVE
        return v;
    }

    void ay_write_reg(uint8_t base_off, uint8_t cs_bits, uint8_t reg, uint8_t val) {
        ay_latch(base_off, cs_bits, reg);
        ay_write_data(base_off, cs_bits, val);
    }

    uint8_t ay_read_reg(uint8_t base_off, uint8_t cs_bits, uint8_t reg) {
        ay_latch(base_off, cs_bits, reg);
        return ay_read_data(base_off, cs_bits);
    }
};

// =============================================================================
// Test 1: Rockwell R6522 Power-On, Warm /RES, Passive Pull-Ups & IER/IFR
// =============================================================================
static void test_6522_reset_and_ports(PhasorHarness& h) {
    h.dut->card_mode = 1;
    h.cold_reset_card();

    // Passive pull-ups when DDR=0 and AY is Hi-Z
    CHECK(h.io_read(0x00) == 0xFF, "IRB after cold reset must read 0xFF");
    CHECK(h.io_read(0x01) == 0xFF, "IRA after cold reset must read 0xFF");
    CHECK(h.io_read(0x02) == 0x00, "DDRB after cold reset must read 0x00");
    CHECK(h.io_read(0x03) == 0x00, "DDRA after cold reset must read 0x00");
    CHECK(h.io_read(0x06) == 0xFF, "T1L_L after cold reset must read 0xFF");
    CHECK(h.io_read(0x07) == 0xFF, "T1L_H after cold reset must read 0xFF");
    CHECK(h.io_read(0x0B) == 0x00, "ACR after cold reset must read 0x00");
    CHECK(h.io_read(0x0C) == 0x00, "PCR after cold reset must read 0x00");
    CHECK(h.io_read(0x0D) == 0x00, "IFR after cold reset must read 0x00");
    CHECK(h.io_read(0x0E) == 0x80, "IER after cold reset must read 0x80");
    CHECK(h.dut->irq == 0, "IRQ must be low after cold reset");

    // T1C and T2C must count down every PH0 even before any T1C_H/T2C_H write (Skyfox / mb-audit Detect6522)
    uint8_t t1a = h.io_read(0x04);
    uint8_t t1b = h.io_read(0x04);
    CHECK(((t1a - t1b) & 0xFF) == 1, "T1C_L must decrement by 1 per PH0 from power-on (got %02X -> %02X)", t1a, t1b);

    uint8_t t2a = h.io_read(0x08);
    uint8_t t2b = h.io_read(0x08);
    CHECK(((t2a - t2b) & 0xFF) == 1, "T2C_L must decrement by 1 per PH0 from power-on (got %02X -> %02X)", t2a, t2b);

    // Mixed DDRB/ORB & DDRA/ORA pull-ups
    h.io_write(0x02, 0xF0); // DDRB upper nibble output, lower nibble input
    h.io_write(0x00, 0x50); // ORB = 0x50
    CHECK(h.io_read(0x00) == 0x5F, "IRB must combine ORB outputs (0x50) and pulled-up inputs (0x0F)");

    h.io_write(0x03, 0x0F); // DDRA lower nibble output, upper nibble input
    h.io_write(0x0F, 0xA5); // ORA_NH = 0xA5
    CHECK(h.io_read(0x0F) == 0xF5, "IRA_NH must combine ORA outputs (0x05) and pulled-up inputs (0xF0)");

    // IER bit-7 set/clear semantics
    h.io_write(0x0E, 0x80 | 0x62); // Enable T1, T2, CA1
    CHECK(h.io_read(0x0E) == (0x80 | 0x62), "IER set bits failed");
    h.io_write(0x0E, 0x00 | 0x20); // Clear T2 only
    CHECK(h.io_read(0x0E) == (0x80 | 0x42), "IER clear bits failed");

    // Setup T1L = $0234, arm T1, switch Phasor mode, then warm /RES (mb-audit Test6522AfterReset)
    h.io_write(0x06, 0x34);
    h.io_write(0x05, 0x02);
    h.dev_read(0x0D); // Enter Phasor Native mode
    h.warm_reset_card();

    // Warm /RES must revert PH1 GAL to Mockingboard mode, clear DDR/ACR/PCR/IFR/IER,
    // disarm T1, AND preserve T1L = $0234!
    CHECK(h.io_read(0x02) == 0x00, "DDRB cleared on warm /RES");
    CHECK(h.io_read(0x0E) == 0x80, "IER cleared on warm /RES");
    CHECK(h.io_read(0x06) == 0x34, "T1L_L must persist across warm /RES (mb-audit subtest #2)");
    CHECK(h.io_read(0x07) == 0x02, "T1L_H must persist across warm /RES (mb-audit subtest #2)");
    for (int i = 0; i < 700; ++i) h.step_ph0_idle();
    CHECK(h.io_read(0x0D) == 0x00, "T1 must stay disarmed after warm /RES");

    printf("  PASS: R6522 power-on, warm /RES persistence, passive pull-ups, IER/IFR\n");
}

// =============================================================================
// Test 2: Rockwell R6522 Timer 1 & Timer 2 Cycle-Exact Timing & Same-Cycle Races
// =============================================================================
static void test_6522_timers_cycle_exact(PhasorHarness& h) {
    h.cold_reset_card();
    h.io_write(0x0E, 0xE0); // Enable T1 (bit 6) and T2 (bit 5) IRQs

    // --- T1 One-Shot (ACR=0x00) with N = 4 (period = N + 2 = 6 cycles) ---
    h.io_write(0x0B, 0x00);
    h.io_write(0x04, 0x04); // T1L_L = 4
    h.io_write(0x05, 0x00); // k = 0: write T1C_H = 0 -> loads T1C = 4

    // k = 1: T1C == 4
    CHECK(h.io_read(0x04) == 0x04 && h.dut->irq == 0, "k=1: T1C must be 4, IRQ=0");
    // k = 2: T1C == 3
    CHECK(h.io_read(0x04) == 0x03 && h.dut->irq == 0, "k=2: T1C must be 3, IRQ=0");
    // k = 3: T1C == 2
    CHECK(h.io_read(0x04) == 0x02 && h.dut->irq == 0, "k=3: T1C must be 2, IRQ=0");
    // k = 4: T1C == 1
    CHECK(h.io_read(0x04) == 0x01 && h.dut->irq == 0, "k=4: T1C must be 1, IRQ=0");
    // k = 5 (= N + 1): T1C == 0, IFR[6] MUST STILL BE 0 during cycle N+1!
    CHECK(h.dut->irq == 0, "k=N+1: IRQ must still be 0 during cycle N+1");
    CHECK(h.io_read(0x0D) == 0x00, "k=N+1: IFR[6] must still be 0 when T1C==0");

    // k = 6 (= N + 2): T1C == $FFFF, IFR[6] == 1, IRQ == 1!
    // Same-cycle race test: reading T1C_L ($04) on k = N + 2 returns $FF and MUST NOT clear IFR[6]!
    CHECK(h.dut->irq == 1, "k=N+2: IRQ must be asserted at start of cycle N+2");
    uint8_t uflow_lo = h.io_read(0x04);
    CHECK(uflow_lo == 0xFF, "k=N+2: T1C_L must read 0xFF (got %02X)", uflow_lo);
    CHECK(h.dut->irq == 1, "k=N+2 race: Read(T1C_L) on fire cycle must NOT clear IFR[6]");

    // k = 7 (= N + 3): T1C reloaded to N = 4 even in one-shot mode! Now Read(T1C_L) DOES clear IFR[6].
    uint8_t reload_lo = h.io_read(0x04);
    CHECK(reload_lo == 0x04, "k=N+3: T1C must reload to N=4 even in one-shot mode (got %02X)", reload_lo);
    CHECK(h.dut->irq == 0, "k=N+3: Read(T1C_L) after fire cycle must clear IFR[6]");

    // Verify one-shot stays disarmed on subsequent underflows while still reloading N=4
    for (int i = 0; i < 12; ++i) h.step_ph0_idle();
    CHECK(h.io_read(0x0D) == 0x00 && h.dut->irq == 0, "One-shot T1 must not re-fire IFR[6]");

    // --- T1 Same-Cycle Write(IFR) Race + Write(T1L_H) Clear + Free-Running + PB7 ---
    h.io_write(0x0B, 0xC0); // ACR = T1 free-running + PB7 output enabled
    h.io_write(0x02, 0x80); // DDRB[7] = 1
    h.io_write(0x04, 0x02); // N = 2 (period = 4 cycles)
    h.io_write(0x05, 0x00); // k = 0: PB7 forced low on T1C_H write
    CHECK((h.io_read(0x00) & 0x80) == 0x00, "k=1: PB7 must be 0 after T1C_H write"); // k = 1
    h.step_ph0_idle(); // k = 2 (T1C=1)
    h.step_ph0_idle(); // k = 3 (T1C=0)
    // Now in k = 4 (= N + 2): PB7 toggled to 1, IFR[6]=1; Write(IFR, 0x40) on k=4 must NOT clear IFR[6]!
    h.io_write(0x0D, 0x40); // k = 4
    CHECK(h.dut->irq == 1, "k=N+2 race: Write(IFR) on fire cycle must NOT clear IFR[6]");
    CHECK((h.io_read(0x00) & 0x80) == 0x80, "PB7 must toggle to 1 on first T1 underflow"); // k = 5
    // k = 6: Write(T1L_H) clears IFR[6] without reloading T1C
    h.io_write(0x07, 0x00); // k = 6
    CHECK(h.dut->irq == 0, "Write(T1L_H) must clear IFR[6]");
    h.step_ph0_idle(); // k = 7 (T1C=0)
    // k = 8 (2nd underflow in free-running mode: 4 cycles after k=4!):
    CHECK(h.dut->irq == 1, "Free-running T1 must re-fire at exact N+2=4 cycle period");
    CHECK((h.io_read(0x00) & 0x80) == 0x00, "PB7 must toggle back to 0 on second T1 underflow");

    // --- T1 with N = 0 (2-cycle period: alternates strictly $0000 and $FFFF) ---
    h.io_write(0x0B, 0x40); // Free-running, PB7 off
    h.io_write(0x04, 0x00);
    h.io_write(0x05, 0x00); // k = 0
    CHECK(h.io_read(0x04) == 0x00, "N=0 k=1: T1C_L must be 0x00");
    CHECK(h.io_read(0x04) == 0xFF, "N=0 k=2: T1C_L must be 0xFF");
    CHECK(h.io_read(0x04) == 0x00, "N=0 k=3: T1C_L must be 0x00");
    CHECK(h.io_read(0x04) == 0xFF, "N=0 k=4: T1C_L must be 0xFF");
    h.io_write(0x0B, 0x00); // Disarm after next fire
    h.step_ph0_idle();
    h.step_ph0_idle();
    h.io_write(0x0D, 0x7F);

    // --- T2 One-Shot & 16-Bit Free-Running Wraparound (no latch reload!) ---
    h.io_write(0x08, 0x03); // T2L_L = 3
    h.io_write(0x09, 0x00); // k = 0: load T2C = 0x0003 (period to $FFFF = N + 2 = 5)
    CHECK(h.io_read(0x08) == 0x03 && h.dut->irq == 0, "T2 k=1: 0x03");
    CHECK(h.io_read(0x08) == 0x02 && h.dut->irq == 0, "T2 k=2: 0x02");
    CHECK(h.io_read(0x08) == 0x01 && h.dut->irq == 0, "T2 k=3: 0x01");
    CHECK(h.dut->irq == 0, "T2 k=4 (T2C==0): IRQ still 0 during cycle N+1");
    CHECK(h.io_read(0x0D) == 0x00, "T2 k=4 (T2C==0): IFR[5] still 0");
    // k = 5 (= N + 2): T2C == $FFFF, IFR[5] == 1, same-cycle Read(T2C_L) keeps IFR[5]=1
    CHECK(h.dut->irq == 1, "T2 k=N+2: IRQ asserted");
    CHECK(h.io_read(0x08) == 0xFF, "T2 k=N+2: T2C_L reads 0xFF");
    CHECK(h.dut->irq == 1, "T2 k=N+2 race: Read(T2C_L) on fire cycle keeps IFR[5]=1");
    // k = 6 (= N + 3): T2C must NOT reload 0x03 — it must decrement to $FFFE!
    CHECK(h.io_read(0x08) == 0xFE, "T2 k=N+3: T2C_L must continue to 0xFE without latch reload");
    CHECK(h.dut->irq == 0, "T2 k=N+3: Read(T2C_L) clears IFR[5]");
    CHECK(h.io_read(0x09) == 0xFF, "T2 k=N+4: T2C_H must be 0xFF");

    printf("  PASS: R6522 Timer 1 & Timer 2 cycle-exact N+2 timing, PB7, wraparound & same-cycle races\n");
}

// =============================================================================
// Test 3: GI AY-3-8913 Masks, INACTIVE Transition Gating & Dual-AY Direct Reset
// =============================================================================
static void test_ay8913_bus_and_masks(PhasorHarness& h) {
    h.dut->card_mode = 1;
    h.cold_reset_card();

    // Mockingboard default mode: VIA1 at $00 controls AY1
    h.ay_init_via(0x00, 0x07); // Note DDRB=$07 leaves PB[4:3] pulled high (11), MB forces AY1 CS!

    // Invalid latch after reset: WRITE without LATCH must be ignored, READ must return Hi-Z ($FF)
    h.ay_write_data(0x00, 0x00, 0xAA);
    CHECK(h.ay_read_data(0x00, 0x00) == 0xFF, "AY READ after reset without LATCH must float high (0xFF)");

    // Latch invalid register > 0x0F (e.g. 0x10) must invalidate latch
    h.ay_write_reg(0x00, 0x00, 0x00, 0x5A);
    CHECK(h.ay_read_reg(0x00, 0x00, 0x00) == 0x5A, "AY R0 write/read sanity");
    h.ay_latch(0x00, 0x00, 0x12); // > 0x0F
    h.ay_write_data(0x00, 0x00, 0x99);
    CHECK(h.ay_read_data(0x00, 0x00) == 0xFF, "AY latch > 0x0F must invalidate latch & float 0xFF");
    CHECK(h.ay_read_reg(0x00, 0x00, 0x00) == 0x5A, "Invalid latch write must not corrupt R0");

    // INACTIVE (2'b00) transition rule: LATCH (11) -> WRITE (10) directly without INACTIVE (00)
    h.io_write(0x03, 0xFF);
    h.io_write(0x01, 0x02); // R2
    h.io_write(0x00, 0x07); // LATCH (11)
    h.io_write(0x01, 0xCC);
    h.io_write(0x00, 0x06); // WRITE (10) directly from LATCH (11) -- MUST BE IGNORED!
    h.io_write(0x00, 0x04); // INACTIVE (00)
    CHECK(h.ay_read_reg(0x00, 0x00, 0x02) == 0x00, "LATCH->WRITE without INACTIVE must be ignored");

    // Immediate Hi-Z release when leaving READ (01) -> INACTIVE (00) (mb-audit TestAYReadHiZ #4)
    h.ay_write_reg(0x00, 0x00, 0x02, 0x00);
    h.ay_latch(0x00, 0x00, 0x02);
    h.io_write(0x03, 0x00); // DDRA = input
    h.io_write(0x00, 0x05); // READ
    CHECK(h.io_read(0x01) == 0x00, "AY driving 0x00 during READ");
    h.io_write(0x00, 0x04); // INACTIVE
    CHECK(h.io_read(0x01) == 0xFF, "Port A must float to 0xFF on the very next cycle after READ->INACTIVE");

    // Exhaustive GI AY-3-8913 register readback bitmasks (R0..R15)
    const uint8_t expected_masks[16] = {
        0xFF, 0x0F, 0xFF, 0x0F, 0xFF, 0x0F, 0x1F, 0x3F,
        0x1F, 0x1F, 0x1F, 0xFF, 0xFF, 0x0F, 0x0E, 0x0F
    };
    for (uint8_t r = 0; r < 16; ++r) {
        h.ay_write_reg(0x00, 0x00, r, 0xFF);
        uint8_t got = h.ay_read_reg(0x00, 0x00, r);
        CHECK(got == expected_masks[r], "AY R%u readback mismatch: got %02X, expected %02X",
              r, got, expected_masks[r]);
    }
    for (uint8_t r = 0; r < 16; ++r) {
        h.ay_write_reg(0x00, 0x00, r, 0x00);
        uint8_t exp0 = (r == 14) ? 0x0E : (r == 15) ? 0x0F : 0x00;
        uint8_t got0 = h.ay_read_reg(0x00, 0x00, r);
        CHECK(got0 == exp0, "AY R%u zero-readback mismatch: got %02X, expected %02X", r, got0, exp0);
    }

    printf("  PASS: GI AY-3-8913 register masks (R7=0x3F, R14=0x0E, R15=0x0F), INACTIVE gating & Hi-Z\n");
}

// =============================================================================
// Test 4: PH1/PH2 GAL Mode Decode & AppleWin GH#1192 Phasor Sequences A-F
// =============================================================================
static void test_phasor_gal_and_gh1192(PhasorHarness& h) {
    h.dut->card_mode = 1;
    h.cold_reset_card();

    // 1. /DEVSEL ($C0n0-$C0nF) read must NOT drive data bus (dout_oe=0)
    bool oe = true;
    uint8_t fval = h.dev_read(0x0D, &oe, 0x7E); // Enter Phasor Native (3'b101)
    CHECK(!oe && fval == 0x7E, "$C0nD read must leave dout_oe=0 (floating bus)");

    // 2. Phasor Native $Cn00-$CnFF map:
    //    $Cn0x floats (mb-audit 'P' detection!), $Cn1x = VIA1, $Cn8x = VIA2,
    //    $Cn9x = broadcast write VIA1+VIA2 and bitwise-OR read VIA1|VIA2!
    h.io_write(0x12, 0x55); // VIA1 DDRB = 0x55
    h.io_write(0x82, 0xAA); // VIA2 DDRB = 0xAA
    oe = true;
    h.io_read(0x02, &oe, 0xE7);
    CHECK(!oe, "Phasor mode $Cn02 must NOT select VIA1 (dout_oe=0 -> floating bus)");
    CHECK(h.io_read(0x12, &oe) == 0x55 && oe, "Phasor mode $Cn12 must read VIA1 DDRB=0x55");
    CHECK(h.io_read(0x82, &oe) == 0xAA && oe, "Phasor mode $Cn82 must read VIA2 DDRB=0xAA");
    CHECK(h.io_read(0x92, &oe) == 0xFF && oe, "Phasor mode $Cn92 must bitwise-OR VIA1|VIA2 (0x55|0xAA=0xFF)");

    // Broadcast write at $CnB3 (addr[7]=1, addr[4]=1 -> both VIA1 & VIA2 DDRA)
    h.io_write(0xB3, 0x3C);
    CHECK(h.io_read(0x13) == 0x3C && h.io_read(0x83) == 0x3C, "Broadcast write $CnB3 must write both VIAs");

    // 3. $C0n5 vs $C0n7 vs $C0n8 vs $C0nD vs $C0nF mode equation:
    //    mode <= (addr[3] ? 0 : mode) | addr[2:0]
    h.dev_read(0x07); // 101 | 111 -> 111 (Echo+)
    h.io_write(0x82, 0x69); // VIA2 DDRB = 0x69
    CHECK(h.io_read(0x02) == 0x69 && h.io_read(0x42) == 0x69, "Echo+ must mirror VIA2 across all $Cn00-$CnFF");
    h.dev_read(0x05); // 111 | 101 -> MUST STAY 111 (Echo+)!
    CHECK(h.io_read(0x02) == 0x69, "$C0n5 from Echo+ (111) must stay in Echo+ (111 | 101 = 111)");
    h.dev_read(0x0D); // addr[3]=1 -> 000 | 101 = 101 (Phasor Native)!
    h.io_read(0x02, &oe);
    CHECK(!oe, "$C0nD from Echo+ must force Phasor Native (3'b101)");

    // 4. Unmapped VIA1 in Echo+ mode must STILL tick T1 and assert /IRQ (mb-audit T6522_13)!
    h.io_write(0x1E, 0xC0); // VIA1 IER: enable T1
    h.io_write(0x14, 0x05); // VIA1 T1L_L = 5
    h.io_write(0x15, 0x00); // Arm VIA1 T1
    h.dev_read(0x0F);       // Switch to Echo+ (VIA1 unmapped!)
    for (int i = 0; i < 10; ++i) h.step_ph0_idle();
    CHECK(h.dut->irq == 1, "Unmapped VIA1 in Echo+ mode must still generate T1 /IRQ (T6522_13)");
    h.dev_read(0x0D);       // Back to Phasor Native to clear VIA1 T1
    h.io_read(0x14);
    CHECK(h.dut->irq == 0, "Clearing VIA1 T1C_L in Phasor mode must clear IRQ");

    // 5. AppleWin GH#1192 Sequences A-F on VIA1 ($10) in Phasor Native mode
    const uint8_t CS1  = 0x08; // ~PB4=1, ~PB3=0 (Primary AY1)
    const uint8_t CS2  = 0x10; // ~PB4=0, ~PB3=1 (Secondary AY2)
    const uint8_t BOTH = 0x00; // ~PB4=1, ~PB3=1
    const uint8_t NONE = 0x18; // ~PB4=0, ~PB3=0

    // Sequence A
    h.ay_init_via(0x10);
    h.ay_write_reg(0x10, CS1, 0, 0x55);
    h.ay_latch(0x10, CS2, 2);           // Selects BOTH AY1 & AY2, latches R2 in BOTH
    h.ay_write_data(0x10, CS2, 0x66);   // Writes AY2[R2] = 0x66
    h.ay_write_data(0x10, CS1, 0x77);   // Writes BOTH AY1[R2] & AY2[R2] = 0x77
    h.ay_write_data(0x10, CS2, 0x88);   // Writes AY2[R2] = 0x88
    CHECK(h.ay_read_reg(0x10, CS2, 0) == 0x00, "GH#1192 Seq A: AY2[R0] == 0x00");
    CHECK(h.ay_read_reg(0x10, CS2, 2) == 0x88, "GH#1192 Seq A: AY2[R2] == 0x88");
    CHECK(h.ay_read_reg(0x10, CS1, 0) == 0x55, "GH#1192 Seq A: AY1[R0] == 0x55");
    CHECK(h.ay_read_reg(0x10, CS1, 2) == 0x77, "GH#1192 Seq A: AY1[R2] == 0x77");

    // Sequence B
    h.ay_init_via(0x10);
    h.ay_write_reg(0x10, CS2, 2, 0x11);
    h.ay_write_data(0x10, CS1, 0x42);   // AY2 still selected -> writes BOTH AY1[R2] & AY2[R2] = 0x42
    CHECK(h.ay_read_reg(0x10, CS2, 2) == 0x42, "GH#1192 Seq B: AY2[R2] == 0x42");
    CHECK(h.ay_read_reg(0x10, CS1, 2) == 0x42, "GH#1192 Seq B: AY1[R2] == 0x42");

    // Sequence C
    h.ay_init_via(0x10);
    h.ay_write_reg(0x10, CS2, 2, 0x11);
    h.ay_write_reg(0x10, CS1, 2, 0x42); // CS1 LATCH deselects AY2!
    CHECK(h.ay_read_reg(0x10, CS2, 2) == 0x11, "GH#1192 Seq C: AY2[R2] == 0x11");
    CHECK(h.ay_read_reg(0x10, CS1, 2) == 0x42, "GH#1192 Seq C: AY1[R2] == 0x42");

    // Sequence D
    h.ay_init_via(0x10);
    h.ay_write_reg(0x10, CS1, 2, 0x99);
    h.ay_write_data(0x10, CS2, 0x69);   // AY2 not selected -> ignored!
    CHECK(h.ay_read_reg(0x10, CS2, 2) == 0x00, "GH#1192 Seq D: AY2[R2] == 0x00");
    CHECK(h.ay_read_reg(0x10, CS1, 2) == 0x99, "GH#1192 Seq D: AY1[R2] == 0x99");

    // Sequence E
    h.ay_init_via(0x10);
    h.ay_latch(0x10, CS2, 2);
    h.ay_latch(0x10, CS1, 0);           // Deselects AY2!
    h.ay_write_data(0x10, CS2, 0x22);   // Ignored because AY2 deselected!
    h.ay_write_data(0x10, CS1, 0x11);
    CHECK(h.ay_read_data(0x10, CS2) == 0xFF, "GH#1192 Seq E: deselected AY2 READ must float 0xFF");
    CHECK(h.ay_read_reg(0x10, CS2, 2) == 0x00, "GH#1192 Seq E: AY2[R2] == 0x00");
    CHECK(h.ay_read_reg(0x10, CS1, 0) == 0x11, "GH#1192 Seq E: AY1[R0] == 0x11");

    // Sequence F (Dual-AY bitwise-OR readback: 0x22 | 0x11 = 0x33)
    h.ay_init_via(0x10);
    h.ay_write_reg(0x10, CS2, 2, 0x11);
    h.ay_write_reg(0x10, CS1, 2, 0x22);
    h.ay_latch(0x10, CS2, 2);           // Selects BOTH AY1 & AY2 and latches R2 in BOTH!
    CHECK(h.ay_read_data(0x10, CS1) == 0x33, "GH#1192 Seq F: CS1 READ must return AY1|AY2 = 0x33");
    CHECK(h.ay_read_data(0x10, CS2) == 0x11, "GH#1192 Seq F: CS2 READ must return AY2 = 0x11");

    // BOTH WRITE after CS1 LATCH writes only AY1 (TestAYPhasor4 #2/#3)
    h.ay_latch(0x10, CS1, 4);
    h.ay_write_data(0x10, BOTH, 0xAB);
    CHECK(h.ay_read_reg(0x10, CS1, 4) == 0xAB, "BOTH WRITE after CS1 LATCH must write AY1");
    CHECK(h.ay_read_reg(0x10, CS2, 4) == 0x00, "BOTH WRITE after CS1 LATCH must NOT write AY2");

    // Direct ORB[2]=0 reset with NONE CS (PB[4:3]=11) resets BOTH AY1 and AY2 (TestAYPhasor5)
    h.ay_write_reg(0x10, CS2, 0, 0x77);
    h.ay_write_reg(0x10, CS1, 0, 0x88);
    h.io_write(0x10, NONE | 0x00); // /RESET=0 with NO CS selected!
    h.io_write(0x10, NONE | 0x04); // /RESET=1
    CHECK(h.ay_read_reg(0x10, CS1, 0) == 0x00 && h.ay_read_reg(0x10, CS2, 0) == 0x00,
          "ORB[2]=0 with AY_NO_CS must reset BOTH AY1 and AY2 (TestAYPhasor5)");

    // Cross-mode register isolation (TestAYPhasor1)
    h.ay_init_via(0x10);
    h.ay_init_via(0x80);
    h.ay_write_reg(0x10, CS2, 0, 0x22); // AY2
    h.ay_write_reg(0x10, CS1, 0, 0x11); // AY1
    h.ay_write_reg(0x80, CS2, 0, 0x44); // AY4
    h.ay_write_reg(0x80, CS1, 0, 0x33); // AY3

    h.dev_read(0x08); // Switch to Mockingboard mode
    CHECK(h.ay_read_reg(0x00, NONE, 0) == 0x11, "Mockingboard VIA1 must read AY1=0x11");
    CHECK(h.ay_read_reg(0x80, NONE, 0) == 0x33, "Mockingboard VIA2 must read AY3=0x33");
    h.ay_write_reg(0x00, CS2, 0, 0x99); // In MB mode, even with CS2 bit, writes AY1 ONLY!
    h.dev_read(0x0F); // Switch to Echo+ mode
    CHECK(h.ay_read_reg(0x00, CS1, 0) == 0x33, "Echo+ CS1 must read AY3=0x33");
    CHECK(h.ay_read_reg(0x00, CS2, 0) == 0x44, "Echo+ CS2 must read AY4=0x44");
    h.dev_read(0x0D); // Back to Phasor mode
    CHECK(h.ay_read_reg(0x10, CS2, 0) == 0x22, "MB mode write must not leak into AY2");

    // DIP switch locks: card_mode=2 (Mockingboard locked) & card_mode=3 (Echo+ locked)
    h.dut->card_mode = 2;
    h.dev_read(0x0D); // Ignored when locked to Mockingboard!
    CHECK(h.ay_read_reg(0x00, NONE, 0) == 0x99, "Locked Mockingboard mode must ignore $C0nD");

    h.dut->card_mode = 3;
    h.dev_read(0x08); // Ignored when locked to Echo+!
    CHECK(h.ay_read_reg(0x00, CS2, 0) == 0x44, "Locked Echo+ mode must ignore $C0n8");

    // 6. Ultima V MUDI/MUDR Native Phasor 4-AY + $C0n5 write + VIA1 $Cn10 60 Hz T1 sequence
    h.dut->card_mode = 1;
    h.cold_reset_card();
    h.dev_write(0x05, 0xC5); // MUDI: STA ($A6),Y to $C0C5 (000 | 101 -> 101 MODE_PHASOR)
    for (uint8_t base : {uint8_t(0x10), uint8_t(0x80)}) {
        h.io_write(base + 0x03, 0xFF); // DDRA = $FF
        h.io_write(base + 0x02, 0x1F); // DDRB = $1F
    }
    const uint8_t u5_bases[4] = {0x10, 0x80, 0x10, 0x80};
    const uint8_t u5_masks[4] = {0xF7, 0xF7, 0xEF, 0xEF};
    const uint8_t u5_tones[4] = {0x31, 0x43, 0x57, 0x6B};
    // MUDI reset sequence across all 4 chips (reverse order 3..0 like MUDI $623E)
    for (int ch = 3; ch >= 0; --ch) {
        uint8_t b = u5_bases[ch], m = u5_masks[ch];
        h.io_write(b + 0x00, 0xFC & m);
        h.io_write(b + 0x00, 0xF8 & m);
        h.io_write(b + 0x00, 0xFC & m);
        h.io_write(b + 0x00, 0xFC);
    }
    // MUDR $7B99 register write sequence (reverse order 3..0: AY4, AY2, AY3, AY1 so CS2 precedes CS1!)
    auto u5_write_ay = [&](int ch, uint8_t reg, uint8_t val) {
        uint8_t b = u5_bases[ch], m = u5_masks[ch];
        h.io_write(b + 0x01, reg);
        h.io_write(b + 0x00, 0xFC & m);
        h.io_write(b + 0x00, 0xFF & m);
        h.io_write(b + 0x00, 0xFC & m);
        h.io_write(b + 0x01, val);
        h.io_write(b + 0x00, 0xFE & m);
        h.io_write(b + 0x00, 0xFC & m);
        h.io_write(b + 0x00, 0xFC);
    };
    for (int ch = 3; ch >= 0; --ch) {
        u5_write_ay(ch, 0, u5_tones[ch]);
        u5_write_ay(ch, 7, 0x3E);
        u5_write_ay(ch, 8, 0x0D);
    }
    CHECK(h.ay_read_reg(0x10, CS2, 0) == u5_tones[0], "Ultima V AY2 (ch0 mask $F7) R0 mismatch");
    CHECK(h.ay_read_reg(0x10, CS1, 0) == u5_tones[2], "Ultima V AY1 (ch2 mask $EF) R0 mismatch");
    CHECK(h.ay_read_reg(0x80, CS2, 0) == u5_tones[1], "Ultima V AY4 (ch1 mask $F7) R0 mismatch");
    CHECK(h.ay_read_reg(0x80, CS1, 0) == u5_tones[3], "Ultima V AY3 (ch3 mask $EF) R0 mismatch");
    // Arm VIA1 ($Cn10) T1 free-running at $429A (~60 Hz) as MUDR $7336 does
    h.io_write(0x1B, 0x40);
    h.io_write(0x14, 0x9A);
    h.io_write(0x15, 0x42);
    h.io_write(0x1E, 0xC0);
    for (int i = 0; i < 0x429C; ++i) h.step_ph0_idle();
    CHECK(h.dut->irq == 1 && (h.io_read(0x1D) & 0x40) != 0, "Ultima V VIA1 T1 $429A must fire IRQ");

    printf("  PASS: PH1/PH2 GAL modes, broadcast/OR decode, DIP locks, GH#1192 A-F & Ultima V 4-AY sequence\n");
}

// =============================================================================
// Test 5: 1.023 MHz vs 2.045 MHz PSG Frequency Doubling, Stereo vs Echo+ & Vol
// =============================================================================
static int count_zero_crossings_left(PhasorHarness& h, int ph0_cycles) {
    int crossings = 0;
    int16_t prev = (int16_t)h.dut->audio_l;
    for (int i = 0; i < ph0_cycles; ++i) {
        h.step_ph0_idle();
        int16_t cur = (int16_t)h.dut->audio_l;
        if ((prev < 0 && cur >= 0) || (prev >= 0 && cur < 0)) {
            ++crossings;
        }
        prev = cur;
    }
    return crossings;
}

static void test_audio_freq_stereo_and_vol(PhasorHarness& h) {
    const uint8_t CS1 = 0x08;
    const uint8_t CS2 = 0x10;

    h.dut->card_mode = 1;
    h.dut->vol_sel   = 0;
    h.cold_reset_card();

    // Setup AY1 Ch A tone TP = 32 (period = 16*32 = 512 PSG clocks):
    //   In Mockingboard (1.023 MHz): 1 full wave = 512 PH0 -> 2 zero-crossings / 512 PH0 = 32 crossings / 8192 PH0
    //   In Phasor Native (2.045 MHz): 1 full wave = 256 PH0 -> 4 zero-crossings / 512 PH0 = 64 crossings / 8192 PH0
    h.ay_init_via(0x00);
    h.ay_init_via(0x80);
    h.ay_write_reg(0x00, CS1, 0, 32);   // AFINE = 32
    h.ay_write_reg(0x00, CS1, 1, 0);    // ACOARSE = 0
    h.ay_write_reg(0x00, CS1, 7, 0x3E); // Enable Tone A only
    h.ay_write_reg(0x00, CS1, 8, 15);   // AVOL = 15

    // Let DC blocker settle for 4096 PH0 cycles, then measure over 8192 PH0 cycles
    for (int i = 0; i < 4096; ++i) h.step_ph0_idle();
    int zc_mb = count_zero_crossings_left(h, 8192);

    // Check right channel is silent in Mockingboard mode when only AY1 is playing
    int32_t peak_l_mb = 0, peak_r_mb = 0;
    for (int i = 0; i < 1024; ++i) {
        h.step_ph0_idle();
        int32_t al = std::abs((int16_t)h.dut->audio_l);
        int32_t ar = std::abs((int16_t)h.dut->audio_r);
        if (al > peak_l_mb) peak_l_mb = al;
        if (ar > peak_r_mb) peak_r_mb = ar;
    }
    CHECK(peak_l_mb > 3000 && peak_r_mb == 0,
          "Mockingboard stereo separation failed (peak_l=%d, peak_r=%d)", peak_l_mb, peak_r_mb);

    // Switch to Phasor Native mode ($C0nD) -> q3_en doubles AY1 frequency!
    h.dev_read(0x0D);
    for (int i = 0; i < 2048; ++i) h.step_ph0_idle();
    int zc_ph = count_zero_crossings_left(h, 8192);
    CHECK(zc_mb >= 31 && zc_mb <= 33, "Mockingboard 1 MHz zero-crossings expected ~32, got %d", zc_mb);
    CHECK(zc_ph >= 63 && zc_ph <= 65, "Phasor 2 MHz zero-crossings expected ~64 (2x), got %d", zc_ph);

    // Volume trim check (100% -> 75% -> 50% -> 25%, exact 0-LSB combinational check)
    int16_t s100 = 0, s75 = 0, s50 = 0, s25 = 0;
    for (int i = 0; i < 512; ++i) {
        h.step_ph0_idle();
        if (std::abs((int16_t)h.dut->audio_l) > std::abs(s100)) {
            h.dut->vol_sel = 0; h.dut->eval(); s100 = (int16_t)h.dut->audio_l;
            h.dut->vol_sel = 1; h.dut->eval(); s75  = (int16_t)h.dut->audio_l;
            h.dut->vol_sel = 2; h.dut->eval(); s50  = (int16_t)h.dut->audio_l;
            h.dut->vol_sel = 3; h.dut->eval(); s25  = (int16_t)h.dut->audio_l;
            h.dut->vol_sel = 0; h.dut->eval();
        }
    }
    h.dut->vol_sel = 0; h.dut->eval();
    CHECK(std::abs(s100) > 3000, "100%% volume sample must be > 3000 (got %d)", s100);
    CHECK(s75 == ((s100 >> 1) + (s100 >> 2)), "75%% volume trim exact match (%d vs %d)", s75, (s100 >> 1) + (s100 >> 2));
    CHECK(s50 == (s100 >> 1), "50%% volume trim exact match (%d vs %d)", s50, s100 >> 1);
    CHECK(s25 == (s100 >> 2), "25%% volume trim exact match (%d vs %d)", s25, s100 >> 2);

    // Echo+ dual-mono routing: AY4 on VIA2 must drive BOTH Left and Right identically!
    h.ay_write_reg(0x10, CS1, 8, 0);    // Mute AY1
    h.ay_write_reg(0x80, CS2, 0, 40);   // AY4 Tone A
    h.ay_write_reg(0x80, CS2, 7, 0x3E);
    h.ay_write_reg(0x80, CS2, 8, 15);
    h.dev_read(0x0F);                   // Switch to Echo+
    for (int i = 0; i < 4096; ++i) h.step_ph0_idle();
    int32_t peak_echo = 0;
    for (int i = 0; i < 1024; ++i) {
        h.step_ph0_idle();
        int16_t al = (int16_t)h.dut->audio_l;
        int16_t ar = (int16_t)h.dut->audio_r;
        CHECK(al == ar, "Echo+ must output identical dual-mono L==R (got L=%d, R=%d)", al, ar);
        peak_echo = std::max<int32_t>(peak_echo, std::abs(al));
    }
    CHECK(peak_echo > 3000, "Echo+ AY4 audio must be active on L+R (peak=%d)", peak_echo);

    // Envelope generator test (continuous triangle R13 = 0x0E)
    h.ay_write_reg(0x00, CS2, 7, 0x3F); // Tone & noise off -> pure envelope DAC output!
    h.ay_write_reg(0x00, CS2, 8, 0x10); // AVOL = envelope mode (bit 4 = 1)
    h.ay_write_reg(0x00, CS2, 11, 2);   // EFINE = 2 (fast envelope)
    h.ay_write_reg(0x00, CS2, 12, 0);   // ECOARSE = 0
    h.ay_write_reg(0x00, CS2, 13, 0x0E);// CONT=1, ATT=1, ALT=1, HOLD=0 (/\/\)
    for (int i = 0; i < 2048; ++i) h.step_ph0_idle();
    int env_zc = count_zero_crossings_left(h, 4096);
    CHECK(env_zc >= 6, "16-step GI triangle envelope must oscillate cleanly (crossings=%d)", env_zc);

    printf("  PASS: 1.023/2.045 MHz PSG clock doubling, stereo vs Echo+ dual-mono, envelope & volume\n");
}

// =============================================================================
// Test 6: SSI-263 Timing across DR1:0 Modes, D7/IRQ Clear Rules, Mode Handoff & Warm Reset
// =============================================================================
static void test_ssi263_timing_irq_and_handoff(PhasorHarness& h) {
    h.dut->card_mode = 1;
    h.cold_reset_card();

    // Switch to Phasor Native mode ($C0nD)
    h.dev_read(0x0D);

    // Verify cold reset state: D7=0, /IRQ=0, $Cn40/$Cn20/$Cn65 read {0, float[6:0]} (dout_oe=1), $Cn00 floats (dout_oe=0)
    bool oe = false;
    uint8_t d40 = h.io_read(0x40, &oe, 0x55);
    CHECK(oe && d40 == 0x55, "Phasor $Cn40 idle read must return {D7=0, float[6:0]=0x55} (got %02X, oe=%d)", d40, oe);
    uint8_t d20 = h.io_read(0x20, &oe, 0x7F);
    CHECK(oe && d20 == 0x7F, "Phasor $Cn20 (2nd speech socket) idle read must return {D7=0, float[6:0]=0x7F} (got %02X, oe=%d)", d20, oe);
    uint8_t d65 = h.io_read(0x65, &oe, 0x2A);
    CHECK(oe && d65 == 0x2A, "Phasor $Cn65 idle read must return {D7=0, float[6:0]=0x2A} (got %02X, oe=%d)", d65, oe);
    h.io_read(0x00, &oe, 0x7F);
    CHECK(!oe, "Phasor $Cn00 (unmapped page) must leave dout_oe=0");
    CHECK(h.dut->irq == 0, "SSI-263 cold reset must not assert IRQ");

    // 1. Exact phoneme duration at RATE=15 (responsePeriod = 256 PH0):
    //    DR=3 (2'b11): durationPeriod = (4-3)*256 = 256 -> 16 phases = 4096 PH0 ticks!
    h.io_write(0x42, 0xF0); // R2: RATE = 15
    h.io_write(0x40, 0xC1); // R0: DR = 3 (mode 3), PHON = 0x01
    h.io_write(0x43, 0x0F); // R3: CTL 1->0 (wake!), AMP = 15

    int ticks_dr3 = 0;
    while ((h.io_read(0x40, nullptr, 0x00) & 0x80) == 0) {
        ++ticks_dr3;
        CHECK(ticks_dr3 <= 5000, "Timeout waiting for SSI-263 DR=3 completion");
    }
    // Each io_read advances 1 PH0; wake occurred on R3 write, so 4096 PH0 ticks later D7==1 & IRQ==1!
    CHECK(ticks_dr3 >= 4095 && ticks_dr3 <= 4097, "DR=3 RATE=15 expected 4096 PH0 ticks, got %d", ticks_dr3);
    CHECK(h.dut->irq == 1, "Phasor mode DR=3 completion must assert direct /IRQ");
    // Reading $Cn40 must NOT clear D7 or /IRQ!
    CHECK((h.io_read(0x40, nullptr, 0x33) == 0xB3) && h.dut->irq == 1,
          "Reading $Cn40 must return {D7=1, float=0x33}=0xB3 without clearing IRQ");

    // 2. Register write clear semantics (mb-audit T263_5):
    //    Writes to R3 (with CTL=0) and R4..R7 must NOT clear D7 or /IRQ!
    h.io_write(0x43, 0x0A); // R3 with CTL=0
    CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) && h.dut->irq == 1, "R3(CTL=0) write must NOT clear D7/IRQ");
    for (uint8_t r = 4; r <= 7; ++r) {
        h.io_write(0x40 + r, 0xE0);
        CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) && h.dut->irq == 1, "R%u write must NOT clear D7/IRQ", r);
    }

    //    Write to R1 clears D7 & /IRQ without restarting timers -> repeats after 4096 PH0 (T263_6)
    h.io_write(0x41, 0x40);
    CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) == 0 && h.dut->irq == 0, "R1 write must clear D7 and /IRQ");
    for (int i = 0; i < 4100; ++i) h.step_ph0_idle();
    CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) != 0 && h.dut->irq == 1, "Phoneme must repeat and re-assert D7/IRQ");

    //    Write to R2 clears D7 & /IRQ
    h.io_write(0x42, 0xF0);
    CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) == 0 && h.dut->irq == 0, "R2 write must clear D7 and /IRQ");

    // 3. DR=2 (2'b10): durationPeriod = (4-2)*256 = 512 -> 16 phases = 8192 PH0 ticks
    h.io_write(0x43, 0x8F); // CTL=1 standby
    h.io_write(0x40, 0x81); // DR=2, PHON=1
    h.io_write(0x43, 0x0F); // CTL 1->0 wake (latches mode=2, enableInts=1)
    int ticks_dr2 = 0;
    while ((h.io_read(0x40, nullptr, 0x00) & 0x80) == 0) {
        ++ticks_dr2;
        CHECK(ticks_dr2 <= 9000, "Timeout waiting for SSI-263 DR=2 completion");
    }
    CHECK(ticks_dr2 >= 8191 && ticks_dr2 <= 8193, "DR=2 RATE=15 expected 8192 PH0 ticks, got %d", ticks_dr2);
    CHECK(h.dut->irq == 1, "DR=2 must assert direct /IRQ");

    // 4. DR=1 (2'b01, Frame/Immediate): triggers on responsePhase wrap = 16 * 256 = 4096 PH0
    //    even though durationPeriod = (4-1)*256 = 768!
    h.io_write(0x43, 0x8F); // CTL=1
    h.io_write(0x40, 0x41); // DR=1, PHON=1
    h.io_write(0x43, 0x0F); // CTL 1->0 (latches mode=1)
    int ticks_dr1 = 0;
    while ((h.io_read(0x40, nullptr, 0x00) & 0x80) == 0) {
        ++ticks_dr1;
        CHECK(ticks_dr1 <= 5000, "Timeout waiting for SSI-263 DR=1 frame completion");
    }
    CHECK(ticks_dr1 >= 4095 && ticks_dr1 <= 4097, "DR=1 (Frame mode) expected 4096 PH0 ticks, got %d", ticks_dr1);

    // 5. DR=0 (2'b00, MODE_IRQ_DISABLED): retains previous function=1 (4096 ticks),
    //    STILL sets D7=1, but MUST NOT assert /IRQ (mb-audit T263_2)!
    h.io_write(0x43, 0x8F); // CTL=1 -> clears D7 & IRQ
    CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) == 0 && h.dut->irq == 0, "CTL=1 must clear D7 and IRQ");
    h.io_write(0x40, 0x01); // DR=0, PHON=1
    h.io_write(0x43, 0x0F); // CTL 1->0 -> enableInts=0, retains function=1!
    for (int i = 0; i < 4110; ++i) {
        h.step_ph0_idle();
        CHECK(h.dut->irq == 0, "DR=00 (MODE_IRQ_DISABLED) must NEVER assert /IRQ");
    }
    CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) != 0, "DR=00 must still set D7=1 on phoneme completion");

    // 6. Live Mode-Switch IRQ Handoff (Phasor <-> Mockingboard <-> Echo+, T263_8) & Warm Reset (Reset2)
    h.io_write(0x43, 0x8F);
    h.io_write(0x40, 0xC1); // DR=3
    h.io_write(0x8C, 0x0C); // VIA2 PCR = 0x0C (CA1 negative-edge active)
    h.io_write(0x8E, 0x82); // VIA2 IER: enable CA1 (bit 1)
    h.io_write(0x8D, 0x7F); // Clear VIA2 IFR
    h.io_write(0x43, 0x0F); // Wake in Phasor mode
    for (int i = 0; i < 4110; ++i) h.step_ph0_idle();
    CHECK(h.dut->irq == 1, "Phasor mode direct SSI-263 IRQ active");
    CHECK((h.io_read(0x8D) & 0x02) == 0, "VIA2.IFR[1] must remain 0 while in Phasor mode");

    // Switch Phasor -> Echo+ ($C0nF): masks direct IRQ AND keeps VIA2.IFR[1] == 0!
    h.dev_read(0x0F);
    CHECK(h.dut->irq == 0, "Echo+ mode must mask direct SSI-263 /IRQ");
    CHECK((h.io_read(0x8D) & 0x02) == 0, "Echo+ mode must not set VIA2.IFR[1]");

    // Switch Echo+ -> Phasor ($C0nD): re-exposes still-asserted direct /IRQ!
    h.dev_read(0x0D);
    CHECK(h.dut->irq == 1, "Returning to Phasor mode must re-expose active SSI-263 /IRQ");

    // Switch Phasor -> Mockingboard ($C0n8): drops direct IRQ and negative-edge latches VIA2.IFR[1]!
    h.dev_read(0x08);
    CHECK((h.io_read(0x8D) & 0x02) == 0x02, "Switching Phasor->MB with active A/!R must latch VIA2.IFR[1]");
    CHECK(h.dut->irq == 1, "VIA2 CA1 IER enabled -> VIA2 asserts IRQ in MB mode");
    h.io_write(0x8D, 0x02); // Clear VIA2.IFR[1]
    CHECK(h.dut->irq == 0, "Clearing VIA2.IFR[1] deasserts IRQ while A/!R stays low");

    // Switch MB -> Phasor ($C0nD) while A/!R is still low -> direct IRQ asserts immediately!
    h.dev_read(0x0D);
    CHECK(h.dut->irq == 1, "Switching MB->Phasor while D7==1 must assert direct /IRQ immediately");

    // Warm /RESET while D7==1 in Phasor mode (SSI-263AP !PD/!RST wired to /RESET):
    //   - Reverts GAL to Mockingboard mode -> deasserts direct /IRQ!
    //   - Resets VIA2 (IFR=0, IER=0) -> IRQ=0!
    //   - Powers down SSI-263AP (CTL=1, D7=0, A/!R=1, audio=0) so switching back
    //     to Phasor mode ($C0nD) sees D7==0 & /IRQ==0 (mb-audit Reset2 @ssi263a_ap),
    //     while preserving R0..R2 & R4 so lowering CTL resumes without reprogramming!
    h.warm_reset_card();
    CHECK(h.dut->irq == 0, "Warm /RESET must revert GAL to MB mode and deassert /IRQ");
    h.dev_read(0x0D);
    CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) == 0 && h.dut->irq == 0,
          "SSI-263AP !PD/!RST must power down and clear D7/IRQ across warm /RESET");
    CHECK((int16_t)h.dut->audio_l == 0 && (int16_t)h.dut->audio_r == 0,
          "SSI-263AP warm /RESET must discharge vocal tract output to 0");
    // Resume solely by lowering CTL (R3 = $0F); R0=$C1 and R2=$F0 must have persisted!
    h.io_write(0x43, 0x0F);
    int ticks_resume = 0;
    while ((h.io_read(0x40, nullptr, 0x00) & 0x80) == 0) {
        ++ticks_resume;
        CHECK(ticks_resume <= 5000, "Timeout waiting for SSI-263AP post-warm-reset resume");
    }
    CHECK(ticks_resume >= 4095 && ticks_resume <= 4097 && h.dut->irq == 1,
          "SSI-263AP must preserve R0/R2 across warm /RESET (expected ~4096 ticks, got %d)", ticks_resume);

    // Hardware-verified $Csnn I/O write mapping (mb-audit T263_9):
    // VIA pages without A6/A5 ($Cn0x, $Cn1x, $Cn8x, $Cn9x) must NOT select SSI-263,
    // while A6 ($Cn4x..$Cn7x, $CnCx..$CnFx) selects Socket 1 and A5 selects Socket 2.
    h.cold_reset_card();
    h.dev_read(0x0D);
    h.io_write(0x42, 0xF0);
    for (int page = 0; page < 16; ++page) {
        uint8_t base = (uint8_t)(page << 4);
        h.io_write(0x43, 0x80); // power down Socket 1
        h.io_write(0x40, 0x00); // DR=00 (no IRQ)
        h.io_write(base + 3, 0x00); // attempt CTL 1->0 at $CsX3
        h.io_write(0x40, 0xC0); // DR=3
        for (int i = 0; i < 4110; ++i) h.step_ph0_idle();
        bool got_d7 = (h.io_read(0x40, nullptr, 0x00) & 0x80) != 0;
        bool exp_d7 = (base & 0x40) != 0;
        CHECK(got_d7 == exp_d7, "T263_9 Socket 1 mapping mismatch at $Cn%02X (got %d, exp %d)",
              base + 3, got_d7, exp_d7);
    }

    printf("  PASS: SSI-263AP DR1:0 timing, D7/R0-R7 clear, MB/Phasor/Echo+ IRQ handoff, T263_9 map & warm reset\n");
}

// =============================================================================
// Test 7: SSI-263 SC-02 5-Formant Vocal-Tract Synthesis (Voiced, Fricative & Nasal)
// =============================================================================
static int32_t measure_phoneme_speech(PhasorHarness& h, uint8_t phon, uint8_t pitch, int* zc_out) {
    h.io_write(0x43, 0x8F);             // CTL = 1
    h.io_write(0x41, pitch);            // R1: INFLECT
    h.io_write(0x42, 0xA8);             // R2: RATE=10
    h.io_write(0x44, 0xE7);             // R4: FILFREQ
    h.io_write(0x40, 0xC0 | (phon & 0x3F)); // R0: DR=3, PHON
    h.io_write(0x43, 0x2F);             // R3: CTL=0, ART=2, AMP=15

    int32_t peak = 0;
    int zc = 0;
    int16_t prev = (int16_t)h.dut->audio_l;
    for (int i = 0; i < 48000; ++i) {
        h.step_ph0_idle();
        int16_t al = (int16_t)h.dut->audio_l;
        int16_t ar = (int16_t)h.dut->audio_r;
        CHECK(al == ar, "Centered speech must output identical L==R when PSGs are silent (%d vs %d)", al, ar);
        int32_t mag = std::abs((int32_t)al);
        if (mag > peak) peak = mag;
        if ((prev < 0 && al >= 0) || (prev >= 0 && al < 0)) ++zc;
        prev = al;
    }
    if (zc_out) *zc_out = zc;
    return peak;
}

static void test_ssi263_vocal_tract_synthesis(PhasorHarness& h) {
    h.dut->card_mode = 1;
    h.dut->vol_sel   = 0;

    int zc_voiced = 0, zc_fric_s = 0, zc_fric_f = 0, zc_nasal = 0;
    h.cold_reset_card();
    int32_t pk_voiced = measure_phoneme_speech(h, 0x01, 0x58, &zc_voiced); // $01 = 'E'  (voiced vowel)
    h.cold_reset_card();
    int32_t pk_fric_s = measure_phoneme_speech(h, 0x30, 0x58, &zc_fric_s); // $30 = 'S'  (unvoiced fricative, FRIC2)
    h.cold_reset_card();
    int32_t pk_fric_f = measure_phoneme_speech(h, 0x32, 0x58, &zc_fric_f); // $32 = 'F'  (unvoiced fricative, FRIC1)
    h.cold_reset_card();
    int32_t pk_nasal  = measure_phoneme_speech(h, 0x37, 0x48, &zc_nasal);  // $37 = 'M'  (voiced nasal, F2Q=0x3E)

    CHECK(pk_voiced > 1000 && zc_voiced >= 8,
          "Voiced vowel phoneme ($01) synthesis failed (peak=%d, zc=%d)", pk_voiced, zc_voiced);
    CHECK(pk_fric_s > 100 && zc_fric_s >= 40,
          "Fricative 'S' phoneme ($30, FRIC2) synthesis failed (peak=%d, zc=%d)", pk_fric_s, zc_fric_s);
    CHECK(pk_fric_f > 50 && zc_fric_f >= 40,
          "Fricative 'F' phoneme ($32, FRIC1) synthesis failed (peak=%d, zc=%d)", pk_fric_f, zc_fric_f);
    CHECK(pk_nasal > 1000 && zc_nasal >= 8,
          "Nasal phoneme ($37) synthesis failed (peak=%d, zc=%d)", pk_nasal, zc_nasal);

    printf("  PASS: SSI-263 SC-02 5-formant synthesis (voiced=%d/zc=%d, 'S'=%d/zc=%d, 'F'=%d/zc=%d, nasal=%d/zc=%d)\n",
           pk_voiced, zc_voiced, pk_fric_s, zc_fric_s, pk_fric_f, zc_fric_f, pk_nasal, zc_nasal);
}

// =============================================================================
// Test 8: Dual SSI-263AP ($Cn20 + $Cn40 + $Cn60 Broadcast) & Smart Stereo Panning
// =============================================================================
static void test_dual_ssi263_and_smart_stereo(PhasorHarness& h) {
    h.dut->card_mode = 1;
    h.dut->vol_sel   = 0;
    h.cold_reset_card();

    // 1. Mockingboard mode: Socket 2 ($Cn20) A/!R routes to VIA1.CA1 ($Cn0D bit 1)
    h.io_write(0x0C, 0x0C); // VIA1 PCR = $0C (CA1 negative-edge active)
    h.io_write(0x0E, 0x82); // VIA1 IER = enable CA1
    h.io_write(0x0D, 0x7F); // Clear VIA1 IFR
    h.io_write(0x22, 0xF0); // Socket 2 RATE = 15
    h.io_write(0x20, 0xC1); // Socket 2 DR = 3, PHON = 1
    h.io_write(0x23, 0x00); // Socket 2 CTL 1->0 (silent probe AMP=0!)
    for (int i = 0; i < 4110; ++i) h.step_ph0_idle();
    CHECK((h.io_read(0x0D) & 0x02) == 0x02 && h.dut->irq == 1,
          "Mockingboard mode Socket 2 ($Cn20) completion must latch VIA1.CA1 (IFR[1]) & assert /IRQ");
    CHECK((h.io_read(0x8D) & 0x02) == 0x00,
          "Socket 2 ($Cn20) completion must not touch VIA2.IFR[1]");

    // Because Socket 2 only ran a silent probe (AMP=0), audible speech on Socket 1 ($Cn40)
    // MUST remain centered (L == R)!
    h.io_write(0x23, 0x80); // Power down Socket 2
    h.io_write(0x0D, 0x7F); // Clear VIA1 IFR
    int zc_s1 = 0;
    int32_t pk_s1 = measure_phoneme_speech(h, 0x01, 0x58, &zc_s1); // checks L == R every cycle!
    CHECK(pk_s1 > 1000 && zc_s1 >= 8, "Socket 1 centered speech after silent Socket 2 probe failed");

    // 2. Audible speech on Socket 2 ($Cn20) ALONE after cold reset must ALSO be centered (L == R)!
    h.cold_reset_card();
    h.dev_read(0x0D); // Phasor Native mode
    h.io_write(0x23, 0x8F);
    h.io_write(0x21, 0x58);
    h.io_write(0x22, 0xA8);
    h.io_write(0x24, 0xE7);
    h.io_write(0x20, 0xC1);
    h.io_write(0x23, 0x2F); // Audible speech on Socket 2 only
    int32_t pk_s2_mono = 0;
    for (int i = 0; i < 24000; ++i) {
        h.step_ph0_idle();
        int16_t al = (int16_t)h.dut->audio_l;
        int16_t ar = (int16_t)h.dut->audio_r;
        CHECK(al == ar, "Single-socket Socket 2 ($Cn20) speech must stay centered L==R (got %d vs %d)", al, ar);
        pk_s2_mono = std::max<int32_t>(pk_s2_mono, std::abs((int32_t)al));
    }
    CHECK(pk_s2_mono > 1000, "Socket 2 centered speech output silent (peak=%d)", pk_s2_mono);

    // 3. Now wake Socket 1 ($Cn40) with audible speech too -> automatic true stereo panning engages!
    //    Socket 2 ($Cn20) -> Left channel, Socket 1 ($Cn40) -> Right channel!
    h.io_write(0x43, 0x8F);
    h.io_write(0x41, 0x48);
    h.io_write(0x42, 0xA8);
    h.io_write(0x44, 0xE7);
    h.io_write(0x40, 0xF0); // DR=3, PHON=$30 ('S' fricative on Right)
    h.io_write(0x43, 0x2F); // Wake Socket 1 audibly -> dual_ssi_stereo = 1!

    bool saw_stereo_diff = false;
    for (int i = 0; i < 24000; ++i) {
        h.step_ph0_idle();
        if ((int16_t)h.dut->audio_l != (int16_t)h.dut->audio_r)
            saw_stereo_diff = true;
    }
    CHECK(saw_stereo_diff, "Dual-SSI audible speech must pan independently across Left ($Cn20) and Right ($Cn40)");

    // Silence Socket 1 via warm reset (clears vocal tract to 0), wake ONLY Socket 2 -> pure Left (audio_r == 0)!
    h.warm_reset_card();
    h.dev_read(0x0D);
    h.io_write(0x23, 0x2F); // Resume Socket 2 only (dual_ssi_stereo remains 1 until cold reset)
    int32_t pk_left_only = 0;
    for (int i = 0; i < 20000; ++i) {
        h.step_ph0_idle();
        CHECK((int16_t)h.dut->audio_r == 0, "Dual-SSI mode with Socket 1 powered down must keep Right==0 (got %d)",
              (int16_t)h.dut->audio_r);
        pk_left_only = std::max<int32_t>(pk_left_only, std::abs((int16_t)h.dut->audio_l));
    }
    CHECK(pk_left_only > 1000, "Dual-SSI mode Socket 2 Left channel silent (peak=%d)", pk_left_only);

    // 4. $Cn60 Dual-Socket Broadcast Write & A5-Priority D7 Readback
    h.warm_reset_card();
    h.dev_read(0x0D);
    h.io_write(0x62, 0xF0); // Broadcast RATE=15 to BOTH sockets
    h.io_write(0x60, 0xC1); // Broadcast DR=3, PHON=1 to BOTH sockets
    h.io_write(0x63, 0x00); // Broadcast CTL 1->0 to BOTH sockets
    for (int i = 0; i < 4110; ++i) h.step_ph0_idle();
    CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) != 0, "$Cn60 broadcast must wake Socket 1 ($Cn40)");
    CHECK((h.io_read(0x20, nullptr, 0x00) & 0x80) != 0, "$Cn60 broadcast must wake Socket 2 ($Cn20)");
    CHECK((h.io_read(0x60, nullptr, 0x00) & 0x80) != 0 && h.dut->irq == 1,
          "$Cn60 read must report D7=1 and assert direct /IRQ");

    // Clear ONLY Socket 2 ($Cn21): Socket 1 D7 is still 1, so /IRQ stays 1,
    // $Cn20 reads D7=0, $Cn40 reads D7=1, and $Cn60 (both selected) OR-reads D7=1!
    h.io_write(0x21, 0x00);
    CHECK((h.io_read(0x20, nullptr, 0x00) & 0x80) == 0, "Socket 2 R1 write must clear Socket 2 D7");
    CHECK((h.io_read(0x40, nullptr, 0x00) & 0x80) != 0, "Socket 2 R1 write must leave Socket 1 D7=1");
    CHECK((h.io_read(0x60, nullptr, 0x00) & 0x80) != 0, "$Cn60 dual-select read must OR D7 (1 | 0 = 1)");
    CHECK(h.dut->irq == 1, "Direct /IRQ must remain asserted while Socket 1 A/!R is still active");
    h.io_write(0x41, 0x00);
    CHECK((h.io_read(0x60, nullptr, 0x00) & 0x80) == 0 && h.dut->irq == 0,
          "Clearing Socket 1 R1 as well must clear $Cn60 D7 and release direct /IRQ");

    printf("  PASS: Dual SSI-263AP ($Cn20/$Cn40/$Cn60), dual-select D7 OR-read & smart centered->stereo panning\n");
}

// =============================================================================
// Test 9: Votrax SC-01A Compatibility on VIA1 ORB ($Cn00, PCR=$B0 -> VIA1.CB1)
// =============================================================================
static void test_votrax_sc01_compat(PhasorHarness& h) {
    h.dut->card_mode = 1; // Phasor card in default Mockingboard mode after reset
    h.dut->vol_sel   = 0;
    h.cold_reset_card();

    // 1. mb-audit DetectSC01 / KickSC01 sequence (PCR=$B0, DDRB=$FF, ORB=$3F STOP):
    //    Must remain silent (STOP -> PA), leave CA1 untouched, and set VIA1.IFR[4] ($10)
    //    at ~98,304 PH0 cycles (< 166,018 DetectSC01 timeout) as a one-shot!
    h.io_write(0x0E, 0x10); // Disable CB1 IRQ
    h.io_write(0x0C, 0xB0); // PCR = $B0 (CB2 write-pulse + CB1 positive-edge)
    h.io_write(0x0D, 0x10); // Clear CB1 IFR
    h.io_write(0x02, 0xFF); // DDRB = $FF
    h.io_write(0x00, 0x3F); // ORB = $3F (SC-01 STOP)

    int sc01_ticks = 0;
    while ((h.io_read(0x0D) & 0x10) == 0) {
        CHECK((int16_t)h.dut->audio_l == 0 && (int16_t)h.dut->audio_r == 0,
              "SC-01 STOP ($3F) must produce exact silence (tick=%d, L=%d)", sc01_ticks, (int16_t)h.dut->audio_l);
        ++sc01_ticks;
        CHECK(sc01_ticks <= 120000, "Timeout waiting for SC-01 STOP completion on VIA1.CB1");
    }
    CHECK(sc01_ticks >= 98290 && sc01_ticks <= 98320,
          "SC-01 phoneme duration expected ~98304 PH0 ticks, got %d", sc01_ticks);
    CHECK((h.io_read(0x0D) & 0x02) == 0, "SC-01 completion must NOT set VIA1.CA1 (IFR[1])");

    // One-shot verification: clearing VIA1.IFR[4] must NOT re-trigger without a new ORB write!
    h.io_write(0x0D, 0x10);
    for (int i = 0; i < 105000; ++i) h.step_ph0_idle();
    CHECK((h.io_read(0x0D) & 0x10) == 0, "SC-01 phoneme must be one-shot (must not repeat after completion)");

    // 2. Ape Escape (R6522 Port B passive pull-up): DDRB = $BF (bit 6 input -> pulled high to 1) + ORB = $3F
    h.io_write(0x02, 0xBF);
    h.io_write(0x00, 0x3F); // Effective Port B = ($3F & $BF) | $40 = $7F -> phoneme $3F (STOP)
    int ape_ticks = 0;
    while ((h.io_read(0x0D) & 0x10) == 0) {
        ++ape_ticks;
        CHECK(ape_ticks <= 120000, "Ape Escape (DDRB=$BF) hung waiting for VIA1.IFR[4]!");
    }
    CHECK(ape_ticks >= 98290 && ape_ticks <= 98320, "Ape Escape SC-01 duration mismatch (%d)", ape_ticks);

    // 3. Crime Wave / Spy Strikes Back IRQ-driven audible SC-01 speech (IER=$90, centered L==R)
    h.io_write(0x02, 0xFF);
    h.io_write(0x0D, 0x7F);
    h.io_write(0x0E, 0x90); // Enable CB1 IRQ
    h.io_write(0x00, 0x2C); // SC-01 $2C ('E' vowel -> SSI-263 $01)
    CHECK(h.dut->irq == 0, "SC-01 write must acknowledge/clear CB1 IRQ until phoneme completes");

    int32_t pk_sc01 = 0;
    int sc01_irq_ticks = 0;
    while (h.dut->irq == 0) {
        h.step_ph0_idle();
        int16_t al = (int16_t)h.dut->audio_l;
        int16_t ar = (int16_t)h.dut->audio_r;
        CHECK(al == ar, "SC-01 speech must output centered L==R (%d vs %d)", al, ar);
        pk_sc01 = std::max<int32_t>(pk_sc01, std::abs((int32_t)al));
        ++sc01_irq_ticks;
        CHECK(sc01_irq_ticks <= 120000, "Timeout waiting for SC-01 CB1 /IRQ");
    }
    CHECK(pk_sc01 > 1000, "Audible SC-01 vowel ($2C) synthesis failed (peak=%d)", pk_sc01);
    // Writing next SC-01 phoneme to ORB ($Cn00) must clear VIA1.IFR[4] & /IRQ immediately!
    h.io_write(0x00, 0x3F);
    CHECK(h.dut->irq == 0 && (h.io_read(0x0D) & 0x10) == 0,
          "Next SC-01 ORB write must clear VIA1.IFR[4] and deassert /IRQ");
    for (int i = 0; i < 105000; ++i) h.step_ph0_idle();

    // 4. Port-A PCR[3:0] independence (PCR = $BC) & 4-level I2:I1 (PB7:PB6) inflection pitch scaling
    h.io_write(0x0C, 0xBC); // Port B = $B (SC-01 CB2 pulse + CB1 pos-edge), Port A = $C (CA2 low)
    int zc_inf[4] = {0, 0, 0, 0};
    for (int inf = 0; inf < 4; ++inf) {
        // Pre-settle vowel '$2C' on inf==0, or measure steady-state hysteresis zero-crossings
        h.io_write(0x0D, 0x7F);
        h.io_write(0x00, (uint8_t)((inf << 6) | 0x2C)); // I2:I1 = inf, phoneme = $2C ('E' vowel)
        bool pos_arm = false;
        int ticks_inf = 0;
        while (h.dut->irq == 0) {
            h.step_ph0_idle();
            if (ticks_inf >= 20000) {
                int16_t al = (int16_t)h.dut->audio_l;
                if (al >= 800) pos_arm = true;
                else if (al <= -800 && pos_arm) {
                    ++zc_inf[inf];
                    pos_arm = false;
                }
            }
            ++ticks_inf;
            CHECK(ticks_inf <= 120000, "Timeout waiting for SC-01 CB1 /IRQ under PCR=$BC (inf=%d)", inf);
        }
    }
    CHECK(zc_inf[0] > 4 && zc_inf[0] < zc_inf[1] && zc_inf[1] < zc_inf[2] && zc_inf[2] < zc_inf[3],
          "SC-01 I2:I1 4-level inflection pitch must scale monotonically (zc=%d,%d,%d,%d)",
          zc_inf[0], zc_inf[1], zc_inf[2], zc_inf[3]);

    // DisableSC01 (PCR = $00): ORB writes for AY1 PSG control must NOT trigger SC-01!
    h.io_write(0x0C, 0x00);
    h.io_write(0x0E, 0x10);
    for (int i = 0; i < 105000; ++i) h.step_ph0_idle();
    h.io_write(0x0D, 0x7F);
    h.io_write(0x00, 0x2C); // Normal AY ORB write with PCR=$00
    for (int i = 0; i < 105000; ++i) h.step_ph0_idle();
    CHECK((h.io_read(0x0D) & 0x10) == 0, "VIA1 ORB write with PCR=$00 must NOT trigger SC-01");

    // And SC-01 activity on Socket 2 must NOT have set ssi2_native_used, so single-chip
    // Socket 1 ($Cn40) speech still plays centered (L == R)!
    int zc_after_sc01 = 0;
    int32_t pk_after = measure_phoneme_speech(h, 0x01, 0x58, &zc_after_sc01);
    CHECK(pk_after > 1000, "Post-SC01 Socket 1 centered speech failed");

    printf("  PASS: Votrax SC-01A VIA1 ORB/CB1 handshake, Ape Escape DDRB=$BF & centered speech (peak=%d)\n", pk_sc01);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    printf("=== Phasor GS Hardware Accuracy Unit Test Bench ===\n");

    PhasorHarness h;
    test_6522_reset_and_ports(h);
    test_6522_timers_cycle_exact(h);
    test_ay8913_bus_and_masks(h);
    test_phasor_gal_and_gh1192(h);
    test_audio_freq_stereo_and_vol(h);
    test_ssi263_timing_irq_and_handoff(h);
    test_ssi263_vocal_tract_synthesis(h);
    test_dual_ssi263_and_smart_stereo(h);
    test_votrax_sc01_compat(h);

    printf("=== ALL PHASOR + DUAL SSI-263AP + SC-01A TESTS PASSED (%d assertions) ===\n", g_checks);
    return 0;
}
