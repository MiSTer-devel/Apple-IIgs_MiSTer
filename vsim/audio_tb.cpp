#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cmath>
#include <vector>
#include "Vsound.h"
#include "verilated.h"

struct AudioHarness {
    Vsound dut;
    uint64_t tick_count = 0;
    bool clk7 = false;

    AudioHarness() {
        dut.CLK_14M = 0;
        dut.clk_7M_en = 0;
        dut.ph0_en = 0;
        dut.select = 0;
        dut.reset = 1;
        dut.wr = 0;
        dut.host_addr = 0;
        dut.host_data_in = 0;
        dut.speaker_state = 0;
        dut.audio_mode = 0;
        dut.adc_data = 0x80;
    }

    void tick(int n = 1) {
        for (int i = 0; i < n; i++) {
            clk7 = !clk7;
            dut.clk_7M_en = clk7 ? 1 : 0;
            dut.CLK_14M = 0;
            dut.eval();
            dut.CLK_14M = 1;
            dut.eval();
            tick_count++;
        }
    }

    void reset() {
        dut.reset = 1;
        dut.select = 0;
        dut.ph0_en = 0;
        dut.wr = 0;
        tick(64);
        dut.reset = 0;
        tick(32);
    }

    // Perform a realistic 1 MHz-synced SoundGLU write (14 ticks total, ph0_en on final tick)
    void glu_write(uint8_t reg, uint8_t val, int cycle_ticks = 14) {
        dut.host_addr = reg & 3;
        dut.host_data_in = val;
        dut.wr = 1;
        dut.select = 1;
        for (int i = 0; i < cycle_ticks - 1; i++) {
            dut.ph0_en = 0;
            tick(1);
        }
        dut.ph0_en = 1;
        tick(1);
        dut.ph0_en = 0;
        dut.select = 0;
        dut.wr = 0;
    }

    uint8_t glu_read(uint8_t reg, int cycle_ticks = 14) {
        dut.host_addr = reg & 3;
        dut.wr = 0;
        dut.select = 1;
        for (int i = 0; i < cycle_ticks - 1; i++) {
            dut.ph0_en = 0;
            tick(1);
        }
        uint8_t val = dut.host_data_out;
        dut.ph0_en = 1;
        tick(1);
        dut.ph0_en = 0;
        dut.select = 0;
        return val;
    }

    void wait_glu_idle() {
        for (int i = 0; i < 64; i++) {
            if ((glu_read(0, 4) & 0x80) == 0) return;
        }
    }

    void doc_write(uint8_t reg, uint8_t val, uint8_t vol = 15) {
        glu_write(0, 0x00 | (vol & 0x0F));
        glu_write(2, reg);
        glu_write(3, 0x00);
        glu_write(1, val);
        tick(20);
    }

    uint8_t doc_read(uint8_t reg, uint8_t vol = 15) {
        // Use auto-increment ($20, matching Apple IIgs ROM FF:7345) so the
        // second pipeline read fetches reg+1 instead of double-popping $E0.
        glu_write(0, 0x20 | (vol & 0x0F));
        glu_write(2, reg);
        glu_write(3, 0x00);
        glu_read(1); // prime pipeline (fetches reg, advances SNDAPL to reg+1)
        tick(20);
        uint8_t v = glu_read(1);
        tick(20);
        return v;
    }

    void ram_write(uint16_t addr, uint8_t val, uint8_t vol = 15) {
        glu_write(0, 0x40 | (vol & 0x0F));
        glu_write(2, addr & 0xFF);
        glu_write(3, (addr >> 8) & 0xFF);
        glu_write(1, val);
        tick(20);
    }
};

static int g_failures = 0;
#define CHECK(cond, fmt, ...) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        g_failures++; \
    } \
} while (0)

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    AudioHarness h;

    // -------------------------------------------------------------------------
    // Test 1: SoundGLU Auto-Increment & Immediate SNDAPL Rewrite Across All Phases
    // (Verifies no deferred increment_pending corrupts SNDAPL/SNDAPH)
    // -------------------------------------------------------------------------
    h.reset();
    for (int phase = 0; phase < 16; phase++) {
        h.tick(1);
        // Enable RAM + Auto-Inc
        h.glu_write(0, 0x6F);
        h.glu_write(2, 0xFC);
        h.glu_write(3, 0x12);
        for (int b = 0; b < 8; b++) {
            h.glu_write(1, 0xA0 + b);
            // Only 4 fast cycles (4 ticks at 14.3 MHz) between $C03D phi2 and next cycle start!
            h.tick(4);
        }
        h.tick(20);
        uint16_t ptr = h.glu_read(2) | (uint16_t(h.glu_read(3)) << 8);
        CHECK(ptr == 0x1304, "phase %d: expected auto-inc ptr 0x1304, got 0x%04X", phase, ptr);

        // Immediately rewrite SNDAPL after an auto-inc $C03D write (minimum 14.3 MHz gap: 3 fast ticks + 14 slow ticks)
        h.glu_write(1, 0x55);
        h.tick(3);
        h.glu_write(2, 0x40);
        h.glu_write(3, 0x00);
        h.tick(20);
        uint16_t ptr2 = h.glu_read(2) | (uint16_t(h.glu_read(3)) << 8);
        CHECK(ptr2 == 0x0040, "phase %d: SNDAPL corrupted by stale auto-inc! got 0x%04X", phase, ptr2);

        // Verify all 8 written bytes in DOC RAM at 0x12FC..0x1303
        h.glu_write(2, 0xFC);
        h.glu_write(3, 0x12);
        h.glu_read(1); // prime
        h.tick(4);
        for (int b = 0; b < 8; b++) {
            uint8_t got = h.glu_read(1);
            h.tick(4);
            CHECK(got == (0xA0 + b), "phase %d byte %d: expected 0x%02X got 0x%02X", phase, b, 0xA0 + b, got);
        }
    }

    // -------------------------------------------------------------------------
    // Test 2: Physical ROM 03 OIR ($E0) Captures (PR #14) & No Dropped IRQs
    //   Case A: osc 1..4 all end together -> 43 45 47 49 C9
    //   Case B: osc 4 ends first, then 1..3 -> 49 43 45 47 C7
    // -------------------------------------------------------------------------
    auto setup_oneshot_page = [&]() {
        h.reset();
        for (int i = 0; i < 256; i++) h.ram_write(0x0100 + i, 0x90);
        h.doc_write(0xE1, 31 << 1); // 32 oscillators enabled ($3E, ROM 03 default)
    };

    auto wait_irq = [&](int max_rounds = 10) {
        for (int t = 0; t < 16 * 36 * max_rounds; t++) {
            if (h.dut.irq) break;
            h.tick(1);
        }
    };

    // Case A: all four (osc 1, 2, 3, 4) end together -> 43 45 47 49 C9
    setup_oneshot_page();
    for (int o = 1; o <= 4; o++) {
        h.doc_write(0x00 + o, 0x00);
        h.doc_write(0x20 + o, 0x80);
        h.doc_write(0x40 + o, 0x80);
        h.doc_write(0x80 + o, 0x01);
        h.doc_write(0xC0 + o, 0x00);
        h.doc_write(0xA0 + o, 0x0B); // One-Shot + IRQ + Halted
    }
    h.tick(16 * 40); // let prevhalt settle across a full 32-osc scan
    for (int o = 1; o <= 4; o++) h.doc_write(0xA0 + o, 0x0A); // start One-Shot + IRQ
    wait_irq(10);
    h.tick(16 * 8); // let osc 2..4 finish in the same round (scanner now in 9..31)
    CHECK(h.dut.irq == 1, "Case A: expected DOC IRQ high");
    {
        const uint8_t expA[5] = {0x43, 0x45, 0x47, 0x49, 0xC9};
        for (int k = 0; k < 5; k++) {
            if (k < 4) wait_irq(2);
            else h.tick(16 * 36);
            uint8_t v = h.doc_read(0xE0);
            CHECK(v == expA[k], "Case A read %d: expected 0x%02X got 0x%02X", k, expA[k], v);
        }
        CHECK(h.dut.irq == 0, "Case A: expected DOC IRQ cleared");
    }

    // Case B: osc 4 ends first, then osc 1, 2, 3 end before OIR is read -> 49 43 45 47 C7
    setup_oneshot_page();
    for (int o = 1; o <= 4; o++) {
        uint8_t fh = (o == 4) ? 0x80 : 0x20;
        h.doc_write(0x00 + o, 0x00);
        h.doc_write(0x20 + o, fh);
        h.doc_write(0x40 + o, 0x80);
        h.doc_write(0x80 + o, 0x01);
        h.doc_write(0xC0 + o, 0x00);
        h.doc_write(0xA0 + o, 0x0B);
    }
    h.tick(16 * 40);
    for (int o = 1; o <= 4; o++) h.doc_write(0xA0 + o, 0x0A);
    h.tick(16 * 34 * 24); // osc 4 latched OIR at ~5 rounds, then 1..3 set irq_pending at ~17 rounds
    {
        const uint8_t expB[5] = {0x49, 0x43, 0x45, 0x47, 0xC7};
        for (int k = 0; k < 5; k++) {
            if (k < 4) wait_irq(2);
            else h.tick(16 * 36);
            uint8_t v = h.doc_read(0xE0);
            CHECK(v == expB[k], "Case B read %d: expected 0x%02X got 0x%02X", k, expB[k], v);
        }
    }

    // Case C: Boundary race sweep — read $E0 right around oscillator wrap across 64 phase offsets;
    // every wrap MUST be observed exactly once (never swallowed!).
    setup_oneshot_page();
    h.doc_write(0xE1, 1 << 1); // 2 oscs
    for (int trial = 0; trial < 64; trial++) {
        h.doc_write(0x00, 0x00);
        h.doc_write(0x20, 0x80); // wraps in 3 scans
        h.doc_write(0x40, 0x80);
        h.doc_write(0x80, 0x01);
        h.doc_write(0xC0, 0x00);
        h.doc_write(0xA0, 0x0B);
        h.tick(16 * 6 + trial);
        h.doc_write(0xA0, 0x0A);

        // Prime $E0 read and poll across the exact wrap boundary
        h.glu_write(0, 0x0F);
        h.glu_write(2, 0xE0);
        h.glu_read(1); // prime
        bool seen_osc0 = false;
        for (int poll = 0; poll < 30; poll++) {
            h.tick(3);
            uint8_t r = h.glu_read(1);
            if ((r & 0x80) == 0) {
                CHECK((r & 0x3E) == 0x00, "trial %d: wrong osc in OIR 0x%02X", trial, r);
                seen_osc0 = true;
                break;
            }
        }
        CHECK(seen_osc0, "trial %d: oscillator 0 interrupt was SWALLOWED on boundary!", trial);
    }

    // -------------------------------------------------------------------------
    // Test 3: Swap Mode Isolation (Even Swap Osc 2 MUST NOT Reset Neighbor Osc 1!)
    // + FTA Delta Demo (Even Swap + Odd One-Shot halts) & SoundSmith POLY.SYNTH (Even One-Shot + Odd Swap loops)
    // -------------------------------------------------------------------------
    h.reset();
    for (int i = 0; i < 256; i++) {
        h.ram_write(0x0100 + i, 0xA0);
        h.ram_write(0x0200 + i, 0x60);
    }
    h.doc_write(0xE1, 3 << 1); // 4 oscs (0..3)
    // Osc 1: Free-Run slow ramp (freq = 0x0200 -> 1 byte per scan, 256 scans to wrap)
    h.doc_write(0x01, 0x00); h.doc_write(0x21, 0x02); h.doc_write(0x41, 0x80);
    h.doc_write(0x81, 0x01); h.doc_write(0xC1, 0x00); h.doc_write(0xA1, 0x00);
    // Osc 2 & 3: Fast Swap pair (freq = 0x8000 -> wraps every ~3 scans!)
    for (int o = 2; o <= 3; o++) {
        h.doc_write(0x00 + o, 0x00); h.doc_write(0x20 + o, 0x80); h.doc_write(0x40 + o, 0x80);
        h.doc_write(0x80 + o, (o == 2) ? 0x01 : 0x02); h.doc_write(0xC0 + o, 0x00);
        h.doc_write(0xA0 + o, (o == 2) ? 0x07 : 0x07);
    }
    h.tick(16 * 8);
    h.doc_write(0xA2, 0x06); // Start Osc 2 in Swap mode while Osc 3 waits halted in Swap mode
    // Let Osc 2<->3 swap dozens of times over 180 scans, while Osc 1 with IRQ enabled ($08) should wrap at 256 scans!
    h.doc_write(0xA1, 0x08); // Free-run + IRQ on Osc 1
    bool osc1_wrapped = false;
    for (int step = 0; step < 320; step++) {
        h.tick(16 * 6);
        if (h.dut.irq) { osc1_wrapped = true; break; }
    }
    CHECK(osc1_wrapped, "Osc 1 never wrapped — Even Swap Osc 2 falsely hard-synced Osc 1!");

    // FTA Delta Demo intro voice: Osc 0 = Swap (mode 3), Osc 1 = One-Shot (mode 1, halted) -> plays once & both halt
    h.reset();
    for (int i = 0; i < 256; i++) h.ram_write(0x0100 + i, 0xA0);
    h.doc_write(0xE1, 1 << 1);
    for (int o = 0; o <= 1; o++) {
        h.doc_write(0x00 + o, 0x00); h.doc_write(0x20 + o, 0x40); h.doc_write(0x40 + o, 0x80);
        h.doc_write(0x80 + o, 0x01); h.doc_write(0xC0 + o, 0x00);
    }
    h.doc_write(0xA0, 0x07); // Swap halted
    h.doc_write(0xA1, 0x03); // One-shot halted
    h.tick(16 * 8);
    h.doc_write(0xA0, 0x06); // Start Osc 0 Swap
    h.tick(16 * 4 * 40);     // Wait past both tables
    CHECK((h.doc_read(0xA0) & 1) == 1 && (h.doc_read(0xA1) & 1) == 1,
          "Delta Demo Swap(even)+OneShot(odd) failed to halt: A0=%02X A1=%02X",
          h.doc_read(0xA0), h.doc_read(0xA1));

    // SoundSmith POLY.SYNTH: Osc 0 = One-Shot (mode 1), Osc 1 = Swap (mode 3, halted) -> Osc 0 loops!
    h.doc_write(0xA0, 0x03);
    h.doc_write(0xA1, 0x07);
    h.tick(16 * 8);
    h.doc_write(0xA0, 0x02); // Start Osc 0 One-Shot while partner Osc 1 is halted in Swap
    h.tick(16 * 4 * 40);
    CHECK((h.doc_read(0xA0) & 1) == 0, "POLY.SYNTH OneShot(even)+Swap(odd) failed to keep looping!");

    // -------------------------------------------------------------------------
    // Test 4: AM Mode Unsigned Volume, $00 Sample Data Retention, Auto-Mono & Volume VCA + Saturation
    // -------------------------------------------------------------------------
    h.reset();
    for (int i = 0; i < 256; i++) {
        h.ram_write(0x0100 + i, 0x7F); // AM modulator byte 0x7F -> partner volume MUST be 0x7F (not 0xFF!)
        h.ram_write(0x0200 + i, 0xFF); // Max positive carrier (+127)
    }
    h.doc_write(0xE1, 3 << 1); // 4 oscs
    // Osc 1 (odd, mode 2 AM) modulates Osc 2
    h.doc_write(0x01, 0x00); h.doc_write(0x21, 0x10); h.doc_write(0x81, 0x01); h.doc_write(0xC1, 0x00);
    h.doc_write(0x02, 0x00); h.doc_write(0x22, 0x10); h.doc_write(0x82, 0x02); h.doc_write(0xC2, 0x00);
    h.doc_write(0xA2, 0x00); // Osc 2 running, CA0=0
    h.doc_write(0xA1, 0x04); // Osc 1 AM running
    h.tick(16 * 6 * 8);
    CHECK(h.doc_read(0x42) == 0x7F, "AM mode volume expected 0x7F, got 0x%02X", h.doc_read(0x42));

    // Auto-Mono check: only CA0=0 voice is active -> both L and R must receive equal positive signal!
    h.dut.audio_mode = 0; // Auto
    h.glu_write(0, 0x0F); // Volume 15
    h.tick(16 * 25000);   // Let IIR + 18ms RC volume settle
    int16_t mono_l = (int16_t)h.dut.sound_out_l;
    int16_t mono_r = (int16_t)h.dut.sound_out_r;
    CHECK(mono_l > 4000 && mono_l == mono_r, "Auto-Mono failed: L=%d R=%d", mono_l, mono_r);

    // Strict Stereo Card mode (audio_mode = 1): CA0=0 -> Right only (Left settles to 0 with no DC bias!)
    h.dut.audio_mode = 1;
    h.tick(16 * 3000);
    int16_t st_l = (int16_t)h.dut.sound_out_l;
    int16_t st_r = (int16_t)h.dut.sound_out_r;
    CHECK(st_r > 4000 && std::abs(st_l) <= 2, "Strict Stereo Card routing failed: L=%d R=%d", st_l, st_r);

    // Sub-ms $C03C vol=0 blip immunity vs full mute glide
    h.dut.audio_mode = 0;
    h.tick(16 * 1000);
    int16_t before_blip = (int16_t)h.dut.sound_out_r;
    h.glu_write(0, 0x40); // vol=0 blip for 100 us (~90 osc_en slots)
    h.tick(16 * 90);
    int16_t after_blip = (int16_t)h.dut.sound_out_r;
    CHECK(after_blip > (before_blip * 95) / 100, "Sub-ms $C03C vol=0 blip caused dropout: %d -> %d", before_blip, after_blip);

    // Full mute (hold vol=0 for ~200 ms -> exact 0 output on both L and R)
    h.tick(16 * 200000);
    CHECK((int16_t)h.dut.sound_out_l == 0 && (int16_t)h.dut.sound_out_r == 0,
          "Volume 0 mute failed to reach 0: L=%d R=%d", (int16_t)h.dut.sound_out_l, (int16_t)h.dut.sound_out_r);

    // Saturation test (no 16-bit wrap-around to negative when 2 loud oscillators align at max vol!)
    h.reset();
    for (int i = 0; i < 256; i++) h.ram_write(0x0100 + i, 0xFF); // +127
    h.doc_write(0xE1, 1 << 1); // Only 2 oscillators enabled
    h.dut.speaker_state = 1;
    for (int o = 0; o <= 1; o++) {
        h.doc_write(0x00 + o, 0x00); h.doc_write(0x20 + o, 0x01); h.doc_write(0x40 + o, 0xFF);
        h.doc_write(0x80 + o, 0x01); h.doc_write(0xC0 + o, 0x00); h.doc_write(0xA0 + o, 0x00);
    }
    h.glu_write(0, 0x0F); // Max volume 15
    bool ever_negative = false;
    for (int s = 0; s < 50000; s++) {
        h.tick(16);
        if (s > 1000 && ((int16_t)h.dut.sound_out_l < 0 || (int16_t)h.dut.sound_out_r < 0))
            ever_negative = true;
    }
    CHECK(!ever_negative && (int16_t)h.dut.sound_out_l == 32767,
          "Saturation failed (16-bit wrap-around!): ever_neg=%d L=%d", ever_negative, (int16_t)h.dut.sound_out_l);

    // $00 halt: r_sample_data ($60) must NEVER latch 0x00
    h.ram_write(0x0105, 0x00);
    h.doc_write(0xA0, 0x03);
    h.tick(16 * 6);
    h.doc_write(0x20, 0x02);
    h.doc_write(0xA0, 0x02);
    h.tick(16 * 40);
    CHECK((h.doc_read(0xA0) & 1) == 1, "Osc 0 failed to halt on $00 byte");
    CHECK(h.doc_read(0x60) == 0xFF, "Data reg $60 latched 0x00 instead of retaining last non-zero byte (0x%02X)", h.doc_read(0x60));

    // -------------------------------------------------------------------------
    // Test 5: SoundGLU 16-Bit Native Write Race (STA $C03D M=0 -> $C03D then $C03E
    //         0 ticks apart across all 16 clock phases), Mid-Flight $C03C Mode Switch,
    //         and Physical $C03C Write-Only Bits [4:0] == 0x1F Readback (physical IIgs SoundGLU measurement)
    // -------------------------------------------------------------------------
    h.reset();
    for (int v = 0; v < 16; v++) {
        h.glu_write(0, 0x00 | v);
        uint8_t ctl_rb = h.glu_read(0);
        CHECK((ctl_rb & 0x7F) == 0x1F, "$C03C readback for vol=%d expected 0x1F low bits, got 0x%02X", v, ctl_rb);
        h.glu_write(0, 0x60 | v);
        ctl_rb = h.glu_read(0);
        CHECK((ctl_rb & 0x7F) == 0x7F, "$C03C readback for RAM+AutoInc vol=%d expected 0x7F, got 0x%02X", v, ctl_rb);
    }

    // 16-bit STA $C03D (M=0): 14-tick write to $C03D immediately followed (0-tick gap)
    // by 14-tick write to $C03E across all 16 DOC clock phases, with auto-inc both OFF and ON
    for (int auto_inc = 0; auto_inc <= 1; auto_inc++) {
        for (int phase = 0; phase < 16; phase++) {
            h.reset();
            h.tick(phase);
            h.doc_write(0x05, 0x11);
            h.doc_write(0x09, 0x22);
            h.glu_write(0, (auto_inc ? 0x20 : 0x00) | 0x0F);
            h.glu_write(2, 0x05); // target reg = $05
            h.tick(phase);        // sweep exact phase at $C03D entry
            // 16-bit STA $C03D: low byte 0xA5 -> $C03D, high byte 0x09 -> $C03E immediately!
            h.glu_write(1, 0xA5, 14);
            h.glu_write(2, 0x09, 14);
            h.tick(24);
            CHECK(h.glu_read(2) == 0x09, "16-bit STA $C03D (auto=%d phase=%d): SNDAPL expected 0x09 got 0x%02X",
                  auto_inc, phase, h.glu_read(2));
            CHECK(h.doc_read(0x05) == 0xA5, "16-bit STA $C03D (auto=%d phase=%d): reg $05 expected 0xA5 got 0x%02X",
                  auto_inc, phase, h.doc_read(0x05));
            CHECK(h.doc_read(0x09) == 0x22, "16-bit STA $C03D (auto=%d phase=%d): reg $09 clobbered to 0x%02X!",
                  auto_inc, phase, h.doc_read(0x09));

            // ROM Selftest 0B sequence: DOC write to $C03D immediately followed (0-tick gap) by RAM mode $C03C write
            h.ram_write(0x0005, 0x77);
            h.glu_write(0, 0x0F); // DOC mode
            h.glu_write(2, 0x05);
            h.glu_write(3, 0x00);
            h.tick(phase);
            h.glu_write(1, 0x5E, 14); // write $5E to DOC reg $05
            h.glu_write(0, 0x4F, 14); // immediately switch $C03C to RAM mode!
            h.tick(24);
            CHECK(h.doc_read(0x05) == 0x5E, "Selftest 0B DOC->RAM switch (phase=%d): DOC reg $05 got 0x%02X",
                  phase, h.doc_read(0x05));
            h.glu_write(0, 0x4F);
            h.glu_write(2, 0x05);
            h.glu_write(3, 0x00);
            h.glu_read(1); h.tick(20);
            uint8_t ram05 = h.glu_read(1);
            CHECK(ram05 == 0x77, "Selftest 0B DOC->RAM switch (phase=%d): RAM $0005 clobbered to 0x%02X!",
                  phase, ram05);
        }
    }

    // -------------------------------------------------------------------------
    // Test 6: DOCGRADE Same-Slot $E0 Read Protection & SoundSmith Double-$C03D Read
    // -------------------------------------------------------------------------
    // 6A: Verify a read of $E0 landing in the EXACT 16-tick slot that presents oir_active
    //     returns the interrupting oscillator with bit 7 = 0 AND leaves irq==1 standing!
    {
        bool hit_presenting_slot = false;
        for (int offset = 0; offset < 32; offset++) {
            setup_oneshot_page();
            h.doc_write(0xE1, 1 << 1); // 2 oscs
            h.doc_write(0x00, 0x00);
            h.doc_write(0x20, 0x80);   // wraps in 3 visits
            h.doc_write(0x40, 0x80);
            h.doc_write(0x80, 0x01);
            h.doc_write(0xC0, 0x00);
            h.doc_write(0xA0, 0x0B);   // halted one-shot + IRQ
            h.tick(16 * 8);
            h.doc_write(0xA0, 0x0A);   // start!

            // Position $E0 read right on the presenting slot
            h.glu_write(0, 0x0F);      // DOC mode, auto-inc = 0
            h.glu_write(2, 0xE0);
            h.tick(offset);
            for (int step = 0; step < 8; step++) {
                // Issue a $C03D read and sample irq_at_req right as ph0_en launches ST_PENDING
                h.dut.host_addr = 1;
                h.dut.wr = 0;
                h.dut.select = 1;
                for (int i = 0; i < 13; i++) {
                    h.dut.ph0_en = 0;
                    h.tick(1);
                }
                bool irq_at_req = h.dut.irq;
                h.dut.ph0_en = 1;
                h.tick(1);
                h.dut.ph0_en = 0;
                h.dut.select = 0;

                // Wait for ST_FINISHING to complete
                for (int w = 0; w < 20; w++) {
                    h.tick(1);
                    if (!h.dut.busy) break;
                }
                uint8_t latched = h.dut.host_data_out; // host_addr is still 1 ($C03D)
                if (!irq_at_req && (latched & 0x80) == 0) {
                    // This read executed in the exact slot that presented the IRQ!
                    hit_presenting_slot = true;
                    CHECK(h.dut.irq == 1,
                          "Same-slot $E0 read cleared IRQ instead of leaving it standing! (offset=%d)", offset);
                    // Now read $E0 in a later slot -> MUST clear IRQ!
                    h.tick(20);
                    h.glu_read(1, 14);
                    h.tick(20);
                    CHECK(h.dut.irq == 0, "Subsequent-slot $E0 read failed to clear standing IRQ!");
                    break;
                }
                if (h.dut.irq && (latched & 0x80) == 0) break;
            }
            if (hit_presenting_slot) break;
        }
        CHECK(hit_presenting_slot, "Test 6A failed to align $E0 read with presenting slot across 32 offsets");
    }

    // 6B: SoundSmith / ROM 01 pattern (auto-inc = 0, back-to-back 14-tick + 14-tick $E0 reads
    //     when Osc 0 and Osc 1 BOTH have irq_pending == 1 across all 16 phases)
    for (int phase = 0; phase < 16; phase++) {
        setup_oneshot_page();
        h.doc_write(0xE1, 3 << 1); // 4 oscs
        for (int o = 0; o <= 1; o++) {
            h.doc_write(0x00 + o, 0x00);
            h.doc_write(0x20 + o, 0x80);
            h.doc_write(0x40 + o, 0x80);
            h.doc_write(0x80 + o, 0x01);
            h.doc_write(0xC0 + o, 0x00);
            h.doc_write(0xA0 + o, 0x0B);
        }
        h.tick(16 * 10);
        h.doc_write(0xA0, 0x0A);
        h.doc_write(0xA1, 0x0A);
        h.tick(16 * 30 + phase); // Both Osc 0 and Osc 1 now have irq_pending == 1!
        CHECK(h.dut.irq == 1, "6B phase %d: expected IRQ high", phase);

        // SoundSmith 03:0304 sequence: auto_inc = 0, SNDAPL = $E0, two LDA $E1C03D 28 ticks apart
        h.glu_write(0, 0x0F);
        h.glu_write(2, 0xE0);
        h.glu_read(1, 14); // priming read
        h.tick(14);        // 3 fast opcode-fetch cycles (15 ticks) -> 28 ticks total between reads
        uint8_t first_oir = h.glu_read(1, 14); // second read!
        CHECK((first_oir & 0x80) == 0 && ((first_oir >> 1) & 0x1F) == 0,
              "6B phase %d: expected Osc 0 in first OIR, got 0x%02X", phase, first_oir);
        h.tick(16 * 8); // Let scanner present Osc 1 if not already presented
        CHECK(h.dut.irq == 1, "6B phase %d: Osc 1 IRQ was SWALLOWED by SoundSmith's second $C03D read!", phase);
    }

    // -------------------------------------------------------------------------
    // Test 7: Post-Reset scan_off & Mid-Round $E1 Reduction Without Amplitude Spike
    // -------------------------------------------------------------------------
    h.reset();
    // Do NOT write $E1 yet -> scan_off must keep all oscillators frozen after reset!
    h.ram_write(0x0100, 0xA0);
    h.doc_write(0x20, 0x80);
    h.doc_write(0x80, 0x01);
    h.doc_write(0xA0, 0x0A); // unhalted One-Shot + IRQ
    h.tick(16 * 100);
    CHECK(h.dut.irq == 0 && (h.doc_read(0xA0) & 1) == 0,
          "Post-reset scan_off failed: oscillator ran before first $E1 write!");
    // First write to $E1 wakes scanner!
    h.doc_write(0xE1, 1 << 1);
    wait_irq(4);
    CHECK(h.dut.irq == 1 && (h.doc_read(0xA0) & 1) == 1,
          "First $E1 write failed to wake scanner from scan_off!");

    // 7B: Mid-round $E1 reduction overrun (current_osc > new_oscs_enabled runs on to 31 -> 0
    //     with clean round_end and zero 2x amplitude spike, then stays in 0..new_oscs_enabled)
    {
        h.reset();
        for (int i = 0; i < 256; i++) h.ram_write(0x0100 + i, 0xFF); // +127
        h.doc_write(0xE1, 31 << 1); // 32 oscs (0..31)
        h.dut.audio_mode = 0;
        h.glu_write(0, 0x0F);
        // Osc 0: active steady voice (vol=200)
        h.doc_write(0x00, 0x00); h.doc_write(0x20, 0x04); h.doc_write(0x40, 0xC8);
        h.doc_write(0x80, 0x01); h.doc_write(0xC0, 0x00); h.doc_write(0xA0, 0x00);
        // Osc 28: one-shot probe (halted initially)
        h.doc_write(0x00 + 28, 0x00); h.doc_write(0x20 + 28, 0x80); h.doc_write(0x40 + 28, 0x00);
        h.doc_write(0x80 + 28, 0x01); h.doc_write(0xC0 + 28, 0x00); h.doc_write(0xA0 + 28, 0x03);
        h.tick(16 * 120000); // settle audio level
        int16_t steady_lvl = (int16_t)h.dut.sound_out_l;

        // Sweep 34 slot alignments to catch reducing $E1 -> 4 oscs while 4 < current_osc < 28
        int16_t max_lvl = steady_lvl;
        for (int slot_off = 0; slot_off < 34; slot_off++) {
            h.doc_write(0xE1, 31 << 1);
            h.tick(16 * slot_off);
            h.doc_write(0xE1, 3 << 1); // reduce to 4 oscs mid-round!
            for (int k = 0; k < 40; k++) {
                h.tick(16);
                int16_t cur = (int16_t)h.dut.sound_out_l;
                if (cur > max_lvl) max_lvl = cur;
            }
        }
        // Must NEVER spike 2x from a missed round_end on 31 -> 0 wrap!
        CHECK(max_lvl < steady_lvl + 250,
              "Mid-round $E1 reduction caused amplitude spike! steady=%d max=%d", steady_lvl, max_lvl);

        // Once settled in 4-osc mode (0..3), starting Osc 28 must NOT advance or halt Osc 28
        h.tick(16 * 40);
        h.doc_write(0xA0 + 28, 0x02);
        h.tick(16 * 60);
        CHECK((h.doc_read(0xA0 + 28) & 1) == 0, "Osc 28 ran while $E1 only enabled 4 oscillators!");
    }

    // -------------------------------------------------------------------------
    // Test 8: No Refresh-Slot 3x Volume Glitch, $E1-Invariant Voice Loudness,
    //         and Dynamic Auto-Mono <-> Auto-Stereo Switching
    // -------------------------------------------------------------------------
    auto measure_single_voice = [&](int num_oscs, int active_osc) -> int16_t {
        h.reset();
        for (int i = 0; i < 256; i++) h.ram_write(0x0100 + i, 0xFF); // +127
        h.doc_write(0xE1, (num_oscs - 1) << 1);
        h.dut.audio_mode = 0;
        h.dut.speaker_state = 0;
        h.doc_write(0x00 + active_osc, 0x00);
        h.doc_write(0x20 + active_osc, 0x04);
        h.doc_write(0x40 + active_osc, 0xC8); // vol = 200
        h.doc_write(0x80 + active_osc, 0x01);
        h.doc_write(0xC0 + active_osc, 0x00);
        h.doc_write(0xA0 + active_osc, 0x00); // free-run
        h.glu_write(0, 0x0F);                 // master vol 15
        h.tick(16 * 120000);                  // let RC VCA + IIR reach 100% steady state
        return (int16_t)h.dut.sound_out_l;
    };

    // 8A: Osc 0 vs uppermost enabled Osc (num_oscs - 1) MUST have identical gain (NOT 3x!)
    int16_t lvl_osc0_of8 = measure_single_voice(8, 0);
    int16_t lvl_osc7_of8 = measure_single_voice(8, 7);
    CHECK(lvl_osc0_of8 > 10000 && std::abs(lvl_osc0_of8 - lvl_osc7_of8) <= 2,
          "Refresh-slot 3x volume glitch! Osc0=%d vs LastOsc7=%d", lvl_osc0_of8, lvl_osc7_of8);

    // 8B: $E1-invariant loudness across 2, 8, 16, and 32 enabled oscillators!
    int16_t lvl_2  = measure_single_voice(2,  0);
    int16_t lvl_16 = measure_single_voice(16, 0);
    int16_t lvl_32 = measure_single_voice(32, 0);
    CHECK(std::abs(lvl_2 - lvl_32) <= 4 && std::abs(lvl_16 - lvl_32) <= 4,
          "$E1 oscillator count shifted loudness! N=2:%d N=8:%d N=16:%d N=32:%d",
          lvl_2, lvl_osc0_of8, lvl_16, lvl_32);

    // 8C: Dynamic Auto-Mono <-> Auto-Stereo switching (verifies osc_en_d2 round_end alignment!)
    // Currently N=32 with Osc 0 active on CA0=0 -> Auto-Mono (L == R == lvl_32)
    CHECK(std::abs((int16_t)h.dut.sound_out_l - (int16_t)h.dut.sound_out_r) <= 2,
          "8C initial Auto-Mono failed: L=%d R=%d", (int16_t)h.dut.sound_out_l, (int16_t)h.dut.sound_out_r);
    // Start Osc 1 on CA0=1 (Left) at half volume (vol=110) -> MUST auto-switch to Stereo (R > L)!
    h.doc_write(0x01, 0x00); h.doc_write(0x21, 0x04); h.doc_write(0x41, 110);
    h.doc_write(0x81, 0x01); h.doc_write(0xC1, 0x00); h.doc_write(0xA1, 0x10); // CA0=1!
    h.tick(16 * 8000);
    int16_t auto_st_l = (int16_t)h.dut.sound_out_l;
    int16_t auto_st_r = (int16_t)h.dut.sound_out_r;
    CHECK(auto_st_r > 10000 && auto_st_l > 3000 && auto_st_r > (auto_st_l + 4000),
          "8C Auto-Stereo failed to disengage mono_mirror! L=%d R=%d", auto_st_l, auto_st_r);
    // Halt Osc 1 -> only CA0=0 remains active -> MUST auto-return to Mono (L == R)!
    h.doc_write(0xA1, 0x11);
    h.tick(16 * 8000);
    CHECK(std::abs((int16_t)h.dut.sound_out_l - (int16_t)h.dut.sound_out_r) <= 2,
          "8C Auto-Mono failed to re-engage after CA0=1 halted! L=%d R=%d",
          (int16_t)h.dut.sound_out_l, (int16_t)h.dut.sound_out_r);

    // -------------------------------------------------------------------------
    // Test 9: ES5503 Analog Volume Knee & $C030 Speaker AC High-Pass Filter
    // -------------------------------------------------------------------------
    // 9A: ES5503 IIgs-measured analog volume curve (vol=0 exact 0, knee <=20 attenuated, monotonic above)
    h.doc_write(0x40, 0);
    h.tick(16 * 8000);
    CHECK(std::abs((int16_t)h.dut.sound_out_l) <= 1, "vol=0 expected 0, got %d", (int16_t)h.dut.sound_out_l);
    h.doc_write(0x40, 16);
    h.tick(16 * 8000);
    int16_t lvl_v16 = (int16_t)h.dut.sound_out_l;
    CHECK(std::abs(lvl_v16) < 150, "Analog volume knee at vol=16 expected near-zero (<150), got %d", lvl_v16);
    h.doc_write(0x40, 64);
    h.tick(16 * 8000);
    int16_t lvl_v64 = (int16_t)h.dut.sound_out_l;
    h.doc_write(0x40, 128);
    h.tick(16 * 8000);
    int16_t lvl_v128 = (int16_t)h.dut.sound_out_l;
    CHECK(lvl_v64 > 1500 && lvl_v128 > (lvl_v64 * 2),
          "Analog volume curve non-monotonic: v64=%d v128=%d", lvl_v64, lvl_v128);

    // 9B: $C030 Speaker AC High-Pass Filter (transient pulse + 1 kHz tone + exact 0 DC decay at both 0 and 1!)
    h.doc_write(0xA0, 0x01); // halt DOC voice
    h.tick(16 * 10000);
    CHECK((int16_t)h.dut.sound_out_l == 0, "Idle speaker=0 expected 0 DC, got %d", (int16_t)h.dut.sound_out_l);
    // Toggle speaker 0 -> 1: immediate positive step!
    h.dut.speaker_state = 1;
    h.tick(16 * 4);
    int16_t spk_pos = (int16_t)h.dut.sound_out_l;
    CHECK(spk_pos > 3000, "Speaker 0->1 step failed to produce positive pulse: %d", spk_pos);
    // Hold speaker_state = 1 steady for ~120 ms -> MUST decay back to exact 0 DC!
    h.tick(16 * 110000);
    CHECK((int16_t)h.dut.sound_out_l == 0 && (int16_t)h.dut.sound_out_r == 0,
          "Steady speaker=1 failed to decay to 0 DC! L=%d R=%d",
          (int16_t)h.dut.sound_out_l, (int16_t)h.dut.sound_out_r);
    // Toggle speaker 1 -> 0 from zeroed DC: immediate negative step, then decay back to 0 DC!
    h.dut.speaker_state = 0;
    h.tick(16 * 4);
    int16_t spk_neg = (int16_t)h.dut.sound_out_l;
    CHECK(spk_neg < -3000, "Speaker 1->0 step failed to produce negative pulse: %d", spk_neg);
    h.tick(16 * 110000);
    CHECK((int16_t)h.dut.sound_out_l == 0, "Steady speaker=0 failed to decay to 0 DC: %d", (int16_t)h.dut.sound_out_l);

    // -------------------------------------------------------------------------
    // Test 10: Phase 4 ES5503 $E3-$FF Unmapped Guard & SoundGLU 14-Tick Back-to-Back $C03D Queue
    // -------------------------------------------------------------------------
    h.reset();
    // (a) Unmapped $E3-$FF reads return 0xFF and writes to $E5/$E9/$FD do NOT touch $E1 or clear $E0 OIR!
    h.doc_write(0xE1, 3 << 1); // $E1 = 4 oscs -> reads back 0xC7 ({11, 00011, 1})
    h.doc_write(0xE5, 31 << 1);
    h.doc_write(0xFD, 15 << 1);
    CHECK(h.doc_read(0xE1) == 0xC7, "Unmapped $E5/$FD write corrupted $E1 (%02X, exp C7)!", h.doc_read(0xE1));
    CHECK(h.doc_read(0xE2) == 0x80, "$E2 ADC register expected 0x80, got %02X", h.doc_read(0xE2));
    for (uint16_t r = 0xE3; r <= 0xFF; r++) {
        CHECK(h.doc_read(uint8_t(r)) == 0xFF, "Unmapped DOC reg $%02X expected 0xFF, got %02X", r, h.doc_read(uint8_t(r)));
    }
    // Trigger Osc 0 one-shot wrap IRQ, verify reading $E4/$E8/$EC does NOT clear standing $E0 OIR!
    for (int i = 0; i < 256; i++) h.ram_write(0x0100 + i, 0x80);
    h.doc_write(0x00, 0x00); h.doc_write(0x20, 0x80); h.doc_write(0x80, 0x01); h.doc_write(0xC0, 0x00);
    h.doc_write(0xA0, 0x0A); // one-shot (mode=1) + IE=1 -> wraps once, halts, latches OIR
    h.tick(16 * 24);
    CHECK(h.dut.irq == 1, "Expected Osc 0 IRQ before $E4 probe");
    (void)h.doc_read(0xE4);
    (void)h.doc_read(0xEC);
    CHECK(h.dut.irq == 1, "Reading unmapped $E4/$EC falsely cleared standing $E0 OIR IRQ!");
    uint8_t oir_e0 = h.doc_read(0xE0);
    CHECK((oir_e0 & 0x80) == 0x00 && h.dut.irq == 0, "Reading real $E0 failed to report/clear OIR (%02X irq=%d)", oir_e0, h.dut.irq);

    // (b) SoundGLU 14-tick back-to-back $C03D auto-increment writes across all 16 osc_en phases!
    for (int phase = 0; phase < 16; phase++) {
        h.wait_glu_idle();
        h.tick(phase);
        h.glu_write(0, 0x20); // DOC reg mode, auto-increment = 1!
        h.glu_write(2, 0x40); // Start at Osc 0 volume ($40)
        h.glu_write(3, 0x00);
        // Back-to-back 14-tick 1MHz writes (e.g. E=1 RMW dummy+final write or tight MVN/STA sequence!)
        h.glu_write(1, uint8_t(0x11 + phase), 14);
        h.glu_write(1, uint8_t(0x55 + phase), 14);
        h.tick(40);
        CHECK(h.doc_read(0x40) == uint8_t(0x11 + phase) && h.doc_read(0x41) == uint8_t(0x55 + phase),
              "14-tick back-to-back $C03D write clobbered at phase %d: [$40]=%02X [$41]=%02X",
              phase, h.doc_read(0x40), h.doc_read(0x41));
    }

    // -------------------------------------------------------------------------
    // Test 11: Wave 3 Phase 2 — ES5503 Sync Master Fractional Phase, AM Halted
    //          Carrier Volume Prime, Left-Solo Stereo Hold & Narrow $C030 Pulse
    // -------------------------------------------------------------------------
    h.reset();
    for (int i = 0; i < 256; i++) h.ram_write(0x0100 + i, 0xC0);
    h.doc_write(0xE1, 3 << 1); // 4 oscs (0..3)
    // (a) Sync Master Osc 0 with non-power-of-two freq (0xC000 -> 49152/131072 = 3/8 table per scan):
    //     In exactly 8 scan rounds (8 * 6 * 16 = 768 ticks): 8 * (3/8) = 3.000 -> wraps 3 TIMES!
    //     (Old sync_zero_acc discarded the 1/8 remainder on wrap #1 at round 3, yielding only 2 wraps in 8 rounds!)
    h.doc_write(0x00, 0x00); h.doc_write(0x20, 0xC0); // freq = 0xC000 (3/8 of 2^17 per scan)
    h.doc_write(0x40, 0x80); h.doc_write(0x80, 0x01); h.doc_write(0xC0, 0x00);
    h.doc_write(0x01, 0x00); h.doc_write(0x21, 0x10);
    h.doc_write(0x41, 0x80); h.doc_write(0x81, 0x01); h.doc_write(0xC1, 0x00);
    h.doc_write(0xA1, 0x00); // Partner Osc 1 running
    h.doc_write(0xA0, 0x0C); // Osc 0 Sync master (mode=2) + IRQ enable ($08)!
    h.glu_write(0, 0x0F);
    h.glu_write(2, 0xE0);
    (void)h.glu_read(1); // prime $E0 read latch
    int sync_wraps = 0;
    bool prev_irq = (h.dut.irq != 0);
    uint64_t sync_deadline = h.tick_count + (8ULL * 6ULL * 16ULL);
    while (h.tick_count < sync_deadline) {
        h.tick(1);
        bool cur_irq = (h.dut.irq != 0);
        if (cur_irq && !prev_irq) {
            sync_wraps++;
            (void)h.glu_read(1);
            cur_irq = (h.dut.irq != 0);
        }
        prev_irq = cur_irq;
    }
    CHECK(sync_wraps == 3, "Sync master discarded fractional phase on wrap! wraps=%d in 8 rounds (exp 3)", sync_wraps);
    h.doc_write(0xA0, 0x01); h.doc_write(0xA1, 0x01);

    // (b) Odd AM modulator (Osc 1) primes halted carrier (Osc 2, control[0]=1) volume register!
    for (int i = 0; i < 256; i++) h.ram_write(0x0100 + i, 0x6A);
    h.doc_write(0x42, 0x00); // Osc 2 volume initially 0
    h.doc_write(0xA2, 0x01); // Osc 2 HALTED!
    h.doc_write(0x01, 0x00); h.doc_write(0x21, 0x00); h.doc_write(0x81, 0x01); h.doc_write(0xC1, 0x00);
    h.doc_write(0xA1, 0x04); // Osc 1 AM running
    h.tick(16 * 12);
    CHECK(h.doc_read(0x42) == 0x6A, "AM modulator failed to update halted carrier Osc 2 volume (%02X, exp 6A)", h.doc_read(0x42));
    h.doc_write(0xA1, 0x01);

    // (c) Hard-Left solo (CA0=1 active alone, CA0=0 halted) MUST stay panned Left (R == 0) in Auto mode!
    h.reset();
    for (int i = 0; i < 256; i++) h.ram_write(0x0100 + i, 0xFF);
    h.doc_write(0xE1, 3 << 1);
    h.dut.audio_mode = 0; // Auto (Stereo/Mono)
    h.glu_write(0, 0x0F);
    h.doc_write(0x01, 0x00); h.doc_write(0x21, 0x04); h.doc_write(0x41, 0xC8);
    h.doc_write(0x81, 0x01); h.doc_write(0xC1, 0x00); h.doc_write(0xA1, 0x10); // CA0=1 (Left) ONLY!
    h.tick(16 * 120000);
    CHECK((int16_t)h.dut.sound_out_l > 8000 && std::abs((int16_t)h.dut.sound_out_r) <= 2,
          "CA0=1 Left solo collapsed into Right channel! L=%d R=%d",
          (int16_t)h.dut.sound_out_l, (int16_t)h.dut.sound_out_r);

    // (d) Sub-osc_en narrow 5-tick $C030 speaker RMW/PWM pulse across ALL 16 osc_en phases MUST NOT alias to 0!
    for (int ph = 0; ph < 16; ph++) {
        h.reset();
        h.doc_write(0xE1, 1 << 1);
        h.glu_write(0, 0x0F);
        h.tick(16 * 120000 + ph); // let VCA reach full gain and step through every 0..15 sub-osc_en phase
        h.dut.speaker_state = 1;
        h.tick(5);
        h.dut.speaker_state = 0;
        int16_t peak_narrow = 0;
        for (int k = 0; k < 16 * 8; k++) {
            h.tick(1);
            int16_t s = (int16_t)h.dut.sound_out_l;
            if (std::abs(s) > peak_narrow) peak_narrow = std::abs(s);
        }
        CHECK(peak_narrow > 400, "Narrow 5-tick $C030 speaker pulse aliased to silence at phase %d (peak=%d)!", ph, peak_narrow);
    }

    // =========================================================================
    // Test 12: ES5503 $E2 Live A/D Converter Digitizer Readback via SoundGLU
    // =========================================================================
    h.reset();
    for (uint8_t v : {uint8_t(0x80), uint8_t(0x00), uint8_t(0x5A), uint8_t(0xA5), uint8_t(0xFF)}) {
        h.dut.adc_data = v;
        h.tick(4);
        uint8_t got = h.doc_read(0xE2);
        CHECK(got == v, "ES5503 $E2 ADC readback mismatch: got 0x%02X exp 0x%02X", got, v);
    }
    h.dut.adc_data = 0x80;

    if (g_failures == 0) {
        std::printf("audio_tb: ALL TESTS PASSED (0 failures)\n");
        return 0;
    }
    std::fprintf(stderr, "audio_tb: %d FAILURES\n", g_failures);
    return 1;
}
