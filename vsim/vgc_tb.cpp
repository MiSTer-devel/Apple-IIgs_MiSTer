// Standalone VGC + Mega II video hardware accuracy unit testbench
// Verifies under real MiSTer dual-rate clocking (clk_vid = 28.636 MHz, ce_pix = 14.318 MHz):
//   1. Double Lo-Res (LORES80) Aux bank access, 4-bit nibble left-rotation, and exact 7px columns
//   2. Live mid-scanline $C034 BORDERCOLOR updates (no H==0 line-latch delay)
//   3. SCB $9DC8 (V==455) overrun prevention & zero spurious 201st scanline IRQ
//   4. SHR 640-mode 4-pixel-per-byte stability & 320-mode fill-mode seeding under 2x clk_vid
//   5. SHR floating-bus (shr_bus_byte) current-scanline accuracy across ALL 40 columns (incl. c=14..39)
//   6. 80-column (TEXT80, LORES80, HIRES80) floating-bus MAIN-byte presentation
//   7. Mega II VBL/16 text flash counter (16 frames inverse / 16 frames normal)
//   8. $C02B (LANGSEL[7:5] + bit 3) 8 international character sets & MouseText preservation
//   9. $C021 (MONOCOLOR) + monitor_type (RGB vs Composite vs Mono White/Green/Amber)
//  10. $C029 NEWVIDEO[6] Mega II Aux DRAM ($E1:2000-$9FFF) even/odd linearization

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <vector>
#include "Vvgc_top.h"
#include "verilated.h"

static Vvgc_top* dut = nullptr;
static int failures = 0;

#define CHECK(cond, fmt, ...) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        failures++; \
    } \
} while (0)

// Step one 28.636 MHz clk_vid cycle; toggle ce_pix every clk_vid posedge just like Apple-IIgs.sv.
// Returns true when the completed posedge had ce_pix == 1 (one 14.318 MHz pixel step).
static bool ce_state = false;

static void step_clk_vid() {
    dut->ce_pix = ce_state ? 1 : 0;
    dut->clk_vid = 0;
    dut->clk_cpu = ce_state ? 0 : 1;
    dut->eval();
    dut->clk_vid = 1;
    if (ce_state) dut->clk_cpu = 1;
    dut->eval();
    ce_state = !ce_state;
}

static void step_pix() {
    // Advance until a ce_pix==1 posedge completes
    while (true) {
        bool was_ce = ce_state;
        step_clk_vid();
        if (was_ce) break;
    }
}

static void write_slow(bool aux_bank, uint16_t addr, uint8_t val) {
    dut->cpu_ce = 1;
    dut->cpu_we = 1;
    dut->cpu_bank0 = aux_bank ? 1 : 0;
    dut->cpu_addr = addr;
    dut->cpu_din = val;
    step_pix();
    dut->cpu_we = 0;
    dut->cpu_ce = 0;
}

static uint8_t read_slow(bool aux_bank, uint16_t addr) {
    dut->cpu_ce = 1;
    dut->cpu_we = 0;
    dut->cpu_bank0 = aux_bank ? 1 : 0;
    dut->cpu_addr = addr;
    step_pix();
    uint8_t v = dut->cpu_dout;
    dut->cpu_ce = 0;
    return v;
}

static void seek_hv(uint16_t target_v, uint16_t target_h) {
    for (int guard = 0; guard < 912 * 320; guard++) {
        if (dut->V == target_v && dut->H == target_h) return;
        step_pix();
    }
    CHECK(false, "Timeout seeking V=%u H=%u (at V=%u H=%u)", target_v, target_h, dut->V, dut->H);
}

static uint32_t rgb24() {
    return (uint32_t(dut->R) << 16) | (uint32_t(dut->G) << 8) | uint32_t(dut->B);
}

static void init_defaults() {
    dut->cpu_ce = 0;
    dut->cpu_we = 0;
    dut->cpu_bank0 = 0;
    dut->cpu_addr = 0;
    dut->cpu_din = 0;
    dut->NEWVIDEO = 0x01;
    dut->C02BVAL = 0x08;
    dut->TEXTCOLOR = 0xF0; // white on black
    dut->BORDERCOLOR = 0x00;
    dut->MONOCOLOR = 0;
    dut->monitor_type = 0;
    dut->HIRES_MODE = 0;
    dut->AN3 = 1;
    dut->STORE80 = 0;
    dut->ALTCHARSET = 0;
    dut->EIGHTYCOL = 0;
    dut->PAGE2 = 0;
    dut->TEXTG = 1;
    dut->MIXG = 0;
    dut->clk_114 = 0;
    dut->geo_ce_in = 0;
    dut->geo_stretch_en = 1;
}

// 1. Test NEWVIDEO[6] Mega II Aux DRAM ($E1:2000-$9FFF) even/odd linearization
static void test_newvideo_linearize() {
    init_defaults();
    // Write with NEWVIDEO=$41 (Linearize ON): even byte $2000 -> phys $2000, odd byte $2001 -> phys $6000
    dut->NEWVIDEO = 0x41;
    write_slow(true, 0x2000, 0xA5);
    write_slow(true, 0x2001, 0x5A);
    write_slow(true, 0x2002, 0xC3);
    write_slow(true, 0x2003, 0x3C);

    CHECK(read_slow(true, 0x2000) == 0xA5, "Linear read $E1:2000 = %02X (exp A5)", read_slow(true, 0x2000));
    CHECK(read_slow(true, 0x2001) == 0x5A, "Linear read $E1:2001 = %02X (exp 5A)", read_slow(true, 0x2001));

    // Switch NEWVIDEO=$01 (Linearize OFF, IIe Aux layout): phys $2000=$A5, $2001=$C3, $6000=$5A, $6001=$3C
    dut->NEWVIDEO = 0x01;
    uint8_t p2000 = read_slow(true, 0x2000);
    uint8_t p2001 = read_slow(true, 0x2001);
    uint8_t p6000 = read_slow(true, 0x6000);
    uint8_t p6001 = read_slow(true, 0x6001);
    CHECK(p2000 == 0xA5 && p2001 == 0xC3 && p6000 == 0x5A && p6001 == 0x3C,
          "Non-linear Mega II Aux view mismatch: 2000=%02X 2001=%02X 6000=%02X 6001=%02X",
          p2000, p2001, p6000, p6001);

    // Main bank $E0 is NEVER linearized even when NEWVIDEO=$41
    dut->NEWVIDEO = 0x41;
    write_slow(false, 0x2001, 0x77);
    dut->NEWVIDEO = 0x01;
    CHECK(read_slow(false, 0x2001) == 0x77, "Main $E0:2001 must not be swizzled");
    std::printf("  PASS: NEWVIDEO[6] Mega II Aux DRAM ($E1:2000-$9FFF) linearization\n");
}

// 2. Test Live Mid-Scanline $C034 BORDERCOLOR
static void test_live_border() {
    init_defaults();
    dut->BORDERCOLOR = 0x1; // Deep Red (12'hD03 -> DD0033)
    seek_hv(252, 100);      // Top border line
    step_pix(); step_pix(); step_pix(); step_pix();
    CHECK(rgb24() == 0xDD0033, "Initial border RGB=%06X (exp DD0033)", rgb24());

    // Change BORDERCOLOR mid-scanline at H ~ 200 to Light Green (0xC -> 11DD00 VGC RGB ROM)
    dut->BORDERCOLOR = 0xC;
    // Pipeline delay in IIe mode is slow_d[0..3] (4) + r0 (1) + CENTRE_IIE (3) = 8 ce_pix ticks
    for (int i = 0; i < 8; i++) step_pix();
    CHECK(dut->V == 252 && rgb24() == 0x11DD00,
          "Mid-scanline $C034 border did not update live on V=252: RGB=%06X", rgb24());
    std::printf("  PASS: Live mid-scanline $C034 BORDERCOLOR\n");
}

// 3. Test Double Lo-Res (LORES80): Aux bank, 4-bit nibble left-rotation, and exact 7px columns
static void test_lores80() {
    init_defaults();
    dut->TEXTG = 0;
    dut->HIRES_MODE = 0;
    dut->EIGHTYCOL = 1;
    dut->AN3 = 0;          // Enable Double Lo-Res (80x48)
    dut->BORDERCOLOR = 0;  // Black border

    // Clear row 0 ($0400..$0427) and screen hole $0428
    for (int c = 0; c < 40; c++) {
        // Aux nibble 0x8 rotated left by 1 -> color 1 (Deep Red DD0033) on even cols (0, 4, ...)
        // Aux nibble 0x1 rotated left by 1 -> color 2 (Dark Blue 000099) on odd pair aux cols (2, 6, ...)
        uint8_t aux_nib  = (c & 1) ? 0x1 : 0x8;
        // Main nibble unrotated: 0x4 -> Dark Green (007700) on pair even, 0xD -> Yellow (FFFF00) on pair odd
        uint8_t main_nib = (c & 1) ? 0xD : 0x4;
        write_slow(true,  0x0400 + c, (aux_nib << 4) | aux_nib);
        write_slow(false, 0x0400 + c, (main_nib << 4) | main_nib);
    }
    // Poison screen hole $0428 with White (0xFF) to catch any chram_x==40 overread
    write_slow(true,  0x0428, 0xFF);
    write_slow(false, 0x0428, 0xFF);

    // Scan V=256 (active line 0). IIe aligned active window at R/G/B output:
    // iie_rgb window is H = BLE+5 .. BRE+4 (89..648), delayed by CENTRE_IIE (3 ticks) -> H = 92..651!
    seek_hv(256, 0);
    std::vector<uint32_t> line_rgb(912, 0);
    for (int h = 0; h < 912; h++) {
        line_rgb[dut->H] = rgb24();
        step_pix();
    }

    // Find start of first non-black pixel (Aux col 0 = Deep Red 0xDD0033)
    int x0 = -1;
    for (int h = 70; h < 120; h++) {
        if (line_rgb[h] != 0x000000) { x0 = h; break; }
    }
    CHECK(x0 >= 88 && x0 <= 96, "LORES80 active start x0=%d out of expected range", x0);
    if (x0 > 0) {
        int bad_cols = 0;
        for (int col80 = 0; col80 < 80; col80++) {
            int c = col80 >> 1;
            bool is_aux = ((col80 & 1) == 0);
            uint32_t exp_rgb = is_aux
                ? ((c & 1) ? 0x000099 : 0xDD0033)
                : ((c & 1) ? 0xFFFF00 : 0x007722);
            for (int p = 0; p < 7; p++) {
                if (line_rgb[x0 + col80 * 7 + p] != exp_rgb) {
                    if (bad_cols < 4) {
                        std::fprintf(stderr, "  LORES80 col80=%d px=%d got=%06X exp=%06X\n",
                                     col80, p, line_rgb[x0 + col80 * 7 + p], exp_rgb);
                    }
                    bad_cols++;
                }
            }
        }
        CHECK(bad_cols == 0, "LORES80 had %d wrong pixels across 560px line", bad_cols);
        // Right border immediately after 560 pixels must be black (0x000000), NOT poisoned $0428 white
        CHECK(line_rgb[x0 + 560] == 0x000000 && line_rgb[x0 + 561] == 0x000000,
              "LORES80 right border leaked screen-hole $0428: %06X %06X",
              line_rgb[x0 + 560], line_rgb[x0 + 561]);
    }
    std::printf("  PASS: LORES80 Aux bank, 4-bit nibble rotation & 80x7=560px geometry\n");
}

// 4. Test SCB $9DC8 overrun guard, SHR 640 2x-clock stability, & SHR 40-column floating bus
static void test_shr_irq_640_and_floatbus() {
    init_defaults();
    dut->NEWVIDEO = 0xC1; // SHR + Linearize + Bank latch

    // Set palette 0: colors 0..15 distinct
    for (int i = 0; i < 16; i++) {
        write_slow(true, 0x9E00 + i * 2 + 0, (i << 4) | (15 - i)); // G, B
        write_slow(true, 0x9E00 + i * 2 + 1, i);                   // 0, R
    }
    // Clear SCBs 0..199; enable scanline IRQ (bit 6) ONLY on lines 0, 10, 199.
    // Use 640 mode (bit 7 = 1) on line 5 to test all 4 2-bit pixels per byte under 2x clk_vid!
    for (int y = 0; y < 200; y++) {
        uint8_t scb = (y == 0 || y == 10 || y == 199) ? 0x40 : 0x00;
        if (y == 5) scb = 0x80; // 640 mode, palette 0
        write_slow(true, 0x9D00 + y, scb);
    }
    // Poison $E1:9DC8..$9DFF with 0x40 (bit 6 set!) to verify NO spurious 201st scanline IRQ fires!
    for (int a = 0x9DC8; a < 0x9E00; a++) {
        write_slow(true, a, 0x40);
    }

    // Fill SHR line 5 (640 mode) with repeating byte 0b00_01_10_11 = 0x1B:
    //   px0 (bits 7:6 = 00) -> pal[8+0=8]
    //   px1 (bits 5:4 = 01) -> pal[12+1=13]
    //   px2 (bits 3:2 = 10) -> pal[0+2=2]
    //   px3 (bits 1:0 = 11) -> pal[4+3=7]
    for (int k = 0; k < 160; k++) {
        write_slow(true, 0x2000 + 5 * 160 + k, 0x1B);
    }
    // Fill SHR line 9 and line 10 with distinct patterns for floating-bus verification across c=0..39!
    for (int k = 0; k < 160; k++) {
        write_slow(true, 0x2000 +  9 * 160 + k, uint8_t(0x90 ^ k));
        write_slow(true, 0x2000 + 10 * 160 + k, uint8_t(0xA5 ^ (k * 3)));
    }

    // Run one complete frame from V=250, H=0 to next V=250, H=0
    seek_hv(250, 0);
    int irq_edges = 0;
    bool prev_irq = false;
    int fb_bad = 0;
    std::vector<uint32_t> line5_rgb(912, 0);

    for (int line = 0; line < 262; line++) {
        for (int h = 0; h < 912; h++) {
            bool cur_irq = dut->scanline_irq != 0;
            if (cur_irq && !prev_irq) {
                irq_edges++;
                CHECK(dut->V == 255 || dut->V == 265 || dut->V == 454,
                      "Unexpected scanline_irq V at V=%u H=%u", dut->V, dut->H);
                // True hardware HBL scanline IRQ phase (~8 Mega II cycles after H_M2_WRAP=645)
                CHECK(dut->H >= 752 && dut->H <= 754,
                      "scanline_irq fired outside HBL prefetch window at V=%u H=%u (exp H~753)", dut->V, dut->H);
            }
            prev_irq = cur_irq;

            // Verify late-HBL FLOATBUS spots #7 (palette byte 4m+3) & #8 (SCB((V+1)|1)) on V=255 (for line 0)
            if (dut->V == 255 && dut->H >= 758 && dut->H < 870) {
                int slot = (dut->H - 758) / 14;
                int sub  = (dut->H - 758) % 14;
                if (sub >= 6 && sub <= 13) {
                    // Byte 4*slot + 3 is odd byte of color (2*slot + 1), which we initialized to (2*slot + 1)
                    uint8_t exp_pal = uint8_t(2 * slot + 1);
                    CHECK(dut->video_data == exp_pal,
                          "HBL palette floatbus slot=%d sub=%d H=%u got=%02X exp=%02X",
                          slot, sub, dut->H, dut->video_data, exp_pal);
                }
            }
            if (dut->V == 255 && dut->H >= 873 && dut->H <= 895) {
                // SCB for (0 | 1) = SCB[1] = 0x00
                CHECK(dut->video_data == 0x00,
                      "HBL SCB floatbus col 17 H=%u got=%02X exp=00", dut->H, dut->video_data);
            }

            if (dut->V == (256 + 5)) {
                line5_rgb[dut->H] = rgb24();
            }
            // Check shr_bus_byte on scanline 10 (V = 266) across ALL 40 active Mega II chars (c = 0..39)!
            if (dut->V == (256 + 10) && dut->H >= 84 && dut->H < 644) {
                int c = (dut->H - 84) / 14;
                int sub = (dut->H - 84) % 14;
                // Sample across the CPU sample window (sub 0..12)
                if (sub <= 12) {
                    uint8_t exp_fb = uint8_t(0xA5 ^ ((4 * c + 3) * 3));
                    if (dut->shr_bus_byte != exp_fb) {
                        if (fb_bad < 5) {
                            std::fprintf(stderr, "  SHR floatbus c=%d sub=%d H=%u got=%02X exp=%02X\n",
                                         c, sub, dut->H, dut->shr_bus_byte, exp_fb);
                        }
                        fb_bad++;
                    }
                }
            }
            step_pix();
        }
    }

    CHECK(irq_edges == 3, "Expected exactly 3 scanline_irq pulses (lines 0,10,199), got %d ($9DC8 guard)", irq_edges);
    CHECK(fb_bad == 0, "SHR floating bus had %d mismatches across 40 columns (right-half check)", fb_bad);

    // Verify SHR 640-mode 4-pixel pattern on line 5 (active SHR output starts at BL+1+CENTRE_SHR = 52)
    auto pal_rgb = [](int idx) -> uint32_t {
        uint8_t r = idx & 0xF, g = idx & 0xF, b = (15 - idx) & 0xF;
        return (uint32_t((r << 4) | r) << 16) | (uint32_t((g << 4) | g) << 8) | uint32_t((b << 4) | b);
    };
    uint32_t exp640[4] = { pal_rgb(8), pal_rgb(13), pal_rgb(2), pal_rgb(7) };
    int x0_shr = -1;
    for (int h = 45; h < 65; h++) {
        if (line5_rgb[h] == exp640[0]) { x0_shr = h; break; }
    }
    CHECK(x0_shr == 52, "SHR 640 active start x0=%d (exp 52)", x0_shr);
    if (x0_shr > 0) {
        int bad640 = 0;
        for (int px = 0; px < 640; px++) {
            if (line5_rgb[x0_shr + px] != exp640[px & 3]) bad640++;
        }
        CHECK(bad640 == 0, "SHR 640-mode under 2x clk_vid had %d corrupted pixels", bad640);
    }

    // Verify 3200-color SHR mid-scanline palette beam-racing + John Brooks SCB[4:0] fill-mode seed:
    // Line 0: SCB = 0x20 (320 fill mode, palette 0, SCB[4:0]=0 -> John Brooks seed = color 2!), pixel bytes = 0x00
    // Line 1: SCB = 0x30 (320 fill mode, palette 0 with bit4=1 -> SCB[4:0]=16 -> seed = color 0!), pixel bytes = 0x00
    write_slow(true, 0x9D00 + 0, 0x20);
    write_slow(true, 0x9D00 + 1, 0x30);
    for (int k = 0; k < 160; k++) {
        write_slow(true, 0x2000 + 0 * 160 + k, 0x00);
        write_slow(true, 0x2000 + 1 * 160 + k, 0x00);
    }
    // Restore original palette 0 before V=255 HBL prefetch
    for (int i = 0; i < 16; i++) {
        write_slow(true, 0x9E00 + i * 2 + 0, (i << 4) | (15 - i));
        write_slow(true, 0x9E00 + i * 2 + 1, i);
    }
    seek_hv(255, 740); // Before V=255 HBL prefetch (H=750..870)
    while (dut->V != 256 || dut->H != 0) step_pix();

    std::vector<uint32_t> beam_l0(912, 0), beam_l1(912, 0);
    auto write_slow_rec = [&](bool aux, uint16_t addr, uint8_t val) {
        beam_l0[dut->H] = rgb24();
        write_slow(aux, addr, val);
    };
    while (dut->V == 256) {
        beam_l0[dut->H] = rgb24();
        // Mid-scanline on line 0 (H = 200..203), overwrite palette 0 color 0 with Pure Green (0F0)
        // and color 2 with Pure Red (F00) -- simulating a 3200-color beam-racer preparing line 1!
        if (dut->H == 200) {
            write_slow_rec(true, 0x9E00 + 0, 0xF0); // color 0 G=F, B=0
            write_slow_rec(true, 0x9E01 + 0, 0x00); // color 0 R=0
            write_slow_rec(true, 0x9E00 + 4, 0x00); // color 2 G=0, B=0
            write_slow_rec(true, 0x9E01 + 4, 0x0F); // color 2 R=F
        } else {
            step_pix();
        }
    }
    // Now capture line 1 (V=257), which must have latched the NEW palette 0 in line 0's HBL (H=758..869)
    // and seeded fill-mode color 0 (SCB=0x30 -> SCB[4:0]=16 -> seed 0 -> Pure Green 00FF00)!
    for (int h = 0; h < 912; h++) {
        beam_l1[dut->H] = rgb24();
        step_pix();
    }
    int bad_l0 = 0, bad_l1 = 0;
    uint32_t exp_l0_c2 = pal_rgb(2); // Line 0 latched BEFORE H=200 write -> undisturbed pal_rgb(2) all 640 px!
    for (int px = 0; px < 640; px++) {
        if (beam_l0[52 + px] != exp_l0_c2) bad_l0++;
        if (beam_l1[52 + px] != 0x00FF00)  bad_l1++;
    }
    CHECK(bad_l0 == 0, "3200-color mid-scanline palette write corrupted active line 0 (%d px) or SCB=0x20 fill seed!=2", bad_l0);
    CHECK(bad_l1 == 0, "3200-color HBL palette prefetch or SCB=0x30 fill seed!=0 failed on line 1 (%d px)", bad_l1);

    std::printf("  PASS: HBL SCB/palette prefetch, $C023 IRQ phase, 3200-color beam-race, fill seed & SHR floatbus\n");
}

// 5. Test 80-column (TEXT80, LORES80, HIRES80) floating-bus MAIN byte presentation
static void test_80col_floating_bus() {
    init_defaults();
    // Populate Text page 1 ($0400..$0427) and Hi-Res page 1 ($2000..$2027) with distinct Aux vs Main bytes
    for (int c = 0; c < 40; c++) {
        write_slow(true,  0x0400 + c, uint8_t(0xC0 | c)); // Aux
        write_slow(false, 0x0400 + c, uint8_t(0x80 | c)); // Main
        write_slow(true,  0x2000 + c, uint8_t(0x40 | c)); // Aux DHR
        write_slow(false, 0x2000 + c, uint8_t(0x10 | c)); // Main DHR
    }

    for (int mode = 0; mode < 3; mode++) {
        init_defaults();
        dut->EIGHTYCOL = 1;
        dut->AN3 = 0;
        uint8_t main_tag = 0x80;
        if (mode == 0) { // TEXT80
            dut->TEXTG = 1;
            main_tag = 0x80;
        } else if (mode == 1) { // LORES80
            dut->TEXTG = 0;
            dut->HIRES_MODE = 0;
            main_tag = 0x80;
        } else { // HIRES80 (DHIRES)
            dut->TEXTG = 0;
            dut->HIRES_MODE = 1;
            main_tag = 0x10;
        }
        seek_hv(256, 0);
        int bad = 0;
        for (int h = 0; h < 912; h++) {
            if (dut->H >= 84 && dut->H < 644) {
                int c = (dut->H - 84) / 14;
                int sub = (dut->H - 84) % 14;
                // CPU sample window at start of each 14px char slot (including +2px NTSC stretch shift)
                if (sub >= 0 && sub <= 3) {
                    uint8_t exp = uint8_t(main_tag | c);
                    if (dut->video_data != exp) bad++;
                }
            }
            step_pix();
        }
        const char* mname = (mode == 0) ? "TEXT80" : (mode == 1) ? "LORES80" : "HIRES80";
        CHECK(bad == 0, "%s floating bus exposed Aux instead of Main on %d sample ticks", mname, bad);
    }
    std::printf("  PASS: 80-column (TEXT80, LORES80, HIRES80) floating-bus MAIN byte\n");
}

// 6. Test $C02B LANGSEL international character sets, bit-3 toggle, MouseText, and VBL/16 flash
static void test_langsel_and_flash() {
    init_defaults();
    dut->TEXTG = 1;
    dut->EIGHTYCOL = 0;
    dut->ALTCHARSET = 0;
    dut->TEXTCOLOR = 0xF0; // White fg, Black bg

    // Col 0: '#' (0xA3 normal), Col 1: '@' (0xC0 normal), Col 2: flashing 'A' (0x41)
    write_slow(false, 0x0400, 0xA3); // '#' in US, '£' in UK/French
    write_slow(false, 0x0401, 0xC0); // '@' in US/UK, 'à' in French, '§' in German
    write_slow(false, 0x0402, 0x41); // Flashing 'A' (primary) / MouseText open-folder (ALTCHARSET=1)

    auto capture_row_bits = [&](uint8_t c02b, bool altchar, std::vector<uint32_t>& out_sig) {
        dut->C02BVAL = c02b;
        dut->ALTCHARSET = altchar ? 1 : 0;
        out_sig.assign(3, 0);
        for (int row = 0; row < 8; row++) {
            seek_hv(256 + row, 0);
            for (int h = 0; h < 912; h++) {
                // 40-col text pixel j starts at H = BLE+5+CENTRE_IIE = 92, 14px per char
                if (dut->H >= 92 && dut->H < 92 + 42) {
                    int ch = (dut->H - 92) / 14;
                    int bit = ((dut->H - 92) % 14) / 2;
                    if (((dut->H - 92) % 2) == 0 && dut->R > 0x80) {
                        out_sig[ch] ^= (1u << ((row * 4 + bit) & 31));
                    }
                }
                step_pix();
            }
        }
    };

    std::vector<uint32_t> sig_us, sig_uk, sig_fr, sig_fr_pri, sig_mt_us, sig_mt_fr;
    capture_row_bits(0x08, false, sig_us);     // US (lang=0, bit3=1)
    capture_row_bits(0x28, false, sig_uk);     // UK (lang=1, bit3=1): '#'->'£', '@' unchanged
    capture_row_bits(0x48, false, sig_fr);     // French (lang=2, bit3=1): '#'->'£', '@'->'à'
    capture_row_bits(0x40, false, sig_fr_pri); // French with bit3=0 (Primary=US override!)
    capture_row_bits(0x08, true,  sig_mt_us);  // MouseText in US
    capture_row_bits(0x48, true,  sig_mt_fr);  // MouseText in French

    CHECK(sig_uk[0] != sig_us[0], "UK '#' (£) must differ from US '#'");
    CHECK(sig_uk[1] == sig_us[1], "UK '@' must match US '@'");
    CHECK(sig_fr[0] == sig_uk[0], "French '#' (£) must match UK '£'");
    CHECK(sig_fr[1] != sig_us[1], "French '@' (à) must differ from US '@'");
    CHECK(sig_fr_pri[0] == sig_us[0] && sig_fr_pri[1] == sig_us[1],
          "$C02B bit 3 == 0 must select Primary (US) character set");
    CHECK(sig_mt_fr[2] == sig_mt_us[2], "MouseText $41 must not be altered by LANGSEL");

    // Verify VBL/16 flash rate: step VBLs until flash_state flips, then confirm next flip is 16 VBLs later!
    dut->C02BVAL = 0x08;
    dut->ALTCHARSET = 0;
    auto sample_flash_char = [&]() -> uint32_t {
        uint32_t acc = 0;
        seek_hv(256, 0);
        for (int h = 0; h < 912; h++) {
            if (dut->H >= 92 + 28 && dut->H < 92 + 42 && dut->R > 0x80) acc++;
            step_pix();
        }
        return acc;
    };
    uint32_t initial_lit = sample_flash_char();
    int frames_to_first_flip = -1;
    for (int f = 1; f <= 20; f++) {
        seek_hv(460, 0); // past VBL edge (V=448)
        uint32_t lit = sample_flash_char();
        if (lit != initial_lit) { frames_to_first_flip = f; initial_lit = lit; break; }
    }
    CHECK(frames_to_first_flip > 0 && frames_to_first_flip <= 16,
          "Flash character did not toggle within 16 frames");
    // Now count exact frames to the NEXT toggle: must be 16 VBL frames!
    int period_half = -1;
    for (int f = 1; f <= 20; f++) {
        seek_hv(460, 0);
        uint32_t lit = sample_flash_char();
        if (lit != initial_lit) { period_half = f; break; }
    }
    CHECK(period_half == 16, "Expected Mega II flash half-period of 16 VBLs, got %d", period_half);
    std::printf("  PASS: $C02B LANGSEL 8 languages, bit-3 primary toggle, MouseText & VBL/16 flash\n");
}

// 7. Test $C021 MONOCOLOR & monitor_type (RGB, Composite, White/Green/Amber)
static void test_monocolor_and_monitors() {
    init_defaults();
    dut->BORDERCOLOR = 0x9; // Orange (12'hF60 -> R=FF, G=66, B=00)

    // monitor_type = 0 (Color RGB): MONOCOLOR=1 must NOT force grayscale on RGB port
    dut->monitor_type = 0;
    dut->MONOCOLOR = 1;
    seek_hv(252, 100);
    for (int i = 0; i < 6; i++) step_pix();
    CHECK(dut->R == 0xFF && dut->G == 0x66 && dut->B == 0x00,
          "RGB monitor affected by $C021 MONOCOLOR: %02X%02X%02X", dut->R, dut->G, dut->B);

    // monitor_type = 1 (Composite): MONOCOLOR=0 -> NTSC Orange (C07433), MONOCOLOR=1 -> luminance grayscale
    dut->monitor_type = 1;
    dut->MONOCOLOR = 0;
    for (int i = 0; i < 12; i++) step_pix();
    CHECK(dut->R == 0xC0 && dut->G == 0x74 && dut->B == 0x33,
          "Composite MONOCOLOR=0 Orange border expected C07433, got %02X%02X%02X", dut->R, dut->G, dut->B);

    dut->MONOCOLOR = 1;
    for (int i = 0; i < 6; i++) step_pix();
    CHECK(dut->R == dut->G && dut->G == dut->B && dut->R > 0x60 && dut->R < 0xA0,
          "Composite MONOCOLOR=1 should be grayscale luminance, got %02X%02X%02X", dut->R, dut->G, dut->B);

    // monitor_type = 3 (Monochrome Green P31): G > R == B
    dut->monitor_type = 3;
    dut->MONOCOLOR = 0;
    for (int i = 0; i < 6; i++) step_pix();
    CHECK(dut->G > dut->R && dut->R == dut->B, "Mono Green tint mismatch: %02X%02X%02X", dut->R, dut->G, dut->B);

    // monitor_type = 4 (Monochrome Amber P3): R > G > B
    dut->monitor_type = 4;
    for (int i = 0; i < 6; i++) step_pix();
    CHECK(dut->R > dut->G && dut->G > dut->B, "Mono Amber tint mismatch: %02X%02X%02X", dut->R, dut->G, dut->B);
    std::printf("  PASS: $C021 MONOCOLOR & monitor_type (RGB, Composite, Green, Amber)\n");
}

// 8. Test HIRES40 70ns 14M bit-7 half-pixel shift, AN3=0 Rev.0 mask, col-39 clamp & VGC RGB vs NTSC Composite
static void test_hires40_halfpix_rgb_ntsc_and_rev0() {
    init_defaults();
    dut->TEXTG = 0;
    dut->HIRES_MODE = 1;
    dut->EIGHTYCOL = 0;
    dut->AN3 = 1;
    dut->BORDERCOLOR = 0;

    auto capture_hgr_line = [&](uint8_t mon_type, bool monocolor, bool an3) -> std::vector<uint32_t> {
        dut->monitor_type = mon_type;
        dut->MONOCOLOR = monocolor ? 1 : 0;
        dut->AN3 = an3 ? 1 : 0;
        seek_hv(256, 0);
        std::vector<uint32_t> line(912, 0);
        for (int h = 0; h < 912; h++) {
            line[dut->H] = rgb24();
            step_pix();
        }
        return line;
    };

    // Setup row 0 ($2000..$2027) + poison screen hole $2028 = 0xFF:
    //   col 0: 0x01 (px0 Purple on sub[0,1])
    //   col 1: 0x81 (bit7=1, px7 odd -> sub[14]=Black 70ns delay, sub[15,16]=Orange!)
    //   col 2: 0x02 (px15 odd, bit7=0 -> sub[30,31]=Green!)
    //   col 3: 0x82 (px22 even, bit7=1 -> sub[45,46]=MedBlue!)
    //   cols 10..13: solid Purple (0x55, 0x2A, 0x55, 0x2A) -> followed at col 14..17 by solid Blue (0xD5, 0xAA, 0xD5, 0xAA)
    //   col 39: 0x40 (bit 6 = 1, last pixel X=279 odd -> Green on sub[558,559], NOT White from $2028=0xFF!)
    for (int c = 0; c < 40; c++) write_slow(false, 0x2000 + c, 0x00);
    write_slow(false, 0x2000 + 0,  0x01);
    write_slow(false, 0x2000 + 1,  0x81);
    write_slow(false, 0x2000 + 2,  0x02);
    write_slow(false, 0x2000 + 3,  0x82);
    for (int c = 10; c < 14; c++) write_slow(false, 0x2000 + c, (c & 1) ? 0x2A : 0x55);
    for (int c = 14; c < 18; c++) write_slow(false, 0x2000 + c, (c & 1) ? 0xAA : 0xD5);
    write_slow(false, 0x2000 + 39, 0x40);
    write_slow(false, 0x2028,      0xFF); // screen-hole poison

    // A) VGC Color RGB (monitor_type = 0)
    auto rgb_line = capture_hgr_line(0, false, true);
    int x0 = -1;
    for (int h = 85; h < 105; h++) {
        if (rgb_line[h] != 0) { x0 = h; break; }
    }
    CHECK(x0 == 93 || x0 == 92, "HIRES40 active start x0=%d (exp 92..93 aligned with IIe window)", x0);
    if (x0 > 0) {
        // VGC RGB palette (dhr_pal): Purple=DD22DD, Orange=FF6600, Green=11DD00, MedBlue=2222FF
        CHECK(rgb_line[x0 + 0] == 0xDD22DD && rgb_line[x0 + 1] == 0xDD22DD && rgb_line[x0 + 2] == 0x000000,
              "HIRES40 RGB col0 $01 mismatch: %06X %06X %06X", rgb_line[x0], rgb_line[x0+1], rgb_line[x0+2]);
        // Col 1 ($81): sub[14] MUST be 0 (70ns bit-7 half-pixel delay!), sub[15,16] = Orange (FF6600)!
        CHECK(rgb_line[x0 + 14] == 0x000000 && rgb_line[x0 + 15] == 0xFF6600 && rgb_line[x0 + 16] == 0xFF6600,
              "HIRES40 RGB col1 $81 70ns shift mismatch: %06X %06X %06X",
              rgb_line[x0+14], rgb_line[x0+15], rgb_line[x0+16]);
        // Col 2 ($02): sub[28+2, 28+3] = sub[30,31] = Green (11DD00)
        CHECK(rgb_line[x0 + 30] == 0x11DD00 && rgb_line[x0 + 31] == 0x11DD00,
              "HIRES40 RGB col2 $02 Green mismatch: %06X %06X", rgb_line[x0+30], rgb_line[x0+31]);
        // Col 3 ($82): sub[42+3, 42+4] = sub[45,46] = MedBlue (2222FF)
        CHECK(rgb_line[x0 + 45] == 0x2222FF && rgb_line[x0 + 46] == 0x2222FF,
              "HIRES40 RGB col3 $82 MedBlue mismatch: %06X %06X", rgb_line[x0+45], rgb_line[x0+46]);
        // Solid Purple interior (col 11 = x0 + 154..167) and solid Blue interior (col 15 = x0 + 214..223)
        CHECK(rgb_line[x0 + 156] == 0xDD22DD && rgb_line[x0 + 216] == 0x2222FF,
              "HIRES40 RGB solid Purple/Blue mismatch: %06X / %06X", rgb_line[x0+156], rgb_line[x0+216]);
        // Col 39 ($40): sub[558,559] must be Green (11DD00), NOT White (FFFFFF), and right border [560,561] must be Black!
        CHECK(rgb_line[x0 + 558] == 0x11DD00 && rgb_line[x0 + 559] == 0x11DD00,
              "HIRES40 col 39 right-edge pixel corrupted by lookahead: %06X %06X (exp 11DD00)",
              rgb_line[x0+558], rgb_line[x0+559]);
        CHECK(rgb_line[x0 + 560] == 0x000000 && rgb_line[x0 + 561] == 0x000000,
              "HIRES40 right border leaked screen-hole $2028: %06X %06X",
              rgb_line[x0+560], rgb_line[x0+561]);

        // B) Monochrome 560-subpixel half-pixel shift (monitor_type = 2 Mono White):
        auto mono_line = capture_hgr_line(2, false, true);
        CHECK(mono_line[x0 + 0] == 0xFFFFFF && mono_line[x0 + 1] == 0xFFFFFF && mono_line[x0 + 2] == 0x000000,
              "HIRES40 Mono col0 $01 alignment mismatch");
        CHECK(mono_line[x0 + 14] == 0x000000 && mono_line[x0 + 15] == 0xFFFFFF && mono_line[x0 + 16] == 0xFFFFFF,
              "HIRES40 Mono col1 $81 must shift right by 1 14M subpixel: %06X %06X %06X",
              mono_line[x0+14], mono_line[x0+15], mono_line[x0+16]);

        // C) Composite NTSC Color (monitor_type = 1, MONOCOLOR = 0):
        // Uses NTSC basis vectors (C046CC->C044CC after 4-bit graphics_rgb? No, hgr_rgb24 is full 24-bit C046CC / 3F8BCC!)
        auto ntsc_line = capture_hgr_line(1, false, true);
        CHECK(ntsc_line[x0 + 156] == 0xC046CC && ntsc_line[x0 + 216] == 0x3F8BCC,
              "HIRES40 Composite NTSC Purple/Blue mismatch: %06X / %06X (exp C046CC / 3F8BCC)",
              ntsc_line[x0+156], ntsc_line[x0+216]);
        // Verify byte-boundary bit-7 change at col 13->14 (sub 196) does NOT corrupt col 13 pixels 4 ticks early (sub 190..192)!
        CHECK(ntsc_line[x0 + 190] == 0xC046CC && ntsc_line[x0 + 191] == 0xC046CC,
              "HIRES40 Composite NTSC byte-boundary bit-7 bled 4 ticks early into col 13: %06X %06X",
              ntsc_line[x0+190], ntsc_line[x0+191]);

        // D) Rev. 0 Apple ][ mode (AN3 = 0 with EIGHTYCOL = 0): bit 7 half-pixel shift disabled!
        auto rev0_line = capture_hgr_line(0, false, false);
        CHECK(rev0_line[x0 + 14] == 0x11DD00 && rev0_line[x0 + 15] == 0x11DD00 && rev0_line[x0 + 16] == 0x000000,
              "HIRES40 AN3=0 Rev.0 mode failed to suppress bit-7 shift on col1 $81: %06X %06X %06X",
              rev0_line[x0+14], rev0_line[x0+15], rev0_line[x0+16]);
        CHECK(rev0_line[x0 + 216] == 0xDD22DD,
              "HIRES40 AN3=0 Rev.0 mode should render $D5/$AA as Purple (DD22DD), got %06X", rev0_line[x0+216]);
    }
    std::printf("  PASS: HIRES40 70ns bit-7 half-pixel shift, AN3=0 Rev.0 mask, col-39 clamp & VGC RGB vs NTSC\n");
}

// 9. Test video_geom.sv 114.55 MHz per-scanline split-screen geometry (IIe-top / SHR-bottom & pure frames)
static void test_video_geom_split_screen() {
    init_defaults();
    dut->BORDERCOLOR = 0x1; // Deep Red border (DD0033)
    dut->TEXTG = 0;
    dut->HIRES_MODE = 0;
    dut->EIGHTYCOL = 0;
    // Fill Lo-Res row 0..23 with Light Green (0xC -> 00DD00) so IIe active area (560 dots) is 00DD00
    for (int a = 0x0400; a < 0x0800; a++) write_slow(false, a, 0xCC);
    // Enable NEWVIDEO[6] linearize while initializing SHR Aux RAM ($E1:2000-$9FFF)
    dut->NEWVIDEO = 0x41;
    // Fill SHR palette 0 color 0 with Medium Blue (0x22F -> 2222FF) and SHR lines 100..199 with 0x00
    write_slow(true, 0x9E00, 0x2F);
    write_slow(true, 0x9E01, 0x02);
    for (int y = 0; y < 200; y++) write_slow(true, 0x9D00 + y, 0x00);
    for (int a = 0x2000; a < 0x9D00; a++) write_slow(true, a, 0x00);
    dut->NEWVIDEO = 0x01;

    // Helper: step one machine pixel while clocking clk_114 8 times (exact Apple-IIgs.sv 8:1 ratio)
    auto step_pix_with_geom = [&](auto&& on_geo_pix) {
        step_pix();
        for (int k = 0; k < 8; k++) {
            dut->geo_ce_in = (k == 0) ? 1 : 0;
            dut->clk_114 = 0;
            dut->eval();
            dut->clk_114 = 1;
            dut->eval();
            if (dut->geo_ce_out) {
                on_geo_pix(dut->geo_rgb_out, dut->geo_hb_out != 0, dut->geo_vb_out != 0);
            }
        }
        dut->geo_ce_in = 0;
    };

    // Run 2 split-screen frames where NEWVIDEO[7] is 0 during VBL/vsync and lines 0..99 (Apple II Lo-Res),
    // and toggled to 1 during HBL before line 100 for lines 100..199 (SHR), then back to 0 at V=456 (VBL)!
    seek_hv(480, 0);
    std::vector<uint32_t> f0_shr_line, f2_iie_line, f2_shr_line, f4_pure_iie_line;
    bool prev_hb = true;
    std::vector<uint32_t> cur_de_line;

    for (int frame = 0; frame < 5; frame++) {
        for (int line = 0; line < 262; line++) {
            int cur_v = dut->V;
            for (int h = 0; h < 912; h++) {
                // Frames 0..2: IIe-top / SHR-bottom split screen; Frames 3..4: pure IIe (verifies demotion back to 728px!)
                if (dut->H == 745) {
                    if (frame <= 2 && dut->V >= (255 + 100) && dut->V < (255 + 200))
                        dut->NEWVIDEO = 0xC1;
                    else
                        dut->NEWVIDEO = 0x01;
                }
                step_pix_with_geom([&](uint32_t rgb, bool hb, bool vb) {
                    if (!hb && !vb) {
                        cur_de_line.push_back(rgb);
                    } else if (hb && !prev_hb && !cur_de_line.empty()) {
                        if (frame == 0 && cur_v == (256 + 150)) f0_shr_line = cur_de_line;
                        if (frame == 2 && cur_v == (256 + 20))  f2_iie_line = cur_de_line;
                        if (frame == 2 && cur_v == (256 + 150)) f2_shr_line = cur_de_line;
                        if (frame == 4 && cur_v == (256 + 20))  f4_pure_iie_line = cur_de_line;
                        cur_de_line.clear();
                    }
                    prev_hb = hb;
                });
            }
        }
        if (frame == 2) {
            CHECK(dut->geo_shr_frame == 1,
                  "video_geom failed to auto-promote shr_frame=1 on Apple-II-top / SHR-bottom split screen");
        }
    }

    // Transitional frame 0 (shr_frame==0, 728px): SHR half must still align to 84+560+84 without border spill!
    CHECK(f0_shr_line.size() == 728, "Transitional frame 0 SHR line size=%zu (exp 728)", f0_shr_line.size());
    if (f0_shr_line.size() == 728) {
        CHECK(f0_shr_line[83] == 0xDD0033 && f0_shr_line[84] == 0x2222FF &&
              f0_shr_line[643] == 0x2222FF && f0_shr_line[644] == 0xDD0033,
              "Transitional frame 0 SHR edges spilled into border: [83]=%06X [84]=%06X [643]=%06X [644]=%06X",
              f0_shr_line[83], f0_shr_line[84], f0_shr_line[643], f0_shr_line[644]);
    }
    CHECK(f2_iie_line.size() == 832 && f2_shr_line.size() == 832,
          "Split-screen DE line lengths got IIe=%zu SHR=%zu (exp 832, 832)",
          f2_iie_line.size(), f2_shr_line.size());
    if (f2_iie_line.size() == 832 && f2_shr_line.size() == 832) {
        // Both halves MUST have 96px Deep Red (DD0033) left border, 640px active picture (96..735), 96px right border!
        CHECK(f2_iie_line[95] == 0xDD0033 && f2_iie_line[96] == 0x11DD00 &&
              f2_iie_line[735] == 0x11DD00 && f2_iie_line[736] == 0xDD0033,
              "Split-screen Apple II half border/picture edges misaligned: [95]=%06X [96]=%06X [735]=%06X [736]=%06X",
              f2_iie_line[95], f2_iie_line[96], f2_iie_line[735], f2_iie_line[736]);
        CHECK(f2_shr_line[95] == 0xDD0033 && f2_shr_line[96] == 0x2222FF &&
              f2_shr_line[735] == 0x2222FF && f2_shr_line[736] == 0xDD0033,
              "Split-screen SHR half border/picture edges misaligned: [95]=%06X [96]=%06X [735]=%06X [736]=%06X",
              f2_shr_line[95], f2_shr_line[96], f2_shr_line[735], f2_shr_line[736]);
    }
    // Pure IIe return (frame 4): shr_frame must demote back to 0 (1:1 728px = 84+560+84)!
    CHECK(dut->geo_shr_frame == 0 && f4_pure_iie_line.size() == 728,
          "Pure IIe frame failed to demote shr_frame=0 (got %u, size=%zu)",
          dut->geo_shr_frame, f4_pure_iie_line.size());
    if (f4_pure_iie_line.size() == 728) {
        CHECK(f4_pure_iie_line[83] == 0xDD0033 && f4_pure_iie_line[84] == 0x11DD00 &&
              f4_pure_iie_line[643] == 0x11DD00 && f4_pure_iie_line[644] == 0xDD0033,
              "Pure IIe 728px edges misaligned: [83]=%06X [84]=%06X [643]=%06X [644]=%06X",
              f4_pure_iie_line[83], f4_pure_iie_line[84], f4_pure_iie_line[643], f4_pure_iie_line[644]);
    }
    std::printf("  PASS: video_geom 114.55 MHz per-scanline IIe/SHR split-screen auto-promotion & 96+640+96 alignment\n");
}

static void test_mega2_vbl_irq_phase() {
    init_defaults();
    // Advance into active frame before V=447
    int guard = 0;
    while (!(dut->V == 440 && dut->H == 0) && guard < 300000) { step_pix(); guard++; }
    int pulses = 0;
    int pulse_v = -1, pulse_h = -1;
    bool prev_m2 = dut->mega2_vbl != 0;
    int m2_rise_v = -1, m2_rise_h = -1;
    // Sweep across one full NTSC frame (262 * 912 = 238,944 pixel clocks)
    for (int i = 0; i < 262 * 912; i++) {
        step_pix();
        bool cur_m2 = dut->mega2_vbl != 0;
        if (cur_m2 && !prev_m2) {
            m2_rise_v = dut->V;
            m2_rise_h = dut->H;
        }
        prev_m2 = cur_m2;
        if (dut->vbl_irq) {
            pulses++;
            pulse_v = dut->V;
            pulse_h = dut->H;
        }
    }
    CHECK(pulses == 1, "Expected exactly 1 vbl_irq pulse per frame, got %d", pulses);
    CHECK(pulse_v == 447 && pulse_h == 644 && pulse_v == m2_rise_v && pulse_h == m2_rise_h,
          "vbl_irq phase (%d,%d) != H_M2_WRAP mega2_vbl rising edge (%d,%d)!",
          pulse_v, pulse_h, m2_rise_v, m2_rise_h);

    // Also verify authentic NTSC HBL $41 (16-pixel stretch) and 40 x 14-pixel active columns ($58..$7F @ H=84..643)
    while (dut->H != 0) step_pix();
    int h41_ticks = 0;
    bool active_cols_ok = true;
    for (int h = 0; h < 912; h++) {
        if (dut->hchar == 0x41) h41_ticks++;
        if (dut->H >= 84 && dut->H < 644) {
            uint8_t exp_hc = 0x58 + ((dut->H - 84) / 14);
            if (dut->hchar != exp_hc) active_cols_ok = false;
        }
        step_pix();
    }
    CHECK(h41_ticks == 16, "NTSC HBL $C02F=$41 expected 16 ticks, got %d", h41_ticks);
    CHECK(active_cols_ok, "Active columns H=84..643 must map cleanly to 40x14-tick $58..$7F");
    std::printf("  PASS: Mega II VBL IRQ phase-locked to H_M2_WRAP=643 (H=644) & NTSC HBL $41 16-tick stretch\n");
}

// 11. Phase 4: Double Hi-Res 14.318 MHz Composite NTSC Artifacting, SHR 640 Dither Blend & Centered 910-tick PAL 50Hz
static void test_phase4_dhgr_composite_shr640_and_pal() {
    // (A) Double Hi-Res (HIRES80): Color RGB (monitor_type=0) vs Composite NTSC (monitor_type=1)
    init_defaults();
    dut->TEXTG = 0;
    dut->HIRES_MODE = 1;
    dut->EIGHTYCOL = 1;
    dut->AN3 = 0;
    dut->BORDERCOLOR = 0;
    for (int c = 0; c < 40; c++) {
        write_slow(true,  0x2000 + c, 0x00); // Aux
        write_slow(false, 0x2000 + c, 0x00); // Main
    }
    // Aux col 2..5 repeating Dark Blue pattern (bit 0 of every 4-dot group: 7-bit repeating 0001 -> Aux=0x11, Main=0x22, Aux=0x44, Main=0x08)
    write_slow(true,  0x2000 + 2, 0x11);
    write_slow(false, 0x2000 + 2, 0x22);
    write_slow(true,  0x2000 + 3, 0x44);
    write_slow(false, 0x2000 + 3, 0x08);

    auto cap_dhr = [&](uint8_t mon) {
        dut->monitor_type = mon;
        dut->MONOCOLOR = 0;
        seek_hv(256, 0);
        std::vector<uint32_t> ln(912, 0);
        for (int h = 0; h < 912; h++) { ln[dut->H] = rgb24(); step_pix(); }
        return ln;
    };
    auto dhr_rgb  = cap_dhr(0);
    auto dhr_comp = cap_dhr(1);
    // Col 2 interior (x0 ~ 92 + 28 + 8 = 128): RGB = Dark Blue (000099), Composite = basis[1] (3824A0)!
    CHECK(dhr_rgb[128] == 0x000099, "DHGR RGB Dark Blue expected 000099, got %06X", dhr_rgb[128]);
    CHECK(dhr_comp[128] == 0x3824A0, "DHGR Composite NTSC basis[1] expected 3824A0, got %06X", dhr_comp[128]);

    // (B) SHR 640-mode Composite horizontal dither blend (Black $000 / White $FFF -> 0x7F7F7F on Composite, crisp on RGB!)
    init_defaults();
    dut->NEWVIDEO = 0xC1; // SHR + Linearize
    dut->BORDERCOLOR = 0;
    write_slow(true, 0x9D00, 0x80); // SCB row 0 = 640 mode, palette 0
    // In 640 mode, 2-bit pixels use mini-palettes 8,12,0,4; set entries 0,4,8,12 = Black ($000) and 1,5,9,13 = White ($FFF)
    for (int e = 0; e < 16; e++) {
        uint16_t col = (e & 1) ? 0x0FFF : 0x0000;
        write_slow(true, 0x9E00 + e * 2, col & 0xFF);
        write_slow(true, 0x9E01 + e * 2, (col >> 8) & 0x0F);
    }
    // 0x44 = %01_00_01_00 -> alternating White(1), Black(0), White(1), Black(0) across 640 pixels!
    for (int b = 0; b < 160; b++) write_slow(true, 0x2000 + b, 0x44);

    dut->monitor_type = 0; // Color RGB: unblended 0xFFFFFF and 0x000000
    seek_hv(256, 0);
    bool saw_white_rgb = false, saw_gray_rgb = false;
    for (int h = 0; h < 912; h++) {
        uint32_t c = rgb24();
        if (dut->H >= 60 && dut->H < 600) {
            if (c == 0xFFFFFF) saw_white_rgb = true;
            if (c == 0x7F7F7F) saw_gray_rgb  = true;
        }
        step_pix();
    }
    CHECK(saw_white_rgb && !saw_gray_rgb, "SHR 640 Color RGB should stay crisp unblended White/Black");

    dut->monitor_type = 1; // Composite NTSC: adjacent White+Black dither blends to 0x7F7F7F!
    seek_hv(256, 0);
    int gray_cnt = 0;
    for (int h = 0; h < 912; h++) {
        if (dut->H >= 60 && dut->H < 600 && rgb24() == 0x7F7F7F) gray_cnt++;
        step_pix();
    }
    CHECK(gray_cnt > 500, "SHR 640 Composite dither failed to blend to 0x7F7F7F (count=%d)", gray_cnt);

    // (C) PAL 50 Hz ($C02B[4]=1): 910 ticks/line (no $41 stretch) & centered 290-line visible frame (44 top + 200 active + 46 bottom)
    init_defaults();
    dut->C02BVAL = 0x18; // PAL 50 Hz
    // Sync to V=256, H=0 (let 1 frame wrap into PAL v_load=200)
    int guard = 0;
    while (!(dut->V == 210 && dut->H == 0) && guard < 700000) { step_pix(); guard++; }
    CHECK(dut->V == 210, "PAL v_load=200 failed to reach V=210!");
    // Measure one full PAL scanline length from H=0 -> next H=0
    int pal_line_ticks = 0;
    int pal_h41_ticks = 0;
    do {
        if (dut->hchar == 0x41) pal_h41_ticks++;
        step_pix();
        pal_line_ticks++;
    } while (dut->H != 0 && pal_line_ticks < 1000);
    CHECK(pal_line_ticks == 910 && pal_h41_ticks == 14,
          "PAL scanline expected 910 ticks (14-tick $41), got %d (%d)", pal_line_ticks, pal_h41_ticks);

    // Count visible top border (V < 256), active (256..455), and bottom border (V >= 456) lines where geo_vb_out == 0
    while (!(dut->V == 200 && dut->H == 0)) step_pix();
    int top_vis = 0, act_vis = 0, bot_vis = 0;
    for (int ln = 0; ln < 312; ln++) {
        // Sample mid-line (H=200)
        for (int h = 0; h < 200; h++) step_pix();
        if (!dut->vblank) {
            if (dut->V < 256)       top_vis++;
            else if (dut->V < 456)  act_vis++;
            else                    bot_vis++;
        }
        for (int h = 200; h < 910; h++) step_pix();
    }
    CHECK(top_vis == 44 && act_vis == 200 && bot_vis == 46,
          "PAL vertical centering mismatch: top=%d active=%d bottom=%d (exp 44/200/46)",
          top_vis, act_vis, bot_vis);
    std::printf("  PASS: DHGR 14.318MHz Composite NTSC, SHR 640 Composite dither blend & PAL 910x312 centered geometry\n");

    // (D) Wave 3 Phase 3: Unified Composite NTSC Lo-Res/Border/HGR hue match, 4-tap SHR 640 dither cell,
    //     zero-hole mid-scanline HIRES40 -> LORES40 split, and late-HBL (H=885) NEWVIDEO[7] 0->1 SCB/palette prefetch!
    init_defaults();
    dut->TEXTG = 0; dut->HIRES_MODE = 0; dut->EIGHTYCOL = 0;
    dut->BORDERCOLOR = 0x6; // Medium Blue border
    for (int c = 0; c < 40; c++) write_slow(false, 0x0400 + c, 0x36); // Top half Lo-Res = 6 (Med Blue), bottom = 3 (Purple)
    dut->monitor_type = 1; dut->MONOCOLOR = 0;
    seek_hv(256, 0);
    std::vector<uint32_t> lr_ntsc(912, 0);
    for (int h = 0; h < 912; h++) { lr_ntsc[dut->H] = rgb24(); step_pix(); }
    // Both Border (H=40) and Lo-Res color 6 (H=200) MUST match HIRES40 NTSC Medium Blue (0x3F8BCC)!
    CHECK(lr_ntsc[40] == 0x3F8BCC && lr_ntsc[200] == 0x3F8BCC,
          "Composite NTSC Border/Lo-Res MedBlue mismatch vs HGR: border=%06X lores=%06X (exp 3F8BCC)",
          lr_ntsc[40], lr_ntsc[200]);

    // 4-tap SHR 640 4-column dither cell: byte 0x10 = %00_01_00_00 (1 White pixel + 3 Black pixels per 4-px cell -> 0x3F3F3F!)
    init_defaults();
    dut->NEWVIDEO = 0xC1; dut->monitor_type = 1;
    write_slow(true, 0x9D00, 0x80);
    for (int e = 0; e < 16; e++) {
        uint16_t col = (e & 1) ? 0x0FFF : 0x0000;
        write_slow(true, 0x9E00 + e * 2, col & 0xFF);
        write_slow(true, 0x9E01 + e * 2, (col >> 8) & 0x0F);
    }
    for (int b = 0; b < 160; b++) write_slow(true, 0x2000 + b, 0x10);
    seek_hv(256, 0);
    int qtr_gray_cnt = 0;
    for (int h = 0; h < 912; h++) {
        if (dut->H >= 60 && dut->H < 680 && rgb24() == 0x3F3F3F) qtr_gray_cnt++;
        step_pix();
    }
    CHECK(qtr_gray_cnt > 600, "4-tap SHR 640 4-pixel dither cell failed to fuse uniformly to 0x3F3F3F (cnt=%d)", qtr_gray_cnt);

    // Mid-scanline HIRES40 -> LORES40 split in Color RGB mode: border = Deep Red (0x1 -> DD0033),
    // HIRES40 = White (0x7F -> FFFFFF), LORES40 = Light Green (0xCC -> 11DD00). Must have ZERO DD0033 border hole inside active window!
    init_defaults();
    dut->monitor_type = 0;
    dut->BORDERCOLOR = 0x1; // Deep Red (DD0033) poison to detect any active-window border hole!
    dut->TEXTG = 0; dut->HIRES_MODE = 1; dut->EIGHTYCOL = 0; dut->AN3 = 1;
    for (int c = 0; c < 40; c++) {
        write_slow(false, 0x2000 + c, 0x7F); // HGR White
        write_slow(false, 0x0400 + c, 0xCC); // Lo-Res Light Green (11DD00)
    }
    seek_hv(256, 0);
    int border_holes = 0, saw_hgr_w = 0, saw_lr_g = 0;
    for (int h = 0; h < 912; h++) {
        if (dut->H == 364) dut->HIRES_MODE = 0; // Flip HIRES40 -> LORES40 mid-scanline at col 20!
        uint32_t c = rgb24();
        if (dut->H >= 110 && dut->H <= 630) {
            if (c == 0xDD0033) border_holes++;
            if (c == 0xFFFFFF) saw_hgr_w++;
            if (c == 0x11DD00) saw_lr_g++;
        }
        step_pix();
    }
    CHECK(border_holes == 0 && saw_hgr_w > 200 && saw_lr_g > 200,
          "Mid-scanline HIRES40->LORES40 split punched %d border holes (w=%d g=%d)!", border_holes, saw_hgr_w, saw_lr_g);

    // Late-HBL (H=885, AFTER H=750..870 prefetch!) NEWVIDEO[7] 0 -> 1 split: first SHR line MUST use prefetched palette!
    init_defaults();
    dut->NEWVIDEO = 0x41; // SHRG=0 during H=750..870!
    write_slow(true, 0x9D01, 0x00); // Line 1 SCB = 320 mode, palette 0
    write_slow(true, 0x9E00, 0x60); write_slow(true, 0x9E01, 0x0F); // Palette 0 color 0 = Orange ($F60 -> FF6600)
    for (int b = 0; b < 160; b++) write_slow(true, 0x20A0 + b, 0x00); // Line 1 pixels = color 0
    seek_hv(256, 0); // Scanline 0 runs in Apple II mode (SHRG=0)
    while (dut->H < 885) step_pix();
    dut->NEWVIDEO = 0xC1; // Turn SHRG=1 at H=885 (after H=750..870 prefetch completed while SHRG was 0!)
    while (!(dut->V == 257 && dut->H == 0)) step_pix();
    int late_shr_orange = 0;
    for (int h = 0; h < 912; h++) {
        if (dut->H >= 60 && dut->H < 680 && rgb24() == 0xFF6600) late_shr_orange++;
        step_pix();
    }
    CHECK(late_shr_orange == 620, "Late-HBL NEWVIDEO[7] 0->1 split missed SCB/palette prefetch (orange=%d, exp 620)!", late_shr_orange);

    // Composite NTSC White-on-Medium-Blue ($C022 = 0xF6) 40-col AND 80-col vertical text stems ('|' = 0xFC):
    // Every column across all 4 subcarrier phases MUST preserve full bright luma (G >= 0xE0) without vanishing into 0x3F8BCC!
    init_defaults();
    dut->monitor_type = 1; // Composite NTSC
    dut->BORDERCOLOR  = 0x6;
    dut->TEXTCOLOR    = 0xF6; // White FG on Medium Blue BG
    dut->TEXTG        = 1;
    dut->EIGHTYCOL    = 0;
    for (int c = 0; c < 40; c++) {
        write_slow(false, 0x0400 + c, (c < 8) ? 0xFC : 0xA0); // 8 vertical bars '|' then spaces
        write_slow(true,  0x0400 + c, (c < 8) ? 0xFC : 0xA0);
    }
    seek_hv(259, 0); // scanline 3 (middle row of '|' glyph, purely vertical 1-glyph-px stem!)
    int stems40 = 0, prev_hi = 0;
    for (int h = 0; h < 912; h++) {
        uint8_t g = (rgb24() >> 8) & 0xFF;
        int hi = (g >= 0xE0) ? 1 : 0;
        if (hi && !prev_hi) stems40++;
        prev_hi = hi;
        step_pix();
    }
    CHECK(stems40 == 8, "Composite NTSC 40-col White-on-Blue dropped vertical stems! got=%d (exp 8)", stems40);

    dut->EIGHTYCOL = 1;
    seek_hv(259, 0);
    int stems80 = 0; prev_hi = 0;
    for (int h = 0; h < 912; h++) {
        uint8_t g = (rgb24() >> 8) & 0xFF;
        int hi = (g >= 0xE0) ? 1 : 0;
        if (hi && !prev_hi) stems80++;
        prev_hi = hi;
        step_pix();
    }
    CHECK(stems80 == 16, "Composite NTSC 80-col White-on-Blue dropped vertical stems! got=%d (exp 16)", stems80);

    std::printf("  PASS: Wave 3 unified VGC RGB/NTSC palette, 40/80-col NTSC text stems, 4-tap SHR640 dither, 0-hole split & late-HBL SHR prefetch\n");
}

// 12. Mid-scanline hybrid IIe <-> SHR beam-racing through video_geom (114.55 MHz) & mid-cell switch latching
static void test_mid_scanline_hybrid_beam_race() {
    init_defaults();
    dut->BORDERCOLOR = 0x1; // Deep Red border (DD0033)
    dut->TEXTG = 0; dut->HIRES_MODE = 0; dut->EIGHTYCOL = 0; dut->AN3 = 1;
    // Fill Apple II Lo-Res page 1 with Light Green (0xCC -> 11DD00) and page 2 with Aqua (0xEE -> 44FF99)
    for (int a = 0x0400; a < 0x0800; a++) write_slow(false, a, 0xCC);
    for (int a = 0x0800; a < 0x0C00; a++) write_slow(false, a, 0xEE);
    // Fill Hi-Res page 1 with White (0x7F -> FFFFFF)
    for (int a = 0x2000; a < 0x4000; a++) write_slow(false, a, 0x7F);

    // Initialize SHR Aux RAM: palette 0 color 0 = Purple (0xD2D -> DD22DD), color 1 = Orange (0xF60 -> FF6600)
    // Bytes 0..39 on each SHR line = 0x00 (Purple), bytes 40..159 = 0x11 (Orange)!
    // Thus a quarter-screen IIe->SHR split at Mega II col 10 (H=224 -> SHR px 160 -> byte 40) MUST show Orange (not Purple byte 0)!
    dut->NEWVIDEO = 0x41;
    write_slow(true, 0x9E00, 0x2D); write_slow(true, 0x9E01, 0x0D); // Color 0 = DD22DD
    write_slow(true, 0x9E02, 0x60); write_slow(true, 0x9E03, 0x0F); // Color 1 = FF6600
    for (int y = 0; y < 200; y++) {
        write_slow(true, 0x9D00 + y, 0x00); // 320 mode, palette 0
        for (int b = 0; b < 160; b++)
            write_slow(true, 0x2000 + y * 160 + b, (b < 40) ? 0x00 : 0x11);
    }
    dut->NEWVIDEO = 0x01;

    auto step_pix_with_geom = [&](auto&& on_geo_pix) {
        step_pix();
        for (int k = 0; k < 8; k++) {
            dut->geo_ce_in = (k == 0) ? 1 : 0;
            dut->clk_114 = 0; dut->eval();
            dut->clk_114 = 1; dut->eval();
            if (dut->geo_ce_out)
                on_geo_pix(dut->geo_rgb_out, dut->geo_hb_out != 0, dut->geo_vb_out != 0);
        }
        dut->geo_ce_in = 0;
    };

    // Run 3 frames:
    // - Lines 0..99:   start in IIe Lo-Res (NEWVIDEO[7]=0), flip NEWVIDEO[7] 0->1 mid-line at H=224 (col 10), back to 0 at H=730!
    // - Lines 100..199: start in SHR (NEWVIDEO[7]=1 at H=745 of prev line), flip NEWVIDEO[7] 1->0 mid-line at H=364 (col 20)!
    seek_hv(480, 0);
    std::vector<uint32_t> iie_to_shr_line, shr_to_iie_line;
    bool prev_hb = true;
    std::vector<uint32_t> cur_de;

    for (int frame = 0; frame < 3; frame++) {
        for (int line = 0; line < 262; line++) {
            int cur_v = dut->V;
            for (int h = 0; h < 912; h++) {
                if (cur_v >= 256 && cur_v < 356) {
                    if (dut->H == 224) dut->NEWVIDEO = 0xC1; // Mid-line IIe -> SHR at quarter-screen col 10
                    if (dut->H == 730) dut->NEWVIDEO = 0x01;
                } else if (cur_v >= 356 && cur_v < 456) {
                    if (dut->H == 364) dut->NEWVIDEO = 0x01; // Mid-line SHR -> IIe at midpoint col 20
                }
                if (dut->H == 745) {
                    if (dut->V >= (255 + 100) && dut->V < (255 + 200))
                        dut->NEWVIDEO = 0xC1;
                    else
                        dut->NEWVIDEO = 0x01;
                }
                step_pix_with_geom([&](uint32_t rgb, bool hb, bool vb) {
                    if (!hb && !vb) {
                        cur_de.push_back(rgb);
                    } else if (hb && !prev_hb && !cur_de.empty()) {
                        if (frame == 2 && cur_v == (256 + 40))  iie_to_shr_line = cur_de;
                        if (frame == 2 && cur_v == (256 + 140)) shr_to_iie_line = cur_de;
                        cur_de.clear();
                    }
                    prev_hb = hb;
                });
            }
        }
    }

    CHECK(dut->geo_shr_frame == 1 && iie_to_shr_line.size() == 832 && shr_to_iie_line.size() == 832,
          "Mid-line hybrid DE line sizes got IIe->SHR=%zu SHR->IIe=%zu shr_frame=%u (exp 832, 832, 1)",
          iie_to_shr_line.size(), shr_to_iie_line.size(), dut->geo_shr_frame);
    if (iie_to_shr_line.size() == 832 && shr_to_iie_line.size() == 832) {
        // 1) IIe -> SHR at col 10: 96px red border, ~160px Green (11DD00), ~480px Orange (FF6600, byte >= 40 -> 0 Purple!), 96px red border, 0 active red holes!
        int g1 = 0, o1 = 0, p1 = 0, holes1 = 0;
        for (int x = 96; x < 736; x++) {
            uint32_t c = iie_to_shr_line[x];
            if (c == 0x11DD00) g1++;
            else if (c == 0xFF6600) o1++;
            else if (c == 0xDD22DD) p1++;
            else if (c == 0xDD0033) holes1++;
        }
        CHECK(iie_to_shr_line[95] == 0xDD0033 && iie_to_shr_line[96] == 0x11DD00 &&
              iie_to_shr_line[735] == 0xFF6600 && iie_to_shr_line[736] == 0xDD0033 &&
              holes1 == 0 && p1 == 4 && g1 >= 155 && g1 <= 160 && o1 >= 478 && o1 <= 482,
              "Mid-line IIe->SHR geometry mismatch: [95]=%06X [96]=%06X [735]=%06X [736]=%06X g=%d o=%d p=%d holes=%d",
              iie_to_shr_line[95], iie_to_shr_line[96], iie_to_shr_line[735], iie_to_shr_line[736], g1, o1, p1, holes1);

        // 2) SHR -> IIe at col 20: 96px red border, first 160px Purple (DD22DD), next ~160px Orange (FF6600), right ~320px Green (11DD00), 96px red border, 0 holes!
        int p2 = 0, o2 = 0, g2 = 0, holes2 = 0;
        for (int x = 96; x < 736; x++) {
            uint32_t c = shr_to_iie_line[x];
            if (c == 0xDD22DD) p2++;
            else if (c == 0xFF6600) o2++;
            else if (c == 0x11DD00) g2++;
            else if (c == 0xDD0033) holes2++;
        }
        CHECK(shr_to_iie_line[95] == 0xDD0033 && shr_to_iie_line[96] == 0xDD22DD &&
              shr_to_iie_line[735] == 0x11DD00 && shr_to_iie_line[736] == 0xDD0033 &&
              holes2 == 0 && p2 == 160 && o2 >= 155 && o2 <= 170 && g2 >= 310 && g2 <= 325,
              "Mid-line SHR->IIe geometry mismatch: [95]=%06X [96]=%06X [735]=%06X [736]=%06X p=%d o=%d g=%d holes=%d",
              shr_to_iie_line[95], shr_to_iie_line[96], shr_to_iie_line[735], shr_to_iie_line[736], p2, o2, g2, holes2);
    }

    // 3) Mid-character (m2_sub == 5, H = 84 + 10*14 + 5 = 229) PAGE2 & HIRES_MODE switch latching:
    // Flipping PAGE2 (0->1) at H=229 must complete all 14 dots of col 10 in Green (11DD00) before switching cleanly
    // to Aqua (44FF99) on the exact character boundary (col 11 -> output H = 92 + 11*14 = 246), with 0 border holes!
    dut->NEWVIDEO = 0x01;
    dut->PAGE2 = 0; dut->HIRES_MODE = 0; dut->TEXTG = 0; dut->STORE80 = 0;
    seek_hv(256, 0);
    std::vector<uint32_t> mid_cell(912, 0);
    for (int h = 0; h < 912; h++) {
        if (dut->H == 229) dut->PAGE2 = 1; // m2_sub == 5 inside col 10!
        mid_cell[dut->H] = rgb24();
        step_pix();
    }
    int cell10_green = 0, cell11_aqua = 0, cell_holes = 0;
    for (int h = 92 + 10 * 14; h < 92 + 11 * 14; h++) if (mid_cell[h] == 0x11DD00) cell10_green++;
    for (int h = 92 + 11 * 14; h < 92 + 12 * 14; h++) if (mid_cell[h] == 0x44FF99) cell11_aqua++;
    for (int h = 92; h < 652; h++) if (mid_cell[h] == 0xDD0033) cell_holes++;
    CHECK(cell10_green == 14 && cell11_aqua == 14 && cell_holes == 0,
          "Mid-character PAGE2 switch tore character cell: col10_green=%d (exp 14) col11_aqua=%d (exp 14) holes=%d",
          cell10_green, cell11_aqua, cell_holes);

    std::printf("  PASS: Mid-scanline hybrid IIe<->SHR beam-racing (video_geom 832px) & Mega II character-boundary switch latching\n");
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vvgc_top;
    init_defaults();
    for (int i = 0; i < 16; i++) step_pix();

    std::printf("=== Running VGC & Mega II Video Hardware Accuracy Unit Tests ===\n");
    test_newvideo_linearize();
    test_live_border();
    test_lores80();
    test_shr_irq_640_and_floatbus();
    test_80col_floating_bus();
    test_langsel_and_flash();
    test_monocolor_and_monitors();
    test_hires40_halfpix_rgb_ntsc_and_rev0();
    test_video_geom_split_screen();
    test_mega2_vbl_irq_phase();
    test_phase4_dhgr_composite_shr640_and_pal();
    test_mid_scanline_hybrid_beam_race();

    delete dut;
    if (failures == 0) {
        std::printf("ALL VGC VIDEO TESTS PASSED!\n");
        return 0;
    } else {
        std::fprintf(stderr, "%d VGC VIDEO TEST FAILURES!\n", failures);
        return 1;
    }
}
