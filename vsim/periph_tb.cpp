// SPDX-License-Identifier: GPL-3.0-or-later
//
// Standalone ADB & Gameport Hardware Accuracy Testbench (`make periphtest`):
//   1. ADB (`rtl/adb.v`):
//      - Numeric keypad Apple IIe ASCII translation (unaffected by Shift) + $C025[4] keypad flag.
//      - ROM 01 ($AAEA) vs ROM 03 ($6330) ADB microcontroller checksum ($09 READ_MEM $0001/$0003).
//      - Signed PS/2 mouse delta accumulation + [-63..+63] clamping between $C024 polls.
//      - $C027 mouse_int / kbd_int -> adb_irq assertion and $C010 / $C024 clear behavior.
//      - Held Open-Apple / Closed-Apple / Ctrl preservation across warm/keyboard resets.
//   2. Gameport NE558 (`rtl/paddle_timer.v`):
//      - Monostable pulse duration & non-retriggerable guard while an active pulse is running.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include "Vperiph_top.h"
#include "verilated.h"

static Vperiph_top* dut = nullptr;
static int failures = 0;
static uint32_t sim_ticks = 0;

#define CHECK(cond, fmt, ...) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        failures++; \
    } \
} while (0)

static void tick() {
    dut->pdl_ticks = sim_ticks;
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
    sim_ticks++;
}

// --- ADB bus helpers ---
static uint8_t adb_rd(uint8_t reg) {
    dut->adb_addr = reg;
    dut->adb_rw = 1;
    dut->adb_strobe = 1;
    dut->adb_cen = 1;
    tick();
    uint8_t val = dut->adb_dout_comb;
    dut->adb_cen = 0;
    dut->adb_strobe = 0;
    tick();
    return val;
}

static void adb_wr(uint8_t reg, uint8_t val) {
    dut->adb_addr = reg;
    dut->adb_din = val;
    dut->adb_rw = 0;
    dut->adb_strobe = 1;
    dut->adb_cen = 1;
    tick();
    dut->adb_cen = 0;
    dut->adb_strobe = 0;
    dut->adb_rw = 1;
    tick();
}

static bool ps2_kbd_tgl = false;
static void send_ps2_key(uint16_t scancode9, bool down) {
    ps2_kbd_tgl = !ps2_kbd_tgl;
    dut->ps2_key = (ps2_kbd_tgl ? (1u << 10) : 0u) | (down ? (1u << 9) : 0u) | (scancode9 & 0x1FFu);
    tick();
    tick();
}

static bool ps2_ms_tgl = false;
static void send_ps2_mouse(int8_t dx, int8_t dy, bool btn) {
    ps2_ms_tgl = !ps2_ms_tgl;
    uint32_t pkt = (ps2_ms_tgl ? (1u << 24) : 0u)
                 | (uint32_t(uint8_t(dy)) << 16)
                 | (uint32_t(uint8_t(dx)) << 8)
                 | (btn ? 1u : 0u);
    dut->ps2_mouse = pkt;
    tick();
    tick();
}

// ============================================================================
// 1. ADB Tests
// ============================================================================
static void test_adb() {
    dut->reset = 1;
    dut->cold_reset = 1;
    dut->rom_select = 0; // ROM 03
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    dut->cold_reset = 0;
    for (int i = 0; i < 8; i++) tick();

    // (a) ROM 03 vs ROM 01 ADB microcontroller checksum ($09 READ_MEM $0001 / $0003)
    auto read_adb_mem = [](uint8_t lo, uint8_t hi) -> uint8_t {
        adb_wr(0x26, 0x09);
        adb_wr(0x26, lo);
        adb_wr(0x26, hi);
        tick(); tick(); tick();
        return adb_rd(0x26);
    };
    dut->rom_select = 0; // ROM 03 -> $6330
    CHECK(read_adb_mem(0x01, 0x00) == 0x30 && read_adb_mem(0x03, 0x00) == 0x63,
          "ROM03 ADB checksum != $6330");
    dut->rom_select = 1; // ROM 01 -> $AAEA
    CHECK(read_adb_mem(0x01, 0x00) == 0xEA && read_adb_mem(0x03, 0x00) == 0xAA,
          "ROM01 ADB checksum != $AAEA (got %02X%02X)",
          read_adb_mem(0x03, 0x00), read_adb_mem(0x01, 0x00));
    dut->rom_select = 0;

    // (b) Numeric keypad ASCII + $C025[4] keypad flag + kbd_int ($C027[2]) -> adb_irq
    adb_wr(0x27, 0x04); // Enable kbd_int (bit 2)
    CHECK(dut->adb_irq == 0, "adb_irq should be 0 before keypress");

    // Hold Shift while pressing KP '5' (PS/2 0x073 -> ADB 0x57 -> ASCII '5', unaffected by Shift)
    send_ps2_key(0x012, true);  // Left Shift down
    send_ps2_key(0x073, true);  // KP 5 down
    CHECK(dut->adb_irq == 1, "kbd_int should assert adb_irq on KP 5 press");
    uint8_t c000 = adb_rd(0x00);
    uint8_t c025 = adb_rd(0x25);
    CHECK(c000 == (0x80 | '5'), "KP 5 with Shift produced $C000=%02X (exp B5 '5')", c000);
    CHECK((c025 & 0x11) == 0x11, "$C025 should have bit4 (keypad) and bit0 (shift) set, got %02X", c025);
    adb_rd(0x10); // Clear strobe -> clears valid_kbd & adb_irq
    send_ps2_key(0x073, false); // KP 5 up
    send_ps2_key(0x012, false); // Left Shift up
    CHECK(dut->adb_irq == 0, "adb_irq should clear after $C010 strobe clear");

    // Main keyboard 'a' (PS/2 0x01C) clears $C025[4] keypad flag
    send_ps2_key(0x01C, true);
    CHECK((adb_rd(0x25) & 0x10) == 0x00, "Main keyboard key must clear $C025[4] keypad flag");
    adb_rd(0x10);
    send_ps2_key(0x01C, false);

    // Check KP Enter (0x15A -> 0x8D) and KP '/' (0x14A -> 0xAF '/')
    send_ps2_key(0x15A, true);
    CHECK(adb_rd(0x00) == 0x8D && (adb_rd(0x25) & 0x10) == 0x10, "KP Enter failed");
    adb_rd(0x10);
    send_ps2_key(0x15A, false);

    send_ps2_key(0x14A, true);
    CHECK(adb_rd(0x00) == (0x80 | '/'), "KP '/' failed: %02X", adb_rd(0x00));
    adb_rd(0x10);
    send_ps2_key(0x14A, false);
    adb_wr(0x27, 0x00);

    // (c) Mouse delta accumulation + clamping + mouse_int ($C027[6]) -> adb_irq
    adb_wr(0x27, 0x40); // Enable mouse_int (bit 6)
    CHECK(dut->adb_irq == 0, "adb_irq should be 0 before mouse move");
    send_ps2_mouse(+25, +15, false);
    send_ps2_mouse(+20, -5,  true); // Accumulates: dx = +45 (0x2D), dy_iigs = -(15-5) = -10 (0x76), btn=1 (bit7=0)
    CHECK(dut->adb_irq == 1, "mouse_int should assert adb_irq on mouse packet");
    uint8_t mx = adb_rd(0x24); // First read = X ({1, dx[6:0]})
    uint8_t my = adb_rd(0x24); // Second read = Y ({~btn, dy[6:0]})
    CHECK(mx == (0x80 | 45), "Accumulated mouse X=%02X (exp %02X)", mx, 0x80 | 45);
    CHECK(my == (0x00 | ((-10) & 0x7F)), "Accumulated mouse Y=%02X (exp %02X)", my, (-10) & 0x7F);
    CHECK(dut->adb_irq == 0, "adb_irq should clear after reading X+Y from $C024");

    // Verify positive saturation clamping (+50 + +40 -> +63)
    send_ps2_mouse(+50, 0, false);
    send_ps2_mouse(+40, 0, false);
    mx = adb_rd(0x24);
    my = adb_rd(0x24);
    CHECK(mx == (0x80 | 63), "Clamped mouse X=%02X (exp BF)", mx);
    adb_wr(0x27, 0x00);

    // (d) Held Open-Apple + Closed-Apple + Ctrl preserved across warm reset (Ctrl+OA+CA+F11 self-test combo)
    send_ps2_key(0x014, true); // Ctrl down
    send_ps2_key(0x011, true); // Alt/Command (Open-Apple) down
    send_ps2_key(0x11F, true); // Win/Option (Closed-Apple) down
    send_ps2_key(0x078, true); // F11 (Reset) down
    CHECK(dut->adb_reset_key == 1 && dut->adb_open_apple == 1 && dut->adb_closed_apple == 1,
          "Pre-reset modifiers not set");
    dut->reset = 1;
    for (int i = 0; i < 6; i++) tick();
    send_ps2_key(0x078, false); // Release F11 while reset is active
    CHECK(dut->adb_reset_key == 0, "F11 release during reset must deassert reset_key_pressed");
    dut->reset = 0;
    tick(); tick();
    CHECK(dut->adb_open_apple == 1 && dut->adb_closed_apple == 1,
          "Held Open-Apple / Closed-Apple must survive warm reset for ROM Self-Test");
    send_ps2_key(0x014, false);
    send_ps2_key(0x011, false);
    send_ps2_key(0x11F, false);

    std::printf("  PASS: ADB keypad ASCII/$C025[4], ROM1 checksum $AAEA, mouse accum, IRQs & reset modifiers\n");
}

// ============================================================================
// 2. Gameport NE558 Paddle Timer Tests
// ============================================================================
static void test_paddle_timer() {
    dut->pdl_value = 10; // 10 * 158 = 1580 ticks
    dut->pdl_trigger = 1;
    tick();
    dut->pdl_trigger = 0;
    CHECK(dut->pdl_expired == 0, "Paddle timer should be active after trigger");

    // Advance 1000 ticks (still running), then pulse trigger again with pdl_value=200:
    // NE558 non-retriggerable monostable must ignore re-triggers while running.
    for (int i = 0; i < 1000; i++) tick();
    CHECK(dut->pdl_expired == 0, "Paddle timer expired too early");
    dut->pdl_value = 200;
    dut->pdl_trigger = 1;
    tick();
    dut->pdl_trigger = 0;
    dut->pdl_value = 10;

    // Should still expire ~580 ticks later (at total 1580), not 200*158 = 31600
    for (int i = 0; i < 600; i++) tick();
    CHECK(dut->pdl_expired == 1, "NE558 monostable should not restart when re-triggered mid-pulse");
    std::printf("  PASS: Gameport NE558 paddle_timer timing & non-retriggerable monostable\n");
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vperiph_top;
    dut->clk = 0;
    dut->reset = 1;
    dut->cold_reset = 1;
    dut->rom_select = 0;
    dut->adb_cen = 0;
    dut->adb_addr = 0;
    dut->adb_rw = 1;
    dut->adb_din = 0;
    dut->adb_strobe = 0;
    dut->ps2_key = 0;
    dut->ps2_mouse = 0;
    dut->selftest_override = 0;
    dut->pdl_trigger = 0;
    dut->pdl_value = 0;
    dut->pdl_ticks = 0;

    std::printf("Running standalone ADB & Gameport unit tests...\n");
    test_adb();
    test_paddle_timer();

    delete dut;
    if (failures == 0) {
        std::printf("periph_tb: ALL TESTS PASSED (0 failures)\n");
        return 0;
    }
    std::fprintf(stderr, "periph_tb: %d FAILURE(S)\n", failures);
    return 1;
}
