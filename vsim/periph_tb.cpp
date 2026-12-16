// SPDX-License-Identifier: GPL-3.0-or-later
//
// Standalone ADB, PRTC (343-0042-B) & Gameport Hardware Accuracy Testbench (`make periphtest`):
//   1. ADB / KeyGLU (`rtl/adb.v`):
//      - Numeric keypad Apple IIe ASCII translation (unaffected by Shift) + $C025[4] keypad flag.
//      - ROM 01 ($AAEA) vs ROM 03 ($6330) ADB microcontroller checksum ($09 READ_MEM $0001/$0003).
//      - Signed PS/2 mouse delta accumulation + [-63..+63] clamping + 2nd mouse button (~btn1).
//      - $C027 mouse_int / kbd_int / data_int ($C027[4]) gating, Desk Manager (Ctrl+OA+Esc without
//        $C000 ESC leak), Flush Buffer (Ctrl+OA+Delete), LISTEN/TALK R0-R3, dynamic LISTEN R3
//        address relocation, SRQ Enable/Disable/Flush, DATA preemption, and $10 (resetSys).
//      - Held Open-Apple / Closed-Apple / Ctrl preservation across warm/keyboard resets.
//   2. PRTC 343-0042-B (`rtl/prtc.v`):
//      - $C033[7:0] R/W validation, $C034[4]=0 reserved mask, $C034[5]=0 (~CE) mid-txn abort.
//      - $1x/$9x 32-bit seconds-counter alias, $35 write-protect latch across Extended/Standard
//        BRAM and clock registers, and MLAB NVRAM backup port (`bk_wr`/`bk_q`) round-trip.
//   3. Gameport NE558 (`rtl/paddle_timer.v`):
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
static void send_ps2_mouse(int8_t dx, int8_t dy, bool btn0, bool btn1 = false) {
    ps2_ms_tgl = !ps2_ms_tgl;
    uint32_t pkt = (ps2_ms_tgl ? (1u << 24) : 0u)
                 | (uint32_t(uint8_t(dy)) << 16)
                 | (uint32_t(uint8_t(dx)) << 8)
                 | (btn1 ? 2u : 0u)
                 | (btn0 ? 1u : 0u);
    dut->ps2_mouse = pkt;
    tick();
    tick();
}

// --- PRTC bus helpers (addr=0 -> $C033 CLOCKDATA, addr=1 -> $C034 CLOCKCTL) ---
static uint8_t prtc_rd(uint8_t addr) {
    dut->prtc_addr = addr & 1;
    dut->prtc_rw = 1;
    dut->prtc_strobe = 1;
    dut->prtc_cen = 1;
    dut->eval();
    uint8_t v = dut->prtc_dout;
    tick();
    dut->prtc_cen = 0;
    dut->prtc_strobe = 0;
    tick();
    return v;
}

static void prtc_wr(uint8_t addr, uint8_t val) {
    dut->prtc_addr = addr & 1;
    dut->prtc_din = val;
    dut->prtc_rw = 0;
    dut->prtc_strobe = 1;
    dut->prtc_cen = 1;
    tick();
    dut->prtc_cen = 0;
    dut->prtc_strobe = 0;
    dut->prtc_rw = 1;
    tick();
}

// ============================================================================
// 1. ADB / KeyGLU & M5074x Protocol Tests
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

    send_ps2_key(0x012, true);  // Left Shift down
    send_ps2_key(0x073, true);  // KP 5 down
    CHECK(dut->adb_irq == 1, "kbd_int should assert adb_irq on KP 5 press");
    uint8_t c000 = adb_rd(0x00);
    uint8_t c025 = adb_rd(0x25);
    CHECK(c000 == (0x80 | '5'), "KP 5 with Shift produced $C000=%02X (exp B5 '5')", c000);
    CHECK((c025 & 0x11) == 0x11, "$C025 should have bit4 (keypad) and bit0 (shift) set, got %02X", c025);
    adb_rd(0x10);
    send_ps2_key(0x073, false);
    send_ps2_key(0x012, false);
    CHECK(dut->adb_irq == 0, "adb_irq should clear after $C010 strobe clear");

    send_ps2_key(0x01C, true);
    CHECK((adb_rd(0x25) & 0x10) == 0x00, "Main keyboard key must clear $C025[4] keypad flag");
    adb_rd(0x10);
    send_ps2_key(0x01C, false);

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
    send_ps2_mouse(+20, -5,  true);
    CHECK(dut->adb_irq == 1, "mouse_int should assert adb_irq on mouse packet");
    uint8_t mx = adb_rd(0x24);
    uint8_t my = adb_rd(0x24);
    CHECK(mx == (0x80 | 45), "Accumulated mouse X=%02X (exp %02X)", mx, 0x80 | 45);
    CHECK(my == (0x00 | ((-10) & 0x7F)), "Accumulated mouse Y=%02X (exp %02X)", my, (-10) & 0x7F);
    CHECK(dut->adb_irq == 0, "adb_irq should clear after reading X+Y from $C024");

    send_ps2_mouse(+50, 0, false);
    send_ps2_mouse(+40, 0, false);
    mx = adb_rd(0x24);
    my = adb_rd(0x24);
    CHECK(mx == (0x80 | 63), "Clamped mouse X=%02X (exp BF)", mx);
    adb_wr(0x27, 0x00);

    // (d) Held Open-Apple + Closed-Apple + Ctrl preserved across warm reset
    send_ps2_key(0x014, true);
    send_ps2_key(0x011, true);
    send_ps2_key(0x11F, true);
    send_ps2_key(0x078, true);
    CHECK(dut->adb_reset_key == 1 && dut->adb_open_apple == 1 && dut->adb_closed_apple == 1,
          "Pre-reset modifiers not set");
    dut->reset = 1;
    for (int i = 0; i < 6; i++) tick();
    send_ps2_key(0x078, false);
    CHECK(dut->adb_reset_key == 0, "F11 release during reset must deassert reset_key_pressed");
    dut->reset = 0;
    tick(); tick();
    CHECK(dut->adb_open_apple == 1 && dut->adb_closed_apple == 1,
          "Held Open-Apple / Closed-Apple must survive warm reset for ROM Self-Test");
    send_ps2_key(0x014, false);
    send_ps2_key(0x011, false);
    send_ps2_key(0x11F, false);

    // (e) 2nd mouse button (~btn1 in X[7] of $C024 and TALK Mouse R0 LSB[7])
    send_ps2_mouse(+12, -7, false, true);
    mx = adb_rd(0x24);
    my = adb_rd(0x24);
    CHECK(mx == 0x0C, "2nd mouse button down: $C024 X=%02X (exp 0C)", mx);
    CHECK(my == 0x87, "2nd mouse button down (btn0 up): $C024 Y=%02X (exp 87)", my);
    CHECK(adb_rd(0x24) == 0x00 && adb_rd(0x24) == 0x80, "Idle $C024 button1/button0 state mismatch");
    send_ps2_mouse(0, 0, false, false);
    (void)adb_rd(0x24); (void)adb_rd(0x24);

    // (f) Ctrl+OpenApple+Esc Desk Manager ($C026=0x20, NO ESC leak into $C000) + $C027[4] gating
    adb_wr(0x27, 0x00);
    send_ps2_key(0x014, true);
    send_ps2_key(0x011, true);
    send_ps2_key(0x076, true);
    CHECK((adb_rd(0x00) & 0x80) == 0x00, "Ctrl+OA+Esc leaked ESC into $C000 (%02X)", adb_rd(0x00));
    CHECK((adb_rd(0x27) & 0x20) == 0x20, "Ctrl+OA+Esc must set $C027[5] DATA_VALID");
    CHECK(dut->adb_irq == 0, "DeskMgr must NOT assert adb_irq when $C027[4] data_int == 0");
    adb_wr(0x27, 0x10);
    CHECK(dut->adb_irq == 1, "DeskMgr must assert adb_irq when $C027[4] data_int == 1");
    CHECK(adb_rd(0x26) == 0x20, "Ctrl+OA+Esc $C026 status=%02X (exp 20)", adb_rd(0x26));
    CHECK(dut->adb_irq == 0, "DeskMgr adb_irq must clear after $C026 read");
    send_ps2_key(0x076, false);

    // (g) Ctrl+OpenApple+Delete Flush Buffer ($C026=0x10, flushes queued $C000 FIFO)
    send_ps2_key(0x014, false);
    send_ps2_key(0x011, false);
    send_ps2_key(0x01C, true); send_ps2_key(0x01C, false);
    CHECK((adb_rd(0x00) & 0x80) == 0x80, "'a' should set $C000 strobe before flush combo");
    send_ps2_key(0x014, true);
    send_ps2_key(0x011, true);
    send_ps2_key(0x066, true);
    CHECK((adb_rd(0x00) & 0x80) == 0x00, "Ctrl+OA+Delete must immediately flush $C000 strobe");
    CHECK(dut->adb_irq == 1, "Ctrl+OA+Delete must assert adb_irq when data_int == 1");
    CHECK(adb_rd(0x26) == 0x10, "Ctrl+OA+Delete $C026 status=%02X (exp 10)", adb_rd(0x26));
    CHECK(dut->adb_irq == 0, "Flush Buffer adb_irq must clear after $C026 read");
    send_ps2_key(0x066, false);
    send_ps2_key(0x014, false);
    send_ps2_key(0x011, false);

    // (h) Explicit M5074x ADB Commands: LISTEN, TALK R1/R2/R3, SRQ Enable/Disable/Flush, DATA preemption, $10 resetSys
    send_ps2_key(0x012, true);
    send_ps2_key(0x011, true);
    adb_wr(0x26, 0xE2);
    CHECK(adb_rd(0x26) == 0x81, "TALK Kbd R2 header expected 81 (2 bytes)");
    uint8_t r2_lo = adb_rd(0x26);
    uint8_t r2_hi = adb_rd(0x26);
    CHECK((r2_hi & 0x0A) == 0x00 && (r2_hi & 0x15) == 0x15,
          "TALK Kbd R2 modifier MSB=%02X (Shift+Cmd should be 0, Ctrl+Opt 1) lo=%02X", r2_hi, r2_lo);
    send_ps2_key(0x012, false);
    send_ps2_key(0x011, false);

    adb_wr(0x26, 0xD2);
    CHECK(adb_rd(0x26) == 0x80, "TALK Kbd R1 expected empty $80 response");

    adb_wr(0x26, 0xB2); // LISTEN dev 2 R3 -> move keyboard to addr 8, handler $03
    adb_wr(0x26, 0x28);
    adb_wr(0x26, 0x03);
    tick(); tick(); tick();
    adb_wr(0x26, 0xF2);
    CHECK(adb_rd(0x26) == 0x80, "Old kbd addr 2 should report absent ($80) after LISTEN R3 move");
    adb_wr(0x26, 0xF8);
    CHECK(adb_rd(0x26) == 0x81, "Moved kbd addr 8 TALK R3 expected $81");
    uint8_t r3_lo = adb_rd(0x26);
    uint8_t r3_hi = adb_rd(0x26);
    CHECK(r3_lo == 0x03 && r3_hi == 0x28, "Moved kbd R3 got %02X %02X (exp 03 28)", r3_lo, r3_hi);

    adb_wr(0x26, 0x04); adb_wr(0x26, 0x01); tick(); tick();
    adb_wr(0x26, 0x78);
    CHECK((adb_rd(0x27) & 0x20) == 0x00, "$78 Disable SRQ must not set spurious response in $C027[5]");
    send_ps2_key(0x01C, true);
    CHECK(dut->adb_irq == 0, "SRQ disabled ($78) must prevent kbd_srq_pending");
    adb_wr(0x26, 0x68);
    send_ps2_key(0x01C, false);
    adb_wr(0x26, 0x68);
    adb_wr(0x26, 0x58);
    adb_wr(0x27, 0x00);
    send_ps2_key(0x01C, true);
    CHECK((adb_rd(0x27) & 0x20) == 0x20 && dut->adb_irq == 0,
          "kbd_srq_pending must set $C027[5] but NOT assert adb_irq while $C027[4]==0");
    adb_wr(0x27, 0x10);
    CHECK(dut->adb_irq == 1, "Enabling $C027[4] with pending SRQ must assert adb_irq");
    adb_wr(0x26, 0xC8);
    CHECK(adb_rd(0x26) == 0x81, "TALK R0 on addr 8 expected $81");
    (void)adb_rd(0x26);
    CHECK(adb_rd(0x26) == 0x00, "TALK R0 keycode for 'a' expected 0x00");
    send_ps2_key(0x01C, false);
    adb_wr(0x26, 0x40);

    adb_wr(0x26, 0x0B);
    (void)adb_rd(0x26);
    adb_wr(0x26, 0x0D);
    CHECK(adb_rd(0x26) == 0x06, "DATA-state preemption by $0D failed: got %02X (exp 06)", adb_rd(0x26));

    CHECK(dut->adb_sys_reset == 0, "adb_sys_reset should be 0 before $10");
    adb_wr(0x26, 0x10);
    CHECK(dut->adb_sys_reset == 1, "Command $10 (resetSys) failed to assert adb_sys_reset");
    for (int i = 0; i < 40; i++) tick();
    CHECK(dut->adb_sys_reset == 0, "adb_sys_reset failed to self-clear after pulse");
    adb_wr(0x27, 0x00);

    std::printf("  PASS: ADB M5074x LISTEN/TALK R0-R3, SRQ/FLUSH, DATA preemption, $10 reset, 2nd btn, DeskMgr/Flush combos & $C027[4] gating\n");
}

// ============================================================================
// 2. PRTC (Apple 343-0042-B) Real-Time Clock & 0-M10K MLAB PRAM Accuracy Tests
// ============================================================================
static void test_prtc() {
    dut->reset = 1;
    dut->prtc_timestamp = 0x12345678ULL;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 8; i++) tick();

    auto rtc_shift = [](uint8_t data_in, bool is_read, bool keep_ce = true) -> uint8_t {
        if (!is_read) prtc_wr(0, data_in);
        uint8_t ctl = 0x80 | (is_read ? 0x40 : 0x00) | (keep_ce ? 0x20 : 0x00) | 0x06;
        prtc_wr(1, ctl);
        return prtc_rd(0);
    };
    auto rtc_end = []() {
        prtc_wr(1, 0x06);
    };

    // (a) $C033[7:0] direct R/W validation & $C034 reserved bit 4 forced to 0
    prtc_wr(0, 0x85);
    CHECK(prtc_rd(0) == 0x85, "$C033 bit-7 R/W failed: got %02X (exp 85)", prtc_rd(0));
    prtc_wr(0, 0x7A);
    CHECK(prtc_rd(0) == 0x7A, "$C033 R/W failed: got %02X (exp 7A)", prtc_rd(0));
    prtc_wr(1, 0x7F);
    CHECK(prtc_rd(1) == 0x6F, "$C034 reserved bit 4 must read 0: got %02X (exp 6F)", prtc_rd(1));
    rtc_end();

    // (b) 32-bit Seconds counter read/write via BOTH $0x/$8x AND $1x/$9x alias
    const uint32_t expected_init = 0x12345678u + 2082844800u;
    for (int b = 0; b < 4; b++) {
        rtc_shift(uint8_t(0x81 | (b << 2)), false);
        uint8_t v0 = rtc_shift(0x00, true);
        rtc_end();
        rtc_shift(uint8_t(0x91 | (b << 2)), false);
        uint8_t v1 = rtc_shift(0x00, true);
        rtc_end();
        uint8_t exp_b = (expected_init >> (b * 8)) & 0xFF;
        CHECK(v0 == exp_b && v1 == exp_b, "Seconds byte %d mismatch: $8x=%02X $9x=%02X exp=%02X", b, v0, v1, exp_b);
    }

    const uint8_t new_sec[4] = {0xEF, 0xBE, 0xAD, 0xDE};
    for (int b = 0; b < 4; b++) {
        rtc_shift(uint8_t(0x11 | (b << 2)), false);
        rtc_shift(new_sec[b], false);
        rtc_end();
    }
    for (int b = 0; b < 4; b++) {
        rtc_shift(uint8_t(0x81 | (b << 2)), false);
        uint8_t got = rtc_shift(0x00, true);
        rtc_end();
        CHECK(got == new_sec[b], "$1x clock write -> $8x read byte %d: got %02X exp %02X", b, got, new_sec[b]);
    }

    // (c) $C034 bit 5 (~CE = 0) mid-transaction abort resets state to IDLE
    rtc_shift(0x38, false);
    rtc_end();
    rtc_shift(0x91, false);
    CHECK(rtc_shift(0x00, true) == 0xEF, "Mid-transaction $C034[5]=0 abort failed to return PRTC to IDLE");
    rtc_end();

    // (d) $35 Write-Protect Register + MLAB NVRAM backup port (bk_wr / bk_q) verification
    auto ext_bram_wr = [&](uint8_t addr, uint8_t val) {
        rtc_shift(0x38 | ((addr >> 5) & 7), false);
        rtc_shift((addr & 0x1F) << 2, false);
        rtc_shift(val, false);
        rtc_end();
    };
    auto ext_bram_rd = [&](uint8_t addr) -> uint8_t {
        rtc_shift(0xB8 | ((addr >> 5) & 7), false);
        rtc_shift((addr & 0x1F) << 2, false);
        uint8_t v = rtc_shift(0x00, true);
        rtc_end();
        return v;
    };

    ext_bram_wr(0x42, 0x5A);
    CHECK(ext_bram_rd(0x42) == 0x5A, "Writable Extended BRAM[0x42] got %02X (exp 5A)", ext_bram_rd(0x42));
    dut->prtc_bk_addr = 0x42;
    tick(); tick();
    CHECK(dut->prtc_bk_q == 0x5A, "MLAB backup port bk_q[0x42] got %02X (exp 5A)", dut->prtc_bk_q);

    // Enable write-protect ($35 <- $80)
    rtc_shift(0x35, false);
    rtc_shift(0x80, false);
    rtc_end();

    uint8_t orig_bram03 = ext_bram_rd(0x03);
    ext_bram_wr(0x42, 0xA5);
    rtc_shift(0x4C, false); rtc_shift(orig_bram03 ^ 0xFF, false); rtc_end();
    rtc_shift(0x01, false); rtc_shift(0x00, false); rtc_end();

    CHECK(ext_bram_rd(0x42) == 0x5A, "Write-protect ($35=$80) failed to protect Extended BRAM");
    CHECK(ext_bram_rd(0x03) == orig_bram03, "Write-protect ($35=$80) failed to protect Standard BRAM");
    rtc_shift(0x81, false);
    CHECK(rtc_shift(0x00, true) == 0xEF, "Write-protect ($35=$80) failed to protect Seconds counter");
    rtc_end();

    // Unlock write-protect ($35 <- $00) -> writes work again, and SD NVRAM bk_wr updates CPU view
    rtc_shift(0x35, false);
    rtc_shift(0x00, false);
    rtc_end();
    ext_bram_wr(0x42, 0xC3);
    CHECK(ext_bram_rd(0x42) == 0xC3, "Unlocking write-protect ($35=$00) failed to re-enable BRAM writes");

    dut->prtc_bk_addr = 0x77;
    dut->prtc_bk_data = 0xA9;
    dut->prtc_bk_wr   = 1;
    tick();
    dut->prtc_bk_wr   = 0;
    tick(); tick();
    CHECK(dut->prtc_bk_q == 0xA9 && ext_bram_rd(0x77) == 0xA9, "SD NVRAM bk_wr -> PRAM readback mismatch");

    std::printf("  PASS: PRTC 0-M10K MLAB PRAM/bk_q, $1x/$9x clock alias, $35 write-protect, $C033[7] R/W & $C034[5:4] CE/reserved accuracy\n");
}

// ============================================================================
// 3. Gameport NE558 Paddle Timer Tests
// ============================================================================
static void test_paddle_timer() {
    dut->pdl_value = 10; // 10 * 158 = 1580 ticks
    dut->pdl_trigger = 1;
    tick();
    dut->pdl_trigger = 0;
    CHECK(dut->pdl_expired == 0, "Paddle timer should be active after trigger");

    for (int i = 0; i < 1000; i++) tick();
    CHECK(dut->pdl_expired == 0, "Paddle timer expired too early");
    dut->pdl_value = 200;
    dut->pdl_trigger = 1;
    tick();
    dut->pdl_trigger = 0;
    dut->pdl_value = 10;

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
    dut->prtc_cen = 0;
    dut->prtc_addr = 0;
    dut->prtc_rw = 1;
    dut->prtc_din = 0;
    dut->prtc_strobe = 0;
    dut->prtc_timestamp = 0;
    dut->prtc_bk_addr = 0;
    dut->prtc_bk_wr = 0;
    dut->prtc_bk_data = 0;
    dut->pdl_trigger = 0;
    dut->pdl_value = 0;
    dut->pdl_ticks = 0;

    std::printf("Running standalone ADB, PRTC & Gameport unit tests...\n");
    test_adb();
    test_prtc();
    test_paddle_timer();

    delete dut;
    if (failures == 0) {
        std::printf("periph_tb: ALL TESTS PASSED (0 failures)\n");
        return 0;
    }
    std::fprintf(stderr, "periph_tb: %d FAILURE(S)\n", failures);
    return 1;
}
