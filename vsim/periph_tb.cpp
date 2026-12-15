// Standalone Peripherals & Floppy Write-Safety Hardware Accuracy Testbench
// Verifies Phase 1D fixes:
//   1. ADB: Numeric keypad IIe ASCII + $C025[4] keypad flag, ROM1 ($AAEA) vs ROM3 ($6330)
//      checksum, mouse delta accumulation + clamping, $C027 mouse_int/kbd_int -> adb.irq,
//      and held modifier preservation across warm/keyboard resets.
//   2. Gameport NE558 paddle_timer: timing accuracy & non-retriggerable monostable guard.
//   3. Z8530 SCC: RR2 Status-Affects-Vector (WR9[4]=0 Status Low [3:1] vs WR9[4]=1 Status High
//      bit-reversed [6:4]), 5/6/7/8-bit + parity + 2-stop-bit UART framing, RR1 error latches.
//   4. WOZ Floppy Controller: WOZ1 256-byte unaligned track writeback without corrupting
//      header/TMAP/footer/neighbor tracks, img_readonly write guard, and WOZ v3 FLUX write guard.

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <vector>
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

static std::vector<uint8_t> sd_disk;

static void tick() {
    dut->pdl_ticks = sim_ticks;
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
    sim_ticks++;
}

// Service any pending SD block read/write from dut_woz against in-memory sd_disk
static void step_with_sd() {
    if ((dut->woz_sd_rd || dut->woz_sd_wr) && !dut->woz_sd_ack) {
        bool is_wr = dut->woz_sd_wr != 0;
        uint32_t lba = dut->woz_sd_lba;
        // Let request_issued latch for 2 clocks before sd_ack rises (matches hps_io / sim_blkdevice)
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
                // Allow registered save_bram_addr -> track_ram -> sd_buff_din_reg to settle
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

// --- SCC bus helpers ---
static void scc_wr(bool ch_a, bool is_data, uint8_t val) {
    dut->scc_rs = (is_data ? 2 : 0) | (ch_a ? 1 : 0);
    dut->scc_wdata = val;
    dut->scc_we = 1;
    dut->scc_cs = 1;
    tick();
    dut->scc_cs = 0;
    dut->scc_we = 0;
    tick();
}

static uint8_t scc_rd(bool ch_a, bool is_data) {
    dut->scc_rs = (is_data ? 2 : 0) | (ch_a ? 1 : 0);
    dut->scc_we = 0;
    dut->scc_cs = 1;
    dut->eval();
    uint8_t v = dut->scc_rdata;
    tick();
    dut->scc_cs = 0;
    tick();
    return v;
}

static void scc_wr_reg(bool ch_a, uint8_t reg, uint8_t val) {
    if (reg != 0) scc_wr(ch_a, false, (reg >= 8) ? (0x08 | (reg & 7)) : reg);
    scc_wr(ch_a, false, val);
}

static uint8_t scc_rd_reg(bool ch_a, uint8_t reg) {
    if (reg != 0) scc_wr(ch_a, false, (reg >= 8) ? (0x08 | (reg & 7)) : reg);
    return scc_rd(ch_a, false);
}

// ============================================================================
// 1. ADB Tests
// ============================================================================
static void test_adb() {
    // Power-on cold reset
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

    // Hold Shift while pressing KP '5' (PS/2 0x073 -> ADB 0x57 -> ASCII '5', unaffected by Shift!)
    send_ps2_key(0x012, true);  // Left Shift down
    send_ps2_key(0x073, true);  // KP 5 down
    CHECK(dut->adb_irq == 1, "kbd_int should assert adb_irq on KP 5 press");
    uint8_t c000 = adb_rd(0x00);
    uint8_t c025 = adb_rd(0x25);
    CHECK(c000 == (0x80 | '5'), "KP 5 with Shift produced $C000=%02X (exp B5 '5')", c000);
    CHECK((c025 & 0x11) == 0x11, "$C025 should have bit4 (keypad) and bit0 (shift) set, got %02X", c025);
    adb_rd(0x10); // Clear strobe -> should also clear valid_kbd & adb_irq!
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
    send_ps2_mouse(+20, -5,  true);   // Accumulates: dx = +45 (0x2D), dy_iigs = -(15-5) = -10 (0x76), btn=1 (bit7=0)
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
    send_ps2_key(0x078, false); // Release F11 while reset is active!
    CHECK(dut->adb_reset_key == 0, "F11 release during reset must deassert reset_key_pressed");
    dut->reset = 0;
    tick(); tick();
    CHECK(dut->adb_open_apple == 1 && dut->adb_closed_apple == 1,
          "Held Open-Apple / Closed-Apple must survive warm reset for ROM Self-Test!");
    send_ps2_key(0x014, false);
    send_ps2_key(0x011, false);
    send_ps2_key(0x11F, false);

    // (e) Project 4A: 2nd mouse button (~btn1 in X[7] of $C024 and TALK Mouse R0 LSB[7])
    send_ps2_mouse(+12, -7, false, true); // btn0=up, btn1=down!
    mx = adb_rd(0x24); // X: bit7 = ~btn1 = 0, dx = +12 (0x0C)
    my = adb_rd(0x24); // Y: bit7 = ~btn0 = 1, dy_iigs = +7 (0x87)
    CHECK(mx == 0x0C, "2nd mouse button down: $C024 X=%02X (exp 0C)", mx);
    CHECK(my == 0x87, "2nd mouse button down (btn0 up): $C024 Y=%02X (exp 87)", my);
    // Idle $C024 read after valid_mouse_data cleared retains live ~btn1 / ~btn0 bits
    CHECK(adb_rd(0x24) == 0x00 && adb_rd(0x24) == 0x80, "Idle $C024 button1/button0 state mismatch");
    send_ps2_mouse(0, 0, false, false);
    (void)adb_rd(0x24); (void)adb_rd(0x24);

    // (f) Project 4A: Ctrl+OpenApple+Esc Desk Manager ($C026=0x20, NO ESC leak into $C000!)
    //     + $C027[4] (data_int) gating on ALL $C026 data/SRQ/DeskMgr/Flush interrupts!
    adb_wr(0x27, 0x00); // data_int = 0!
    send_ps2_key(0x014, true); // Ctrl down
    send_ps2_key(0x011, true); // Command (Open-Apple) down
    send_ps2_key(0x076, true); // Esc down -> Desk Manager!
    CHECK((adb_rd(0x00) & 0x80) == 0x00, "Ctrl+OA+Esc leaked ESC into $C000 (%02X)!", adb_rd(0x00));
    CHECK((adb_rd(0x27) & 0x20) == 0x20, "Ctrl+OA+Esc must set $C027[5] DATA_VALID");
    CHECK(dut->adb_irq == 0, "DeskMgr must NOT assert adb_irq when $C027[4] data_int == 0!");
    adb_wr(0x27, 0x10); // Enable data_int ($C027[4] = 1)
    CHECK(dut->adb_irq == 1, "DeskMgr must assert adb_irq when $C027[4] data_int == 1");
    CHECK(adb_rd(0x26) == 0x20, "Ctrl+OA+Esc $C026 status=%02X (exp 20)", adb_rd(0x26));
    CHECK(dut->adb_irq == 0, "DeskMgr adb_irq must clear after $C026 read");
    send_ps2_key(0x076, false);

    // (g) Project 4A: Ctrl+OpenApple+Delete Flush Buffer ($C026=0x10, flushes queued $C000 FIFO!)
    send_ps2_key(0x014, false);
    send_ps2_key(0x011, false);
    send_ps2_key(0x01C, true); send_ps2_key(0x01C, false); // Type 'a' into $C000 FIFO
    CHECK((adb_rd(0x00) & 0x80) == 0x80, "'a' should set $C000 strobe before flush combo");
    send_ps2_key(0x014, true);  // Ctrl down
    send_ps2_key(0x011, true);  // Command down
    send_ps2_key(0x066, true);  // Delete (Backspace $33) down -> Flush Buffer!
    CHECK((adb_rd(0x00) & 0x80) == 0x00, "Ctrl+OA+Delete must immediately flush $C000 strobe!");
    CHECK(dut->adb_irq == 1, "Ctrl+OA+Delete must assert adb_irq when data_int == 1");
    CHECK(adb_rd(0x26) == 0x10, "Ctrl+OA+Delete $C026 status=%02X (exp 10)", adb_rd(0x26));
    CHECK(dut->adb_irq == 0, "Flush Buffer adb_irq must clear after $C026 read");
    send_ps2_key(0x066, false);
    send_ps2_key(0x014, false);
    send_ps2_key(0x011, false);

    // (h) Project 4A: Explicit ADB Commands — LISTEN ($80-$BF), TALK R1/R2/R3 ($D0-$FF),
    //     SRQ Enable/Disable/Flush ($50-$7F), kbd_srq_irq $C027[4] gating, DATA preemption, and $10 resetSys
    //   1) TALK Kbd R2 ($E2): active-low modifiers
    send_ps2_key(0x012, true); // Shift down (bit 3 -> 0)
    send_ps2_key(0x011, true); // Command down (bit 1 -> 0)
    adb_wr(0x26, 0xE2);        // TALK Kbd (addr 2) Register 2
    CHECK(adb_rd(0x26) == 0x81, "TALK Kbd R2 header expected 81 (2 bytes)");
    uint8_t r2_lo = adb_rd(0x26);
    uint8_t r2_hi = adb_rd(0x26);
    CHECK((r2_hi & 0x0A) == 0x00 && (r2_hi & 0x15) == 0x15,
          "TALK Kbd R2 modifier MSB=%02X (Shift+Cmd should be 0, Ctrl+Opt 1) lo=%02X", r2_hi, r2_lo);
    send_ps2_key(0x012, false);
    send_ps2_key(0x011, false);

    //   2) TALK Kbd R1 ($D2): empty 0-byte response ($80) without desyncing command stream!
    adb_wr(0x26, 0xD2);
    CHECK(adb_rd(0x26) == 0x80, "TALK Kbd R1 expected empty $80 response");

    //   3) LISTEN Kbd R3 ($B2): relocate keyboard from addr 2 -> addr 8 & handler $03, then TALK $F8!
    adb_wr(0x26, 0xB2); // LISTEN dev 2 R3 (+2 bytes: MSB={00,srq=1,0,addr=8}=0x28, LSB=handler 0x03)
    adb_wr(0x26, 0x28);
    adb_wr(0x26, 0x03);
    tick(); tick(); tick();
    // Old address 2 must now return $80 (absent), new address 8 ($F8) returns $81 + LSB=$03, MSB=$28!
    adb_wr(0x26, 0xF2);
    CHECK(adb_rd(0x26) == 0x80, "Old kbd addr 2 should report absent ($80) after LISTEN R3 move");
    adb_wr(0x26, 0xF8);
    CHECK(adb_rd(0x26) == 0x81, "Moved kbd addr 8 TALK R3 expected $81");
    uint8_t r3_lo = adb_rd(0x26);
    uint8_t r3_hi = adb_rd(0x26);
    CHECK(r3_lo == 0x03 && r3_hi == 0x28, "Moved kbd R3 got %02X %02X (exp 03 28)", r3_lo, r3_hi);

    //   4) Disable SRQ ($78), Enable SRQ ($58), Flush ($68), and $C027[4] gating in autopoll-off mode
    adb_wr(0x26, 0x04); adb_wr(0x26, 0x01); tick(); tick(); // Set Modes bit 0 (kbd autopoll OFF)
    adb_wr(0x26, 0x78); // Disable SRQ on kbd (addr 8) -> NO spurious $80 response!
    CHECK((adb_rd(0x27) & 0x20) == 0x00, "$78 Disable SRQ must not set spurious response in $C027[5]");
    send_ps2_key(0x01C, true); // Press 'a' while SRQ disabled on kbd
    CHECK(dut->adb_irq == 0, "SRQ disabled ($78) must prevent kbd_srq_pending");
    adb_wr(0x26, 0x68);        // Flush device 8 R0 buffer
    send_ps2_key(0x01C, false);
    adb_wr(0x26, 0x68);
    adb_wr(0x26, 0x58);        // Enable SRQ on device 8!
    adb_wr(0x27, 0x00);        // Disable $C027[4] data_int!
    send_ps2_key(0x01C, true); // Press 'a' -> kbd_srq_pending=1, but data_int=0!
    CHECK((adb_rd(0x27) & 0x20) == 0x20 && dut->adb_irq == 0,
          "kbd_srq_pending must set $C027[5] but NOT assert adb_irq while $C027[4]==0!");
    adb_wr(0x27, 0x10);        // Enable $C027[4] data_int -> IRQ asserts immediately!
    CHECK(dut->adb_irq == 1, "Enabling $C027[4] with pending SRQ must assert adb_irq");
    adb_wr(0x26, 0xC8);        // TALK R0 on moved kbd addr 8!
    CHECK(adb_rd(0x26) == 0x81, "TALK R0 on addr 8 expected $81");
    (void)adb_rd(0x26);
    CHECK(adb_rd(0x26) == 0x00, "TALK R0 keycode for 'a' expected 0x00");
    send_ps2_key(0x01C, false);
    adb_wr(0x26, 0x40);        // $40 Reset ADB bus -> restores kbd to addr 2, mouse to addr 3!

    //   5) DATA-state command preemption: start 4-byte $0B Read Config, read only 1 byte, preempt with $0D Version!
    adb_wr(0x26, 0x0B);
    (void)adb_rd(0x26); // read only 1 of 4 bytes (still in DATA state!)
    adb_wr(0x26, 0x0D); // preempt mid-DATA with $0D Read Version!
    CHECK(adb_rd(0x26) == 0x06, "DATA-state preemption by $0D failed: got %02X (exp 06)", adb_rd(0x26));

    //   6) Command $10 (resetSys): pulses adb_sys_reset warm reset output!
    CHECK(dut->adb_sys_reset == 0, "adb_sys_reset should be 0 before $10");
    adb_wr(0x26, 0x10);
    CHECK(dut->adb_sys_reset == 1, "Command $10 (resetSys) failed to assert adb_sys_reset!");
    for (int i = 0; i < 40; i++) tick();
    CHECK(dut->adb_sys_reset == 0, "adb_sys_reset failed to self-clear after pulse");
    adb_wr(0x27, 0x00);

    std::printf("  PASS: ADB Project 4A (LISTEN/TALK R0-R3, SRQ/FLUSH, DATA preemption, $10 reset, 2nd btn, DeskMgr/Flush combos & $C027[4] gating)\n");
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
    // NE558 non-retriggerable monostable MUST ignore re-trigger while running!
    for (int i = 0; i < 1000; i++) tick();
    CHECK(dut->pdl_expired == 0, "Paddle timer expired too early");
    dut->pdl_value = 200;
    dut->pdl_trigger = 1;
    tick();
    dut->pdl_trigger = 0;
    dut->pdl_value = 10;

    // Should still expire ~580 ticks later (at total 1580), NOT 200*158 = 31600!
    for (int i = 0; i < 600; i++) tick();
    CHECK(dut->pdl_expired == 1, "NE558 monostable should not restart when re-triggered mid-pulse");
    std::printf("  PASS: Gameport NE558 paddle_timer timing & non-retriggerable monostable\n");
}

// ============================================================================
// 3. Z8530 SCC RR2 Vector Modification & 5-8 Bit Framing Tests
// ============================================================================
static void test_scc() {
    dut->reset = 1;
    dut->scc_ext_loop = 1; // Cross-wire Ch A TX <-> Ch B RX
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 8; i++) tick();

    // Hardware reset via WR9 = $C0
    scc_wr_reg(true, 9, 0xC0);
    scc_wr_reg(true, 2, 0x80); // Base vector = $80

    // (a) Idle RR2 check:
    //   Ch A RR2 = unmodified WR2 ($80)
    //   Ch B RR2 with WR9[4]=0 (Status Low):  no IRQ (011) in [3:1] -> $80 | (3 << 1) = $86
    //   Ch B RR2 with WR9[4]=1 (Status High): no IRQ (011) bit-reversed (110) in [6:4] -> $80 | (6 << 4) = $E0
    scc_wr_reg(true, 9, 0x08); // MIE=1, SH/SL=0 (Status Low)
    CHECK(scc_rd_reg(true,  2) == 0x80, "Ch A RR2 must equal WR2 ($80), got %02X", scc_rd_reg(true, 2));
    CHECK(scc_rd_reg(false, 2) == 0x86, "Ch B RR2 Status Low idle = %02X (exp 86)", scc_rd_reg(false, 2));

    scc_wr_reg(true, 9, 0x18); // MIE=1, SH/SL=1 (Status High)
    CHECK(scc_rd_reg(false, 2) == 0xE0, "Ch B RR2 Status High idle = %02X (exp E0)", scc_rd_reg(false, 2));

    // (b) 7-bit Even-Parity 2-Stop-Bit (7E2) cross-channel framing (Ch A TX -> Ch B RX)
    //   WR4 = $4F (x16 clock, 2 stop bits [3:2]=11, parity even [1]=1, parity enable [0]=1)
    //   WR3 = $41 (RX 7 bits [7:6]=01, RX enable [0]=1)
    //   WR5 = $2A (TX 7 bits [6:5]=01, TX enable [3]=1, RTS [1]=1)
    //   WR12 = $00, WR13 = $00, WR14 = $01 (BRG enable)
    scc_wr_reg(true,  4, 0x4F);
    scc_wr_reg(false, 4, 0x4F);
    scc_wr_reg(true,  12, 0x00); scc_wr_reg(true,  13, 0x00); scc_wr_reg(true,  14, 0x01);
    scc_wr_reg(false, 12, 0x00); scc_wr_reg(false, 13, 0x00); scc_wr_reg(false, 14, 0x01);
    scc_wr_reg(true,  3, 0x40);  scc_wr_reg(true,  5, 0x2A);
    scc_wr_reg(false, 3, 0x41);  scc_wr_reg(false, 5, 0x20);
    // Enable Ch A TX Int (WR1[1]=1) and Ch B RX Int on all chars (WR1[4:3]=10)
    scc_wr_reg(true,  1, 0x02);
    scc_wr_reg(false, 1, 0x10);
    // Allow rxuart initial RXU_RESET_IDLE line-idle qualification (~24k clocks) to finish
    for (int i = 0; i < 30000; i++) tick();

    // Send 0xD5 (bit 7 = 1 should be stripped by 7-bit TX -> 0x55 received on Ch B!)
    scc_wr(true, true, 0xD5);
    int waited = 0;
    while (((scc_rd_reg(false, 0) & 0x01) == 0 || (scc_rd_reg(true, 1) & 0x01) == 0) && waited < 40000) {
        tick();
        waited++;
    }
    CHECK((scc_rd_reg(false, 0) & 0x01) != 0, "7E2 cross-channel RX timeout");

    // Now BOTH Ch A TX IP (100) and Ch B RX IP (010) are pending!
    // Z8530 priority: Ch A TX (100) > Ch B RX (010)!
    //   In Status High (WR9=$18): 100 bit-reversed = 001 in [6:4] -> $80 | $10 = $90!
    CHECK(scc_rd_reg(false, 2) == 0x90, "Ch B RR2 Status High ChA-TX = %02X (exp 90)", scc_rd_reg(false, 2));
    //   Clear Ch A TX IP via WR0 cmd 5 (0x28), leaving Ch B RX IP (010):
    //   In Status Low (WR9=$08): 010 in [3:1] -> $80 | $04 = $84!
    scc_wr(true, false, 0x28);
    scc_wr_reg(true, 9, 0x08);
    CHECK(scc_rd_reg(false, 2) == 0x84, "Ch B RR2 Status Low ChB-RX = %02X (exp 84)", scc_rd_reg(false, 2));

    uint8_t rr1_b = scc_rd_reg(false, 1);
    uint8_t rx_ch = scc_rd(false, true);
    CHECK((rr1_b & 0x50) == 0x00, "7E2 parity/framing error should be 0, RR1=%02X", rr1_b);
    CHECK(rx_ch == 0x55, "7E2 received byte = %02X (exp 55 with bit7 stripped)", rx_ch);

    // (c) Verify parity error latch in RR1 when Ch A transmits Odd parity into Ch B Even parity
    scc_wr_reg(true, 4, 0x4D); // Ch A = Odd parity, Ch B = Even parity ($4F)
    for (int i = 0; i < 64; i++) tick();
    scc_wr(true, true, 0x55);
    waited = 0;
    while ((scc_rd_reg(false, 0) & 0x01) == 0 && waited < 40000) { tick(); waited++; }
    rr1_b = scc_rd_reg(false, 1);
    (void)scc_rd(false, true);
    CHECK((rr1_b & 0x10) == 0x10, "Mismatched parity must set RR1[4] Parity Error (got %02X)", rr1_b);
    // WR0 Error Reset (0x30) clears RR1[4]
    scc_wr(false, false, 0x30);
    CHECK((scc_rd_reg(false, 1) & 0x10) == 0x00, "WR0 Error Reset must clear RR1[4]");

    std::printf("  PASS: Z8530 SCC RR2 Status High/Low bit-reversal, 7E2 framing & RR1 parity latch\n");
}

// ============================================================================
// 4. WOZ1 Unaligned Writeback + Read-Only + FLUX Write-Guard Tests
// ============================================================================
static void build_woz1_image() {
    // Standard WOZ1 layout:
    //   0..11:    "WOZ1" + FF 0A 0D 0A + CRC32
    //   12..79:   "INFO" chunk (size 60): ver=1, disk_type=1 (5.25"), wp=0
    //   80..247:  "TMAP" chunk (size 160): TMAP[0]=0, TMAP[4]=1, rest=0xFF
    //   248..255: "TRKS" chunk header (size = 2 * 6656 = 13312)
    //   256..6911:  Track 0 (6648 data bytes + 8-byte footer: bytes_used=6646, bit_count=51200)
    //   6912..13567: Track 1 (6648 data bytes + 8-byte footer)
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
    sd_disk[88 + 0] = 0; // quarter-track 0 -> TRKS 0
    sd_disk[88 + 4] = 1; // quarter-track 4 -> TRKS 1

    std::memcpy(&sd_disk[248], "TRKS", 4); put_u32(&sd_disk[252], 2 * 6656);
    for (int t = 0; t < 2; t++) {
        uint32_t base = 256 + t * 6656;
        for (int i = 0; i < 6648; i++) sd_disk[base + i] = uint8_t((t ? 0xB0 : 0x40) ^ (i & 0x3F));
        // WOZ1 footer bytes 6646..6655: bytes_used @ 6646, bit_count @ 6648
        sd_disk[base + 6646] = 0xF6; sd_disk[base + 6647] = 0x19; // 6646
        sd_disk[base + 6648] = 0x00; sd_disk[base + 6649] = 0xC8; // 51200 bits
        sd_disk[base + 6650] = 0xFF; sd_disk[base + 6651] = 0xFF;
        sd_disk[base + 6652] = 0xAA; sd_disk[base + 6653] = 0x55;
        sd_disk[base + 6654] = 0xCC; sd_disk[base + 6655] = 0x33;
    }
}

static void build_woz3_flux_image(uint32_t flux_bytes = 500) {
    // WOZ2/v3 image with a FLUX chunk mapping track 0 -> TRKS entry 0 (at block 3)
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
    sd_disk[22] = 0;  // header wp = 0 (FLUX guard itself must protect it!)
    sd_disk[20 + 46] = 3; sd_disk[20 + 47] = 0; // flux_block = 3

    std::memcpy(&sd_disk[80], "TMAP", 4); put_u32(&sd_disk[84], 160);
    std::memset(&sd_disk[88], 0xFF, 160);

    // TRKS chunk: 1280-byte table + flux_blocks * 512 bytes data
    std::memcpy(&sd_disk[248], "TRKS", 4); put_u32(&sd_disk[252], 1280u + uint32_t(flux_blocks) * 512u);
    sd_disk[256 + 0] = 3; sd_disk[256 + 1] = 0;
    sd_disk[256 + 2] = flux_blocks & 0xFF; sd_disk[256 + 3] = (flux_blocks >> 8) & 0xFF;
    put_u32(&sd_disk[256 + 4], flux_bytes);
    for (uint32_t i = 0; i < uint32_t(flux_blocks) * 512u; i++) {
        // Unique per-chunk & per-offset pattern so every 8KB chunk (0..4) is distinguishable!
        sd_disk[1536u + i] = uint8_t(((i >> 13) * 37u) ^ (i & 0xFFu) ^ ((i >> 8) * 11u));
    }

    std::memcpy(&sd_disk[flux_chunk_off], "FLUX", 4); put_u32(&sd_disk[flux_chunk_off + 4], 160);
    std::memset(&sd_disk[flux_chunk_off + 8], 0xFF, 160);
    sd_disk[flux_chunk_off + 8 + 0] = 0; // Track 0 uses FLUX entry 0!
}

static void test_woz_safety() {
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

    // Mount writable WOZ1
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    int guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1, "WOZ1 track 0 failed to become ready");
    CHECK(dut->woz_bit_count == 51200, "WOZ1 bit_count=%u (exp 51200)", dut->woz_bit_count);
    CHECK(dut->woz_wp == 0, "Writable WOZ1 should have wp=0");

    // Verify byte 0 and byte 6647 of Track 0 read from BRAM[0] and BRAM[6647]
    dut->woz_bit_addr = 0; tick(); tick();
    CHECK(dut->woz_bit_data == orig_disk[256 + 0], "WOZ1 byte 0 mismatch: %02X", dut->woz_bit_data);

    // Write 3 bytes into Track 0 (at track offsets 0, 100, and 6647)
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

    // Trigger motor-off flush and wait for S_SAVE_TRACK to finish
    dut->woz_active = 0;
    step_with_sd(); step_with_sd();
    guard = 0;
    while (dut->woz_busy && guard < 200000) { step_with_sd(); guard++; }
    CHECK(!dut->woz_busy, "WOZ1 motor-off save timed out");

    // Verify EVERY SINGLE BYTE of sd_disk!
    int corrupt = 0;
    for (size_t i = 0; i < sd_disk.size(); i++) {
        uint8_t exp = orig_disk[i];
        if (i == 256 + 0)         exp = 0xDE;
        else if (i == 256 + 100)  exp = 0xAD;
        else if (i == 256 + 6647) exp = 0xBE;
        if (sd_disk[i] != exp) {
            if (corrupt < 5) {
                std::fprintf(stderr, "  WOZ1 disk[%zu] got=%02X exp=%02X\n", i, sd_disk[i], exp);
            }
            corrupt++;
        }
    }
    CHECK(corrupt == 0, "WOZ1 writeback corrupted %d bytes (header/footer/Track1 check)!", corrupt);

    // (b) Remount with img_readonly = 1: verify wp == 1 and writes are blocked!
    dut->woz_img_mounted = 0;
    step_with_sd(); step_with_sd();
    orig_disk = sd_disk;
    dut->woz_img_readonly = 1;
    dut->woz_img_mounted = 1;
    // Flip woz_img_readonly back to 0 a few clocks later (simulating another MiSTer slot mount!)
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

    // (c) Mount WOZ v3 FLUX image (writable header, FLUX track 0): verify is_flux=1, wp=1, writes blocked!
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

    // (d) >16KB (35,000-byte = 5-chunk, even chunk 4 -> chunk 0 wrap!) FLUX 2x8KB Ping-Pong Streaming!
    dut->woz_img_mounted = 0;
    step_with_sd(); step_with_sd();
    const uint32_t kBigFlux = 35000; // Chunks 0, 1, 2, 3, and partial even chunk 4 (32768..34999)
    build_woz3_flux_image(kBigFlux);
    dut->woz_img_size = sd_disk.size();
    dut->woz_bit_addr = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 400000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1 && dut->woz_is_flux == 1, "Big 35KB FLUX track failed initial load");

    // Stream two full revolutions (2 * 35,000 bytes), giving SD 20 clocks per byte (~1.4us, 3x faster than 4us real flux!)
    int stream_mismatches = 0;
    for (int rev = 0; rev < 2; rev++) {
        for (uint32_t pos = 0; pos < kBigFlux; pos++) {
            dut->woz_bit_addr = uint16_t(pos);
            // Allow 1 BRAM cycle + background SD chunk prefetch service
            for (int c = 0; c < 12; c++) step_with_sd();
            uint8_t got = dut->woz_bit_data;
            uint8_t exp = sd_disk[1536u + pos];
            if (got != exp) {
                if (stream_mismatches < 5) {
                    std::fprintf(stderr, "  FLUX stream rev=%d pos=%u (chunk=%u) got=%02X exp=%02X\n",
                                 rev, pos, pos >> 13, got, exp);
                }
                stream_mismatches++;
            }
        }
    }
    CHECK(stream_mismatches == 0, "35KB FLUX 2x8KB ping-pong streaming had %d byte mismatches across 2 revolutions!", stream_mismatches);

    std::printf("  PASS: WOZ1 256B-offset save, img_readonly, FLUX write guard & 35KB 2x8KB FLUX ping-pong streaming\n");
}

// ============================================================================
// 5. PRTC (Apple 343-0042-B) Real-Time Clock & Battery RAM Accuracy Tests
// ============================================================================
static void test_prtc() {
    dut->reset = 1;
    dut->prtc_timestamp = 0x12345678ULL;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 8; i++) tick();

    // Helper matching Apple IIgs ROM $FF:BAA3..BABF serial transaction protocol
    auto rtc_shift = [](uint8_t data_in, bool is_read, bool keep_ce = true) -> uint8_t {
        if (!is_read) prtc_wr(0, data_in); // $C033
        uint8_t ctl = 0x80 | (is_read ? 0x40 : 0x00) | (keep_ce ? 0x20 : 0x00) | 0x06;
        prtc_wr(1, ctl);                   // $C034
        return prtc_rd(0);                 // $C033
    };
    auto rtc_end = []() {
        prtc_wr(1, 0x06); // Clear bit 5 (~CE) to end transaction
    };

    // (a) $C033[7:0] direct R/W validation & $C034 reserved bit 4 forced to 0 (MAME #15626)
    prtc_wr(0, 0x85);
    CHECK(prtc_rd(0) == 0x85, "$C033 bit-7 R/W failed: got %02X (exp 85)", prtc_rd(0));
    prtc_wr(0, 0x7A);
    CHECK(prtc_rd(0) == 0x7A, "$C033 R/W failed: got %02X (exp 7A)", prtc_rd(0));
    prtc_wr(1, 0x7F); // bit 7=0 (no shift), bit 6=1, bit 5=1, bit 4=1 (reserved->0!), border=0xF
    CHECK(prtc_rd(1) == 0x6F, "$C034 reserved bit 4 must read 0: got %02X (exp 6F)", prtc_rd(1));
    rtc_end();

    // (b) 32-bit Seconds counter read/write via BOTH $0x/$8x AND $1x/$9x alias!
    const uint32_t expected_init = 0x12345678u + 2082844800u;
    for (int b = 0; b < 4; b++) {
        rtc_shift(uint8_t(0x81 | (b << 2)), false); // Standard $81/$85/$89/$8D
        uint8_t v0 = rtc_shift(0x00, true);
        rtc_end();
        rtc_shift(uint8_t(0x91 | (b << 2)), false); // Alias $91/$95/$99/$9D (bit 4 = 1!)
        uint8_t v1 = rtc_shift(0x00, true);
        rtc_end();
        uint8_t exp_b = (expected_init >> (b * 8)) & 0xFF;
        CHECK(v0 == exp_b && v1 == exp_b, "Seconds byte %d mismatch: $8x=%02X $9x=%02X exp=%02X", b, v0, v1, exp_b);
    }

    // Write new 32-bit seconds via $1x alias ($11/$15/$19/$1D) and read back via $8x!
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
    rtc_shift(0x38, false); // Start Extended BRAM write (enters WAIT)
    rtc_end();              // Deassert bit 5 (~CE) mid-transaction -> MUST abort back to IDLE!
    rtc_shift(0x91, false); // Now issue normal clock byte 0 read
    CHECK(rtc_shift(0x00, true) == 0xEF, "Mid-transaction $C034[5]=0 abort failed to return PRTC to IDLE!");
    rtc_end();

    // (d) $35 Write-Protect Register: locks Extended BRAM, Standard BRAM, and Seconds writes; unlocks cleanly!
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

    // Enable write-protect ($35 <- $80)
    rtc_shift(0x35, false);
    rtc_shift(0x80, false);
    rtc_end();

    // Attempt writes to Extended BRAM[0x42], Standard BRAM[0x03] ($4C), and Seconds[0] ($01) -> ALL must be blocked!
    uint8_t orig_bram03 = ext_bram_rd(0x03);
    ext_bram_wr(0x42, 0xA5);
    rtc_shift(0x4C, false); rtc_shift(orig_bram03 ^ 0xFF, false); rtc_end();
    rtc_shift(0x01, false); rtc_shift(0x00, false); rtc_end();

    CHECK(ext_bram_rd(0x42) == 0x5A, "Write-protect ($35=$80) failed to protect Extended BRAM!");
    CHECK(ext_bram_rd(0x03) == orig_bram03, "Write-protect ($35=$80) failed to protect Standard BRAM!");
    rtc_shift(0x81, false);
    CHECK(rtc_shift(0x00, true) == 0xEF, "Write-protect ($35=$80) failed to protect Seconds counter!");
    rtc_end();

    // Unlock write-protect ($35 <- $00) -> writes work again!
    rtc_shift(0x35, false);
    rtc_shift(0x00, false);
    rtc_end();
    ext_bram_wr(0x42, 0xC3);
    CHECK(ext_bram_rd(0x42) == 0xC3, "Unlocking write-protect ($35=$00) failed to re-enable BRAM writes!");

    std::printf("  PASS: PRTC $1x/$9x clock alias, $35 write-protect, $C033[7] R/W & $C034[5:4] CE/reserved accuracy\n");
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vperiph_top;
    dut->reset = 1;
    dut->cold_reset = 1;
    dut->rom_select = 0;
    dut->adb_cen = 0; dut->adb_addr = 0; dut->adb_rw = 1; dut->adb_din = 0; dut->adb_strobe = 0;
    dut->ps2_key = 0; dut->ps2_mouse = 0; dut->selftest_override = 0;
    dut->pdl_trigger = 0; dut->pdl_value = 128; dut->pdl_ticks = 0;
    dut->scc_cs = 0; dut->scc_we = 0; dut->scc_rs = 0; dut->scc_wdata = 0; dut->scc_ext_loop = 0;
    dut->woz_sd_ack = 0; dut->woz_sd_buff_addr = 0; dut->woz_sd_buff_blk = 0;
    dut->woz_sd_buff_dout = 0; dut->woz_sd_buff_wr = 0;
    dut->woz_img_mounted = 0; dut->woz_img_readonly = 0; dut->woz_img_size = 0;
    dut->woz_track_id = 0; dut->woz_active = 0; dut->woz_bit_addr = 0;
    dut->woz_bit_data_in = 0; dut->woz_bit_we = 0; dut->woz_bit_wr_addr = 0;
    dut->prtc_cen = 0; dut->prtc_addr = 0; dut->prtc_rw = 1;
    dut->prtc_din = 0; dut->prtc_strobe = 0; dut->prtc_timestamp = 0;

    std::printf("=== Running Peripherals, ADB, PRTC & Floppy Safety Unit Tests ===\n");
    test_adb();
    test_prtc();
    test_paddle_timer();
    test_scc();
    test_woz_safety();

    delete dut;
    if (failures == 0) {
        std::printf("ALL PHASE 1D PERIPHERAL & FLOPPY TESTS PASSED!\n");
        return 0;
    } else {
        std::fprintf(stderr, "%d PHASE 1D TEST FAILURES!\n", failures);
        return 1;
    }
}
