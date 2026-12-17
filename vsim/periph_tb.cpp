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
static uint64_t sim_ticks = 0;

#define CHECK(cond, fmt, ...) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        failures++; \
    } \
} while (0)

static std::vector<uint8_t> sd_disk;
static std::vector<uint8_t> sd_disk35;

static uint32_t calc_ieee_crc32(const uint8_t* data, size_t len) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        c ^= data[i];
        for (int b = 0; b < 8; b++)
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
    }
    return ~c;
}

static void tick() {
    dut->pdl_ticks = sim_ticks;
    dut->iwm_clk_7m_en = (sim_ticks & 1ULL) ? 1 : 0;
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
    } else if ((dut->woz35_sd_rd || dut->woz35_sd_wr) && !dut->woz35_sd_ack) {
        bool is_wr = dut->woz35_sd_wr != 0;
        uint32_t lba = dut->woz35_sd_lba;
        tick();
        tick();
        dut->woz35_sd_ack = 1;
        tick();
        for (int b = 0; b < 512; b++) {
            uint32_t off = lba * 512u + uint32_t(b);
            dut->woz35_sd_buff_blk = 0;
            dut->woz35_sd_buff_addr = b;
            if (!is_wr) {
                dut->woz35_sd_buff_dout = (off < sd_disk35.size()) ? sd_disk35[off] : 0;
                dut->woz35_sd_buff_wr = 1;
                tick();
                dut->woz35_sd_buff_wr = 0;
            } else {
                tick();
                tick();
                if (off < sd_disk35.size()) sd_disk35[off] = dut->woz35_sd_buff_din;
            }
        }
        dut->woz35_sd_ack = 0;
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
    tick();
}

static bool ps2_ms_tgl = false;
static void send_ps2_mouse(int16_t dx, int16_t dy, bool btn0, bool btn1 = false) {
    ps2_ms_tgl = !ps2_ms_tgl;
    uint32_t status = 0x08u
                    | (btn1 ? 2u : 0u)
                    | (btn0 ? 1u : 0u)
                    | ((dx < 0) ? 0x10u : 0u)
                    | ((dy < 0) ? 0x20u : 0u)
                    | ((dx > 255 || dx < -256) ? 0x40u : 0u)
                    | ((dy > 255 || dy < -256) ? 0x80u : 0u);
    uint32_t pkt = (ps2_ms_tgl ? (1u << 24) : 0u)
                 | ((uint32_t(uint16_t(dy)) & 0xFFu) << 16)
                 | ((uint32_t(uint16_t(dx)) & 0xFFu) << 8)
                 | status;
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

    // (i) Phase 1 M50740/M50741 & KeyGLU accuracy tests:
    //   1) GEOS mouse-autopoll-off ($04 $02) + Mouse SRQ ($53) + TALK Mouse R0 ($C3)
    adb_wr(0x26, 0x04); adb_wr(0x26, 0x02); tick(); tick(); // Disable mouse autopoll (bit 1)
    adb_wr(0x26, 0x53);                                     // Enable SRQ on Mouse (addr 3)
    adb_wr(0x27, 0x50);                                     // Enable mouse_int (bit 6) + data_int (bit 4)
    send_ps2_mouse(+14, -9, true, false);                   // dx=+14, dy_iigs=+9, btn0=down
    CHECK((adb_rd(0x27) & 0x80) == 0x00, "Mouse autopoll OFF must suppress $C027[7] valid_mouse_data!");
    CHECK((adb_rd(0x27) & 0x20) == 0x20 && dut->adb_irq == 1,
          "Mouse SRQ with autopoll OFF must assert $C027[5] and data_irq!");
    CHECK(adb_rd(0x26) == 0x08, "Mouse SRQ must report 0x08 in $C026 IDLE read!");
    adb_wr(0x26, 0xC3);                                     // TALK Mouse (addr 3) R0
    CHECK(adb_rd(0x26) == 0x81, "TALK Mouse R0 header expected $81");
    uint8_t mr0_lsb = adb_rd(0x26);                         // {~btn1=1, dx=+14} = 0x8E
    uint8_t mr0_msb = adb_rd(0x26);                         // {~btn0=0, dy=+9}  = 0x09
    CHECK(mr0_lsb == 0x8E && mr0_msb == 0x09,
          "TALK Mouse R0 got LSB=%02X MSB=%02X (exp 8E 09)", mr0_lsb, mr0_msb);
    CHECK(dut->adb_irq == 0 && (adb_rd(0x27) & 0x20) == 0x00,
          "TALK Mouse R0 must clear mouse_srq_pending and adb_irq!");
    send_ps2_mouse(0, 0, false, false);
    adb_wr(0x26, 0x63);                                     // Flush mouse R0
    adb_wr(0x26, 0x05); adb_wr(0x26, 0x02); tick(); tick(); // Re-enable mouse autopoll
    adb_wr(0x27, 0x00);

    //   2) Atomic mid-$C024 X/Y read race protection: PS/2 packet arriving BETWEEN X and Y reads!
    send_ps2_mouse(+10, +6, false);                         // Packet 1: dx=+10, dy_iigs=-6 (0x7A)
    uint8_t p1_x = adb_rd(0x24);                            // Read X of Packet 1 -> freezes Y=-6, zeros acc
    send_ps2_mouse(+7, -4, true);                           // Packet 2 mid-pair: dx=+7, dy_iigs=+4, btn0=1!
    uint8_t p1_y = adb_rd(0x24);                            // Read Y of Packet 1 -> must still be {1, -6} = 0xFA!
    CHECK(p1_x == (0x80 | 10) && p1_y == (0x80 | ((-6) & 0x7F)),
          "Mid-$C024 race corrupted Packet 1: X=%02X Y=%02X", p1_x, p1_y);
    CHECK((adb_rd(0x27) & 0x80) == 0x80,
          "Packet 2 arriving mid-$C024 pair must keep valid_mouse_data=1 for next poll!");
    uint8_t p2_x = adb_rd(0x24);
    uint8_t p2_y = adb_rd(0x24);
    CHECK(p2_x == (0x80 | 7) && p2_y == 4,
          "Packet 2 lost after mid-$C024 arrival: X=%02X Y=%02X (exp 87 04)", p2_x, p2_y);
    send_ps2_mouse(0, 0, false);
    (void)adb_rd(0x24); (void)adb_rd(0x24);

    //   3) Wolf3D / FTA keyboard-autopoll-off ($04 $01) isolation from $C000/$C010/$C027[3]
    adb_rd(0x10); // Ensure strobe & AKD clear
    adb_wr(0x26, 0x04); adb_wr(0x26, 0x01); tick(); tick(); // Disable kbd autopoll
    send_ps2_key(0x01C, true);                              // Press 'a'
    CHECK((adb_rd(0x00) & 0x80) == 0x00, "Kbd autopoll OFF leaked key strobe into $C000!");
    CHECK((adb_rd(0x10) & 0x80) == 0x00, "Kbd autopoll OFF leaked AKD into $C010!");
    CHECK((adb_rd(0x27) & 0x08) == 0x00, "Kbd autopoll OFF set $C027[3] valid_kbd!");
    adb_wr(0x26, 0xC2);                                     // Drain via TALK Kbd R0
    CHECK(adb_rd(0x26) == 0x81, "TALK Kbd R0 expected $81");
    (void)adb_rd(0x26); (void)adb_rd(0x26);
    send_ps2_key(0x01C, false);
    adb_wr(0x26, 0x62);
    adb_wr(0x26, 0x05); adb_wr(0x26, 0x01); tick(); tick(); // Re-enable kbd autopoll

    //   4) ROM 03 ($1000-$1FFF & $F000-$FFFF mirror) vs ROM 01 ($1000-$1FFF) READ_MEM ($09) + $08 WRITE_MEM ($00-$7F on ROM03)
    dut->rom_select = 0; // ROM 03 (M50741)
    CHECK(read_adb_mem(0x00, 0xF0) == 0xA2 && read_adb_mem(0x01, 0xF0) == 0x5F,
          "ROM03 READ_MEM $F000..$F001 mismatch (%02X %02X, exp A2 5F)",
          read_adb_mem(0x00, 0xF0), read_adb_mem(0x01, 0xF0));
    CHECK(read_adb_mem(0x00, 0x10) == 0xA2 && read_adb_mem(0x01, 0x10) == 0x5F,
          "ROM03 READ_MEM $1000..$1001 mirror (FF:6F27 Self-Test 09) mismatch");
    CHECK(read_adb_mem(0x00, 0x20) == 0x00, "ROM03 READ_MEM $2000 should be unmapped 0x00");
    adb_wr(0x26, 0x08); adb_wr(0x26, 0x74); adb_wr(0x26, 0x5A); tick(); tick(); tick();
    CHECK(read_adb_mem(0x74, 0x00) == 0x5A, "ROM03 WRITE_MEM $0074 (<$80) failed");

    dut->rom_select = 1; // ROM 01 (M50740)
    CHECK(read_adb_mem(0x00, 0x14) == 0xA2 && read_adb_mem(0x00, 0xF0) == 0x00,
          "ROM01 READ_MEM $1400/$F000 mismatch");
    dut->rom_select = 0;

    //   5) Live KeyUC modifier RAM ($0B on ROM01, $0C on ROM03, $E8 Open-Apple/Option, Menu key 9'h12F)
    //      + Independent L/R modifiers + $C025[5] update-modifier latch
    (void)adb_rd(0x25); // Clear any prior $C025[5] mod_latch
    send_ps2_key(0x012, true);  // Left Shift down -> sets $C025[5] mod_latch!
    uint8_t m1 = adb_rd(0x25);  // First read sees bit 5 = 1 (0x21), falling edge clears bit 5!
    uint8_t m2 = adb_rd(0x25);  // Second read sees bit 5 = 0 (0x01)!
    CHECK((m1 & 0x21) == 0x21 && (m2 & 0x21) == 0x01,
          "$C025[5] mod_latch failed: first=%02X second=%02X", m1, m2);
    send_ps2_key(0x059, true);  // Right Shift ALSO down
    send_ps2_key(0x011, true);  // Left Alt/Command (Open-Apple) down
    send_ps2_key(0x12F, true);  // Menu/App key (9'h12F -> Right Option / Closed-Apple) down!
    send_ps2_key(0x014, true);  // Left Ctrl down
    // ROM 03 $0C = {cmd=1, opt=1, 000, caps=0, ctrl=1, shift=1} = 0xC3; $E8 = 0x30
    CHECK(read_adb_mem(0x0C, 0x00) == 0xC3, "ROM03 live $0C modifiers=%02X (exp C3)", read_adb_mem(0x0C, 0x00));
    CHECK(read_adb_mem(0xE8, 0x00) == 0x30, "KeyUC live $E8 Apple/Option=%02X (exp 30)", read_adb_mem(0xE8, 0x00));
    // ROM 01 $0B = {cmd=01, opt=01, shift=10 (BOTH L+R!), caps=0, ctrl=1} = 0b01_01_10_0_1 = 0x59!
    dut->rom_select = 1;
    CHECK(read_adb_mem(0x0B, 0x00) == 0x59, "ROM01 live $0B 2-bit modifier counters=%02X (exp 59)", read_adb_mem(0x0B, 0x00));
    // Release Right Shift while Left Shift stays held -> shift_down must STAY 1 and ROM01 $0B shift_cnt -> 01 (0x55)!
    send_ps2_key(0x059, false);
    CHECK((adb_rd(0x25) & 0x01) == 0x01 && read_adb_mem(0x0B, 0x00) == 0x55,
          "Releasing Right Shift dropped Left Shift!");
    dut->rom_select = 0;
    send_ps2_key(0x012, false);
    send_ps2_key(0x011, false);
    send_ps2_key(0x12F, false);
    send_ps2_key(0x014, false);
    (void)adb_rd(0x25);

    //   6) ROM 03 cmd $14 50/60 Hz switch in $E2[3], $06/$0B 3-byte CONFIG, and $12/$20 & $13/$21
    CHECK(read_adb_mem(0xE2, 0x00) == 0x06, "Default $E2 expected 0x06 (60 Hz)");
    adb_wr(0x26, 0x14); adb_wr(0x26, 0x01); tick(); tick(); // Set 50 Hz ($E2[3]=1)
    CHECK(read_adb_mem(0xE2, 0x00) == 0x0E, "Cmd $14(1) expected $E2=0x0E (50 Hz), got %02X", read_adb_mem(0xE2, 0x00));
    adb_wr(0x26, 0x14); adb_wr(0x26, 0x00); tick(); tick(); // Clear to 60 Hz ($E2[3]=0)
    CHECK(read_adb_mem(0xE2, 0x00) == 0x06, "Cmd $14(0) expected $E2=0x06 (60 Hz)");

    // $06 SET CONFIG (3 bytes: addrs=0x32, {charset=2, layout=4}=0x24, repeat=0x34) -> $0B READ CONFIG (3 bytes!)
    adb_wr(0x26, 0x06); adb_wr(0x26, 0x32); adb_wr(0x26, 0x24); adb_wr(0x26, 0x34);
    tick(); tick(); tick();
    adb_wr(0x26, 0x0B);
    uint8_t cfg0 = adb_rd(0x26);
    uint8_t cfg1 = adb_rd(0x26);
    uint8_t cfg2 = adb_rd(0x26);
    CHECK(cfg0 == 0x32 && cfg1 == 0x24 && cfg2 == 0x34 && (adb_rd(0x27) & 0x20) == 0x00,
          "$0B READ CONFIG 3-byte order mismatch: %02X %02X %02X", cfg0, cfg1, cfg2);

    // $12/$20 and $13/$21 2-byte round-trips
    adb_wr(0x26, 0x12); adb_wr(0x26, 0x05); adb_wr(0x26, 0x67); tick(); tick();
    adb_wr(0x26, 0x20);
    CHECK(adb_rd(0x26) == 0x05 && adb_rd(0x26) == 0x67, "ROM03 $12->$20 round-trip failed");
    adb_wr(0x26, 0x13); adb_wr(0x26, 0xAB); adb_wr(0x26, 0xCD); tick(); tick();
    adb_wr(0x26, 0x21);
    CHECK(adb_rd(0x26) == 0xAB && adb_rd(0x26) == 0xCD, "ROM03 $13->$21 round-trip failed");

    //   7) FIFO-carried keypad_mod ($C025[4]) + $C001-$C00F keyboard data latch readback
    send_ps2_key(0x01C, true); send_ps2_key(0x01C, false); // Queue 'a' (non-keypad, head of FIFO)
    send_ps2_key(0x073, true); send_ps2_key(0x073, false); // Queue KP '5' (keypad, 2nd in FIFO!)
    CHECK(adb_rd(0x00) == (0x80 | 'a') && adb_rd(0x05) == (0x80 | 'a') && adb_rd(0x0F) == (0x80 | 'a'),
          "$C001-$C00F readback mismatch on queued 'a'");
    CHECK((adb_rd(0x25) & 0x10) == 0x00, "Queued KP '5' behind 'a' must NOT prematurely set $C025[4]!");
    adb_rd(0x10); // Pop 'a' -> advances FIFO to KP '5' and loads its keypad_mod=1!
    CHECK(adb_rd(0x03) == (0x80 | '5') && (adb_rd(0x25) & 0x10) == 0x10,
          "Popping KP '5' from FIFO must set $C025[4]=1 and read back on $C003!");
    adb_rd(0x10);

    //   8) Wave 3 Phase 1: 9-bit signed fast-swipe PS/2 mouse (+200 / -190) without reversal + remainder carry
    send_ps2_mouse(+200, -190, false); // dx = +200 (>127!), dy_ps2 = -190 -> dy_iigs = +190 (>127!)
    int sum_dx = 0, sum_dy = 0;
    for (int poll = 0; poll < 4; poll++) {
        CHECK((adb_rd(0x27) & 0x80) == 0x80, "Mouse remainder poll %d should keep $C027[7]=1", poll);
        int8_t rx = int8_t((adb_rd(0x24) & 0x7F) | ((dut->adb_dout_comb & 0x40) ? 0x80 : 0x00));
        // Re-read carefully via 7-bit signed decode
        uint8_t raw_y = adb_rd(0x24);
        int dy7 = (raw_y & 0x40) ? (int(raw_y & 0x7F) - 128) : int(raw_y & 0x7F);
        sum_dy += dy7;
        (void)rx;
    }
    CHECK((adb_rd(0x27) & 0x80) == 0x00, "Mouse $C027[7] should clear after 4th remainder poll");
    CHECK(sum_dy == +190, "Fast 9-bit Y swipe remainder sum=%d (exp +190)", sum_dy);

    // Repeat for X (+200) and negative X (-200)
    send_ps2_mouse(+200, 0, false);
    sum_dx = 0;
    for (int poll = 0; poll < 4; poll++) {
        uint8_t raw_x = adb_rd(0x24);
        (void)adb_rd(0x24);
        int dx7 = (raw_x & 0x40) ? (int(raw_x & 0x7F) - 128) : int(raw_x & 0x7F);
        CHECK(dx7 > 0, "Fast +200 X swipe reversed sign on poll %d (dx7=%d)!", poll, dx7);
        sum_dx += dx7;
    }
    CHECK(sum_dx == +200, "Fast +200 X swipe total=%d (exp +200)", sum_dx);

    send_ps2_mouse(-200, 0, false);
    sum_dx = 0;
    for (int poll = 0; poll < 4; poll++) {
        uint8_t raw_x = adb_rd(0x24);
        (void)adb_rd(0x24);
        int dx7 = (raw_x & 0x40) ? (int(raw_x & 0x7F) - 128) : int(raw_x & 0x7F);
        CHECK(dx7 < 0, "Fast -200 X swipe reversed sign on poll %d (dx7=%d)!", poll, dx7);
        sum_dx += dx7;
    }
    CHECK(sum_dx == -200, "Fast -200 X swipe total=%d (exp -200)", sum_dx);

    //   9) Wave 3 Phase 1: 16-entry kbd_r0_fifo 6-key rollover (12 make/break events) + dual L/R Shift SRQ gate
    adb_wr(0x26, 0x04); adb_wr(0x26, 0x01); tick(); tick(); // Disable kbd autopoll (Wolf3D/Rastan SRQ mode)
    adb_wr(0x26, 0x62); tick(); tick();                     // Flush kbd R0
    const uint16_t ps2_roll[6] = { 0x01C, 0x032, 0x021, 0x023, 0x024, 0x02B }; // A, B, C, D, E, F
    for (int k = 0; k < 6; k++) send_ps2_key(ps2_roll[k], true);
    for (int k = 0; k < 6; k++) send_ps2_key(ps2_roll[k], false);
    int makes_seen = 0, breaks_seen = 0;
    for (int p = 0; p < 6; p++) {
        adb_wr(0x26, 0xC2); tick(); tick(); // TALK Kbd R0 -> $81 header, ev1 (LSB), ev0 (MSB)
        uint8_t hdr = adb_rd(0x26);
        CHECK(hdr == 0x81, "Rollover TALK R0 poll %d expected $81 header, got %02X", p, hdr);
        uint8_t b_lsb = adb_rd(0x26);
        uint8_t b_msb = adb_rd(0x26);
        if (b_msb != 0xFF) { if (b_msb & 0x80) breaks_seen++; else makes_seen++; }
        if (b_lsb != 0xFF) { if (b_lsb & 0x80) breaks_seen++; else makes_seen++; }
    }
    CHECK(makes_seen == 6 && breaks_seen == 6,
          "6-key rollover dropped events! makes=%d breaks=%d (exp 6, 6)", makes_seen, breaks_seen);

    // Dual L+R Shift in raw-SRQ mode: L-Shift down, R-Shift down, L-Shift up (MUST NOT emit break!), R-Shift up (emits break)
    send_ps2_key(0x012, true);  // L-Shift down -> emits $38
    send_ps2_key(0x059, true);  // R-Shift down -> suppressed (Shift already down)
    send_ps2_key(0x012, false); // L-Shift up   -> suppressed (R-Shift still down!)
    adb_wr(0x26, 0xC2); tick(); tick();
    CHECK(adb_rd(0x26) == 0x81 && adb_rd(0x26) == 0xFF && adb_rd(0x26) == 0x38,
          "Dual L+R Shift emitted premature break while R-Shift was still held!");
    send_ps2_key(0x059, false); // R-Shift up   -> emits $B8!
    adb_wr(0x26, 0xC2); tick(); tick();
    CHECK(adb_rd(0x26) == 0x81 && adb_rd(0x26) == 0xFF && adb_rd(0x26) == 0xB8,
          "Releasing final Shift failed to emit $B8 break!");
    adb_wr(0x26, 0x05); adb_wr(0x26, 0x01); tick(); tick(); // Restore kbd autopoll
    adb_wr(0x26, 0x62); tick(); tick();                     // Flush kbd R0

    //  10) Simultaneous single-cycle push + pop collisions on kbd_fifo ($C010) and kbd_r0_fifo (TALK Kbd R0)
    //      Case 10a: Queue 'a', then on the exact Stage-2 commit tick of 'b', pop $C010 -> 'b' MUST load into K!
    send_ps2_key(0x01C, true);  // 'a' down -> kbd_fifo_count=1, K='a'|0x80
    send_ps2_key(0x01C, false); // 'a' up
    CHECK(adb_rd(0x00) == (0x80 | 'a'), "Pre-collision key 'a' missing: %02X", adb_rd(0x00));
    ps2_kbd_tgl = !ps2_kbd_tgl;
    dut->ps2_key = (ps2_kbd_tgl ? (1u << 10) : 0u) | (1u << 9) | 0x032u; // 'b' down
    tick(); // Stage 0 -> p1_valid=1
    tick(); // Stage 1 -> p2_valid=1 (commits on next posedge!)
    // Drive $C010 read on the EXACT same posedge that p2_valid pushes 'b' into kbd_fifo!
    dut->adb_addr = 0x10; dut->adb_rw = 1; dut->adb_strobe = 1; dut->adb_cen = 1;
    tick();
    dut->adb_cen = 0; dut->adb_strobe = 0;
    tick();
    CHECK(adb_rd(0x05) == (0x80 | 'b'),
          "Simultaneous $C010 pop + Stage-2 push dropped 'b' ($C005=%02X, exp E2)!", adb_rd(0x05));
    adb_rd(0x10);
    CHECK((adb_rd(0x00) & 0x80) == 0, "Strobe should clear after draining 'b'");
    send_ps2_key(0x032, false);

    //      Case 10b: Simultaneous TALK Kbd R0 ($C2) pop (count=2) + Stage-2 push ('c' down) -> 'c' MUST NOT be lost!
    adb_wr(0x26, 0x04); adb_wr(0x26, 0x01); tick(); tick(); // SRQ mode
    adb_wr(0x26, 0x62); tick(); tick();
    send_ps2_key(0x01C, true);  // ev0 = $00 ('a' down)
    send_ps2_key(0x01C, false); // ev1 = $80 ('a' up) -> kbd_r0_cnt == 2
    ps2_kbd_tgl = !ps2_kbd_tgl;
    dut->ps2_key = (ps2_kbd_tgl ? (1u << 10) : 0u) | (1u << 9) | 0x021u; // 'c' down ($08)
    tick(); // p1_valid=1
    tick(); // p2_valid=1 (commits r0_we_b=1 on next posedge!)
    // Issue TALK Kbd R0 ($C2) on the EXACT same posedge!
    dut->adb_addr = 0x26; dut->adb_din = 0xC2; dut->adb_rw = 0; dut->adb_strobe = 1; dut->adb_cen = 1;
    tick();
    dut->adb_cen = 0; dut->adb_strobe = 0; dut->adb_rw = 1;
    tick();
    CHECK(adb_rd(0x26) == 0x81 && adb_rd(0x26) == 0x80 && adb_rd(0x26) == 0x00,
          "Simultaneous TALK R0 first poll returned wrong 'a' pair!");
    // Next TALK Kbd R0 MUST still see 'c' down ($08)!
    adb_wr(0x26, 0xC2); tick(); tick();
    CHECK(adb_rd(0x26) == 0x81 && adb_rd(0x26) == 0xFF && adb_rd(0x26) == 0x08,
          "Simultaneous TALK R0 pop + Stage-2 push dropped 'c' make ($08)!");
    send_ps2_key(0x021, false);
    adb_wr(0x26, 0x62); tick(); tick();
    adb_wr(0x26, 0x05); adb_wr(0x26, 0x01); tick(); tick(); // Restore kbd autopoll

    std::printf("  PASS: ADB Phase 1 & Wave 3 (9-bit fast mouse + carry, 16-entry SRQ rollover FIFO, push/pop collision, ROM03 KeyUC)\n");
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

    // Verify EVERY SINGLE BYTE of sd_disk (including newly updated WOZ header CRC32 at bytes 8..11)!
    uint32_t exp_woz1_crc = calc_ieee_crc32(&sd_disk[12], sd_disk.size() - 12);
    int corrupt = 0;
    for (size_t i = 0; i < sd_disk.size(); i++) {
        uint8_t exp = orig_disk[i];
        if (i >= 8 && i <= 11)    exp = uint8_t((exp_woz1_crc >> ((i - 8) * 8)) & 0xFFu);
        else if (i == 256 + 0)    exp = 0xDE;
        else if (i == 256 + 100)  exp = 0xAD;
        else if (i == 256 + 6647) exp = 0xBE;
        if (sd_disk[i] != exp) {
            if (corrupt < 5) {
                std::fprintf(stderr, "  WOZ1 disk[%zu] got=%02X exp=%02X\n", i, sd_disk[i], exp);
            }
            corrupt++;
        }
    }
    CHECK(corrupt == 0, "WOZ1 writeback corrupted %d bytes (header/CRC32/footer/Track1 check)!", corrupt);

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

    // (a) $C033[7:0] direct R/W validation & $C034 reserved bit 4 forced to 0 (Apple IIgs Hardware Ref Ch. 4)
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

    // (e) Phase 2: Warm reset (reset=1, cold_reset=0) MUST preserve software-set RTC seconds ($DEADBEEF)!
    dut->reset = 1;
    dut->cold_reset = 0;
    for (int i = 0; i < 6; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 4; i++) tick();
    for (int b = 0; b < 4; b++) {
        rtc_shift(uint8_t(0x81 | (b << 2)), false);
        uint8_t got = rtc_shift(0x00, true);
        rtc_end();
        CHECK(got == new_sec[b], "Warm reset wiped PRTC seconds byte %d (got %02X exp %02X)!", b, got, new_sec[b]);
    }

    // (f) Wave 3 Phase 1: Cold reset (reset=1, cold_reset=1) ALSO preserves live RTC seconds (and unlocks write-protect)!
    rtc_shift(0x35, false); rtc_shift(0x80, false); rtc_end(); // Set write-protect
    dut->reset = 1;
    dut->cold_reset = 1;
    for (int i = 0; i < 6; i++) tick();
    dut->reset = 0;
    dut->cold_reset = 0;
    for (int i = 0; i < 4; i++) tick();
    for (int b = 0; b < 4; b++) {
        rtc_shift(uint8_t(0x81 | (b << 2)), false);
        uint8_t got = rtc_shift(0x00, true);
        rtc_end();
        CHECK(got == new_sec[b], "OSD Cold reset wiped PRTC seconds byte %d (got %02X exp %02X)!", b, got, new_sec[b]);
    }
    bool saw_dirty = false;
    prtc_wr(0, 0x38);
    dut->prtc_din = 0xA0; dut->prtc_addr = 1; dut->prtc_rw = 0; dut->prtc_strobe = 1; dut->prtc_cen = 1; tick();
    dut->prtc_cen = 0; dut->prtc_strobe = 0; tick();
    prtc_wr(0, 0x10 << 2);
    dut->prtc_din = 0xA0; dut->prtc_addr = 1; dut->prtc_rw = 0; dut->prtc_strobe = 1; dut->prtc_cen = 1; tick();
    dut->prtc_cen = 0; dut->prtc_strobe = 0; tick();
    prtc_wr(0, 0x5A);
    dut->prtc_din = 0xA0; dut->prtc_addr = 1; dut->prtc_rw = 0; dut->prtc_strobe = 1; dut->prtc_cen = 1;
    dut->eval();
    saw_dirty = (dut->prtc_dirty_stb == 1);
    tick();
    dut->prtc_cen = 0; dut->prtc_strobe = 0; dut->prtc_rw = 1; tick();
    rtc_end();
    CHECK(saw_dirty && ext_bram_rd(0x10) == 0x5A, "PRTC cold_reset WP unlock or pram_dirty_stb failed!");

    std::printf("  PASS: PRTC $1x/$9x clock alias, $35 write-protect, warm/cold clock persistence, pram_dirty_stb & $C034[5:4]\n");
}

// ============================================================================
// 6. Project 5: IWM Silicon Accuracy, 5.25" PLL, FLUX 0xFF & WOZ Formatting
// ============================================================================
static uint8_t iwm_bus_rd(uint8_t off) {
    dut->iwm_addr = 0xC0E0u | (off & 0x0Fu);
    dut->iwm_wr_cycle = 1; // read
    dut->iwm_dev_sel = 1;
    dut->iwm_ph2 = 1;
    step_with_sd();
    uint8_t v = dut->iwm_dout;
    dut->iwm_ph2 = 0;
    dut->iwm_dev_sel = 0;
    step_with_sd();
    return v;
}

static void iwm_bus_wr(uint8_t off, uint8_t val) {
    dut->iwm_addr = 0xC0E0u | (off & 0x0Fu);
    dut->iwm_din = val;
    dut->iwm_wr_cycle = 0; // write
    dut->iwm_dev_sel = 1;
    dut->iwm_ph2 = 1;
    step_with_sd();
    dut->iwm_ph2 = 0;
    dut->iwm_dev_sel = 0;
    step_with_sd();
}

static void build_blank_woz2_image(std::vector<uint8_t>& img, bool is_35, uint32_t data_blocks, bool with_meta_tail) {
    auto put_u32 = [](uint8_t* p, uint32_t v) {
        p[0] = v & 0xFFu; p[1] = (v >> 8) & 0xFFu; p[2] = (v >> 16) & 0xFFu; p[3] = (v >> 24) & 0xFFu;
    };
    uint32_t trks_bytes = 1280u + data_blocks * 512u;
    uint32_t meta_off = 256u + trks_bytes; // == (3 + data_blocks) * 512
    uint32_t total_sz = with_meta_tail ? (meta_off + 8u + 37u) : meta_off; // intentionally non-512 multiple!
    img.assign(total_sz, 0x00);
    const uint8_t hdr[12] = {'W','O','Z','2', 0xFF,0x0A,0x0D,0x0A, 0,0,0,0};
    std::memcpy(&img[0], hdr, 12);
    std::memcpy(&img[12], "INFO", 4); put_u32(&img[16], 60);
    img[20] = 2;                 // WOZ v2
    img[21] = is_35 ? 2 : 1;     // 2 = 3.5", 1 = 5.25"
    img[22] = 0;                 // writable
    img[20 + 37] = is_35 ? 2 : 1;// sides
    img[20 + 39] = is_35 ? 16 : 32;
    std::memcpy(&img[80], "TMAP", 4); put_u32(&img[84], 160);
    std::memset(&img[88], 0xFF, 160); // 100% unmapped blank disk!
    std::memcpy(&img[248], "TRKS", 4); put_u32(&img[252], trks_bytes);
    if (with_meta_tail) {
        std::memcpy(&img[meta_off], "META", 4); put_u32(&img[meta_off + 4], 37);
        const char* m = "title\tBlank Test Disk\ncreator\tMiSTer\n";
        std::memcpy(&img[meta_off + 8], m, 37);
    }
    uint32_t crc = calc_ieee_crc32(&img[12], img.size() - 12);
    put_u32(&img[8], crc);
}

static void test_iwm_flux_and_woz_format() {
    dut->reset = 1;
    dut->ext_flux_en = 0;
    dut->ext_flux_pulse = 0;
    dut->woz_img_mounted = 0;
    dut->woz35_img_mounted = 0;
    dut->woz_flush_req = 0;
    dut->woz35_flush_req = 0;
    dut->iwm_dev_sel = 0;
    dut->iwm_ph2 = 0;
    dut->iwm_disk35 = 0;
    dut->probe_mode = 0;
    dut->probe_is35 = 0;
    dut->probe_cen = 0;
    dut->probe_rd = 0;
    dut->probe_addr = 0;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 8; i++) tick();

    // ------------------------------------------------------------------------
    // (a) IWM Mode Register Odd-Offset Write & Odd/Even Address Read Decode
    // ------------------------------------------------------------------------
    // Motor off ($C0E8), set Q6=1 ($C0ED), write mode=0x17 via $C0EF -> status on EVEN $C0EE reflects 0x17,
    // while reading ODD $C0ED returns 0xFF (A[0]==1 disables IWM read latch /OE)!
    iwm_bus_rd(0x08); // motor off
    iwm_bus_rd(0x0D); // Q6 = 1
    iwm_bus_wr(0x0F, 0x17); // Q7 = 1, odd write -> mode_reg = 0x17
    CHECK(iwm_bus_rd(0x0F) == 0xFF, "Read with Q7=1,Q6=1 ($C0EF) must return 0xFF");
    uint8_t st = iwm_bus_rd(0x0E); // Q7 <= 0, Q6 == 1 -> status_reg!
    CHECK((st & 0x1F) == 0x17, "Status mode bits after $C0EF mode write: got %02X exp 17", st & 0x1F);
    // On real IWM silicon, reading ANY address (even or odd, e.g. $C0ED or $C0E1) while Q6=1,Q7=0 returns status_reg!
    CHECK((iwm_bus_rd(0x0D) & 0x1F) == 0x17, "Read $C0ED (Q6=1,Q7=0) must return status_reg");
    CHECK((iwm_bus_rd(0x01) & 0x1F) == 0x17, "Read $C0E1 (phase0 touch while Q6=1,Q7=0) must return status_reg");

    // Now set Q7=1 ($C0EF read) while Q6=1 and motor off, then write mode=0x0B via ODD $C0E1 (PH0 on)!
    iwm_bus_rd(0x0F); // Q7 <= 1 (Q6 still 1)
    iwm_bus_wr(0x01, 0x0B); // ODD phase address $C0E1 while Q6=1,Q7=1,!active -> writes mode_reg = 0x0B!
    st = iwm_bus_rd(0x0E); // Q7 <= 0, EVEN -> status_reg
    CHECK((st & 0x1F) == 0x0B, "Mode write via odd $C0E1 failed: got %02X exp 0B", st & 0x1F);

    // Immediate motor-on status ($C0E9) and write protection of mode_reg when $C0E9 turns motor active:
    iwm_bus_rd(0x0F); // Q7 <= 1 (Q6=1)
    iwm_bus_wr(0x09, 0x1F); // $C0E9 sets motor active FIRST, so 0x1F is a DATA write, NOT a mode_reg write!
    st = iwm_bus_rd(0x0E);  // Q7 <= 0, EVEN -> status_reg (bit 5 motor_active=1, mode still 0x0B!)
    CHECK((st & 0x20) != 0, "Status bit 5 (motor_active) must be 1 after $C0E9");
    CHECK((st & 0x1F) == 0x0B, "$C0E9 write must not clobber mode_reg: got %02X exp 0B", st & 0x1F);
    // Mode bit 2 is 0 in 0x0B -> set mode=0x04 so $C0E8 stops motor immediately
    iwm_bus_rd(0x08);
    for (int i = 0; i < 9000; i++) tick(); // let latch-mode 8126-cycle holdoff expire
    iwm_bus_rd(0x0D);
    iwm_bus_wr(0x0F, 0x0F); // fast/async/latch/immed-off

    // ------------------------------------------------------------------------
    // (b) latch_hold_cnt 8-Bit-Time Countdown (Previously Trapped in DEBUG_VERBOSE!)
    // ------------------------------------------------------------------------
    dut->probe_is35 = 1;
    dut->probe_mode = 0x0B; // fast(2us=28clk) + async + latch_mode(bit0=1)
    dut->probe_addr = 0x0C; // Q6=0, Q7=0
    for (int i = 0; i < 40; i++) tick();
    // Emit 8 bits of 0xD5 (1 1 0 1 0 1 0 1) spaced 28 clocks apart into dut_iwm_probe
    const uint8_t test_nibble = 0xD5;
    for (int bit = 7; bit >= 0; bit--) {
        if ((test_nibble >> bit) & 1) {
            dut->ext_flux_pulse = 1;
            tick();
            dut->ext_flux_pulse = 0;
            for (int c = 0; c < 27; c++) tick();
        } else {
            for (int c = 0; c < 28; c++) tick();
        }
    }
    // Wait up to 30 clocks for final half-window to shift bit 0 and latch 0xD5
    for (int c = 0; c < 20 && dut->probe_latch_hold_cnt == 0; c++) tick();
    CHECK(dut->probe_latch_hold_cnt == 8, "latch_hold_cnt failed to load 8 on byte completion (got %u)",
          dut->probe_latch_hold_cnt);
    // Advance 9 empty 3.5" bit cells (9 * 29 = 261 clocks) without CPU read; latch_hold_cnt MUST decrement to 0!
    for (int c = 0; c < 270; c++) tick();
    CHECK(dut->probe_latch_hold_cnt == 0,
          "latch_hold_cnt stuck at %u (was trapped inside DEBUG_VERBOSE!)", dut->probe_latch_hold_cnt);

    // ------------------------------------------------------------------------
    // (c) 5.25" Edge-Synced Data-Separator PLL: Boundary Anti-Phase & ±5.4% Speed
    // ------------------------------------------------------------------------
    dut->probe_is35 = 0;
    dut->probe_mode = 0x00; // 5.25" sync Disk II sequencer mode (56 clocks/cell nominal)
    for (int i = 0; i < 20; i++) tick();

    // Wait until probe_sr525_timer == 1 (the exact shift-boundary hazard!) and fire 16 sync '1' pulses every 56 clocks
    while (dut->probe_sr525_timer != 1) tick();
    uint8_t timer_at_last_edge = 0;
    for (int p = 0; p < 16; p++) {
        timer_at_last_edge = dut->probe_sr525_timer;
        dut->ext_flux_pulse = 1;
        tick();
        dut->ext_flux_pulse = 0;
        for (int c = 0; c < 55; c++) tick();
    }
    CHECK(timer_at_last_edge >= 26 && timer_at_last_edge <= 30,
          "5.25\" PLL failed to walk edge from boundary(1) to mid-cell(28): timer=%u", timer_at_last_edge);

    // Now stream 10-bit self-sync (FF_00 x5) + D5 AA 96 B5 AD at BOTH 53 clocks/cell (-5.4%) and 59 clocks/cell (+5.4%)!
    for (int cell_clks : {53, 59}) {
        std::vector<int> stream_bits;
        for (int s = 0; s < 5; s++) {
            for (int b = 7; b >= 0; b--) stream_bits.push_back(1);
            stream_bits.push_back(0); stream_bits.push_back(0); // 10-bit self-sync FF
        }
        const uint8_t seq[5] = {0xD5, 0xAA, 0x96, 0xB5, 0xAD};
        for (uint8_t byte_v : seq)
            for (int b = 7; b >= 0; b--) stream_bits.push_back((byte_v >> b) & 1);
        stream_bits.push_back(1);

        std::vector<uint8_t> decoded;
        bool sample_next = false;
        auto step_probe = [&]() {
            bool bv = dut->probe_byte_valid != 0;
            tick();
            if (bv) decoded.push_back(dut->probe_dout);
            (void)sample_next;
        };
        for (int bit : stream_bits) {
            if (bit) {
                dut->ext_flux_pulse = 1;
                step_probe();
                dut->ext_flux_pulse = 0;
                for (int c = 0; c < cell_clks - 1; c++) step_probe();
            } else {
                for (int c = 0; c < cell_clks; c++) step_probe();
            }
        }
        bool found_seq = false;
        for (size_t i = 0; i + 5 <= decoded.size(); i++) {
            if (decoded[i] == 0xD5 && decoded[i+1] == 0xAA && decoded[i+2] == 0x96 &&
                decoded[i+3] == 0xB5 && decoded[i+4] == 0xAD) {
                found_seq = true;
                break;
            }
        }
        CHECK(found_seq, "5.25\" PLL failed to decode D5 AA 96 B5 AD at %d clocks/cell (got %zu bytes)",
              cell_clks, decoded.size());
    }

    // ------------------------------------------------------------------------
    // (d) WOZ 2.1 FLUX 0xFF 255-Tick No-Flux Accumulation & Multi-0xFF Weak Noise
    // ------------------------------------------------------------------------
    // Pulse reset cleanly so drive525 starts from stopped spindle with ext_flux_en=1
    dut->reset = 1;
    dut->woz_img_mounted = 0;
    dut->woz_active = 0;
    dut->ext_flux_en = 1;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 8; i++) tick();

    build_woz3_flux_image(64);
    for (int i = 0; i < 64; i++) sd_disk[1536 + i] = 0x20;
    sd_disk[1536 + 0] = 0x20;
    sd_disk[1536 + 1] = 0x20;
    sd_disk[1536 + 2] = 0xFF; // 255-tick silent extension
    sd_disk[1536 + 3] = 0x20; // +32 = 287 ticks deterministic!
    sd_disk[1536 + 4] = 0x20;
    sd_disk[1536 + 5] = 0xFF; // 3x consecutive 0xFF = 765 ticks -> weak-bit noise after 320 ticks!
    sd_disk[1536 + 6] = 0xFF;
    sd_disk[1536 + 7] = 0xFF;
    sd_disk[1536 + 8] = 0x20;

    dut->woz_img_size = sd_disk.size();
    dut->woz_img_readonly = 0;
    dut->woz_track_id = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    int guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready && dut->woz_is_flux, "FLUX 0xFF test image failed to mount");

    // Spin up 5.25" drive 1 in dut_iwm in READ mode (Q7=0, Q6=0) with ext_flux_en=1
    dut->iwm_disk35 = 0x00; // 5.25" bus
    iwm_bus_rd(0x0D);
    iwm_bus_wr(0x0F, 0x00); // 5.25" mode
    iwm_bus_rd(0x0E);       // Q7 = 0 (read mode!)
    iwm_bus_rd(0x0C);       // Q6 = 0
    iwm_bus_rd(0x0A);       // drive 1
    iwm_bus_rd(0x09);       // motor on ($C0E9)
    // Wait for SPINUP_TIME (1000 clocks)
    for (int i = 0; i < 1010; i++) step_with_sd();

    // Capture timestamps of flux525_transition_out pulses over 5000 clocks (full 64-byte FLUX loop)
    std::vector<uint64_t> pulse_times;
    int prev_p = 0;
    for (int i = 0; i < 5000; i++) {
        step_with_sd();
        int p = dut->flux525_transition_out;
        if (p && !prev_p) pulse_times.push_back(sim_ticks);
        prev_p = p;
    }
    // Find the deterministic [0xFF, 0x20] gap (~287 * 1.79 = 513.7 clocks, within [505, 522])!
    bool found_287_tick_gap = false;
    int normal_32_gaps = 0;
    for (size_t i = 1; i < pulse_times.size(); i++) {
        uint64_t dt = pulse_times[i] - pulse_times[i - 1];
        if (dt >= 505 && dt <= 523) found_287_tick_gap = true;
        if (dt >= 54 && dt <= 61) normal_32_gaps++;
    }
    CHECK(found_287_tick_gap,
          "WOZ 2.1 FLUX [0xFF, 0x20] failed to accumulate 255+32=287 ticks (~514 clks)! pulses=%zu",
          pulse_times.size());
    CHECK(normal_32_gaps >= 4, "Expected normal 0x20 (32-tick) FLUX intervals alongside multi-0xFF noise");
    iwm_bus_rd(0x08); // motor off
    dut->ext_flux_en = 0;
    dut->woz_img_mounted = 0;
    dut->woz_active = 0;
    for (int i = 0; i < 16; i++) step_with_sd();

    // ------------------------------------------------------------------------
    // (e) Formatting Unmapped (TMAP=$FF) WOZ1 & WOZ2 5.25" Tracks + Pre-Swap
    //     flush_req + Exact Header CRC32 Update (Even With Trailing META Chunk!)
    // ------------------------------------------------------------------------
    // (e1) WOZ1: Track 2 (quarter-track 8) is 0xFF in TMAP; expand image to 3 tracks (256 + 3*6656)
    build_woz1_image();
    sd_disk.resize(256 + 3 * 6656, 0x77);
    dut->woz_img_size = sd_disk.size();
    dut->woz_track_id = 8; // Track 2 (TMAP[8] == 0xFF!)
    dut->woz_img_readonly = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready == 1 && dut->woz_bit_count == 0, "Unmapped WOZ1 track should start with bit_count=0");

    // Format bytes into unmapped WOZ1 Track 2!
    auto write_woz525_byte = [](uint16_t off, uint8_t val) {
        dut->woz_bit_wr_addr = off;
        dut->woz_bit_data_in = val;
        dut->woz_bit_we = 1;
        step_with_sd();
        dut->woz_bit_we = 0;
        step_with_sd();
    };
    write_woz525_byte(0,    0xD5);
    write_woz525_byte(1,    0xAA);
    write_woz525_byte(2,    0x96);
    write_woz525_byte(6335, 0xDE);
    for (int i = 0; i < 40; i++) step_with_sd(); // let 19-clock meta_upd_step finish
    CHECK(dut->woz_bit_count == 51200, "Formatting unmapped WOZ1 track must allocate bit_count=51200 (got %u)",
          dut->woz_bit_count);

    // Test pre-swap flush_req while motor (woz_active) is STILL ON!
    dut->woz_flush_req = 1;
    step_with_sd(); step_with_sd();
    guard = 0;
    while (dut->woz_busy && guard < 300000) { step_with_sd(); guard++; }
    dut->woz_flush_req = 0;
    CHECK(!dut->woz_busy, "WOZ1 pre-swap flush_req timed out");
    CHECK(sd_disk[88 + 8] == 2 && sd_disk[88 + 7] == 2 && sd_disk[88 + 9] == 2,
          "WOZ1 TMAP[7..9] not updated to TRKS slot 2: %02X %02X %02X",
          sd_disk[88+7], sd_disk[88+8], sd_disk[88+9]);
    uint32_t t2_base = 256 + 2 * 6656;
    CHECK(sd_disk[t2_base + 0] == 0xD5 && sd_disk[t2_base + 1] == 0xAA &&
          sd_disk[t2_base + 2] == 0x96 && sd_disk[t2_base + 6335] == 0xDE,
          "WOZ1 formatted Track 2 payload mismatch");
    CHECK(sd_disk[t2_base + 6648] == 0x00 && sd_disk[t2_base + 6649] == 0xC8,
          "WOZ1 formatted Track 2 51200-bit footer missing");
    uint32_t got_crc = sd_disk[8] | (uint32_t(sd_disk[9]) << 8) |
                       (uint32_t(sd_disk[10]) << 16) | (uint32_t(sd_disk[11]) << 24);
    uint32_t exp_crc = calc_ieee_crc32(&sd_disk[12], sd_disk.size() - 12);
    CHECK(got_crc == exp_crc, "WOZ1 header CRC32 mismatch after format: got %08X exp %08X", got_crc, exp_crc);

    // (e2) Blank WOZ2 5.25" with non-512-aligned trailing META chunk!
    dut->woz_img_mounted = 0;
    dut->woz_active = 0;
    for (int i = 0; i < 8; i++) step_with_sd();
    build_blank_woz2_image(sd_disk, /*is_35=*/false, /*data_blocks=*/39, /*with_meta_tail=*/true);
    std::vector<uint8_t> saved_meta_tail(sd_disk.end() - 45, sd_disk.end());
    dut->woz_img_size = sd_disk.size();
    dut->woz_track_id = 0;
    dut->woz_img_mounted = 1;
    dut->woz_active = 1;
    guard = 0;
    while (!dut->woz_ready && guard < 200000) { step_with_sd(); guard++; }
    CHECK(dut->woz_ready && dut->woz_bit_count == 0, "Blank WOZ2 5.25\" Track 0 must start with bit_count=0");
    write_woz525_byte(0, 0xD5);
    write_woz525_byte(1, 0xAA);
    write_woz525_byte(2, 0xAD);
    for (int i = 0; i < 40; i++) step_with_sd();
    CHECK(dut->woz_bit_count == 51200, "Formatted WOZ2 5.25\" Track 0 bit_count=%u", dut->woz_bit_count);
    dut->woz_active = 0; // motor-off flush + CRC32 recompute
    step_with_sd(); step_with_sd();
    guard = 0;
    while (dut->woz_busy && guard < 400000) { step_with_sd(); guard++; }
    CHECK(!dut->woz_busy, "WOZ2 5.25\" format flush timed out");
    CHECK(sd_disk[88 + 0] == 0 && sd_disk[88 + 1] == 0, "WOZ2 5.25\" TMAP[0..1] not mapped to entry 0");
    CHECK(sd_disk[256 + 0] == 3 && sd_disk[256 + 2] == 13, "WOZ2 TRKS[0] start_blk=3/blk_cnt=13 mismatch");
    CHECK(sd_disk[1536 + 0] == 0xD5 && sd_disk[1536 + 1] == 0xAA && sd_disk[1536 + 2] == 0xAD,
          "WOZ2 5.25\" formatted data missing at block 3");
    CHECK(std::equal(saved_meta_tail.begin(), saved_meta_tail.end(), sd_disk.end() - 45),
          "Trailing META chunk was altered during WOZ2 format!");
    got_crc = sd_disk[8] | (uint32_t(sd_disk[9]) << 8) |
              (uint32_t(sd_disk[10]) << 16) | (uint32_t(sd_disk[11]) << 24);
    exp_crc = calc_ieee_crc32(&sd_disk[12], sd_disk.size() - 12);
    CHECK(got_crc == exp_crc, "WOZ2 5.25\" non-512-multiple CRC32 mismatch: got %08X exp %08X", got_crc, exp_crc);

    // ------------------------------------------------------------------------
    // (f) 3.5" Sony HDSEL ($C031[7]) Live Side-0 -> Side-1 Format Without Read
    //     on Blank Unmapped WOZ2 3.5" Disk + End-to-End CRC32 Verification!
    // ------------------------------------------------------------------------
    build_blank_woz2_image(sd_disk35, /*is_35=*/true, /*data_blocks=*/40, /*with_meta_tail=*/true);
    dut->woz35_img_size = sd_disk35.size();
    dut->woz35_img_readonly = 0;
    dut->woz35_img_mounted = 1;
    guard = 0;
    while (!dut->woz35_ready && guard < 300000) { step_with_sd(); guard++; }
    CHECK(dut->woz35_ready == 1, "Blank 3.5\" WOZ2 failed initial empty load");

    // Select 3.5" drive 1 ($C031 = 0x40 -> 35SEL=1, HDSEL=0), set mode=0x0F, issue Sony Motor-On cmd (0x08)
    dut->iwm_disk35 = 0x40;
    iwm_bus_rd(0x0A); // drive 1
    iwm_bus_rd(0x08); // motor latch off for mode write
    iwm_bus_rd(0x0D);
    iwm_bus_wr(0x0F, 0x0F); // 3.5" fast async latch mode
    // Sony command 0x08 (motor on): CA1=1 ($C0E3), CA0=0 ($C0E0), SEL=0, CA2=0 ($C0E4), pulse LSTRB ($C0E7/$C0E6)
    iwm_bus_rd(0x00); iwm_bus_rd(0x03); iwm_bus_rd(0x04);
    iwm_bus_rd(0x07); iwm_bus_rd(0x06);
    iwm_bus_rd(0x09); // IWM active ($C0E9)
    // Wait for Sony spinup (SPINUP_BIT_COUNT = 100000 * 28 = 2.8M clocks)
    guard = 0;
    while (guard < 3000000) {
        step_with_sd();
        guard++;
        if ((guard & 0x3FFF) == 0) {
            // Check /READY (CA1=1, CA0=0, SEL=1, CA2=1 -> status 0xB, active low = 0 when ready)
            dut->iwm_disk35 = 0xC0;
            iwm_bus_rd(0x03); iwm_bus_rd(0x00); iwm_bus_rd(0x05);
            iwm_bus_rd(0x0D);
            if ((iwm_bus_rd(0x0E) & 0x80) == 0) break;
        }
    }
    CHECK(guard < 3000000, "Sony 3.5\" drive failed to reach /READY");

    // Format pass 1: Select Side 0 (HDSEL=0 -> $C031 = 0x40), enter write mode directly (Q6=1, STA $C0EF)
    // WITHOUT reading $C0EC first, and write 4 bytes (0xFF, 0xD5, 0xAA, 0x96) to Side 0!
    dut->iwm_disk35 = 0x40; // HDSEL = 0 (Side 0)
    iwm_bus_rd(0x0D);       // Q6 = 1
    iwm_bus_wr(0x0F, 0xFF); // Q7 = 1, first write byte -> MUST latch stable_side = 0!
    CHECK(dut->iwm_35_stable_side == 0, "stable_side must be 0 during Side 0 write");
    for (uint8_t wb : {uint8_t(0xD5), uint8_t(0xAA), uint8_t(0x96), uint8_t(0x96)}) {
        int pguard = 0;
        while (((iwm_bus_rd(0x0C) & 0x80) == 0) && pguard < 2000) pguard++;
        CHECK(pguard < 2000, "3.5\" Side 0 write handshake timeout");
        iwm_bus_wr(0x0D, wb);
    }
    for (int i = 0; i < 800; i++) step_with_sd();
    iwm_bus_rd(0x0E); // exit write mode (Q7 <= 0)
    iwm_bus_rd(0x0C); // Q6 <= 0

    // Format pass 2: Switch to Side 1 (HDSEL=1 -> $C031 = 0xC0) WITHOUT stepping cylinder and
    // WITHOUT reading $C0EC (Q7=0), go straight into Q6=1, STA $C0EF (write mode)!
    dut->iwm_disk35 = 0xC0; // HDSEL = 1 (Side 1!)
    iwm_bus_rd(0x0D);       // Q6 = 1
    iwm_bus_wr(0x0F, 0xFF); // Q7 = 1, first write byte -> MUST latch stable_side = 1!
    CHECK(dut->iwm_35_stable_side == 1,
          "3.5\" HDSEL Side-1 latch failed on write/format pass (stable_side stayed 0)!");
    for (uint8_t wb : {uint8_t(0xD5), uint8_t(0xAA), uint8_t(0xAD), uint8_t(0xAD)}) {
        int pguard = 0;
        while (((iwm_bus_rd(0x0C) & 0x80) == 0) && pguard < 2000) pguard++;
        CHECK(pguard < 2000, "3.5\" Side 1 write handshake timeout");
        iwm_bus_wr(0x0D, wb);
    }
    for (int i = 0; i < 800; i++) step_with_sd();
    iwm_bus_rd(0x0E); // exit write mode

    // Trigger pre-swap OSD flush_req on 3.5" controller and verify BOTH Side 0 (TMAP[0]->TRKS[0])
    // and Side 1 (TMAP[1]->TRKS[1]) were allocated to distinct 19-block Zone-0 tracks with valid CRC32!
    dut->woz35_flush_req = 1;
    step_with_sd(); step_with_sd();
    guard = 0;
    while (dut->woz35_busy && guard < 500000) { step_with_sd(); guard++; }
    dut->woz35_flush_req = 0;
    CHECK(!dut->woz35_busy, "3.5\" WOZ2 format flush timed out");
    CHECK(sd_disk35[88 + 0] == 0 && sd_disk35[88 + 1] == 1,
          "3.5\" TMAP[0]=%02X TMAP[1]=%02X (expected 00 and 01 for Side 0 & Side 1!)",
          sd_disk35[88 + 0], sd_disk35[88 + 1]);
    uint16_t s0_blk = sd_disk35[256 + 0] | (uint16_t(sd_disk35[256 + 1]) << 8);
    uint16_t s0_cnt = sd_disk35[256 + 2] | (uint16_t(sd_disk35[256 + 3]) << 8);
    uint16_t s1_blk = sd_disk35[256 + 8] | (uint16_t(sd_disk35[256 + 9]) << 8);
    uint16_t s1_cnt = sd_disk35[256 + 10] | (uint16_t(sd_disk35[256 + 11]) << 8);
    CHECK(s0_blk == 3 && s0_cnt == 19 && s1_blk == 22 && s1_cnt == 19,
          "3.5\" Zone 0 TRKS allocation mismatch: s0=(%u,%u) s1=(%u,%u)", s0_blk, s0_cnt, s1_blk, s1_cnt);
    // Verify non-zero written bytes exist in BOTH Side 0 blocks (LBA 3..21) and Side 1 blocks (LBA 22..40)!
    bool s0_nonzero = false, s1_nonzero = false;
    for (uint32_t i = 3 * 512; i < 22 * 512; i++) if (sd_disk35[i] != 0) s0_nonzero = true;
    for (uint32_t i = 22 * 512; i < 41 * 512; i++) if (sd_disk35[i] != 0) s1_nonzero = true;
    CHECK(s0_nonzero && s1_nonzero,
          "3.5\" format data missing on Side 0 (%d) or Side 1 (%d)!", int(s0_nonzero), int(s1_nonzero));
    got_crc = sd_disk35[8] | (uint32_t(sd_disk35[9]) << 8) |
              (uint32_t(sd_disk35[10]) << 16) | (uint32_t(sd_disk35[11]) << 24);
    exp_crc = calc_ieee_crc32(&sd_disk35[12], sd_disk35.size() - 12);
    CHECK(got_crc == exp_crc, "3.5\" WOZ2 header CRC32 mismatch: got %08X exp %08X", got_crc, exp_crc);

    // ------------------------------------------------------------------------
    // (f) Phase 3: 5.25" Track 35-39 Stepper Head Travel (MAX_PHASE_525 = 161 -> woz_track_id <= 159)
    // ------------------------------------------------------------------------
    dut->iwm_disk35 = 0x00; // Select 5.25" Disk II
    iwm_bus_rd(0x0A);       // Select Drive 1 ($C0EA)
    iwm_bus_rd(0x09);       // Motor ON ($C0E9)
    // Recalibrate inward to Track 0 (qtrack == 2) first, then walk 4-phase magnets outward to Track 39.5!
    auto pulse_phase = [](int ph, bool on) {
        iwm_bus_rd(uint8_t((ph << 1) | (on ? 1 : 0)));
        for (int c = 0; c < 4000; c++) step_with_sd();
    };
    for (int p = 0; p < 4; p++) pulse_phase(p, false);
    int cur_ph = 0;
    pulse_phase(0, true);
    // Step outward 79 half-tracks (0.0 -> 39.5: head_phase = 2 + 79*2 = 160 -> woz_track_id = 158!)
    for (int s = 1; s <= 79; s++) {
        int nxt_ph = (cur_ph + 1) & 3;
        pulse_phase(nxt_ph, true);
        pulse_phase(cur_ph, false);
        cur_ph = nxt_ph;
    }
    CHECK(dut->iwm_525_qtrack >= 158 && dut->iwm_525_qtrack <= 161,
          "5.25\" stepper clamped below Track 39! qtrack=%u (exp 158..161)", unsigned(dut->iwm_525_qtrack));
    pulse_phase(cur_ph, false);
    iwm_bus_rd(0x08); // Motor OFF

    // ------------------------------------------------------------------------
    // (g) Stock Main_MiSTer easy-WOZ 3.5" D5 AA AD Spare-Byte GCR Sector Shim
    //     vs Native .woz Bit-Exact 0xFF Preservation
    // ------------------------------------------------------------------------
    struct SpareWipeRes { uint8_t s5; uint8_t s6; size_t aa_left; };
    auto run_35_spare_byte_test = [&](bool easy_creator) -> SpareWipeRes {
        dut->woz35_img_mounted = 0;
        dut->reset = 1;
        for (int i = 0; i < 8; i++) tick();
        dut->reset = 0;
        for (int i = 0; i < 8; i++) tick();

        build_blank_woz2_image(sd_disk35, /*is_35=*/true, /*data_blocks=*/24, /*with_meta_tail=*/false);
        std::memset(&sd_disk35[20 + 5], ' ', 32);
        const char* cr = easy_creator ? "MiSTer IIgs easy-WOZ 3.5" : "Applesauce v1.88        ";
        std::memcpy(&sd_disk35[20 + 5], cr, 24);
        // Map Track 0 Side 0 (TMAP[0] = 0) to 20-block 78,684-bit track (matching stock a2_po_to_woz35)
        sd_disk35[88 + 0] = 0;
        sd_disk35[256 + 0] = 3; sd_disk35[256 + 1] = 0;    // start_block = 3
        sd_disk35[256 + 2] = 20; sd_disk35[256 + 3] = 0;   // block_count = 20
        uint32_t bc = 78684u;
        sd_disk35[256 + 4] = bc & 0xFFu; sd_disk35[256 + 5] = (bc >> 8) & 0xFFu;
        sd_disk35[256 + 6] = (bc >> 16) & 0xFFu; sd_disk35[256 + 7] = (bc >> 24) & 0xFFu;
        std::memset(&sd_disk35[3 * 512], 0x00, 20 * 512);
        uint32_t c32 = calc_ieee_crc32(&sd_disk35[12], sd_disk35.size() - 12);
        sd_disk35[8] = c32 & 0xFFu; sd_disk35[9] = (c32 >> 8) & 0xFFu;
        sd_disk35[10] = (c32 >> 16) & 0xFFu; sd_disk35[11] = (c32 >> 24) & 0xFFu;

        dut->woz35_img_size = sd_disk35.size();
        dut->woz35_img_readonly = 0;
        dut->woz35_img_mounted = 1;
        int g = 0;
        while (!dut->woz35_ready && g < 300000) { step_with_sd(); g++; }
        CHECK(dut->woz35_ready == 1, "3.5\" spare-byte test disk failed to mount");

        // Select 3.5" Drive 1 Side 0 (HDSEL=0 -> $C031=0x40) and start Sony motor
        dut->iwm_disk35 = 0x40;
        iwm_bus_rd(0x0A);
        iwm_bus_rd(0x08);
        iwm_bus_rd(0x0D);
        iwm_bus_wr(0x0F, 0x0F);
        iwm_bus_rd(0x00); iwm_bus_rd(0x03); iwm_bus_rd(0x04);
        iwm_bus_rd(0x07); iwm_bus_rd(0x06);
        iwm_bus_rd(0x09);
        g = 0;
        while (g < 3000000) {
            step_with_sd();
            g++;
            if ((g & 0x3FFF) == 0) {
                dut->iwm_disk35 = 0xC0;
                iwm_bus_rd(0x03); iwm_bus_rd(0x00); iwm_bus_rd(0x05);
                iwm_bus_rd(0x0D);
                if ((iwm_bus_rd(0x0E) & 0x80) == 0) break;
            }
        }
        CHECK(g < 3000000, "Sony 3.5\" drive failed to reach /READY in spare-byte test");

        // Multi-sector GS/OS format pass (>= 2 D5 AA 96 headers in one Q7=1 pass):
        //   Sector 5 (gcr6(5) = 0x9E) + D5 AA AD 0xFF + 96 97 DE AA
        //   Sector 6 (gcr6(6) = 0x9F) + D5 AA AD 0xFF + 9A 9B DE AA
        const uint8_t stream[] = {
            0xFF, 0x3F, 0xCF, 0xF3, 0xFC, 0xFF,
            0xD5, 0xAA, 0x96, 0x96, 0x9E, 0x96, 0xB6, 0xA8, 0xDE, 0xAA,
            0xFF, 0x3F, 0xCF, 0xF3, 0xFC, 0xFF,
            0xD5, 0xAA, 0xAD, 0xFF, 0x96, 0x97, 0xDE, 0xAA,
            0xFF, 0x3F, 0xCF, 0xF3, 0xFC, 0xFF,
            0xD5, 0xAA, 0x96, 0x96, 0x9F, 0x96, 0xB6, 0xA9, 0xDE, 0xAA,
            0xFF, 0x3F, 0xCF, 0xF3, 0xFC, 0xFF,
            0xD5, 0xAA, 0xAD, 0xFF, 0x9A, 0x9B, 0xDE, 0xAA, 0xFF
        };
        dut->iwm_disk35 = 0x40;
        iwm_bus_rd(0x0D);            // Q6 = 1
        iwm_bus_wr(0x0F, stream[0]); // Q7 = 1, first write byte
        for (size_t k = 1; k < sizeof(stream); k++) {
            int pg = 0;
            while (((iwm_bus_rd(0x0C) & 0x80) == 0) && pg < 2000) pg++;
            CHECK(pg < 2000, "3.5\" spare-byte write handshake timeout");
            iwm_bus_wr(0x0D, stream[k]);
        }
        for (int i = 0; i < 800; i++) step_with_sd();
        iwm_bus_rd(0x0E); // exit write mode on Side 0
        iwm_bus_rd(0x0C);
        // Immediately flip HDSEL=1 (Side 1) and enter write mode on Side 1 (matching ROM03 AD3.5
        // cylinder formatter!) to prove Side 0's Port-A GAP4 wipe completes independently of Side 1!
        dut->iwm_disk35 = 0xC0;
        iwm_bus_rd(0x0D);
        iwm_bus_wr(0x0F, 0xFF);
        for (int i = 0; i < 400; i++) step_with_sd();
        iwm_bus_rd(0x0E);
        iwm_bus_rd(0x0C);
        for (int i = 0; i < 14000; i++) step_with_sd();

        dut->woz35_flush_req = 1;
        step_with_sd(); step_with_sd();
        g = 0;
        while (dut->woz35_busy && g < 500000) { step_with_sd(); g++; }
        dut->woz35_flush_req = 0;
        CHECK(!dut->woz35_busy, "3.5\" spare-byte flush timed out");

        SpareWipeRes res = {0, 0, 0};
        uint32_t trk_bytes = (bc + 7u) >> 3;
        for (uint32_t i = 0; i < trk_bytes; i++) {
            if (sd_disk35[3 * 512 + i] == 0x00) res.aa_left++;
        }

        // Frame MSB=1 bytes (with wrap) from flushed Track 0 just like frame_track()
        std::vector<uint8_t> framed;
        uint8_t acc = 0;
        for (uint32_t bit = 0; bit < bc + 8192u; bit++) {
            uint32_t bi = (bit >= bc) ? (bit - bc) : bit;
            uint8_t b = (sd_disk35[3 * 512 + (bi >> 3)] >> (7 - (bi & 7))) & 1u;
            acc = uint8_t((acc << 1) | b);
            if (acc & 0x80u) {
                framed.push_back(acc);
                acc = 0;
            }
        }
        for (size_t i = 0; i + 6 < framed.size(); i++) {
            if (framed[i] == 0xD5 && framed[i + 1] == 0xAA && framed[i + 2] == 0xAD) {
                if (framed[i + 4] == 0x96 && framed[i + 5] == 0x97 && res.s5 == 0) res.s5 = framed[i + 3];
                if (framed[i + 4] == 0x9A && framed[i + 5] == 0x9B && res.s6 == 0) res.s6 = framed[i + 3];
            }
        }
        return res;
    };

    auto ez_res = run_35_spare_byte_test(/*easy_creator=*/true);
    CHECK(ez_res.s5 == 0x9E && ez_res.s6 == 0x9F && ez_res.aa_left == 0,
          "easy-WOZ 3.5\" shim/GAP4-wipe failed: s5=%02X(exp 9E) s6=%02X(exp 9F) stale_AA=%zu(exp 0)",
          ez_res.s5, ez_res.s6, ez_res.aa_left);
    auto nat_res = run_35_spare_byte_test(/*easy_creator=*/false);
    CHECK(nat_res.s5 == 0xFF && nat_res.s6 == 0xFF && nat_res.aa_left > 9700,
          "Native .woz 3.5\" must preserve 0xFF spare bytes & untouched tail: s5=%02X s6=%02X AA=%zu",
          nat_res.s5, nat_res.s6, nat_res.aa_left);

    std::printf("  PASS: IWM odd/even decode, latch_hold_cnt, 5.25\" PLL, Track 35-39 seek, WOZ1/WOZ2 format & easy-WOZ 3.5\" shim\n");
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
    dut->woz_track_id = 0; dut->woz_active = 0; dut->woz_flush_req = 0; dut->woz_bit_addr = 0;
    dut->woz_bit_data_in = 0; dut->woz_bit_we = 0; dut->woz_bit_wr_addr = 0;
    dut->woz35_sd_ack = 0; dut->woz35_sd_buff_addr = 0; dut->woz35_sd_buff_blk = 0;
    dut->woz35_sd_buff_dout = 0; dut->woz35_sd_buff_wr = 0;
    dut->woz35_img_mounted = 0; dut->woz35_img_readonly = 0; dut->woz35_img_size = 0;
    dut->woz35_flush_req = 0;
    dut->iwm_clk_7m_en = 0; dut->iwm_ph2 = 0; dut->iwm_dev_sel = 0; dut->iwm_wr_cycle = 1;
    dut->iwm_addr = 0; dut->iwm_din = 0; dut->iwm_disk35 = 0;
    dut->ext_flux_en = 0; dut->ext_flux_pulse = 0;
    dut->probe_mode = 0; dut->probe_is35 = 0; dut->probe_cen = 0; dut->probe_rd = 0; dut->probe_addr = 0;
    dut->prtc_cen = 0; dut->prtc_addr = 0; dut->prtc_rw = 1;
    dut->prtc_din = 0; dut->prtc_strobe = 0; dut->prtc_timestamp = 0;

    std::printf("=== Running Peripherals, ADB, PRTC & Floppy Safety Unit Tests ===\n");
    test_adb();
    test_prtc();
    test_paddle_timer();
    test_scc();
    test_woz_safety();
    test_iwm_flux_and_woz_format();

    delete dut;
    if (failures == 0) {
        std::printf("ALL PHASE 1D PERIPHERAL & FLOPPY TESTS PASSED!\n");
        return 0;
    } else {
        std::fprintf(stderr, "%d PHASE 1D TEST FAILURES!\n", failures);
        return 1;
    }
}
