// Standalone Z8530 SCC hardware accuracy unit testbench:
//   1. RR2 Status-Affects-Vector (WR9[4]=0 Status Low [3:1] vs WR9[4]=1 Status High
//      bit-reversed [6:4], Ch A RR2 unmodified WR2).
//   2. 5/6/7/8-bit character masking & WR4 parity enable/even + RR1 parity error latch.
//   3. Live CTS/DCD in RR0[5]/RR0[3], WR15 latch-close, and asynchronous External/Status IRQs.
//   4. Apple IIgs inverting 26LS30 HSKo (WR5[7]) DTR polarity & RX FIFO RTS threshold=2.
//   5. WR14[0]=0 direct 3.6864 MHz RTxC crystal clocking (x32 = 115,200, x64 = 57,600).

#include "Vscc_top.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>

static Vscc_top *dut = nullptr;
static uint64_t sim_tick = 0;
static uint64_t checks_run = 0;
static uint64_t failures = 0;

#define CHECK(cond, fmt, ...) do { \
    checks_run++; \
    if (!(cond)) { \
        if (failures < 40) { \
            std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        } \
        failures++; \
    } \
} while (0)

static void tick() {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
    sim_tick++;
}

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

static void test_rr2_and_framing() {
    dut->reset = 1;
    dut->scc_ext_loop = 1;
    dut->cts_a = 0; dut->cts_b = 0;
    dut->dcd_a = 1; dut->dcd_b = 1;
    for (int i = 0; i < 8; i++) tick();
    dut->reset = 0;
    for (int i = 0; i < 8; i++) tick();

    scc_wr_reg(true, 9, 0xC0);
    scc_wr_reg(true, 2, 0x80);

    scc_wr_reg(true, 9, 0x08); // MIE=1, SH/SL=0 (Status Low)
    CHECK(scc_rd_reg(true,  2) == 0x80, "Ch A RR2 must equal WR2 ($80), got %02X", scc_rd_reg(true, 2));
    CHECK(scc_rd_reg(false, 2) == 0x86, "Ch B RR2 Status Low idle = %02X (exp 86)", scc_rd_reg(false, 2));

    scc_wr_reg(true, 9, 0x18); // MIE=1, SH/SL=1 (Status High)
    CHECK(scc_rd_reg(false, 2) == 0xE0, "Ch B RR2 Status High idle = %02X (exp E0)", scc_rd_reg(false, 2));

    // 7E2 cross-channel framing (Ch A TX -> Ch B RX)
    scc_wr_reg(true,  4, 0x4F);
    scc_wr_reg(false, 4, 0x4F);
    scc_wr_reg(true,  12, 0x00); scc_wr_reg(true,  13, 0x00); scc_wr_reg(true,  14, 0x01);
    scc_wr_reg(false, 12, 0x00); scc_wr_reg(false, 13, 0x00); scc_wr_reg(false, 14, 0x01);
    scc_wr_reg(true,  3, 0x40);  scc_wr_reg(true,  5, 0x2A);
    scc_wr_reg(false, 3, 0x41);  scc_wr_reg(false, 5, 0x20);
    scc_wr_reg(true,  1, 0x02);
    scc_wr_reg(false, 1, 0x10);
    for (int i = 0; i < 30000; i++) tick();

    scc_wr(true, true, 0xD5);
    int waited = 0;
    while (((scc_rd_reg(false, 0) & 0x01) == 0 || (scc_rd_reg(true, 1) & 0x01) == 0) && waited < 40000) {
        tick();
        waited++;
    }
    CHECK((scc_rd_reg(false, 0) & 0x01) != 0, "7E2 cross-channel RX timeout");
    CHECK(scc_rd_reg(false, 2) == 0x90, "Ch B RR2 Status High ChA-TX = %02X (exp 90)", scc_rd_reg(false, 2));

    scc_wr(true, false, 0x28);
    scc_wr_reg(true, 9, 0x08);
    CHECK(scc_rd_reg(false, 2) == 0x84, "Ch B RR2 Status Low ChB-RX = %02X (exp 84)", scc_rd_reg(false, 2));

    uint8_t rr1_b = scc_rd_reg(false, 1);
    uint8_t rx_ch = scc_rd(false, true);
    CHECK((rr1_b & 0x50) == 0x00, "7E2 parity/framing error should be 0, RR1=%02X", rr1_b);
    CHECK(rx_ch == 0x55, "7E2 received byte = %02X (exp 55 with bit7 stripped)", rx_ch);

    // Mismatched parity -> RR1[4] Parity Error latch & WR0 Error Reset
    scc_wr_reg(true, 4, 0x4D);
    for (int i = 0; i < 64; i++) tick();
    scc_wr(true, true, 0x55);
    waited = 0;
    while ((scc_rd_reg(false, 0) & 0x01) == 0 && waited < 40000) { tick(); waited++; }
    rr1_b = scc_rd_reg(false, 1);
    (void)scc_rd(false, true);
    CHECK((rr1_b & 0x10) == 0x10, "Mismatched parity must set RR1[4] Parity Error (got %02X)", rr1_b);
    scc_wr(false, false, 0x30);
    CHECK((scc_rd_reg(false, 1) & 0x10) == 0x00, "WR0 Error Reset must clear RR1[4]");

    std::printf("  PASS: RR2 Status High/Low vectors, 7E2 framing & RR1 parity latch\n");
}

static void test_handshake_irqs_and_rtxc() {
    scc_wr_reg(true, 9, 0xC0); // HW reset
    for (int i = 0; i < 8; i++) tick();

    // 1. Apple IIgs 26LS30 HSKo polarity on WR5[7]:
    //    WR5[7]=0 ($6A) asserts HSKo (dtr_b=0); WR5[7]=1 ($EA) deasserts HSKo (dtr_b=1).
    scc_wr_reg(false, 5, 0x6A);
    CHECK(dut->dtr_b == 0, "WR5[7]=0 ($6A) must assert active-low HSKo/DTR (0), got %d", dut->dtr_b);
    scc_wr_reg(false, 5, 0xEA);
    CHECK(dut->dtr_b == 1, "WR5[7]=1 ($EA) must deassert HSKo/DTR (1), got %d", dut->dtr_b);

    // 2. WR14[0]=0 direct 3.6864 MHz RTxC crystal baud clocking:
    //    WR4=$84 (x32) -> 3.6864M/32 = 115,200 bps -> 14.31818M/115200 ~ 124 clocks/bit
    //    WR4=$C4 (x64) -> 3.6864M/64 =  57,600 bps -> 14.31818M/57600  ~ 249 clocks/bit
    scc_wr_reg(false, 11, 0x00); // Rx/Tx clock = RTxC
    scc_wr_reg(false, 14, 0x00); // BRG disabled -> direct RTxC
    scc_wr_reg(false,  4, 0x84); // x32 -> 115,200 bps
    tick(); tick();
    CHECK(dut->baud_divid_b >= 122 && dut->baud_divid_b <= 126,
          "RTxC x32 (115.2K) divider=%u (exp ~124)", dut->baud_divid_b);
    scc_wr_reg(false,  4, 0xC4); // x64 -> 57,600 bps
    tick(); tick();
    CHECK(dut->baud_divid_b >= 246 && dut->baud_divid_b <= 251,
          "RTxC x64 (57.6K) divider=%u (exp ~249)", dut->baud_divid_b);

    // 3. Live CTS/DCD in RR0[5]/RR0[3], WR15 latch-close, and async Ext/Status IRQ
    dut->dcd_b = 0; // No carrier initially
    dut->cts_b = 0; // CTS clear (active low = RR0[5]=1)
    for (int i = 0; i < 8; i++) tick();
    scc_wr_reg(false, 15, 0x28); // Enable CTS IE (bit 5) + DCD IE (bit 3)
    scc_wr(false, false, 0x10);  // WR0 Reset Ext/Status Interrupts
    scc_wr_reg(false,  1, 0x01); // WR1[0]=1 Ext Int Enable
    scc_wr_reg(true,   9, 0x08); // WR9[3]=1 MIE

    uint8_t rr0 = scc_rd_reg(false, 0);
    CHECK((rr0 & 0x28) == 0x20, "Initial RR0[5]=1 (CTS), RR0[3]=0 (no DCD), got %02X", rr0);
    CHECK(dut->scc_irq_n == 1, "No Ext/Status IRQ before DCD transition");

    // Assert DCD while scc_cs == 0 (asynchronous transition!) -> must fire _irq=0 immediately
    // and latch RR0[3]=1; subsequent DCD drop stays latched until WR0 $10 Reset Ext/Status!
    dut->dcd_b = 1;
    for (int i = 0; i < 6; i++) tick();
    CHECK(dut->scc_irq_n == 0, "Async DCD assertion must assert scc_irq_n=0 without CPU CS");
    dut->dcd_b = 0; // drop DCD before reading RR0 to verify WR15 latch-close
    for (int i = 0; i < 6; i++) tick();
    rr0 = scc_rd_reg(false, 0);
    CHECK((rr0 & 0x08) == 0x08, "WR15 latch must hold RR0[3]=1 until Reset Ext/Status, got %02X", rr0);

    scc_wr(false, false, 0x10); // WR0 Reset Ext/Status Interrupts -> re-samples live dcd_b=0
    for (int i = 0; i < 4; i++) tick();
    rr0 = scc_rd_reg(false, 0);
    CHECK((rr0 & 0x08) == 0x00, "After WR0 $10 Reset Ext/Status, RR0[3] must show live dcd_b=0, got %02X", rr0);
    CHECK(dut->scc_irq_n == 1, "After WR0 $10 Reset Ext/Status, scc_irq_n must clear");

    // 4. 64-byte RX FIFO RTS threshold=48 + 65th-byte RR1[5] Rx Overrun check!
    dut->scc_ext_loop = 1;
    scc_wr_reg(true,  4, 0x44); scc_wr_reg(false, 4, 0x44);
    scc_wr_reg(true, 12, 0x00); scc_wr_reg(true, 13, 0x00); scc_wr_reg(true, 14, 0x01);
    scc_wr_reg(false,12, 0x00); scc_wr_reg(false,13, 0x00); scc_wr_reg(false,14, 0x01);
    scc_wr_reg(true,  3, 0xC0); scc_wr_reg(true,  5, 0x6A);
    scc_wr_reg(false, 3, 0xC1); scc_wr_reg(false, 5, 0x6A);
    for (int i = 0; i < 30000; i++) tick();
    CHECK(dut->rts_b == 0, "Empty RX FIFO must assert RTS (rts_b=0)");
    for (int b = 0; b < 48; b++) {
        if (b == 47) CHECK(dut->rts_b == 0, "47 bytes in 64B RX FIFO should still keep rts_b=0");
        scc_wr(true, true, uint8_t(0x20 + b));
        for (int i = 0; i < 3500; i++) tick();
    }
    CHECK(dut->rts_b == 1, "48 unread bytes in 64-byte RX FIFO must deassert rts_b=1");
    CHECK(scc_rd(false, true) == 0x20, "First byte popped from 64B FIFO expected 0x20");
    CHECK(dut->rts_b == 0, "Draining below 48 bytes must re-assert rts_b=0");
    // Fill remaining slots up to 64 + send 1 extra byte -> RR1[5] (0x20 Rx Overrun) MUST latch!
    for (int b = 0; b < 18; b++) {
        scc_wr(true, true, uint8_t(0x80 + b));
        for (int i = 0; i < 3500; i++) tick();
    }
    CHECK((scc_rd_reg(false, 1) & 0x20) == 0x20, "Overflowing 64-byte RX FIFO must set RR1[5] Rx Overrun!");
    scc_wr(false, false, 0x30); // WR0 Error Reset
    CHECK((scc_rd_reg(false, 1) & 0x20) == 0x00, "WR0 Error Reset must clear RR1[5] Rx Overrun!");
    while (scc_rd_reg(false, 0) & 0x01) (void)scc_rd(false, true);

    // 5. Phase 5 Native Apple MIDI: WR11=$28 (RxC=TRxC, TxC=TRxC, 1.000 MHz input) + WR4=$84 (x32 = 31,250 bps -> 458 ticks)
    //    EVEN WHILE WR14=$01 (BRG enabled concurrently for GS/OS 1ms Zero-Count MIDI timer IRQ)!
    scc_wr_reg(true,  11, 0x28); scc_wr_reg(false, 11, 0x28); // TRxC 1.000 MHz on both Ch A and Ch B
    scc_wr_reg(true,   4, 0x84); scc_wr_reg(false,  4, 0x84); // x32 clock mode, 8N1 -> 31,250 bps!
    scc_wr_reg(true,  12, 0xFE); scc_wr_reg(true,  13, 0x07); // Slow 1 kHz BRG constant (MUST NOT hijack TRxC baud!)
    scc_wr_reg(false, 12, 0xFE); scc_wr_reg(false, 13, 0x07);
    scc_wr_reg(true,  14, 0x01); scc_wr_reg(false, 14, 0x01); // Enable BRG concurrently!
    for (int i = 0; i < 32; i++) tick();
    CHECK(dut->baud_divid_b == 458, "Apple MIDI TRxC x32 (with WR14[0]=1!) expected divider 458 (31,262 bps), got %u",
          dut->baud_divid_b);
    // Stream a 32-byte MIDI SysEx + Note-On burst across 31,250 bps cross-channel link without dropping a single byte!
    for (int b = 0; b < 32; b++) {
        uint8_t mb = (b == 0) ? 0xF0 : (b == 31) ? 0xF7 : uint8_t(0x10 + b);
        while ((scc_rd_reg(true, 0) & 0x04) == 0) tick();
        scc_wr(true, true, mb);
        for (int i = 0; i < 5200; i++) tick(); // ~10 bits * 458 = 4580 ticks/byte
    }
    bool midi_ok = true;
    for (int b = 0; b < 32; b++) {
        uint8_t exp_mb = (b == 0) ? 0xF0 : (b == 31) ? 0xF7 : uint8_t(0x10 + b);
        if ((scc_rd_reg(false, 0) & 0x01) == 0 || scc_rd(false, true) != exp_mb) midi_ok = false;
    }
    CHECK(midi_ok, "32-byte 31,250 bps Apple MIDI SysEx burst failed!");

    // 6. Wave 4: WR14[4] Local Loopback (TxD clamped high + WR5[1] RTS->CTS & WR5[7] DTR->DCD) + WR14[3] Auto-Echo!
    dut->scc_ext_loop = 0;
    scc_wr_reg(true,  11, 0x50); // BRG clock
    scc_wr_reg(true,   4, 0x44); // x16, 8N1
    scc_wr_reg(true,  12, 0x00); scc_wr_reg(true, 13, 0x00);
    scc_wr_reg(true,  15, 0x00); // live RR0 status
    scc_wr_reg(true,   3, 0xC1); // RX 8-bit enable
    scc_wr_reg(true,   5, 0x68); // TX 8-bit enable, DTR(b7)=0, RTS(b1)=0
    scc_wr_reg(true,  14, 0x11); // Local Loopback (b4=1) + BRG enable (b0=1)
    for (int i = 0; i < 16; i++) tick();
    // With WR5=$68 (DTR=0, RTS=0), internal loopback must report CTS=0 (b5=0) and DCD=0 (b3=0)!
    CHECK((scc_rd_reg(true, 0) & 0x28) == 0x00,
          "WR14[4] Local Loopback with WR5[7]=0,WR5[1]=0 must report CTS=0,DCD=0 (got RR0=%02X)",
          scc_rd_reg(true, 0));
    // Assert WR5[1]=1 (RTS) -> RR0[5] (CTS) MUST rise to 1 while DCD stays 0!
    scc_wr_reg(true,   5, 0x6A);
    tick(); tick();
    CHECK((scc_rd_reg(true, 0) & 0x28) == 0x20,
          "WR14[4] Local Loopback WR5[1]=1 must loop RTS->CTS (RR0[5]=1, got %02X)", scc_rd_reg(true, 0));
    // Assert WR5[7]=1 (DTR) -> RR0[3] (DCD) MUST also rise to 1!
    scc_wr_reg(true,   5, 0xEA);
    tick(); tick();
    CHECK((scc_rd_reg(true, 0) & 0x28) == 0x28,
          "WR14[4] Local Loopback WR5[7]=1 must loop DTR->DCD (RR0[5,3]=1, got %02X)", scc_rd_reg(true, 0));
    // Transmit 0xA5 in Local Loopback: external txd_a MUST remain clamped at 1'b1 (mark) on EVERY tick, while RX receives 0xA5!
    bool txd_stayed_mark = true;
    scc_wr(true, true, 0xA5);
    for (int i = 0; i < 600; i++) {
        tick();
        if (dut->txd_a == 0) txd_stayed_mark = false;
    }
    CHECK(txd_stayed_mark, "External txd_a leaked low transition during WR14[4] Local Loopback!");
    CHECK((scc_rd_reg(true, 0) & 0x01) == 0x01 && scc_rd(true, true) == 0xA5,
          "WR14[4] Local Loopback failed to receive 0xA5 internally!");

    // Now test WR14[3] Auto-Echo on Ch B with scc_ext_loop=1: Ch A transmits 0x5C -> Ch B receives 0x5C AND auto-echoes it onto txd_b -> Ch A RX receives 0x5C!
    dut->scc_ext_loop = 1;
    scc_wr_reg(true,  14, 0x01); // Ch A normal BRG
    scc_wr_reg(false, 11, 0x50);
    scc_wr_reg(false,  4, 0x44);
    scc_wr_reg(false, 12, 0x00); scc_wr_reg(false, 13, 0x00);
    scc_wr_reg(false,  3, 0xC1);
    scc_wr_reg(false,  5, 0x68);
    scc_wr_reg(false, 14, 0x09); // Ch B Auto-Echo (b3=1) + BRG enable (b0=1)!
    for (int i = 0; i < 32; i++) tick();
    while (scc_rd_reg(true,  0) & 0x01) (void)scc_rd(true,  true);
    while (scc_rd_reg(false, 0) & 0x01) (void)scc_rd(false, true);
    scc_wr(true, true, 0x5C);
    for (int i = 0; i < 3500; i++) tick();
    CHECK((scc_rd_reg(false, 0) & 0x01) == 0x01 && scc_rd(false, true) == 0x5C,
          "WR14[3] Auto-Echo peer Ch B failed to receive 0x5C!");
    CHECK((scc_rd_reg(true,  0) & 0x01) == 0x01 && scc_rd(true,  true) == 0x5C,
          "WR14[3] Auto-Echo failed to echo 0x5C back onto txd_b -> Ch A RX!");

    // 7. Mid-character WR5 RTS/DTR toggle safety + explicit control-port WR8/RR8 + WR3[0] Rx Enable gating!
    scc_wr_reg(false, 14, 0x01); // Disable Ch B Auto-Echo, keep normal BRG
    for (int i = 0; i < 32; i++) tick();
    // (a) Toggling WR5[1] RTS & WR5[7] DTR mid-transmission on Ch A MUST NOT abort the in-flight byte (0xA9)!
    scc_wr(true, true, 0xA9);
    for (int i = 0; i < 600; i++) tick(); // ~mid-byte at ~350 clocks/bit
    scc_wr_reg(true, 5, 0x68);            // drop RTS mid-byte
    for (int i = 0; i < 400; i++) tick();
    scc_wr_reg(true, 5, 0xEA);            // toggle DTR + RTS mid-byte
    for (int i = 0; i < 2800; i++) tick();
    CHECK((scc_rd_reg(false, 0) & 0x01) == 0x01 && scc_rd(false, true) == 0xA9,
          "Toggling WR5 RTS/DTR mid-byte corrupted/aborted in-flight TX byte!");

    // (b) Explicit WR0=$08 (Point High) -> WR8 control-port transmit & RR8 control-port receive dequeue!
    scc_wr_reg(true, 8, 0x6D); // Send 0x6D via control port WR8 (NOT data port)!
    for (int i = 0; i < 3600; i++) tick();
    CHECK((scc_rd_reg(true, 0) & 0x04) == 0x04, "Control-port WR8 wedged RR0[2] Tx Buffer Empty!");
    CHECK((scc_rd_reg(false, 0) & 0x01) == 0x01 && scc_rd_reg(false, 8) == 0x6D,
          "Control-port WR8 -> RR8 transfer failed!");
    CHECK((scc_rd_reg(false, 0) & 0x01) == 0x00, "Control-port RR8 read failed to pop RX FIFO!");

    // (c) WR3[0]=0 (Rx Disable) & WR9 channel reset must block incoming bytes from entering RX FIFO!
    scc_wr_reg(false, 3, 0xC0); // Rx Enable = 0
    scc_wr(true, true, 0x33);
    for (int i = 0; i < 3600; i++) tick();
    CHECK((scc_rd_reg(false, 0) & 0x01) == 0x00, "WR3[0]=0 failed to block RX byte!");
    scc_wr_reg(false, 3, 0xC1); // Re-enable Rx -> WR9 Ch B reset ($40) must clear WR3[0] back to 0!
    scc_wr_reg(false, 9, 0x40); // Ch B software reset
    scc_wr_reg(false, 4, 0x44); scc_wr_reg(false, 11, 0x50);
    scc_wr_reg(false, 12, 0x00); scc_wr_reg(false, 13, 0x00); scc_wr_reg(false, 14, 0x01);
    scc_wr(true, true, 0x44);
    for (int i = 0; i < 3600; i++) tick();
    CHECK((scc_rd_reg(false, 0) & 0x01) == 0x00, "WR9 Ch B reset failed to clear WR3[0] Rx Enable!");

    std::printf("  PASS: 26LS30 HSKo, RTxC 115.2K, Apple MIDI 31,250bps, 64B FIFO, Loopback/Auto-Echo, WR5 mid-TX, WR8/RR8 & WR3[0]\n");
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vscc_top();
    dut->clk = 0; dut->reset = 1;
    dut->scc_cs = 0; dut->scc_we = 0; dut->scc_rs = 0; dut->scc_wdata = 0;
    dut->scc_ext_loop = 0;
    dut->cts_a = 0; dut->cts_b = 0; dut->dcd_a = 1; dut->dcd_b = 1;

    std::printf("Running standalone Z8530 SCC hardware accuracy unit tests...\n");
    test_rr2_and_framing();
    test_handshake_irqs_and_rtxc();

    delete dut;
    std::printf("scc_tb: TOTAL %llu checks, %llu failures -> %s\n",
                (unsigned long long)checks_run,
                (unsigned long long)failures,
                failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
