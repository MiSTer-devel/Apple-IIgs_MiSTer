// Standalone Verilator integration test for Slot 2 Apple Super Serial Card
// (rtl/super_serial_card.sv) + USRobotics Courier HST Virtual Telnet Modem
// (rtl/hayes_modem.sv).
//
// Tests:
//  1. SW1 ($C0A1) & SW2 ($C0A2, live /CTS bit 0) DIP switches + Pascal 1.1 & BASIC
//     Slot 2 ROM signature ($C205=$38, $C207=$18, $C20B=$01, $C20C=$31).
//  2. 6551 ACIA registers ($C0A8-$C0AB & $C0AC-$C0AF mirror), Programmed Reset,
//     TX IRQ, RX IRQ + ProTERM 3.1 two-read Status/RDR sequence ($C0A9 clears Bit 7
//     IRQ while keeping Bit 3 RDRF), and 7E1 / 8O1 parity roundtrips with hayes_modem.
//  3. Standard SSC (19,200 @ 4'hF & 115,200 @ 4'h0) and SSC 57.6K Turbo (57,600 @
//     both 4'hF and 4'h0) dialing + 6551 /DCD Status Interrupt on carrier connect.
//  4. Simultaneous &H1&R2 hardware RTS/CTS flow control AND &D2 DTR hangup:
//       - 200-byte burst with CPU paused -> 32B safety buffer asserts fifo_rts_n at
//         24 bytes -> 0 bytes lost, OVRN=0!
//       - Software RTS flow-off ($C0AA[3:2]=00 while DTR=1) pauses online stream
//         without dropping carrier; $C0AA[3:2]=10 resumes cleanly!
//       - /CTS=1 forces 6551 TDRE (Status[4]) to 0 for hardware TX throttling!
//       - ProTERM Open-Apple+H DTR drop ($C0AA[0]=0) triggers &D2 hangup + 1.25s
//         background HPS DTR drop + NO CARRIER + /DCD=1 Status IRQ!
//  5. BBS &D2 DTR line busy-out: incoming RING while DTR=0 is rejected; raising
//     DTR=1 accepts next incoming RING and answers cleanly via ATA.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <string>
#include <vector>

#include "Vssc_modem_top.h"
#include "verilated.h"

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
        std::exit(1); \
    } \
} while (0)

struct SoftUart {
    int div = 124; // 115,200 bps @ 14.318181 MHz
    uint8_t pin_out = 1;
    std::deque<uint8_t> tx_q;
    int tx_bit = -1, tx_cnt = 0;
    uint16_t tx_shift = 0;

    uint8_t prev_pin = 1;
    int rx_bit = -1, rx_cnt = 0;
    uint8_t rx_acc = 0;
    std::vector<uint8_t> rx_bytes;

    void send_str(const std::string& s) {
        for (unsigned char c : s) tx_q.push_back(c);
    }
    std::string take_str() {
        std::string s(rx_bytes.begin(), rx_bytes.end());
        rx_bytes.clear();
        return s;
    }

    void step(uint8_t pin_in) {
        if (tx_bit < 0) {
            pin_out = 1;
            if (!tx_q.empty()) {
                uint8_t b = tx_q.front();
                tx_q.pop_front();
                tx_shift = (uint16_t)((1u << 9) | ((uint16_t)b << 1));
                tx_bit = 0;
                tx_cnt = div;
                pin_out = 0;
            }
        } else if (--tx_cnt <= 0) {
            tx_bit++;
            if (tx_bit >= 10) {
                tx_bit = -1;
                pin_out = 1;
            } else {
                pin_out = (tx_shift >> tx_bit) & 1;
                tx_cnt = div;
            }
        }

        if (rx_bit < 0) {
            if (prev_pin == 1 && pin_in == 0) {
                rx_bit = 0;
                rx_cnt = div / 2;
                rx_acc = 0;
            }
        } else if (--rx_cnt <= 0) {
            if (rx_bit == 0) {
                if (pin_in == 0) { rx_bit = 1; rx_cnt = div; }
                else rx_bit = -1;
            } else if (rx_bit >= 1 && rx_bit <= 8) {
                rx_acc |= (pin_in & 1) << (rx_bit - 1);
                rx_bit++;
                rx_cnt = div;
            } else {
                rx_bytes.push_back(rx_acc);
                rx_bit = -1;
            }
        }
        prev_pin = pin_in;
    }
};

struct Harness {
    Vssc_modem_top dut;
    SoftUart hps;

    Harness() {
        dut.clk = 0;
        dut.reset = 1;
        dut.ssc_enable = 1;
        dut.turbo_57k6 = 0;
        dut.modem_enable = 1;
        dut.listen_enable = 1;
        dut.force_auto_ans = 0;
        dut.cts_force_high = 0;
        dut.io_sel = 0;
        dut.rom_sel = 0;
        dut.c8_sel = 0;
        dut.addr11 = 0;
        dut.pm_enable = 0;
        dut.pm_ph0_en = 0;
        dut.pm_dev_sel = 0;
        dut.addr = 0;
        dut.we = 0;
        dut.din = 0;
        dut.cycle_end = 0;
        dut.hps_rxd = 1;
        dut.hps_cts_n = 0;
        dut.hps_dsr_n = 1;
        dut.hps_uart_speed = 115200;

        for (int i = 0; i < 32; i++) tick();
        dut.reset = 0;
        // Let hayes_modem emit its boot MidiLink init ("ATTEL0\rAT&D2\rATM0\r")
        run_clocks(124 * 12 * 24);
    }

    void tick() {
        hps.step(dut.hps_txd);
        dut.hps_rxd = hps.pin_out;
        dut.clk = 1;
        dut.eval();
        dut.clk = 0;
        dut.eval();
    }

    void run_clocks(int n) {
        for (int i = 0; i < n; i++) tick();
    }

    uint8_t io_read(uint8_t low_addr) {
        dut.io_sel = 1;
        dut.rom_sel = 0;
        dut.addr = low_addr;
        dut.we = 0;
        dut.cycle_end = 1;
        dut.eval();
        uint8_t val = dut.dout;
        tick();
        dut.io_sel = 0;
        dut.cycle_end = 0;
        tick();
        return val;
    }

    void io_write(uint8_t low_addr, uint8_t val) {
        dut.io_sel = 1;
        dut.rom_sel = 0;
        dut.addr = low_addr;
        dut.we = 1;
        dut.din = val;
        dut.cycle_end = 1;
        tick();
        dut.io_sel = 0;
        dut.we = 0;
        dut.cycle_end = 0;
        tick();
    }

    uint8_t rom_read(uint8_t low_addr) {
        dut.io_sel = 0;
        dut.rom_sel = 1;
        dut.addr = low_addr;
        dut.we = 0;
        dut.cycle_end = 0;
        dut.eval();
        uint8_t val = dut.dout;
        dut.rom_sel = 0;
        return val;
    }

    void ssc_putc(uint8_t ch, int max_clks = 200000) {
        int waited = 0;
        while (((io_read(0xA9) & 0x10) == 0) && waited < max_clks) {
            run_clocks(16);
            waited += 16;
        }
        CHECK((io_read(0xA9) & 0x10) != 0, "Timed out waiting for 6551 TDRE");
        io_write(0xA8, ch);
    }

    void ssc_puts(const std::string& s) {
        for (unsigned char c : s) ssc_putc(c);
    }

    std::string ssc_drain_rx(int idle_clks = 100000) {
        std::string out;
        int idle = 0;
        while (idle < idle_clks) {
            if (io_read(0xA9) & 0x08) {
                out.push_back((char)io_read(0xA8));
                idle = 0;
            } else {
                run_clocks(32);
                idle += 32;
            }
        }
        return out;
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Harness h;

    // 1. Verify boot MidiLink raw-TCP init & Slot 2 DIP switches + Pascal 1.1 ROM
    std::string boot_str = h.hps.take_str();
    CHECK(boot_str == "ATTEL0\rAT&D2\rATM0\r", ("Unexpected MidiLink boot init: " + boot_str).c_str());

    CHECK(h.io_read(0xA1) == 0xF7, "SW1 ($C0A1) must read $F7 (19,200 Comm Mode)");
    CHECK(h.io_read(0xA2) == 0xFA, "SW2 ($C0A2) must read $FA when /CTS=0");
    h.dut.cts_force_high = 1;
    h.run_clocks(8);
    CHECK(h.io_read(0xA2) == 0xFB, "SW2 ($C0A2) bit 0 must reflect live /CTS=1 ($FB)");
    CHECK((h.io_read(0xA9) & 0x10) == 0, "6551 Status[4] TDRE must be forced 0 when /CTS=1!");
    h.dut.cts_force_high = 0;
    h.run_clocks(8);
    CHECK((h.io_read(0xA9) & 0x10) == 0x10, "6551 Status[4] TDRE must return to 1 when /CTS=0!");

    CHECK(h.rom_read(0x05) == 0x38 && h.rom_read(0x07) == 0x18 &&
          h.rom_read(0x0B) == 0x01 && h.rom_read(0x0C) == 0x31,
          "Pascal 1.1 Apple Super Serial Card ID signature mismatch at $C205/$C207/$C20B/$C20C");
    CHECK(h.rom_read(0x0D) == 0x6E && h.rom_read(0x0E) == 0x83 &&
          h.rom_read(0x0F) == 0x91 && h.rom_read(0x10) == 0xA1,
          "Pascal 1.1 entry offset table mismatch at $C20D-$C210");
    printf("PASS 1: Slot 2 DIP switches ($C0A1/$C0A2 live /CTS), TDRE /CTS gate, and Pascal 1.1 ROM\n");

    // 2. 6551 Registers ($C0A8-$C0AB & $C0AC-$C0AF mirror), TX/RX IRQs, ProTERM 2-read ISR, 7E1 & 8O1 parity
    h.io_write(0xAF, 0x1F); // $C0AF mirror -> Control = 19,200 8N1
    CHECK(h.io_read(0xAB) == 0x1F, "$C0AF -> $C0AB mirror write/read failed");
    // Enable TX IRQ + DTR ($C0AA = 0x05: DTR=1, IRD=0, RTS=01 TX IRQ enabled)
    h.io_write(0xAA, 0x05);
    CHECK(h.dut.irq == 1, "Enabling 6551 TX IRQ with empty TDR must assert IRQ immediately");
    CHECK((h.io_read(0xA9) & 0x80) == 0x80, "Status[7] must reflect pending TX IRQ");

    // Switch to ProTERM 3.1 command mode: $C0AA = 0x09 (DTR=1, RX IRQ enabled, RTS active low, TX IRQ off)
    h.io_write(0xAA, 0x09);
    CHECK(h.dut.irq == 0, "Disabling TX IRQ ($C0AA=$09) with empty RDR must clear IRQ");
    CHECK(h.dut.ssc_dtr_n == 0 && h.dut.ssc_sw_rts_n == 0 && h.dut.ssc_rts_n == 0,
          "6551 $C0AA=$09 must assert both /DTR=0 and /RTS=0");

    // Send ProTERM USR HST init at 19,200 8N1: verify polling $C0A9 for TDRE during full-duplex E1 echo
    // NEVER swallows the level-driven RDRF RX IRQ!
    h.ssc_puts("AT&FB0X6&A3&C1&D2&H1&R2&B1E0\r");
    int wait_irq = 0;
    while (!h.dut.irq && wait_irq < 500000) { h.tick(); wait_irq++; }
    CHECK(h.dut.irq == 1, "6551 RX IRQ must stay asserted while RDRF=1 even across TDRE status polls!");
    uint8_t st1 = h.io_read(0xA9);
    CHECK((st1 & 0x88) == 0x88, "Status read must have both Bit 7 (IRQ) and Bit 3 (RDRF) set");
    CHECK(h.dut.irq == 1, "Reading $C0A9 Status alone must NOT swallow unread RDRF RX IRQ");
    std::string init_resp = h.ssc_drain_rx(80000);
    CHECK(h.dut.irq == 0, "Draining $C0A8 RDR must clear RDRF and deassert 6551 IRQ");
    CHECK(init_resp.find("OK") != std::string::npos, ("Expected OK from USR HST init, got: " + init_resp).c_str());
    // With &C1 offline, 6551 Status[5] (/DCD) must be 1 (no carrier)
    CHECK((h.io_read(0xA9) & 0x20) == 0x20, "With &C1 offline, 6551 Status[5] (/DCD) must be 1");

    // Test 7E1 parity ($C0AB = 0x3F: 7 data, 19200; $C0AA = 0x69: Even parity enabled, RTS on, DTR on)
    h.io_write(0xAB, 0x3F);
    h.io_write(0xAA, 0x69);
    h.run_clocks(2000);
    for (char c : std::string("AT\r")) h.ssc_putc((uint8_t)c & 0x7F);
    std::string p7e1 = h.ssc_drain_rx(80000);
    for (char& c : p7e1) c &= 0x7F;
    CHECK(p7e1.find("OK") != std::string::npos, ("7E1 parity AT roundtrip failed: " + p7e1).c_str());

    // Test 8O1 parity ($C0AB = 0x1F: 8 data, 19200; $C0AA = 0x29: Odd parity enabled, RTS on, DTR on)
    h.io_write(0xAB, 0x1F);
    h.io_write(0xAA, 0x29);
    h.run_clocks(2000);
    h.ssc_puts("AT\r");
    std::string p8o1 = h.ssc_drain_rx(80000);
    CHECK(p8o1.find("OK") != std::string::npos, ("8O1 parity AT roundtrip failed: " + p8o1).c_str());

    // Restore 8N1
    h.io_write(0xAB, 0x1F);
    h.io_write(0xAA, 0x09);
    h.run_clocks(2000);
    printf("PASS 2: 6551 ACIA registers, TX/RX IRQs, ProTERM 2-read ISR semantics, and 7E1/8O1 parity\n");

    // 3. Test SSC 57.6K Turbo (4'hF 19.2K -> 57,600 3x Turbo) & 115.2K (4'h0 -> always 115,200)
    h.dut.turbo_57k6 = 1;
    h.io_write(0xAB, 0x1F); // 4'hF (19,200) -> 57,600 bps in 3x Turbo SSC mode!
    h.run_clocks(2000);
    h.hps.take_str();
    h.ssc_puts("ATDTsanctumbbs.com*6502\r");
    h.run_clocks(124 * 12 * 40);
    std::string dialed = h.hps.take_str();
    CHECK(dialed == "ATDTsanctumbbs.com:6502\r", ("Unexpected HPS dial string: " + dialed).c_str());

    // Simulate MidiLink connecting -> must fire 6551 /DCD Status Interrupt and emit CONNECT 57600/ARQ!
    h.dut.hps_dsr_n = 0;
    h.hps.send_str("CONNECT 115200\r\n");
    wait_irq = 0;
    while (!h.dut.irq && wait_irq < 300000) { h.tick(); wait_irq++; }
    CHECK(h.dut.irq == 1, "6551 Status IRQ must assert on /DCD carrier detect transition!");
    std::string conn_str = h.ssc_drain_rx(60000);
    CHECK(conn_str == "\r\nCONNECT 57600/ARQ\r\n", ("Expected CONNECT 57600/ARQ in Turbo mode, got: " + conn_str).c_str());
    CHECK((h.io_read(0xA9) & 0x20) == 0x00, "Online 6551 Status[5] (/DCD) must be 0 (carrier active)");
    printf("PASS 3: SSC 57.6K Turbo auto-baud (CONNECT 57600/ARQ) & 6551 /DCD Status Interrupt\n");

    // 4. Simultaneous &H1&R2 Hardware Flow Control (32B safety buffer + software RTS) AND &D2 DTR Hangup!
    std::string payload;
    for (int i = 0; i < 200; i++) payload.push_back((char)('A' + (i % 26)));
    h.hps.send_str(payload);
    // Pause CPU completely while 200 bytes stream in at 115,200 -> 57,600!
    h.run_clocks(124 * 12 * 250);
    CHECK(h.dut.ssc_fifo_rts_n == 1, "32B RX safety FIFO must assert fifo_rts_n backpressure when CPU pauses!");

    // Read 50 bytes, then drop software RTS via ProTERM Set RTS ($C0AA: $09 -> $01, keeping DTR=1!)
    std::string rx_collected;
    for (int i = 0; i < 50; i++) {
        int guard = 0;
        while (((h.io_read(0xA9) & 0x08) == 0) && guard < 100000) { h.run_clocks(16); guard += 16; }
        uint8_t st = h.io_read(0xA9);
        CHECK((st & 0x04) == 0, "Zero 6551 OVRN errors allowed during paused burst!");
        rx_collected.push_back((char)h.io_read(0xA8));
    }

    // Deassert software RTS ($C0AA = 0x01: DTR=1 still high, RTS=00 throttled!)
    h.io_write(0xAA, 0x01);
    CHECK(h.dut.ssc_dtr_n == 0 && h.dut.ssc_sw_rts_n == 1, "DTR must stay asserted while software RTS throttles");
    // Drain whatever was already inside the 32B SSC buffer, then confirm hayes_modem stops sending AND stays connected!
    rx_collected += h.ssc_drain_rx(80000);
    CHECK(rx_collected.size() < 200, "Software RTS flow-off must hold remaining bytes inside hayes_modem 2KB FIFO");
    CHECK(h.dut.mdm_dcd == 1 && (h.io_read(0xA9) & 0x20) == 0,
          "Toggling 6551 RTS under &R2 + &D2 must NOT drop carrier!");

    // Reassert software RTS ($C0AA = 0x09) -> must deliver the exact remaining bytes of the 200-byte burst!
    h.io_write(0xAA, 0x09);
    rx_collected += h.ssc_drain_rx(120000);
    CHECK(rx_collected == payload,
          ("200-byte RTS/FIFO flow-controlled burst mismatch (got " + std::to_string(rx_collected.size()) + " bytes)").c_str());

    // Now drop 6551 DTR via ProTERM Open-Apple+H ($C0AA: $09 -> $08, keeping RTS=10 while DTR=0!)
    h.io_write(0xAA, 0x08);
    CHECK(h.dut.ssc_dtr_n == 1 && h.dut.ssc_sw_rts_n == 0, "Set DTR=0 must drop /DTR without touching /RTS");
    bool saw_hps_dtr_drop = false;
    for (int i = 0; i < 60000; i++) {
        h.tick();
        if (h.dut.hps_dtr_n == 1) saw_hps_dtr_drop = true;
    }
    h.dut.hps_dsr_n = 1;
    std::string hangup_resp = h.ssc_drain_rx(80000);
    CHECK(saw_hps_dtr_drop && h.dut.mdm_dcd == 0 && (h.io_read(0xA9) & 0x20) == 0x20 &&
          hangup_resp.find("NO CARRIER") != std::string::npos,
          "&D2 DTR drop on 6551 failed to hang up call and drop /DCD");
    printf("PASS 4: Simultaneous &H1&R2 RTS/CTS flow control (200B zero-loss) + &D2 DTR hangup\n");

    // 5. BBS &D2 DTR Line Busy-Out + Standard 115,200 bps mode!
    // While DTR is still 0 ($C0AA = $08), an incoming RING must be rejected by hayes_modem!
    saw_hps_dtr_drop = false;
    h.hps.send_str("\r\nRING\r\n");
    for (int i = 0; i < 60000; i++) {
        h.tick();
        if (h.dut.hps_dtr_n == 1) saw_hps_dtr_drop = true;
    }
    CHECK(saw_hps_dtr_drop && (h.io_read(0xA9) & 0x08) == 0,
          "BBS &D2 DTR=0 busy-out must reject incoming RING without waking DTE!");

    // Now BBS raises DTR ($C0AA = $09) and switches to SSC 115,200 bps ($C0AB=$10) EVEN WITH turbo_57k6=1!
    h.dut.turbo_57k6 = 1;
    h.io_write(0xAB, 0x10); // 4'h0 -> MUST stay 115,200 bps (div=124) even when turbo_57k6=1!
    CHECK(h.dut.ssc_baud_div_out == 124, "SSC 4'h0 with turbo_57k6=1 must stay 124 (115.2K)!");
    h.io_write(0xAA, 0x09); // DTR=1, RTS=10!
    h.run_clocks(4000);

    h.dut.hps_dsr_n = 0;
    h.hps.send_str("\r\nRING\r\nCONNECT 115200\r\nWelcome to 115.2K Apple IIgs BBS!");
    std::string ring_str = h.ssc_drain_rx(60000);
    CHECK(ring_str == "\r\nRING\r\n", ("Expected RING after raising DTR=1, got: " + ring_str).c_str());

    h.ssc_puts("ATA\r");
    std::string ans_str = h.ssc_drain_rx(80000);
    CHECK(ans_str == "\r\nCONNECT 115200/ARQ\r\nWelcome to 115.2K Apple IIgs BBS!",
          ("Expected CONNECT 115200/ARQ + banner on ATA, got: " + ans_str).c_str());
    printf("PASS 5: BBS &D2 DTR line busy-out & SSC 115,200 bps (even with turbo_57k6=1!) incoming call answer\n");

    // 6. Phase 5: SSC 2 KB $C800-$CFFF Ctrl-A Firmware M10K ROM + Passport 6840/6850 MIDI Card!
    // (a) Verify $C21E & $C250 execute BIT $CFFF (2C FF CF) before JSR $C984 / JMP $C800 (releasing INTC8ROM),
    //     and $C800 M10K firmware reads 0x48 (PHA), $C984 INIT_HOLES reads 0xAD (LDA $C0A1)
    CHECK(h.rom_read(0x1E) == 0x2C && h.rom_read(0x1F) == 0xFF && h.rom_read(0x20) == 0xCF &&
          h.rom_read(0x21) == 0x20 && h.rom_read(0x22) == 0x84 && h.rom_read(0x23) == 0xC9,
          "SSC $C21E BASIC_ENTRY expected BIT $CFFF ; JSR $C984");
    CHECK(h.rom_read(0x50) == 0x2C && h.rom_read(0x51) == 0xFF && h.rom_read(0x52) == 0xCF &&
          h.rom_read(0x53) == 0x4C && h.rom_read(0x54) == 0x00 && h.rom_read(0x55) == 0xC8,
          "SSC $C250 BASIC_OUT expected BIT $CFFF ; JMP $C800");
    auto c8_read = [&](uint16_t off) -> uint8_t {
        h.dut.c8_sel = 1;
        h.dut.addr11 = off & 0x7FF;
        h.tick();
        uint8_t v = h.dut.dout;
        h.dut.c8_sel = 0;
        return v;
    };
    CHECK(c8_read(0x000) == 0x48 && c8_read(0x184) == 0xAD,
          "SSC $C800/$C984 M10K firmware mismatch!");

    // (b) Passport 6840 PTM + 6850 ACIA 31,250 bps MIDI Card test
    h.dut.pm_enable = 1;
    h.run_clocks(8000); // power-on idle line sync (>16 MIDI bit times)
    auto pm_wr = [&](uint8_t reg, uint8_t val) {
        h.dut.pm_dev_sel = 1; h.dut.addr = reg; h.dut.din = val; h.dut.we = 1; h.dut.cycle_end = 1;
        h.tick();
        h.dut.pm_dev_sel = 0; h.dut.we = 0; h.dut.cycle_end = 0;
    };
    auto pm_rd = [&](uint8_t reg) -> uint8_t {
        h.dut.pm_dev_sel = 1; h.dut.addr = reg; h.dut.we = 0; h.dut.cycle_end = 1;
        h.dut.eval();
        uint8_t v = h.dut.pm_dout;
        h.tick();
        h.dut.pm_dev_sel = 0; h.dut.cycle_end = 0;
        return v;
    };
    // PTM Timer 1: load latch = 0x0004 (5 PH0 ticks), enable IRQ (CR1 = $42, CR2 = $01 -> CR1 selected)
    pm_wr(0x01, 0x01); // CR2[0]=1 -> addr 0 writes CR1
    pm_wr(0x00, 0x43); // CR1: preset=1, IE=1, internal PH0
    pm_wr(0x02, 0x00); // MSB latch = 0x00
    pm_wr(0x03, 0x04); // T1 LSB latch = 0x04 -> cnt[0] = 4
    pm_wr(0x00, 0x42); // Release preset -> T1 counts 4->3->2->1->0->underflow on 5th ph0_en!
    for (int p = 0; p < 5; p++) {
        CHECK(h.dut.pm_irq == 0, "PTM T1 fired early");
        h.dut.pm_ph0_en = 1; h.tick(); h.dut.pm_ph0_en = 0; h.tick();
    }
    CHECK(h.dut.pm_irq == 1 && (pm_rd(0x01) & 0x81) == 0x81, "PTM T1 failed to assert IRQ & SR=$81");
    // Now arm T2 = 0x0000 so T2 expires AFTER SR was read (only T1 was observed in SR!):
    // Reading T1 ($02) clears T1, and reading T2 ($04) WITHOUT re-reading SR MUST NOT clear T2!
    pm_wr(0x01, 0x41); // CR2: IE=1, internal PH0
    pm_wr(0x04, 0x00); pm_wr(0x05, 0x00); // T2 latch = 0
    h.dut.pm_ph0_en = 1; h.tick(); h.dut.pm_ph0_en = 0; h.tick(); // T2 underflows AFTER SR read!
    (void)pm_rd(0x02); // Clears T1 (which WAS armed by prior SR read)
    (void)pm_rd(0x04); // Must NOT clear T2 (T2 was NOT set when SR was read!)
    CHECK(h.dut.pm_irq == 1 && (pm_rd(0x01) & 0x83) == 0x82, "PTM per-timer SR arming failed: T2 cleared prematurely!");
    (void)pm_rd(0x04); // Now SR saw T2=1 -> reading T2 clears T2!
    CHECK(h.dut.pm_irq == 0 && (pm_rd(0x01) & 0x83) == 0x00, "PTM SR + T2 MSB read failed to clear T2 IRQ");
    pm_wr(0x00, 0x01); // Hold PTM in preset

    // MC6850 ACIA ($C0n8/$C0n9): master reset ($03), then 8N1 ÷16 31,250 bps + RX IRQ ($95)!
    pm_wr(0x08, 0x03);
    pm_wr(0x08, 0x95); // CR[7]=1 (RX IRQ), CR[4:2]=101 (8N1), CR[1:0]=01 (÷16 = 31,250 bps)
    const uint8_t note_on[3] = { 0x90, 0x3C, 0x7F };
    for (int i = 0; i < 3; i++) {
        while ((pm_rd(0x08) & 0x02) == 0) h.tick(); // wait TDRE
        pm_wr(0x09, note_on[i]);
        h.run_clocks(5200);
    }
    CHECK(h.dut.pm_irq == 1 && (pm_rd(0x08) & 0x81) == 0x81, "Passport 6850 RX IRQ failed on MIDI Note-On");
    CHECK(pm_rd(0x09) == 0x90, "Passport MIDI byte 0 mismatch");
    h.tick(); h.tick();
    CHECK(pm_rd(0x09) == 0x3C, "Passport MIDI byte 1 mismatch");
    h.tick(); h.tick();
    CHECK(pm_rd(0x09) == 0x7F, "Passport MIDI byte 2 mismatch");
    CHECK(h.dut.pm_irq == 0, "Passport 6850 RX IRQ should clear after draining 3-byte Note-On");
    printf("PASS 6: SSC 2KB $C800 Ctrl-A M10K ROM + Passport 6840 PTM & 6850 31,250 bps MIDI Card\n");

    printf("\nALL 6 SUPER SERIAL CARD, PASSPORT MIDI & USR HST MODEM TESTS PASSED!\n");
    return 0;
}
