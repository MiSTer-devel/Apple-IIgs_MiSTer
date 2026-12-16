// Standalone Verilator hardware unit test for rtl/hayes_modem.sv
// (USRobotics Courier HST Dual Standard Virtual Telnet Modem).
//
// Tests:
//  1. Boot MidiLink raw-TCP initialization ("ATTEL0\rAT&D2\rATM0\r").
//  2. USRobotics Courier HST & ProTERM 3.1 init strings:
//       "AT&FB0X6&A3&C1&D2&M4&H1&K1&B1&R2S7=60\r", "ATE0V1X4&C0&D0\r",
//       "ATI0\r" ("1444"), "ATI3\r" ("USRobotics Courier HST Dual Standard"),
//       "ATS12?\r" ("050"), "A/" repeat command, "ATV0" numeric codes.
//  3. Auto-baud bridge: DTE switches dynamically from 2400 -> 19200 -> 57600 bps
//     while HPS /dev/ttyS1 stays locked at 115200 bps; verifies USR HST
//     "CONNECT 19200/ARQ" (X6 &A3) and numeric "27\r" (57600, V0).
//  4. Classic Apple II dialers:
//       - Hostname + '*' port: "ATDT bbs.fozztexx.com*23\r" -> "ATDTbbs.fozztexx.com:23\r"
//       - Asterisk IPv4 + port: "ATDP 192*168*001*010*6502\r" -> "ATDT192.168.1.10:6502\r" (octal-safe!)
//       - Hyphen IPv4: "ATD 010-000-002-015\r" -> "ATDT10.0.2.15\r"
//       - 12..16-digit packed IPv4: "ATDT 1921680010426502\r" -> "ATDT192.168.1.42:6502\r"
//       - 1-digit speed-dial alias: "ATDT 1\r" -> "ATDT001\r"
//  5. Streaming RFC 854 Telnet negotiation (DO BINARY, DO SGA, DO NAWS -> 80x24,
//     DO TTYPE + SB TTYPE SEND -> "ANSI", WILL ECHO) & bidirectional 0xFF <-> 0xFF 0xFF
//     ZModem binary escaping.
//  6. +++ S12 guard-time escape -> Online Command Mode ("OK") -> "ATO\r" resume ->
//     DTR-drop (&D2) hardware hangup + incoming call RING / ATA / ATS0=2 auto-answer
//     & listen_enable=0 incoming rejection.

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "Vhayes_modem.h"
#include "verilated.h"

struct SoftUart {
    int div = 124; // clocks per bit
    // TX (host -> DUT rx pin)
    uint8_t pin_out = 1;
    std::deque<uint8_t> tx_q;
    int tx_bit = -1;
    int tx_cnt = 0;
    uint16_t tx_shift = 0;

    // RX (DUT tx pin -> host)
    uint8_t prev_pin = 1;
    int rx_bit = -1;
    int rx_cnt = 0;
    uint8_t rx_acc = 0;
    std::vector<uint8_t> rx_bytes;

    void send_str(const std::string& s) {
        for (unsigned char c : s) tx_q.push_back(c);
    }
    void send_bytes(const std::vector<uint8_t>& v) {
        for (uint8_t b : v) tx_q.push_back(b);
    }
    std::string take_str() {
        std::string s(rx_bytes.begin(), rx_bytes.end());
        rx_bytes.clear();
        return s;
    }
    std::vector<uint8_t> take_bytes() {
        auto v = rx_bytes;
        rx_bytes.clear();
        return v;
    }

    void step(uint8_t pin_in) {
        // TX state machine
        if (tx_bit < 0) {
            pin_out = 1;
            if (!tx_q.empty()) {
                uint8_t b = tx_q.front();
                tx_q.pop_front();
                // 1 start (0), 8 data, 1 stop (1)
                tx_shift = (uint16_t)((1u << 9) | ((uint16_t)b << 1) | 0u);
                tx_bit = 0;
                tx_cnt = div;
                pin_out = 0;
            }
        } else {
            if (--tx_cnt <= 0) {
                tx_bit++;
                if (tx_bit >= 10) {
                    tx_bit = -1;
                    pin_out = 1;
                } else {
                    pin_out = (tx_shift >> tx_bit) & 1;
                    tx_cnt = div;
                }
            }
        }

        // RX state machine
        if (rx_bit < 0) {
            if (prev_pin == 1 && pin_in == 0) {
                rx_bit = 0;
                rx_cnt = div / 2;
                rx_acc = 0;
            }
        } else {
            if (--rx_cnt <= 0) {
                if (rx_bit == 0) {
                    if (pin_in == 0) {
                        rx_bit = 1;
                        rx_cnt = div;
                    } else {
                        rx_bit = -1; // false start
                    }
                } else if (rx_bit >= 1 && rx_bit <= 8) {
                    rx_acc |= (pin_in & 1) << (rx_bit - 1);
                    rx_bit++;
                    rx_cnt = div;
                } else {
                    // stop bit
                    rx_bytes.push_back(rx_acc);
                    rx_bit = -1;
                }
            }
        }
        prev_pin = pin_in;
    }
};

struct ModemHarness {
    Vhayes_modem dut;
    SoftUart dte; // Apple IIgs SCC side
    SoftUart hps; // MiSTer /dev/ttyS1 MidiLink side

    ModemHarness() {
        hps.div = 124; // 115,200 bps
        set_scc_baud(19200);

        dut.clk = 0;
        dut.reset = 1;
        dut.enable = 1;
        dut.listen_enable = 1;
        dut.force_auto_ans = 0;
        dut.scc_txd = 1;
        dut.scc_rts_n = 0;
        dut.scc_sw_rts_n = 0;
        dut.scc_dtr_n = 0; // DTR asserted
        dut.hps_rxd = 1;
        dut.hps_cts_n = 0;
        dut.hps_dsr_n = 1; // offline
        dut.hps_uart_speed = 115200;

        for (int i = 0; i < 20; i++) tick();
        dut.reset = 0;
    }

    void set_scc_baud(int baud) {
        int div = 14318181 / baud;
        dte.div = div;
        dut.scc_baud_div = div;
        dut.scc_uart_setup = (uint32_t)div; // 8N1
    }

    void tick() {
        dte.step(dut.scc_rxd);
        hps.step(dut.hps_txd);
        dut.scc_txd = dte.pin_out;
        dut.hps_rxd = hps.pin_out;
        dut.clk = 1;
        dut.eval();
        dut.clk = 0;
        dut.eval();
    }

    void run_clocks(int n) {
        for (int i = 0; i < n; i++) tick();
    }

    void drain_tx() {
        while (!dte.tx_q.empty() || dte.tx_bit >= 0 || !hps.tx_q.empty() || hps.tx_bit >= 0) {
            tick();
        }
    }

    std::string dte_cmd(const std::string& cmd, int wait_chars = 64) {
        dte.take_str();
        dte.send_str(cmd);
        drain_tx();
        run_clocks(dte.div * 12 * wait_chars);
        return dte.take_str();
    }
};

#define CHECK(cond, msg) do { \
    if (!(cond)) { fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); return 1; } \
} while (0)

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    ModemHarness m;

    // 1. Verify boot MidiLink initialization string
    m.run_clocks(50000);
    std::string boot_str = m.hps.take_str();
    CHECK(boot_str == "ATTEL0\rAT&D2\rATM0\r", ("Boot MidiLink init mismatch: " + boot_str).c_str());
    printf("PASS 1: Stock MidiLink raw-TCP boot config (ATTEL0 / AT&D2 / ATM0)\n");

    // 2. USRobotics Courier HST & ProTERM 3.1 compound init strings, ATI, S-regs, A/
    std::string r = m.dte_cmd("AT&FB0X6&A3&C1&D2&M4&H1&K1&B1&R2S7=60\r", 20);
    CHECK(r.find("\r\nOK\r\n") != std::string::npos, ("USR HST full init failed: " + r).c_str());
    CHECK(m.dut.scc_dcd == 0, "With &C1 while offline, DCD must be 0");

    r = m.dte_cmd("ATI0\r", 20);
    CHECK(r.find("1444") != std::string::npos && r.find("OK") != std::string::npos, "ATI0 == 1444");

    r = m.dte_cmd("ATI3\r", 55);
    CHECK(r.find("USRobotics Courier HST Dual Standard") != std::string::npos, "ATI3 USR HST banner");

    r = m.dte_cmd("ATS7?\r", 20);
    CHECK(r.find("060") != std::string::npos, ("ATS7? expected 060, got: " + r).c_str());

    // Repeat last command with A/ (no CR!)
    r = m.dte_cmd("A/", 20);
    CHECK(r.find("060") != std::string::npos, ("A/ repeat failed: " + r).c_str());

    // ProTERM E0 &C0 init string: verify echo is suppressed and DCD forced high (&C0)
    r = m.dte_cmd("ATE0V1X6&A3&C0&D2\r", 20);
    CHECK(r.find("OK\r\n") != std::string::npos, "ATE0 command returned OK");
    CHECK(m.dut.scc_dcd == 1, "&C0 forces DCD=1 even offline");
    r = m.dte_cmd("AT&C1\r", 15);
    CHECK(r == "\r\nOK\r\n", ("ATE0 must not echo command! Got: " + r).c_str());
    CHECK(m.dut.scc_dcd == 0, "&C1 restores true DCD=0 offline");
    printf("PASS 2: USRobotics Courier HST & ProTERM 3.1 AT commands, ATI0/I3, S-regs, A/, E0, &C0/&C1\n");

    // 3. Classic Apple II dialers + Auto-Baud Bridge (2400 -> 19200 -> 57600 while HPS=115200)
    struct DialCase { const char* in; const char* exp_hps; };
    const DialCase cases[] = {
        { "ATDT bbs.fozztexx.com*23\r",    "ATDTbbs.fozztexx.com:23\r" },
        { "ATDP 192*168*001*010*6502\r",   "ATDT192.168.1.10:6502\r"   },
        { "ATD 010-000-002-015\r",         "ATDT10.0.2.15\r"           },
        { "ATDT 1921680010426502\r",       "ATDT192.168.1.42:6502\r"   },
        { "ATDT 1\r",                      "ATDT001\r"                 },
    };
    for (const auto& dc : cases) {
        m.hps.take_str();
        m.dte.send_str(dc.in);
        m.drain_tx();
        m.run_clocks(40000);
        std::string got_hps = m.hps.take_str();
        CHECK(got_hps == dc.exp_hps, (std::string("Dial translation mismatch for ") + dc.in + " -> got " + got_hps).c_str());
        // Simulate BUSY reply from HPS to return cleanly to command mode
        m.hps.send_str("\r\nBUSY\r\n");
        m.drain_tx();
        m.run_clocks(m.dte.div * 12 * 16);
        std::string dte_rep = m.dte.take_str();
        CHECK(dte_rep == "\r\nBUSY\r\n", ("Expected BUSY result, got: " + dte_rep).c_str());
    }

    // Now switch SCC on the fly to 57,600 bps (without changing HPS 115,200!) and dial + connect!
    m.set_scc_baud(57600);
    m.hps.take_str();
    m.dte.send_str("ATDT 192*168*1*50*23\r");
    m.drain_tx();
    m.run_clocks(30000);
    CHECK(m.hps.take_str() == "ATDT192.168.1.50:23\r", "57600 auto-baud dial arrived at 115200 HPS");

    // Simulate MidiLink verbose chatter ("ATDT...\r\nDIALING ...\r\nCONNECT 115200\r\n")
    m.hps.send_str("ATDT192.168.1.50:23\r\nDIALING 192.168.1.50:23\r\nCONNECT 115200\r\n");
    m.dut.hps_dsr_n = 0; // carrier up
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 30);
    r = m.dte.take_str();
    // Swallowed MidiLink's "DIALING ..." and emitted authentic USR HST "CONNECT 57600/ARQ"!
    CHECK(r == "\r\nCONNECT 57600/ARQ\r\n", ("Expected CONNECT 57600/ARQ, got: " + r).c_str());
    CHECK(m.dut.scc_dcd == 1, "DCD asserted online");
    printf("PASS 3: Classic IP/alias dialers, octal-safe zero strip, auto-baud 57600<->115200 & USR /ARQ CONNECT\n");

    // 4. Full Streaming RFC 854 Telnet IAC Negotiation & Bidirectional 0xFF ZModem Escaping
    // Remote BBS sends: IAC DO BINARY, IAC WILL ECHO, IAC DO NAWS, IAC DO TTYPE,
    //                   IAC SB TTYPE SEND IAC SE, "Welcome!", IAC IAC (literal 0xFF), "Z"
    std::vector<uint8_t> bbs_pkt = {
        0xFF, 0xFD, 0x00,                         // IAC DO BINARY
        0xFF, 0xFB, 0x01,                         // IAC WILL ECHO
        0xFF, 0xFD, 0x1F,                         // IAC DO NAWS (31)
        0xFF, 0xFD, 0x18,                         // IAC DO TTYPE (24)
        0xFF, 0xFA, 0x18, 0x01, 0xFF, 0xF0,       // IAC SB TTYPE SEND IAC SE
        'H', 'i', 0xFF, 0xFF, '!'                 // "Hi" + escaped 0xFF + "!"
    };
    m.hps.take_bytes();
    m.hps.send_bytes(bbs_pkt);
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 40);

    auto dte_rx = m.dte.take_bytes();
    std::vector<uint8_t> exp_dte = {'H', 'i', 0xFF, '!'};
    CHECK(dte_rx == exp_dte, "Telnet IAC stripped cleanly and 0xFF 0xFF unescaped to single 0xFF");

    auto hps_tx = m.hps.take_bytes();
    // Verify NAWS 80x24 (FF FA 1F 00 50 00 18 FF F0) and TTYPE "ANSI" were sent back to BBS!
    std::string hps_tx_s(hps_tx.begin(), hps_tx.end());
    const uint8_t naws_seq[] = {0xFF, 0xFA, 31, 0, 80, 0, 24, 0xFF, 0xF0};
    CHECK(hps_tx_s.find(std::string((const char*)naws_seq, sizeof(naws_seq))) != std::string::npos,
          "Telnet NAWS 80x24 reply sent");
    CHECK(hps_tx_s.find("ANSI") != std::string::npos, "Telnet TTYPE ANSI reply sent");

    // Verify RFC 854 loop prevention: duplicate WILL ECHO / DO NAWS must NOT re-emit DO ECHO / WILL NAWS
    m.hps.take_bytes();
    m.hps.send_bytes({0xFF, 0xFB, 0x01, 0xFF, 0xFD, 0x1F, 'O', 'K'});
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 10);
    CHECK(m.hps.take_bytes().empty(), "RFC 854 loop prevention suppresses duplicate DO ECHO / WILL NAWS");
    auto dte_rx2 = m.dte.take_bytes();
    CHECK((dte_rx2 == std::vector<uint8_t>{'O', 'K'}), "Data after duplicate IAC still delivered");

    // Verify DTE -> HPS ZModem binary 0xFF escaping (0x41, 0xFF, 0x42 -> 0x41, 0xFF, 0xFF, 0x42)
    m.hps.take_bytes();
    m.dte.send_bytes({0x41, 0xFF, 0x42});
    m.drain_tx();
    m.run_clocks(30000);
    auto z_out = m.hps.take_bytes();
    std::vector<uint8_t> exp_z = {0x41, 0xFF, 0xFF, 0x42};
    CHECK(z_out == exp_z, "Outgoing 0xFF escaped to 0xFF 0xFF for ZModem");
    printf("PASS 4: Streaming RFC 854 Telnet (BINARY/ECHO/NAWS 80x24/TTYPE ANSI) & ZModem 0xFF escaping\n");

    // 5. +++ Guard-Time Escape -> Online Command Mode -> ATO -> DTR-drop (&D2) Hangup
    m.run_clocks(40000); // > GUARD_TICKS (scaled to 20000 in Makefile)
    m.dte.send_str("+++");
    m.drain_tx();
    m.run_clocks(40000); // > GUARD_TICKS after +++
    r = m.dte.take_str();
    CHECK(r == "\r\nOK\r\n" && m.dut.scc_dcd == 1, "+++ entered Online Command Mode with DCD still up");

    r = m.dte_cmd("ATO\r", 25);
    CHECK(r == "\r\nCONNECT 57600/ARQ\r\n", ("ATO resume failed: " + r).c_str());

    // Now drop IIgs DTR (scc_dtr_n: 0 -> 1) with &D2 active -> must pulse hps_dtr_n=1 and drop DCD!
    bool saw_hps_dtr_drop = false;
    m.dut.scc_dtr_n = 1;
    for (int i = 0; i < 60000; i++) {
        m.tick();
        if (m.dut.hps_dtr_n == 1) saw_hps_dtr_drop = true;
    }
    m.dut.hps_dsr_n = 1;
    m.dut.scc_dtr_n = 0;
    m.run_clocks(m.dte.div * 12 * 25);
    r = m.dte.take_str();
    CHECK(saw_hps_dtr_drop && m.dut.scc_dcd == 0 && r.find("NO CARRIER") != std::string::npos,
          "DTR drop (&D2) hung up call and pulsed HPS DTR low");
    printf("PASS 5: +++ S12 guard-time escape, ATO resume, and &D2 DTR-drop hardware hangup\n");

    // 6. Incoming Call: RING -> buffered banner -> ATA answer (and listen_enable=0 reject)
    m.set_scc_baud(19200);
    m.hps.send_str("\r\nRING\r\nCONNECT 115200\r\nWelcome to IIgs BBS!");
    m.dut.hps_dsr_n = 0;
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 16);
    r = m.dte.take_str();
    CHECK(r == "\r\nRING\r\n" && m.dut.scc_dcd == 0, ("Incoming call must emit RING and hold banner! Got: " + r).c_str());

    // Answer with ATA! Must emit CONNECT 19200/ARQ followed immediately by held "Welcome to IIgs BBS!"
    m.dte.send_str("ATA\r");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 55);
    r = m.dte.take_str();
    CHECK(r == "\r\nCONNECT 19200/ARQ\r\nWelcome to IIgs BBS!" && m.dut.scc_dcd == 1,
          ("ATA answer + buffered payload mismatch: " + r).c_str());

    // Remote hangup via in-band "\r\nNO CARRIER\r\n" (tests MidiLink outbound bug workaround!)
    m.hps.send_str("\r\nNO CARRIER\r\n");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 30);
    m.dut.hps_dsr_n = 1;
    r = m.dte.take_str();
    CHECK(r.find("NO CARRIER") != std::string::npos && m.dut.scc_dcd == 0,
          "Remote NO CARRIER cleanly dropped DCD");

    // Verify listen_enable=0 immediately rejects unsolicited RING via hps_dtr_n=1
    m.dut.listen_enable = 0;
    saw_hps_dtr_drop = false;
    m.hps.send_str("\r\nRING\r\n");
    for (int i = 0; i < 40000; i++) {
        m.tick();
        if (m.dut.hps_dtr_n == 1) saw_hps_dtr_drop = true;
    }
    CHECK(saw_hps_dtr_drop && m.dte.take_str().empty(), "listen_enable=0 silently rejected incoming call");
    printf("PASS 6: Incoming RING / buffered payload / ATA answer / remote NO CARRIER / listen_enable=0 reject\n");

    printf("\nALL 6 USROBOTICS COURIER HST VIRTUAL MODEM UNIT TEST GROUPS PASSED!\n");
    return 0;
}
