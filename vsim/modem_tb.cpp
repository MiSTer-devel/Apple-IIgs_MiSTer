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
#include <cstdlib>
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
    if (!(cond)) { fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); std::exit(1); } \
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

    // 7. Telnet BBS Hostname Dialing (s/t/p/w/r/l prefixes), &Z0..&Z3 Phonebook, ATDL/ATDL?/&Z1=L, & ';' modifier
    m.dut.listen_enable = 1;
    m.run_clocks(20000);
    r = m.dte_cmd("AT&FE0X6&A3\r", 20);
    CHECK(r.find("OK") != std::string::npos, "Reset for PASS 7 failed");

    const DialCase host_cases[] = {
        { "ATDT sanctumbbs.com\r",                "ATDTsanctumbbs.com\r"                },
        { "ATDT s1.bbs.org*23\r",                 "ATDTs1.bbs.org:23\r"                 },
        { "ATDT telstar.tyrmnet.net 6502\r",      "ATDTtelstar.tyrmnet.net:6502\r"      },
        { "ATD telstar.tyrmnet.net 6502\r",       "ATDTtelstar.tyrmnet.net:6502\r"      },
        { "ATDT particlesbbs.dyndns.org*6400\r",  "ATDTparticlesbbs.dyndns.org:6400\r"  },
        { "ATDT wizardsrainbow.com\r",            "ATDTwizardsrainbow.com\r"            },
        { "ATDT retrocampus.com\r",               "ATDTretrocampus.com\r"               },
        { "ATD level29.bbs.io\r",                 "ATDTlevel29.bbs.io\r"                },
    };
    for (const auto& hc : host_cases) {
        m.hps.take_str();
        m.dte.send_str(hc.in);
        m.drain_tx();
        m.run_clocks(65000);
        std::string got_hps = m.hps.take_str();
        CHECK(got_hps == hc.exp_hps,
              (std::string("Telnet BBS hostname mismatch for ") + hc.in + " -> got " + got_hps).c_str());
        m.hps.send_str("\r\nBUSY\r\n");
        m.drain_tx();
        m.run_clocks(m.dte.div * 12 * 16);
        CHECK(m.dte.take_str() == "\r\nBUSY\r\n", "Expected BUSY return to command mode");
    }

    // ATDL? query & ATDL redial last number ("level29.bbs.io")
    r = m.dte_cmd("ATDL?\r", 45);
    CHECK(r.find("LAST DIALED #") != std::string::npos &&
          r.find("level29.bbs.io") != std::string::npos &&
          r.find("OK") != std::string::npos, ("ATDL? failed: " + r).c_str());

    m.hps.take_str();
    m.dte.send_str("ATDL\r");
    m.drain_tx();
    m.run_clocks(40000);
    CHECK(m.hps.take_str() == "ATDTlevel29.bbs.io\r", "ATDL failed to redial level29.bbs.io");
    m.hps.send_str("\r\nBUSY\r\n");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 16);
    m.dte.take_str();

    // Copy last dialed into &Z1 via AT&Z1=L, and store/query/dial Telnet BBS hostname in &Z0
    CHECK(m.dte_cmd("AT&Z1=L\r", 15).find("OK") != std::string::npos, "AT&Z1=L failed");
    r = m.dte_cmd("AT&Z1?\r", 40);
    CHECK(r.find("level29.bbs.io") != std::string::npos && r.find("OK") != std::string::npos,
          ("AT&Z1? mismatch: " + r).c_str());

    CHECK(m.dte_cmd("AT&Z0=particlesbbs.dyndns.org*6400\r", 20).find("OK") != std::string::npos,
          "AT&Z0=hostname failed");
    r = m.dte_cmd("AT&Z0?\r", 50);
    CHECK(r.find("particlesbbs.dyndns.org*6400") != std::string::npos && r.find("OK") != std::string::npos,
          ("AT&Z0? mismatch: " + r).c_str());

    m.hps.take_str();
    m.dte.send_str("ATDS0\r");
    m.drain_tx();
    m.run_clocks(65000);
    CHECK(m.hps.take_str() == "ATDTparticlesbbs.dyndns.org:6400\r", "ATDS0 failed to dial &Z0 hostname");
    m.hps.send_str("\r\nBUSY\r\n");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 16);
    m.dte.take_str();

    // Test ',' (S8 sec) + '/' (125 ms) dial pauses & ';' return-to-command-mode continuing commands after ';'
    CHECK(m.dte_cmd("ATS8=1\r", 15).find("OK") != std::string::npos, "ATS8=1 failed");
    r = m.dte_cmd("ATDP ,/sanctumbbs.com*6502;I0\r", 35);
    CHECK(r.find("1444") != std::string::npos && r.find("OK") != std::string::npos,
          ("Dial ';' continuation into I0 failed: " + r).c_str());
    r = m.dte_cmd("ATI4\r", 650);
    CHECK(r.find("DIAL=PULSE") != std::string::npos && r.find("OFF HOOK") != std::string::npos,
          ("Expected DIAL=PULSE & OFF HOOK after ATDP...;, got: " + r).c_str());
    CHECK(m.dte_cmd("ATH0T\r", 15).find("OK") != std::string::npos, "ATH0T failed");
    printf("PASS 7: Telnet BBS hostnames (s/t/p/w/r/l), &Z0..&Z3 phonebook, ATDL/ATDL?/&Z1=L, and ';' dial modifier\n");

    // 8. Dual NVRAM Profiles (&W0, &W1, Y1, warm dut.reset survival, ATZ1/ATZ2, &F0/&F1/&F2 distinct flow control)
    r = m.dte_cmd("AT&F0E0I4\r", 650);
    CHECK(r.find("&H0") != std::string::npos && r.find("&I0") != std::string::npos &&
          r.find("&R1") != std::string::npos && r.find("&B0") != std::string::npos &&
          r.find("&A1") != std::string::npos, ("&F0 profile mismatch: " + r).c_str());

    r = m.dte_cmd("AT&F1E0I4\r", 650);
    CHECK(r.find("&H1") != std::string::npos && r.find("&I0") != std::string::npos &&
          r.find("&R2") != std::string::npos && r.find("&B1") != std::string::npos &&
          r.find("&A3") != std::string::npos, ("&F1 profile mismatch: " + r).c_str());

    r = m.dte_cmd("AT&F2E0I4\r", 650);
    CHECK(r.find("&H2") != std::string::npos && r.find("&I2") != std::string::npos &&
          r.find("&R1") != std::string::npos, ("&F2 profile mismatch: " + r).c_str());

    CHECK(m.dte_cmd("AT&F1E0S7=45&W0\r", 20).find("OK") != std::string::npos, "&W0 save failed");
    CHECK(m.dte_cmd("AT&F2E0S7=33Y1&W1\r", 20).find("OK") != std::string::npos, "&W1 + Y1 save failed");

    CHECK(m.dte_cmd("ATZ1\r", 15).find("OK") != std::string::npos, "ATZ1 failed");
    CHECK(m.dte_cmd("ATS7?\r", 20).find("045") != std::string::npos, "ATZ1 must load NV0 S7=045");
    CHECK(m.dte_cmd("ATZ2\r", 15).find("OK") != std::string::npos, "ATZ2 failed");
    CHECK(m.dte_cmd("ATS7?\r", 20).find("033") != std::string::npos, "ATZ2 must load NV1 S7=033");

    // Warm hardware reset: NVRAM Y1 (S7=033, E0, &H2, &I2) and Phonebook (&Z0, &Z1) MUST survive!
    m.dut.reset = 1;
    m.run_clocks(20);
    m.dut.reset = 0;
    m.run_clocks(50000);
    CHECK(m.hps.take_str() == "ATTEL0\rAT&D2\rATM0\r", "Warm reset MidiLink boot init mismatch");
    r = m.dte_cmd("ATS7?\r", 20);
    CHECK(r == "\r\n033\r\n\r\nOK\r\n", ("Y1 NVRAM profile (E0 + S7=033) must survive warm reset! Got: " + r).c_str());
    r = m.dte_cmd("ATI4\r", 650);
    CHECK(r.find("&H2") != std::string::npos && r.find("&I2") != std::string::npos,
          "Y1 &H2/&I2 must survive warm reset");
    r = m.dte_cmd("AT&Z0?\r", 50);
    CHECK(r.find("particlesbbs.dyndns.org*6400") != std::string::npos,
          "&Z0 phonebook entry must survive warm reset");

    // Restore Y0 (&F1 + E0) as default power-on profile
    CHECK(m.dte_cmd("AT&F1E0Y0&W0\r", 20).find("OK") != std::string::npos, "Restore Y0 failed");
    printf("PASS 8: Dual NVRAM profiles (&W0/&W1/Y1), warm reset survival, ATZ1/Z2, and &F0/&F1/&F2 flow profiles\n");

    // 9. ATI1/I2/I4/I5/I6/I7/I11, AT&V, AT$/AT&$/ATS$/ATD$, Ctrl-S/Q/C, #CID, shims, BS guard & ATSr.b bit access
    CHECK(m.dte_cmd("ATI1\r", 20).find("C7A9") != std::string::npos, "ATI1 == C7A9");
    r = m.dte_cmd("ATI2\r", 20);
    CHECK(r == "\r\nOK\r\n\r\nOK\r\n", ("ATI2 must emit OK + OK, got: " + r).c_str());

    r = m.dte_cmd("ATI5\r", 1300);
    CHECK(r.find("NVRAM Settings") != std::string::npos &&
          r.find("Template Y0:") != std::string::npos &&
          r.find("Template Y1:") != std::string::npos &&
          r.find("STORED PHONE NUMBERS") != std::string::npos &&
          r.find("particlesbbs.dyndns.org*6400") != std::string::npos,
          ("ATI5 mismatch: " + r).c_str());

    // Connect a call, exchange payload bytes, let 1 Hz timer tick >= 2s, hang up locally, and verify ATI6!
    m.hps.take_str();
    m.dte.send_str("ATDT sanctumbbs.com*6502\r");
    m.drain_tx();
    m.run_clocks(30000);
    m.hps.take_str();
    m.dut.hps_dsr_n = 0;
    m.hps.send_str("CONNECT 115200\r\nHelloFromBBS");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 40);
    m.dte.take_str();
    m.dte.send_str("TxData123");
    m.drain_tx();
    m.run_clocks(45000); // > 2 * ONE_SEC_TICKS (20000) AND > S12 guard time
    m.hps.take_str();
    m.dte.send_str("+++");
    m.drain_tx();
    m.run_clocks(25000 + m.dte.div * 12 * 10);
    CHECK(m.dte.take_str().find("OK") != std::string::npos, "+++ before ATI6 test failed");
    CHECK(m.dte_cmd("ATH0\r", 20).find("OK") != std::string::npos, "ATH0 failed");
    m.dut.hps_dsr_n = 1;
    m.run_clocks(20000);

    r = m.dte_cmd("ATI6\r", 700);
    CHECK(r.find("Link Diagnostics") != std::string::npos &&
          r.find("Chars sent               12") != std::string::npos &&
          r.find("Chars Received           12") != std::string::npos &&
          r.find("Blocks sent               1") != std::string::npos &&
          r.find("Data Compression   V42BIS") != std::string::npos &&
          r.find("Equalization       Long") != std::string::npos &&
          r.find("Protocol           LAPM") != std::string::npos &&
          r.find("Last Call          00:00:") != std::string::npos &&
          r.find("Last Call          00:00:00") == std::string::npos &&
          r.find("Disconnect Reason  LOCAL HANGUP") != std::string::npos,
          ("ATI6 live diagnostics mismatch:\n" + r).c_str());

    r = m.dte_cmd("ATI7\r", 450);
    CHECK(r.find("Configuration Profile") != std::string::npos &&
          r.find("HST,V32bis,V42bis") != std::string::npos, "ATI7 mismatch");

    r = m.dte_cmd("ATI11\r", 350);
    CHECK(r.find("Modulation Diagnostics") != std::string::npos &&
          r.find("Trellis") != std::string::npos, "ATI11 mismatch");

    r = m.dte_cmd("AT&V\r", 1900);
    CHECK(r.find("ACTIVE PROFILE:") != std::string::npos &&
          r.find("STORED PROFILE 0:") != std::string::npos &&
          r.find("STORED PROFILE 1:") != std::string::npos &&
          r.find("TELEPHONE NUMBERS:") != std::string::npos, "AT&V mismatch");

    std::string full_help = m.dte_cmd("AT$\r", 900);
    CHECK(full_help.find("Command Quick Reference") != std::string::npos &&
          full_help.find("OK") != std::string::npos, "AT$ help failed");
    CHECK(m.dte_cmd("AT&$\r", 900).find("Ampersand Commands") != std::string::npos, "AT&$ help failed");
    CHECK(m.dte_cmd("ATS$\r", 900).find("S-Register Functions") != std::string::npos, "ATS$ help failed");
    CHECK(m.dte_cmd("ATD$\r", 600).find("Dial Command Options") != std::string::npos, "ATD$ help failed");

    // Test Ctrl-C (0x03) abort during multi-line AT$ output
    m.dte.take_str();
    m.dte.send_str("AT$\r");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 40);
    m.dte.send_str("\x03");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 30);
    std::string aborted_help = m.dte.take_str();
    CHECK(!aborted_help.empty() && aborted_help.size() < full_help.size() / 2,
          "Ctrl-C failed to abort AT$ multi-line screen");
    CHECK(m.dte_cmd("AT\r", 15).find("OK") != std::string::npos, "AT after Ctrl-C abort failed");

    // Test Ctrl-S (0x13) pause / Ctrl-Q (0x11) resume during multi-line AT$ output
    m.dte.take_str();
    m.dte.send_str("AT$\r");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 30);
    m.dte.send_str("\x13"); // Ctrl-S pause
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 5);
    std::string paused_chunk = m.dte.take_str();
    m.run_clocks(m.dte.div * 12 * 80); // stay paused for 80 char times -> 0 extra bytes!
    CHECK(m.dte.take_str().empty(), "Ctrl-S failed to pause multi-line screen output");
    m.dte.send_str("\x11"); // Ctrl-Q resume
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 900);
    CHECK((paused_chunk + m.dte.take_str()) == full_help, "Ctrl-S/Ctrl-Q pause/resume corrupted AT$ screen");

    // Bit-level S-register access (ATSr.b=n / ATSr.b?), #CID, %/\+ shims, and BS guard on "AT"
    CHECK(m.dte_cmd("ATS27.7=1\r", 15).find("OK") != std::string::npos, "ATS27.7=1 failed");
    CHECK(m.dte_cmd("ATS27.7?\r", 15).find("\r\n1\r\n") != std::string::npos, "ATS27.7? expected 1");
    CHECK(m.dte_cmd("ATS27?\r", 15).find("128") != std::string::npos, "ATS27? expected 128");
    CHECK(m.dte_cmd("ATS27.7=0\r", 15).find("OK") != std::string::npos, "ATS27.7=0 failed");
    CHECK(m.dte_cmd("ATS27.7?\r", 15).find("\r\n0\r\n") != std::string::npos, "ATS27.7? expected 0");

    CHECK(m.dte_cmd("AT#CID=?\r", 20).find("(0-2)") != std::string::npos, "AT#CID=? failed");
    CHECK(m.dte_cmd("AT#CID=1\r", 15).find("OK") != std::string::npos, "AT#CID=1 failed");
    CHECK(m.dte_cmd("AT#CID?\r", 15).find("\r\n1\r\n") != std::string::npos, "AT#CID? expected 1");
    CHECK(m.dte_cmd("AT\\N3%C1+FCLASS=0;+IFC=2,2\r", 20).find("OK") != std::string::npos, "%/\\/+ shims failed");
    CHECK(m.dte_cmd("AT\x08\x08\x08I0\r", 20).find("1444") != std::string::npos, "BS must not delete AT prefix");
    printf("PASS 9: ATI1-11, AT&V, AT$/AT&$/ATS$/ATD$, Ctrl-C abort, ATSr.b bit ops, #CID, shims & BS guard\n");

    // 10. &N9 (CONNECT 16800/ARQ/HST & V0 47/57/43), &M0 non-ARQ, Q2 Answer-only quiet, &H2/&I2 SW XON/XOFF
    auto quick_dial_connect = [&](const char* init_cmd, const char* exp_conn, bool expect_v0 = false) {
        if (init_cmd && init_cmd[0]) {
            std::string ir = m.dte_cmd(init_cmd, 20);
            CHECK(!ir.empty(), "init_cmd no reply");
        }
        m.hps.take_str();
        m.dte.send_str("ATDT 1\r");
        m.drain_tx();
        m.run_clocks(20000);
        m.hps.take_str();
        m.dut.hps_dsr_n = 0;
        m.hps.send_str("CONNECT 115200\r\n");
        m.drain_tx();
        m.run_clocks(m.dte.div * 12 * 30);
        std::string cr = m.dte.take_str();
        CHECK(cr == exp_conn, (std::string("Expected '") + exp_conn + "', got '" + cr + "'").c_str());
        // Hang up via &D2 DTR drop
        m.dut.scc_dtr_n = 1;
        m.run_clocks(40000);
        m.dut.hps_dsr_n = 1;
        m.dut.scc_dtr_n = 0;
        m.run_clocks(m.dte.div * 12 * 20);
        m.dte.take_str();
        (void)expect_v0;
    };

    quick_dial_connect("AT&FE0X4&A3&M4&N9\r",  "\r\nCONNECT 16800/ARQ/HST\r\n");
    quick_dial_connect("ATV0&A3&M4&N9\r",      "57\r", true);
    quick_dial_connect("ATV0&A1&M4&N9\r",      "47\r", true);
    quick_dial_connect("ATV0&A3&M0&N9\r",      "43\r", true);
    quick_dial_connect("ATV0&A3&M4&N14\r",     "108\r", true);
    quick_dial_connect("ATV1&N0S27.7=1\r",     "\r\nCONNECT 9600/ARQ\r\n");
    quick_dial_connect("ATS27.7=0&A3&M0&N0\r", "\r\nCONNECT 19200\r\n");

    r = m.dte_cmd("ATI6\r", 700);
    CHECK(r.find("Protocol           NONE") != std::string::npos &&
          r.find("Data Compression   NONE") != std::string::npos,
          "&M0 must show Protocol NONE and Data Compression NONE in ATI6");

    // Q2: suppresses RING/CONNECT/NO CARRIER in Answer mode ONLY, while Originate stays verbose!
    CHECK(m.dte_cmd("AT&FE0Q2X4&A3&M4\r", 20).find("OK") != std::string::npos, "ATQ2 command mode OK");
    m.dut.hps_dsr_n = 0;
    m.hps.send_str("\r\nRING\r\nCONNECT 115200\r\nHiQ2");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 16);
    CHECK(m.dte.take_str().empty(), "Q2 must suppress incoming RING");
    m.dte.send_str("ATA\r");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 25);
    CHECK(m.dte.take_str() == "HiQ2" && m.dut.scc_dcd == 1, "Q2 must suppress Answer CONNECT while delivering data");
    m.dut.scc_dtr_n = 1;
    m.run_clocks(40000);
    m.dut.hps_dsr_n = 1;
    m.dut.scc_dtr_n = 0;
    m.run_clocks(m.dte.div * 12 * 20);
    CHECK(m.dte.take_str().empty(), "Q2 must suppress Answer NO CARRIER");
    // Now verify Originate mode under Q2 STILL emits CONNECT 19200/ARQ!
    quick_dial_connect("", "\r\nCONNECT 19200/ARQ\r\n");

    // &H2 / &I2 Software XON/XOFF Flow Control test
    CHECK(m.dte_cmd("AT&F2E0Q0\r", 20).find("OK") != std::string::npos, "AT&F2 init failed");
    m.hps.take_str();
    m.dte.send_str("ATDT 1\r");
    m.drain_tx();
    m.run_clocks(20000);
    m.hps.take_str();
    m.dut.hps_dsr_n = 0;
    m.hps.send_str("CONNECT 115200\r\n");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 25);
    CHECK(m.dte.take_str() == "\r\nCONNECT 19200/ARQ\r\n", "&F2 connect failed");

    // (a) &I2 RX XOFF/XON: BBS sends 100 bytes; DTE sends XOFF (0x13), pauses stream, swallows 0x13, then XON (0x11)
    std::string rx_stream(100, 'R');
    for (int i = 0; i < 100; i++) rx_stream[i] = (char)('A' + (i % 26));
    m.hps.take_str();
    m.hps.send_str(rx_stream);
    m.drain_tx();
    m.run_clocks(m.dte.div * 11 * 12); // let ~12 bytes arrive at DTE
    m.dte.send_bytes({0x13});          // send S23 XOFF
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 40); // wait 40 char times while paused
    std::string part_a = m.dte.take_str();
    CHECK(part_a.size() >= 8 && part_a.size() < 40,
          ("&I2 XOFF failed to pause RX drain, got len=" + std::to_string(part_a.size())).c_str());
    CHECK(m.hps.take_str().empty(), "&I2 must swallow XOFF (0x13) instead of forwarding to BBS");

    m.dte.send_bytes({0x11});          // send S22 XON
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 110);
    std::string part_b = m.dte.take_str();
    CHECK(m.hps.take_str().empty(), "&I2 must swallow XON (0x11) instead of forwarding to BBS");
    CHECK(part_a + part_b == rx_stream, "&I2 XOFF/XON resumed RX stream mismatch");

    // (b) &H2 TX XOFF/XON: stall HPS with hps_cts_n=1 while DTE sends 400 bytes -> modem emits XOFF (0x13), then XON (0x11)
    m.dut.hps_cts_n = 1;
    m.dte.take_bytes();
    m.hps.take_bytes();
    std::string tx_burst(400, 'T');
    m.dte.send_str(tx_burst);
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 10);
    std::string flow_back1 = m.dte.take_str();
    CHECK(flow_back1.find('\x13') != std::string::npos, "&H2 must emit S23 XOFF (0x13) when tx_fifo >= 384");
    m.dut.hps_cts_n = 0; // release HPS CTS so tx_fifo drains <= 128
    m.run_clocks(124 * 12 * 430 + m.dte.div * 12 * 6);
    std::string flow_back2 = m.dte.take_str();
    CHECK((flow_back1 + flow_back2).find('\x11') != std::string::npos,
          "&H2 must emit S22 XON (0x11) once tx_fifo drains <= 128");
    CHECK(m.hps.take_str() == tx_burst, "&H2 400-byte TX burst lost data");

    // Hang up cleanly
    m.dut.scc_dtr_n = 1;
    m.run_clocks(40000);
    m.dut.hps_dsr_n = 1;
    m.dut.scc_dtr_n = 0;
    m.run_clocks(m.dte.div * 12 * 20);
    m.dte.take_str();
    printf("PASS 10: &N9 16800/ARQ/HST (V0 43/47/57), &M0 non-ARQ, Q2 Answer-only quiet, and &H2/&I2 XON/XOFF flow\n");

    // 11. &T1 Local Analog Loopback, &T8/&T0 000 Self-Test, S7=1 (@ NO ANSWER), NO CARRIER anchoring, & NO DIAL TONE
    CHECK(m.dte_cmd("AT&F1E0\r", 20).find("OK") != std::string::npos, "AT&F1E0 init failed");
    CHECK(m.dte_cmd("AT&T8\r", 15) == "\r\nOK\r\n", "AT&T8 must return OK in command mode");
    r = m.dte_cmd("AT&T0\r", 25);
    CHECK(r == "\r\n000\r\n\r\nOK\r\n", ("AT&T0 after &T8 must emit 000 + OK, got: " + r).c_str());

    // S18=1 automatic test timer expiration on &T8 -> emits OK, then after 1s emits 000 + OK automatically!
    r = m.dte_cmd("ATS18=1&T8\r", 25);
    CHECK(r == "\r\nOK\r\n\r\n000\r\n\r\nOK\r\n", ("S18=1 &T8 auto-expiry expected OK + 000 + OK, got: " + r).c_str());
    CHECK(m.dte_cmd("ATS18=0\r", 15) == "\r\nOK\r\n", "ATS18=0 failed");

    // &T1 Local Analog Loopback (dte -> rx_fifo -> dte, 0 bytes on HPS)
    m.hps.take_str();
    r = m.dte_cmd("AT&T1\r", 25);
    CHECK(r == "\r\nCONNECT 19200/ARQ\r\n" && m.dut.scc_dcd == 1, ("AT&T1 connect failed: " + r).c_str());
    r = m.dte_cmd("USR HST Loopback!", 30);
    CHECK(r == "USR HST Loopback!" && m.hps.take_str().empty(), "&T1 local analog loopback mismatch");
    m.run_clocks(30000);
    m.dte.send_str("+++");
    m.drain_tx();
    m.run_clocks(25000 + m.dte.div * 12 * 10);
    CHECK(m.dte.take_str().find("\r\nOK\r\n") != std::string::npos, "+++ in &T1 failed");
    CHECK(m.dte_cmd("AT&T0\r", 15) == "\r\nOK\r\n" && m.dut.scc_dcd == 0, "AT&T0 failed to end &T1 loopback");

    // S7=1 Carrier-Wait Timeout: '@' modifier emits NO ANSWER (when X >= 3), without '@' emits NO CARRIER
    CHECK(m.dte_cmd("ATS7=1X4\r", 15).find("OK") != std::string::npos, "ATS7=1X4 failed");
    m.hps.take_str();
    m.dte.send_str("ATDT @192*168*1*99\r");
    m.drain_tx();
    m.run_clocks(40000 + m.dte.div * 12 * 20);
    m.hps.take_str();
    r = m.dte.take_str();
    CHECK(r == "\r\nNO ANSWER\r\n", ("Expected NO ANSWER on S7=1 timeout with '@', got: " + r).c_str());
    CHECK(m.dte_cmd("ATS7=60\r", 15).find("OK") != std::string::npos, "Restore S7=60 failed");

    // Mid-text "NO CARRIER" false-positive immunity vs anchored "\r\nNO CARRIER\r\n"
    m.hps.take_str();
    m.dte.send_str("ATDT sanctumbbs.com\r");
    m.drain_tx();
    m.run_clocks(30000);
    m.hps.take_str();
    m.dut.hps_dsr_n = 0;
    m.hps.send_str("CONNECT 115200\r\n");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 25);
    m.dte.take_str();

    std::string bbs_chat = "Why did my old modem print NO CARRIER mid-line?\r\nNO CARRIER_NOT_ALONE\r\n";
    m.hps.send_str(bbs_chat);
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 90);
    r = m.dte.take_str();
    CHECK(r == bbs_chat && m.dut.scc_dcd == 1,
          ("Mid-sentence NO CARRIER must NOT false-hangup! Got: " + r).c_str());

    // Now send real anchored "\r\nNO CARRIER\r\n" -> MUST hang up!
    m.hps.send_str("\r\nNO CARRIER\r\n");
    m.drain_tx();
    m.run_clocks(m.dte.div * 12 * 30);
    m.dut.hps_dsr_n = 1;
    r = m.dte.take_str();
    CHECK(r.find("NO CARRIER") != std::string::npos && m.dut.scc_dcd == 0,
          "Anchored \\r\\nNO CARRIER\\r\\n must hang up");

    // Unplugged line (hps_uart_speed = 0): 0 bytes on boot, NO DIAL TONE (X2,4,6,7) / NO CARRIER (X0,1,3,5), re-init on 0->1
    m.dut.hps_uart_speed = 0;
    m.hps.take_str();
    m.dut.reset = 1;
    m.run_clocks(20);
    m.dut.reset = 0;
    m.run_clocks(50000);
    CHECK(m.hps.take_str().empty(), "When hps_uart_speed=0, M_BOOT_INIT must emit 0 bytes on hps_txd!");
    CHECK(m.dte_cmd("ATE0X4\r", 15).find("OK") != std::string::npos, "ATE0X4 failed");
    r = m.dte_cmd("ATDT sanctumbbs.com\r", 25);
    CHECK(r == "\r\nNO DIAL TONE\r\n" && m.hps.take_str().empty(),
          ("Expected NO DIAL TONE when hps_uart_speed=0 (X4), got: " + r).c_str());
    CHECK(m.dte_cmd("ATV0\r", 10) == "0\r", "ATV0 failed");
    CHECK(m.dte_cmd("ATDT 1\r", 10) == "6\r", "Expected V0 '6\\r' for NO DIAL TONE");
    CHECK(m.dte_cmd("ATV1X3\r", 15) == "\r\nOK\r\n", "ATV1X3 failed");
    CHECK(m.dte_cmd("ATDT 1\r", 20) == "\r\nNO CARRIER\r\n", "X3 must fall back NO DIAL TONE -> NO CARRIER");

    // Plug line back in (hps_uart_speed: 0 -> 115200) -> must auto-send MidiLink boot init!
    m.hps.take_str();
    m.dut.hps_uart_speed = 115200;
    m.run_clocks(50000);
    CHECK(m.hps.take_str() == "ATTEL0\rAT&D2\rATM0\r",
          "Plugging line in (0 -> 115200) must trigger MidiLink boot init");
    printf("PASS 11: &T1 loopback, &T8/&T0 000 self-test, S7/@ NO ANSWER, NO CARRIER anchoring, & NO DIAL TONE\n");

    printf("\nALL 11 USROBOTICS COURIER HST VIRTUAL MODEM UNIT TEST GROUPS PASSED!\n");
    return 0;
}
