// Sim-side HPS /dev/ttyS1 backend for rtl/hayes_modem.sv (--modem).
//
// Copyright (c) 2026 Apple-IIgs_MiSTer contributors
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Speaks the exact 115,200 bps 8N1 /dev/ttyS1 MidiLink raw-TCP wire protocol
// used on MiSTer FPGA hardware, backed by non-blocking POSIX TCP sockets
// (outbound DNS + connect + TCP_NODELAY, optional MidiLink.DIR speed-dial file,
// and optional incoming TCP listener on --modem-port <port>).

#include "sim_modem.h"
#include "Vemu.h"

#include <arpa/inet.h>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

static const int HPS_DIV = 124; // 14,318,181 / 115,200 = 124.29 clocks/bit

static int         g_listen_fd   = -1;
static int         g_active_fd   = -1;
static bool        g_connecting  = false;
static int         g_dtr_mode    = 1;
static uint64_t    g_clk         = 0;
static std::string g_dir_path;

// UART RX (FPGA uart_txd -> HPS)
static uint8_t     g_prev_txd    = 1;
static uint8_t     g_prev_dtr    = 0;
static int         g_rx_bit      = -1;
static int         g_rx_cnt      = 0;
static uint8_t     g_rx_acc      = 0;

// UART TX (HPS -> FPGA uart_rxd)
static uint8_t     g_rxd_pin     = 1;
static int         g_tx_bit      = -1;
static int         g_tx_cnt      = 0;
static uint16_t    g_tx_shift    = 0;
static std::deque<uint8_t> g_tx_q;

static std::string g_cmd_line;

static void set_nonblock_nodelay(int fd) {
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
}

static void queue_str(const char* s) {
    while (*s) g_tx_q.push_back((uint8_t)*s++);
}

static void close_active(bool send_no_carrier) {
    if (g_active_fd >= 0) {
        close(g_active_fd);
        g_active_fd = -1;
    }
    g_connecting = false;
    if (send_no_carrier) {
        queue_str("\r\nNO CARRIER\r\n");
    }
}

// Look up a speed-dial key (e.g. "007") in an optional MidiLink.DIR file
// formatted as "key = host[:port]" lines; returns key unchanged if not found.
static std::string lookup_dir_alias(const std::string& key) {
    if (g_dir_path.empty()) return key;
    FILE* f = fopen(g_dir_path.c_str(), "r");
    if (!f) return key;
    char line[512];
    while (fgets(line, sizeof(line), f)) {
        char* p = line;
        while (*p && isspace((unsigned char)*p)) p++;
        if (*p == '#' || *p == ';' || *p == 0) continue;
        char* eq = strchr(p, '=');
        if (!eq) continue;
        std::string k(p, eq - p);
        while (!k.empty() && isspace((unsigned char)k.back())) k.pop_back();
        char* v = eq + 1;
        while (*v && isspace((unsigned char)*v)) v++;
        std::string val(v);
        while (!val.empty() && (isspace((unsigned char)val.back()) || val.back() == '\r' || val.back() == '\n'))
            val.pop_back();
        if (strcasecmp(k.c_str(), key.c_str()) == 0) {
            fclose(f);
            return val;
        }
    }
    fclose(f);
    return key;
}

// Resolve host[:port] (or host*port) and start a non-blocking TCP connection,
// emitting the same "DIALING" / "CONNECT 115200" / "NO CARRIER" status lines
// that stock MidiLink sends over /dev/ttyS1 on MiSTer hardware.
static void start_dial(std::string target) {
    target = lookup_dir_alias(target);
    std::string host = target;
    std::string port = "23";
    size_t sep = target.find(':');
    if (sep == std::string::npos) sep = target.find('*');
    if (sep != std::string::npos) {
        host = target.substr(0, sep);
        port = target.substr(sep + 1);
        if (port.empty()) port = "23";
    }

    struct addrinfo hints{};
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo* res = nullptr;
    if (host.empty() || getaddrinfo(host.c_str(), port.c_str(), &hints, &res) != 0 || !res) {
        fprintf(stderr, "MODEM: DNS/address lookup failed for '%s:%s'\n", host.c_str(), port.c_str());
        queue_str("\r\nERROR: Unable to resolve host\r\n");
        return;
    }

    close_active(false);
    int fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) {
        freeaddrinfo(res);
        queue_str("\r\nNO CARRIER\r\n");
        return;
    }
    set_nonblock_nodelay(fd);

    int rc = connect(fd, res->ai_addr, res->ai_addrlen);
    freeaddrinfo(res);
    if (rc == 0) {
        g_active_fd  = fd;
        g_connecting = false;
        fprintf(stderr, "MODEM: Connected immediately to %s:%s\n", host.c_str(), port.c_str());
        queue_str("\r\nCONNECT 115200\r\n");
    } else if (errno == EINPROGRESS) {
        g_active_fd  = fd;
        g_connecting = true;
        fprintf(stderr, "MODEM: Dialing %s:%s (async)...\n", host.c_str(), port.c_str());
        queue_str("\r\nDIALING\r\n");
    } else {
        fprintf(stderr, "MODEM: Connect failed to %s:%s (%s)\n", host.c_str(), port.c_str(), strerror(errno));
        close(fd);
        queue_str("\r\nNO CARRIER\r\n");
    }
}

// Process one byte received from hayes_modem.sv's HPS UART TX pin: forward raw
// bytes straight to the TCP socket while connected, or interpret MidiLink's
// minimal AT command subset (ATDT<host:port>, AT&D0..2, ATTEL0, ATM0) offline.
static void handle_hps_byte(uint8_t b) {
    if (g_active_fd >= 0 && !g_connecting) {
        ssize_t n = send(g_active_fd, &b, 1, MSG_NOSIGNAL);
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            close_active(true);
        }
        return;
    }

    if (b == '\r') {
        std::string up = g_cmd_line;
        for (char& c : up) c = (char)toupper((unsigned char)c);
        g_cmd_line.clear();

        if (up.rfind("ATDT", 0) == 0) {
            start_dial(up.substr(4));
        } else if (up == "AT&D2") {
            g_dtr_mode = 2;
            queue_str("\r\nOK\r\n");
        } else if (up == "AT&D0" || up == "AT&D1") {
            g_dtr_mode = 1;
            queue_str("\r\nOK\r\n");
        } else if (up.rfind("AT", 0) == 0) {
            queue_str("\r\nOK\r\n");
        }
    } else if (b != '\n' && b != ' ') {
        if (g_cmd_line.size() < 120) g_cmd_line.push_back((char)b);
    }
}

void sim_modem_init(int listen_port, const char* dir_path) {
    sim_modem_shutdown();
    if (dir_path) g_dir_path = dir_path;
    if (listen_port > 0) {
        int fd = socket(AF_INET, SOCK_STREAM, 0);
        if (fd >= 0) {
            int one = 1;
            setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
            set_nonblock_nodelay(fd);
            struct sockaddr_in sa{};
            sa.sin_family      = AF_INET;
            sa.sin_addr.s_addr = htonl(INADDR_ANY);
            sa.sin_port        = htons((uint16_t)listen_port);
            if (bind(fd, (struct sockaddr*)&sa, sizeof(sa)) == 0 && listen(fd, 4) == 0) {
                g_listen_fd = fd;
                printf("MODEM: Listening for incoming Telnet calls on TCP port %d\n", listen_port);
            } else {
                fprintf(stderr, "MODEM: Warning - could not bind TCP port %d (%s)\n", listen_port, strerror(errno));
                close(fd);
            }
        }
    }
}

void sim_modem_shutdown(void) {
    if (g_active_fd >= 0) { close(g_active_fd); g_active_fd = -1; }
    if (g_listen_fd >= 0) { close(g_listen_fd); g_listen_fd = -1; }
    g_connecting = false;
    g_tx_q.clear();
    g_cmd_line.clear();
}

void sim_modem_clock(Vemu* top) {
    g_clk++;

    // DTR drop edge from hayes_modem.sv (uart_dtr 0 -> 1 means DTR deasserted)
    uint8_t cur_dtr = top->uart_dtr & 1;
    if (g_dtr_mode == 2 && !g_prev_dtr && cur_dtr && (g_active_fd >= 0)) {
        fprintf(stderr, "MODEM: DTR drop detected -> closing TCP socket\n");
        close_active(false);
    }
    g_prev_dtr = cur_dtr;

    // Periodic non-blocking socket poll (every 2048 clocks = ~143 us)
    if ((g_clk & 0x7FF) == 0) {
        if (g_active_fd >= 0 && g_connecting) {
            struct pollfd pfd{g_active_fd, POLLOUT, 0};
            int pr = poll(&pfd, 1, 0);
            if (pr > 0) {
                int err = 0;
                socklen_t elen = sizeof(err);
                getsockopt(g_active_fd, SOL_SOCKET, SO_ERROR, &err, &elen);
                if (err == 0) {
                    g_connecting = false;
                    fprintf(stderr, "MODEM: Outbound TCP connected!\n");
                    queue_str("\r\nCONNECT 115200\r\n");
                } else {
                    fprintf(stderr, "MODEM: Outbound TCP failed (%s)\n", strerror(err));
                    close_active(true);
                }
            }
        } else if (g_active_fd >= 0 && !g_connecting) {
            if (g_tx_q.size() < 1024) {
                uint8_t buf[512];
                ssize_t n = recv(g_active_fd, buf, sizeof(buf), MSG_DONTWAIT);
                if (n > 0) {
                    for (ssize_t i = 0; i < n; i++) g_tx_q.push_back(buf[i]);
                } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                    fprintf(stderr, "MODEM: Remote peer closed TCP connection\n");
                    close_active(true);
                }
            }
        } else if (g_listen_fd >= 0 && !cur_dtr && (g_clk & 0x1FFF) == 0) {
            struct sockaddr_in cli{};
            socklen_t clen = sizeof(cli);
            int cfd = accept(g_listen_fd, (struct sockaddr*)&cli, &clen);
            if (cfd >= 0) {
                set_nonblock_nodelay(cfd);
                if (g_active_fd >= 0) {
                    const char* busy = "\r\nBUSY\r\n";
                    send(cfd, busy, strlen(busy), MSG_NOSIGNAL);
                    close(cfd);
                } else {
                    g_active_fd  = cfd;
                    g_connecting = false;
                    fprintf(stderr, "MODEM: Incoming TCP connection accepted!\n");
                    queue_str("\r\nRING\r\nCONNECT 115200\r\n");
                }
            }
        }
    }

    // 115,200 bps UART RX (FPGA uart_txd -> HPS)
    uint8_t txd = top->uart_txd & 1;
    if (g_rx_bit < 0) {
        if (g_prev_txd == 1 && txd == 0) {
            g_rx_bit = 0;
            g_rx_cnt = HPS_DIV / 2;
            g_rx_acc = 0;
        }
    } else if (--g_rx_cnt <= 0) {
        if (g_rx_bit == 0) {
            if (txd == 0) { g_rx_bit = 1; g_rx_cnt = HPS_DIV; }
            else g_rx_bit = -1;
        } else if (g_rx_bit <= 8) {
            g_rx_acc |= (txd << (g_rx_bit - 1));
            g_rx_bit++;
            g_rx_cnt = HPS_DIV;
        } else {
            g_rx_bit = -1;
            handle_hps_byte(g_rx_acc);
        }
    }
    g_prev_txd = txd;

    // 115,200 bps UART TX (HPS -> FPGA uart_rxd), honoring FPGA uart_rts (active low)
    if (g_tx_bit < 0) {
        g_rxd_pin = 1;
        if (!g_tx_q.empty() && !top->uart_rts) {
            uint8_t b = g_tx_q.front();
            g_tx_q.pop_front();
            g_tx_shift = (uint16_t)((1u << 9) | ((uint16_t)b << 1));
            g_tx_bit   = 0;
            g_tx_cnt   = HPS_DIV;
            g_rxd_pin  = 0;
        }
    } else if (--g_tx_cnt <= 0) {
        g_tx_bit++;
        if (g_tx_bit >= 10) {
            g_tx_bit  = -1;
            g_rxd_pin = 1;
        } else {
            g_rxd_pin = (g_tx_shift >> g_tx_bit) & 1;
            g_tx_cnt  = HPS_DIV;
        }
    }

    top->uart_rxd = g_rxd_pin;
    top->uart_cts = 0; // HPS always ready
    top->uart_dsr = (g_active_fd >= 0 && !g_connecting) ? 0 : 1; // active-low DCD
}
