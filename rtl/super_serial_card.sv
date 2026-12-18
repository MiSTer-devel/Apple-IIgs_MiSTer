//============================================================================
//  Apple II Super Serial Card (Slot 2) — 6551 ACIA + DIP Switches + Firmware
//
//  Copyright (C) 2026 Apple-IIgs_MiSTer contributors
//  SPDX-License-Identifier: GPL-3.0-or-later
//
//  Hardware map (Slot 2):
//    $C0A0-$C0A7 (R)   : SW1 ($C0A1) & SW2 ($C0A2, bit 0 = /CTS) DIP switches
//    $C0A8/$C0AC (R/W) : 6551 ACIA Receive / Transmit Data Register
//    $C0A9/$C0AD (R/W) : 6551 ACIA Status Register (R, clears IRQ) / Programmed Reset (W)
//    $C0AA/$C0AE (R/W) : 6551 ACIA Command Register (DTR, IRD, RTS/TX-IRQ/Break, Echo, Parity)
//    $C0AB/$C0AF (R/W) : 6551 ACIA Control Register (Stop, WordLen, ClkSrc, Baud[3:0])
//    $C200-$C2FF (R)   : Clean-room Pascal 1.1 ($C20B=$01, $C20C=$31) + BASIC PR#2/IN#2 ROM
//
//  Includes a 32-byte internal RX safety buffer behind the 6551 RDR register
//  driving RTS backpressure so 19.2K / 57.6K / 115.2K transfers never overrun.
//============================================================================

`timescale 1ns / 1ps

module super_serial_card (
    input  wire        clk,           // 14.318181 MHz master clock
    input  wire        reset,
    input  wire        enable,        // 1 = Slot 2 Super Serial Card enabled
    input  wire        turbo_57k6,    // 1 = 19,200 setting (4'hF) runs at 57,600 bps (3x Turbo SSC)

    // CPU bus interface
    input  wire        io_sel,        // 1 = $C0A0-$C0AF device select
    input  wire        rom_sel,       // 1 = $C200-$C2FF slot ROM select
    input  wire        c8_sel,        // 1 = $C800-$CFFF expansion ROM select
    input  wire [10:0] addr11,        // CPU address[10:0]
    input  wire  [7:0] addr,          // CPU address[7:0]
    input  wire        we,            // 1 = write, 0 = read
    input  wire  [7:0] din,           // CPU write data
    output wire  [7:0] dout,          // combinational read data
    input  wire        cycle_end,     // 1-clk strobe at phi2 end of CPU cycle
    output wire        irq,           // active-high IRQ to CPU

    // Serial / Virtual Modem DCE interface
    output wire        txd,
    input  wire        rxd,
    output wire        rts_n,         // 0 = ready (combined software RTS + FIFO safety), 1 = throttle
    output wire        fifo_rts_n,    // 0 = 32B safety buffer has room, 1 = >=24B full
    output wire        sw_rts_n,      // 0 = 6551 Command[3:2] != 2'b00, 1 = software RTS deasserted
    output wire        dtr_n,         // 0 = DTR asserted (cmd[0]=1), 1 = DTR dropped (cmd[0]=0)
    input  wire        cts_n,         // 0 = Clear To Send, 1 = hold TDRE=0
    input  wire        dcd,           // 1 = Carrier Detected (-> Status[5] /DCD = 0)
    input  wire        dsr_n,         // 0 = Data Set Ready   (-> Status[6] /DSR = 0)
    output reg  [23:0] baud_div,      // 14.318181 MHz clocks/bit for hayes_modem auto-baud
    output wire [30:0] uart_setup     // rxuart-compatible setup word for hayes_modem
);

    // =========================================================================
    // 1. 6551 ACIA Registers & DIP Switches
    // =========================================================================
    reg [7:0] cmd_reg;
    reg [7:0] ctrl_reg;
    reg [7:0] rx_data;
    reg       rdrf;
    reg       ovrn_lat;
    reg       fe_lat;
    reg       pe_lat;
    reg       status_irq_lat;

    // 1-byte Transmit Data Register (TDR) feeding Transmit Shift Register (txuart)
    reg [7:0] tx_hold_data;
    reg       tx_hold_valid;

    // 32x10 packed internal RX safety FIFO ({pe, fe, data[7:0]}) behind 6551 RDR
    reg [9:0] rx_fifo [0:31];
    reg [4:0] rx_wptr;
    reg [4:0] rx_rptr;
    wire [4:0] rx_cnt   = rx_wptr - rx_rptr;
    wire       rx_empty = (rx_wptr == rx_rptr);
    wire       rx_full  = (rx_cnt == 5'd31);

    // Synchronize external modem status inputs
    reg [1:0] cts_sync, dcd_sync, dsr_sync;
    reg       prev_dcd_n;
    always @(posedge clk) begin
        cts_sync <= {cts_sync[0], cts_n};
        dcd_sync <= {dcd_sync[0], ~dcd};
        dsr_sync <= {dsr_sync[0], dsr_n};
    end
    wire live_cts_n = cts_sync[1];
    wire live_dcd_n = dcd_sync[1];
    wire live_dsr_n = dsr_sync[1];

    // Baud rate generator (1.8432 MHz 6551 XTAL mapped onto 14.318181 MHz clk)
    always @(*) begin
        case (ctrl_reg[3:0])
            4'h0: baud_div = 24'd124;    // 115,200 bps (always 115.2K; turbo_57k6 only scales 4'hF!)
            4'h1: baud_div = 24'd286364; // 50
            4'h2: baud_div = 24'd190909; // 75
            4'h3: baud_div = 24'd130165; // 110
            4'h4: baud_div = 24'd106455; // 134.5
            4'h5: baud_div = 24'd95455;  // 150
            4'h6: baud_div = 24'd47727;  // 300
            4'h7: baud_div = 24'd23864;  // 600
            4'h8: baud_div = 24'd11932;  // 1,200
            4'h9: baud_div = 24'd7955;   // 1,800
            4'hA: baud_div = 24'd5966;   // 2,400
            4'hB: baud_div = 24'd3977;   // 3,600
            4'hC: baud_div = 24'd2983;   // 4,800
            4'hD: baud_div = 24'd1989;   // 7,200
            4'hE: baud_div = 24'd1491;   // 9,600
            4'hF: baud_div = turbo_57k6 ? 24'd248 : 24'd746; // 19,200 (or 57,600 3x Turbo)
        endcase
    end

    wire [1:0] word_len   = ctrl_reg[6:5]; // 00=8, 01=7, 10=6, 11=5
    wire       parity_en  = cmd_reg[5];
    wire       parity_fix = cmd_reg[7];
    wire       dbl_stop   = ctrl_reg[7] && !(word_len == 2'b00 && parity_en);
    // rxuart bit 24: when fixed=0 -> 1=even, 0=odd; when fixed=1 -> 1=mark, 0=space
    wire       rx_pbit    = cmd_reg[7] ? ~cmd_reg[6] : cmd_reg[6];
    // txuart bit 24: when fixed=0 -> 1=odd,  0=even; when fixed=1 -> 1=mark, 0=space
    wire       tx_pbit    = ~cmd_reg[6];

    wire [30:0] rx_setup = {1'b0, word_len, dbl_stop, parity_en, parity_fix, rx_pbit, baud_div};
    wire [30:0] tx_setup = {1'b1, word_len, dbl_stop, parity_en, parity_fix, tx_pbit, baud_div};
    assign uart_setup = rx_setup;

    // =========================================================================
    // 2. UART Transceivers
    // =========================================================================
    wire       uart_rx_stb;
    wire [7:0] uart_rx_byte;
    wire       uart_rx_pe, uart_rx_fe;

    reg        uart_tx_wr;
    reg  [7:0] uart_tx_byte;
    wire       uart_tx_busy;
    wire       uart_txd_raw;

    reg [30:0] prev_tx_setup;
    reg        tx_reinit;
    always @(posedge clk) begin
        if (reset || !enable) begin
            prev_tx_setup <= 31'd0;
            tx_reinit     <= 1'b0;
        end else begin
            tx_reinit <= 1'b0;
            if (tx_setup != prev_tx_setup && !uart_tx_busy && !uart_tx_wr) begin
                prev_tx_setup <= tx_setup;
                tx_reinit     <= 1'b1;
            end
        end
    end

    rxuart rxuart_acia (
        .i_clk(clk),
        .i_reset(reset | ~enable),
        .i_setup(rx_setup),
        .i_uart_rx(enable ? rxd : 1'b1),
        .o_wr(uart_rx_stb),
        .o_data(uart_rx_byte),
        .o_break(),
        .o_parity_err(uart_rx_pe),
        .o_frame_err(uart_rx_fe),
        .o_ck_uart()
    );

    wire tx_break = enable && (cmd_reg[3:2] == 2'b11);
    txuart txuart_acia (
        .i_clk(clk),
        .i_reset(reset | ~enable | tx_reinit),
        .i_setup(tx_setup),
        .i_break(tx_break),
        .i_wr(uart_tx_wr),
        .i_data(uart_tx_byte),
        .i_cts_n(1'b0),
        .o_uart_tx(uart_txd_raw),
        .o_busy(uart_tx_busy)
    );

    assign txd        = enable ? (tx_break ? 1'b0 : uart_txd_raw) : 1'b1;
    assign dtr_n      = enable ? ~cmd_reg[0] : 1'b1;
    assign fifo_rts_n = enable ? (rx_cnt >= 5'd24) : 1'b0;
    assign sw_rts_n   = enable ? (cmd_reg[3:2] == 2'b00) : 1'b0;
    // Combined active-low /RTS output (software Command[3:2] + 32-byte RX safety buffer)
    assign rts_n      = enable ? (sw_rts_n | fifo_rts_n) : 1'b0;

    // 6551 Status Register ($C0A9):
    //   Bit 7: IRQ  (1 = unmasked interrupt pending; cleared on $C0A9 read)
    //   Bit 6: /DSR (0 = ready)
    //   Bit 5: /DCD (0 = carrier detected, 1 = no carrier)
    //   Bit 4: TDRE (1 = TDR empty AND /CTS low; forced 0 when /CTS is high!)
    //   Bit 3: RDRF (1 = RX byte ready in $C0A8; cleared on $C0A8 read)
    //   Bit 2: OVRN (1 = overrun)
    //   Bit 1: FE   (1 = framing error)
    //   Bit 0: PE   (1 = parity error)
    wire rx_irq_en   = cmd_reg[0] & ~cmd_reg[1];
    wire tx_irq_en   = cmd_reg[0] & (cmd_reg[3:2] == 2'b01);
    wire tdre        = ~tx_hold_valid & ~live_cts_n;
    wire irq_pending = (rx_irq_en & rdrf) | (tx_irq_en & tdre) | status_irq_lat;
    wire [7:0] status_reg = {irq_pending, live_dsr_n, live_dcd_n, tdre, rdrf, ovrn_lat, fe_lat, pe_lat};
    assign irq = enable & irq_pending;

    // =========================================================================
    // 3. Synchronous ACIA State Machine
    // =========================================================================

    reg rx_pe_d, rx_fe_d;
    always @(posedge clk) begin
        uart_tx_wr <= 1'b0;
        rx_pe_d    <= uart_rx_pe;
        rx_fe_d    <= uart_rx_fe;

        if (reset || !enable) begin
            cmd_reg        <= 8'h02; // IRD=1 (IRQ disabled), DTR=0, RTS=00
            ctrl_reg       <= 8'h1E; // 9600 8N1 internal BRG power-on state
            rx_data        <= 8'h00;
            rdrf           <= 1'b0;
            ovrn_lat       <= 1'b0;
            fe_lat         <= 1'b0;
            pe_lat         <= 1'b0;
            status_irq_lat <= 1'b0;
            tx_hold_data   <= 8'h00;
            tx_hold_valid  <= 1'b0;
            rx_wptr        <= 5'd0;
            rx_rptr        <= 5'd0;
            prev_dcd_n     <= 1'b1;
        end else begin
            // Detect /DCD transitions -> 6551 Status Interrupt when RX/Status IRQs enabled
            prev_dcd_n <= live_dcd_n;
            if (live_dcd_n != prev_dcd_n && rx_irq_en) begin
                status_irq_lat <= 1'b1;
            end

            // Enqueue incoming serial byte from rxuart into 32x10 packed safety buffer
            if (uart_rx_stb) begin
                if (!rx_full) begin
                    rx_fifo[rx_wptr] <= {uart_rx_pe | rx_pe_d, uart_rx_fe | rx_fe_d, uart_rx_byte};
                    rx_wptr          <= rx_wptr + 5'd1;
                end else begin
                    ovrn_lat <= 1'b1;
                end
                // 6551 Command[4] Echo Mode: retransmit received byte automatically
                if (cmd_reg[4] && !tx_hold_valid) begin
                    tx_hold_data  <= uart_rx_byte;
                    tx_hold_valid <= 1'b1;
                end
            end

            // Transfer TDR -> TSR (txuart) whenever txuart is idle and /CTS is low
            if (tx_hold_valid && !uart_tx_busy && !uart_tx_wr && !live_cts_n) begin
                uart_tx_byte  <= tx_hold_data;
                uart_tx_wr    <= 1'b1;
                tx_hold_valid <= 1'b0;
            end

            // CPU register read/write side effects at end of CPU cycle (phi2)
            if (io_sel && cycle_end && addr[3]) begin
                if (we) begin
                    case (addr[1:0])
                        2'd0: begin // $C0A8: Write Transmit Data Register
                            tx_hold_data  <= din;
                            tx_hold_valid <= 1'b1;
                        end
                        2'd1: begin // $C0A9: Programmed Reset
                            cmd_reg[4:0]   <= 5'b00010;
                            ovrn_lat       <= 1'b0;
                            status_irq_lat <= 1'b0;
                            tx_hold_valid  <= 1'b0;
                            rx_rptr        <= rx_wptr;
                            rdrf           <= 1'b0;
                        end
                        2'd2: begin // $C0AA: Write Command Register
                            cmd_reg <= din;
                            if (!din[0] || din[1]) begin
                                status_irq_lat <= 1'b0;
                            end
                        end
                        2'd3: begin // $C0AB: Write Control Register
                            ctrl_reg <= din;
                        end
                    endcase
                end else begin
                    case (addr[1:0])
                        2'd0: begin // $C0A8: Read Receive Data Register (clears RDRF & RX error flags)
                            rdrf     <= 1'b0;
                            ovrn_lat <= 1'b0;
                            fe_lat   <= 1'b0;
                            pe_lat   <= 1'b0;
                        end
                        2'd1: begin // $C0A9: Read Status Register (clears /DCD status IRQ latch; RDRF stays set!)
                            status_irq_lat <= 1'b0;
                        end
                        default: ;
                    endcase
                end
            end else if (!rdrf && !rx_empty) begin
                // Pop next buffered byte into 6551 RDR when idle between CPU register accesses
                pe_lat  <= rx_fifo[rx_rptr][9];
                fe_lat  <= rx_fifo[rx_rptr][8];
                rx_data <= rx_fifo[rx_rptr][7:0];
                rx_rptr <= rx_rptr + 5'd1;
                rdrf    <= 1'b1;
            end
        end
    end

    // =========================================================================
    // 4. DIP Switches ($C0A1 / $C0A2) & Clean-Room Pascal 1.1 + BASIC Slot ROM
    // =========================================================================
    // SW1 ($C0A1): 19,200 default baud (4'hF), Communications Mode (SW1-5 ON, SW1-6/7 OFF)
    wire [7:0] dsw1 = 8'hF7;
    // SW2 ($C0A2): 1 stop, 8 data, no parity, no LF after CR, IRQ ON (SW2-6 ON=0), bit 0 = /CTS
    wire [7:0] dsw2 = {7'b1111101, live_cts_n};
    wire [7:0] dip_dout = (addr[1] ? 8'hFF : dsw1) & (addr[0] ? 8'hFF : dsw2);

    reg [7:0] acia_dout;
    always @(*) begin
        case (addr[1:0])
            2'd0: acia_dout = rx_data;
            2'd1: acia_dout = status_reg;
            2'd2: acia_dout = cmd_reg;
            2'd3: acia_dout = ctrl_reg;
        endcase
    end

    function automatic [7:0] ssc_rom_byte(input [7:0] a);
        case (a)
            // Pascal 1.1 + BASIC Slot 2 Header ($C200-$C210):
            //   $00: CLV ; BVC $C216 (BASIC PR#2 / IN#2 entry)
            //   $05: $38 (SEC), $07: $18 (CLC), $0B: $01, $0C: $31 (Apple Super Serial Card ID)
            //   $0D..$10: Pascal 1.1 INIT ($6E), READ ($83), WRITE ($91), STATUS ($A1)
            8'h00: ssc_rom_byte = 8'hB8; 8'h01: ssc_rom_byte = 8'h50; 8'h02: ssc_rom_byte = 8'h13; 8'h03: ssc_rom_byte = 8'hEA;
            8'h04: ssc_rom_byte = 8'hEA; 8'h05: ssc_rom_byte = 8'h38; 8'h06: ssc_rom_byte = 8'hEA; 8'h07: ssc_rom_byte = 8'h18;
            8'h08: ssc_rom_byte = 8'hEA; 8'h09: ssc_rom_byte = 8'hEA; 8'h0A: ssc_rom_byte = 8'hEA; 8'h0B: ssc_rom_byte = 8'h01;
            8'h0C: ssc_rom_byte = 8'h31; 8'h0D: ssc_rom_byte = 8'h6E; 8'h0E: ssc_rom_byte = 8'h83; 8'h0F: ssc_rom_byte = 8'h91;
            8'h10: ssc_rom_byte = 8'hA1;
            // BASIC_ENTRY ($C216): release $CFFF (clears INTC8ROM) then auto-init 6551 + Ctrl-A screen holes via $C984 if DTR=0, hook KSW ($38)/CSW ($36)
            8'h16: ssc_rom_byte = 8'h48; 8'h17: ssc_rom_byte = 8'hAD; 8'h18: ssc_rom_byte = 8'hAA; 8'h19: ssc_rom_byte = 8'hC0;
            8'h1A: ssc_rom_byte = 8'h29; 8'h1B: ssc_rom_byte = 8'h01; 8'h1C: ssc_rom_byte = 8'hD0; 8'h1D: ssc_rom_byte = 8'h11;
            8'h1E: ssc_rom_byte = 8'h2C; 8'h1F: ssc_rom_byte = 8'hFF; 8'h20: ssc_rom_byte = 8'hCF; 8'h21: ssc_rom_byte = 8'h20;
            8'h22: ssc_rom_byte = 8'h84; 8'h23: ssc_rom_byte = 8'hC9; 8'h24: ssc_rom_byte = 8'hEA; 8'h25: ssc_rom_byte = 8'hEA;
            8'h26: ssc_rom_byte = 8'hEA; 8'h27: ssc_rom_byte = 8'hEA; 8'h28: ssc_rom_byte = 8'hEA; 8'h29: ssc_rom_byte = 8'hEA;
            8'h2A: ssc_rom_byte = 8'hEA; 8'h2B: ssc_rom_byte = 8'hEA; 8'h2C: ssc_rom_byte = 8'hEA; 8'h2D: ssc_rom_byte = 8'hEA;
            8'h2E: ssc_rom_byte = 8'hEA; 8'h2F: ssc_rom_byte = 8'hA5; 8'h30: ssc_rom_byte = 8'h39; 8'h31: ssc_rom_byte = 8'hC9;
            8'h32: ssc_rom_byte = 8'hC2; 8'h33: ssc_rom_byte = 8'hD0; 8'h34: ssc_rom_byte = 8'h0C; 8'h35: ssc_rom_byte = 8'hA5;
            8'h36: ssc_rom_byte = 8'h38; 8'h37: ssc_rom_byte = 8'hD0; 8'h38: ssc_rom_byte = 8'h08; 8'h39: ssc_rom_byte = 8'hA9;
            8'h3A: ssc_rom_byte = 8'h61; 8'h3B: ssc_rom_byte = 8'h85; 8'h3C: ssc_rom_byte = 8'h38; 8'h3D: ssc_rom_byte = 8'h68;
            8'h3E: ssc_rom_byte = 8'h4C; 8'h3F: ssc_rom_byte = 8'h61; 8'h40: ssc_rom_byte = 8'hC2; 8'h41: ssc_rom_byte = 8'hA5;
            8'h42: ssc_rom_byte = 8'h37; 8'h43: ssc_rom_byte = 8'hC9; 8'h44: ssc_rom_byte = 8'hC2; 8'h45: ssc_rom_byte = 8'hD0;
            8'h46: ssc_rom_byte = 8'h08; 8'h47: ssc_rom_byte = 8'hA5; 8'h48: ssc_rom_byte = 8'h36; 8'h49: ssc_rom_byte = 8'hD0;
            8'h4A: ssc_rom_byte = 8'h04; 8'h4B: ssc_rom_byte = 8'hA9; 8'h4C: ssc_rom_byte = 8'h50; 8'h4D: ssc_rom_byte = 8'h85;
            8'h4E: ssc_rom_byte = 8'h36; 8'h4F: ssc_rom_byte = 8'h68;
            // BASIC_OUT ($C250 -> BIT $CFFF ; JMP $C800 Ctrl-A processor!) & BASIC_IN ($C261)
            8'h50: ssc_rom_byte = 8'h2C; 8'h51: ssc_rom_byte = 8'hFF; 8'h52: ssc_rom_byte = 8'hCF; 8'h53: ssc_rom_byte = 8'h4C;
            8'h54: ssc_rom_byte = 8'h00; 8'h55: ssc_rom_byte = 8'hC8; 8'h56: ssc_rom_byte = 8'hEA; 8'h57: ssc_rom_byte = 8'hEA;
            8'h58: ssc_rom_byte = 8'hEA; 8'h59: ssc_rom_byte = 8'hEA; 8'h5A: ssc_rom_byte = 8'hEA; 8'h5B: ssc_rom_byte = 8'hEA;
            8'h5C: ssc_rom_byte = 8'hEA; 8'h5D: ssc_rom_byte = 8'hEA; 8'h5E: ssc_rom_byte = 8'hEA; 8'h5F: ssc_rom_byte = 8'hEA;
            8'h60: ssc_rom_byte = 8'hEA; 8'h61: ssc_rom_byte = 8'hAD; 8'h62: ssc_rom_byte = 8'hA9; 8'h63: ssc_rom_byte = 8'hC0;
            8'h64: ssc_rom_byte = 8'h29; 8'h65: ssc_rom_byte = 8'h08; 8'h66: ssc_rom_byte = 8'hF0; 8'h67: ssc_rom_byte = 8'hF9;
            8'h68: ssc_rom_byte = 8'hAD; 8'h69: ssc_rom_byte = 8'hA8; 8'h6A: ssc_rom_byte = 8'hC0; 8'h6B: ssc_rom_byte = 8'h09;
            8'h6C: ssc_rom_byte = 8'h80; 8'h6D: ssc_rom_byte = 8'h60;
            // PASCAL_INIT ($C26E), PASCAL_READ ($C283), PASCAL_WRITE ($C291), PASCAL_STATUS ($C2A1)
            8'h6E: ssc_rom_byte = 8'hB9; 8'h6F: ssc_rom_byte = 8'h81; 8'h70: ssc_rom_byte = 8'hC0; 8'h71: ssc_rom_byte = 8'h4A;
            8'h72: ssc_rom_byte = 8'h4A; 8'h73: ssc_rom_byte = 8'h4A; 8'h74: ssc_rom_byte = 8'h4A; 8'h75: ssc_rom_byte = 8'h09;
            8'h76: ssc_rom_byte = 8'h10; 8'h77: ssc_rom_byte = 8'h99; 8'h78: ssc_rom_byte = 8'h8B; 8'h79: ssc_rom_byte = 8'hC0;
            8'h7A: ssc_rom_byte = 8'hA9; 8'h7B: ssc_rom_byte = 8'h0B; 8'h7C: ssc_rom_byte = 8'h99; 8'h7D: ssc_rom_byte = 8'h8A;
            8'h7E: ssc_rom_byte = 8'hC0; 8'h7F: ssc_rom_byte = 8'hA2; 8'h80: ssc_rom_byte = 8'h00; 8'h81: ssc_rom_byte = 8'h18;
            8'h82: ssc_rom_byte = 8'h60; 8'h83: ssc_rom_byte = 8'hB9; 8'h84: ssc_rom_byte = 8'h89; 8'h85: ssc_rom_byte = 8'hC0;
            8'h86: ssc_rom_byte = 8'h29; 8'h87: ssc_rom_byte = 8'h08; 8'h88: ssc_rom_byte = 8'hF0; 8'h89: ssc_rom_byte = 8'hF9;
            8'h8A: ssc_rom_byte = 8'hB9; 8'h8B: ssc_rom_byte = 8'h88; 8'h8C: ssc_rom_byte = 8'hC0; 8'h8D: ssc_rom_byte = 8'hA2;
            8'h8E: ssc_rom_byte = 8'h00; 8'h8F: ssc_rom_byte = 8'h18; 8'h90: ssc_rom_byte = 8'h60; 8'h91: ssc_rom_byte = 8'h48;
            8'h92: ssc_rom_byte = 8'hB9; 8'h93: ssc_rom_byte = 8'h89; 8'h94: ssc_rom_byte = 8'hC0; 8'h95: ssc_rom_byte = 8'h29;
            8'h96: ssc_rom_byte = 8'h10; 8'h97: ssc_rom_byte = 8'hF0; 8'h98: ssc_rom_byte = 8'hF9; 8'h99: ssc_rom_byte = 8'h68;
            8'h9A: ssc_rom_byte = 8'h99; 8'h9B: ssc_rom_byte = 8'h88; 8'h9C: ssc_rom_byte = 8'hC0; 8'h9D: ssc_rom_byte = 8'hA2;
            8'h9E: ssc_rom_byte = 8'h00; 8'h9F: ssc_rom_byte = 8'h18; 8'hA0: ssc_rom_byte = 8'h60; 8'hA1: ssc_rom_byte = 8'hA2;
            8'hA2: ssc_rom_byte = 8'h00; 8'hA3: ssc_rom_byte = 8'hC9; 8'hA4: ssc_rom_byte = 8'h00; 8'hA5: ssc_rom_byte = 8'hD0;
            8'hA6: ssc_rom_byte = 8'h09; 8'hA7: ssc_rom_byte = 8'hB9; 8'hA8: ssc_rom_byte = 8'h89; 8'hA9: ssc_rom_byte = 8'hC0;
            8'hAA: ssc_rom_byte = 8'h29; 8'hAB: ssc_rom_byte = 8'h10; 8'hAC: ssc_rom_byte = 8'hF0; 8'hAD: ssc_rom_byte = 8'h09;
            8'hAE: ssc_rom_byte = 8'h38; 8'hAF: ssc_rom_byte = 8'h60; 8'hB0: ssc_rom_byte = 8'hB9; 8'hB1: ssc_rom_byte = 8'h89;
            8'hB2: ssc_rom_byte = 8'hC0; 8'hB3: ssc_rom_byte = 8'h29; 8'hB4: ssc_rom_byte = 8'h08; 8'hB5: ssc_rom_byte = 8'hD0;
            8'hB6: ssc_rom_byte = 8'hF7; 8'hB7: ssc_rom_byte = 8'h18; 8'hB8: ssc_rom_byte = 8'h60;
            default: ssc_rom_byte = 8'h00;
        endcase
    endfunction

    // 2 KB $C800-$CFFF expansion ROM (1 synchronous M10K, 0 ALMs; settles 13 ticks before 1MHz phi2)
    wire [7:0] c8_rom_q;
    rom #(
        .AW(11),
        .DW(8),
        .memfile("rtl/roms/ssc_c8_rom.hex")
    ) ssc_c8_rom_inst (
        .clock   (clk),
        .ce      (1'b1),
        .address (addr11),
        .q       (c8_rom_q)
    );

    assign dout = c8_sel  ? c8_rom_q :
                  rom_sel ? ssc_rom_byte(addr) :
                  (addr[3] ? acia_dout : dip_dout);

endmodule
