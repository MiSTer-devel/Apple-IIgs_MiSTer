//============================================================================
//  Passport Designs / Yamaha Apple II MIDI Interface Card
//
//  Copyright (C) 2026 Apple-IIgs_MiSTer contributors
//  SPDX-License-Identifier: GPL-3.0-or-later
//
//  Hardware map ($C0n0-$C0nF, Slot 2 or Slot 4):
//    $C0n0-$C0n7 : Motorola MC6840 PTM (3 x 16-bit / dual-8-bit timers + /IRQ)
//    $C0n8       : Motorola MC6850 ACIA Control (W) / Status (R)
//    $C0n9       : Motorola MC6850 ACIA Transmit Data (W) / Receive Data (R)
//============================================================================

`timescale 1ns / 1ps

module passport_midi (
    input  wire       clk,        // 14.318181 MHz master clock
    input  wire       reset,
    input  wire       enable,
    input  wire       ph0_en,     // 1.023 MHz Apple II PH0 enable for MC6840 E clock
    input  wire       bus_ce,     // phi2 & RDY end-of-cycle commit strobe

    // CPU /DEVSEL bus ($C0n0-$C0nF)
    input  wire       dev_sel,
    input  wire [3:0] addr,
    input  wire       we,
    input  wire [7:0] din,
    output reg  [7:0] dout,
    output wire       irq,        // Active-high card IRQ

    // Serial MIDI (31,250 bps 8N1, idle high = 1'b1)
    output wire       midi_tx,
    input  wire       midi_rx
);

    // =========================================================================
    // 1. Motorola MC6840 Programmable Timer Module ($C0n0-$C0n7)
    // =========================================================================
    reg  [7:0] cr [0:2];          // CR1, CR2, CR3
    reg [15:0] latch [0:2];       // Reload latches T1..T3
    reg [15:0] cnt   [0:2];       // Live counters T1..T3
    reg  [2:0] t_if;              // Timer 1..3 interrupt status flags
    reg  [2:0] t_fired;           // Single-shot gate (mode[0]==1 -> one IRQ per reload)
    reg  [7:0] msb_buf;           // Write MSB buffer latch
    reg  [7:0] lsb_buf;           // Read LSB buffer latch
    reg  [2:0] sr_read_armed;     // Per-timer SR read seen -> next counter read or latch write clears t_if[k]
    reg  [2:0] t3_div8;           // Optional CR3[0] ÷8 prescaler on Timer 3

    wire       ptm_preset = cr[0][0];
    wire       ptm_any_irq = (t_if[0] & cr[0][6]) |
                             (t_if[1] & cr[1][6]) |
                             (t_if[2] & cr[2][6]);
    wire [7:0] ptm_sr = {ptm_any_irq, 4'b0000, t_if[2], t_if[1], t_if[0]};

    // =========================================================================
    // 2. Motorola MC6850 ACIA ($C0n8-$C0n9, 500 kHz E/2 -> ÷16 = 31,250 bps)
    // =========================================================================
    reg  [7:0] acia_cr;
    wire       acia_mreset = (acia_cr[1:0] == 2'b11);

    // Baud divider: ÷1 = 29 (500 kbps), ÷16 = 458 (31,262 bps MIDI), ÷64 = 1833 (7,812 bps)
    wire [23:0] acia_div = (acia_cr[1:0] == 2'b00) ? 24'd29   :
                           (acia_cr[1:0] == 2'b10) ? 24'd1833 : 24'd458;

    // MC6850 CR[4:2] word select:
    //   000=7E2, 001=7O2, 010=7E1, 011=7O1, 100=8N2, 101=8N1 (MIDI std), 110=8E1, 111=8O1
    wire [1:0] acia_wlen   = acia_cr[4] ? 2'b00 : 2'b01; // 00=8-bit, 01=7-bit
    wire       acia_dblstp = (acia_cr[4:3] == 2'b00) || (acia_cr[4:2] == 3'b100);
    wire       acia_paren  = !acia_cr[4] || acia_cr[3];
    wire       acia_peven  = ~acia_cr[2];

    wire [30:0] rx_setup = {1'b0, acia_wlen, acia_dblstp, acia_paren, 1'b0,  acia_peven, acia_div};
    wire [30:0] tx_setup = {1'b1, acia_wlen, acia_dblstp, acia_paren, 1'b0, ~acia_peven, acia_div};

    wire       uart_rx_stb;
    wire [7:0] uart_rx_byte;
    wire       uart_rx_pe, uart_rx_fe;

    reg        uart_tx_wr;
    reg  [7:0] uart_tx_byte;
    wire       uart_tx_busy;
    wire       uart_txd_raw;

    reg  [7:0] tx_hold_data;
    reg        tx_hold_valid;

    // 32x10 packed RX FIFO ({pe, fe, data[7:0]}) so SysEx bursts never drop bytes
    reg  [9:0] rx_fifo [0:31];
    reg  [4:0] rx_wptr;
    reg  [4:0] rx_rptr;
    wire       rx_empty = (rx_wptr == rx_rptr);
    wire       rx_full  = ((rx_wptr - rx_rptr) == 5'd31);

    reg  [7:0] acia_rdr;
    reg        acia_rdrf;
    reg        acia_ovrn;
    reg        acia_fe;
    reg        acia_pe;
    reg        rx_pe_d, rx_fe_d;

    rxuart rxuart_midi (
        .i_clk        (clk),
        .i_reset      (reset | ~enable),
        .i_setup      (rx_setup),
        .i_uart_rx    ((enable && !acia_mreset) ? midi_rx : 1'b1),
        .o_wr         (uart_rx_stb),
        .o_data       (uart_rx_byte),
        .o_break      (),
        .o_parity_err (uart_rx_pe),
        .o_frame_err  (uart_rx_fe),
        .o_ck_uart    ()
    );

    wire acia_break = enable && !acia_mreset && (acia_cr[6:5] == 2'b11);
    txuart txuart_midi (
        .i_clk     (clk),
        .i_reset   (reset | ~enable | acia_mreset),
        .i_setup   (tx_setup),
        .i_break   (acia_break),
        .i_wr      (uart_tx_wr),
        .i_data    (uart_tx_byte),
        .i_cts_n   (1'b0),
        .o_uart_tx (uart_txd_raw),
        .o_busy    (uart_tx_busy)
    );

    assign midi_tx = enable ? (acia_break ? 1'b0 : uart_txd_raw) : 1'b1;

    wire acia_tdre      = ~tx_hold_valid;
    wire acia_tx_irq_en = (acia_cr[6:5] == 2'b01) && !acia_mreset;
    wire acia_rx_irq_en = acia_cr[7] && !acia_mreset;
    wire acia_irq_pend  = (acia_rx_irq_en & (acia_rdrf | acia_ovrn)) |
                          (acia_tx_irq_en & acia_tdre);
    wire [7:0] acia_sr  = {acia_irq_pend, acia_pe, acia_ovrn, acia_fe, 2'b00, acia_tdre, acia_rdrf};

    assign irq = enable & (ptm_any_irq | acia_irq_pend);

    // Combinational CPU read mux
    always @(*) begin
        dout = 8'h00;
        if (!addr[3]) begin
            case (addr[2:0])
                3'd1: dout = ptm_sr;
                3'd2: dout = cnt[0][15:8];
                3'd3: dout = lsb_buf;
                3'd4: dout = cnt[1][15:8];
                3'd5: dout = lsb_buf;
                3'd6: dout = cnt[2][15:8];
                3'd7: dout = lsb_buf;
                default: dout = 8'h00;
            endcase
        end else begin
            dout = addr[0] ? acia_rdr : acia_sr;
        end
    end

    integer k;
    always @(posedge clk) begin
        uart_tx_wr <= 1'b0;
        rx_pe_d    <= uart_rx_pe;
        rx_fe_d    <= uart_rx_fe;

        if (reset || !enable) begin
            cr[0]          <= 8'h01; // Preset active at hardware reset
            cr[1]          <= 8'h00;
            cr[2]          <= 8'h00;
            for (k = 0; k < 3; k = k + 1) begin
                latch[k]   <= 16'hFFFF;
                cnt[k]     <= 16'hFFFF;
            end
            t_if           <= 3'b000;
            t_fired        <= 3'b000;
            msb_buf        <= 8'h00;
            lsb_buf        <= 8'h00;
            sr_read_armed  <= 3'b000;
            t3_div8        <= 3'd0;

            acia_cr        <= 8'h03; // Master reset state
            tx_hold_data   <= 8'h00;
            tx_hold_valid  <= 1'b0;
            rx_wptr        <= 5'd0;
            rx_rptr        <= 5'd0;
            acia_rdr       <= 8'h00;
            acia_rdrf      <= 1'b0;
            acia_ovrn      <= 1'b0;
            acia_fe        <= 1'b0;
            acia_pe        <= 1'b0;
        end else begin
            // 1. MC6840 PTM timer ticks on 1.023 MHz PH0
            if (ptm_preset) begin
                for (k = 0; k < 3; k = k + 1)
                    cnt[k] <= latch[k];
                t_if          <= 3'b000;
                t_fired       <= 3'b000;
                sr_read_armed <= 3'b000;
                t3_div8       <= 3'd0;
            end else if (ph0_en) begin
                t3_div8 <= t3_div8 + 3'd1;
                for (k = 0; k < 3; k = k + 1) begin
                    if ((k != 2) || !cr[2][0] || (t3_div8 == 3'd7)) begin
                        if (cr[k][2]) begin
                            // Dual 8-bit mode: LSB counts down modulo (latch[7:0]+1); when LSB wraps, MSB decrements
                            if (cnt[k][7:0] == 8'h00) begin
                                cnt[k][7:0] <= latch[k][7:0];
                                if (cnt[k][15:8] == 8'h00) begin
                                    cnt[k][15:8] <= latch[k][15:8];
                                    if (!cr[k][5] || !t_fired[k]) begin
                                        t_if[k]    <= 1'b1;
                                        t_fired[k] <= 1'b1;
                                    end
                                end else begin
                                    cnt[k][15:8] <= cnt[k][15:8] - 8'd1;
                                end
                            end else begin
                                cnt[k][7:0] <= cnt[k][7:0] - 8'd1;
                            end
                        end else begin
                            // 16-bit mode: counts down modulo (latch + 1)
                            if (cnt[k] == 16'h0000) begin
                                cnt[k] <= latch[k];
                                if (!cr[k][5] || !t_fired[k]) begin
                                    t_if[k]    <= 1'b1;
                                    t_fired[k] <= 1'b1;
                                end
                            end else begin
                                cnt[k] <= cnt[k] - 16'd1;
                            end
                        end
                    end
                end
            end

            // 2. MC6850 ACIA RX enqueue & TX handoff
            if (!acia_mreset) begin
                if (uart_rx_stb) begin
                    if (!rx_full) begin
                        rx_fifo[rx_wptr] <= {uart_rx_pe | rx_pe_d, uart_rx_fe | rx_fe_d, uart_rx_byte};
                        rx_wptr          <= rx_wptr + 5'd1;
                    end else begin
                        acia_ovrn <= 1'b1;
                    end
                end

                if (tx_hold_valid && !uart_tx_busy && !uart_tx_wr) begin
                    uart_tx_byte  <= tx_hold_data;
                    uart_tx_wr    <= 1'b1;
                    tx_hold_valid <= 1'b0;
                end
            end

            // 3. CPU bus accesses ($C0n0-$C0nF)
            if (dev_sel && bus_ce) begin
                if (!addr[3]) begin
                    // MC6840 PTM
                    if (we) begin
                        case (addr[2:0])
                            3'd0: begin
                                if (cr[1][0]) cr[0] <= din;
                                else          cr[2] <= din;
                            end
                            3'd1: cr[1] <= din;
                            3'd2, 3'd4, 3'd6: msb_buf <= din;
                            3'd3: begin
                                latch[0]   <= {msb_buf, din};
                                if (!cr[0][4] || ptm_preset) begin
                                    cnt[0]           <= {msb_buf, din};
                                    t_if[0]          <= 1'b0;
                                    sr_read_armed[0] <= 1'b0;
                                    t_fired[0]       <= 1'b0;
                                end
                            end
                            3'd5: begin
                                latch[1]   <= {msb_buf, din};
                                if (!cr[1][4] || ptm_preset) begin
                                    cnt[1]           <= {msb_buf, din};
                                    t_if[1]          <= 1'b0;
                                    sr_read_armed[1] <= 1'b0;
                                    t_fired[1]       <= 1'b0;
                                end
                            end
                            3'd7: begin
                                latch[2]   <= {msb_buf, din};
                                if (!cr[2][4] || ptm_preset) begin
                                    cnt[2]           <= {msb_buf, din};
                                    t_if[2]          <= 1'b0;
                                    sr_read_armed[2] <= 1'b0;
                                    t_fired[2]       <= 1'b0;
                                end
                            end
                        endcase
                    end else begin
                        case (addr[2:0])
                            3'd1: sr_read_armed <= sr_read_armed | t_if;
                            3'd2: begin
                                lsb_buf <= cnt[0][7:0];
                                if (sr_read_armed[0]) begin
                                    t_if[0]          <= 1'b0;
                                    sr_read_armed[0] <= 1'b0;
                                end
                            end
                            3'd4: begin
                                lsb_buf <= cnt[1][7:0];
                                if (sr_read_armed[1]) begin
                                    t_if[1]          <= 1'b0;
                                    sr_read_armed[1] <= 1'b0;
                                end
                            end
                            3'd6: begin
                                lsb_buf <= cnt[2][7:0];
                                if (sr_read_armed[2]) begin
                                    t_if[2]          <= 1'b0;
                                    sr_read_armed[2] <= 1'b0;
                                end
                            end
                            default: ;
                        endcase
                    end
                end else begin
                    // MC6850 ACIA ($C0n8 = Control/Status, $C0n9 = Data)
                    if (we) begin
                        if (!addr[0]) begin
                            acia_cr <= din;
                            if (din[1:0] == 2'b11) begin
                                tx_hold_valid <= 1'b0;
                                rx_rptr       <= rx_wptr;
                                acia_rdrf     <= 1'b0;
                                acia_ovrn     <= 1'b0;
                                acia_fe       <= 1'b0;
                                acia_pe       <= 1'b0;
                            end
                        end else if (!acia_mreset) begin
                            tx_hold_data  <= din;
                            tx_hold_valid <= 1'b1;
                        end
                    end else if (addr[0]) begin
                        acia_rdrf <= 1'b0;
                        acia_ovrn <= 1'b0;
                        acia_fe   <= 1'b0;
                        acia_pe   <= 1'b0;
                    end
                end
            end else if (!acia_mreset && !acia_rdrf && !rx_empty) begin
                acia_pe   <= rx_fifo[rx_rptr][9];
                acia_fe   <= rx_fifo[rx_rptr][8];
                acia_rdr  <= rx_fifo[rx_rptr][7:0];
                rx_rptr   <= rx_rptr + 5'd1;
                acia_rdrf <= 1'b1;
            end
        end
    end

endmodule
