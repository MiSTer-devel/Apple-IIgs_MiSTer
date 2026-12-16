//============================================================================
//  USRobotics Courier HST / Hayes AT Virtual Telnet Modem for Apple IIgs
//
//  Sits between the Apple IIgs Z8530 SCC serial channel and MiSTer's HPS
//  UART (/dev/ttyS1, backed by stock MidiLink TCP mode on FPGA hardware or
//  POSIX TCP sockets in Verilator vsim).
//
//  Ultra-compact sequential architecture (~450 ALMs + 3 M10K BRAMs:
//  2 KB RX FIFO + 512 B TX FIFO, zero multi-port array mux unrolling).
//============================================================================

`timescale 1ns / 1ps

module hayes_modem #(
    parameter integer CLK_HZ      = 14318181,
    parameter integer GUARD_TICKS = 14318181,   // 1.0s default +++ guard (50 * 20ms)
    parameter integer RING_TICKS  = 42954543    // 3.0s between RINGs
) (
    input  wire        clk,
    input  wire        reset,
    input  wire        enable,           // 1 = Virtual HST Modem active
    input  wire        listen_enable,    // 1 = Accept incoming calls, 0 = reject
    input  wire        force_auto_ans,   // 1 = Force auto-answer on 1st ring (OSD)

    // Apple IIgs Z8530 SCC / Slot 2 Super Serial Card DTE side
    input  wire        scc_txd,
    output wire        scc_rxd,
    input  wire        scc_rts_n,        // 0 = DTE RX FIFO has room, 1 = FIFO backpressure
    input  wire        scc_sw_rts_n,     // 0 = DTE software RTS active (always 0 on Z8530; 6551 RTS on SSC)
    input  wire        scc_dtr_n,        // 0 = DTR/HSKo asserted, 1 = deasserted
    output wire        scc_cts_n,        // 0 = Clear To Send to IIgs (HSKi / 6551 /CTS)
    output wire        scc_dcd,          // 1 = Carrier Detect to IIgs (GPi / 6551 /DCD=0), 0 = No Carrier
    input  wire [23:0] scc_baud_div,
    input  wire [30:0] scc_uart_setup,

    // MiSTer HPS /dev/ttyS1 (MidiLink TCP or vsim socket bridge) side
    output wire        hps_txd,
    input  wire        hps_rxd,
    output wire        hps_rts_n,
    input  wire        hps_cts_n,
    output reg         hps_dtr_n,
    input  wire        hps_dsr_n,
    input  wire [31:0] hps_uart_speed
);

    // =========================================================================
    // 1. SCC-side & HPS-side UART Transceivers (Auto-Baud Bridge)
    // =========================================================================
    wire [23:0] safe_scc_div = (scc_baud_div < 24'd4) ? 24'd1492 : scc_baud_div;
    wire [30:0] scc_rx_setup = {1'b0, scc_uart_setup[29:24], safe_scc_div};
    wire [30:0] scc_tx_setup = {1'b1, scc_uart_setup[29:25], ~scc_uart_setup[24], safe_scc_div};

    reg [23:0] hps_div;
    always @(*) begin
        case (hps_uart_speed)
            32'd300:    hps_div = 24'd47727;
            32'd600:    hps_div = 24'd23864;
            32'd1200:   hps_div = 24'd11932;
            32'd2400:   hps_div = 24'd5966;
            32'd4800:   hps_div = 24'd2983;
            32'd9600:   hps_div = 24'd1491;
            32'd14400:  hps_div = 24'd994;
            32'd19200:  hps_div = 24'd746;
            32'd31250:  hps_div = 24'd458;
            32'd38400:  hps_div = 24'd373;
            32'd57600:  hps_div = 24'd249;
            32'd115200: hps_div = 24'd124;
            32'd230400: hps_div = 24'd62;
            32'd460800: hps_div = 24'd31;
            default:    hps_div = 24'd124;
        endcase
    end
    wire [30:0] hps_setup = {7'b1000000, hps_div};

    wire       dte_rx_stb;
    wire [7:0] dte_rx_byte;
    reg        dte_tx_wr;
    reg  [7:0] dte_tx_byte;
    wire       dte_tx_busy;

    reg [30:0] prev_scc_tx_setup;
    reg        dte_tx_reinit;
    always @(posedge clk) begin
        if (reset) begin
            prev_scc_tx_setup <= 31'd0;
            dte_tx_reinit     <= 1'b0;
        end else begin
            dte_tx_reinit <= 1'b0;
            if (scc_tx_setup != prev_scc_tx_setup && !dte_tx_busy && !dte_tx_wr) begin
                prev_scc_tx_setup <= scc_tx_setup;
                dte_tx_reinit     <= 1'b1;
            end
        end
    end

    rxuart rxuart_dte (
        .i_clk(clk),
        .i_reset(reset | ~enable),
        .i_setup(scc_rx_setup),
        .i_uart_rx(enable ? scc_txd : 1'b1),
        .o_wr(dte_rx_stb),
        .o_data(dte_rx_byte),
        .o_break(), .o_parity_err(), .o_frame_err(), .o_ck_uart()
    );

    txuart txuart_dte (
        .i_clk(clk),
        .i_reset(reset | ~enable | dte_tx_reinit),
        .i_setup(scc_tx_setup),
        .i_break(1'b0),
        .i_wr(dte_tx_wr),
        .i_data(dte_tx_byte),
        .i_cts_n(1'b0),
        .o_uart_tx(scc_rxd),
        .o_busy(dte_tx_busy)
    );

    wire       hps_rx_stb;
    wire [7:0] hps_rx_byte;
    reg        hps_tx_wr;
    reg  [7:0] hps_tx_byte;
    wire       hps_tx_busy;

    reg [23:0] prev_hps_div;
    reg        hps_tx_reinit;
    always @(posedge clk) begin
        if (reset) begin
            prev_hps_div  <= 24'd0;
            hps_tx_reinit <= 1'b0;
        end else begin
            hps_tx_reinit <= 1'b0;
            if (hps_div != prev_hps_div && !hps_tx_busy && !hps_tx_wr) begin
                prev_hps_div  <= hps_div;
                hps_tx_reinit <= 1'b1;
            end
        end
    end

    rxuart rxuart_hps (
        .i_clk(clk),
        .i_reset(reset | ~enable),
        .i_setup(hps_setup),
        .i_uart_rx(enable ? hps_rxd : 1'b1),
        .o_wr(hps_rx_stb),
        .o_data(hps_rx_byte),
        .o_break(), .o_parity_err(), .o_frame_err(), .o_ck_uart()
    );

    txuart txuart_hps (
        .i_clk(clk),
        .i_reset(reset | ~enable | hps_tx_reinit),
        .i_setup({1'b0, hps_setup[29:0]}),
        .i_break(1'b0),
        .i_wr(hps_tx_wr),
        .i_data(hps_tx_byte),
        .i_cts_n((m_state == M_ONLINE) ? hps_cts_n : 1'b0),
        .o_uart_tx(hps_txd),
        .o_busy(hps_tx_busy)
    );

    // =========================================================================
    // 2. Elastic BRAM FIFOs: 2 KB RX (HPS -> DTE) & 512 B TX (Modem/DTE -> HPS)
    // =========================================================================
    reg  [10:0] rx_wptr, rx_rptr;
    wire [10:0] rx_count = rx_wptr - rx_rptr;
    wire        rx_full  = (rx_count == 11'h7FF);
    wire        rx_empty = (rx_wptr == rx_rptr);
    reg         rx_push;
    reg  [7:0]  rx_push_data;
    wire [7:0]  rx_ram_q;

    assign hps_rts_n = (rx_count >= 11'd1536);

/* verilator lint_off PINMISSING */
`ifdef VERILATOR
    dpram #(.widthad_a(11), .prefix("mdmrx")) rx_fifo_ram
`else
    bram #(.widthad_a(11)) rx_fifo_ram
`endif
    (
        .clock_a(clk),
        .wren_a(rx_push & ~rx_full),
        .address_a(rx_wptr),
        .data_a(rx_push_data),
        .q_a(),
        .clock_b(clk),
        .wren_b(1'b0),
        .address_b(rx_rptr),
        .data_b(8'h00),
        .q_b(rx_ram_q),
`ifdef VERILATOR
        .byteena_a(1'b1), .byteena_b(1'b1), .ce_a(1'b1), .enable_b(1'b1)
`else
        .enable_a(1'b1), .enable_b(1'b1)
`endif
    );

    reg  [8:0] tx_wptr, tx_rptr;
    wire [8:0] tx_count = tx_wptr - tx_rptr;
    wire       tx_full  = (tx_count == 9'h1FF);
    wire       tx_empty = (tx_wptr == tx_rptr);
    reg        tx_push;
    reg  [7:0] tx_push_data;
    wire [7:0] tx_ram_q;

`ifdef VERILATOR
    dpram #(.widthad_a(9), .prefix("mdmtx")) tx_fifo_ram
`else
    bram #(.widthad_a(9)) tx_fifo_ram
`endif
    (
        .clock_a(clk),
        .wren_a(tx_push & ~tx_full),
        .address_a(tx_wptr),
        .data_a(tx_push_data),
        .q_a(),
        .clock_b(clk),
        .wren_b(1'b0),
        .address_b(tx_rptr),
        .data_b(8'h00),
        .q_b(tx_ram_q),
`ifdef VERILATOR
        .byteena_a(1'b1), .byteena_b(1'b1), .ce_a(1'b1), .enable_b(1'b1)
`else
        .enable_a(1'b1), .enable_b(1'b1)
`endif
    );
/* verilator lint_on PINMISSING */

    reg [1:0] hps_dsr_sync, scc_dtr_sync, scc_rts_sync, hps_cts_sync;
    always @(posedge clk) begin
        hps_dsr_sync <= {hps_dsr_sync[0], hps_dsr_n};
        scc_dtr_sync <= {scc_dtr_sync[0], scc_dtr_n};
        scc_rts_sync <= {scc_rts_sync[0], scc_sw_rts_n};
        hps_cts_sync <= {hps_cts_sync[0], hps_cts_n};
    end
    wire hps_carrier  = ~hps_dsr_sync[1];
    wire dte_dtr_high = ~scc_dtr_sync[1];
    wire dte_sw_rts_n =  scc_rts_sync[1];
    wire hps_cts_high =  hps_cts_sync[1]; // 1 = /dev/ttyS1 closed or CTS throttled, 0 = ready
    reg        prev_hps_cts_high;
    reg [23:0] prev_init_hps_div;
    reg        midilink_reinit_req;

    // =========================================================================
    // 3. USRobotics Courier HST State, Configuration & S-Registers
    // =========================================================================
    localparam [3:0]
        M_BOOT_INIT    = 4'd0,
        M_CMD_IDLE     = 4'd1,
        M_PARSE_CMD    = 4'd2,
        M_DIAL_SCAN    = 4'd3,
        M_DIAL_BUILD   = 4'd4,
        M_DIAL_SEND    = 4'd5,
        M_DIAL_WAIT    = 4'd6,
        M_ONLINE       = 4'd7,
        M_ONLINE_CMD   = 4'd8,
        M_RINGING      = 4'd9,
        M_HANGUP_PULSE = 4'd10,
        M_EMIT_RESP    = 4'd11;

    reg [3:0] m_state;
    reg [3:0] m_after_emit;
    reg       was_online_cmd;

    reg        cfg_echo;
    reg [1:0]  cfg_quiet;
    reg        cfg_verbose;
    reg [2:0]  cfg_x;
    reg [1:0]  cfg_amp_a;
    reg        cfg_amp_b;
    reg        cfg_amp_c;
    reg [1:0]  cfg_amp_d;
    reg [1:0]  cfg_amp_h;
    reg [1:0]  cfg_amp_r;
    reg        cfg_telnet;
    reg        dtr_seen_high;
    reg        prev_dtr_high;
    reg        hps_carrier_seen;

    reg        nv_echo, nv_verbose, nv_amp_b, nv_amp_c, nv_telnet;
    reg [1:0]  nv_quiet, nv_amp_a, nv_amp_d, nv_amp_h, nv_amp_r;
    reg [2:0]  nv_x;
    reg [7:0]  nv_s0, nv_s2, nv_s12;

    reg [7:0]  s_regs [0:15];
    reg [7:0]  s_ext_reg;

    // 256-byte M10K scratchpad:
    //   [0x00..0x3F] cmd_buf, [0x40..0x7F] last_buf,
    //   [0x80..0xBF] dial_raw, [0xC0..0xFF] dial_out
    (* ramstyle = "M10K, no_rw_check" *) reg [7:0] scratch_ram [0:255];
    reg [7:0]  scratch_q;
    reg        scratch_we;
    reg [7:0]  scratch_waddr;
    reg [7:0]  scratch_wdata;
    reg [7:0]  scratch_raddr;

    reg [7:0]  cmd_h0, cmd_h1, cmd_h2;
    reg [1:0]  last_wr_step;
    reg [5:0]  last_wr_idx;
    reg [7:0]  last_wr_byte;

    reg [6:0]  cmd_len, last_len, active_len;
    reg        use_last_buf;
    reg [6:0]  parse_idx;
    reg        prev_was_a;
    reg [1:0]  pf_step;
    reg [7:0]  cur_cmd_ch;
    reg [7:0]  nxt_cmd_ch;
    wire [7:0] nx2_cmd_ch = scratch_q;

    reg [3:0] scc_rate_id;
    always @(*) begin
        if      (safe_scc_div >= 24'd20000) scc_rate_id = 4'd0; // 300
        else if (safe_scc_div >= 24'd8500)  scc_rate_id = 4'd1; // 1200
        else if (safe_scc_div >= 24'd4200)  scc_rate_id = 4'd2; // 2400
        else if (safe_scc_div >= 24'd2100)  scc_rate_id = 4'd3; // 4800
        else if (safe_scc_div >= 24'd1200)  scc_rate_id = 4'd4; // 9600
        else if (safe_scc_div >= 24'd870)   scc_rate_id = 4'd5; // 14400
        else if (safe_scc_div >= 24'd520)   scc_rate_id = 4'd6; // 19200
        else if (safe_scc_div >= 24'd300)   scc_rate_id = 4'd7; // 38400
        else if (safe_scc_div >= 24'd180)   scc_rate_id = 4'd8; // 57600
        else                                scc_rate_id = 4'd9; // 115200
    end

    wire call_connected = (m_state == M_ONLINE) || (m_state == M_ONLINE_CMD) ||
                          (m_state == M_PARSE_CMD && was_online_cmd) ||
                          (m_state == M_EMIT_RESP && (m_after_emit == M_ONLINE || m_after_emit == M_ONLINE_CMD));
    assign scc_dcd   = enable ? (cfg_amp_c ? call_connected : 1'b1) : 1'b1;
    assign scc_cts_n = (enable && (cfg_amp_h == 2'd1 || cfg_amp_h == 2'd3) && (tx_count >= 9'd384)) ? 1'b1 : 1'b0;

    wire dte_dtr_busy_out = (cfg_amp_d == 2'd2 || cfg_amp_d == 2'd3) && dtr_seen_high && !dte_dtr_high;
    wire dte_flow_hold = scc_rts_n ||
                         ((cfg_amp_r == 2'd2) && dte_sw_rts_n) ||
                         ((cfg_amp_r == 2'd2) && (cfg_amp_d == 2'd0) && dtr_seen_high && !dte_dtr_high);

    // =========================================================================
    // 4. Zero-Array Combinational Response Streamer (M_EMIT_RESP)
    // =========================================================================
    localparam [3:0]
        R_NONE        = 4'd0,
        R_OK          = 4'd1,
        R_CONNECT     = 4'd2,
        R_RING        = 4'd3,
        R_NO_CARRIER  = 4'd4,
        R_ERROR       = 4'd5,
        R_NO_DIALTONE = 4'd6,
        R_BUSY        = 4'd7,
        R_NO_ANSWER   = 4'd8,
        R_INFO_I0     = 4'd9,
        R_INFO_I1     = 4'd10,
        R_INFO_I3     = 4'd11,
        R_INFO_I4     = 4'd12,
        R_SREG_VAL    = 4'd13;

    reg [3:0] resp_code;
    reg [5:0] resp_step;
    reg [7:0] sreg_query_val;

    // Normalize X-gated codes
    wire [3:0] eff_rcode = (resp_code == R_NO_DIALTONE && cfg_x < 3'd2) ? R_NO_CARRIER :
                           (resp_code == R_BUSY        && cfg_x < 3'd3) ? R_NO_CARRIER :
                           resp_code;
    wire       resp_is_info = (eff_rcode >= R_INFO_I0);
    wire       resp_suppressed = (eff_rcode == R_NONE) ||
                                 (!resp_is_info && ((cfg_quiet == 2'd1) || (cfg_quiet == 2'd2 && eff_rcode == R_CONNECT)));

    // 3-digit decimal formatter for ATSr?
    wire [7:0] sreg_d2  = (sreg_query_val >= 8'd200) ? 8'd2 : (sreg_query_val >= 8'd100) ? 8'd1 : 8'd0;
    wire [7:0] sreg_rem = sreg_query_val - (sreg_d2 * 8'd100);
    wire [7:0] sreg_d1  = sreg_rem / 8'd10;
    wire [7:0] sreg_d0  = sreg_rem - (sreg_d1 * 8'd10);

    // Rate string length & characters for verbose CONNECT
    wire       conn_show_rate = (cfg_x != 3'd0) && (scc_rate_id != 4'd0);
    wire       conn_show_arq  = conn_show_rate && (cfg_amp_a != 2'd0) && (cfg_x >= 3'd6);
    wire [5:0] rate_digits    = (scc_rate_id <= 4'd4) ? 6'd4 : (scc_rate_id <= 4'd8) ? 6'd5 : 6'd6;
    wire [5:0] conn_body_len  = 6'd7 + (conn_show_rate ? (6'd1 + rate_digits) : 6'd0) + (conn_show_arq ? 6'd4 : 6'd0);

    reg [7:0] rate_char;
    always @(*) begin
        rate_char = "0";
        if (resp_step >= 6'd8) begin
            case ({scc_rate_id, resp_step - 6'd8})
                {4'd1, 6'd0}: rate_char = "1"; {4'd1, 6'd1}: rate_char = "2";
                {4'd2, 6'd0}: rate_char = "2"; {4'd2, 6'd1}: rate_char = "4";
                {4'd3, 6'd0}: rate_char = "4"; {4'd3, 6'd1}: rate_char = "8";
                {4'd4, 6'd0}: rate_char = "9"; {4'd4, 6'd1}: rate_char = "6";
                {4'd5, 6'd0}: rate_char = "1"; {4'd5, 6'd1}: rate_char = "4"; {4'd5, 6'd2}: rate_char = "4";
                {4'd6, 6'd0}: rate_char = "1"; {4'd6, 6'd1}: rate_char = "9"; {4'd6, 6'd2}: rate_char = "2";
                {4'd7, 6'd0}: rate_char = "3"; {4'd7, 6'd1}: rate_char = "8"; {4'd7, 6'd2}: rate_char = "4";
                {4'd8, 6'd0}: rate_char = "5"; {4'd8, 6'd1}: rate_char = "7"; {4'd8, 6'd2}: rate_char = "6";
                {4'd9, 6'd0}: rate_char = "1"; {4'd9, 6'd1}: rate_char = "1"; {4'd9, 6'd2}: rate_char = "5"; {4'd9, 6'd3}: rate_char = "2";
                default:      rate_char = "0";
            endcase
        end
    end

    // Body length & body character for verbose / info messages (step_idx = 0..body_len-1)
    wire [5:0] body_idx = (resp_step >= 6'd2) ? (resp_step - 6'd2) : 6'd0;
    reg  [5:0] body_len;
    reg  [7:0] body_ch;
    always @(*) begin
        body_len = 6'd2;
        body_ch  = " ";
        case (eff_rcode)
            R_OK: begin
                body_len = 6'd2;
                body_ch  = (body_idx == 6'd0) ? "O" : "K";
            end
            R_RING: begin
                body_len = 6'd4;
                case (body_idx)
                    6'd0: body_ch = "R"; 6'd1: body_ch = "I"; 6'd2: body_ch = "N"; default: body_ch = "G";
                endcase
            end
            R_BUSY: begin
                body_len = 6'd4;
                case (body_idx)
                    6'd0: body_ch = "B"; 6'd1: body_ch = "U"; 6'd2: body_ch = "S"; default: body_ch = "Y";
                endcase
            end
            R_ERROR: begin
                body_len = 6'd5;
                case (body_idx)
                    6'd0: body_ch = "E"; 6'd1: body_ch = "R"; 6'd2: body_ch = "R"; 6'd3: body_ch = "O"; default: body_ch = "R";
                endcase
            end
            R_NO_ANSWER: begin
                body_len = 6'd9;
                case (body_idx)
                    6'd0: body_ch="N"; 6'd1: body_ch="O"; 6'd2: body_ch=" "; 6'd3: body_ch="A"; 6'd4: body_ch="N";
                    6'd5: body_ch="S"; 6'd6: body_ch="W"; 6'd7: body_ch="E"; default: body_ch="R";
                endcase
            end
            R_NO_CARRIER: begin
                body_len = 6'd10;
                case (body_idx)
                    6'd0: body_ch="N"; 6'd1: body_ch="O"; 6'd2: body_ch=" "; 6'd3: body_ch="C"; 6'd4: body_ch="A";
                    6'd5: body_ch="R"; 6'd6: body_ch="R"; 6'd7: body_ch="I"; 6'd8: body_ch="E"; default: body_ch="R";
                endcase
            end
            R_NO_DIALTONE: begin
                body_len = 6'd11;
                case (body_idx)
                    6'd0: body_ch="N"; 6'd1: body_ch="O"; 6'd2: body_ch=" "; 6'd3: body_ch="D"; 6'd4: body_ch="I";
                    6'd5: body_ch="A"; 6'd6: body_ch="L"; 6'd7: body_ch="T"; 6'd8: body_ch="O"; 6'd9: body_ch="N"; default: body_ch="E";
                endcase
            end
            R_CONNECT: begin
                body_len = conn_body_len;
                if (body_idx < 6'd7) begin
                    case (body_idx)
                        6'd0: body_ch="C"; 6'd1: body_ch="O"; 6'd2: body_ch="N"; 6'd3: body_ch="N";
                        6'd4: body_ch="E"; 6'd5: body_ch="C"; default: body_ch="T";
                    endcase
                end else if (body_idx == 6'd7) begin
                    body_ch = " ";
                end else if (body_idx < 6'd8 + rate_digits) begin
                    // Note: rate_char uses resp_step - 8; body_idx = resp_step - 2 -> resp_step - 10!
                    case ({scc_rate_id, body_idx - 6'd8})
                        {4'd1, 6'd0}: body_ch="1"; {4'd1, 6'd1}: body_ch="2";
                        {4'd2, 6'd0}: body_ch="2"; {4'd2, 6'd1}: body_ch="4";
                        {4'd3, 6'd0}: body_ch="4"; {4'd3, 6'd1}: body_ch="8";
                        {4'd4, 6'd0}: body_ch="9"; {4'd4, 6'd1}: body_ch="6";
                        {4'd5, 6'd0}: body_ch="1"; {4'd5, 6'd1}: body_ch="4"; {4'd5, 6'd2}: body_ch="4";
                        {4'd6, 6'd0}: body_ch="1"; {4'd6, 6'd1}: body_ch="9"; {4'd6, 6'd2}: body_ch="2";
                        {4'd7, 6'd0}: body_ch="3"; {4'd7, 6'd1}: body_ch="8"; {4'd7, 6'd2}: body_ch="4";
                        {4'd8, 6'd0}: body_ch="5"; {4'd8, 6'd1}: body_ch="7"; {4'd8, 6'd2}: body_ch="6";
                        {4'd9, 6'd0}: body_ch="1"; {4'd9, 6'd1}: body_ch="1"; {4'd9, 6'd2}: body_ch="5"; {4'd9, 6'd3}: body_ch="2";
                        default:      body_ch="0";
                    endcase
                end else begin
                    case (body_idx - (6'd8 + rate_digits))
                        6'd0: body_ch="/"; 6'd1: body_ch="A"; 6'd2: body_ch="R"; default: body_ch="Q";
                    endcase
                end
            end
            R_INFO_I0: begin
                body_len = 6'd4;
                body_ch  = (body_idx == 6'd0) ? "1" : "4";
            end
            R_INFO_I1: begin
                body_len = 6'd4;
                case (body_idx)
                    6'd0: body_ch="C"; 6'd1: body_ch="7"; 6'd2: body_ch="A"; default: body_ch="9";
                endcase
            end
            R_INFO_I3: begin
                body_len = 6'd36;
                case (body_idx)
                    6'd0:body_ch="U";  6'd1:body_ch="S";  6'd2:body_ch="R";  6'd3:body_ch="o";
                    6'd4:body_ch="b";  6'd5:body_ch="o";  6'd6:body_ch="t";  6'd7:body_ch="i";
                    6'd8:body_ch="c";  6'd9:body_ch="s";  6'd10:body_ch=" "; 6'd11:body_ch="C";
                    6'd12:body_ch="o"; 6'd13:body_ch="u"; 6'd14:body_ch="r"; 6'd15:body_ch="i";
                    6'd16:body_ch="e"; 6'd17:body_ch="r"; 6'd18:body_ch=" "; 6'd19:body_ch="H";
                    6'd20:body_ch="S"; 6'd21:body_ch="T"; 6'd22:body_ch=" "; 6'd23:body_ch="D";
                    6'd24:body_ch="u"; 6'd25:body_ch="a"; 6'd26:body_ch="l"; 6'd27:body_ch=" ";
                    6'd28:body_ch="S"; 6'd29:body_ch="t"; 6'd30:body_ch="a"; 6'd31:body_ch="n";
                    6'd32:body_ch="d"; 6'd33:body_ch="a"; 6'd34:body_ch="r"; default:body_ch="d";
                endcase
            end
            R_INFO_I4: begin
                body_len = 6'd29;
                case (body_idx)
                    6'd0:body_ch="U";  6'd1:body_ch="S";  6'd2:body_ch="R";  6'd3:body_ch=" ";
                    6'd4:body_ch="H";  6'd5:body_ch="S";  6'd6:body_ch="T";  6'd7:body_ch=" ";
                    6'd8:body_ch="E";  6'd9:body_ch=cfg_echo?"1":"0";        6'd10:body_ch=" ";
                    6'd11:body_ch="V"; 6'd12:body_ch=cfg_verbose?"1":"0";    6'd13:body_ch=" ";
                    6'd14:body_ch="X"; 6'd15:body_ch=8'h30+{5'd0,cfg_x};     6'd16:body_ch=" ";
                    6'd17:body_ch="&"; 6'd18:body_ch="C"; 6'd19:body_ch=cfg_amp_c?"1":"0"; 6'd20:body_ch=" ";
                    6'd21:body_ch="&"; 6'd22:body_ch="D"; 6'd23:body_ch=8'h30+{6'd0,cfg_amp_d}; 6'd24:body_ch=" ";
                    6'd25:body_ch="N"; 6'd26:body_ch="E"; 6'd27:body_ch="T"; default:body_ch=cfg_telnet?"1":"0";
                endcase
            end
            default: begin // R_SREG_VAL
                body_len = 6'd3;
                case (body_idx)
                    6'd0: body_ch = 8'h30 + sreg_d2;
                    6'd1: body_ch = 8'h30 + sreg_d1;
                    default: body_ch = 8'h30 + sreg_d0;
                endcase
            end
        endcase
    end

    // V0 numeric result code pair
    reg       v0_two;
    reg [7:0] v0_hi, v0_lo;
    always @(*) begin
        v0_two = 1'b0; v0_hi = "0"; v0_lo = "0";
        case (eff_rcode)
            R_OK:          v0_lo = "0";
            R_RING:        v0_lo = "2";
            R_NO_CARRIER:  v0_lo = "3";
            R_ERROR:       v0_lo = "4";
            R_NO_DIALTONE: v0_lo = "6";
            R_BUSY:        v0_lo = "7";
            R_NO_ANSWER:   v0_lo = "8";
            R_CONNECT: begin
                if (!conn_show_rate) v0_lo = "1";
                else case (scc_rate_id)
                    4'd1: v0_lo = "5";
                    4'd2: begin v0_two = 1'b1; v0_hi = "1"; v0_lo = "0"; end
                    4'd3: begin v0_two = 1'b1; v0_hi = "1"; v0_lo = "8"; end
                    4'd4: begin v0_two = 1'b1; v0_hi = "1"; v0_lo = "3"; end
                    4'd5: begin v0_two = 1'b1; v0_hi = "1"; v0_lo = "5"; end
                    4'd6: begin v0_two = 1'b1; v0_hi = "2"; v0_lo = "1"; end
                    4'd7: begin v0_two = 1'b1; v0_hi = "2"; v0_lo = "5"; end
                    4'd8: begin v0_two = 1'b1; v0_hi = "2"; v0_lo = "7"; end
                    default: begin v0_two = 1'b1; v0_hi = "4"; v0_lo = "7"; end
                endcase
            end
            default: v0_lo = "0";
        endcase
    end

    wire _unused_rate_char = &{1'b0, rate_char};

    reg       emit_has_byte;
    reg       emit_is_last;
    reg [7:0] emit_char;
    always @(*) begin
        emit_has_byte = 1'b0;
        emit_is_last  = 1'b0;
        emit_char     = 8'h00;
        if (!resp_suppressed) begin
            if (!cfg_verbose && !resp_is_info) begin
                if (v0_two) begin
                    if      (resp_step == 6'd0) begin emit_has_byte = 1'b1; emit_char = v0_hi; end
                    else if (resp_step == 6'd1) begin emit_has_byte = 1'b1; emit_char = v0_lo; end
                    else if (resp_step == 6'd2) begin emit_has_byte = 1'b1; emit_is_last = 1'b1; emit_char = s_regs[3]; end
                end else begin
                    if      (resp_step == 6'd0) begin emit_has_byte = 1'b1; emit_char = v0_lo; end
                    else if (resp_step == 6'd1) begin emit_has_byte = 1'b1; emit_is_last = 1'b1; emit_char = s_regs[3]; end
                end
            end else begin
                if      (resp_step == 6'd0)               begin emit_has_byte = 1'b1; emit_char = s_regs[3]; end
                else if (resp_step == 6'd1)               begin emit_has_byte = 1'b1; emit_char = s_regs[4]; end
                else if (resp_step <  6'd2 + body_len)    begin emit_has_byte = 1'b1; emit_char = body_ch;   end
                else if (resp_step == 6'd2 + body_len)    begin emit_has_byte = 1'b1; emit_char = s_regs[3]; end
                else if (resp_step == 6'd3 + body_len)    begin emit_has_byte = 1'b1; emit_is_last = 1'b1; emit_char = s_regs[4]; end
            end
        end
    end

    task load_factory_defaults;
        begin
            cfg_echo    <= 1'b1;
            cfg_quiet   <= 2'd0;
            cfg_verbose <= 1'b1;
            cfg_x       <= 3'd4;
            cfg_amp_a   <= 2'd1;
            cfg_amp_b   <= 1'b1;
            cfg_amp_c   <= 1'b1;
            cfg_amp_d   <= 2'd2;
            cfg_amp_h   <= 2'd1;
            cfg_amp_r   <= 2'd2;
            cfg_telnet  <= 1'b1;
            s_regs[0]   <= 8'd0;
            s_regs[1]   <= 8'd0;
            s_regs[2]   <= 8'd43;
            s_regs[3]   <= 8'd13;
            s_regs[4]   <= 8'd10;
            s_regs[5]   <= 8'd8;
            s_regs[6]   <= 8'd2;
            s_regs[7]   <= 8'd60;
            s_regs[8]   <= 8'd2;
            s_regs[9]   <= 8'd6;
            s_regs[10]  <= 8'd14;
            s_regs[11]  <= 8'd70;
            s_regs[12]  <= 8'd50;
            s_regs[13]  <= 8'd0;
            s_regs[14]  <= 8'd0;
            s_regs[15]  <= 8'd0;
            s_ext_reg   <= 8'd0;
        end
    endtask

    // =========================================================================
    // 5. Sequential 1-Char-Per-Clock Dial Translator Registers
    // =========================================================================
    reg [7:0] dial_raw0, dial_raw1;
    reg       dial_short_mode;
    reg [6:0] dial_rlen, dial_bi, dial_len, dial_pos;
    reg       dial_has_alpha, dial_has_dot, dial_has_colon;
    reg [3:0] dial_sep_cnt, dial_seg_idx;
    reg       dial_seg_nz, dial_emit_sep;

    function automatic [7:0] to_upper(input [7:0] c);
        to_upper = (c >= "a" && c <= "z") ? (c - 8'h20) : c;
    endfunction
    function automatic is_digit(input [7:0] c);
        is_digit = (c >= "0" && c <= "9");
    endfunction
    wire [7:0] cur_cmd_up = to_upper(cur_cmd_ch);

    reg  [7:0] dial_cur_raw;
    wire [7:0] dial_nxt_raw = scratch_q;

    always @(*) begin
        scratch_raddr = {1'b0, use_last_buf, parse_idx[5:0]};
        case (m_state)
            M_PARSE_CMD, M_DIAL_SCAN: begin
                case (pf_step)
                    2'd0: scratch_raddr = {1'b0, use_last_buf, parse_idx[5:0]};
                    2'd1: scratch_raddr = {1'b0, use_last_buf, parse_idx[5:0] + 6'd1};
                    default: scratch_raddr = {1'b0, use_last_buf, parse_idx[5:0] + 6'd2};
                endcase
            end
            M_DIAL_BUILD: begin
                if (pf_step == 2'd0)
                    scratch_raddr = {2'b10, dial_bi[5:0]};
                else
                    scratch_raddr = {2'b10, dial_bi[5:0] + 6'd1};
            end
            M_DIAL_SEND: begin
                scratch_raddr = {2'b11, dial_pos[5:0]};
            end
            default: ;
        endcase
    end

    wire [7:0] scratch_mux_addr = scratch_we ? scratch_waddr : scratch_raddr;
    always @(posedge clk) begin
        if (scratch_we)
            scratch_ram[scratch_mux_addr] <= scratch_wdata;
        scratch_q <= scratch_ram[scratch_mux_addr];
    end

    // =========================================================================
    // 6. Zero-Array Streaming RFC 854 Telnet IAC Engine & +++ Escape Detector
    // =========================================================================
    localparam [2:0]
        TN_DATA    = 3'd0,
        TN_IAC     = 3'd1,
        TN_CMD_OPT = 3'd2,
        TN_SB_OPT  = 3'd3,
        TN_SB_BODY = 3'd4,
        TN_SB_IAC  = 3'd5;

    reg [2:0] tn_state;
    reg [7:0] tn_verb;
    reg [7:0] tn_sb_opt;
    reg       tn_ttype_send;
    // RFC 854 loop-prevention flags: never re-send DO/WILL for an option already agreed on this call
    reg       tn_rem_bin, tn_rem_echo, tn_rem_sga;
    reg       tn_loc_bin, tn_loc_sga, tn_loc_ttype, tn_loc_naws;

    // 1-byte-per-clock Telnet reply streamer into tx_fifo_ram (zero array flops!)
    // tn_kind: 0=idle, 1=3-byte (FF, tn_rverb, tn_ropt), 2=12-byte NAWS, 3=10-byte TTYPE ANSI
    reg [1:0] tn_kind;
    reg [3:0] tn_idx;
    reg [7:0] tn_rverb, tn_ropt;

    reg [7:0] tn_stream_byte;
    reg [3:0] tn_stream_len;
    always @(*) begin
        tn_stream_byte = 8'hFF;
        tn_stream_len  = 4'd0;
        case (tn_kind)
            2'd1: begin
                tn_stream_len = 4'd3;
                case (tn_idx)
                    4'd0: tn_stream_byte = 8'hFF;
                    4'd1: tn_stream_byte = tn_rverb;
                    default: tn_stream_byte = tn_ropt;
                endcase
            end
            2'd2: begin // WILL NAWS + SB NAWS 0 80 0 24 SE
                tn_stream_len = 4'd12;
                case (tn_idx)
                    4'd0: tn_stream_byte = 8'hFF; 4'd1: tn_stream_byte = 8'hFB; 4'd2: tn_stream_byte = 8'd31;
                    4'd3: tn_stream_byte = 8'hFF; 4'd4: tn_stream_byte = 8'hFA; 4'd5: tn_stream_byte = 8'd31;
                    4'd6: tn_stream_byte = 8'd0;  4'd7: tn_stream_byte = 8'd80;
                    4'd8: tn_stream_byte = 8'd0;  4'd9: tn_stream_byte = 8'd24;
                    4'd10:tn_stream_byte = 8'hFF; default: tn_stream_byte = 8'hF0;
                endcase
            end
            2'd3: begin // SB TTYPE IS "ANSI" SE
                tn_stream_len = 4'd10;
                case (tn_idx)
                    4'd0: tn_stream_byte = 8'hFF; 4'd1: tn_stream_byte = 8'hFA;
                    4'd2: tn_stream_byte = 8'd24; 4'd3: tn_stream_byte = 8'd0;
                    4'd4: tn_stream_byte = "A";   4'd5: tn_stream_byte = "N";
                    4'd6: tn_stream_byte = "S";   4'd7: tn_stream_byte = "I";
                    4'd8: tn_stream_byte = 8'hFF; default: tn_stream_byte = 8'hF0;
                endcase
            end
            default: tn_stream_len = 4'd0;
        endcase
    end

    reg [27:0] guard_timer;
    reg        guard_quiet_ok;
    reg [1:0]  plus_cnt;

    /* verilator lint_off WIDTHTRUNC */
    localparam [27:0] BOOT_SETTLE_TICKS = (GUARD_TICKS >> 5);
    // Stock MidiLink sets VTIME=10 (1.000s read() timeout) and only checks
    // serial2_get_DSR()==FALSE when read() returns rdLen==0, so hold hps_dtr_n=1
    // (with hps_txd silent) for 1.250s in the background on FPGA hardware.
`ifdef SIMULATION
    localparam [27:0] HANGUP_HOLD_TICKS = (GUARD_TICKS == 14318181) ? 715909 : (GUARD_TICKS / 6);
`else
    localparam [27:0] HANGUP_HOLD_TICKS = (GUARD_TICKS == 14318181) ? 17897726 : (GUARD_TICKS / 6);
`endif
    localparam [27:0] GUARD_DEF_TICKS   = GUARD_TICKS;
    localparam [27:0] RING_HOLD_TICKS   = RING_TICKS;
    /* verilator lint_on WIDTHTRUNC */
    wire [27:0] guard_threshold = (s_regs[12] == 8'd0) ? 28'd1000 :
                                  (GUARD_TICKS == 14318181) ? ({20'd0, s_regs[12]} * 28'd286364) :
                                  GUARD_DEF_TICKS;

    reg [7:0]  hps_line [0:6];
    reg [4:0]  hps_llen;
    reg [27:0] state_timer;
    reg [27:0] dtr_hold_timer;
    reg        do_hangup_req;
    reg        dte_echo_pending;
    reg [7:0]  dte_echo_char;
    reg        rx_pop_pending;
    reg        tx_pop_pending;
    reg        pending_ring;

    reg [3:0] nc_match_idx;
    function automatic [7:0] nc_pattern(input [3:0] idx);
        case (idx)
            4'd0: nc_pattern = "N";
            4'd1: nc_pattern = "O";
            4'd2: nc_pattern = " ";
            4'd3: nc_pattern = "C";
            4'd4: nc_pattern = "A";
            4'd5: nc_pattern = "R";
            4'd6: nc_pattern = "R";
            4'd7: nc_pattern = "I";
            4'd8: nc_pattern = "E";
            4'd9: nc_pattern = "R";
            default: nc_pattern = 8'h0D;
        endcase
    endfunction

    function automatic [7:0] boot_init_char(input [4:0] idx);
        case (idx)
            5'd0:  boot_init_char = "A";
            5'd1:  boot_init_char = "T";
            5'd2:  boot_init_char = "T";
            5'd3:  boot_init_char = "E";
            5'd4:  boot_init_char = "L";
            5'd5:  boot_init_char = "0";
            5'd6:  boot_init_char = 8'h0D;
            5'd7:  boot_init_char = "A";
            5'd8:  boot_init_char = "T";
            5'd9:  boot_init_char = "&";
            5'd10: boot_init_char = "D";
            5'd11: boot_init_char = "2";
            5'd12: boot_init_char = 8'h0D;
            5'd13: boot_init_char = "A";
            5'd14: boot_init_char = "T";
            5'd15: boot_init_char = "M";
            5'd16: boot_init_char = "0";
            5'd17: boot_init_char = 8'h0D;
            default: boot_init_char = 8'h0D;
        endcase
    endfunction
    reg [4:0]  boot_char_idx;
    reg        tx_ff_dup_pending;
    reg [3:0]  pending_resp_code;
    reg [15:0] parse_num;
    reg [5:0]  parse_sreg_idx;
    reg [3:0]  parse_substate;

    // =========================================================================
    // 7. Main Synchronous Control Loop
    // =========================================================================
    always @(posedge clk) begin
        dte_tx_wr  <= 1'b0;
        hps_tx_wr  <= 1'b0;
        rx_push    <= 1'b0;
        tx_push    <= 1'b0;
        scratch_we <= 1'b0;

        if (reset || !enable) begin
            m_state           <= M_BOOT_INIT;
            m_after_emit      <= M_CMD_IDLE;
            was_online_cmd    <= 1'b0;
            hps_dtr_n         <= 1'b0;
            rx_wptr           <= 11'd0;
            rx_rptr           <= 11'd0;
            tx_wptr           <= 9'd0;
            tx_rptr           <= 9'd0;
            cmd_len           <= 7'd0;
            last_len          <= 7'd0;
            active_len        <= 7'd0;
            use_last_buf      <= 1'b0;
            prev_was_a        <= 1'b0;
            pf_step           <= 2'd0;
            cur_cmd_ch        <= 8'h00;
            nxt_cmd_ch        <= 8'h00;
            dial_cur_raw      <= 8'h00;
            dial_raw0         <= 8'h00;
            dial_raw1         <= 8'h00;
            dial_short_mode   <= 1'b0;
            cmd_h0            <= 8'h00;
            cmd_h1            <= 8'h00;
            cmd_h2            <= 8'h00;
            last_wr_step      <= 2'd0;
            last_wr_idx       <= 6'd0;
            last_wr_byte      <= 8'h00;
            dtr_seen_high     <= 1'b0;
            prev_dtr_high     <= 1'b0;
            hps_carrier_seen  <= 1'b0;
            tn_state          <= TN_DATA;
            tn_kind           <= 2'd0;
            tn_idx            <= 4'd0;
            tn_rem_bin        <= 1'b0;
            tn_rem_echo       <= 1'b0;
            tn_rem_sga        <= 1'b0;
            tn_loc_bin        <= 1'b0;
            tn_loc_sga        <= 1'b0;
            tn_loc_ttype      <= 1'b0;
            tn_loc_naws       <= 1'b0;
            guard_timer       <= 28'd0;
            guard_quiet_ok    <= 1'b0;
            plus_cnt          <= 2'd0;
            hps_llen          <= 5'd0;
            state_timer       <= 28'd0;
            dtr_hold_timer    <= 28'd0;
            do_hangup_req     <= 1'b0;
            boot_char_idx     <= 5'd0;
            dte_echo_pending  <= 1'b0;
            rx_pop_pending    <= 1'b0;
            tx_pop_pending    <= 1'b0;
            pending_ring      <= 1'b0;
            tx_ff_dup_pending <= 1'b0;
            nc_match_idx      <= 4'd0;
            resp_code           <= R_NONE;
            resp_step           <= 6'd0;
            prev_hps_cts_high   <= 1'b0;
            prev_init_hps_div   <= hps_div;
            midilink_reinit_req <= 1'b0;

            load_factory_defaults();
            nv_echo    <= 1'b1;  nv_quiet  <= 2'd0; nv_verbose <= 1'b1; nv_x     <= 3'd4;
            nv_amp_a   <= 2'd1;  nv_amp_b  <= 1'b1; nv_amp_c   <= 1'b1; nv_amp_d <= 2'd2;
            nv_amp_h   <= 2'd1;  nv_amp_r  <= 2'd2; nv_telnet  <= 1'b1;
            nv_s0      <= 8'd0;  nv_s2     <= 8'd43; nv_s12    <= 8'd50;
        end else begin
            if (last_wr_step == 2'd2) begin
                scratch_we    <= 1'b1;
                scratch_waddr <= 8'h40;
                scratch_wdata <= "A";
                last_wr_step  <= 2'd3;
            end else if (last_wr_step == 2'd3) begin
                scratch_we    <= 1'b1;
                scratch_waddr <= 8'h41;
                scratch_wdata <= "T";
                last_wr_step  <= 2'd0;
            end else if (last_wr_step == 2'd1) begin
                scratch_we    <= 1'b1;
                scratch_waddr <= {2'b01, last_wr_idx};
                scratch_wdata <= last_wr_byte;
                last_wr_step  <= 2'd0;
            end

            if (rx_push && !rx_full) rx_wptr <= rx_wptr + 11'd1;
            if (tx_push && !tx_full) tx_wptr <= tx_wptr + 9'd1;

            if (dtr_hold_timer != 28'd0) begin
                hps_dtr_n      <= 1'b1;
                dtr_hold_timer <= dtr_hold_timer - 28'd1;
                if (dtr_hold_timer == 28'd1) hps_dtr_n <= 1'b0;
            end

            prev_hps_cts_high <= hps_cts_high;
            if ((prev_hps_cts_high && !hps_cts_high) || (hps_div != prev_init_hps_div)) begin
                prev_init_hps_div   <= hps_div;
                midilink_reinit_req <= 1'b1;
            end

            if (dte_dtr_high) dtr_seen_high <= 1'b1;
            prev_dtr_high <= dte_dtr_high;

            // DTR-drop handling (&D1 = Online Command Mode, &D2/&D3 = Hangup)
            if (dtr_seen_high && prev_dtr_high && !dte_dtr_high &&
                (m_state == M_ONLINE || m_state == M_ONLINE_CMD)) begin
                if (cfg_amp_d == 2'd1) begin
                    m_after_emit <= M_ONLINE_CMD;
                    resp_code    <= R_OK;
                    resp_step    <= 6'd0;
                    m_state      <= M_EMIT_RESP;
                end else if (cfg_amp_d == 2'd2 || cfg_amp_d == 2'd3) begin
                    if (cfg_amp_d == 2'd3) load_factory_defaults();
                    hps_dtr_n        <= 1'b1;
                    hps_carrier_seen <= 1'b0;
                    state_timer      <= 28'd0;
                    m_after_emit     <= M_CMD_IDLE;
                    resp_code        <= R_NO_CARRIER;
                    resp_step        <= 6'd0;
                    m_state          <= M_HANGUP_PULSE;
                end
            end

            // Drain TX FIFO to HPS UART
            if (!hps_tx_busy && !hps_tx_wr) begin
                if (tx_pop_pending) begin
                    hps_tx_byte    <= tx_ram_q;
                    hps_tx_wr      <= 1'b1;
                    tx_rptr        <= tx_rptr + 9'd1;
                    tx_pop_pending <= 1'b0;
                end else if (!tx_empty &&
                             (m_state == M_ONLINE || m_state == M_ONLINE_CMD ||
                              m_state == M_BOOT_INIT || m_state == M_DIAL_SEND ||
                              m_state == M_DIAL_WAIT)) begin
                    tx_pop_pending <= 1'b1;
                end
            end

            // Drain DTE echo / streamed responses / 2 KB RX FIFO to IIgs SCC
            if (!dte_tx_busy && !dte_tx_wr) begin
                if (rx_pop_pending) begin
                    dte_tx_byte    <= rx_ram_q;
                    dte_tx_wr      <= 1'b1;
                    rx_rptr        <= rx_rptr + 11'd1;
                    rx_pop_pending <= 1'b0;
                end else if (dte_echo_pending) begin
                    dte_tx_byte      <= dte_echo_char;
                    dte_tx_wr        <= 1'b1;
                    dte_echo_pending <= 1'b0;
                end else if (m_state == M_EMIT_RESP) begin
                    if (emit_has_byte) begin
                        dte_tx_byte <= emit_char;
                        dte_tx_wr   <= 1'b1;
                        if (emit_is_last) begin
                            if (resp_is_info) begin
                                resp_code <= R_OK;
                                resp_step <= 6'd0;
                            end else begin
                                m_state <= m_after_emit;
                            end
                        end else begin
                            resp_step <= resp_step + 6'd1;
                        end
                    end else if (resp_is_info) begin
                        resp_code <= R_OK;
                        resp_step <= 6'd0;
                    end else begin
                        m_state <= m_after_emit;
                    end
                end else if (m_state == M_ONLINE && !rx_empty && !dte_flow_hold) begin
                    rx_pop_pending <= 1'b1;
                end
            end

            // Stream pending 0xFF duplicate or Telnet negotiation reply into TX FIFO
            if (tx_ff_dup_pending && !tx_full && !tx_push) begin
                tx_push           <= 1'b1;
                tx_push_data      <= 8'hFF;
                tx_ff_dup_pending <= 1'b0;
            end else if (tn_kind != 2'd0 && !tx_full && !tx_push && !dte_rx_stb) begin
                tx_push      <= 1'b1;
                tx_push_data <= tn_stream_byte;
                if (tn_idx + 4'd1 >= tn_stream_len) begin
                    tn_kind <= 2'd0;
                    tn_idx  <= 4'd0;
                end else begin
                    tn_idx <= tn_idx + 4'd1;
                end
            end

            // Concurrent HPS incoming RING detector while idle (or while finishing an idle response like ATH0's OK!)
            if ((m_state == M_CMD_IDLE || (m_state == M_EMIT_RESP && m_after_emit == M_CMD_IDLE)) && !pending_ring) begin
                if (hps_rx_stb) begin
                    if (hps_rx_byte == 8'h0A) begin
                        if (hps_llen >= 5'd4 &&
                            hps_line[0] == "R" && hps_line[1] == "I" &&
                            hps_line[2] == "N" && hps_line[3] == "G") begin
                            hps_llen         <= 5'd0;
                            rx_wptr          <= 11'd0;
                            rx_rptr          <= 11'd0;
                            rx_pop_pending   <= 1'b0;
                            hps_carrier_seen <= 1'b0;
                            tn_state         <= TN_DATA;
                            tn_rem_bin       <= 1'b0;
                            tn_rem_echo      <= 1'b0;
                            tn_rem_sga       <= 1'b0;
                            tn_loc_bin       <= 1'b0;
                            tn_loc_sga       <= 1'b0;
                            tn_loc_ttype     <= 1'b0;
                            tn_loc_naws      <= 1'b0;
                            nc_match_idx     <= 4'd0;
                            pending_ring     <= 1'b1;
                        end else begin
                            hps_llen <= 5'd0;
                        end
                    end else if (hps_rx_byte != 8'h0D && hps_llen < 5'd30) begin
                        if (hps_llen < 5'd7) hps_line[hps_llen[2:0]] <= to_upper(hps_rx_byte);
                        hps_llen           <= hps_llen + 5'd1;
                    end
                end
            end else if (m_state == M_RINGING || (m_state == M_EMIT_RESP && m_after_emit == M_RINGING) || pending_ring) begin
                // Concurrent HPS -> 2 KB RX FIFO capture while RINGING (including while "\r\nRING\r\n" or prior OK is shifting out!)
                if (hps_rx_stb) begin
                    if (hps_llen == 5'd31) begin
                        if (to_upper(hps_rx_byte) == nc_pattern(nc_match_idx)) begin
                            if (nc_match_idx == 4'd9) begin
                                nc_match_idx <= 4'd0;
                                s_regs[1]    <= 8'd0;
                                hps_llen     <= 5'd0;
                                rx_rptr      <= rx_wptr;
                                pending_ring <= 1'b0;
                                if (m_state == M_RINGING) m_state <= M_CMD_IDLE;
                                else m_after_emit <= M_CMD_IDLE;
                            end else begin
                                nc_match_idx <= nc_match_idx + 4'd1;
                                if (!rx_full) begin
                                    rx_push      <= 1'b1;
                                    rx_push_data <= hps_rx_byte;
                                end
                            end
                        end else begin
                            nc_match_idx <= (to_upper(hps_rx_byte) == "N") ? 4'd1 : 4'd0;
                            if (!rx_full) begin
                                rx_push      <= 1'b1;
                                rx_push_data <= hps_rx_byte;
                            end
                        end
                    end else if (hps_rx_byte == 8'h0A) begin
                        if (hps_llen >= 5'd7 &&
                            hps_line[0] == "C" && hps_line[1] == "O" && hps_line[2] == "N") begin
                            hps_llen <= 5'd31;
                        end else begin
                            hps_llen <= 5'd0;
                        end
                    end else if (hps_rx_byte != 8'h0D && hps_llen < 5'd30) begin
                        if (hps_llen < 5'd7) hps_line[hps_llen[2:0]] <= to_upper(hps_rx_byte);
                        hps_llen           <= hps_llen + 5'd1;
                    end
                end
            end

            // Concurrent HPS -> 2 KB RX FIFO + RFC 854 Telnet IAC capture while ONLINE
            // (including while "\r\nCONNECT <baud>\r\n" is still shifting out to DTE at 300..57600 bps!)
            if (m_state == M_ONLINE || (m_state == M_EMIT_RESP && m_after_emit == M_ONLINE)) begin
                if (hps_carrier) hps_carrier_seen <= 1'b1;

                if (hps_rx_stb) begin
                    if (hps_rx_byte == nc_pattern(nc_match_idx)) begin
                        if (nc_match_idx == 4'd9) begin
                            nc_match_idx     <= 4'd0;
                            hps_carrier_seen <= 1'b0;
                            rx_rptr          <= rx_wptr;
                            rx_pop_pending   <= 1'b0;
                            hps_dtr_n        <= 1'b1;
                            state_timer      <= 28'd0;
                            m_after_emit     <= M_CMD_IDLE;
                            resp_code        <= R_NO_CARRIER;
                            resp_step        <= 6'd0;
                            m_state          <= M_HANGUP_PULSE;
                        end else begin
                            nc_match_idx <= nc_match_idx + 4'd1;
                        end
                    end else begin
                        nc_match_idx <= (hps_rx_byte == "N") ? 4'd1 : 4'd0;
                    end

                    if (!cfg_telnet) begin
                        if (!rx_full) begin
                            rx_push      <= 1'b1;
                            rx_push_data <= hps_rx_byte;
                        end
                    end else begin
                        case (tn_state)
                            TN_DATA: begin
                                if (hps_rx_byte == 8'hFF) begin
                                    tn_state <= TN_IAC;
                                end else if (!rx_full) begin
                                    rx_push      <= 1'b1;
                                    rx_push_data <= hps_rx_byte;
                                end
                            end
                            TN_IAC: begin
                                case (hps_rx_byte)
                                    8'hFF: begin
                                        if (!rx_full) begin
                                            rx_push      <= 1'b1;
                                            rx_push_data <= 8'hFF;
                                        end
                                        tn_state <= TN_DATA;
                                    end
                                    8'hFB, 8'hFC, 8'hFD, 8'hFE: begin
                                        tn_verb  <= hps_rx_byte;
                                        tn_state <= TN_CMD_OPT;
                                    end
                                    8'hFA: tn_state <= TN_SB_OPT;
                                    default: tn_state <= TN_DATA;
                                endcase
                            end
                            TN_CMD_OPT: begin
                                tn_state <= TN_DATA;
                                if (tn_verb == 8'hFD) begin // DO
                                    if (hps_rx_byte == 8'd0) begin
                                        if (!tn_loc_bin) begin
                                            tn_loc_bin <= 1'b1;
                                            tn_kind <= 2'd1; tn_idx <= 4'd0; tn_rverb <= 8'hFB; tn_ropt <= 8'd0;
                                        end
                                    end else if (hps_rx_byte == 8'd3) begin
                                        if (!tn_loc_sga) begin
                                            tn_loc_sga <= 1'b1;
                                            tn_kind <= 2'd1; tn_idx <= 4'd0; tn_rverb <= 8'hFB; tn_ropt <= 8'd3;
                                        end
                                    end else if (hps_rx_byte == 8'd24) begin
                                        if (!tn_loc_ttype) begin
                                            tn_loc_ttype <= 1'b1;
                                            tn_kind <= 2'd1; tn_idx <= 4'd0; tn_rverb <= 8'hFB; tn_ropt <= 8'd24;
                                        end
                                    end else if (hps_rx_byte == 8'd31) begin
                                        if (!tn_loc_naws) begin
                                            tn_loc_naws <= 1'b1;
                                            tn_kind <= 2'd2; tn_idx <= 4'd0;
                                        end
                                    end else begin
                                        tn_kind <= 2'd1; tn_idx <= 4'd0; tn_rverb <= 8'hFC; tn_ropt <= hps_rx_byte;
                                    end
                                end else if (tn_verb == 8'hFB) begin // WILL
                                    if (hps_rx_byte == 8'd0) begin
                                        if (!tn_rem_bin) begin
                                            tn_rem_bin <= 1'b1;
                                            tn_kind <= 2'd1; tn_idx <= 4'd0; tn_rverb <= 8'hFD; tn_ropt <= 8'd0;
                                        end
                                    end else if (hps_rx_byte == 8'd1) begin
                                        if (!tn_rem_echo) begin
                                            tn_rem_echo <= 1'b1;
                                            tn_kind <= 2'd1; tn_idx <= 4'd0; tn_rverb <= 8'hFD; tn_ropt <= 8'd1;
                                        end
                                    end else if (hps_rx_byte == 8'd3) begin
                                        if (!tn_rem_sga) begin
                                            tn_rem_sga <= 1'b1;
                                            tn_kind <= 2'd1; tn_idx <= 4'd0; tn_rverb <= 8'hFD; tn_ropt <= 8'd3;
                                        end
                                    end else begin
                                        tn_kind <= 2'd1; tn_idx <= 4'd0; tn_rverb <= 8'hFE; tn_ropt <= hps_rx_byte;
                                    end
                                end else if (tn_verb == 8'hFE) begin // DONT
                                    if (hps_rx_byte == 8'd0)  tn_loc_bin   <= 1'b0;
                                    if (hps_rx_byte == 8'd3)  tn_loc_sga   <= 1'b0;
                                    if (hps_rx_byte == 8'd24) tn_loc_ttype <= 1'b0;
                                    if (hps_rx_byte == 8'd31) tn_loc_naws  <= 1'b0;
                                end else if (tn_verb == 8'hFC) begin // WONT
                                    if (hps_rx_byte == 8'd0) tn_rem_bin  <= 1'b0;
                                    if (hps_rx_byte == 8'd1) tn_rem_echo <= 1'b0;
                                    if (hps_rx_byte == 8'd3) tn_rem_sga  <= 1'b0;
                                end
                            end
                            TN_SB_OPT: begin
                                tn_sb_opt     <= hps_rx_byte;
                                tn_ttype_send <= 1'b0;
                                tn_state      <= (hps_rx_byte == 8'hFF) ? TN_SB_IAC : TN_SB_BODY;
                            end
                            TN_SB_BODY: begin
                                if (hps_rx_byte == 8'hFF) begin
                                    tn_state <= TN_SB_IAC;
                                end else if (tn_sb_opt == 8'd24 && hps_rx_byte == 8'd1) begin
                                    tn_ttype_send <= 1'b1;
                                end
                            end
                            TN_SB_IAC: begin
                                if (hps_rx_byte == 8'hF0) begin
                                    tn_state <= TN_DATA;
                                    if (tn_sb_opt == 8'd24 && tn_ttype_send) begin
                                        tn_kind <= 2'd3;
                                        tn_idx  <= 4'd0;
                                    end
                                end else begin
                                    tn_state <= TN_SB_BODY;
                                end
                            end
                            default: tn_state <= TN_DATA;
                        endcase
                    end
                end
            end

            case (m_state)
                M_BOOT_INIT: begin
                    if (dtr_hold_timer == 28'd0) begin
                        hps_dtr_n <= 1'b0;
                        if (boot_char_idx < 5'd18) begin
                            if (!tx_full && !tx_push) begin
                                tx_push       <= 1'b1;
                                tx_push_data  <= boot_init_char(boot_char_idx);
                                boot_char_idx <= boot_char_idx + 5'd1;
                            end
                        end else if (tx_empty && !tx_pop_pending && !hps_tx_busy) begin
                            if (state_timer < BOOT_SETTLE_TICKS) begin
                                state_timer <= state_timer + 28'd1;
                            end else begin
                                state_timer <= 28'd0;
                                hps_llen    <= 5'd0;
                                m_state     <= M_CMD_IDLE;
                            end
                        end
                    end
                end

                M_CMD_IDLE, M_ONLINE_CMD: begin
                    if (m_state == M_CMD_IDLE && midilink_reinit_req &&
                        dtr_hold_timer == 28'd0 &&
                        cmd_len == 7'd0 && !dte_rx_stb && !pending_ring &&
                        !dte_tx_busy && !dte_tx_wr) begin
                        midilink_reinit_req <= 1'b0;
                        boot_char_idx       <= 5'd0;
                        state_timer         <= 28'd0;
                        m_state             <= M_BOOT_INIT;
                    end else if (m_state == M_CMD_IDLE && pending_ring && !dte_tx_busy && !dte_tx_wr) begin
                        pending_ring <= 1'b0;
                        if (!listen_enable || dte_dtr_busy_out) begin
                            hps_dtr_n    <= 1'b1;
                            state_timer  <= 28'd0;
                            m_after_emit <= M_CMD_IDLE;
                            resp_code    <= R_NONE;
                            resp_step    <= 6'd0;
                            m_state      <= M_HANGUP_PULSE;
                        end else begin
                            dtr_hold_timer <= 28'd0;
                            hps_dtr_n      <= 1'b0;
                            s_regs[1]      <= 8'd1;
                            state_timer <= 28'd0;
                            resp_step   <= 6'd0;
                            if (force_auto_ans || s_regs[0] == 8'd1) begin
                                m_after_emit <= M_ONLINE;
                                resp_code    <= R_CONNECT;
                            end else begin
                                m_after_emit <= M_RINGING;
                                resp_code    <= R_RING;
                            end
                            m_state <= M_EMIT_RESP;
                        end
                    end

                    if (m_state == M_ONLINE_CMD) begin
                        if (hps_carrier) hps_carrier_seen <= 1'b1;
                        if (hps_carrier_seen && !hps_carrier) begin
                            hps_carrier_seen <= 1'b0;
                            m_after_emit     <= M_CMD_IDLE;
                            resp_code        <= R_NO_CARRIER;
                            resp_step        <= 6'd0;
                            m_state          <= M_EMIT_RESP;
                        end else if (hps_rx_stb) begin
                            if (to_upper(hps_rx_byte) == nc_pattern(nc_match_idx)) begin
                                if (nc_match_idx == 4'd9) begin
                                    nc_match_idx <= 4'd0;
                                    m_after_emit <= M_CMD_IDLE;
                                    resp_code    <= R_NO_CARRIER;
                                    resp_step    <= 6'd0;
                                    m_state      <= M_EMIT_RESP;
                                end else begin
                                    nc_match_idx <= nc_match_idx + 4'd1;
                                end
                            end else begin
                                nc_match_idx <= (to_upper(hps_rx_byte) == "N") ? 4'd1 : 4'd0;
                            end
                        end
                    end

                    if (dte_rx_stb) begin
                        if (cmd_len == 7'd0 && (to_upper(dte_rx_byte) == "A")) begin
                            prev_was_a    <= 1'b1;
                            cmd_h0        <= "A";
                            scratch_we    <= 1'b1;
                            scratch_waddr <= 8'h00;
                            scratch_wdata <= "A";
                            cmd_len       <= 7'd1;
                            if (cfg_echo) begin dte_echo_char <= dte_rx_byte; dte_echo_pending <= 1'b1; end
                        end else if (cmd_len == 7'd1 && prev_was_a && dte_rx_byte == "/") begin
                            prev_was_a <= 1'b0;
                            cmd_len    <= 7'd0;
                            if (cfg_echo) begin dte_echo_char <= "/"; dte_echo_pending <= 1'b1; end
                            if (last_len >= 7'd2) begin
                                use_last_buf      <= 1'b1;
                                active_len        <= last_len;
                                parse_idx         <= 7'd2;
                                pf_step           <= 2'd0;
                                parse_substate    <= 4'd0;
                                pending_resp_code <= R_OK;
                                do_hangup_req     <= 1'b0;
                                was_online_cmd    <= (m_state == M_ONLINE_CMD);
                                m_state           <= M_PARSE_CMD;
                            end else begin
                                m_after_emit <= m_state;
                                resp_code    <= R_ERROR;
                                resp_step    <= 6'd0;
                                m_state      <= M_EMIT_RESP;
                            end
                        end else begin
                            prev_was_a <= 1'b0;
                            if (dte_rx_byte == s_regs[3]) begin
                                if (cfg_echo) begin dte_echo_char <= dte_rx_byte; dte_echo_pending <= 1'b1; end
                                if (cmd_len >= 7'd2 &&
                                    to_upper(cmd_h0) == "A" && to_upper(cmd_h1) == "T") begin
                                    last_len          <= cmd_len;
                                    use_last_buf      <= 1'b0;
                                    active_len        <= cmd_len;
                                    parse_idx         <= 7'd2;
                                    pf_step           <= 2'd0;
                                    parse_substate    <= 4'd0;
                                    pending_resp_code <= R_OK;
                                    do_hangup_req     <= 1'b0;
                                    was_online_cmd    <= (m_state == M_ONLINE_CMD);
                                    m_state           <= M_PARSE_CMD;
                                end else begin
                                    cmd_len <= 7'd0;
                                end
                            end else if (dte_rx_byte == s_regs[5] || dte_rx_byte == 8'h7F) begin
                                if (cmd_len > 7'd0) begin
                                    cmd_len <= cmd_len - 7'd1;
                                    if (cfg_echo) begin dte_echo_char <= dte_rx_byte; dte_echo_pending <= 1'b1; end
                                end
                            end else if (dte_rx_byte == s_regs[4]) begin
                                // ignore LF
                            end else if (cmd_len == 7'd0) begin
                                // ignore non-'A'
                            end else if (cmd_len == 7'd1 && to_upper(dte_rx_byte) != "T") begin
                                if (to_upper(dte_rx_byte) == "A") begin
                                    cmd_h0        <= "A";
                                    scratch_we    <= 1'b1;
                                    scratch_waddr <= 8'h00;
                                    scratch_wdata <= "A";
                                    cmd_len       <= 7'd1;
                                    prev_was_a    <= 1'b1;
                                end else begin
                                    cmd_len <= 7'd0;
                                end
                                if (cfg_echo) begin dte_echo_char <= dte_rx_byte; dte_echo_pending <= 1'b1; end
                            end else if (cmd_len < 7'd63) begin
                                scratch_we    <= 1'b1;
                                scratch_waddr <= {2'b00, cmd_len[5:0]};
                                scratch_wdata <= dte_rx_byte;
                                if (cmd_len == 7'd1) cmd_h1 <= dte_rx_byte;
                                if (cmd_len == 7'd2) cmd_h2 <= dte_rx_byte;
                                if (cmd_len == 7'd1) begin
                                    last_wr_step <= 2'd2;
                                end else begin
                                    last_wr_step <= 2'd1;
                                    last_wr_idx  <= cmd_len[5:0];
                                    last_wr_byte <= dte_rx_byte;
                                end
                                cmd_len <= cmd_len + 7'd1;
                                if (cfg_echo) begin dte_echo_char <= dte_rx_byte; dte_echo_pending <= 1'b1; end
                            end
                        end
                    end
                end

                M_RINGING: begin
                    state_timer <= state_timer + 28'd1;

                    if (dte_rx_stb) begin
                        if (cfg_echo) begin dte_echo_char <= dte_rx_byte; dte_echo_pending <= 1'b1; end
                        if (dte_rx_byte == s_regs[3]) begin
                            if (cmd_len >= 7'd3 &&
                                to_upper(cmd_h0) == "A" && to_upper(cmd_h1) == "T" &&
                                to_upper(cmd_h2) == "A") begin
                                cmd_len      <= 7'd0;
                                hps_llen     <= 5'd0;
                                guard_timer  <= 28'd0;
                                plus_cnt     <= 2'd0;
                                m_after_emit <= M_ONLINE;
                                resp_code    <= R_CONNECT;
                                resp_step    <= 6'd0;
                                m_state      <= M_EMIT_RESP;
                            end else if (cmd_len >= 7'd3 &&
                                         to_upper(cmd_h0) == "A" && to_upper(cmd_h1) == "T" &&
                                         to_upper(cmd_h2) == "H") begin
                                cmd_len      <= 7'd0;
                                hps_dtr_n    <= 1'b1;
                                state_timer  <= 28'd0;
                                m_after_emit <= M_CMD_IDLE;
                                resp_code    <= R_OK;
                                resp_step    <= 6'd0;
                                m_state      <= M_HANGUP_PULSE;
                            end else begin
                                cmd_len <= 7'd0;
                            end
                        end else if (dte_rx_byte == s_regs[5] || dte_rx_byte == 8'h7F) begin
                            if (cmd_len > 7'd0) cmd_len <= cmd_len - 7'd1;
                        end else if (dte_rx_byte != s_regs[4] && cmd_len < 7'd63) begin
                            scratch_we    <= 1'b1;
                            scratch_waddr <= {2'b00, cmd_len[5:0]};
                            scratch_wdata <= dte_rx_byte;
                            if (cmd_len == 7'd0) cmd_h0 <= dte_rx_byte;
                            if (cmd_len == 7'd1) cmd_h1 <= dte_rx_byte;
                            if (cmd_len == 7'd2) cmd_h2 <= dte_rx_byte;
                            cmd_len <= cmd_len + 7'd1;
                        end
                    end else if (state_timer >= RING_HOLD_TICKS) begin
                        state_timer <= 28'd0;
                        if (s_regs[1] >= 8'd10) begin
                            s_regs[1]    <= 8'd0;
                            hps_dtr_n    <= 1'b1;
                            m_after_emit <= M_CMD_IDLE;
                            resp_code    <= R_NONE;
                            resp_step    <= 6'd0;
                            m_state      <= M_HANGUP_PULSE;
                        end else begin
                            s_regs[1] <= s_regs[1] + 8'd1;
                            resp_step <= 6'd0;
                            if (s_regs[0] != 8'd0 && !dte_dtr_busy_out && (s_regs[1] + 8'd1) >= s_regs[0]) begin
                                hps_llen     <= 5'd0;
                                guard_timer  <= 28'd0;
                                plus_cnt     <= 2'd0;
                                m_after_emit <= M_ONLINE;
                                resp_code    <= R_CONNECT;
                            end else begin
                                m_after_emit <= M_RINGING;
                                resp_code    <= R_RING;
                            end
                            m_state <= M_EMIT_RESP;
                        end
                    end
                end

                M_PARSE_CMD: begin
                    if (scratch_we) begin
                        // wait 1 tick for pending scratch_ram write to commit
                    end else if (pf_step == 2'd0) begin
                        pf_step <= 2'd1;
                    end else if (pf_step == 2'd1) begin
                        cur_cmd_ch <= scratch_q;
                        pf_step    <= 2'd2;
                    end else if (pf_step == 2'd2) begin
                        nxt_cmd_ch <= scratch_q;
                        pf_step    <= 2'd3;
                    end else begin
                        pf_step <= 2'd0;
                    if (parse_idx < active_len && cur_cmd_ch == " ") begin
                        parse_idx <= parse_idx + 7'd1;
                    end else if (parse_substate == 4'd0) begin
                        if (parse_idx >= active_len) begin
                            cmd_len      <= 7'd0;
                            m_after_emit <= was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE;
                            resp_code    <= pending_resp_code;
                            resp_step    <= 6'd0;
                            m_state      <= do_hangup_req ? M_HANGUP_PULSE : M_EMIT_RESP;
                        end else begin
                            case (to_upper(cur_cmd_ch))
                                "D": begin
                                    parse_idx        <= parse_idx + 7'd1;
                                    dial_rlen        <= 7'd0;
                                    dial_has_alpha   <= 1'b0;
                                    dial_has_dot     <= 1'b0;
                                    dial_has_colon   <= 1'b0;
                                    dial_sep_cnt     <= 4'd0;
                                    cmd_len          <= 7'd0;
                                    hps_carrier_seen <= 1'b0;
                                    rx_wptr          <= 11'd0;
                                    rx_rptr          <= 11'd0;
                                    rx_pop_pending   <= 1'b0;
                                    tn_state         <= TN_DATA;
                                    tn_rem_bin       <= 1'b0;
                                    tn_rem_echo      <= 1'b0;
                                    tn_rem_sga       <= 1'b0;
                                    tn_loc_bin       <= 1'b0;
                                    tn_loc_sga       <= 1'b0;
                                    tn_loc_ttype     <= 1'b0;
                                    tn_loc_naws      <= 1'b0;
                                    hps_llen         <= 5'd0;
                                    state_timer      <= 28'd0;
                                    m_state          <= M_DIAL_SCAN;
                                end
                                "A": begin
                                    cmd_len     <= 7'd0;
                                    guard_timer <= 28'd0;
                                    plus_cnt    <= 2'd0;
                                    resp_step   <= 6'd0;
                                    if (hps_carrier) begin
                                        m_after_emit <= M_ONLINE;
                                        resp_code    <= R_CONNECT;
                                    end else begin
                                        m_after_emit <= M_CMD_IDLE;
                                        resp_code    <= R_NO_CARRIER;
                                    end
                                    m_state <= M_EMIT_RESP;
                                end
                                "O": begin parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd1; end
                                "H": begin parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd2; end
                                "Z": begin parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd3; end
                                "E": begin parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd4; end
                                "Q": begin parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd5; end
                                "V": begin parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd6; end
                                "X": begin parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd7; end
                                "I": begin parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd8; end
                                "S": begin parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd9; end
                                "&": begin parse_idx <= parse_idx + 7'd1; parse_substate <= 4'd11; end
                                "N": begin
                                    if (parse_idx + 7'd2 < active_len &&
                                        to_upper(nxt_cmd_ch) == "E" && to_upper(nx2_cmd_ch) == "T") begin
                                        parse_idx      <= parse_idx + 7'd3;
                                        parse_num      <= 16'd0;
                                        parse_substate <= 4'd13;
                                    end else begin
                                        parse_idx      <= parse_idx + 7'd1;
                                        parse_num      <= 16'd0;
                                        parse_substate <= 4'd14;
                                    end
                                end
                                "B", "F", "L", "M", "W", "Y": begin
                                    parse_idx <= parse_idx + 7'd1; parse_num <= 16'd0; parse_substate <= 4'd14;
                                end
                                "P", "T", ",": begin
                                    parse_idx <= parse_idx + 7'd1;
                                end
                                8'h5C, "%": begin
                                    parse_idx      <= (parse_idx + 7'd2 <= active_len) ? (parse_idx + 7'd2) : active_len;
                                    parse_num      <= 16'd0;
                                    parse_substate <= 4'd14;
                                end
                                default: begin
                                    cmd_len      <= 7'd0;
                                    m_after_emit <= was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE;
                                    resp_code    <= R_ERROR;
                                    resp_step    <= 6'd0;
                                    m_state      <= M_EMIT_RESP;
                                end
                            endcase
                        end
                    end else if ((parse_substate >= 4'd1 && parse_substate <= 4'd8) ||
                                 parse_substate == 4'd13 || parse_substate == 4'd14) begin
                        if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                            parse_num <= (parse_num * 16'd10) + {12'd0, cur_cmd_ch[3:0]};
                            parse_idx <= parse_idx + 7'd1;
                        end else begin
                            case (parse_substate)
                                4'd1: begin // ATO
                                    cmd_len   <= 7'd0;
                                    resp_step <= 6'd0;
                                    if (was_online_cmd) begin
                                        guard_timer    <= 28'd0;
                                        guard_quiet_ok <= 1'b0;
                                        plus_cnt       <= 2'd0;
                                        m_after_emit   <= M_ONLINE;
                                        resp_code      <= R_CONNECT;
                                    end else begin
                                        m_after_emit <= M_CMD_IDLE;
                                        resp_code    <= R_NO_CARRIER;
                                    end
                                    m_state <= M_EMIT_RESP;
                                end
                                4'd2: begin // ATH / ATH0 always triggers background MidiLink DTR hangup
                                    if (parse_num == 16'd0) begin
                                        was_online_cmd   <= 1'b0;
                                        hps_carrier_seen <= 1'b0;
                                        do_hangup_req    <= 1'b1;
                                        parse_substate   <= 4'd0;
                                    end else if (parse_num == 16'd1) begin
                                        parse_substate <= 4'd0;
                                    end else begin
                                        cmd_len <= 7'd0; m_after_emit <= M_CMD_IDLE;
                                        resp_code <= R_ERROR; resp_step <= 6'd0; m_state <= M_EMIT_RESP;
                                    end
                                end
                                4'd3: begin // ATZ
                                    cfg_echo    <= nv_echo;    cfg_quiet   <= nv_quiet;
                                    cfg_verbose <= nv_verbose; cfg_x       <= nv_x;
                                    cfg_amp_a   <= nv_amp_a;   cfg_amp_b   <= nv_amp_b;
                                    cfg_amp_c   <= nv_amp_c;   cfg_amp_d   <= nv_amp_d;
                                    cfg_amp_h   <= nv_amp_h;   cfg_amp_r   <= nv_amp_r;
                                    cfg_telnet  <= nv_telnet;
                                    s_regs[0]   <= nv_s0;      s_regs[2]   <= nv_s2;
                                    s_regs[12]  <= nv_s12;
                                    if (was_online_cmd || hps_carrier) begin
                                        was_online_cmd   <= 1'b0;
                                        hps_carrier_seen <= 1'b0;
                                        do_hangup_req    <= 1'b1;
                                    end
                                    parse_substate <= 4'd0;
                                end
                                4'd4: begin
                                    if (parse_num <= 16'd1) begin cfg_echo <= parse_num[0]; parse_substate <= 4'd0; end
                                    else begin cmd_len<=0; m_after_emit<=was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE; resp_code<=R_ERROR; resp_step<=0; m_state<=M_EMIT_RESP; end
                                end
                                4'd5: begin
                                    if (parse_num <= 16'd2) begin cfg_quiet <= parse_num[1:0]; parse_substate <= 4'd0; end
                                    else begin cmd_len<=0; m_after_emit<=was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE; resp_code<=R_ERROR; resp_step<=0; m_state<=M_EMIT_RESP; end
                                end
                                4'd6: begin
                                    if (parse_num <= 16'd1) begin cfg_verbose <= parse_num[0]; parse_substate <= 4'd0; end
                                    else begin cmd_len<=0; m_after_emit<=was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE; resp_code<=R_ERROR; resp_step<=0; m_state<=M_EMIT_RESP; end
                                end
                                4'd7: begin
                                    if (parse_num <= 16'd7) begin cfg_x <= parse_num[2:0]; parse_substate <= 4'd0; end
                                    else begin cmd_len<=0; m_after_emit<=was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE; resp_code<=R_ERROR; resp_step<=0; m_state<=M_EMIT_RESP; end
                                end
                                4'd8: begin
                                    case (parse_num)
                                        16'd0: pending_resp_code <= R_INFO_I0;
                                        16'd1: pending_resp_code <= R_INFO_I1;
                                        16'd2: pending_resp_code <= R_OK;
                                        16'd4, 16'd5: pending_resp_code <= R_INFO_I4;
                                        default: pending_resp_code <= R_INFO_I3;
                                    endcase
                                    parse_substate <= 4'd0;
                                end
                                4'd13: begin
                                    if (parse_num <= 16'd1) begin cfg_telnet <= parse_num[0]; parse_substate <= 4'd0; end
                                    else begin cmd_len<=0; m_after_emit<=was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE; resp_code<=R_ERROR; resp_step<=0; m_state<=M_EMIT_RESP; end
                                end
                                default: parse_substate <= 4'd0;
                            endcase
                        end
                    end else if (parse_substate == 4'd9) begin
                        if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                            parse_num <= (parse_num * 16'd10) + {12'd0, cur_cmd_ch[3:0]};
                            parse_idx <= parse_idx + 7'd1;
                        end else if (parse_idx < active_len && cur_cmd_ch == "=") begin
                            parse_sreg_idx <= parse_num[5:0];
                            parse_num      <= 16'd0;
                            parse_idx      <= parse_idx + 7'd1;
                            parse_substate <= 4'd10;
                        end else if (parse_idx < active_len && cur_cmd_ch == "?") begin
                            sreg_query_val    <= (parse_num < 16'd16) ? s_regs[parse_num[3:0]] : s_ext_reg;
                            pending_resp_code <= R_SREG_VAL;
                            parse_idx         <= parse_idx + 7'd1;
                            parse_substate    <= 4'd0;
                        end else begin
                            cmd_len<=0; m_after_emit<=was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE;
                            resp_code<=R_ERROR; resp_step<=0; m_state<=M_EMIT_RESP;
                        end
                    end else if (parse_substate == 4'd10) begin
                        if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                            parse_num <= (parse_num * 16'd10) + {12'd0, cur_cmd_ch[3:0]};
                            parse_idx <= parse_idx + 7'd1;
                        end else begin
                            if (parse_sreg_idx < 6'd16)
                                s_regs[parse_sreg_idx[3:0]] <= parse_num[7:0];
                            else
                                s_ext_reg <= parse_num[7:0];
                            parse_substate <= 4'd0;
                        end
                    end else if (parse_substate == 4'd11) begin
                        if (parse_idx >= active_len) begin
                            cmd_len<=0; m_after_emit<=was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE;
                            resp_code<=R_ERROR; resp_step<=0; m_state<=M_EMIT_RESP;
                        end else begin
                            parse_sreg_idx <= cur_cmd_up[5:0];
                            parse_idx      <= parse_idx + 7'd1;
                            parse_num      <= 16'd0;
                            if (to_upper(cur_cmd_ch) == "Z") begin
                                parse_idx      <= active_len;
                                parse_substate <= 4'd0;
                            end else begin
                                parse_substate <= 4'd12;
                            end
                        end
                    end else if (parse_substate == 4'd12) begin
                        if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                            parse_num <= (parse_num * 16'd10) + {12'd0, cur_cmd_ch[3:0]};
                            parse_idx <= parse_idx + 7'd1;
                        end else begin
                            case ({2'b01, parse_sreg_idx})
                                "A": cfg_amp_a <= (parse_num <= 16'd3) ? parse_num[1:0] : 2'd3;
                                "B": cfg_amp_b <= (parse_num != 16'd0);
                                "C": cfg_amp_c <= (parse_num != 16'd0);
                                "D": cfg_amp_d <= (parse_num <= 16'd3) ? parse_num[1:0] : 2'd2;
                                "F": load_factory_defaults();
                                "H": cfg_amp_h <= (parse_num <= 16'd3) ? parse_num[1:0] : 2'd1;
                                "K": if (parse_num == 16'd3) begin cfg_amp_h <= 2'd1; cfg_amp_r <= 2'd2; end
                                "R": cfg_amp_r <= (parse_num == 16'd2) ? 2'd2 : 2'd1;
                                "V": pending_resp_code <= R_INFO_I4;
                                "W": begin
                                    nv_echo    <= cfg_echo;    nv_quiet  <= cfg_quiet;
                                    nv_verbose <= cfg_verbose; nv_x      <= cfg_x;
                                    nv_amp_a   <= cfg_amp_a;   nv_amp_b  <= cfg_amp_b;
                                    nv_amp_c   <= cfg_amp_c;   nv_amp_d  <= cfg_amp_d;
                                    nv_amp_h   <= cfg_amp_h;   nv_amp_r  <= cfg_amp_r;
                                    nv_telnet  <= cfg_telnet;
                                    nv_s0      <= s_regs[0];   nv_s2     <= s_regs[2];
                                    nv_s12     <= s_regs[12];
                                end
                                "G", "I", "L", "M", "N", "P", "Q", "S", "T", "U", "Y": ;
                                default: begin
                                    cmd_len<=0; m_after_emit<=was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE;
                                    resp_code<=R_ERROR; resp_step<=0; m_state<=M_EMIT_RESP;
                                end
                            endcase
                            if (m_state == M_PARSE_CMD) parse_substate <= 4'd0;
                        end
                    end
                    end
                end

                M_DIAL_SCAN: begin
                    if (parse_idx >= active_len || dial_rlen >= 7'd54) begin
                        dial_short_mode <= 1'b0;
                        dial_len        <= 7'd4;
                        dial_bi         <= 7'd0;
                        pf_step         <= 2'd0;
                        dial_seg_idx    <= 4'd0;
                        dial_seg_nz     <= 1'b0;
                        dial_emit_sep   <= 1'b0;
                        if (dial_rlen == 7'd0) begin
                            m_after_emit <= M_CMD_IDLE;
                            resp_code    <= R_OK;
                            resp_step    <= 6'd0;
                            m_state      <= M_EMIT_RESP;
                        end else begin
                            m_state <= M_DIAL_BUILD;
                        end
                    end else if (scratch_we) begin
                        // wait 1 tick for pending scratch_ram write to commit
                    end else if (pf_step == 2'd0) begin
                        pf_step <= 2'd1;
                    end else if (pf_step == 2'd1) begin
                        cur_cmd_ch <= scratch_q;
                        pf_step    <= 2'd2;
                    end else if (pf_step == 2'd2) begin
                        nxt_cmd_ch <= scratch_q;
                        pf_step    <= 2'd3;
                    end else begin
                        pf_step   <= 2'd0;
                        parse_idx <= parse_idx + 7'd1;
                        if (dial_rlen == 7'd0 &&
                            (to_upper(cur_cmd_ch) == "T" || to_upper(cur_cmd_ch) == "P" ||
                             to_upper(cur_cmd_ch) == "W" || cur_cmd_ch == " " ||
                             cur_cmd_ch == "," || cur_cmd_ch == "@")) begin
                        end else if (cur_cmd_ch == ";" || cur_cmd_ch == "(" || cur_cmd_ch == ")") begin
                        end else if (cur_cmd_ch == " ") begin
                            if ((dial_has_dot || dial_has_alpha) && !dial_has_colon && dial_rlen > 7'd0) begin
                                scratch_we    <= 1'b1;
                                scratch_waddr <= {2'b10, dial_rlen[5:0]};
                                scratch_wdata <= ":";
                                if (dial_rlen == 7'd1) dial_raw1 <= ":";
                                dial_rlen      <= dial_rlen + 7'd1;
                                dial_has_colon <= 1'b1;
                            end
                        end else begin
                            if ((cur_cmd_ch >= "A" && cur_cmd_ch <= "Z") ||
                                (cur_cmd_ch >= "a" && cur_cmd_ch <= "z")) dial_has_alpha <= 1'b1;
                            if (cur_cmd_ch == ".") dial_has_dot   <= 1'b1;
                            if (cur_cmd_ch == ":") dial_has_colon <= 1'b1;
                            if (cur_cmd_ch == "*" || cur_cmd_ch == "#" || cur_cmd_ch == "-")
                                dial_sep_cnt <= (dial_sep_cnt < 4'd15) ? (dial_sep_cnt + 4'd1) : 4'd15;
                            scratch_we    <= 1'b1;
                            scratch_waddr <= {2'b10, dial_rlen[5:0]};
                            scratch_wdata <= cur_cmd_ch;
                            if (dial_rlen == 7'd0) dial_raw0 <= cur_cmd_ch;
                            if (dial_rlen == 7'd1) dial_raw1 <= cur_cmd_ch;
                            dial_rlen <= dial_rlen + 7'd1;
                        end
                    end
                end

                M_DIAL_BUILD: begin
                    if (!dial_has_alpha && !dial_has_dot && !dial_has_colon &&
                        dial_sep_cnt == 4'd0 && dial_rlen <= 7'd2) begin
                        dial_short_mode <= 1'b1;
                        dial_len        <= 7'd8;
                        dial_pos        <= 7'd0;
                        pf_step         <= 2'd0;
                        m_state         <= M_DIAL_SEND;
                    end else if (dial_bi >= dial_rlen) begin
                        scratch_we    <= 1'b1;
                        scratch_waddr <= {2'b11, dial_len[5:0]};
                        scratch_wdata <= 8'h0D;
                        dial_len      <= dial_len + 7'd1;
                        dial_pos      <= 7'd0;
                        pf_step       <= 2'd0;
                        m_state       <= M_DIAL_SEND;
                    end else if (scratch_we) begin
                        // wait 1 tick for pending scratch_ram write to commit
                    end else if (pf_step == 2'd0) begin
                        pf_step <= 2'd1;
                    end else if (pf_step == 2'd1) begin
                        dial_cur_raw <= scratch_q;
                        pf_step      <= 2'd2;
                    end else begin
                        pf_step <= 2'd0;
                        if (!dial_has_alpha && !dial_has_dot && !dial_has_colon &&
                            (dial_sep_cnt == 4'd3 || dial_sep_cnt == 4'd4)) begin
                            dial_bi <= dial_bi + 7'd1;
                            if (dial_cur_raw == "*" || dial_cur_raw == "#" || dial_cur_raw == "-") begin
                                scratch_we    <= 1'b1;
                                scratch_waddr <= {2'b11, dial_len[5:0]};
                                scratch_wdata <= (dial_seg_idx == 4'd3) ? ":" : ".";
                                dial_len      <= dial_len + 7'd1;
                                dial_seg_idx  <= dial_seg_idx + 4'd1;
                                dial_seg_nz   <= 1'b0;
                            end else if (dial_cur_raw == "0" && !dial_seg_nz &&
                                         (dial_bi + 7'd1 < dial_rlen) && is_digit(dial_nxt_raw)) begin
                            end else begin
                                if (dial_cur_raw != "0") dial_seg_nz <= 1'b1;
                                scratch_we    <= 1'b1;
                                scratch_waddr <= {2'b11, dial_len[5:0]};
                                scratch_wdata <= dial_cur_raw;
                                dial_len      <= dial_len + 7'd1;
                            end
                        end else if (!dial_has_alpha && !dial_has_dot && !dial_has_colon &&
                                     dial_sep_cnt == 4'd0 && dial_rlen >= 7'd12 && dial_rlen <= 7'd17) begin
                            if (dial_emit_sep) begin
                                scratch_we    <= 1'b1;
                                scratch_waddr <= {2'b11, dial_len[5:0]};
                                scratch_wdata <= (dial_bi == 7'd12) ? ":" : ".";
                                dial_len      <= dial_len + 7'd1;
                                dial_seg_nz   <= 1'b0;
                                dial_emit_sep <= 1'b0;
                            end else begin
                                dial_bi <= dial_bi + 7'd1;
                                if (dial_bi == 7'd2 || dial_bi == 7'd5 || dial_bi == 7'd8 || dial_bi == 7'd11) begin
                                    scratch_we    <= 1'b1;
                                    scratch_waddr <= {2'b11, dial_len[5:0]};
                                    scratch_wdata <= dial_cur_raw;
                                    dial_len      <= dial_len + 7'd1;
                                    if (dial_bi + 7'd1 < dial_rlen) dial_emit_sep <= 1'b1;
                                end else if (dial_cur_raw == "0" && !dial_seg_nz && (dial_bi + 7'd1 < dial_rlen)) begin
                                end else begin
                                    if (dial_cur_raw != "0") dial_seg_nz <= 1'b1;
                                    scratch_we    <= 1'b1;
                                    scratch_waddr <= {2'b11, dial_len[5:0]};
                                    scratch_wdata <= dial_cur_raw;
                                    dial_len      <= dial_len + 7'd1;
                                end
                            end
                        end else begin
                            dial_bi       <= dial_bi + 7'd1;
                            scratch_we    <= 1'b1;
                            scratch_waddr <= {2'b11, dial_len[5:0]};
                            if (dial_cur_raw == "*" && (dial_has_alpha || dial_has_dot) && !dial_has_colon) begin
                                scratch_wdata  <= ":";
                                dial_has_colon <= 1'b1;
                            end else begin
                                scratch_wdata <= dial_cur_raw;
                            end
                            dial_len <= dial_len + 7'd1;
                        end
                    end
                end

                M_DIAL_SEND: begin
                    if (dtr_hold_timer == 28'd0) begin
                        hps_dtr_n <= 1'b0;
                        if (dial_pos < dial_len) begin
                            if (dial_pos < 7'd4 || dial_short_mode) begin
                                if (!tx_full && !tx_push) begin
                                    tx_push  <= 1'b1;
                                    dial_pos <= dial_pos + 7'd1;
                                    pf_step  <= 2'd0;
                                    case (dial_pos[2:0])
                                        3'd0: tx_push_data <= "A";
                                        3'd1: tx_push_data <= "T";
                                        3'd2: tx_push_data <= "D";
                                        3'd3: tx_push_data <= "T";
                                        3'd4: tx_push_data <= "0";
                                        3'd5: tx_push_data <= (dial_rlen == 7'd1) ? "0" : dial_raw0;
                                        3'd6: tx_push_data <= (dial_rlen == 7'd1) ? dial_raw0 : dial_raw1;
                                        default: tx_push_data <= 8'h0D;
                                    endcase
                                end
                            end else if (scratch_we) begin
                        // wait 1 tick for pending scratch_ram write to commit
                    end else if (pf_step == 2'd0) begin
                                pf_step <= 2'd1;
                            end else if (!tx_full && !tx_push) begin
                                tx_push      <= 1'b1;
                                tx_push_data <= scratch_q;
                                dial_pos     <= dial_pos + 7'd1;
                                pf_step      <= 2'd0;
                            end
                        end else begin
                            hps_llen    <= 5'd0;
                            state_timer <= 28'd0;
                            m_state     <= M_DIAL_WAIT;
                        end
                    end
                end

                M_DIAL_WAIT: begin
                    state_timer <= state_timer + 28'd1;

                    if (dte_rx_stb || (hps_cts_high && state_timer >= GUARD_DEF_TICKS)) begin
                        hps_dtr_n    <= 1'b1;
                        state_timer  <= 28'd0;
                        m_after_emit <= M_CMD_IDLE;
                        resp_code    <= R_NO_CARRIER;
                        resp_step    <= 6'd0;
                        m_state      <= M_HANGUP_PULSE;
                    end else if (hps_rx_stb) begin
                        if (hps_rx_byte == 8'h0A) begin
                            if (hps_llen >= 5'd7 &&
                                hps_line[0] == "C" && hps_line[1] == "O" && hps_line[2] == "N" &&
                                hps_line[3] == "N" && hps_line[4] == "E" && hps_line[5] == "C" &&
                                hps_line[6] == "T") begin
                                hps_llen       <= 5'd0;
                                guard_timer    <= 28'd0;
                                guard_quiet_ok <= 1'b0;
                                plus_cnt       <= 2'd0;
                                nc_match_idx   <= 4'd0;
                                tn_state       <= TN_DATA;
                                tn_rem_bin     <= 1'b0;
                                tn_rem_echo    <= 1'b0;
                                tn_rem_sga     <= 1'b0;
                                tn_loc_bin     <= 1'b0;
                                tn_loc_sga     <= 1'b0;
                                tn_loc_ttype   <= 1'b0;
                                tn_loc_naws    <= 1'b0;
                                m_after_emit   <= M_ONLINE;
                                resp_code      <= R_CONNECT;
                                resp_step      <= 6'd0;
                                m_state        <= M_EMIT_RESP;
                            end else if (hps_llen >= 5'd4 &&
                                         hps_line[0] == "B" && hps_line[1] == "U" &&
                                         hps_line[2] == "S" && hps_line[3] == "Y") begin
                                hps_llen     <= 5'd0;
                                m_after_emit <= M_CMD_IDLE;
                                resp_code    <= R_BUSY;
                                resp_step    <= 6'd0;
                                m_state      <= M_EMIT_RESP;
                            end else if ((hps_llen >= 5'd5 &&
                                          hps_line[0] == "E" && hps_line[1] == "R" && hps_line[2] == "R") ||
                                         (hps_llen >= 5'd10 &&
                                          hps_line[0] == "N" && hps_line[1] == "O" && hps_line[3] == "C")) begin
                                hps_llen     <= 5'd0;
                                m_after_emit <= M_CMD_IDLE;
                                resp_code    <= R_NO_CARRIER;
                                resp_step    <= 6'd0;
                                m_state      <= M_EMIT_RESP;
                            end else begin
                                hps_llen <= 5'd0;
                            end
                        end else if (hps_rx_byte != 8'h0D && hps_llen < 5'd30) begin
                            if (hps_llen < 5'd7) hps_line[hps_llen[2:0]] <= to_upper(hps_rx_byte);
                            hps_llen           <= hps_llen + 5'd1;
                        end
                    end
                end

                M_ONLINE: begin
                    if (hps_carrier_seen && !hps_carrier) begin
                        hps_carrier_seen <= 1'b0;
                        m_after_emit     <= M_CMD_IDLE;
                        resp_code        <= R_NO_CARRIER;
                        resp_step        <= 6'd0;
                        m_state          <= M_EMIT_RESP;
                    end

                    if (guard_timer < guard_threshold) begin
                        guard_timer <= guard_timer + 28'd1;
                    end else begin
                        guard_quiet_ok <= 1'b1;
                        if (plus_cnt == 2'd3) begin
                            plus_cnt       <= 2'd0;
                            guard_timer    <= 28'd0;
                            guard_quiet_ok <= 1'b0;
                            cmd_len        <= 7'd0;
                            m_after_emit   <= M_ONLINE_CMD;
                            resp_code      <= R_OK;
                            resp_step      <= 6'd0;
                            m_state        <= M_EMIT_RESP;
                        end
                    end

                    if (dte_rx_stb) begin
                        guard_timer <= 28'd0;
                        if (dte_rx_byte == s_regs[2]) begin
                            if (plus_cnt == 2'd0 && guard_quiet_ok) begin
                                plus_cnt <= 2'd1;
                            end else if (plus_cnt == 2'd1 || plus_cnt == 2'd2) begin
                                plus_cnt <= plus_cnt + 2'd1;
                            end else begin
                                plus_cnt       <= 2'd0;
                                guard_quiet_ok <= 1'b0;
                            end
                        end else begin
                            plus_cnt       <= 2'd0;
                            guard_quiet_ok <= 1'b0;
                        end

                        if (!tx_full && !tx_push) begin
                            tx_push      <= 1'b1;
                            tx_push_data <= dte_rx_byte;
                            if (cfg_telnet && dte_rx_byte == 8'hFF)
                                tx_ff_dup_pending <= 1'b1;
                        end
                    end
                end

                M_HANGUP_PULSE: begin
                    // Arm 1.25s background HPS DTR drop with silent hps_txd so MidiLink's
                    // 1.0s VTIME read() returns 0 and closes the TCP socket, while returning
                    // OK / NO CARRIER to ProTERM immediately.
                    hps_dtr_n         <= 1'b1;
                    dtr_hold_timer    <= HANGUP_HOLD_TICKS;
                    do_hangup_req     <= 1'b0;
                    tx_rptr           <= tx_wptr;
                    tx_pop_pending    <= 1'b0;
                    tn_kind           <= 2'd0;
                    tx_ff_dup_pending <= 1'b0;
                    state_timer       <= 28'd0;
                    hps_llen          <= 5'd0;
                    s_regs[1]         <= 8'd0;
                    m_state           <= M_EMIT_RESP;
                end

                M_EMIT_RESP: ;

                default: m_state <= M_CMD_IDLE;
            endcase
        end
    end

endmodule
