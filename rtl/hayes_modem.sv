//============================================================================
//  USRobotics Courier HST Dual Standard Virtual Telnet Modem for Apple IIgs
//
//  Sits between the Apple IIgs Z8530 SCC / Slot 2 Super Serial Card and
//  MiSTer's HPS UART (/dev/ttyS1, backed by stock MidiLink TCP mode on FPGA
//  hardware or POSIX TCP sockets in Verilator vsim).
//
//  M10K-backed zero-divider / zero-multiplier sequential architecture:
//    - 2 KB RX FIFO (2 M10Ks) + 512 B TX FIFO (1 M10K)
//    - 1 KB state_ram [0:1023] (1 M10K): cmd/last/dial buffers, Active +
//      NVRAM Y0/Y1 + Factory &F0/&F1/&F2 profiles (S00..S44 + packed cfg),
//      and 4-slot NVRAM Phone Directory (&Z0..&Z3) surviving warm reset
//    - 4 KB text_rom [0:4095] (4 M10Ks): authentic USR Courier HST screens
//      (ATI0..11, AT&V, AT$, AT&$, ATS$, ATD$) + iterative double-dabble BCD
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

    wire line_plugged = (hps_uart_speed != 32'd0);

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
        .i_uart_rx((enable && line_plugged) ? hps_rxd : 1'b1),
        .o_wr(hps_rx_stb),
        .o_data(hps_rx_byte),
        .o_break(), .o_parity_err(), .o_frame_err(), .o_ck_uart()
    );

    // =========================================================================
    // 2. Main FSM States & Elastic BRAM FIFOs (2 KB RX & 512 B TX)
    // =========================================================================
    localparam [4:0]
        M_PROF_COPY    = 5'd0,
        M_BOOT_INIT    = 5'd1,
        M_CMD_IDLE     = 5'd2,
        M_PARSE_CMD    = 5'd3,
        M_DIAL_PRE     = 5'd4,
        M_DIAL_SCAN    = 5'd5,
        M_DIAL_LOAD_Z  = 5'd6,
        M_DIAL_PAUSE   = 5'd7,
        M_DIAL_BUILD   = 5'd8,
        M_DIAL_SEND    = 5'd9,
        M_DIAL_WAIT    = 5'd10,
        M_ONLINE       = 5'd11,
        M_ONLINE_CMD   = 5'd12,
        M_RINGING      = 5'd13,
        M_HANGUP_PULSE = 5'd14,
        M_EMIT_RESP    = 5'd15,
        M_Z_STORE      = 5'd16;

    reg [4:0] m_state;
    reg [4:0] m_after_emit;
    reg       was_online_cmd;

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
    wire hps_carrier  = line_plugged & ~hps_dsr_sync[1];
    wire dte_dtr_high = ~scc_dtr_sync[1];
    wire dte_sw_rts_n =  scc_rts_sync[1];
    wire hps_cts_high =  hps_cts_sync[1];
    reg        prev_hps_cts_high;
    reg        prev_line_plugged;
    reg [23:0] prev_init_hps_div;
    reg        midilink_reinit_req;

    // =========================================================================
    // 3. 1 KB M10K state_ram [0:1023], Active Shadow Registers & NVRAM Profiles
    // =========================================================================
    //   0x000..0x03F : cmd_buf
    //   0x040..0x07F : last_buf (A/)
    //   0x080..0x0BF : dial_raw (LAST DIALED #)
    //   0x0C0..0x0FF : dial_out
    //   0x100..0x13F : Active Profile (0x00..0x2C = S00..S44, 0x30..0x37 = cfg)
    //   0x140..0x17F : NVRAM Profile 0 (Y0, survives warm reset, init &F1)
    //   0x180..0x1BF : NVRAM Profile 1 (Y1, survives warm reset, init &F2)
    //   0x1C0..0x1FF : Factory &F0 (No Flow)
    //   0x200..0x23F : Factory &F1 (HW RTS/CTS Flow, default AT&F)
    //   0x240..0x27F : Factory &F2 (SW XON/XOFF Flow)
    //   0x280..0x37F : 4-slot NVRAM Phonebook &Z0..&Z3 (survives warm reset)
    (* ramstyle = "M10K, no_rw_check" *) reg [7:0] state_ram [0:1023];
    reg [7:0] state_q;
    reg       state_we;
    reg [9:0] state_waddr;
    reg [7:0] state_wdata;
    reg [9:0] state_raddr;

    // Power-on / ATZ reset NVRAM selector (survives warm reset!)
    reg       nv_y_sel;

    // Live configuration shadow registers (mirrored at 0x130..0x137)
    reg       cfg_b, cfg_c, cfg_echo, cfg_f, cfg_k, cfg_n, cfg_pulse, cfg_verbose;
    reg [1:0] cfg_l, cfg_m, cfg_quiet, cfg_w;
    reg [2:0] cfg_x;
    reg       cfg_y, cfg_telnet;
    reg [1:0] cfg_cid;
    reg [1:0] cfg_amp_a, cfg_amp_b;
    reg       cfg_amp_c;
    reg [1:0] cfg_amp_d;
    reg       cfg_amp_l;
    reg [1:0] cfg_amp_g, cfg_amp_h, cfg_amp_k, cfg_amp_r;
    reg [2:0] cfg_amp_i, cfg_amp_m;
    reg       cfg_amp_p, cfg_amp_s;
    reg [3:0] cfg_amp_n, cfg_amp_u;
    reg [1:0] cfg_amp_x, cfg_amp_y;
    reg [3:0] cfg_amp_t;

    // Live hardware-watched S-register shadow registers
    reg [7:0] s0, s1, s2, s3, s4, s5, s7, s8, s12, s13, s14, s18, s19, s22, s23, s27;

    reg       off_hook;
    reg       is_answer_mode;
    reg       dtr_seen_high;
    reg       prev_dtr_high;
    reg       hps_carrier_seen;
    reg       tx_xoff_sent;
    reg       dte_rx_xoff_hold;
    reg       flow_char_pending;
    reg [7:0] flow_char;

    // Disconnect reason & live 24-bit link diagnostic counters (ATI6)
    localparam [2:0]
        DISC_NONE       = 3'd0,
        DISC_DTR        = 3'd1,
        DISC_LOCAL      = 3'd2,
        DISC_REMOTE     = 3'd3,
        DISC_TIMEO      = 3'd4,
        DISC_ABORT      = 3'd5,
        DISC_NODIALTONE = 3'd6,
        DISC_BUSY       = 3'd7;

    reg [2:0]  disc_reason;
    reg [23:0] tx_chars;
    reg [23:0] rx_chars;
    reg [7:0]  retrains_cnt;
    reg [27:0] call_tick_cnt;
    reg [6:0]  call_hh;
    reg [5:0]  call_mm;
    reg [5:0]  call_ss;

    function automatic [7:0] pack_active_cfg(input [2:0] idx);
        case (idx)
            3'd0: pack_active_cfg = {cfg_verbose, cfg_pulse, cfg_n, cfg_k, cfg_f, cfg_echo, cfg_c, cfg_b};
            3'd1: pack_active_cfg = {cfg_w, cfg_quiet, cfg_m, cfg_l};
            3'd2: pack_active_cfg = {1'b0, cfg_cid, cfg_telnet, cfg_y, cfg_x};
            3'd3: pack_active_cfg = {cfg_amp_l, cfg_amp_d, cfg_amp_c, cfg_amp_b, cfg_amp_a};
            3'd4: pack_active_cfg = {cfg_amp_r, cfg_amp_k, cfg_amp_h, cfg_amp_g};
            3'd5: pack_active_cfg = {cfg_amp_s, cfg_amp_p, cfg_amp_m, cfg_amp_i};
            3'd6: pack_active_cfg = {cfg_amp_u, cfg_amp_n};
            3'd7: pack_active_cfg = {4'd0, cfg_amp_y, cfg_amp_x};
        endcase
    endfunction

    function automatic [7:0] factory_profile_byte(input [1:0] fkind, input [5:0] off);
        begin
            case (off)
                6'd0:  factory_profile_byte = 8'd0;
                6'd1:  factory_profile_byte = 8'd0;
                6'd2:  factory_profile_byte = 8'd43;
                6'd3:  factory_profile_byte = 8'd13;
                6'd4:  factory_profile_byte = 8'd10;
                6'd5:  factory_profile_byte = 8'd8;
                6'd6:  factory_profile_byte = 8'd2;
                6'd7:  factory_profile_byte = 8'd60;
                6'd8:  factory_profile_byte = 8'd2;
                6'd9:  factory_profile_byte = 8'd6;
                6'd10: factory_profile_byte = 8'd7;
                6'd11: factory_profile_byte = 8'd70;
                6'd12: factory_profile_byte = 8'd50;
                6'd21: factory_profile_byte = 8'd10;
                6'd22: factory_profile_byte = 8'd17;
                6'd23: factory_profile_byte = 8'd19;
                6'd24: factory_profile_byte = 8'd150;
                6'd25: factory_profile_byte = 8'd5;
                6'd26: factory_profile_byte = 8'd1;
                6'd27: factory_profile_byte = 8'd0;
                6'd28: factory_profile_byte = 8'd8;
                6'd29: factory_profile_byte = 8'd20;
                6'd42: factory_profile_byte = 8'd126;
                6'd43: factory_profile_byte = 8'd200;
                6'd44: factory_profile_byte = 8'd15;
                6'h30: factory_profile_byte = 8'hAF; // V1 P0 N1 K0 F1 E1 C1 B1
                6'h31: factory_profile_byte = 8'h06; // W0 Q0 M1 L2
                6'h32: factory_profile_byte = 8'h14; // #CID=0 NET1 Y0 X4
                6'h33: factory_profile_byte = (fkind == 2'd0) ? 8'h51 : 8'h57; // &F0: &B0 &A1; &F1/&F2: &B1 &A3; &C1 &D2
                6'h34: factory_profile_byte = (fkind == 2'd0) ? 8'h40 :
                                              (fkind == 2'd1) ? 8'h94 : 8'h58; // &F0: &R1 &K0 &H0; &F1: &R2 &K1 &H1; &F2: &R1 &K1 &H2
                6'h35: factory_profile_byte = (fkind == 2'd2) ? 8'h22 : 8'h20; // &M4, &F2: &I2 else &I0
                6'h36: factory_profile_byte = 8'h00; // &U0 &N0
                6'h37: factory_profile_byte = 8'h04; // &Y1 &X0
                default: factory_profile_byte = 8'd0;
            endcase
        end
    endfunction

    function automatic [7:0] init_state_byte(input [9:0] addr);
        begin
            case (addr[9:6])
                4'h4: init_state_byte = factory_profile_byte(2'd1, addr[5:0]); // Active = &F1
                4'h5: init_state_byte = factory_profile_byte(2'd1, addr[5:0]); // NVRAM0 (Y0) = &F1
                4'h6: init_state_byte = factory_profile_byte(2'd2, addr[5:0]); // NVRAM1 (Y1) = &F2
                4'h7: init_state_byte = factory_profile_byte(2'd0, addr[5:0]); // Factory &F0
                4'h8: init_state_byte = factory_profile_byte(2'd1, addr[5:0]); // Factory &F1
                4'h9: init_state_byte = factory_profile_byte(2'd2, addr[5:0]); // Factory &F2
                default: init_state_byte = 8'h00;
            endcase
        end
    endfunction
    // =========================================================================
    // 4. 4 KB M10K text_rom [0:4095] & Token / BCD Response Engine
    // =========================================================================
    localparam [11:0] ROM_OK             = 12'h000;
    localparam [11:0] ROM_CONNECT        = 12'h003;
    localparam [11:0] ROM_RING           = 12'h00C;
    localparam [11:0] ROM_NO_CARRIER     = 12'h011;
    localparam [11:0] ROM_ERROR          = 12'h01C;
    localparam [11:0] ROM_NO_DIALTONE    = 12'h022;
    localparam [11:0] ROM_BUSY           = 12'h02F;
    localparam [11:0] ROM_NO_ANSWER      = 12'h034;
    localparam [11:0] ROM_W_TONE         = 12'h03E;
    localparam [11:0] ROM_W_PULSE        = 12'h044;
    localparam [11:0] ROM_W_ON_HOOK      = 12'h04A;
    localparam [11:0] ROM_W_OFF_HOOK     = 12'h053;
    localparam [11:0] ROM_W_NONE         = 12'h05C;
    localparam [11:0] ROM_W_V42BIS       = 12'h061;
    localparam [11:0] ROM_W_MNP5         = 12'h068;
    localparam [11:0] ROM_W_LAPM         = 12'h06D;
    localparam [11:0] ROM_W_DISC_DTR     = 12'h072;
    localparam [11:0] ROM_W_DISC_LOCAL   = 12'h07E;
    localparam [11:0] ROM_W_DISC_REMOTE  = 12'h08B;
    localparam [11:0] ROM_W_DISC_TIMEO   = 12'h099;
    localparam [11:0] ROM_W_DISC_ABORT   = 12'h0A1;
    localparam [11:0] ROM_W_MOD_HST      = 12'h0AB;
    localparam [11:0] ROM_W_MOD_V32B     = 12'h0AF;
    localparam [11:0] ROM_W_MOD_V34      = 12'h0B7;
    localparam [11:0] ROM_SUB_PROF       = 12'h0BC;
    localparam [11:0] ROM_INFO_I0        = 12'h183;
    localparam [11:0] ROM_INFO_I1        = 12'h188;
    localparam [11:0] ROM_INFO_I2        = 12'h18D;
    localparam [11:0] ROM_INFO_I3        = 12'h190;
    localparam [11:0] ROM_SREG_VAL       = 12'h1B5;
    localparam [11:0] ROM_BIT_VAL        = 12'h1B7;
    localparam [11:0] ROM_CID_RANGE      = 12'h1B9;
    localparam [11:0] ROM_LAST_DIAL      = 12'h1BF;
    localparam [11:0] ROM_Z_QUERY        = 12'h1D0;
    localparam [11:0] ROM_INFO_I4        = 12'h1D2;
    localparam [11:0] ROM_INFO_I5        = 12'h1F6;
    localparam [11:0] ROM_INFO_I6        = 12'h240;
    localparam [11:0] ROM_INFO_I7        = 12'h3A3;
    localparam [11:0] ROM_INFO_I9        = 12'h490;
    localparam [11:0] ROM_INFO_I11       = 12'h4AD;
    localparam [11:0] ROM_INFO_AMPV      = 12'h53F;
    localparam [11:0] ROM_HELP_BASIC     = 12'h58E;
    localparam [11:0] ROM_HELP_AMP       = 12'h836;
    localparam [11:0] ROM_HELP_SREG      = 12'hAA3;
    localparam [11:0] ROM_HELP_DIAL      = 12'hD71;

    localparam [7:0]
        TOK_END         = 8'h00,
        TOK_SPACES      = 8'h09,
        TOK_NL          = 8'h0A,
        TOK_SUB_ACT     = 8'h80,
        TOK_SUB_NV0     = 8'h81,
        TOK_SUB_NV1     = 8'h82,
        TOK_BANNER      = 8'h83,
        TOK_CONN_TAIL   = 8'h84,
        TOK_AMP_N       = 8'hAE,
        TOK_AMP_U       = 8'hAF,
        TOK_LIVE_BAUD   = 8'hB0,
        TOK_LIVE_PARITY = 8'hB1,
        TOK_LIVE_WLEN   = 8'hB2,
        TOK_DIAL_MODE   = 8'hB3,
        TOK_HOOK_STATE  = 8'hB4,
        TOK_SREG_GRID   = 8'hB5,
        TOK_LAST_DIAL   = 8'hB6,
        TOK_Z_ONE       = 8'hB7,
        TOK_PHONE_ALL   = 8'hB8,
        TOK_SREG_3D     = 8'hB9,
        TOK_BIT_1D      = 8'hBA,
        TOK_TX_CHARS    = 8'hBB,
        TOK_RX_CHARS    = 8'hBC,
        TOK_TX_BLKS     = 8'hBD,
        TOK_RX_BLKS     = 8'hBE,
        TOK_RETRAINS    = 8'hBF,
        TOK_CALL_TIME   = 8'hC0,
        TOK_EFF_SPEED   = 8'hC1,
        TOK_COMP_STR    = 8'hC2,
        TOK_PROT_STR    = 8'hC3,
        TOK_DISC_STR    = 8'hC4,
        TOK_MOD_STR     = 8'hC5;

    function automatic [7:0] hst_rom_byte(input [11:0] a);
        case (a)
            12'h000:hst_rom_byte=8'h4F; 12'h001:hst_rom_byte=8'h4B; 12'h003:hst_rom_byte=8'h43; 12'h004:hst_rom_byte=8'h4F;
            12'h005:hst_rom_byte=8'h4E; 12'h006:hst_rom_byte=8'h4E; 12'h007:hst_rom_byte=8'h45; 12'h008:hst_rom_byte=8'h43;
            12'h009:hst_rom_byte=8'h54; 12'h00A:hst_rom_byte=8'h84; 12'h00C:hst_rom_byte=8'h52; 12'h00D:hst_rom_byte=8'h49;
            12'h00E:hst_rom_byte=8'h4E; 12'h00F:hst_rom_byte=8'h47; 12'h011:hst_rom_byte=8'h4E; 12'h012:hst_rom_byte=8'h4F;
            12'h013:hst_rom_byte=8'h20; 12'h014:hst_rom_byte=8'h43; 12'h015:hst_rom_byte=8'h41; 12'h016:hst_rom_byte=8'h52;
            12'h017:hst_rom_byte=8'h52; 12'h018:hst_rom_byte=8'h49; 12'h019:hst_rom_byte=8'h45; 12'h01A:hst_rom_byte=8'h52;
            12'h01C:hst_rom_byte=8'h45; 12'h01D:hst_rom_byte=8'h52; 12'h01E:hst_rom_byte=8'h52; 12'h01F:hst_rom_byte=8'h4F;
            12'h020:hst_rom_byte=8'h52; 12'h022:hst_rom_byte=8'h4E; 12'h023:hst_rom_byte=8'h4F; 12'h024:hst_rom_byte=8'h20;
            12'h025:hst_rom_byte=8'h44; 12'h026:hst_rom_byte=8'h49; 12'h027:hst_rom_byte=8'h41; 12'h028:hst_rom_byte=8'h4C;
            12'h029:hst_rom_byte=8'h20; 12'h02A:hst_rom_byte=8'h54; 12'h02B:hst_rom_byte=8'h4F; 12'h02C:hst_rom_byte=8'h4E;
            12'h02D:hst_rom_byte=8'h45; 12'h02F:hst_rom_byte=8'h42; 12'h030:hst_rom_byte=8'h55; 12'h031:hst_rom_byte=8'h53;
            12'h032:hst_rom_byte=8'h59; 12'h034:hst_rom_byte=8'h4E; 12'h035:hst_rom_byte=8'h4F; 12'h036:hst_rom_byte=8'h20;
            12'h037:hst_rom_byte=8'h41; 12'h038:hst_rom_byte=8'h4E; 12'h039:hst_rom_byte=8'h53; 12'h03A:hst_rom_byte=8'h57;
            12'h03B:hst_rom_byte=8'h45; 12'h03C:hst_rom_byte=8'h52; 12'h03E:hst_rom_byte=8'h54; 12'h03F:hst_rom_byte=8'h4F;
            12'h040:hst_rom_byte=8'h4E; 12'h041:hst_rom_byte=8'h45; 12'h042:hst_rom_byte=8'h20; 12'h044:hst_rom_byte=8'h50;
            12'h045:hst_rom_byte=8'h55; 12'h046:hst_rom_byte=8'h4C; 12'h047:hst_rom_byte=8'h53; 12'h048:hst_rom_byte=8'h45;
            12'h04A:hst_rom_byte=8'h4F; 12'h04B:hst_rom_byte=8'h4E; 12'h04C:hst_rom_byte=8'h20; 12'h04D:hst_rom_byte=8'h48;
            12'h04E:hst_rom_byte=8'h4F; 12'h04F:hst_rom_byte=8'h4F; 12'h050:hst_rom_byte=8'h4B; 12'h051:hst_rom_byte=8'h20;
            12'h053:hst_rom_byte=8'h4F; 12'h054:hst_rom_byte=8'h46; 12'h055:hst_rom_byte=8'h46; 12'h056:hst_rom_byte=8'h20;
            12'h057:hst_rom_byte=8'h48; 12'h058:hst_rom_byte=8'h4F; 12'h059:hst_rom_byte=8'h4F; 12'h05A:hst_rom_byte=8'h4B;
            12'h05C:hst_rom_byte=8'h4E; 12'h05D:hst_rom_byte=8'h4F; 12'h05E:hst_rom_byte=8'h4E; 12'h05F:hst_rom_byte=8'h45;
            12'h061:hst_rom_byte=8'h56; 12'h062:hst_rom_byte=8'h34; 12'h063:hst_rom_byte=8'h32; 12'h064:hst_rom_byte=8'h42;
            12'h065:hst_rom_byte=8'h49; 12'h066:hst_rom_byte=8'h53; 12'h068:hst_rom_byte=8'h4D; 12'h069:hst_rom_byte=8'h4E;
            12'h06A:hst_rom_byte=8'h50; 12'h06B:hst_rom_byte=8'h35; 12'h06D:hst_rom_byte=8'h4C; 12'h06E:hst_rom_byte=8'h41;
            12'h06F:hst_rom_byte=8'h50; 12'h070:hst_rom_byte=8'h4D; 12'h072:hst_rom_byte=8'h44; 12'h073:hst_rom_byte=8'h54;
            12'h074:hst_rom_byte=8'h52; 12'h075:hst_rom_byte=8'h20; 12'h076:hst_rom_byte=8'h44; 12'h077:hst_rom_byte=8'h52;
            12'h078:hst_rom_byte=8'h4F; 12'h079:hst_rom_byte=8'h50; 12'h07A:hst_rom_byte=8'h50; 12'h07B:hst_rom_byte=8'h45;
            12'h07C:hst_rom_byte=8'h44; 12'h07E:hst_rom_byte=8'h4C; 12'h07F:hst_rom_byte=8'h4F; 12'h080:hst_rom_byte=8'h43;
            12'h081:hst_rom_byte=8'h41; 12'h082:hst_rom_byte=8'h4C; 12'h083:hst_rom_byte=8'h20; 12'h084:hst_rom_byte=8'h48;
            12'h085:hst_rom_byte=8'h41; 12'h086:hst_rom_byte=8'h4E; 12'h087:hst_rom_byte=8'h47; 12'h088:hst_rom_byte=8'h55;
            12'h089:hst_rom_byte=8'h50; 12'h08B:hst_rom_byte=8'h52; 12'h08C:hst_rom_byte=8'h45; 12'h08D:hst_rom_byte=8'h4D;
            12'h08E:hst_rom_byte=8'h4F; 12'h08F:hst_rom_byte=8'h54; 12'h090:hst_rom_byte=8'h45; 12'h091:hst_rom_byte=8'h20;
            12'h092:hst_rom_byte=8'h48; 12'h093:hst_rom_byte=8'h41; 12'h094:hst_rom_byte=8'h4E; 12'h095:hst_rom_byte=8'h47;
            12'h096:hst_rom_byte=8'h55; 12'h097:hst_rom_byte=8'h50; 12'h099:hst_rom_byte=8'h54; 12'h09A:hst_rom_byte=8'h49;
            12'h09B:hst_rom_byte=8'h4D; 12'h09C:hst_rom_byte=8'h45; 12'h09D:hst_rom_byte=8'h4F; 12'h09E:hst_rom_byte=8'h55;
            12'h09F:hst_rom_byte=8'h54; 12'h0A1:hst_rom_byte=8'h4B; 12'h0A2:hst_rom_byte=8'h45; 12'h0A3:hst_rom_byte=8'h59;
            12'h0A4:hst_rom_byte=8'h20; 12'h0A5:hst_rom_byte=8'h41; 12'h0A6:hst_rom_byte=8'h42; 12'h0A7:hst_rom_byte=8'h4F;
            12'h0A8:hst_rom_byte=8'h52; 12'h0A9:hst_rom_byte=8'h54; 12'h0AB:hst_rom_byte=8'h48; 12'h0AC:hst_rom_byte=8'h53;
            12'h0AD:hst_rom_byte=8'h54; 12'h0AF:hst_rom_byte=8'h56; 12'h0B0:hst_rom_byte=8'h2E; 12'h0B1:hst_rom_byte=8'h33;
            12'h0B2:hst_rom_byte=8'h32; 12'h0B3:hst_rom_byte=8'h62; 12'h0B4:hst_rom_byte=8'h69; 12'h0B5:hst_rom_byte=8'h73;
            12'h0B7:hst_rom_byte=8'h56; 12'h0B8:hst_rom_byte=8'h2E; 12'h0B9:hst_rom_byte=8'h33; 12'h0BA:hst_rom_byte=8'h34;
            12'h0BC:hst_rom_byte=8'h09; 12'h0BD:hst_rom_byte=8'h03; 12'h0BE:hst_rom_byte=8'h42; 12'h0BF:hst_rom_byte=8'h90;
            12'h0C0:hst_rom_byte=8'h20; 12'h0C1:hst_rom_byte=8'h20; 12'h0C2:hst_rom_byte=8'h43; 12'h0C3:hst_rom_byte=8'h91;
            12'h0C4:hst_rom_byte=8'h20; 12'h0C5:hst_rom_byte=8'h20; 12'h0C6:hst_rom_byte=8'h45; 12'h0C7:hst_rom_byte=8'h92;
            12'h0C8:hst_rom_byte=8'h20; 12'h0C9:hst_rom_byte=8'h20; 12'h0CA:hst_rom_byte=8'h46; 12'h0CB:hst_rom_byte=8'h93;
            12'h0CC:hst_rom_byte=8'h20; 12'h0CD:hst_rom_byte=8'h20; 12'h0CE:hst_rom_byte=8'h4B; 12'h0CF:hst_rom_byte=8'h94;
            12'h0D0:hst_rom_byte=8'h20; 12'h0D1:hst_rom_byte=8'h20; 12'h0D2:hst_rom_byte=8'h4C; 12'h0D3:hst_rom_byte=8'h95;
            12'h0D4:hst_rom_byte=8'h20; 12'h0D5:hst_rom_byte=8'h20; 12'h0D6:hst_rom_byte=8'h4D; 12'h0D7:hst_rom_byte=8'h96;
            12'h0D8:hst_rom_byte=8'h20; 12'h0D9:hst_rom_byte=8'h20; 12'h0DA:hst_rom_byte=8'h4E; 12'h0DB:hst_rom_byte=8'h97;
            12'h0DC:hst_rom_byte=8'h20; 12'h0DD:hst_rom_byte=8'h20; 12'h0DE:hst_rom_byte=8'h51; 12'h0DF:hst_rom_byte=8'h98;
            12'h0E0:hst_rom_byte=8'h20; 12'h0E1:hst_rom_byte=8'h20; 12'h0E2:hst_rom_byte=8'h56; 12'h0E3:hst_rom_byte=8'h99;
            12'h0E4:hst_rom_byte=8'h20; 12'h0E5:hst_rom_byte=8'h20; 12'h0E6:hst_rom_byte=8'h57; 12'h0E7:hst_rom_byte=8'h9A;
            12'h0E8:hst_rom_byte=8'h20; 12'h0E9:hst_rom_byte=8'h20; 12'h0EA:hst_rom_byte=8'h58; 12'h0EB:hst_rom_byte=8'h9B;
            12'h0EC:hst_rom_byte=8'h20; 12'h0ED:hst_rom_byte=8'h20; 12'h0EE:hst_rom_byte=8'h59; 12'h0EF:hst_rom_byte=8'h9C;
            12'h0F0:hst_rom_byte=8'h0A; 12'h0F1:hst_rom_byte=8'h09; 12'h0F2:hst_rom_byte=8'h03; 12'h0F3:hst_rom_byte=8'h42;
            12'h0F4:hst_rom_byte=8'h41; 12'h0F5:hst_rom_byte=8'h55; 12'h0F6:hst_rom_byte=8'h44; 12'h0F7:hst_rom_byte=8'h3D;
            12'h0F8:hst_rom_byte=8'hB0; 12'h0F9:hst_rom_byte=8'h20; 12'h0FA:hst_rom_byte=8'h20; 12'h0FB:hst_rom_byte=8'h50;
            12'h0FC:hst_rom_byte=8'h41; 12'h0FD:hst_rom_byte=8'h52; 12'h0FE:hst_rom_byte=8'h49; 12'h0FF:hst_rom_byte=8'h54;
            12'h100:hst_rom_byte=8'h59; 12'h101:hst_rom_byte=8'h3D; 12'h102:hst_rom_byte=8'hB1; 12'h103:hst_rom_byte=8'h20;
            12'h104:hst_rom_byte=8'h20; 12'h105:hst_rom_byte=8'h57; 12'h106:hst_rom_byte=8'h4F; 12'h107:hst_rom_byte=8'h52;
            12'h108:hst_rom_byte=8'h44; 12'h109:hst_rom_byte=8'h4C; 12'h10A:hst_rom_byte=8'h45; 12'h10B:hst_rom_byte=8'h4E;
            12'h10C:hst_rom_byte=8'h3D; 12'h10D:hst_rom_byte=8'hB2; 12'h10E:hst_rom_byte=8'h0A; 12'h10F:hst_rom_byte=8'h09;
            12'h110:hst_rom_byte=8'h03; 12'h111:hst_rom_byte=8'h44; 12'h112:hst_rom_byte=8'h49; 12'h113:hst_rom_byte=8'h41;
            12'h114:hst_rom_byte=8'h4C; 12'h115:hst_rom_byte=8'h3D; 12'h116:hst_rom_byte=8'hB3; 12'h117:hst_rom_byte=8'h20;
            12'h118:hst_rom_byte=8'h20; 12'h119:hst_rom_byte=8'hB4; 12'h11A:hst_rom_byte=8'h0A; 12'h11B:hst_rom_byte=8'h09;
            12'h11C:hst_rom_byte=8'h03; 12'h11D:hst_rom_byte=8'h26; 12'h11E:hst_rom_byte=8'h41; 12'h11F:hst_rom_byte=8'h9D;
            12'h120:hst_rom_byte=8'h20; 12'h121:hst_rom_byte=8'h20; 12'h122:hst_rom_byte=8'h26; 12'h123:hst_rom_byte=8'h42;
            12'h124:hst_rom_byte=8'h9E; 12'h125:hst_rom_byte=8'h20; 12'h126:hst_rom_byte=8'h20; 12'h127:hst_rom_byte=8'h26;
            12'h128:hst_rom_byte=8'h43; 12'h129:hst_rom_byte=8'h9F; 12'h12A:hst_rom_byte=8'h20; 12'h12B:hst_rom_byte=8'h20;
            12'h12C:hst_rom_byte=8'h26; 12'h12D:hst_rom_byte=8'h44; 12'h12E:hst_rom_byte=8'hA0; 12'h12F:hst_rom_byte=8'h20;
            12'h130:hst_rom_byte=8'h20; 12'h131:hst_rom_byte=8'h26; 12'h132:hst_rom_byte=8'h47; 12'h133:hst_rom_byte=8'hA1;
            12'h134:hst_rom_byte=8'h20; 12'h135:hst_rom_byte=8'h20; 12'h136:hst_rom_byte=8'h26; 12'h137:hst_rom_byte=8'h48;
            12'h138:hst_rom_byte=8'hA2; 12'h139:hst_rom_byte=8'h20; 12'h13A:hst_rom_byte=8'h20; 12'h13B:hst_rom_byte=8'h26;
            12'h13C:hst_rom_byte=8'h49; 12'h13D:hst_rom_byte=8'hA3; 12'h13E:hst_rom_byte=8'h20; 12'h13F:hst_rom_byte=8'h20;
            12'h140:hst_rom_byte=8'h26; 12'h141:hst_rom_byte=8'h4B; 12'h142:hst_rom_byte=8'hA4; 12'h143:hst_rom_byte=8'h20;
            12'h144:hst_rom_byte=8'h20; 12'h145:hst_rom_byte=8'h26; 12'h146:hst_rom_byte=8'h4C; 12'h147:hst_rom_byte=8'hA5;
            12'h148:hst_rom_byte=8'h20; 12'h149:hst_rom_byte=8'h20; 12'h14A:hst_rom_byte=8'h26; 12'h14B:hst_rom_byte=8'h4D;
            12'h14C:hst_rom_byte=8'hA6; 12'h14D:hst_rom_byte=8'h20; 12'h14E:hst_rom_byte=8'h20; 12'h14F:hst_rom_byte=8'h26;
            12'h150:hst_rom_byte=8'h4E; 12'h151:hst_rom_byte=8'hAE; 12'h152:hst_rom_byte=8'h0A; 12'h153:hst_rom_byte=8'h09;
            12'h154:hst_rom_byte=8'h03; 12'h155:hst_rom_byte=8'h26; 12'h156:hst_rom_byte=8'h50; 12'h157:hst_rom_byte=8'hA7;
            12'h158:hst_rom_byte=8'h20; 12'h159:hst_rom_byte=8'h20; 12'h15A:hst_rom_byte=8'h26; 12'h15B:hst_rom_byte=8'h52;
            12'h15C:hst_rom_byte=8'hA8; 12'h15D:hst_rom_byte=8'h20; 12'h15E:hst_rom_byte=8'h20; 12'h15F:hst_rom_byte=8'h26;
            12'h160:hst_rom_byte=8'h53; 12'h161:hst_rom_byte=8'hA9; 12'h162:hst_rom_byte=8'h20; 12'h163:hst_rom_byte=8'h20;
            12'h164:hst_rom_byte=8'h26; 12'h165:hst_rom_byte=8'h55; 12'h166:hst_rom_byte=8'hAF; 12'h167:hst_rom_byte=8'h20;
            12'h168:hst_rom_byte=8'h20; 12'h169:hst_rom_byte=8'h26; 12'h16A:hst_rom_byte=8'h58; 12'h16B:hst_rom_byte=8'hAA;
            12'h16C:hst_rom_byte=8'h20; 12'h16D:hst_rom_byte=8'h20; 12'h16E:hst_rom_byte=8'h26; 12'h16F:hst_rom_byte=8'h59;
            12'h170:hst_rom_byte=8'hAB; 12'h171:hst_rom_byte=8'h20; 12'h172:hst_rom_byte=8'h20; 12'h173:hst_rom_byte=8'h23;
            12'h174:hst_rom_byte=8'h43; 12'h175:hst_rom_byte=8'h49; 12'h176:hst_rom_byte=8'h44; 12'h177:hst_rom_byte=8'h3D;
            12'h178:hst_rom_byte=8'hAC; 12'h179:hst_rom_byte=8'h20; 12'h17A:hst_rom_byte=8'h20; 12'h17B:hst_rom_byte=8'h4E;
            12'h17C:hst_rom_byte=8'h45; 12'h17D:hst_rom_byte=8'h54; 12'h17E:hst_rom_byte=8'hAD; 12'h17F:hst_rom_byte=8'h0A;
            12'h180:hst_rom_byte=8'h0A; 12'h181:hst_rom_byte=8'hB5; 12'h183:hst_rom_byte=8'h31; 12'h184:hst_rom_byte=8'h34;
            12'h185:hst_rom_byte=8'h34; 12'h186:hst_rom_byte=8'h34; 12'h188:hst_rom_byte=8'h43; 12'h189:hst_rom_byte=8'h37;
            12'h18A:hst_rom_byte=8'h41; 12'h18B:hst_rom_byte=8'h39; 12'h18D:hst_rom_byte=8'h4F; 12'h18E:hst_rom_byte=8'h4B;
            12'h190:hst_rom_byte=8'h55; 12'h191:hst_rom_byte=8'h53; 12'h192:hst_rom_byte=8'h52; 12'h193:hst_rom_byte=8'h6F;
            12'h194:hst_rom_byte=8'h62; 12'h195:hst_rom_byte=8'h6F; 12'h196:hst_rom_byte=8'h74; 12'h197:hst_rom_byte=8'h69;
            12'h198:hst_rom_byte=8'h63; 12'h199:hst_rom_byte=8'h73; 12'h19A:hst_rom_byte=8'h20; 12'h19B:hst_rom_byte=8'h43;
            12'h19C:hst_rom_byte=8'h6F; 12'h19D:hst_rom_byte=8'h75; 12'h19E:hst_rom_byte=8'h72; 12'h19F:hst_rom_byte=8'h69;
            12'h1A0:hst_rom_byte=8'h65; 12'h1A1:hst_rom_byte=8'h72; 12'h1A2:hst_rom_byte=8'h20; 12'h1A3:hst_rom_byte=8'h48;
            12'h1A4:hst_rom_byte=8'h53; 12'h1A5:hst_rom_byte=8'h54; 12'h1A6:hst_rom_byte=8'h20; 12'h1A7:hst_rom_byte=8'h44;
            12'h1A8:hst_rom_byte=8'h75; 12'h1A9:hst_rom_byte=8'h61; 12'h1AA:hst_rom_byte=8'h6C; 12'h1AB:hst_rom_byte=8'h20;
            12'h1AC:hst_rom_byte=8'h53; 12'h1AD:hst_rom_byte=8'h74; 12'h1AE:hst_rom_byte=8'h61; 12'h1AF:hst_rom_byte=8'h6E;
            12'h1B0:hst_rom_byte=8'h64; 12'h1B1:hst_rom_byte=8'h61; 12'h1B2:hst_rom_byte=8'h72; 12'h1B3:hst_rom_byte=8'h64;
            12'h1B5:hst_rom_byte=8'hB9; 12'h1B7:hst_rom_byte=8'hBA; 12'h1B9:hst_rom_byte=8'h28; 12'h1BA:hst_rom_byte=8'h30;
            12'h1BB:hst_rom_byte=8'h2D; 12'h1BC:hst_rom_byte=8'h32; 12'h1BD:hst_rom_byte=8'h29; 12'h1BF:hst_rom_byte=8'h4C;
            12'h1C0:hst_rom_byte=8'h41; 12'h1C1:hst_rom_byte=8'h53; 12'h1C2:hst_rom_byte=8'h54; 12'h1C3:hst_rom_byte=8'h20;
            12'h1C4:hst_rom_byte=8'h44; 12'h1C5:hst_rom_byte=8'h49; 12'h1C6:hst_rom_byte=8'h41; 12'h1C7:hst_rom_byte=8'h4C;
            12'h1C8:hst_rom_byte=8'h45; 12'h1C9:hst_rom_byte=8'h44; 12'h1CA:hst_rom_byte=8'h20; 12'h1CB:hst_rom_byte=8'h23;
            12'h1CC:hst_rom_byte=8'h3A; 12'h1CD:hst_rom_byte=8'h20; 12'h1CE:hst_rom_byte=8'hB6; 12'h1D0:hst_rom_byte=8'hB7;
            12'h1D2:hst_rom_byte=8'h83; 12'h1D3:hst_rom_byte=8'h20; 12'h1D4:hst_rom_byte=8'h53; 12'h1D5:hst_rom_byte=8'h65;
            12'h1D6:hst_rom_byte=8'h74; 12'h1D7:hst_rom_byte=8'h74; 12'h1D8:hst_rom_byte=8'h69; 12'h1D9:hst_rom_byte=8'h6E;
            12'h1DA:hst_rom_byte=8'h67; 12'h1DB:hst_rom_byte=8'h73; 12'h1DC:hst_rom_byte=8'h2E; 12'h1DD:hst_rom_byte=8'h2E;
            12'h1DE:hst_rom_byte=8'h2E; 12'h1DF:hst_rom_byte=8'h0A; 12'h1E0:hst_rom_byte=8'h0A; 12'h1E1:hst_rom_byte=8'h80;
            12'h1E2:hst_rom_byte=8'h0A; 12'h1E3:hst_rom_byte=8'h09; 12'h1E4:hst_rom_byte=8'h03; 12'h1E5:hst_rom_byte=8'h4C;
            12'h1E6:hst_rom_byte=8'h41; 12'h1E7:hst_rom_byte=8'h53; 12'h1E8:hst_rom_byte=8'h54; 12'h1E9:hst_rom_byte=8'h20;
            12'h1EA:hst_rom_byte=8'h44; 12'h1EB:hst_rom_byte=8'h49; 12'h1EC:hst_rom_byte=8'h41; 12'h1ED:hst_rom_byte=8'h4C;
            12'h1EE:hst_rom_byte=8'h45; 12'h1EF:hst_rom_byte=8'h44; 12'h1F0:hst_rom_byte=8'h20; 12'h1F1:hst_rom_byte=8'h23;
            12'h1F2:hst_rom_byte=8'h3A; 12'h1F3:hst_rom_byte=8'h20; 12'h1F4:hst_rom_byte=8'hB6; 12'h1F6:hst_rom_byte=8'h83;
            12'h1F7:hst_rom_byte=8'h20; 12'h1F8:hst_rom_byte=8'h4E; 12'h1F9:hst_rom_byte=8'h56; 12'h1FA:hst_rom_byte=8'h52;
            12'h1FB:hst_rom_byte=8'h41; 12'h1FC:hst_rom_byte=8'h4D; 12'h1FD:hst_rom_byte=8'h20; 12'h1FE:hst_rom_byte=8'h53;
            12'h1FF:hst_rom_byte=8'h65; 12'h200:hst_rom_byte=8'h74; 12'h201:hst_rom_byte=8'h74; 12'h202:hst_rom_byte=8'h69;
            12'h203:hst_rom_byte=8'h6E; 12'h204:hst_rom_byte=8'h67; 12'h205:hst_rom_byte=8'h73; 12'h206:hst_rom_byte=8'h2E;
            12'h207:hst_rom_byte=8'h2E; 12'h208:hst_rom_byte=8'h2E; 12'h209:hst_rom_byte=8'h0A; 12'h20A:hst_rom_byte=8'h0A;
            12'h20B:hst_rom_byte=8'h54; 12'h20C:hst_rom_byte=8'h65; 12'h20D:hst_rom_byte=8'h6D; 12'h20E:hst_rom_byte=8'h70;
            12'h20F:hst_rom_byte=8'h6C; 12'h210:hst_rom_byte=8'h61; 12'h211:hst_rom_byte=8'h74; 12'h212:hst_rom_byte=8'h65;
            12'h213:hst_rom_byte=8'h20; 12'h214:hst_rom_byte=8'h59; 12'h215:hst_rom_byte=8'h30; 12'h216:hst_rom_byte=8'h3A;
            12'h217:hst_rom_byte=8'h0A; 12'h218:hst_rom_byte=8'h81; 12'h219:hst_rom_byte=8'h0A; 12'h21A:hst_rom_byte=8'h54;
            12'h21B:hst_rom_byte=8'h65; 12'h21C:hst_rom_byte=8'h6D; 12'h21D:hst_rom_byte=8'h70; 12'h21E:hst_rom_byte=8'h6C;
            12'h21F:hst_rom_byte=8'h61; 12'h220:hst_rom_byte=8'h74; 12'h221:hst_rom_byte=8'h65; 12'h222:hst_rom_byte=8'h20;
            12'h223:hst_rom_byte=8'h59; 12'h224:hst_rom_byte=8'h31; 12'h225:hst_rom_byte=8'h3A; 12'h226:hst_rom_byte=8'h0A;
            12'h227:hst_rom_byte=8'h82; 12'h228:hst_rom_byte=8'h0A; 12'h229:hst_rom_byte=8'h53; 12'h22A:hst_rom_byte=8'h54;
            12'h22B:hst_rom_byte=8'h4F; 12'h22C:hst_rom_byte=8'h52; 12'h22D:hst_rom_byte=8'h45; 12'h22E:hst_rom_byte=8'h44;
            12'h22F:hst_rom_byte=8'h20; 12'h230:hst_rom_byte=8'h50; 12'h231:hst_rom_byte=8'h48; 12'h232:hst_rom_byte=8'h4F;
            12'h233:hst_rom_byte=8'h4E; 12'h234:hst_rom_byte=8'h45; 12'h235:hst_rom_byte=8'h20; 12'h236:hst_rom_byte=8'h4E;
            12'h237:hst_rom_byte=8'h55; 12'h238:hst_rom_byte=8'h4D; 12'h239:hst_rom_byte=8'h42; 12'h23A:hst_rom_byte=8'h45;
            12'h23B:hst_rom_byte=8'h52; 12'h23C:hst_rom_byte=8'h53; 12'h23D:hst_rom_byte=8'h0A; 12'h23E:hst_rom_byte=8'hB8;
            12'h240:hst_rom_byte=8'h83; 12'h241:hst_rom_byte=8'h20; 12'h242:hst_rom_byte=8'h4C; 12'h243:hst_rom_byte=8'h69;
            12'h244:hst_rom_byte=8'h6E; 12'h245:hst_rom_byte=8'h6B; 12'h246:hst_rom_byte=8'h20; 12'h247:hst_rom_byte=8'h44;
            12'h248:hst_rom_byte=8'h69; 12'h249:hst_rom_byte=8'h61; 12'h24A:hst_rom_byte=8'h67; 12'h24B:hst_rom_byte=8'h6E;
            12'h24C:hst_rom_byte=8'h6F; 12'h24D:hst_rom_byte=8'h73; 12'h24E:hst_rom_byte=8'h74; 12'h24F:hst_rom_byte=8'h69;
            12'h250:hst_rom_byte=8'h63; 12'h251:hst_rom_byte=8'h73; 12'h252:hst_rom_byte=8'h2E; 12'h253:hst_rom_byte=8'h2E;
            12'h254:hst_rom_byte=8'h2E; 12'h255:hst_rom_byte=8'h0A; 12'h256:hst_rom_byte=8'h0A; 12'h257:hst_rom_byte=8'h43;
            12'h258:hst_rom_byte=8'h68; 12'h259:hst_rom_byte=8'h61; 12'h25A:hst_rom_byte=8'h72; 12'h25B:hst_rom_byte=8'h73;
            12'h25C:hst_rom_byte=8'h20; 12'h25D:hst_rom_byte=8'h73; 12'h25E:hst_rom_byte=8'h65; 12'h25F:hst_rom_byte=8'h6E;
            12'h260:hst_rom_byte=8'h74; 12'h261:hst_rom_byte=8'h09; 12'h262:hst_rom_byte=8'h09; 12'h263:hst_rom_byte=8'hBB;
            12'h264:hst_rom_byte=8'h09; 12'h265:hst_rom_byte=8'h06; 12'h266:hst_rom_byte=8'h43; 12'h267:hst_rom_byte=8'h68;
            12'h268:hst_rom_byte=8'h61; 12'h269:hst_rom_byte=8'h72; 12'h26A:hst_rom_byte=8'h73; 12'h26B:hst_rom_byte=8'h20;
            12'h26C:hst_rom_byte=8'h52; 12'h26D:hst_rom_byte=8'h65; 12'h26E:hst_rom_byte=8'h63; 12'h26F:hst_rom_byte=8'h65;
            12'h270:hst_rom_byte=8'h69; 12'h271:hst_rom_byte=8'h76; 12'h272:hst_rom_byte=8'h65; 12'h273:hst_rom_byte=8'h64;
            12'h274:hst_rom_byte=8'h09; 12'h275:hst_rom_byte=8'h05; 12'h276:hst_rom_byte=8'hBC; 12'h277:hst_rom_byte=8'h0A;
            12'h278:hst_rom_byte=8'h4F; 12'h279:hst_rom_byte=8'h63; 12'h27A:hst_rom_byte=8'h74; 12'h27B:hst_rom_byte=8'h65;
            12'h27C:hst_rom_byte=8'h74; 12'h27D:hst_rom_byte=8'h73; 12'h27E:hst_rom_byte=8'h20; 12'h27F:hst_rom_byte=8'h73;
            12'h280:hst_rom_byte=8'h65; 12'h281:hst_rom_byte=8'h6E; 12'h282:hst_rom_byte=8'h74; 12'h283:hst_rom_byte=8'h09;
            12'h284:hst_rom_byte=8'h08; 12'h285:hst_rom_byte=8'hBB; 12'h286:hst_rom_byte=8'h09; 12'h287:hst_rom_byte=8'h06;
            12'h288:hst_rom_byte=8'h4F; 12'h289:hst_rom_byte=8'h63; 12'h28A:hst_rom_byte=8'h74; 12'h28B:hst_rom_byte=8'h65;
            12'h28C:hst_rom_byte=8'h74; 12'h28D:hst_rom_byte=8'h73; 12'h28E:hst_rom_byte=8'h20; 12'h28F:hst_rom_byte=8'h52;
            12'h290:hst_rom_byte=8'h65; 12'h291:hst_rom_byte=8'h63; 12'h292:hst_rom_byte=8'h65; 12'h293:hst_rom_byte=8'h69;
            12'h294:hst_rom_byte=8'h76; 12'h295:hst_rom_byte=8'h65; 12'h296:hst_rom_byte=8'h64; 12'h297:hst_rom_byte=8'h09;
            12'h298:hst_rom_byte=8'h04; 12'h299:hst_rom_byte=8'hBC; 12'h29A:hst_rom_byte=8'h0A; 12'h29B:hst_rom_byte=8'h42;
            12'h29C:hst_rom_byte=8'h6C; 12'h29D:hst_rom_byte=8'h6F; 12'h29E:hst_rom_byte=8'h63; 12'h29F:hst_rom_byte=8'h6B;
            12'h2A0:hst_rom_byte=8'h73; 12'h2A1:hst_rom_byte=8'h20; 12'h2A2:hst_rom_byte=8'h73; 12'h2A3:hst_rom_byte=8'h65;
            12'h2A4:hst_rom_byte=8'h6E; 12'h2A5:hst_rom_byte=8'h74; 12'h2A6:hst_rom_byte=8'h09; 12'h2A7:hst_rom_byte=8'h08;
            12'h2A8:hst_rom_byte=8'hBD; 12'h2A9:hst_rom_byte=8'h09; 12'h2AA:hst_rom_byte=8'h06; 12'h2AB:hst_rom_byte=8'h42;
            12'h2AC:hst_rom_byte=8'h6C; 12'h2AD:hst_rom_byte=8'h6F; 12'h2AE:hst_rom_byte=8'h63; 12'h2AF:hst_rom_byte=8'h6B;
            12'h2B0:hst_rom_byte=8'h73; 12'h2B1:hst_rom_byte=8'h20; 12'h2B2:hst_rom_byte=8'h52; 12'h2B3:hst_rom_byte=8'h65;
            12'h2B4:hst_rom_byte=8'h63; 12'h2B5:hst_rom_byte=8'h65; 12'h2B6:hst_rom_byte=8'h69; 12'h2B7:hst_rom_byte=8'h76;
            12'h2B8:hst_rom_byte=8'h65; 12'h2B9:hst_rom_byte=8'h64; 12'h2BA:hst_rom_byte=8'h09; 12'h2BB:hst_rom_byte=8'h04;
            12'h2BC:hst_rom_byte=8'hBE; 12'h2BD:hst_rom_byte=8'h0A; 12'h2BE:hst_rom_byte=8'h43; 12'h2BF:hst_rom_byte=8'h68;
            12'h2C0:hst_rom_byte=8'h61; 12'h2C1:hst_rom_byte=8'h72; 12'h2C2:hst_rom_byte=8'h73; 12'h2C3:hst_rom_byte=8'h20;
            12'h2C4:hst_rom_byte=8'h6C; 12'h2C5:hst_rom_byte=8'h6F; 12'h2C6:hst_rom_byte=8'h73; 12'h2C7:hst_rom_byte=8'h74;
            12'h2C8:hst_rom_byte=8'h09; 12'h2C9:hst_rom_byte=8'h10; 12'h2CA:hst_rom_byte=8'h30; 12'h2CB:hst_rom_byte=8'h0A;
            12'h2CC:hst_rom_byte=8'h0A; 12'h2CD:hst_rom_byte=8'h52; 12'h2CE:hst_rom_byte=8'h65; 12'h2CF:hst_rom_byte=8'h74;
            12'h2D0:hst_rom_byte=8'h72; 12'h2D1:hst_rom_byte=8'h61; 12'h2D2:hst_rom_byte=8'h69; 12'h2D3:hst_rom_byte=8'h6E;
            12'h2D4:hst_rom_byte=8'h73; 12'h2D5:hst_rom_byte=8'h20; 12'h2D6:hst_rom_byte=8'h52; 12'h2D7:hst_rom_byte=8'h65;
            12'h2D8:hst_rom_byte=8'h71; 12'h2D9:hst_rom_byte=8'h75; 12'h2DA:hst_rom_byte=8'h65; 12'h2DB:hst_rom_byte=8'h73;
            12'h2DC:hst_rom_byte=8'h74; 12'h2DD:hst_rom_byte=8'h65; 12'h2DE:hst_rom_byte=8'h64; 12'h2DF:hst_rom_byte=8'h20;
            12'h2E0:hst_rom_byte=8'hBF; 12'h2E1:hst_rom_byte=8'h09; 12'h2E2:hst_rom_byte=8'h06; 12'h2E3:hst_rom_byte=8'h52;
            12'h2E4:hst_rom_byte=8'h65; 12'h2E5:hst_rom_byte=8'h74; 12'h2E6:hst_rom_byte=8'h72; 12'h2E7:hst_rom_byte=8'h61;
            12'h2E8:hst_rom_byte=8'h69; 12'h2E9:hst_rom_byte=8'h6E; 12'h2EA:hst_rom_byte=8'h73; 12'h2EB:hst_rom_byte=8'h20;
            12'h2EC:hst_rom_byte=8'h47; 12'h2ED:hst_rom_byte=8'h72; 12'h2EE:hst_rom_byte=8'h61; 12'h2EF:hst_rom_byte=8'h6E;
            12'h2F0:hst_rom_byte=8'h74; 12'h2F1:hst_rom_byte=8'h65; 12'h2F2:hst_rom_byte=8'h64; 12'h2F3:hst_rom_byte=8'h09;
            12'h2F4:hst_rom_byte=8'h03; 12'h2F5:hst_rom_byte=8'hBF; 12'h2F6:hst_rom_byte=8'h0A; 12'h2F7:hst_rom_byte=8'h4C;
            12'h2F8:hst_rom_byte=8'h69; 12'h2F9:hst_rom_byte=8'h6E; 12'h2FA:hst_rom_byte=8'h65; 12'h2FB:hst_rom_byte=8'h20;
            12'h2FC:hst_rom_byte=8'h52; 12'h2FD:hst_rom_byte=8'h65; 12'h2FE:hst_rom_byte=8'h76; 12'h2FF:hst_rom_byte=8'h65;
            12'h300:hst_rom_byte=8'h72; 12'h301:hst_rom_byte=8'h73; 12'h302:hst_rom_byte=8'h61; 12'h303:hst_rom_byte=8'h6C;
            12'h304:hst_rom_byte=8'h73; 12'h305:hst_rom_byte=8'h09; 12'h306:hst_rom_byte=8'h0C; 12'h307:hst_rom_byte=8'h30;
            12'h308:hst_rom_byte=8'h09; 12'h309:hst_rom_byte=8'h06; 12'h30A:hst_rom_byte=8'h42; 12'h30B:hst_rom_byte=8'h6C;
            12'h30C:hst_rom_byte=8'h65; 12'h30D:hst_rom_byte=8'h72; 12'h30E:hst_rom_byte=8'h73; 12'h30F:hst_rom_byte=8'h09;
            12'h310:hst_rom_byte=8'h15; 12'h311:hst_rom_byte=8'h30; 12'h312:hst_rom_byte=8'h0A; 12'h313:hst_rom_byte=8'h4C;
            12'h314:hst_rom_byte=8'h69; 12'h315:hst_rom_byte=8'h6E; 12'h316:hst_rom_byte=8'h6B; 12'h317:hst_rom_byte=8'h20;
            12'h318:hst_rom_byte=8'h54; 12'h319:hst_rom_byte=8'h69; 12'h31A:hst_rom_byte=8'h6D; 12'h31B:hst_rom_byte=8'h65;
            12'h31C:hst_rom_byte=8'h6F; 12'h31D:hst_rom_byte=8'h75; 12'h31E:hst_rom_byte=8'h74; 12'h31F:hst_rom_byte=8'h73;
            12'h320:hst_rom_byte=8'h09; 12'h321:hst_rom_byte=8'h0D; 12'h322:hst_rom_byte=8'h30; 12'h323:hst_rom_byte=8'h09;
            12'h324:hst_rom_byte=8'h06; 12'h325:hst_rom_byte=8'h4C; 12'h326:hst_rom_byte=8'h69; 12'h327:hst_rom_byte=8'h6E;
            12'h328:hst_rom_byte=8'h6B; 12'h329:hst_rom_byte=8'h20; 12'h32A:hst_rom_byte=8'h4E; 12'h32B:hst_rom_byte=8'h61;
            12'h32C:hst_rom_byte=8'h6B; 12'h32D:hst_rom_byte=8'h73; 12'h32E:hst_rom_byte=8'h09; 12'h32F:hst_rom_byte=8'h11;
            12'h330:hst_rom_byte=8'h30; 12'h331:hst_rom_byte=8'h0A; 12'h332:hst_rom_byte=8'h0A; 12'h333:hst_rom_byte=8'h44;
            12'h334:hst_rom_byte=8'h61; 12'h335:hst_rom_byte=8'h74; 12'h336:hst_rom_byte=8'h61; 12'h337:hst_rom_byte=8'h20;
            12'h338:hst_rom_byte=8'h43; 12'h339:hst_rom_byte=8'h6F; 12'h33A:hst_rom_byte=8'h6D; 12'h33B:hst_rom_byte=8'h70;
            12'h33C:hst_rom_byte=8'h72; 12'h33D:hst_rom_byte=8'h65; 12'h33E:hst_rom_byte=8'h73; 12'h33F:hst_rom_byte=8'h73;
            12'h340:hst_rom_byte=8'h69; 12'h341:hst_rom_byte=8'h6F; 12'h342:hst_rom_byte=8'h6E; 12'h343:hst_rom_byte=8'h09;
            12'h344:hst_rom_byte=8'h03; 12'h345:hst_rom_byte=8'hC2; 12'h346:hst_rom_byte=8'h0A; 12'h347:hst_rom_byte=8'h45;
            12'h348:hst_rom_byte=8'h71; 12'h349:hst_rom_byte=8'h75; 12'h34A:hst_rom_byte=8'h61; 12'h34B:hst_rom_byte=8'h6C;
            12'h34C:hst_rom_byte=8'h69; 12'h34D:hst_rom_byte=8'h7A; 12'h34E:hst_rom_byte=8'h61; 12'h34F:hst_rom_byte=8'h74;
            12'h350:hst_rom_byte=8'h69; 12'h351:hst_rom_byte=8'h6F; 12'h352:hst_rom_byte=8'h6E; 12'h353:hst_rom_byte=8'h09;
            12'h354:hst_rom_byte=8'h07; 12'h355:hst_rom_byte=8'h4C; 12'h356:hst_rom_byte=8'h6F; 12'h357:hst_rom_byte=8'h6E;
            12'h358:hst_rom_byte=8'h67; 12'h359:hst_rom_byte=8'h0A; 12'h35A:hst_rom_byte=8'h46; 12'h35B:hst_rom_byte=8'h61;
            12'h35C:hst_rom_byte=8'h6C; 12'h35D:hst_rom_byte=8'h6C; 12'h35E:hst_rom_byte=8'h62; 12'h35F:hst_rom_byte=8'h61;
            12'h360:hst_rom_byte=8'h63; 12'h361:hst_rom_byte=8'h6B; 12'h362:hst_rom_byte=8'h09; 12'h363:hst_rom_byte=8'h0B;
            12'h364:hst_rom_byte=8'h45; 12'h365:hst_rom_byte=8'h6E; 12'h366:hst_rom_byte=8'h61; 12'h367:hst_rom_byte=8'h62;
            12'h368:hst_rom_byte=8'h6C; 12'h369:hst_rom_byte=8'h65; 12'h36A:hst_rom_byte=8'h64; 12'h36B:hst_rom_byte=8'h0A;
            12'h36C:hst_rom_byte=8'h4C; 12'h36D:hst_rom_byte=8'h61; 12'h36E:hst_rom_byte=8'h73; 12'h36F:hst_rom_byte=8'h74;
            12'h370:hst_rom_byte=8'h20; 12'h371:hst_rom_byte=8'h43; 12'h372:hst_rom_byte=8'h61; 12'h373:hst_rom_byte=8'h6C;
            12'h374:hst_rom_byte=8'h6C; 12'h375:hst_rom_byte=8'h09; 12'h376:hst_rom_byte=8'h0A; 12'h377:hst_rom_byte=8'hC0;
            12'h378:hst_rom_byte=8'h0A; 12'h379:hst_rom_byte=8'h50; 12'h37A:hst_rom_byte=8'h72; 12'h37B:hst_rom_byte=8'h6F;
            12'h37C:hst_rom_byte=8'h74; 12'h37D:hst_rom_byte=8'h6F; 12'h37E:hst_rom_byte=8'h63; 12'h37F:hst_rom_byte=8'h6F;
            12'h380:hst_rom_byte=8'h6C; 12'h381:hst_rom_byte=8'h09; 12'h382:hst_rom_byte=8'h0B; 12'h383:hst_rom_byte=8'hC3;
            12'h384:hst_rom_byte=8'h0A; 12'h385:hst_rom_byte=8'h53; 12'h386:hst_rom_byte=8'h70; 12'h387:hst_rom_byte=8'h65;
            12'h388:hst_rom_byte=8'h65; 12'h389:hst_rom_byte=8'h64; 12'h38A:hst_rom_byte=8'h09; 12'h38B:hst_rom_byte=8'h0E;
            12'h38C:hst_rom_byte=8'hC1; 12'h38D:hst_rom_byte=8'h0A; 12'h38E:hst_rom_byte=8'h44; 12'h38F:hst_rom_byte=8'h69;
            12'h390:hst_rom_byte=8'h73; 12'h391:hst_rom_byte=8'h63; 12'h392:hst_rom_byte=8'h6F; 12'h393:hst_rom_byte=8'h6E;
            12'h394:hst_rom_byte=8'h6E; 12'h395:hst_rom_byte=8'h65; 12'h396:hst_rom_byte=8'h63; 12'h397:hst_rom_byte=8'h74;
            12'h398:hst_rom_byte=8'h20; 12'h399:hst_rom_byte=8'h52; 12'h39A:hst_rom_byte=8'h65; 12'h39B:hst_rom_byte=8'h61;
            12'h39C:hst_rom_byte=8'h73; 12'h39D:hst_rom_byte=8'h6F; 12'h39E:hst_rom_byte=8'h6E; 12'h39F:hst_rom_byte=8'h20;
            12'h3A0:hst_rom_byte=8'h20; 12'h3A1:hst_rom_byte=8'hC4; 12'h3A3:hst_rom_byte=8'h43; 12'h3A4:hst_rom_byte=8'h6F;
            12'h3A5:hst_rom_byte=8'h6E; 12'h3A6:hst_rom_byte=8'h66; 12'h3A7:hst_rom_byte=8'h69; 12'h3A8:hst_rom_byte=8'h67;
            12'h3A9:hst_rom_byte=8'h75; 12'h3AA:hst_rom_byte=8'h72; 12'h3AB:hst_rom_byte=8'h61; 12'h3AC:hst_rom_byte=8'h74;
            12'h3AD:hst_rom_byte=8'h69; 12'h3AE:hst_rom_byte=8'h6F; 12'h3AF:hst_rom_byte=8'h6E; 12'h3B0:hst_rom_byte=8'h20;
            12'h3B1:hst_rom_byte=8'h50; 12'h3B2:hst_rom_byte=8'h72; 12'h3B3:hst_rom_byte=8'h6F; 12'h3B4:hst_rom_byte=8'h66;
            12'h3B5:hst_rom_byte=8'h69; 12'h3B6:hst_rom_byte=8'h6C; 12'h3B7:hst_rom_byte=8'h65; 12'h3B8:hst_rom_byte=8'h2E;
            12'h3B9:hst_rom_byte=8'h2E; 12'h3BA:hst_rom_byte=8'h2E; 12'h3BB:hst_rom_byte=8'h0A; 12'h3BC:hst_rom_byte=8'h0A;
            12'h3BD:hst_rom_byte=8'h50; 12'h3BE:hst_rom_byte=8'h72; 12'h3BF:hst_rom_byte=8'h6F; 12'h3C0:hst_rom_byte=8'h64;
            12'h3C1:hst_rom_byte=8'h75; 12'h3C2:hst_rom_byte=8'h63; 12'h3C3:hst_rom_byte=8'h74; 12'h3C4:hst_rom_byte=8'h20;
            12'h3C5:hst_rom_byte=8'h74; 12'h3C6:hst_rom_byte=8'h79; 12'h3C7:hst_rom_byte=8'h70; 12'h3C8:hst_rom_byte=8'h65;
            12'h3C9:hst_rom_byte=8'h09; 12'h3CA:hst_rom_byte=8'h0B; 12'h3CB:hst_rom_byte=8'h55; 12'h3CC:hst_rom_byte=8'h53;
            12'h3CD:hst_rom_byte=8'h2F; 12'h3CE:hst_rom_byte=8'h43; 12'h3CF:hst_rom_byte=8'h61; 12'h3D0:hst_rom_byte=8'h6E;
            12'h3D1:hst_rom_byte=8'h61; 12'h3D2:hst_rom_byte=8'h64; 12'h3D3:hst_rom_byte=8'h61; 12'h3D4:hst_rom_byte=8'h20;
            12'h3D5:hst_rom_byte=8'h45; 12'h3D6:hst_rom_byte=8'h78; 12'h3D7:hst_rom_byte=8'h74; 12'h3D8:hst_rom_byte=8'h65;
            12'h3D9:hst_rom_byte=8'h72; 12'h3DA:hst_rom_byte=8'h6E; 12'h3DB:hst_rom_byte=8'h61; 12'h3DC:hst_rom_byte=8'h6C;
            12'h3DD:hst_rom_byte=8'h0A; 12'h3DE:hst_rom_byte=8'h4F; 12'h3DF:hst_rom_byte=8'h70; 12'h3E0:hst_rom_byte=8'h74;
            12'h3E1:hst_rom_byte=8'h69; 12'h3E2:hst_rom_byte=8'h6F; 12'h3E3:hst_rom_byte=8'h6E; 12'h3E4:hst_rom_byte=8'h73;
            12'h3E5:hst_rom_byte=8'h09; 12'h3E6:hst_rom_byte=8'h10; 12'h3E7:hst_rom_byte=8'h48; 12'h3E8:hst_rom_byte=8'h53;
            12'h3E9:hst_rom_byte=8'h54; 12'h3EA:hst_rom_byte=8'h2C; 12'h3EB:hst_rom_byte=8'h56; 12'h3EC:hst_rom_byte=8'h33;
            12'h3ED:hst_rom_byte=8'h32; 12'h3EE:hst_rom_byte=8'h62; 12'h3EF:hst_rom_byte=8'h69; 12'h3F0:hst_rom_byte=8'h73;
            12'h3F1:hst_rom_byte=8'h2C; 12'h3F2:hst_rom_byte=8'h56; 12'h3F3:hst_rom_byte=8'h34; 12'h3F4:hst_rom_byte=8'h32;
            12'h3F5:hst_rom_byte=8'h62; 12'h3F6:hst_rom_byte=8'h69; 12'h3F7:hst_rom_byte=8'h73; 12'h3F8:hst_rom_byte=8'h0A;
            12'h3F9:hst_rom_byte=8'h46; 12'h3FA:hst_rom_byte=8'h61; 12'h3FB:hst_rom_byte=8'h78; 12'h3FC:hst_rom_byte=8'h20;
            12'h3FD:hst_rom_byte=8'h4F; 12'h3FE:hst_rom_byte=8'h70; 12'h3FF:hst_rom_byte=8'h74; 12'h400:hst_rom_byte=8'h69;
            12'h401:hst_rom_byte=8'h6F; 12'h402:hst_rom_byte=8'h6E; 12'h403:hst_rom_byte=8'h73; 12'h404:hst_rom_byte=8'h09;
            12'h405:hst_rom_byte=8'h0C; 12'h406:hst_rom_byte=8'h43; 12'h407:hst_rom_byte=8'h6C; 12'h408:hst_rom_byte=8'h61;
            12'h409:hst_rom_byte=8'h73; 12'h40A:hst_rom_byte=8'h73; 12'h40B:hst_rom_byte=8'h20; 12'h40C:hst_rom_byte=8'h31;
            12'h40D:hst_rom_byte=8'h2F; 12'h40E:hst_rom_byte=8'h43; 12'h40F:hst_rom_byte=8'h6C; 12'h410:hst_rom_byte=8'h61;
            12'h411:hst_rom_byte=8'h73; 12'h412:hst_rom_byte=8'h73; 12'h413:hst_rom_byte=8'h20; 12'h414:hst_rom_byte=8'h32;
            12'h415:hst_rom_byte=8'h2E; 12'h416:hst_rom_byte=8'h30; 12'h417:hst_rom_byte=8'h0A; 12'h418:hst_rom_byte=8'h43;
            12'h419:hst_rom_byte=8'h6C; 12'h41A:hst_rom_byte=8'h6F; 12'h41B:hst_rom_byte=8'h63; 12'h41C:hst_rom_byte=8'h6B;
            12'h41D:hst_rom_byte=8'h20; 12'h41E:hst_rom_byte=8'h46; 12'h41F:hst_rom_byte=8'h72; 12'h420:hst_rom_byte=8'h65;
            12'h421:hst_rom_byte=8'h71; 12'h422:hst_rom_byte=8'h09; 12'h423:hst_rom_byte=8'h0D; 12'h424:hst_rom_byte=8'h32;
            12'h425:hst_rom_byte=8'h30; 12'h426:hst_rom_byte=8'h2E; 12'h427:hst_rom_byte=8'h31; 12'h428:hst_rom_byte=8'h36;
            12'h429:hst_rom_byte=8'h4D; 12'h42A:hst_rom_byte=8'h68; 12'h42B:hst_rom_byte=8'h7A; 12'h42C:hst_rom_byte=8'h0A;
            12'h42D:hst_rom_byte=8'h45; 12'h42E:hst_rom_byte=8'h70; 12'h42F:hst_rom_byte=8'h72; 12'h430:hst_rom_byte=8'h6F;
            12'h431:hst_rom_byte=8'h6D; 12'h432:hst_rom_byte=8'h09; 12'h433:hst_rom_byte=8'h12; 12'h434:hst_rom_byte=8'h32;
            12'h435:hst_rom_byte=8'h35; 12'h436:hst_rom_byte=8'h36; 12'h437:hst_rom_byte=8'h6B; 12'h438:hst_rom_byte=8'h0A;
            12'h439:hst_rom_byte=8'h52; 12'h43A:hst_rom_byte=8'h61; 12'h43B:hst_rom_byte=8'h6D; 12'h43C:hst_rom_byte=8'h09;
            12'h43D:hst_rom_byte=8'h14; 12'h43E:hst_rom_byte=8'h33; 12'h43F:hst_rom_byte=8'h32; 12'h440:hst_rom_byte=8'h6B;
            12'h441:hst_rom_byte=8'h0A; 12'h442:hst_rom_byte=8'h53; 12'h443:hst_rom_byte=8'h75; 12'h444:hst_rom_byte=8'h70;
            12'h445:hst_rom_byte=8'h65; 12'h446:hst_rom_byte=8'h72; 12'h447:hst_rom_byte=8'h76; 12'h448:hst_rom_byte=8'h69;
            12'h449:hst_rom_byte=8'h73; 12'h44A:hst_rom_byte=8'h6F; 12'h44B:hst_rom_byte=8'h72; 12'h44C:hst_rom_byte=8'h20;
            12'h44D:hst_rom_byte=8'h64; 12'h44E:hst_rom_byte=8'h61; 12'h44F:hst_rom_byte=8'h74; 12'h450:hst_rom_byte=8'h65;
            12'h451:hst_rom_byte=8'h09; 12'h452:hst_rom_byte=8'h08; 12'h453:hst_rom_byte=8'h30; 12'h454:hst_rom_byte=8'h33;
            12'h455:hst_rom_byte=8'h2F; 12'h456:hst_rom_byte=8'h31; 12'h457:hst_rom_byte=8'h38; 12'h458:hst_rom_byte=8'h2F;
            12'h459:hst_rom_byte=8'h39; 12'h45A:hst_rom_byte=8'h34; 12'h45B:hst_rom_byte=8'h0A; 12'h45C:hst_rom_byte=8'h44;
            12'h45D:hst_rom_byte=8'h53; 12'h45E:hst_rom_byte=8'h50; 12'h45F:hst_rom_byte=8'h20; 12'h460:hst_rom_byte=8'h64;
            12'h461:hst_rom_byte=8'h61; 12'h462:hst_rom_byte=8'h74; 12'h463:hst_rom_byte=8'h65; 12'h464:hst_rom_byte=8'h09;
            12'h465:hst_rom_byte=8'h0F; 12'h466:hst_rom_byte=8'h30; 12'h467:hst_rom_byte=8'h33; 12'h468:hst_rom_byte=8'h2F;
            12'h469:hst_rom_byte=8'h31; 12'h46A:hst_rom_byte=8'h38; 12'h46B:hst_rom_byte=8'h2F; 12'h46C:hst_rom_byte=8'h39;
            12'h46D:hst_rom_byte=8'h34; 12'h46E:hst_rom_byte=8'h0A; 12'h46F:hst_rom_byte=8'h53; 12'h470:hst_rom_byte=8'h75;
            12'h471:hst_rom_byte=8'h70; 12'h472:hst_rom_byte=8'h65; 12'h473:hst_rom_byte=8'h72; 12'h474:hst_rom_byte=8'h76;
            12'h475:hst_rom_byte=8'h69; 12'h476:hst_rom_byte=8'h73; 12'h477:hst_rom_byte=8'h6F; 12'h478:hst_rom_byte=8'h72;
            12'h479:hst_rom_byte=8'h20; 12'h47A:hst_rom_byte=8'h72; 12'h47B:hst_rom_byte=8'h65; 12'h47C:hst_rom_byte=8'h76;
            12'h47D:hst_rom_byte=8'h09; 12'h47E:hst_rom_byte=8'h09; 12'h47F:hst_rom_byte=8'h35; 12'h480:hst_rom_byte=8'h2E;
            12'h481:hst_rom_byte=8'h31; 12'h482:hst_rom_byte=8'h0A; 12'h483:hst_rom_byte=8'h44; 12'h484:hst_rom_byte=8'h53;
            12'h485:hst_rom_byte=8'h50; 12'h486:hst_rom_byte=8'h20; 12'h487:hst_rom_byte=8'h72; 12'h488:hst_rom_byte=8'h65;
            12'h489:hst_rom_byte=8'h76; 12'h48A:hst_rom_byte=8'h09; 12'h48B:hst_rom_byte=8'h10; 12'h48C:hst_rom_byte=8'h31;
            12'h48D:hst_rom_byte=8'h2E; 12'h48E:hst_rom_byte=8'h30; 12'h490:hst_rom_byte=8'h28; 12'h491:hst_rom_byte=8'h31;
            12'h492:hst_rom_byte=8'h2E; 12'h493:hst_rom_byte=8'h30; 12'h494:hst_rom_byte=8'h55; 12'h495:hst_rom_byte=8'h53;
            12'h496:hst_rom_byte=8'h52; 12'h497:hst_rom_byte=8'h30; 12'h498:hst_rom_byte=8'h30; 12'h499:hst_rom_byte=8'h31;
            12'h49A:hst_rom_byte=8'h31; 12'h49B:hst_rom_byte=8'h5C; 12'h49C:hst_rom_byte=8'h4D; 12'h49D:hst_rom_byte=8'h6F;
            12'h49E:hst_rom_byte=8'h64; 12'h49F:hst_rom_byte=8'h65; 12'h4A0:hst_rom_byte=8'h6D; 12'h4A1:hst_rom_byte=8'h5C;
            12'h4A2:hst_rom_byte=8'h43; 12'h4A3:hst_rom_byte=8'h4F; 12'h4A4:hst_rom_byte=8'h55; 12'h4A5:hst_rom_byte=8'h52;
            12'h4A6:hst_rom_byte=8'h48; 12'h4A7:hst_rom_byte=8'h53; 12'h4A8:hst_rom_byte=8'h54; 12'h4A9:hst_rom_byte=8'h5C;
            12'h4AA:hst_rom_byte=8'h83; 12'h4AB:hst_rom_byte=8'h29; 12'h4AD:hst_rom_byte=8'h83; 12'h4AE:hst_rom_byte=8'h20;
            12'h4AF:hst_rom_byte=8'h4D; 12'h4B0:hst_rom_byte=8'h6F; 12'h4B1:hst_rom_byte=8'h64; 12'h4B2:hst_rom_byte=8'h75;
            12'h4B3:hst_rom_byte=8'h6C; 12'h4B4:hst_rom_byte=8'h61; 12'h4B5:hst_rom_byte=8'h74; 12'h4B6:hst_rom_byte=8'h69;
            12'h4B7:hst_rom_byte=8'h6F; 12'h4B8:hst_rom_byte=8'h6E; 12'h4B9:hst_rom_byte=8'h20; 12'h4BA:hst_rom_byte=8'h44;
            12'h4BB:hst_rom_byte=8'h69; 12'h4BC:hst_rom_byte=8'h61; 12'h4BD:hst_rom_byte=8'h67; 12'h4BE:hst_rom_byte=8'h6E;
            12'h4BF:hst_rom_byte=8'h6F; 12'h4C0:hst_rom_byte=8'h73; 12'h4C1:hst_rom_byte=8'h74; 12'h4C2:hst_rom_byte=8'h69;
            12'h4C3:hst_rom_byte=8'h63; 12'h4C4:hst_rom_byte=8'h73; 12'h4C5:hst_rom_byte=8'h2E; 12'h4C6:hst_rom_byte=8'h2E;
            12'h4C7:hst_rom_byte=8'h2E; 12'h4C8:hst_rom_byte=8'h0A; 12'h4C9:hst_rom_byte=8'h0A; 12'h4CA:hst_rom_byte=8'h4D;
            12'h4CB:hst_rom_byte=8'h6F; 12'h4CC:hst_rom_byte=8'h64; 12'h4CD:hst_rom_byte=8'h75; 12'h4CE:hst_rom_byte=8'h6C;
            12'h4CF:hst_rom_byte=8'h61; 12'h4D0:hst_rom_byte=8'h74; 12'h4D1:hst_rom_byte=8'h69; 12'h4D2:hst_rom_byte=8'h6F;
            12'h4D3:hst_rom_byte=8'h6E; 12'h4D4:hst_rom_byte=8'h09; 12'h4D5:hst_rom_byte=8'h0D; 12'h4D6:hst_rom_byte=8'hC5;
            12'h4D7:hst_rom_byte=8'h0A; 12'h4D8:hst_rom_byte=8'h43; 12'h4D9:hst_rom_byte=8'h61; 12'h4DA:hst_rom_byte=8'h72;
            12'h4DB:hst_rom_byte=8'h72; 12'h4DC:hst_rom_byte=8'h69; 12'h4DD:hst_rom_byte=8'h65; 12'h4DE:hst_rom_byte=8'h72;
            12'h4DF:hst_rom_byte=8'h20; 12'h4E0:hst_rom_byte=8'h46; 12'h4E1:hst_rom_byte=8'h72; 12'h4E2:hst_rom_byte=8'h65;
            12'h4E3:hst_rom_byte=8'h71; 12'h4E4:hst_rom_byte=8'h09; 12'h4E5:hst_rom_byte=8'h05; 12'h4E6:hst_rom_byte=8'h28;
            12'h4E7:hst_rom_byte=8'h48; 12'h4E8:hst_rom_byte=8'h7A; 12'h4E9:hst_rom_byte=8'h29; 12'h4EA:hst_rom_byte=8'h20;
            12'h4EB:hst_rom_byte=8'h20; 12'h4EC:hst_rom_byte=8'h31; 12'h4ED:hst_rom_byte=8'h38; 12'h4EE:hst_rom_byte=8'h30;
            12'h4EF:hst_rom_byte=8'h30; 12'h4F0:hst_rom_byte=8'h2F; 12'h4F1:hst_rom_byte=8'h31; 12'h4F2:hst_rom_byte=8'h38;
            12'h4F3:hst_rom_byte=8'h30; 12'h4F4:hst_rom_byte=8'h30; 12'h4F5:hst_rom_byte=8'h0A; 12'h4F6:hst_rom_byte=8'h53;
            12'h4F7:hst_rom_byte=8'h79; 12'h4F8:hst_rom_byte=8'h6D; 12'h4F9:hst_rom_byte=8'h20; 12'h4FA:hst_rom_byte=8'h52;
            12'h4FB:hst_rom_byte=8'h61; 12'h4FC:hst_rom_byte=8'h74; 12'h4FD:hst_rom_byte=8'h65; 12'h4FE:hst_rom_byte=8'h09;
            12'h4FF:hst_rom_byte=8'h0F; 12'h500:hst_rom_byte=8'h32; 12'h501:hst_rom_byte=8'h34; 12'h502:hst_rom_byte=8'h30;
            12'h503:hst_rom_byte=8'h30; 12'h504:hst_rom_byte=8'h2F; 12'h505:hst_rom_byte=8'h32; 12'h506:hst_rom_byte=8'h34;
            12'h507:hst_rom_byte=8'h30; 12'h508:hst_rom_byte=8'h30; 12'h509:hst_rom_byte=8'h0A; 12'h50A:hst_rom_byte=8'h45;
            12'h50B:hst_rom_byte=8'h6E; 12'h50C:hst_rom_byte=8'h63; 12'h50D:hst_rom_byte=8'h6F; 12'h50E:hst_rom_byte=8'h64;
            12'h50F:hst_rom_byte=8'h69; 12'h510:hst_rom_byte=8'h6E; 12'h511:hst_rom_byte=8'h67; 12'h512:hst_rom_byte=8'h09;
            12'h513:hst_rom_byte=8'h0F; 12'h514:hst_rom_byte=8'h54; 12'h515:hst_rom_byte=8'h72; 12'h516:hst_rom_byte=8'h65;
            12'h517:hst_rom_byte=8'h6C; 12'h518:hst_rom_byte=8'h6C; 12'h519:hst_rom_byte=8'h69; 12'h51A:hst_rom_byte=8'h73;
            12'h51B:hst_rom_byte=8'h0A; 12'h51C:hst_rom_byte=8'h53; 12'h51D:hst_rom_byte=8'h69; 12'h51E:hst_rom_byte=8'h67;
            12'h51F:hst_rom_byte=8'h6E; 12'h520:hst_rom_byte=8'h61; 12'h521:hst_rom_byte=8'h6C; 12'h522:hst_rom_byte=8'h20;
            12'h523:hst_rom_byte=8'h51; 12'h524:hst_rom_byte=8'h75; 12'h525:hst_rom_byte=8'h61; 12'h526:hst_rom_byte=8'h6C;
            12'h527:hst_rom_byte=8'h69; 12'h528:hst_rom_byte=8'h74; 12'h529:hst_rom_byte=8'h79; 12'h52A:hst_rom_byte=8'h09;
            12'h52B:hst_rom_byte=8'h09; 12'h52C:hst_rom_byte=8'h45; 12'h52D:hst_rom_byte=8'h78; 12'h52E:hst_rom_byte=8'h63;
            12'h52F:hst_rom_byte=8'h65; 12'h530:hst_rom_byte=8'h6C; 12'h531:hst_rom_byte=8'h6C; 12'h532:hst_rom_byte=8'h65;
            12'h533:hst_rom_byte=8'h6E; 12'h534:hst_rom_byte=8'h74; 12'h535:hst_rom_byte=8'h0A; 12'h536:hst_rom_byte=8'h53;
            12'h537:hst_rom_byte=8'h70; 12'h538:hst_rom_byte=8'h65; 12'h539:hst_rom_byte=8'h65; 12'h53A:hst_rom_byte=8'h64;
            12'h53B:hst_rom_byte=8'h09; 12'h53C:hst_rom_byte=8'h12; 12'h53D:hst_rom_byte=8'hC1; 12'h53F:hst_rom_byte=8'h41;
            12'h540:hst_rom_byte=8'h43; 12'h541:hst_rom_byte=8'h54; 12'h542:hst_rom_byte=8'h49; 12'h543:hst_rom_byte=8'h56;
            12'h544:hst_rom_byte=8'h45; 12'h545:hst_rom_byte=8'h20; 12'h546:hst_rom_byte=8'h50; 12'h547:hst_rom_byte=8'h52;
            12'h548:hst_rom_byte=8'h4F; 12'h549:hst_rom_byte=8'h46; 12'h54A:hst_rom_byte=8'h49; 12'h54B:hst_rom_byte=8'h4C;
            12'h54C:hst_rom_byte=8'h45; 12'h54D:hst_rom_byte=8'h3A; 12'h54E:hst_rom_byte=8'h0A; 12'h54F:hst_rom_byte=8'h80;
            12'h550:hst_rom_byte=8'h0A; 12'h551:hst_rom_byte=8'h53; 12'h552:hst_rom_byte=8'h54; 12'h553:hst_rom_byte=8'h4F;
            12'h554:hst_rom_byte=8'h52; 12'h555:hst_rom_byte=8'h45; 12'h556:hst_rom_byte=8'h44; 12'h557:hst_rom_byte=8'h20;
            12'h558:hst_rom_byte=8'h50; 12'h559:hst_rom_byte=8'h52; 12'h55A:hst_rom_byte=8'h4F; 12'h55B:hst_rom_byte=8'h46;
            12'h55C:hst_rom_byte=8'h49; 12'h55D:hst_rom_byte=8'h4C; 12'h55E:hst_rom_byte=8'h45; 12'h55F:hst_rom_byte=8'h20;
            12'h560:hst_rom_byte=8'h30; 12'h561:hst_rom_byte=8'h3A; 12'h562:hst_rom_byte=8'h0A; 12'h563:hst_rom_byte=8'h81;
            12'h564:hst_rom_byte=8'h0A; 12'h565:hst_rom_byte=8'h53; 12'h566:hst_rom_byte=8'h54; 12'h567:hst_rom_byte=8'h4F;
            12'h568:hst_rom_byte=8'h52; 12'h569:hst_rom_byte=8'h45; 12'h56A:hst_rom_byte=8'h44; 12'h56B:hst_rom_byte=8'h20;
            12'h56C:hst_rom_byte=8'h50; 12'h56D:hst_rom_byte=8'h52; 12'h56E:hst_rom_byte=8'h4F; 12'h56F:hst_rom_byte=8'h46;
            12'h570:hst_rom_byte=8'h49; 12'h571:hst_rom_byte=8'h4C; 12'h572:hst_rom_byte=8'h45; 12'h573:hst_rom_byte=8'h20;
            12'h574:hst_rom_byte=8'h31; 12'h575:hst_rom_byte=8'h3A; 12'h576:hst_rom_byte=8'h0A; 12'h577:hst_rom_byte=8'h82;
            12'h578:hst_rom_byte=8'h0A; 12'h579:hst_rom_byte=8'h54; 12'h57A:hst_rom_byte=8'h45; 12'h57B:hst_rom_byte=8'h4C;
            12'h57C:hst_rom_byte=8'h45; 12'h57D:hst_rom_byte=8'h50; 12'h57E:hst_rom_byte=8'h48; 12'h57F:hst_rom_byte=8'h4F;
            12'h580:hst_rom_byte=8'h4E; 12'h581:hst_rom_byte=8'h45; 12'h582:hst_rom_byte=8'h20; 12'h583:hst_rom_byte=8'h4E;
            12'h584:hst_rom_byte=8'h55; 12'h585:hst_rom_byte=8'h4D; 12'h586:hst_rom_byte=8'h42; 12'h587:hst_rom_byte=8'h45;
            12'h588:hst_rom_byte=8'h52; 12'h589:hst_rom_byte=8'h53; 12'h58A:hst_rom_byte=8'h3A; 12'h58B:hst_rom_byte=8'h0A;
            12'h58C:hst_rom_byte=8'hB8; 12'h58E:hst_rom_byte=8'h48; 12'h58F:hst_rom_byte=8'h45; 12'h590:hst_rom_byte=8'h4C;
            12'h591:hst_rom_byte=8'h50; 12'h592:hst_rom_byte=8'h2C; 12'h593:hst_rom_byte=8'h20; 12'h594:hst_rom_byte=8'h20;
            12'h595:hst_rom_byte=8'h43; 12'h596:hst_rom_byte=8'h6F; 12'h597:hst_rom_byte=8'h6D; 12'h598:hst_rom_byte=8'h6D;
            12'h599:hst_rom_byte=8'h61; 12'h59A:hst_rom_byte=8'h6E; 12'h59B:hst_rom_byte=8'h64; 12'h59C:hst_rom_byte=8'h20;
            12'h59D:hst_rom_byte=8'h51; 12'h59E:hst_rom_byte=8'h75; 12'h59F:hst_rom_byte=8'h69; 12'h5A0:hst_rom_byte=8'h63;
            12'h5A1:hst_rom_byte=8'h6B; 12'h5A2:hst_rom_byte=8'h20; 12'h5A3:hst_rom_byte=8'h52; 12'h5A4:hst_rom_byte=8'h65;
            12'h5A5:hst_rom_byte=8'h66; 12'h5A6:hst_rom_byte=8'h65; 12'h5A7:hst_rom_byte=8'h72; 12'h5A8:hst_rom_byte=8'h65;
            12'h5A9:hst_rom_byte=8'h6E; 12'h5AA:hst_rom_byte=8'h63; 12'h5AB:hst_rom_byte=8'h65; 12'h5AC:hst_rom_byte=8'h20;
            12'h5AD:hst_rom_byte=8'h28; 12'h5AE:hst_rom_byte=8'h41; 12'h5AF:hst_rom_byte=8'h54; 12'h5B0:hst_rom_byte=8'h24;
            12'h5B1:hst_rom_byte=8'h29; 12'h5B2:hst_rom_byte=8'h3A; 12'h5B3:hst_rom_byte=8'h0A; 12'h5B4:hst_rom_byte=8'h0A;
            12'h5B5:hst_rom_byte=8'h41; 12'h5B6:hst_rom_byte=8'h09; 12'h5B7:hst_rom_byte=8'h06; 12'h5B8:hst_rom_byte=8'h41;
            12'h5B9:hst_rom_byte=8'h6E; 12'h5BA:hst_rom_byte=8'h73; 12'h5BB:hst_rom_byte=8'h77; 12'h5BC:hst_rom_byte=8'h65;
            12'h5BD:hst_rom_byte=8'h72; 12'h5BE:hst_rom_byte=8'h20; 12'h5BF:hst_rom_byte=8'h43; 12'h5C0:hst_rom_byte=8'h61;
            12'h5C1:hst_rom_byte=8'h6C; 12'h5C2:hst_rom_byte=8'h6C; 12'h5C3:hst_rom_byte=8'h09; 12'h5C4:hst_rom_byte=8'h0C;
            12'h5C5:hst_rom_byte=8'h41; 12'h5C6:hst_rom_byte=8'h2F; 12'h5C7:hst_rom_byte=8'h09; 12'h5C8:hst_rom_byte=8'h05;
            12'h5C9:hst_rom_byte=8'h52; 12'h5CA:hst_rom_byte=8'h65; 12'h5CB:hst_rom_byte=8'h70; 12'h5CC:hst_rom_byte=8'h65;
            12'h5CD:hst_rom_byte=8'h61; 12'h5CE:hst_rom_byte=8'h74; 12'h5CF:hst_rom_byte=8'h20; 12'h5D0:hst_rom_byte=8'h4C;
            12'h5D1:hst_rom_byte=8'h61; 12'h5D2:hst_rom_byte=8'h73; 12'h5D3:hst_rom_byte=8'h74; 12'h5D4:hst_rom_byte=8'h20;
            12'h5D5:hst_rom_byte=8'h43; 12'h5D6:hst_rom_byte=8'h6F; 12'h5D7:hst_rom_byte=8'h6D; 12'h5D8:hst_rom_byte=8'h6D;
            12'h5D9:hst_rom_byte=8'h61; 12'h5DA:hst_rom_byte=8'h6E; 12'h5DB:hst_rom_byte=8'h64; 12'h5DC:hst_rom_byte=8'h0A;
            12'h5DD:hst_rom_byte=8'h42; 12'h5DE:hst_rom_byte=8'h6E; 12'h5DF:hst_rom_byte=8'h09; 12'h5E0:hst_rom_byte=8'h05;
            12'h5E1:hst_rom_byte=8'h43; 12'h5E2:hst_rom_byte=8'h43; 12'h5E3:hst_rom_byte=8'h49; 12'h5E4:hst_rom_byte=8'h54;
            12'h5E5:hst_rom_byte=8'h54; 12'h5E6:hst_rom_byte=8'h2F; 12'h5E7:hst_rom_byte=8'h42; 12'h5E8:hst_rom_byte=8'h65;
            12'h5E9:hst_rom_byte=8'h6C; 12'h5EA:hst_rom_byte=8'h6C; 12'h5EB:hst_rom_byte=8'h20; 12'h5EC:hst_rom_byte=8'h4D;
            12'h5ED:hst_rom_byte=8'h6F; 12'h5EE:hst_rom_byte=8'h64; 12'h5EF:hst_rom_byte=8'h65; 12'h5F0:hst_rom_byte=8'h09;
            12'h5F1:hst_rom_byte=8'h08; 12'h5F2:hst_rom_byte=8'h43; 12'h5F3:hst_rom_byte=8'h6E; 12'h5F4:hst_rom_byte=8'h09;
            12'h5F5:hst_rom_byte=8'h05; 12'h5F6:hst_rom_byte=8'h54; 12'h5F7:hst_rom_byte=8'h78; 12'h5F8:hst_rom_byte=8'h20;
            12'h5F9:hst_rom_byte=8'h43; 12'h5FA:hst_rom_byte=8'h61; 12'h5FB:hst_rom_byte=8'h72; 12'h5FC:hst_rom_byte=8'h72;
            12'h5FD:hst_rom_byte=8'h69; 12'h5FE:hst_rom_byte=8'h65; 12'h5FF:hst_rom_byte=8'h72; 12'h600:hst_rom_byte=8'h20;
            12'h601:hst_rom_byte=8'h43; 12'h602:hst_rom_byte=8'h6F; 12'h603:hst_rom_byte=8'h6E; 12'h604:hst_rom_byte=8'h74;
            12'h605:hst_rom_byte=8'h72; 12'h606:hst_rom_byte=8'h6F; 12'h607:hst_rom_byte=8'h6C; 12'h608:hst_rom_byte=8'h0A;
            12'h609:hst_rom_byte=8'h44; 12'h60A:hst_rom_byte=8'h24; 12'h60B:hst_rom_byte=8'h09; 12'h60C:hst_rom_byte=8'h05;
            12'h60D:hst_rom_byte=8'h44; 12'h60E:hst_rom_byte=8'h69; 12'h60F:hst_rom_byte=8'h61; 12'h610:hst_rom_byte=8'h6C;
            12'h611:hst_rom_byte=8'h20; 12'h612:hst_rom_byte=8'h43; 12'h613:hst_rom_byte=8'h6F; 12'h614:hst_rom_byte=8'h6D;
            12'h615:hst_rom_byte=8'h6D; 12'h616:hst_rom_byte=8'h61; 12'h617:hst_rom_byte=8'h6E; 12'h618:hst_rom_byte=8'h64;
            12'h619:hst_rom_byte=8'h20; 12'h61A:hst_rom_byte=8'h48; 12'h61B:hst_rom_byte=8'h65; 12'h61C:hst_rom_byte=8'h6C;
            12'h61D:hst_rom_byte=8'h70; 12'h61E:hst_rom_byte=8'h09; 12'h61F:hst_rom_byte=8'h06; 12'h620:hst_rom_byte=8'h44;
            12'h621:hst_rom_byte=8'h6E; 12'h622:hst_rom_byte=8'h09; 12'h623:hst_rom_byte=8'h05; 12'h624:hst_rom_byte=8'h44;
            12'h625:hst_rom_byte=8'h69; 12'h626:hst_rom_byte=8'h61; 12'h627:hst_rom_byte=8'h6C; 12'h628:hst_rom_byte=8'h20;
            12'h629:hst_rom_byte=8'h4E; 12'h62A:hst_rom_byte=8'h75; 12'h62B:hst_rom_byte=8'h6D; 12'h62C:hst_rom_byte=8'h62;
            12'h62D:hst_rom_byte=8'h65; 12'h62E:hst_rom_byte=8'h72; 12'h62F:hst_rom_byte=8'h2F; 12'h630:hst_rom_byte=8'h48;
            12'h631:hst_rom_byte=8'h6F; 12'h632:hst_rom_byte=8'h73; 12'h633:hst_rom_byte=8'h74; 12'h634:hst_rom_byte=8'h0A;
            12'h635:hst_rom_byte=8'h45; 12'h636:hst_rom_byte=8'h6E; 12'h637:hst_rom_byte=8'h09; 12'h638:hst_rom_byte=8'h05;
            12'h639:hst_rom_byte=8'h43; 12'h63A:hst_rom_byte=8'h6F; 12'h63B:hst_rom_byte=8'h6D; 12'h63C:hst_rom_byte=8'h6D;
            12'h63D:hst_rom_byte=8'h61; 12'h63E:hst_rom_byte=8'h6E; 12'h63F:hst_rom_byte=8'h64; 12'h640:hst_rom_byte=8'h20;
            12'h641:hst_rom_byte=8'h45; 12'h642:hst_rom_byte=8'h63; 12'h643:hst_rom_byte=8'h68; 12'h644:hst_rom_byte=8'h6F;
            12'h645:hst_rom_byte=8'h09; 12'h646:hst_rom_byte=8'h0B; 12'h647:hst_rom_byte=8'h46; 12'h648:hst_rom_byte=8'h6E;
            12'h649:hst_rom_byte=8'h09; 12'h64A:hst_rom_byte=8'h05; 12'h64B:hst_rom_byte=8'h4F; 12'h64C:hst_rom_byte=8'h6E;
            12'h64D:hst_rom_byte=8'h6C; 12'h64E:hst_rom_byte=8'h69; 12'h64F:hst_rom_byte=8'h6E; 12'h650:hst_rom_byte=8'h65;
            12'h651:hst_rom_byte=8'h20; 12'h652:hst_rom_byte=8'h4C; 12'h653:hst_rom_byte=8'h6F; 12'h654:hst_rom_byte=8'h63;
            12'h655:hst_rom_byte=8'h61; 12'h656:hst_rom_byte=8'h6C; 12'h657:hst_rom_byte=8'h20; 12'h658:hst_rom_byte=8'h45;
            12'h659:hst_rom_byte=8'h63; 12'h65A:hst_rom_byte=8'h68; 12'h65B:hst_rom_byte=8'h6F; 12'h65C:hst_rom_byte=8'h0A;
            12'h65D:hst_rom_byte=8'h48; 12'h65E:hst_rom_byte=8'h6E; 12'h65F:hst_rom_byte=8'h09; 12'h660:hst_rom_byte=8'h05;
            12'h661:hst_rom_byte=8'h4F; 12'h662:hst_rom_byte=8'h6E; 12'h663:hst_rom_byte=8'h2F; 12'h664:hst_rom_byte=8'h4F;
            12'h665:hst_rom_byte=8'h66; 12'h666:hst_rom_byte=8'h66; 12'h667:hst_rom_byte=8'h20; 12'h668:hst_rom_byte=8'h48;
            12'h669:hst_rom_byte=8'h6F; 12'h66A:hst_rom_byte=8'h6F; 12'h66B:hst_rom_byte=8'h6B; 12'h66C:hst_rom_byte=8'h09;
            12'h66D:hst_rom_byte=8'h0C; 12'h66E:hst_rom_byte=8'h49; 12'h66F:hst_rom_byte=8'h6E; 12'h670:hst_rom_byte=8'h09;
            12'h671:hst_rom_byte=8'h05; 12'h672:hst_rom_byte=8'h49; 12'h673:hst_rom_byte=8'h6E; 12'h674:hst_rom_byte=8'h71;
            12'h675:hst_rom_byte=8'h75; 12'h676:hst_rom_byte=8'h69; 12'h677:hst_rom_byte=8'h72; 12'h678:hst_rom_byte=8'h79;
            12'h679:hst_rom_byte=8'h2F; 12'h67A:hst_rom_byte=8'h44; 12'h67B:hst_rom_byte=8'h69; 12'h67C:hst_rom_byte=8'h61;
            12'h67D:hst_rom_byte=8'h67; 12'h67E:hst_rom_byte=8'h6E; 12'h67F:hst_rom_byte=8'h6F; 12'h680:hst_rom_byte=8'h73;
            12'h681:hst_rom_byte=8'h74; 12'h682:hst_rom_byte=8'h69; 12'h683:hst_rom_byte=8'h63; 12'h684:hst_rom_byte=8'h73;
            12'h685:hst_rom_byte=8'h20; 12'h686:hst_rom_byte=8'h28; 12'h687:hst_rom_byte=8'h30; 12'h688:hst_rom_byte=8'h2D;
            12'h689:hst_rom_byte=8'h31; 12'h68A:hst_rom_byte=8'h31; 12'h68B:hst_rom_byte=8'h29; 12'h68C:hst_rom_byte=8'h0A;
            12'h68D:hst_rom_byte=8'h4B; 12'h68E:hst_rom_byte=8'h6E; 12'h68F:hst_rom_byte=8'h09; 12'h690:hst_rom_byte=8'h05;
            12'h691:hst_rom_byte=8'h4D; 12'h692:hst_rom_byte=8'h6F; 12'h693:hst_rom_byte=8'h64; 12'h694:hst_rom_byte=8'h65;
            12'h695:hst_rom_byte=8'h6D; 12'h696:hst_rom_byte=8'h20; 12'h697:hst_rom_byte=8'h43; 12'h698:hst_rom_byte=8'h6C;
            12'h699:hst_rom_byte=8'h6F; 12'h69A:hst_rom_byte=8'h63; 12'h69B:hst_rom_byte=8'h6B; 12'h69C:hst_rom_byte=8'h09;
            12'h69D:hst_rom_byte=8'h0C; 12'h69E:hst_rom_byte=8'h4C; 12'h69F:hst_rom_byte=8'h6E; 12'h6A0:hst_rom_byte=8'h09;
            12'h6A1:hst_rom_byte=8'h05; 12'h6A2:hst_rom_byte=8'h53; 12'h6A3:hst_rom_byte=8'h70; 12'h6A4:hst_rom_byte=8'h65;
            12'h6A5:hst_rom_byte=8'h61; 12'h6A6:hst_rom_byte=8'h6B; 12'h6A7:hst_rom_byte=8'h65; 12'h6A8:hst_rom_byte=8'h72;
            12'h6A9:hst_rom_byte=8'h20; 12'h6AA:hst_rom_byte=8'h56; 12'h6AB:hst_rom_byte=8'h6F; 12'h6AC:hst_rom_byte=8'h6C;
            12'h6AD:hst_rom_byte=8'h75; 12'h6AE:hst_rom_byte=8'h6D; 12'h6AF:hst_rom_byte=8'h65; 12'h6B0:hst_rom_byte=8'h20;
            12'h6B1:hst_rom_byte=8'h28; 12'h6B2:hst_rom_byte=8'h30; 12'h6B3:hst_rom_byte=8'h2D; 12'h6B4:hst_rom_byte=8'h33;
            12'h6B5:hst_rom_byte=8'h29; 12'h6B6:hst_rom_byte=8'h0A; 12'h6B7:hst_rom_byte=8'h4D; 12'h6B8:hst_rom_byte=8'h6E;
            12'h6B9:hst_rom_byte=8'h09; 12'h6BA:hst_rom_byte=8'h05; 12'h6BB:hst_rom_byte=8'h53; 12'h6BC:hst_rom_byte=8'h70;
            12'h6BD:hst_rom_byte=8'h65; 12'h6BE:hst_rom_byte=8'h61; 12'h6BF:hst_rom_byte=8'h6B; 12'h6C0:hst_rom_byte=8'h65;
            12'h6C1:hst_rom_byte=8'h72; 12'h6C2:hst_rom_byte=8'h20; 12'h6C3:hst_rom_byte=8'h43; 12'h6C4:hst_rom_byte=8'h6F;
            12'h6C5:hst_rom_byte=8'h6E; 12'h6C6:hst_rom_byte=8'h74; 12'h6C7:hst_rom_byte=8'h72; 12'h6C8:hst_rom_byte=8'h6F;
            12'h6C9:hst_rom_byte=8'h6C; 12'h6CA:hst_rom_byte=8'h20; 12'h6CB:hst_rom_byte=8'h28; 12'h6CC:hst_rom_byte=8'h30;
            12'h6CD:hst_rom_byte=8'h2D; 12'h6CE:hst_rom_byte=8'h33; 12'h6CF:hst_rom_byte=8'h29; 12'h6D0:hst_rom_byte=8'h20;
            12'h6D1:hst_rom_byte=8'h20; 12'h6D2:hst_rom_byte=8'h4E; 12'h6D3:hst_rom_byte=8'h6E; 12'h6D4:hst_rom_byte=8'h09;
            12'h6D5:hst_rom_byte=8'h05; 12'h6D6:hst_rom_byte=8'h41; 12'h6D7:hst_rom_byte=8'h75; 12'h6D8:hst_rom_byte=8'h74;
            12'h6D9:hst_rom_byte=8'h6F; 12'h6DA:hst_rom_byte=8'h6D; 12'h6DB:hst_rom_byte=8'h6F; 12'h6DC:hst_rom_byte=8'h64;
            12'h6DD:hst_rom_byte=8'h65; 12'h6DE:hst_rom_byte=8'h20; 12'h6DF:hst_rom_byte=8'h48; 12'h6E0:hst_rom_byte=8'h61;
            12'h6E1:hst_rom_byte=8'h6E; 12'h6E2:hst_rom_byte=8'h64; 12'h6E3:hst_rom_byte=8'h73; 12'h6E4:hst_rom_byte=8'h68;
            12'h6E5:hst_rom_byte=8'h61; 12'h6E6:hst_rom_byte=8'h6B; 12'h6E7:hst_rom_byte=8'h65; 12'h6E8:hst_rom_byte=8'h0A;
            12'h6E9:hst_rom_byte=8'h4E; 12'h6EA:hst_rom_byte=8'h45; 12'h6EB:hst_rom_byte=8'h54; 12'h6EC:hst_rom_byte=8'h6E;
            12'h6ED:hst_rom_byte=8'h09; 12'h6EE:hst_rom_byte=8'h03; 12'h6EF:hst_rom_byte=8'h52; 12'h6F0:hst_rom_byte=8'h46;
            12'h6F1:hst_rom_byte=8'h43; 12'h6F2:hst_rom_byte=8'h20; 12'h6F3:hst_rom_byte=8'h38; 12'h6F4:hst_rom_byte=8'h35;
            12'h6F5:hst_rom_byte=8'h34; 12'h6F6:hst_rom_byte=8'h20; 12'h6F7:hst_rom_byte=8'h54; 12'h6F8:hst_rom_byte=8'h65;
            12'h6F9:hst_rom_byte=8'h6C; 12'h6FA:hst_rom_byte=8'h6E; 12'h6FB:hst_rom_byte=8'h65; 12'h6FC:hst_rom_byte=8'h74;
            12'h6FD:hst_rom_byte=8'h20; 12'h6FE:hst_rom_byte=8'h28; 12'h6FF:hst_rom_byte=8'h30; 12'h700:hst_rom_byte=8'h2D;
            12'h701:hst_rom_byte=8'h31; 12'h702:hst_rom_byte=8'h29; 12'h703:hst_rom_byte=8'h09; 12'h704:hst_rom_byte=8'h03;
            12'h705:hst_rom_byte=8'h4F; 12'h706:hst_rom_byte=8'h6E; 12'h707:hst_rom_byte=8'h09; 12'h708:hst_rom_byte=8'h05;
            12'h709:hst_rom_byte=8'h52; 12'h70A:hst_rom_byte=8'h65; 12'h70B:hst_rom_byte=8'h74; 12'h70C:hst_rom_byte=8'h75;
            12'h70D:hst_rom_byte=8'h72; 12'h70E:hst_rom_byte=8'h6E; 12'h70F:hst_rom_byte=8'h20; 12'h710:hst_rom_byte=8'h4F;
            12'h711:hst_rom_byte=8'h6E; 12'h712:hst_rom_byte=8'h6C; 12'h713:hst_rom_byte=8'h69; 12'h714:hst_rom_byte=8'h6E;
            12'h715:hst_rom_byte=8'h65; 12'h716:hst_rom_byte=8'h20; 12'h717:hst_rom_byte=8'h28; 12'h718:hst_rom_byte=8'h30;
            12'h719:hst_rom_byte=8'h2D; 12'h71A:hst_rom_byte=8'h32; 12'h71B:hst_rom_byte=8'h29; 12'h71C:hst_rom_byte=8'h0A;
            12'h71D:hst_rom_byte=8'h50; 12'h71E:hst_rom_byte=8'h09; 12'h71F:hst_rom_byte=8'h06; 12'h720:hst_rom_byte=8'h50;
            12'h721:hst_rom_byte=8'h75; 12'h722:hst_rom_byte=8'h6C; 12'h723:hst_rom_byte=8'h73; 12'h724:hst_rom_byte=8'h65;
            12'h725:hst_rom_byte=8'h20; 12'h726:hst_rom_byte=8'h44; 12'h727:hst_rom_byte=8'h69; 12'h728:hst_rom_byte=8'h61;
            12'h729:hst_rom_byte=8'h6C; 12'h72A:hst_rom_byte=8'h09; 12'h72B:hst_rom_byte=8'h0D; 12'h72C:hst_rom_byte=8'h51;
            12'h72D:hst_rom_byte=8'h6E; 12'h72E:hst_rom_byte=8'h09; 12'h72F:hst_rom_byte=8'h05; 12'h730:hst_rom_byte=8'h52;
            12'h731:hst_rom_byte=8'h65; 12'h732:hst_rom_byte=8'h73; 12'h733:hst_rom_byte=8'h75; 12'h734:hst_rom_byte=8'h6C;
            12'h735:hst_rom_byte=8'h74; 12'h736:hst_rom_byte=8'h20; 12'h737:hst_rom_byte=8'h51; 12'h738:hst_rom_byte=8'h75;
            12'h739:hst_rom_byte=8'h69; 12'h73A:hst_rom_byte=8'h65; 12'h73B:hst_rom_byte=8'h74; 12'h73C:hst_rom_byte=8'h20;
            12'h73D:hst_rom_byte=8'h4D; 12'h73E:hst_rom_byte=8'h6F; 12'h73F:hst_rom_byte=8'h64; 12'h740:hst_rom_byte=8'h65;
            12'h741:hst_rom_byte=8'h20; 12'h742:hst_rom_byte=8'h28; 12'h743:hst_rom_byte=8'h30; 12'h744:hst_rom_byte=8'h2D;
            12'h745:hst_rom_byte=8'h32; 12'h746:hst_rom_byte=8'h29; 12'h747:hst_rom_byte=8'h0A; 12'h748:hst_rom_byte=8'h53;
            12'h749:hst_rom_byte=8'h24; 12'h74A:hst_rom_byte=8'h09; 12'h74B:hst_rom_byte=8'h05; 12'h74C:hst_rom_byte=8'h53;
            12'h74D:hst_rom_byte=8'h2D; 12'h74E:hst_rom_byte=8'h52; 12'h74F:hst_rom_byte=8'h65; 12'h750:hst_rom_byte=8'h67;
            12'h751:hst_rom_byte=8'h69; 12'h752:hst_rom_byte=8'h73; 12'h753:hst_rom_byte=8'h74; 12'h754:hst_rom_byte=8'h65;
            12'h755:hst_rom_byte=8'h72; 12'h756:hst_rom_byte=8'h20; 12'h757:hst_rom_byte=8'h48; 12'h758:hst_rom_byte=8'h65;
            12'h759:hst_rom_byte=8'h6C; 12'h75A:hst_rom_byte=8'h70; 12'h75B:hst_rom_byte=8'h09; 12'h75C:hst_rom_byte=8'h08;
            12'h75D:hst_rom_byte=8'h53; 12'h75E:hst_rom_byte=8'h72; 12'h75F:hst_rom_byte=8'h3D; 12'h760:hst_rom_byte=8'h6E;
            12'h761:hst_rom_byte=8'h09; 12'h762:hst_rom_byte=8'h03; 12'h763:hst_rom_byte=8'h53; 12'h764:hst_rom_byte=8'h65;
            12'h765:hst_rom_byte=8'h74; 12'h766:hst_rom_byte=8'h20; 12'h767:hst_rom_byte=8'h53; 12'h768:hst_rom_byte=8'h2D;
            12'h769:hst_rom_byte=8'h52; 12'h76A:hst_rom_byte=8'h65; 12'h76B:hst_rom_byte=8'h67; 12'h76C:hst_rom_byte=8'h69;
            12'h76D:hst_rom_byte=8'h73; 12'h76E:hst_rom_byte=8'h74; 12'h76F:hst_rom_byte=8'h65; 12'h770:hst_rom_byte=8'h72;
            12'h771:hst_rom_byte=8'h20; 12'h772:hst_rom_byte=8'h28; 12'h773:hst_rom_byte=8'h53; 12'h774:hst_rom_byte=8'h72;
            12'h775:hst_rom_byte=8'h2E; 12'h776:hst_rom_byte=8'h62; 12'h777:hst_rom_byte=8'h3D; 12'h778:hst_rom_byte=8'h6E;
            12'h779:hst_rom_byte=8'h29; 12'h77A:hst_rom_byte=8'h0A; 12'h77B:hst_rom_byte=8'h54; 12'h77C:hst_rom_byte=8'h09;
            12'h77D:hst_rom_byte=8'h06; 12'h77E:hst_rom_byte=8'h54; 12'h77F:hst_rom_byte=8'h6F; 12'h780:hst_rom_byte=8'h6E;
            12'h781:hst_rom_byte=8'h65; 12'h782:hst_rom_byte=8'h20; 12'h783:hst_rom_byte=8'h44; 12'h784:hst_rom_byte=8'h69;
            12'h785:hst_rom_byte=8'h61; 12'h786:hst_rom_byte=8'h6C; 12'h787:hst_rom_byte=8'h09; 12'h788:hst_rom_byte=8'h0E;
            12'h789:hst_rom_byte=8'h56; 12'h78A:hst_rom_byte=8'h6E; 12'h78B:hst_rom_byte=8'h09; 12'h78C:hst_rom_byte=8'h05;
            12'h78D:hst_rom_byte=8'h56; 12'h78E:hst_rom_byte=8'h65; 12'h78F:hst_rom_byte=8'h72; 12'h790:hst_rom_byte=8'h62;
            12'h791:hst_rom_byte=8'h61; 12'h792:hst_rom_byte=8'h6C; 12'h793:hst_rom_byte=8'h2F; 12'h794:hst_rom_byte=8'h4E;
            12'h795:hst_rom_byte=8'h75; 12'h796:hst_rom_byte=8'h6D; 12'h797:hst_rom_byte=8'h65; 12'h798:hst_rom_byte=8'h72;
            12'h799:hst_rom_byte=8'h69; 12'h79A:hst_rom_byte=8'h63; 12'h79B:hst_rom_byte=8'h20; 12'h79C:hst_rom_byte=8'h52;
            12'h79D:hst_rom_byte=8'h65; 12'h79E:hst_rom_byte=8'h73; 12'h79F:hst_rom_byte=8'h75; 12'h7A0:hst_rom_byte=8'h6C;
            12'h7A1:hst_rom_byte=8'h74; 12'h7A2:hst_rom_byte=8'h73; 12'h7A3:hst_rom_byte=8'h0A; 12'h7A4:hst_rom_byte=8'h57;
            12'h7A5:hst_rom_byte=8'h6E; 12'h7A6:hst_rom_byte=8'h09; 12'h7A7:hst_rom_byte=8'h05; 12'h7A8:hst_rom_byte=8'h43;
            12'h7A9:hst_rom_byte=8'h6F; 12'h7AA:hst_rom_byte=8'h6E; 12'h7AB:hst_rom_byte=8'h6E; 12'h7AC:hst_rom_byte=8'h65;
            12'h7AD:hst_rom_byte=8'h63; 12'h7AE:hst_rom_byte=8'h74; 12'h7AF:hst_rom_byte=8'h20; 12'h7B0:hst_rom_byte=8'h4D;
            12'h7B1:hst_rom_byte=8'h73; 12'h7B2:hst_rom_byte=8'h67; 12'h7B3:hst_rom_byte=8'h20; 12'h7B4:hst_rom_byte=8'h4D;
            12'h7B5:hst_rom_byte=8'h6F; 12'h7B6:hst_rom_byte=8'h64; 12'h7B7:hst_rom_byte=8'h65; 12'h7B8:hst_rom_byte=8'h09;
            12'h7B9:hst_rom_byte=8'h07; 12'h7BA:hst_rom_byte=8'h58; 12'h7BB:hst_rom_byte=8'h6E; 12'h7BC:hst_rom_byte=8'h09;
            12'h7BD:hst_rom_byte=8'h05; 12'h7BE:hst_rom_byte=8'h52; 12'h7BF:hst_rom_byte=8'h65; 12'h7C0:hst_rom_byte=8'h73;
            12'h7C1:hst_rom_byte=8'h75; 12'h7C2:hst_rom_byte=8'h6C; 12'h7C3:hst_rom_byte=8'h74; 12'h7C4:hst_rom_byte=8'h20;
            12'h7C5:hst_rom_byte=8'h43; 12'h7C6:hst_rom_byte=8'h6F; 12'h7C7:hst_rom_byte=8'h64; 12'h7C8:hst_rom_byte=8'h65;
            12'h7C9:hst_rom_byte=8'h20; 12'h7CA:hst_rom_byte=8'h53; 12'h7CB:hst_rom_byte=8'h65; 12'h7CC:hst_rom_byte=8'h74;
            12'h7CD:hst_rom_byte=8'h20; 12'h7CE:hst_rom_byte=8'h28; 12'h7CF:hst_rom_byte=8'h30; 12'h7D0:hst_rom_byte=8'h2D;
            12'h7D1:hst_rom_byte=8'h37; 12'h7D2:hst_rom_byte=8'h29; 12'h7D3:hst_rom_byte=8'h0A; 12'h7D4:hst_rom_byte=8'h59;
            12'h7D5:hst_rom_byte=8'h6E; 12'h7D6:hst_rom_byte=8'h09; 12'h7D7:hst_rom_byte=8'h05; 12'h7D8:hst_rom_byte=8'h50;
            12'h7D9:hst_rom_byte=8'h6F; 12'h7DA:hst_rom_byte=8'h77; 12'h7DB:hst_rom_byte=8'h65; 12'h7DC:hst_rom_byte=8'h72;
            12'h7DD:hst_rom_byte=8'h2D; 12'h7DE:hst_rom_byte=8'h4F; 12'h7DF:hst_rom_byte=8'h6E; 12'h7E0:hst_rom_byte=8'h20;
            12'h7E1:hst_rom_byte=8'h50; 12'h7E2:hst_rom_byte=8'h72; 12'h7E3:hst_rom_byte=8'h6F; 12'h7E4:hst_rom_byte=8'h66;
            12'h7E5:hst_rom_byte=8'h69; 12'h7E6:hst_rom_byte=8'h6C; 12'h7E7:hst_rom_byte=8'h65; 12'h7E8:hst_rom_byte=8'h20;
            12'h7E9:hst_rom_byte=8'h28; 12'h7EA:hst_rom_byte=8'h30; 12'h7EB:hst_rom_byte=8'h2D; 12'h7EC:hst_rom_byte=8'h31;
            12'h7ED:hst_rom_byte=8'h29; 12'h7EE:hst_rom_byte=8'h20; 12'h7EF:hst_rom_byte=8'h5A; 12'h7F0:hst_rom_byte=8'h6E;
            12'h7F1:hst_rom_byte=8'h09; 12'h7F2:hst_rom_byte=8'h05; 12'h7F3:hst_rom_byte=8'h52; 12'h7F4:hst_rom_byte=8'h65;
            12'h7F5:hst_rom_byte=8'h73; 12'h7F6:hst_rom_byte=8'h65; 12'h7F7:hst_rom_byte=8'h74; 12'h7F8:hst_rom_byte=8'h20;
            12'h7F9:hst_rom_byte=8'h50; 12'h7FA:hst_rom_byte=8'h72; 12'h7FB:hst_rom_byte=8'h6F; 12'h7FC:hst_rom_byte=8'h66;
            12'h7FD:hst_rom_byte=8'h69; 12'h7FE:hst_rom_byte=8'h6C; 12'h7FF:hst_rom_byte=8'h65; 12'h800:hst_rom_byte=8'h20;
            12'h801:hst_rom_byte=8'h28; 12'h802:hst_rom_byte=8'h30; 12'h803:hst_rom_byte=8'h2D; 12'h804:hst_rom_byte=8'h35;
            12'h805:hst_rom_byte=8'h29; 12'h806:hst_rom_byte=8'h0A; 12'h807:hst_rom_byte=8'h26; 12'h808:hst_rom_byte=8'h24;
            12'h809:hst_rom_byte=8'h09; 12'h80A:hst_rom_byte=8'h05; 12'h80B:hst_rom_byte=8'h41; 12'h80C:hst_rom_byte=8'h6D;
            12'h80D:hst_rom_byte=8'h70; 12'h80E:hst_rom_byte=8'h65; 12'h80F:hst_rom_byte=8'h72; 12'h810:hst_rom_byte=8'h73;
            12'h811:hst_rom_byte=8'h61; 12'h812:hst_rom_byte=8'h6E; 12'h813:hst_rom_byte=8'h64; 12'h814:hst_rom_byte=8'h20;
            12'h815:hst_rom_byte=8'h43; 12'h816:hst_rom_byte=8'h6D; 12'h817:hst_rom_byte=8'h64; 12'h818:hst_rom_byte=8'h20;
            12'h819:hst_rom_byte=8'h48; 12'h81A:hst_rom_byte=8'h65; 12'h81B:hst_rom_byte=8'h6C; 12'h81C:hst_rom_byte=8'h70;
            12'h81D:hst_rom_byte=8'h09; 12'h81E:hst_rom_byte=8'h05; 12'h81F:hst_rom_byte=8'h23; 12'h820:hst_rom_byte=8'h43;
            12'h821:hst_rom_byte=8'h49; 12'h822:hst_rom_byte=8'h44; 12'h823:hst_rom_byte=8'h3D; 12'h824:hst_rom_byte=8'h6E;
            12'h825:hst_rom_byte=8'h20; 12'h826:hst_rom_byte=8'h43; 12'h827:hst_rom_byte=8'h61; 12'h828:hst_rom_byte=8'h6C;
            12'h829:hst_rom_byte=8'h6C; 12'h82A:hst_rom_byte=8'h65; 12'h82B:hst_rom_byte=8'h72; 12'h82C:hst_rom_byte=8'h20;
            12'h82D:hst_rom_byte=8'h49; 12'h82E:hst_rom_byte=8'h44; 12'h82F:hst_rom_byte=8'h20; 12'h830:hst_rom_byte=8'h28;
            12'h831:hst_rom_byte=8'h30; 12'h832:hst_rom_byte=8'h2D; 12'h833:hst_rom_byte=8'h32; 12'h834:hst_rom_byte=8'h29;
            12'h836:hst_rom_byte=8'h48; 12'h837:hst_rom_byte=8'h45; 12'h838:hst_rom_byte=8'h4C; 12'h839:hst_rom_byte=8'h50;
            12'h83A:hst_rom_byte=8'h2C; 12'h83B:hst_rom_byte=8'h20; 12'h83C:hst_rom_byte=8'h20; 12'h83D:hst_rom_byte=8'h41;
            12'h83E:hst_rom_byte=8'h6D; 12'h83F:hst_rom_byte=8'h70; 12'h840:hst_rom_byte=8'h65; 12'h841:hst_rom_byte=8'h72;
            12'h842:hst_rom_byte=8'h73; 12'h843:hst_rom_byte=8'h61; 12'h844:hst_rom_byte=8'h6E; 12'h845:hst_rom_byte=8'h64;
            12'h846:hst_rom_byte=8'h20; 12'h847:hst_rom_byte=8'h43; 12'h848:hst_rom_byte=8'h6F; 12'h849:hst_rom_byte=8'h6D;
            12'h84A:hst_rom_byte=8'h6D; 12'h84B:hst_rom_byte=8'h61; 12'h84C:hst_rom_byte=8'h6E; 12'h84D:hst_rom_byte=8'h64;
            12'h84E:hst_rom_byte=8'h73; 12'h84F:hst_rom_byte=8'h20; 12'h850:hst_rom_byte=8'h28; 12'h851:hst_rom_byte=8'h41;
            12'h852:hst_rom_byte=8'h54; 12'h853:hst_rom_byte=8'h26; 12'h854:hst_rom_byte=8'h24; 12'h855:hst_rom_byte=8'h29;
            12'h856:hst_rom_byte=8'h3A; 12'h857:hst_rom_byte=8'h0A; 12'h858:hst_rom_byte=8'h0A; 12'h859:hst_rom_byte=8'h26;
            12'h85A:hst_rom_byte=8'h41; 12'h85B:hst_rom_byte=8'h6E; 12'h85C:hst_rom_byte=8'h09; 12'h85D:hst_rom_byte=8'h04;
            12'h85E:hst_rom_byte=8'h41; 12'h85F:hst_rom_byte=8'h52; 12'h860:hst_rom_byte=8'h51; 12'h861:hst_rom_byte=8'h20;
            12'h862:hst_rom_byte=8'h52; 12'h863:hst_rom_byte=8'h65; 12'h864:hst_rom_byte=8'h73; 12'h865:hst_rom_byte=8'h75;
            12'h866:hst_rom_byte=8'h6C; 12'h867:hst_rom_byte=8'h74; 12'h868:hst_rom_byte=8'h20; 12'h869:hst_rom_byte=8'h43;
            12'h86A:hst_rom_byte=8'h6F; 12'h86B:hst_rom_byte=8'h64; 12'h86C:hst_rom_byte=8'h65; 12'h86D:hst_rom_byte=8'h73;
            12'h86E:hst_rom_byte=8'h20; 12'h86F:hst_rom_byte=8'h28; 12'h870:hst_rom_byte=8'h30; 12'h871:hst_rom_byte=8'h2D;
            12'h872:hst_rom_byte=8'h33; 12'h873:hst_rom_byte=8'h29; 12'h874:hst_rom_byte=8'h20; 12'h875:hst_rom_byte=8'h26;
            12'h876:hst_rom_byte=8'h42; 12'h877:hst_rom_byte=8'h6E; 12'h878:hst_rom_byte=8'h09; 12'h879:hst_rom_byte=8'h04;
            12'h87A:hst_rom_byte=8'h44; 12'h87B:hst_rom_byte=8'h54; 12'h87C:hst_rom_byte=8'h45; 12'h87D:hst_rom_byte=8'h20;
            12'h87E:hst_rom_byte=8'h52; 12'h87F:hst_rom_byte=8'h61; 12'h880:hst_rom_byte=8'h74; 12'h881:hst_rom_byte=8'h65;
            12'h882:hst_rom_byte=8'h20; 12'h883:hst_rom_byte=8'h4C; 12'h884:hst_rom_byte=8'h6F; 12'h885:hst_rom_byte=8'h63;
            12'h886:hst_rom_byte=8'h6B; 12'h887:hst_rom_byte=8'h20; 12'h888:hst_rom_byte=8'h28; 12'h889:hst_rom_byte=8'h30;
            12'h88A:hst_rom_byte=8'h2D; 12'h88B:hst_rom_byte=8'h32; 12'h88C:hst_rom_byte=8'h29; 12'h88D:hst_rom_byte=8'h0A;
            12'h88E:hst_rom_byte=8'h26; 12'h88F:hst_rom_byte=8'h43; 12'h890:hst_rom_byte=8'h6E; 12'h891:hst_rom_byte=8'h09;
            12'h892:hst_rom_byte=8'h04; 12'h893:hst_rom_byte=8'h44; 12'h894:hst_rom_byte=8'h43; 12'h895:hst_rom_byte=8'h44;
            12'h896:hst_rom_byte=8'h20; 12'h897:hst_rom_byte=8'h43; 12'h898:hst_rom_byte=8'h6F; 12'h899:hst_rom_byte=8'h6E;
            12'h89A:hst_rom_byte=8'h74; 12'h89B:hst_rom_byte=8'h72; 12'h89C:hst_rom_byte=8'h6F; 12'h89D:hst_rom_byte=8'h6C;
            12'h89E:hst_rom_byte=8'h20; 12'h89F:hst_rom_byte=8'h28; 12'h8A0:hst_rom_byte=8'h30; 12'h8A1:hst_rom_byte=8'h2D;
            12'h8A2:hst_rom_byte=8'h31; 12'h8A3:hst_rom_byte=8'h29; 12'h8A4:hst_rom_byte=8'h09; 12'h8A5:hst_rom_byte=8'h06;
            12'h8A6:hst_rom_byte=8'h26; 12'h8A7:hst_rom_byte=8'h44; 12'h8A8:hst_rom_byte=8'h6E; 12'h8A9:hst_rom_byte=8'h09;
            12'h8AA:hst_rom_byte=8'h04; 12'h8AB:hst_rom_byte=8'h44; 12'h8AC:hst_rom_byte=8'h54; 12'h8AD:hst_rom_byte=8'h52;
            12'h8AE:hst_rom_byte=8'h20; 12'h8AF:hst_rom_byte=8'h43; 12'h8B0:hst_rom_byte=8'h6F; 12'h8B1:hst_rom_byte=8'h6E;
            12'h8B2:hst_rom_byte=8'h74; 12'h8B3:hst_rom_byte=8'h72; 12'h8B4:hst_rom_byte=8'h6F; 12'h8B5:hst_rom_byte=8'h6C;
            12'h8B6:hst_rom_byte=8'h20; 12'h8B7:hst_rom_byte=8'h28; 12'h8B8:hst_rom_byte=8'h30; 12'h8B9:hst_rom_byte=8'h2D;
            12'h8BA:hst_rom_byte=8'h33; 12'h8BB:hst_rom_byte=8'h29; 12'h8BC:hst_rom_byte=8'h0A; 12'h8BD:hst_rom_byte=8'h26;
            12'h8BE:hst_rom_byte=8'h46; 12'h8BF:hst_rom_byte=8'h6E; 12'h8C0:hst_rom_byte=8'h09; 12'h8C1:hst_rom_byte=8'h04;
            12'h8C2:hst_rom_byte=8'h4C; 12'h8C3:hst_rom_byte=8'h6F; 12'h8C4:hst_rom_byte=8'h61; 12'h8C5:hst_rom_byte=8'h64;
            12'h8C6:hst_rom_byte=8'h20; 12'h8C7:hst_rom_byte=8'h46; 12'h8C8:hst_rom_byte=8'h61; 12'h8C9:hst_rom_byte=8'h63;
            12'h8CA:hst_rom_byte=8'h74; 12'h8CB:hst_rom_byte=8'h6F; 12'h8CC:hst_rom_byte=8'h72; 12'h8CD:hst_rom_byte=8'h79;
            12'h8CE:hst_rom_byte=8'h20; 12'h8CF:hst_rom_byte=8'h28; 12'h8D0:hst_rom_byte=8'h30; 12'h8D1:hst_rom_byte=8'h2D;
            12'h8D2:hst_rom_byte=8'h32; 12'h8D3:hst_rom_byte=8'h29; 12'h8D4:hst_rom_byte=8'h09; 12'h8D5:hst_rom_byte=8'h05;
            12'h8D6:hst_rom_byte=8'h26; 12'h8D7:hst_rom_byte=8'h47; 12'h8D8:hst_rom_byte=8'h6E; 12'h8D9:hst_rom_byte=8'h09;
            12'h8DA:hst_rom_byte=8'h04; 12'h8DB:hst_rom_byte=8'h47; 12'h8DC:hst_rom_byte=8'h75; 12'h8DD:hst_rom_byte=8'h61;
            12'h8DE:hst_rom_byte=8'h72; 12'h8DF:hst_rom_byte=8'h64; 12'h8E0:hst_rom_byte=8'h20; 12'h8E1:hst_rom_byte=8'h54;
            12'h8E2:hst_rom_byte=8'h6F; 12'h8E3:hst_rom_byte=8'h6E; 12'h8E4:hst_rom_byte=8'h65; 12'h8E5:hst_rom_byte=8'h20;
            12'h8E6:hst_rom_byte=8'h28; 12'h8E7:hst_rom_byte=8'h30; 12'h8E8:hst_rom_byte=8'h2D; 12'h8E9:hst_rom_byte=8'h32;
            12'h8EA:hst_rom_byte=8'h29; 12'h8EB:hst_rom_byte=8'h0A; 12'h8EC:hst_rom_byte=8'h26; 12'h8ED:hst_rom_byte=8'h48;
            12'h8EE:hst_rom_byte=8'h6E; 12'h8EF:hst_rom_byte=8'h09; 12'h8F0:hst_rom_byte=8'h04; 12'h8F1:hst_rom_byte=8'h54;
            12'h8F2:hst_rom_byte=8'h78; 12'h8F3:hst_rom_byte=8'h20; 12'h8F4:hst_rom_byte=8'h46; 12'h8F5:hst_rom_byte=8'h6C;
            12'h8F6:hst_rom_byte=8'h6F; 12'h8F7:hst_rom_byte=8'h77; 12'h8F8:hst_rom_byte=8'h20; 12'h8F9:hst_rom_byte=8'h43;
            12'h8FA:hst_rom_byte=8'h6F; 12'h8FB:hst_rom_byte=8'h6E; 12'h8FC:hst_rom_byte=8'h74; 12'h8FD:hst_rom_byte=8'h72;
            12'h8FE:hst_rom_byte=8'h6F; 12'h8FF:hst_rom_byte=8'h6C; 12'h900:hst_rom_byte=8'h20; 12'h901:hst_rom_byte=8'h28;
            12'h902:hst_rom_byte=8'h30; 12'h903:hst_rom_byte=8'h2D; 12'h904:hst_rom_byte=8'h33; 12'h905:hst_rom_byte=8'h29;
            12'h906:hst_rom_byte=8'h20; 12'h907:hst_rom_byte=8'h20; 12'h908:hst_rom_byte=8'h26; 12'h909:hst_rom_byte=8'h49;
            12'h90A:hst_rom_byte=8'h6E; 12'h90B:hst_rom_byte=8'h09; 12'h90C:hst_rom_byte=8'h04; 12'h90D:hst_rom_byte=8'h52;
            12'h90E:hst_rom_byte=8'h78; 12'h90F:hst_rom_byte=8'h20; 12'h910:hst_rom_byte=8'h53; 12'h911:hst_rom_byte=8'h57;
            12'h912:hst_rom_byte=8'h20; 12'h913:hst_rom_byte=8'h46; 12'h914:hst_rom_byte=8'h6C; 12'h915:hst_rom_byte=8'h6F;
            12'h916:hst_rom_byte=8'h77; 12'h917:hst_rom_byte=8'h20; 12'h918:hst_rom_byte=8'h43; 12'h919:hst_rom_byte=8'h6F;
            12'h91A:hst_rom_byte=8'h6E; 12'h91B:hst_rom_byte=8'h74; 12'h91C:hst_rom_byte=8'h72; 12'h91D:hst_rom_byte=8'h6F;
            12'h91E:hst_rom_byte=8'h6C; 12'h91F:hst_rom_byte=8'h20; 12'h920:hst_rom_byte=8'h28; 12'h921:hst_rom_byte=8'h30;
            12'h922:hst_rom_byte=8'h2D; 12'h923:hst_rom_byte=8'h35; 12'h924:hst_rom_byte=8'h29; 12'h925:hst_rom_byte=8'h0A;
            12'h926:hst_rom_byte=8'h26; 12'h927:hst_rom_byte=8'h4B; 12'h928:hst_rom_byte=8'h6E; 12'h929:hst_rom_byte=8'h09;
            12'h92A:hst_rom_byte=8'h04; 12'h92B:hst_rom_byte=8'h44; 12'h92C:hst_rom_byte=8'h61; 12'h92D:hst_rom_byte=8'h74;
            12'h92E:hst_rom_byte=8'h61; 12'h92F:hst_rom_byte=8'h20; 12'h930:hst_rom_byte=8'h43; 12'h931:hst_rom_byte=8'h6F;
            12'h932:hst_rom_byte=8'h6D; 12'h933:hst_rom_byte=8'h70; 12'h934:hst_rom_byte=8'h72; 12'h935:hst_rom_byte=8'h65;
            12'h936:hst_rom_byte=8'h73; 12'h937:hst_rom_byte=8'h73; 12'h938:hst_rom_byte=8'h69; 12'h939:hst_rom_byte=8'h6F;
            12'h93A:hst_rom_byte=8'h6E; 12'h93B:hst_rom_byte=8'h20; 12'h93C:hst_rom_byte=8'h28; 12'h93D:hst_rom_byte=8'h30;
            12'h93E:hst_rom_byte=8'h2D; 12'h93F:hst_rom_byte=8'h33; 12'h940:hst_rom_byte=8'h29; 12'h941:hst_rom_byte=8'h20;
            12'h942:hst_rom_byte=8'h26; 12'h943:hst_rom_byte=8'h4C; 12'h944:hst_rom_byte=8'h6E; 12'h945:hst_rom_byte=8'h09;
            12'h946:hst_rom_byte=8'h04; 12'h947:hst_rom_byte=8'h4E; 12'h948:hst_rom_byte=8'h6F; 12'h949:hst_rom_byte=8'h72;
            12'h94A:hst_rom_byte=8'h6D; 12'h94B:hst_rom_byte=8'h61; 12'h94C:hst_rom_byte=8'h6C; 12'h94D:hst_rom_byte=8'h2F;
            12'h94E:hst_rom_byte=8'h4C; 12'h94F:hst_rom_byte=8'h65; 12'h950:hst_rom_byte=8'h61; 12'h951:hst_rom_byte=8'h73;
            12'h952:hst_rom_byte=8'h65; 12'h953:hst_rom_byte=8'h64; 12'h954:hst_rom_byte=8'h20; 12'h955:hst_rom_byte=8'h4C;
            12'h956:hst_rom_byte=8'h69; 12'h957:hst_rom_byte=8'h6E; 12'h958:hst_rom_byte=8'h65; 12'h959:hst_rom_byte=8'h20;
            12'h95A:hst_rom_byte=8'h28; 12'h95B:hst_rom_byte=8'h30; 12'h95C:hst_rom_byte=8'h2D; 12'h95D:hst_rom_byte=8'h31;
            12'h95E:hst_rom_byte=8'h29; 12'h95F:hst_rom_byte=8'h0A; 12'h960:hst_rom_byte=8'h26; 12'h961:hst_rom_byte=8'h4D;
            12'h962:hst_rom_byte=8'h6E; 12'h963:hst_rom_byte=8'h09; 12'h964:hst_rom_byte=8'h04; 12'h965:hst_rom_byte=8'h45;
            12'h966:hst_rom_byte=8'h72; 12'h967:hst_rom_byte=8'h72; 12'h968:hst_rom_byte=8'h6F; 12'h969:hst_rom_byte=8'h72;
            12'h96A:hst_rom_byte=8'h20; 12'h96B:hst_rom_byte=8'h43; 12'h96C:hst_rom_byte=8'h6F; 12'h96D:hst_rom_byte=8'h6E;
            12'h96E:hst_rom_byte=8'h74; 12'h96F:hst_rom_byte=8'h72; 12'h970:hst_rom_byte=8'h6F; 12'h971:hst_rom_byte=8'h6C;
            12'h972:hst_rom_byte=8'h20; 12'h973:hst_rom_byte=8'h28; 12'h974:hst_rom_byte=8'h30; 12'h975:hst_rom_byte=8'h2D;
            12'h976:hst_rom_byte=8'h35; 12'h977:hst_rom_byte=8'h29; 12'h978:hst_rom_byte=8'h09; 12'h979:hst_rom_byte=8'h04;
            12'h97A:hst_rom_byte=8'h26; 12'h97B:hst_rom_byte=8'h4E; 12'h97C:hst_rom_byte=8'h6E; 12'h97D:hst_rom_byte=8'h09;
            12'h97E:hst_rom_byte=8'h04; 12'h97F:hst_rom_byte=8'h4C; 12'h980:hst_rom_byte=8'h69; 12'h981:hst_rom_byte=8'h6E;
            12'h982:hst_rom_byte=8'h6B; 12'h983:hst_rom_byte=8'h20; 12'h984:hst_rom_byte=8'h52; 12'h985:hst_rom_byte=8'h61;
            12'h986:hst_rom_byte=8'h74; 12'h987:hst_rom_byte=8'h65; 12'h988:hst_rom_byte=8'h20; 12'h989:hst_rom_byte=8'h43;
            12'h98A:hst_rom_byte=8'h65; 12'h98B:hst_rom_byte=8'h69; 12'h98C:hst_rom_byte=8'h6C; 12'h98D:hst_rom_byte=8'h69;
            12'h98E:hst_rom_byte=8'h6E; 12'h98F:hst_rom_byte=8'h67; 12'h990:hst_rom_byte=8'h20; 12'h991:hst_rom_byte=8'h28;
            12'h992:hst_rom_byte=8'h30; 12'h993:hst_rom_byte=8'h2D; 12'h994:hst_rom_byte=8'h31; 12'h995:hst_rom_byte=8'h34;
            12'h996:hst_rom_byte=8'h29; 12'h997:hst_rom_byte=8'h0A; 12'h998:hst_rom_byte=8'h26; 12'h999:hst_rom_byte=8'h50;
            12'h99A:hst_rom_byte=8'h6E; 12'h99B:hst_rom_byte=8'h09; 12'h99C:hst_rom_byte=8'h04; 12'h99D:hst_rom_byte=8'h50;
            12'h99E:hst_rom_byte=8'h75; 12'h99F:hst_rom_byte=8'h6C; 12'h9A0:hst_rom_byte=8'h73; 12'h9A1:hst_rom_byte=8'h65;
            12'h9A2:hst_rom_byte=8'h20; 12'h9A3:hst_rom_byte=8'h52; 12'h9A4:hst_rom_byte=8'h61; 12'h9A5:hst_rom_byte=8'h74;
            12'h9A6:hst_rom_byte=8'h69; 12'h9A7:hst_rom_byte=8'h6F; 12'h9A8:hst_rom_byte=8'h20; 12'h9A9:hst_rom_byte=8'h28;
            12'h9AA:hst_rom_byte=8'h30; 12'h9AB:hst_rom_byte=8'h2D; 12'h9AC:hst_rom_byte=8'h31; 12'h9AD:hst_rom_byte=8'h29;
            12'h9AE:hst_rom_byte=8'h09; 12'h9AF:hst_rom_byte=8'h06; 12'h9B0:hst_rom_byte=8'h26; 12'h9B1:hst_rom_byte=8'h52;
            12'h9B2:hst_rom_byte=8'h6E; 12'h9B3:hst_rom_byte=8'h09; 12'h9B4:hst_rom_byte=8'h04; 12'h9B5:hst_rom_byte=8'h52;
            12'h9B6:hst_rom_byte=8'h54; 12'h9B7:hst_rom_byte=8'h53; 12'h9B8:hst_rom_byte=8'h2F; 12'h9B9:hst_rom_byte=8'h43;
            12'h9BA:hst_rom_byte=8'h54; 12'h9BB:hst_rom_byte=8'h53; 12'h9BC:hst_rom_byte=8'h20; 12'h9BD:hst_rom_byte=8'h43;
            12'h9BE:hst_rom_byte=8'h6F; 12'h9BF:hst_rom_byte=8'h6E; 12'h9C0:hst_rom_byte=8'h74; 12'h9C1:hst_rom_byte=8'h72;
            12'h9C2:hst_rom_byte=8'h6F; 12'h9C3:hst_rom_byte=8'h6C; 12'h9C4:hst_rom_byte=8'h20; 12'h9C5:hst_rom_byte=8'h28;
            12'h9C6:hst_rom_byte=8'h30; 12'h9C7:hst_rom_byte=8'h2D; 12'h9C8:hst_rom_byte=8'h32; 12'h9C9:hst_rom_byte=8'h29;
            12'h9CA:hst_rom_byte=8'h0A; 12'h9CB:hst_rom_byte=8'h26; 12'h9CC:hst_rom_byte=8'h53; 12'h9CD:hst_rom_byte=8'h6E;
            12'h9CE:hst_rom_byte=8'h09; 12'h9CF:hst_rom_byte=8'h04; 12'h9D0:hst_rom_byte=8'h44; 12'h9D1:hst_rom_byte=8'h53;
            12'h9D2:hst_rom_byte=8'h52; 12'h9D3:hst_rom_byte=8'h20; 12'h9D4:hst_rom_byte=8'h4F; 12'h9D5:hst_rom_byte=8'h76;
            12'h9D6:hst_rom_byte=8'h65; 12'h9D7:hst_rom_byte=8'h72; 12'h9D8:hst_rom_byte=8'h72; 12'h9D9:hst_rom_byte=8'h69;
            12'h9DA:hst_rom_byte=8'h64; 12'h9DB:hst_rom_byte=8'h65; 12'h9DC:hst_rom_byte=8'h20; 12'h9DD:hst_rom_byte=8'h28;
            12'h9DE:hst_rom_byte=8'h30; 12'h9DF:hst_rom_byte=8'h2D; 12'h9E0:hst_rom_byte=8'h31; 12'h9E1:hst_rom_byte=8'h29;
            12'h9E2:hst_rom_byte=8'h09; 12'h9E3:hst_rom_byte=8'h05; 12'h9E4:hst_rom_byte=8'h26; 12'h9E5:hst_rom_byte=8'h54;
            12'h9E6:hst_rom_byte=8'h6E; 12'h9E7:hst_rom_byte=8'h09; 12'h9E8:hst_rom_byte=8'h04; 12'h9E9:hst_rom_byte=8'h54;
            12'h9EA:hst_rom_byte=8'h65; 12'h9EB:hst_rom_byte=8'h73; 12'h9EC:hst_rom_byte=8'h74; 12'h9ED:hst_rom_byte=8'h2F;
            12'h9EE:hst_rom_byte=8'h4C; 12'h9EF:hst_rom_byte=8'h6F; 12'h9F0:hst_rom_byte=8'h6F; 12'h9F1:hst_rom_byte=8'h70;
            12'h9F2:hst_rom_byte=8'h62; 12'h9F3:hst_rom_byte=8'h61; 12'h9F4:hst_rom_byte=8'h63; 12'h9F5:hst_rom_byte=8'h6B;
            12'h9F6:hst_rom_byte=8'h20; 12'h9F7:hst_rom_byte=8'h28; 12'h9F8:hst_rom_byte=8'h30; 12'h9F9:hst_rom_byte=8'h2D;
            12'h9FA:hst_rom_byte=8'h38; 12'h9FB:hst_rom_byte=8'h29; 12'h9FC:hst_rom_byte=8'h0A; 12'h9FD:hst_rom_byte=8'h26;
            12'h9FE:hst_rom_byte=8'h55; 12'h9FF:hst_rom_byte=8'h6E; 12'hA00:hst_rom_byte=8'h09; 12'hA01:hst_rom_byte=8'h04;
            12'hA02:hst_rom_byte=8'h4C; 12'hA03:hst_rom_byte=8'h69; 12'hA04:hst_rom_byte=8'h6E; 12'hA05:hst_rom_byte=8'h6B;
            12'hA06:hst_rom_byte=8'h20; 12'hA07:hst_rom_byte=8'h52; 12'hA08:hst_rom_byte=8'h61; 12'hA09:hst_rom_byte=8'h74;
            12'hA0A:hst_rom_byte=8'h65; 12'hA0B:hst_rom_byte=8'h20; 12'hA0C:hst_rom_byte=8'h46; 12'hA0D:hst_rom_byte=8'h6C;
            12'hA0E:hst_rom_byte=8'h6F; 12'hA0F:hst_rom_byte=8'h6F; 12'hA10:hst_rom_byte=8'h72; 12'hA11:hst_rom_byte=8'h20;
            12'hA12:hst_rom_byte=8'h28; 12'hA13:hst_rom_byte=8'h30; 12'hA14:hst_rom_byte=8'h2D; 12'hA15:hst_rom_byte=8'h31;
            12'hA16:hst_rom_byte=8'h34; 12'hA17:hst_rom_byte=8'h29; 12'hA18:hst_rom_byte=8'h20; 12'hA19:hst_rom_byte=8'h26;
            12'hA1A:hst_rom_byte=8'h56; 12'hA1B:hst_rom_byte=8'h09; 12'hA1C:hst_rom_byte=8'h05; 12'hA1D:hst_rom_byte=8'h56;
            12'hA1E:hst_rom_byte=8'h69; 12'hA1F:hst_rom_byte=8'h65; 12'hA20:hst_rom_byte=8'h77; 12'hA21:hst_rom_byte=8'h20;
            12'hA22:hst_rom_byte=8'h50; 12'hA23:hst_rom_byte=8'h72; 12'hA24:hst_rom_byte=8'h6F; 12'hA25:hst_rom_byte=8'h66;
            12'hA26:hst_rom_byte=8'h69; 12'hA27:hst_rom_byte=8'h6C; 12'hA28:hst_rom_byte=8'h65; 12'hA29:hst_rom_byte=8'h73;
            12'hA2A:hst_rom_byte=8'h20; 12'hA2B:hst_rom_byte=8'h26; 12'hA2C:hst_rom_byte=8'h20; 12'hA2D:hst_rom_byte=8'h4E;
            12'hA2E:hst_rom_byte=8'h75; 12'hA2F:hst_rom_byte=8'h6D; 12'hA30:hst_rom_byte=8'h62; 12'hA31:hst_rom_byte=8'h65;
            12'hA32:hst_rom_byte=8'h72; 12'hA33:hst_rom_byte=8'h73; 12'hA34:hst_rom_byte=8'h0A; 12'hA35:hst_rom_byte=8'h26;
            12'hA36:hst_rom_byte=8'h57; 12'hA37:hst_rom_byte=8'h6E; 12'hA38:hst_rom_byte=8'h09; 12'hA39:hst_rom_byte=8'h04;
            12'hA3A:hst_rom_byte=8'h57; 12'hA3B:hst_rom_byte=8'h72; 12'hA3C:hst_rom_byte=8'h69; 12'hA3D:hst_rom_byte=8'h74;
            12'hA3E:hst_rom_byte=8'h65; 12'hA3F:hst_rom_byte=8'h20; 12'hA40:hst_rom_byte=8'h4E; 12'hA41:hst_rom_byte=8'h56;
            12'hA42:hst_rom_byte=8'h52; 12'hA43:hst_rom_byte=8'h41; 12'hA44:hst_rom_byte=8'h4D; 12'hA45:hst_rom_byte=8'h20;
            12'hA46:hst_rom_byte=8'h28; 12'hA47:hst_rom_byte=8'h30; 12'hA48:hst_rom_byte=8'h2D; 12'hA49:hst_rom_byte=8'h31;
            12'hA4A:hst_rom_byte=8'h29; 12'hA4B:hst_rom_byte=8'h09; 12'hA4C:hst_rom_byte=8'h06; 12'hA4D:hst_rom_byte=8'h26;
            12'hA4E:hst_rom_byte=8'h58; 12'hA4F:hst_rom_byte=8'h6E; 12'hA50:hst_rom_byte=8'h09; 12'hA51:hst_rom_byte=8'h04;
            12'hA52:hst_rom_byte=8'h53; 12'hA53:hst_rom_byte=8'h79; 12'hA54:hst_rom_byte=8'h6E; 12'hA55:hst_rom_byte=8'h63;
            12'hA56:hst_rom_byte=8'h20; 12'hA57:hst_rom_byte=8'h43; 12'hA58:hst_rom_byte=8'h6C; 12'hA59:hst_rom_byte=8'h6F;
            12'hA5A:hst_rom_byte=8'h63; 12'hA5B:hst_rom_byte=8'h6B; 12'hA5C:hst_rom_byte=8'h20; 12'hA5D:hst_rom_byte=8'h53;
            12'hA5E:hst_rom_byte=8'h6F; 12'hA5F:hst_rom_byte=8'h75; 12'hA60:hst_rom_byte=8'h72; 12'hA61:hst_rom_byte=8'h63;
            12'hA62:hst_rom_byte=8'h65; 12'hA63:hst_rom_byte=8'h20; 12'hA64:hst_rom_byte=8'h28; 12'hA65:hst_rom_byte=8'h30;
            12'hA66:hst_rom_byte=8'h2D; 12'hA67:hst_rom_byte=8'h32; 12'hA68:hst_rom_byte=8'h29; 12'hA69:hst_rom_byte=8'h0A;
            12'hA6A:hst_rom_byte=8'h26; 12'hA6B:hst_rom_byte=8'h59; 12'hA6C:hst_rom_byte=8'h6E; 12'hA6D:hst_rom_byte=8'h09;
            12'hA6E:hst_rom_byte=8'h04; 12'hA6F:hst_rom_byte=8'h42; 12'hA70:hst_rom_byte=8'h72; 12'hA71:hst_rom_byte=8'h65;
            12'hA72:hst_rom_byte=8'h61; 12'hA73:hst_rom_byte=8'h6B; 12'hA74:hst_rom_byte=8'h20; 12'hA75:hst_rom_byte=8'h48;
            12'hA76:hst_rom_byte=8'h61; 12'hA77:hst_rom_byte=8'h6E; 12'hA78:hst_rom_byte=8'h64; 12'hA79:hst_rom_byte=8'h6C;
            12'hA7A:hst_rom_byte=8'h69; 12'hA7B:hst_rom_byte=8'h6E; 12'hA7C:hst_rom_byte=8'h67; 12'hA7D:hst_rom_byte=8'h20;
            12'hA7E:hst_rom_byte=8'h28; 12'hA7F:hst_rom_byte=8'h30; 12'hA80:hst_rom_byte=8'h2D; 12'hA81:hst_rom_byte=8'h33;
            12'hA82:hst_rom_byte=8'h29; 12'hA83:hst_rom_byte=8'h09; 12'hA84:hst_rom_byte=8'h03; 12'hA85:hst_rom_byte=8'h26;
            12'hA86:hst_rom_byte=8'h5A; 12'hA87:hst_rom_byte=8'h6E; 12'hA88:hst_rom_byte=8'h3D; 12'hA89:hst_rom_byte=8'h73;
            12'hA8A:hst_rom_byte=8'h20; 12'hA8B:hst_rom_byte=8'h20; 12'hA8C:hst_rom_byte=8'h53; 12'hA8D:hst_rom_byte=8'h74;
            12'hA8E:hst_rom_byte=8'h6F; 12'hA8F:hst_rom_byte=8'h72; 12'hA90:hst_rom_byte=8'h65; 12'hA91:hst_rom_byte=8'h20;
            12'hA92:hst_rom_byte=8'h50; 12'hA93:hst_rom_byte=8'h68; 12'hA94:hst_rom_byte=8'h6F; 12'hA95:hst_rom_byte=8'h6E;
            12'hA96:hst_rom_byte=8'h65; 12'hA97:hst_rom_byte=8'h2F; 12'hA98:hst_rom_byte=8'h48; 12'hA99:hst_rom_byte=8'h6F;
            12'hA9A:hst_rom_byte=8'h73; 12'hA9B:hst_rom_byte=8'h74; 12'hA9C:hst_rom_byte=8'h20; 12'hA9D:hst_rom_byte=8'h28;
            12'hA9E:hst_rom_byte=8'h30; 12'hA9F:hst_rom_byte=8'h2D; 12'hAA0:hst_rom_byte=8'h33; 12'hAA1:hst_rom_byte=8'h29;
            12'hAA3:hst_rom_byte=8'h48; 12'hAA4:hst_rom_byte=8'h45; 12'hAA5:hst_rom_byte=8'h4C; 12'hAA6:hst_rom_byte=8'h50;
            12'hAA7:hst_rom_byte=8'h2C; 12'hAA8:hst_rom_byte=8'h20; 12'hAA9:hst_rom_byte=8'h20; 12'hAAA:hst_rom_byte=8'h53;
            12'hAAB:hst_rom_byte=8'h2D; 12'hAAC:hst_rom_byte=8'h52; 12'hAAD:hst_rom_byte=8'h65; 12'hAAE:hst_rom_byte=8'h67;
            12'hAAF:hst_rom_byte=8'h69; 12'hAB0:hst_rom_byte=8'h73; 12'hAB1:hst_rom_byte=8'h74; 12'hAB2:hst_rom_byte=8'h65;
            12'hAB3:hst_rom_byte=8'h72; 12'hAB4:hst_rom_byte=8'h20; 12'hAB5:hst_rom_byte=8'h46; 12'hAB6:hst_rom_byte=8'h75;
            12'hAB7:hst_rom_byte=8'h6E; 12'hAB8:hst_rom_byte=8'h63; 12'hAB9:hst_rom_byte=8'h74; 12'hABA:hst_rom_byte=8'h69;
            12'hABB:hst_rom_byte=8'h6F; 12'hABC:hst_rom_byte=8'h6E; 12'hABD:hst_rom_byte=8'h73; 12'hABE:hst_rom_byte=8'h20;
            12'hABF:hst_rom_byte=8'h28; 12'hAC0:hst_rom_byte=8'h41; 12'hAC1:hst_rom_byte=8'h54; 12'hAC2:hst_rom_byte=8'h53;
            12'hAC3:hst_rom_byte=8'h24; 12'hAC4:hst_rom_byte=8'h29; 12'hAC5:hst_rom_byte=8'h3A; 12'hAC6:hst_rom_byte=8'h0A;
            12'hAC7:hst_rom_byte=8'h0A; 12'hAC8:hst_rom_byte=8'h53; 12'hAC9:hst_rom_byte=8'h30; 12'hACA:hst_rom_byte=8'h30;
            12'hACB:hst_rom_byte=8'h20; 12'hACC:hst_rom_byte=8'h20; 12'hACD:hst_rom_byte=8'h41; 12'hACE:hst_rom_byte=8'h75;
            12'hACF:hst_rom_byte=8'h74; 12'hAD0:hst_rom_byte=8'h6F; 12'hAD1:hst_rom_byte=8'h2D; 12'hAD2:hst_rom_byte=8'h41;
            12'hAD3:hst_rom_byte=8'h6E; 12'hAD4:hst_rom_byte=8'h73; 12'hAD5:hst_rom_byte=8'h77; 12'hAD6:hst_rom_byte=8'h65;
            12'hAD7:hst_rom_byte=8'h72; 12'hAD8:hst_rom_byte=8'h20; 12'hAD9:hst_rom_byte=8'h52; 12'hADA:hst_rom_byte=8'h69;
            12'hADB:hst_rom_byte=8'h6E; 12'hADC:hst_rom_byte=8'h67; 12'hADD:hst_rom_byte=8'h73; 12'hADE:hst_rom_byte=8'h09;
            12'hADF:hst_rom_byte=8'h08; 12'hAE0:hst_rom_byte=8'h53; 12'hAE1:hst_rom_byte=8'h30; 12'hAE2:hst_rom_byte=8'h31;
            12'hAE3:hst_rom_byte=8'h20; 12'hAE4:hst_rom_byte=8'h20; 12'hAE5:hst_rom_byte=8'h49; 12'hAE6:hst_rom_byte=8'h6E;
            12'hAE7:hst_rom_byte=8'h63; 12'hAE8:hst_rom_byte=8'h6F; 12'hAE9:hst_rom_byte=8'h6D; 12'hAEA:hst_rom_byte=8'h69;
            12'hAEB:hst_rom_byte=8'h6E; 12'hAEC:hst_rom_byte=8'h67; 12'hAED:hst_rom_byte=8'h20; 12'hAEE:hst_rom_byte=8'h52;
            12'hAEF:hst_rom_byte=8'h69; 12'hAF0:hst_rom_byte=8'h6E; 12'hAF1:hst_rom_byte=8'h67; 12'hAF2:hst_rom_byte=8'h20;
            12'hAF3:hst_rom_byte=8'h43; 12'hAF4:hst_rom_byte=8'h6F; 12'hAF5:hst_rom_byte=8'h75; 12'hAF6:hst_rom_byte=8'h6E;
            12'hAF7:hst_rom_byte=8'h74; 12'hAF8:hst_rom_byte=8'h0A; 12'hAF9:hst_rom_byte=8'h53; 12'hAFA:hst_rom_byte=8'h30;
            12'hAFB:hst_rom_byte=8'h32; 12'hAFC:hst_rom_byte=8'h20; 12'hAFD:hst_rom_byte=8'h20; 12'hAFE:hst_rom_byte=8'h45;
            12'hAFF:hst_rom_byte=8'h73; 12'hB00:hst_rom_byte=8'h63; 12'hB01:hst_rom_byte=8'h61; 12'hB02:hst_rom_byte=8'h70;
            12'hB03:hst_rom_byte=8'h65; 12'hB04:hst_rom_byte=8'h20; 12'hB05:hst_rom_byte=8'h43; 12'hB06:hst_rom_byte=8'h68;
            12'hB07:hst_rom_byte=8'h61; 12'hB08:hst_rom_byte=8'h72; 12'hB09:hst_rom_byte=8'h61; 12'hB0A:hst_rom_byte=8'h63;
            12'hB0B:hst_rom_byte=8'h74; 12'hB0C:hst_rom_byte=8'h65; 12'hB0D:hst_rom_byte=8'h72; 12'hB0E:hst_rom_byte=8'h20;
            12'hB0F:hst_rom_byte=8'h28; 12'hB10:hst_rom_byte=8'h2B; 12'hB11:hst_rom_byte=8'h29; 12'hB12:hst_rom_byte=8'h09;
            12'hB13:hst_rom_byte=8'h05; 12'hB14:hst_rom_byte=8'h53; 12'hB15:hst_rom_byte=8'h30; 12'hB16:hst_rom_byte=8'h33;
            12'hB17:hst_rom_byte=8'h20; 12'hB18:hst_rom_byte=8'h20; 12'hB19:hst_rom_byte=8'h43; 12'hB1A:hst_rom_byte=8'h61;
            12'hB1B:hst_rom_byte=8'h72; 12'hB1C:hst_rom_byte=8'h72; 12'hB1D:hst_rom_byte=8'h69; 12'hB1E:hst_rom_byte=8'h61;
            12'hB1F:hst_rom_byte=8'h67; 12'hB20:hst_rom_byte=8'h65; 12'hB21:hst_rom_byte=8'h20; 12'hB22:hst_rom_byte=8'h52;
            12'hB23:hst_rom_byte=8'h65; 12'hB24:hst_rom_byte=8'h74; 12'hB25:hst_rom_byte=8'h75; 12'hB26:hst_rom_byte=8'h72;
            12'hB27:hst_rom_byte=8'h6E; 12'hB28:hst_rom_byte=8'h20; 12'hB29:hst_rom_byte=8'h43; 12'hB2A:hst_rom_byte=8'h68;
            12'hB2B:hst_rom_byte=8'h61; 12'hB2C:hst_rom_byte=8'h72; 12'hB2D:hst_rom_byte=8'h0A; 12'hB2E:hst_rom_byte=8'h53;
            12'hB2F:hst_rom_byte=8'h30; 12'hB30:hst_rom_byte=8'h34; 12'hB31:hst_rom_byte=8'h20; 12'hB32:hst_rom_byte=8'h20;
            12'hB33:hst_rom_byte=8'h4C; 12'hB34:hst_rom_byte=8'h69; 12'hB35:hst_rom_byte=8'h6E; 12'hB36:hst_rom_byte=8'h65;
            12'hB37:hst_rom_byte=8'h20; 12'hB38:hst_rom_byte=8'h46; 12'hB39:hst_rom_byte=8'h65; 12'hB3A:hst_rom_byte=8'h65;
            12'hB3B:hst_rom_byte=8'h64; 12'hB3C:hst_rom_byte=8'h20; 12'hB3D:hst_rom_byte=8'h43; 12'hB3E:hst_rom_byte=8'h68;
            12'hB3F:hst_rom_byte=8'h61; 12'hB40:hst_rom_byte=8'h72; 12'hB41:hst_rom_byte=8'h61; 12'hB42:hst_rom_byte=8'h63;
            12'hB43:hst_rom_byte=8'h74; 12'hB44:hst_rom_byte=8'h65; 12'hB45:hst_rom_byte=8'h72; 12'hB46:hst_rom_byte=8'h09;
            12'hB47:hst_rom_byte=8'h06; 12'hB48:hst_rom_byte=8'h53; 12'hB49:hst_rom_byte=8'h30; 12'hB4A:hst_rom_byte=8'h35;
            12'hB4B:hst_rom_byte=8'h20; 12'hB4C:hst_rom_byte=8'h20; 12'hB4D:hst_rom_byte=8'h42; 12'hB4E:hst_rom_byte=8'h61;
            12'hB4F:hst_rom_byte=8'h63; 12'hB50:hst_rom_byte=8'h6B; 12'hB51:hst_rom_byte=8'h73; 12'hB52:hst_rom_byte=8'h70;
            12'hB53:hst_rom_byte=8'h61; 12'hB54:hst_rom_byte=8'h63; 12'hB55:hst_rom_byte=8'h65; 12'hB56:hst_rom_byte=8'h20;
            12'hB57:hst_rom_byte=8'h43; 12'hB58:hst_rom_byte=8'h68; 12'hB59:hst_rom_byte=8'h61; 12'hB5A:hst_rom_byte=8'h72;
            12'hB5B:hst_rom_byte=8'h61; 12'hB5C:hst_rom_byte=8'h63; 12'hB5D:hst_rom_byte=8'h74; 12'hB5E:hst_rom_byte=8'h65;
            12'hB5F:hst_rom_byte=8'h72; 12'hB60:hst_rom_byte=8'h0A; 12'hB61:hst_rom_byte=8'h53; 12'hB62:hst_rom_byte=8'h30;
            12'hB63:hst_rom_byte=8'h36; 12'hB64:hst_rom_byte=8'h20; 12'hB65:hst_rom_byte=8'h20; 12'hB66:hst_rom_byte=8'h57;
            12'hB67:hst_rom_byte=8'h61; 12'hB68:hst_rom_byte=8'h69; 12'hB69:hst_rom_byte=8'h74; 12'hB6A:hst_rom_byte=8'h20;
            12'hB6B:hst_rom_byte=8'h42; 12'hB6C:hst_rom_byte=8'h65; 12'hB6D:hst_rom_byte=8'h66; 12'hB6E:hst_rom_byte=8'h6F;
            12'hB6F:hst_rom_byte=8'h72; 12'hB70:hst_rom_byte=8'h65; 12'hB71:hst_rom_byte=8'h20; 12'hB72:hst_rom_byte=8'h42;
            12'hB73:hst_rom_byte=8'h6C; 12'hB74:hst_rom_byte=8'h69; 12'hB75:hst_rom_byte=8'h6E; 12'hB76:hst_rom_byte=8'h64;
            12'hB77:hst_rom_byte=8'h20; 12'hB78:hst_rom_byte=8'h44; 12'hB79:hst_rom_byte=8'h69; 12'hB7A:hst_rom_byte=8'h61;
            12'hB7B:hst_rom_byte=8'h6C; 12'hB7C:hst_rom_byte=8'h09; 12'hB7D:hst_rom_byte=8'h03; 12'hB7E:hst_rom_byte=8'h53;
            12'hB7F:hst_rom_byte=8'h30; 12'hB80:hst_rom_byte=8'h37; 12'hB81:hst_rom_byte=8'h20; 12'hB82:hst_rom_byte=8'h20;
            12'hB83:hst_rom_byte=8'h57; 12'hB84:hst_rom_byte=8'h61; 12'hB85:hst_rom_byte=8'h69; 12'hB86:hst_rom_byte=8'h74;
            12'hB87:hst_rom_byte=8'h20; 12'hB88:hst_rom_byte=8'h46; 12'hB89:hst_rom_byte=8'h6F; 12'hB8A:hst_rom_byte=8'h72;
            12'hB8B:hst_rom_byte=8'h20; 12'hB8C:hst_rom_byte=8'h43; 12'hB8D:hst_rom_byte=8'h61; 12'hB8E:hst_rom_byte=8'h72;
            12'hB8F:hst_rom_byte=8'h72; 12'hB90:hst_rom_byte=8'h69; 12'hB91:hst_rom_byte=8'h65; 12'hB92:hst_rom_byte=8'h72;
            12'hB93:hst_rom_byte=8'h20; 12'hB94:hst_rom_byte=8'h28; 12'hB95:hst_rom_byte=8'h73; 12'hB96:hst_rom_byte=8'h65;
            12'hB97:hst_rom_byte=8'h63; 12'hB98:hst_rom_byte=8'h29; 12'hB99:hst_rom_byte=8'h0A; 12'hB9A:hst_rom_byte=8'h53;
            12'hB9B:hst_rom_byte=8'h30; 12'hB9C:hst_rom_byte=8'h38; 12'hB9D:hst_rom_byte=8'h20; 12'hB9E:hst_rom_byte=8'h20;
            12'hB9F:hst_rom_byte=8'h43; 12'hBA0:hst_rom_byte=8'h6F; 12'hBA1:hst_rom_byte=8'h6D; 12'hBA2:hst_rom_byte=8'h6D;
            12'hBA3:hst_rom_byte=8'h61; 12'hBA4:hst_rom_byte=8'h20; 12'hBA5:hst_rom_byte=8'h50; 12'hBA6:hst_rom_byte=8'h61;
            12'hBA7:hst_rom_byte=8'h75; 12'hBA8:hst_rom_byte=8'h73; 12'hBA9:hst_rom_byte=8'h65; 12'hBAA:hst_rom_byte=8'h20;
            12'hBAB:hst_rom_byte=8'h54; 12'hBAC:hst_rom_byte=8'h69; 12'hBAD:hst_rom_byte=8'h6D; 12'hBAE:hst_rom_byte=8'h65;
            12'hBAF:hst_rom_byte=8'h20; 12'hBB0:hst_rom_byte=8'h28; 12'hBB1:hst_rom_byte=8'h73; 12'hBB2:hst_rom_byte=8'h65;
            12'hBB3:hst_rom_byte=8'h63; 12'hBB4:hst_rom_byte=8'h29; 12'hBB5:hst_rom_byte=8'h09; 12'hBB6:hst_rom_byte=8'h03;
            12'hBB7:hst_rom_byte=8'h53; 12'hBB8:hst_rom_byte=8'h30; 12'hBB9:hst_rom_byte=8'h39; 12'hBBA:hst_rom_byte=8'h20;
            12'hBBB:hst_rom_byte=8'h20; 12'hBBC:hst_rom_byte=8'h43; 12'hBBD:hst_rom_byte=8'h61; 12'hBBE:hst_rom_byte=8'h72;
            12'hBBF:hst_rom_byte=8'h72; 12'hBC0:hst_rom_byte=8'h69; 12'hBC1:hst_rom_byte=8'h65; 12'hBC2:hst_rom_byte=8'h72;
            12'hBC3:hst_rom_byte=8'h20; 12'hBC4:hst_rom_byte=8'h44; 12'hBC5:hst_rom_byte=8'h65; 12'hBC6:hst_rom_byte=8'h74;
            12'hBC7:hst_rom_byte=8'h65; 12'hBC8:hst_rom_byte=8'h63; 12'hBC9:hst_rom_byte=8'h74; 12'hBCA:hst_rom_byte=8'h20;
            12'hBCB:hst_rom_byte=8'h54; 12'hBCC:hst_rom_byte=8'h69; 12'hBCD:hst_rom_byte=8'h6D; 12'hBCE:hst_rom_byte=8'h65;
            12'hBCF:hst_rom_byte=8'h0A; 12'hBD0:hst_rom_byte=8'h53; 12'hBD1:hst_rom_byte=8'h31; 12'hBD2:hst_rom_byte=8'h30;
            12'hBD3:hst_rom_byte=8'h20; 12'hBD4:hst_rom_byte=8'h20; 12'hBD5:hst_rom_byte=8'h43; 12'hBD6:hst_rom_byte=8'h61;
            12'hBD7:hst_rom_byte=8'h72; 12'hBD8:hst_rom_byte=8'h72; 12'hBD9:hst_rom_byte=8'h69; 12'hBDA:hst_rom_byte=8'h65;
            12'hBDB:hst_rom_byte=8'h72; 12'hBDC:hst_rom_byte=8'h20; 12'hBDD:hst_rom_byte=8'h4C; 12'hBDE:hst_rom_byte=8'h6F;
            12'hBDF:hst_rom_byte=8'h73; 12'hBE0:hst_rom_byte=8'h73; 12'hBE1:hst_rom_byte=8'h20; 12'hBE2:hst_rom_byte=8'h44;
            12'hBE3:hst_rom_byte=8'h65; 12'hBE4:hst_rom_byte=8'h6C; 12'hBE5:hst_rom_byte=8'h61; 12'hBE6:hst_rom_byte=8'h79;
            12'hBE7:hst_rom_byte=8'h09; 12'hBE8:hst_rom_byte=8'h07; 12'hBE9:hst_rom_byte=8'h53; 12'hBEA:hst_rom_byte=8'h31;
            12'hBEB:hst_rom_byte=8'h31; 12'hBEC:hst_rom_byte=8'h20; 12'hBED:hst_rom_byte=8'h20; 12'hBEE:hst_rom_byte=8'h54;
            12'hBEF:hst_rom_byte=8'h6F; 12'hBF0:hst_rom_byte=8'h75; 12'hBF1:hst_rom_byte=8'h63; 12'hBF2:hst_rom_byte=8'h68;
            12'hBF3:hst_rom_byte=8'h2D; 12'hBF4:hst_rom_byte=8'h54; 12'hBF5:hst_rom_byte=8'h6F; 12'hBF6:hst_rom_byte=8'h6E;
            12'hBF7:hst_rom_byte=8'h65; 12'hBF8:hst_rom_byte=8'h20; 12'hBF9:hst_rom_byte=8'h53; 12'hBFA:hst_rom_byte=8'h70;
            12'hBFB:hst_rom_byte=8'h61; 12'hBFC:hst_rom_byte=8'h63; 12'hBFD:hst_rom_byte=8'h69; 12'hBFE:hst_rom_byte=8'h6E;
            12'hBFF:hst_rom_byte=8'h67; 12'hC00:hst_rom_byte=8'h0A; 12'hC01:hst_rom_byte=8'h53; 12'hC02:hst_rom_byte=8'h31;
            12'hC03:hst_rom_byte=8'h32; 12'hC04:hst_rom_byte=8'h20; 12'hC05:hst_rom_byte=8'h20; 12'hC06:hst_rom_byte=8'h45;
            12'hC07:hst_rom_byte=8'h73; 12'hC08:hst_rom_byte=8'h63; 12'hC09:hst_rom_byte=8'h61; 12'hC0A:hst_rom_byte=8'h70;
            12'hC0B:hst_rom_byte=8'h65; 12'hC0C:hst_rom_byte=8'h20; 12'hC0D:hst_rom_byte=8'h47; 12'hC0E:hst_rom_byte=8'h75;
            12'hC0F:hst_rom_byte=8'h61; 12'hC10:hst_rom_byte=8'h72; 12'hC11:hst_rom_byte=8'h64; 12'hC12:hst_rom_byte=8'h20;
            12'hC13:hst_rom_byte=8'h54; 12'hC14:hst_rom_byte=8'h69; 12'hC15:hst_rom_byte=8'h6D; 12'hC16:hst_rom_byte=8'h65;
            12'hC17:hst_rom_byte=8'h20; 12'hC18:hst_rom_byte=8'h28; 12'hC19:hst_rom_byte=8'h32; 12'hC1A:hst_rom_byte=8'h30;
            12'hC1B:hst_rom_byte=8'h6D; 12'hC1C:hst_rom_byte=8'h73; 12'hC1D:hst_rom_byte=8'h29; 12'hC1E:hst_rom_byte=8'h20;
            12'hC1F:hst_rom_byte=8'h53; 12'hC20:hst_rom_byte=8'h31; 12'hC21:hst_rom_byte=8'h33; 12'hC22:hst_rom_byte=8'h20;
            12'hC23:hst_rom_byte=8'h20; 12'hC24:hst_rom_byte=8'h42; 12'hC25:hst_rom_byte=8'h69; 12'hC26:hst_rom_byte=8'h74;
            12'hC27:hst_rom_byte=8'h2D; 12'hC28:hst_rom_byte=8'h4D; 12'hC29:hst_rom_byte=8'h61; 12'hC2A:hst_rom_byte=8'h70;
            12'hC2B:hst_rom_byte=8'h70; 12'hC2C:hst_rom_byte=8'h65; 12'hC2D:hst_rom_byte=8'h64; 12'hC2E:hst_rom_byte=8'h20;
            12'hC2F:hst_rom_byte=8'h4F; 12'hC30:hst_rom_byte=8'h70; 12'hC31:hst_rom_byte=8'h74; 12'hC32:hst_rom_byte=8'h69;
            12'hC33:hst_rom_byte=8'h6F; 12'hC34:hst_rom_byte=8'h6E; 12'hC35:hst_rom_byte=8'h73; 12'hC36:hst_rom_byte=8'h20;
            12'hC37:hst_rom_byte=8'h31; 12'hC38:hst_rom_byte=8'h0A; 12'hC39:hst_rom_byte=8'h53; 12'hC3A:hst_rom_byte=8'h31;
            12'hC3B:hst_rom_byte=8'h34; 12'hC3C:hst_rom_byte=8'h20; 12'hC3D:hst_rom_byte=8'h20; 12'hC3E:hst_rom_byte=8'h42;
            12'hC3F:hst_rom_byte=8'h69; 12'hC40:hst_rom_byte=8'h74; 12'hC41:hst_rom_byte=8'h2D; 12'hC42:hst_rom_byte=8'h4D;
            12'hC43:hst_rom_byte=8'h61; 12'hC44:hst_rom_byte=8'h70; 12'hC45:hst_rom_byte=8'h70; 12'hC46:hst_rom_byte=8'h65;
            12'hC47:hst_rom_byte=8'h64; 12'hC48:hst_rom_byte=8'h20; 12'hC49:hst_rom_byte=8'h4F; 12'hC4A:hst_rom_byte=8'h70;
            12'hC4B:hst_rom_byte=8'h74; 12'hC4C:hst_rom_byte=8'h69; 12'hC4D:hst_rom_byte=8'h6F; 12'hC4E:hst_rom_byte=8'h6E;
            12'hC4F:hst_rom_byte=8'h73; 12'hC50:hst_rom_byte=8'h20; 12'hC51:hst_rom_byte=8'h32; 12'hC52:hst_rom_byte=8'h09;
            12'hC53:hst_rom_byte=8'h05; 12'hC54:hst_rom_byte=8'h53; 12'hC55:hst_rom_byte=8'h31; 12'hC56:hst_rom_byte=8'h38;
            12'hC57:hst_rom_byte=8'h20; 12'hC58:hst_rom_byte=8'h20; 12'hC59:hst_rom_byte=8'h54; 12'hC5A:hst_rom_byte=8'h65;
            12'hC5B:hst_rom_byte=8'h73; 12'hC5C:hst_rom_byte=8'h74; 12'hC5D:hst_rom_byte=8'h20; 12'hC5E:hst_rom_byte=8'h54;
            12'hC5F:hst_rom_byte=8'h69; 12'hC60:hst_rom_byte=8'h6D; 12'hC61:hst_rom_byte=8'h65; 12'hC62:hst_rom_byte=8'h72;
            12'hC63:hst_rom_byte=8'h20; 12'hC64:hst_rom_byte=8'h28; 12'hC65:hst_rom_byte=8'h73; 12'hC66:hst_rom_byte=8'h65;
            12'hC67:hst_rom_byte=8'h63; 12'hC68:hst_rom_byte=8'h29; 12'hC69:hst_rom_byte=8'h0A; 12'hC6A:hst_rom_byte=8'h53;
            12'hC6B:hst_rom_byte=8'h31; 12'hC6C:hst_rom_byte=8'h39; 12'hC6D:hst_rom_byte=8'h20; 12'hC6E:hst_rom_byte=8'h20;
            12'hC6F:hst_rom_byte=8'h49; 12'hC70:hst_rom_byte=8'h6E; 12'hC71:hst_rom_byte=8'h61; 12'hC72:hst_rom_byte=8'h63;
            12'hC73:hst_rom_byte=8'h74; 12'hC74:hst_rom_byte=8'h69; 12'hC75:hst_rom_byte=8'h76; 12'hC76:hst_rom_byte=8'h69;
            12'hC77:hst_rom_byte=8'h74; 12'hC78:hst_rom_byte=8'h79; 12'hC79:hst_rom_byte=8'h20; 12'hC7A:hst_rom_byte=8'h54;
            12'hC7B:hst_rom_byte=8'h69; 12'hC7C:hst_rom_byte=8'h6D; 12'hC7D:hst_rom_byte=8'h65; 12'hC7E:hst_rom_byte=8'h72;
            12'hC7F:hst_rom_byte=8'h20; 12'hC80:hst_rom_byte=8'h28; 12'hC81:hst_rom_byte=8'h6D; 12'hC82:hst_rom_byte=8'h69;
            12'hC83:hst_rom_byte=8'h6E; 12'hC84:hst_rom_byte=8'h29; 12'hC85:hst_rom_byte=8'h09; 12'hC86:hst_rom_byte=8'h03;
            12'hC87:hst_rom_byte=8'h53; 12'hC88:hst_rom_byte=8'h32; 12'hC89:hst_rom_byte=8'h31; 12'hC8A:hst_rom_byte=8'h20;
            12'hC8B:hst_rom_byte=8'h20; 12'hC8C:hst_rom_byte=8'h42; 12'hC8D:hst_rom_byte=8'h72; 12'hC8E:hst_rom_byte=8'h65;
            12'hC8F:hst_rom_byte=8'h61; 12'hC90:hst_rom_byte=8'h6B; 12'hC91:hst_rom_byte=8'h20; 12'hC92:hst_rom_byte=8'h4C;
            12'hC93:hst_rom_byte=8'h65; 12'hC94:hst_rom_byte=8'h6E; 12'hC95:hst_rom_byte=8'h67; 12'hC96:hst_rom_byte=8'h74;
            12'hC97:hst_rom_byte=8'h68; 12'hC98:hst_rom_byte=8'h20; 12'hC99:hst_rom_byte=8'h28; 12'hC9A:hst_rom_byte=8'h31;
            12'hC9B:hst_rom_byte=8'h30; 12'hC9C:hst_rom_byte=8'h6D; 12'hC9D:hst_rom_byte=8'h73; 12'hC9E:hst_rom_byte=8'h29;
            12'hC9F:hst_rom_byte=8'h0A; 12'hCA0:hst_rom_byte=8'h53; 12'hCA1:hst_rom_byte=8'h32; 12'hCA2:hst_rom_byte=8'h32;
            12'hCA3:hst_rom_byte=8'h20; 12'hCA4:hst_rom_byte=8'h20; 12'hCA5:hst_rom_byte=8'h58; 12'hCA6:hst_rom_byte=8'h4F;
            12'hCA7:hst_rom_byte=8'h4E; 12'hCA8:hst_rom_byte=8'h20; 12'hCA9:hst_rom_byte=8'h43; 12'hCAA:hst_rom_byte=8'h68;
            12'hCAB:hst_rom_byte=8'h61; 12'hCAC:hst_rom_byte=8'h72; 12'hCAD:hst_rom_byte=8'h61; 12'hCAE:hst_rom_byte=8'h63;
            12'hCAF:hst_rom_byte=8'h74; 12'hCB0:hst_rom_byte=8'h65; 12'hCB1:hst_rom_byte=8'h72; 12'hCB2:hst_rom_byte=8'h20;
            12'hCB3:hst_rom_byte=8'h28; 12'hCB4:hst_rom_byte=8'h31; 12'hCB5:hst_rom_byte=8'h37; 12'hCB6:hst_rom_byte=8'h29;
            12'hCB7:hst_rom_byte=8'h09; 12'hCB8:hst_rom_byte=8'h07; 12'hCB9:hst_rom_byte=8'h53; 12'hCBA:hst_rom_byte=8'h32;
            12'hCBB:hst_rom_byte=8'h33; 12'hCBC:hst_rom_byte=8'h20; 12'hCBD:hst_rom_byte=8'h20; 12'hCBE:hst_rom_byte=8'h58;
            12'hCBF:hst_rom_byte=8'h4F; 12'hCC0:hst_rom_byte=8'h46; 12'hCC1:hst_rom_byte=8'h46; 12'hCC2:hst_rom_byte=8'h20;
            12'hCC3:hst_rom_byte=8'h43; 12'hCC4:hst_rom_byte=8'h68; 12'hCC5:hst_rom_byte=8'h61; 12'hCC6:hst_rom_byte=8'h72;
            12'hCC7:hst_rom_byte=8'h61; 12'hCC8:hst_rom_byte=8'h63; 12'hCC9:hst_rom_byte=8'h74; 12'hCCA:hst_rom_byte=8'h65;
            12'hCCB:hst_rom_byte=8'h72; 12'hCCC:hst_rom_byte=8'h20; 12'hCCD:hst_rom_byte=8'h28; 12'hCCE:hst_rom_byte=8'h31;
            12'hCCF:hst_rom_byte=8'h39; 12'hCD0:hst_rom_byte=8'h29; 12'hCD1:hst_rom_byte=8'h0A; 12'hCD2:hst_rom_byte=8'h53;
            12'hCD3:hst_rom_byte=8'h32; 12'hCD4:hst_rom_byte=8'h35; 12'hCD5:hst_rom_byte=8'h20; 12'hCD6:hst_rom_byte=8'h20;
            12'hCD7:hst_rom_byte=8'h44; 12'hCD8:hst_rom_byte=8'h54; 12'hCD9:hst_rom_byte=8'h52; 12'hCDA:hst_rom_byte=8'h20;
            12'hCDB:hst_rom_byte=8'h52; 12'hCDC:hst_rom_byte=8'h65; 12'hCDD:hst_rom_byte=8'h63; 12'hCDE:hst_rom_byte=8'h6F;
            12'hCDF:hst_rom_byte=8'h67; 12'hCE0:hst_rom_byte=8'h6E; 12'hCE1:hst_rom_byte=8'h69; 12'hCE2:hst_rom_byte=8'h74;
            12'hCE3:hst_rom_byte=8'h69; 12'hCE4:hst_rom_byte=8'h6F; 12'hCE5:hst_rom_byte=8'h6E; 12'hCE6:hst_rom_byte=8'h20;
            12'hCE7:hst_rom_byte=8'h44; 12'hCE8:hst_rom_byte=8'h65; 12'hCE9:hst_rom_byte=8'h6C; 12'hCEA:hst_rom_byte=8'h61;
            12'hCEB:hst_rom_byte=8'h79; 12'hCEC:hst_rom_byte=8'h09; 12'hCED:hst_rom_byte=8'h04; 12'hCEE:hst_rom_byte=8'h53;
            12'hCEF:hst_rom_byte=8'h32; 12'hCF0:hst_rom_byte=8'h37; 12'hCF1:hst_rom_byte=8'h20; 12'hCF2:hst_rom_byte=8'h20;
            12'hCF3:hst_rom_byte=8'h42; 12'hCF4:hst_rom_byte=8'h69; 12'hCF5:hst_rom_byte=8'h74; 12'hCF6:hst_rom_byte=8'h2D;
            12'hCF7:hst_rom_byte=8'h4D; 12'hCF8:hst_rom_byte=8'h61; 12'hCF9:hst_rom_byte=8'h70; 12'hCFA:hst_rom_byte=8'h70;
            12'hCFB:hst_rom_byte=8'h65; 12'hCFC:hst_rom_byte=8'h64; 12'hCFD:hst_rom_byte=8'h20; 12'hCFE:hst_rom_byte=8'h4F;
            12'hCFF:hst_rom_byte=8'h70; 12'hD00:hst_rom_byte=8'h74; 12'hD01:hst_rom_byte=8'h69; 12'hD02:hst_rom_byte=8'h6F;
            12'hD03:hst_rom_byte=8'h6E; 12'hD04:hst_rom_byte=8'h73; 12'hD05:hst_rom_byte=8'h20; 12'hD06:hst_rom_byte=8'h33;
            12'hD07:hst_rom_byte=8'h0A; 12'hD08:hst_rom_byte=8'h53; 12'hD09:hst_rom_byte=8'h32; 12'hD0A:hst_rom_byte=8'h38;
            12'hD0B:hst_rom_byte=8'h20; 12'hD0C:hst_rom_byte=8'h20; 12'hD0D:hst_rom_byte=8'h56; 12'hD0E:hst_rom_byte=8'h2E;
            12'hD0F:hst_rom_byte=8'h33; 12'hD10:hst_rom_byte=8'h32; 12'hD11:hst_rom_byte=8'h20; 12'hD12:hst_rom_byte=8'h48;
            12'hD13:hst_rom_byte=8'h61; 12'hD14:hst_rom_byte=8'h6E; 12'hD15:hst_rom_byte=8'h64; 12'hD16:hst_rom_byte=8'h73;
            12'hD17:hst_rom_byte=8'h68; 12'hD18:hst_rom_byte=8'h61; 12'hD19:hst_rom_byte=8'h6B; 12'hD1A:hst_rom_byte=8'h65;
            12'hD1B:hst_rom_byte=8'h20; 12'hD1C:hst_rom_byte=8'h54; 12'hD1D:hst_rom_byte=8'h69; 12'hD1E:hst_rom_byte=8'h6D;
            12'hD1F:hst_rom_byte=8'h65; 12'hD20:hst_rom_byte=8'h09; 12'hD21:hst_rom_byte=8'h06; 12'hD22:hst_rom_byte=8'h53;
            12'hD23:hst_rom_byte=8'h33; 12'hD24:hst_rom_byte=8'h38; 12'hD25:hst_rom_byte=8'h20; 12'hD26:hst_rom_byte=8'h20;
            12'hD27:hst_rom_byte=8'h44; 12'hD28:hst_rom_byte=8'h69; 12'hD29:hst_rom_byte=8'h73; 12'hD2A:hst_rom_byte=8'h63;
            12'hD2B:hst_rom_byte=8'h6F; 12'hD2C:hst_rom_byte=8'h6E; 12'hD2D:hst_rom_byte=8'h6E; 12'hD2E:hst_rom_byte=8'h65;
            12'hD2F:hst_rom_byte=8'h63; 12'hD30:hst_rom_byte=8'h74; 12'hD31:hst_rom_byte=8'h20; 12'hD32:hst_rom_byte=8'h57;
            12'hD33:hst_rom_byte=8'h61; 12'hD34:hst_rom_byte=8'h69; 12'hD35:hst_rom_byte=8'h74; 12'hD36:hst_rom_byte=8'h20;
            12'hD37:hst_rom_byte=8'h54; 12'hD38:hst_rom_byte=8'h69; 12'hD39:hst_rom_byte=8'h6D; 12'hD3A:hst_rom_byte=8'h65;
            12'hD3B:hst_rom_byte=8'h0A; 12'hD3C:hst_rom_byte=8'h53; 12'hD3D:hst_rom_byte=8'h34; 12'hD3E:hst_rom_byte=8'h32;
            12'hD3F:hst_rom_byte=8'h20; 12'hD40:hst_rom_byte=8'h20; 12'hD41:hst_rom_byte=8'h52; 12'hD42:hst_rom_byte=8'h65;
            12'hD43:hst_rom_byte=8'h6D; 12'hD44:hst_rom_byte=8'h6F; 12'hD45:hst_rom_byte=8'h74; 12'hD46:hst_rom_byte=8'h65;
            12'hD47:hst_rom_byte=8'h20; 12'hD48:hst_rom_byte=8'h4C; 12'hD49:hst_rom_byte=8'h6F; 12'hD4A:hst_rom_byte=8'h6F;
            12'hD4B:hst_rom_byte=8'h70; 12'hD4C:hst_rom_byte=8'h62; 12'hD4D:hst_rom_byte=8'h61; 12'hD4E:hst_rom_byte=8'h63;
            12'hD4F:hst_rom_byte=8'h6B; 12'hD50:hst_rom_byte=8'h20; 12'hD51:hst_rom_byte=8'h43; 12'hD52:hst_rom_byte=8'h68;
            12'hD53:hst_rom_byte=8'h61; 12'hD54:hst_rom_byte=8'h72; 12'hD55:hst_rom_byte=8'h09; 12'hD56:hst_rom_byte=8'h05;
            12'hD57:hst_rom_byte=8'h53; 12'hD58:hst_rom_byte=8'h72; 12'hD59:hst_rom_byte=8'h2E; 12'hD5A:hst_rom_byte=8'h62;
            12'hD5B:hst_rom_byte=8'h3D; 12'hD5C:hst_rom_byte=8'h6E; 12'hD5D:hst_rom_byte=8'h20; 12'hD5E:hst_rom_byte=8'h2F;
            12'hD5F:hst_rom_byte=8'h20; 12'hD60:hst_rom_byte=8'h53; 12'hD61:hst_rom_byte=8'h72; 12'hD62:hst_rom_byte=8'h2E;
            12'hD63:hst_rom_byte=8'h62; 12'hD64:hst_rom_byte=8'h3F; 12'hD65:hst_rom_byte=8'h20; 12'hD66:hst_rom_byte=8'h42;
            12'hD67:hst_rom_byte=8'h69; 12'hD68:hst_rom_byte=8'h74; 12'hD69:hst_rom_byte=8'h20; 12'hD6A:hst_rom_byte=8'h41;
            12'hD6B:hst_rom_byte=8'h63; 12'hD6C:hst_rom_byte=8'h63; 12'hD6D:hst_rom_byte=8'h65; 12'hD6E:hst_rom_byte=8'h73;
            12'hD6F:hst_rom_byte=8'h73; 12'hD71:hst_rom_byte=8'h48; 12'hD72:hst_rom_byte=8'h45; 12'hD73:hst_rom_byte=8'h4C;
            12'hD74:hst_rom_byte=8'h50; 12'hD75:hst_rom_byte=8'h2C; 12'hD76:hst_rom_byte=8'h20; 12'hD77:hst_rom_byte=8'h20;
            12'hD78:hst_rom_byte=8'h44; 12'hD79:hst_rom_byte=8'h69; 12'hD7A:hst_rom_byte=8'h61; 12'hD7B:hst_rom_byte=8'h6C;
            12'hD7C:hst_rom_byte=8'h20; 12'hD7D:hst_rom_byte=8'h43; 12'hD7E:hst_rom_byte=8'h6F; 12'hD7F:hst_rom_byte=8'h6D;
            12'hD80:hst_rom_byte=8'h6D; 12'hD81:hst_rom_byte=8'h61; 12'hD82:hst_rom_byte=8'h6E; 12'hD83:hst_rom_byte=8'h64;
            12'hD84:hst_rom_byte=8'h20; 12'hD85:hst_rom_byte=8'h4F; 12'hD86:hst_rom_byte=8'h70; 12'hD87:hst_rom_byte=8'h74;
            12'hD88:hst_rom_byte=8'h69; 12'hD89:hst_rom_byte=8'h6F; 12'hD8A:hst_rom_byte=8'h6E; 12'hD8B:hst_rom_byte=8'h73;
            12'hD8C:hst_rom_byte=8'h20; 12'hD8D:hst_rom_byte=8'h28; 12'hD8E:hst_rom_byte=8'h41; 12'hD8F:hst_rom_byte=8'h54;
            12'hD90:hst_rom_byte=8'h44; 12'hD91:hst_rom_byte=8'h24; 12'hD92:hst_rom_byte=8'h29; 12'hD93:hst_rom_byte=8'h3A;
            12'hD94:hst_rom_byte=8'h0A; 12'hD95:hst_rom_byte=8'h0A; 12'hD96:hst_rom_byte=8'h68; 12'hD97:hst_rom_byte=8'h6F;
            12'hD98:hst_rom_byte=8'h73; 12'hD99:hst_rom_byte=8'h74; 12'hD9A:hst_rom_byte=8'h5B; 12'hD9B:hst_rom_byte=8'h3A;
            12'hD9C:hst_rom_byte=8'h70; 12'hD9D:hst_rom_byte=8'h6F; 12'hD9E:hst_rom_byte=8'h72; 12'hD9F:hst_rom_byte=8'h74;
            12'hDA0:hst_rom_byte=8'h5D; 12'hDA1:hst_rom_byte=8'h20; 12'hDA2:hst_rom_byte=8'h20; 12'hDA3:hst_rom_byte=8'h44;
            12'hDA4:hst_rom_byte=8'h69; 12'hDA5:hst_rom_byte=8'h61; 12'hDA6:hst_rom_byte=8'h6C; 12'hDA7:hst_rom_byte=8'h20;
            12'hDA8:hst_rom_byte=8'h54; 12'hDA9:hst_rom_byte=8'h65; 12'hDAA:hst_rom_byte=8'h6C; 12'hDAB:hst_rom_byte=8'h6E;
            12'hDAC:hst_rom_byte=8'h65; 12'hDAD:hst_rom_byte=8'h74; 12'hDAE:hst_rom_byte=8'h20; 12'hDAF:hst_rom_byte=8'h42;
            12'hDB0:hst_rom_byte=8'h42; 12'hDB1:hst_rom_byte=8'h53; 12'hDB2:hst_rom_byte=8'h20; 12'hDB3:hst_rom_byte=8'h48;
            12'hDB4:hst_rom_byte=8'h6F; 12'hDB5:hst_rom_byte=8'h73; 12'hDB6:hst_rom_byte=8'h74; 12'hDB7:hst_rom_byte=8'h6E;
            12'hDB8:hst_rom_byte=8'h61; 12'hDB9:hst_rom_byte=8'h6D; 12'hDBA:hst_rom_byte=8'h65; 12'hDBB:hst_rom_byte=8'h20;
            12'hDBC:hst_rom_byte=8'h28; 12'hDBD:hst_rom_byte=8'h6F; 12'hDBE:hst_rom_byte=8'h72; 12'hDBF:hst_rom_byte=8'h20;
            12'hDC0:hst_rom_byte=8'h68; 12'hDC1:hst_rom_byte=8'h6F; 12'hDC2:hst_rom_byte=8'h73; 12'hDC3:hst_rom_byte=8'h74;
            12'hDC4:hst_rom_byte=8'h2A; 12'hDC5:hst_rom_byte=8'h70; 12'hDC6:hst_rom_byte=8'h6F; 12'hDC7:hst_rom_byte=8'h72;
            12'hDC8:hst_rom_byte=8'h74; 12'hDC9:hst_rom_byte=8'h20; 12'hDCA:hst_rom_byte=8'h2F; 12'hDCB:hst_rom_byte=8'h20;
            12'hDCC:hst_rom_byte=8'h68; 12'hDCD:hst_rom_byte=8'h6F; 12'hDCE:hst_rom_byte=8'h73; 12'hDCF:hst_rom_byte=8'h74;
            12'hDD0:hst_rom_byte=8'h20; 12'hDD1:hst_rom_byte=8'h70; 12'hDD2:hst_rom_byte=8'h6F; 12'hDD3:hst_rom_byte=8'h72;
            12'hDD4:hst_rom_byte=8'h74; 12'hDD5:hst_rom_byte=8'h29; 12'hDD6:hst_rom_byte=8'h0A; 12'hDD7:hst_rom_byte=8'h61;
            12'hDD8:hst_rom_byte=8'h2A; 12'hDD9:hst_rom_byte=8'h62; 12'hDDA:hst_rom_byte=8'h2A; 12'hDDB:hst_rom_byte=8'h63;
            12'hDDC:hst_rom_byte=8'h2A; 12'hDDD:hst_rom_byte=8'h64; 12'hDDE:hst_rom_byte=8'h2A; 12'hDDF:hst_rom_byte=8'h70;
            12'hDE0:hst_rom_byte=8'h09; 12'hDE1:hst_rom_byte=8'h04; 12'hDE2:hst_rom_byte=8'h44; 12'hDE3:hst_rom_byte=8'h69;
            12'hDE4:hst_rom_byte=8'h61; 12'hDE5:hst_rom_byte=8'h6C; 12'hDE6:hst_rom_byte=8'h20; 12'hDE7:hst_rom_byte=8'h49;
            12'hDE8:hst_rom_byte=8'h50; 12'hDE9:hst_rom_byte=8'h76; 12'hDEA:hst_rom_byte=8'h34; 12'hDEB:hst_rom_byte=8'h20;
            12'hDEC:hst_rom_byte=8'h41; 12'hDED:hst_rom_byte=8'h64; 12'hDEE:hst_rom_byte=8'h64; 12'hDEF:hst_rom_byte=8'h72;
            12'hDF0:hst_rom_byte=8'h65; 12'hDF1:hst_rom_byte=8'h73; 12'hDF2:hst_rom_byte=8'h73; 12'hDF3:hst_rom_byte=8'h20;
            12'hDF4:hst_rom_byte=8'h26; 12'hDF5:hst_rom_byte=8'h20; 12'hDF6:hst_rom_byte=8'h50; 12'hDF7:hst_rom_byte=8'h6F;
            12'hDF8:hst_rom_byte=8'h72; 12'hDF9:hst_rom_byte=8'h74; 12'hDFA:hst_rom_byte=8'h0A; 12'hDFB:hst_rom_byte=8'h54;
            12'hDFC:hst_rom_byte=8'h09; 12'hDFD:hst_rom_byte=8'h0C; 12'hDFE:hst_rom_byte=8'h54; 12'hDFF:hst_rom_byte=8'h6F;
            12'hE00:hst_rom_byte=8'h6E; 12'hE01:hst_rom_byte=8'h65; 12'hE02:hst_rom_byte=8'h20; 12'hE03:hst_rom_byte=8'h44;
            12'hE04:hst_rom_byte=8'h69; 12'hE05:hst_rom_byte=8'h61; 12'hE06:hst_rom_byte=8'h6C; 12'hE07:hst_rom_byte=8'h09;
            12'hE08:hst_rom_byte=8'h08; 12'hE09:hst_rom_byte=8'h50; 12'hE0A:hst_rom_byte=8'h09; 12'hE0B:hst_rom_byte=8'h06;
            12'hE0C:hst_rom_byte=8'h50; 12'hE0D:hst_rom_byte=8'h75; 12'hE0E:hst_rom_byte=8'h6C; 12'hE0F:hst_rom_byte=8'h73;
            12'hE10:hst_rom_byte=8'h65; 12'hE11:hst_rom_byte=8'h20; 12'hE12:hst_rom_byte=8'h44; 12'hE13:hst_rom_byte=8'h69;
            12'hE14:hst_rom_byte=8'h61; 12'hE15:hst_rom_byte=8'h6C; 12'hE16:hst_rom_byte=8'h0A; 12'hE17:hst_rom_byte=8'h4C;
            12'hE18:hst_rom_byte=8'h09; 12'hE19:hst_rom_byte=8'h0C; 12'hE1A:hst_rom_byte=8'h52; 12'hE1B:hst_rom_byte=8'h65;
            12'hE1C:hst_rom_byte=8'h64; 12'hE1D:hst_rom_byte=8'h69; 12'hE1E:hst_rom_byte=8'h61; 12'hE1F:hst_rom_byte=8'h6C;
            12'hE20:hst_rom_byte=8'h20; 12'hE21:hst_rom_byte=8'h4C; 12'hE22:hst_rom_byte=8'h61; 12'hE23:hst_rom_byte=8'h73;
            12'hE24:hst_rom_byte=8'h74; 12'hE25:hst_rom_byte=8'h09; 12'hE26:hst_rom_byte=8'h06; 12'hE27:hst_rom_byte=8'h4C;
            12'hE28:hst_rom_byte=8'h3F; 12'hE29:hst_rom_byte=8'h09; 12'hE2A:hst_rom_byte=8'h05; 12'hE2B:hst_rom_byte=8'h44;
            12'hE2C:hst_rom_byte=8'h69; 12'hE2D:hst_rom_byte=8'h73; 12'hE2E:hst_rom_byte=8'h70; 12'hE2F:hst_rom_byte=8'h6C;
            12'hE30:hst_rom_byte=8'h61; 12'hE31:hst_rom_byte=8'h79; 12'hE32:hst_rom_byte=8'h20; 12'hE33:hst_rom_byte=8'h4C;
            12'hE34:hst_rom_byte=8'h61; 12'hE35:hst_rom_byte=8'h73; 12'hE36:hst_rom_byte=8'h74; 12'hE37:hst_rom_byte=8'h20;
            12'hE38:hst_rom_byte=8'h44; 12'hE39:hst_rom_byte=8'h69; 12'hE3A:hst_rom_byte=8'h61; 12'hE3B:hst_rom_byte=8'h6C;
            12'hE3C:hst_rom_byte=8'h65; 12'hE3D:hst_rom_byte=8'h64; 12'hE3E:hst_rom_byte=8'h0A; 12'hE3F:hst_rom_byte=8'h53;
            12'hE40:hst_rom_byte=8'h6E; 12'hE41:hst_rom_byte=8'h09; 12'hE42:hst_rom_byte=8'h0B; 12'hE43:hst_rom_byte=8'h44;
            12'hE44:hst_rom_byte=8'h69; 12'hE45:hst_rom_byte=8'h61; 12'hE46:hst_rom_byte=8'h6C; 12'hE47:hst_rom_byte=8'h20;
            12'hE48:hst_rom_byte=8'h53; 12'hE49:hst_rom_byte=8'h74; 12'hE4A:hst_rom_byte=8'h6F; 12'hE4B:hst_rom_byte=8'h72;
            12'hE4C:hst_rom_byte=8'h65; 12'hE4D:hst_rom_byte=8'h64; 12'hE4E:hst_rom_byte=8'h20; 12'hE4F:hst_rom_byte=8'h26;
            12'hE50:hst_rom_byte=8'h5A; 12'hE51:hst_rom_byte=8'h6E; 12'hE52:hst_rom_byte=8'h20; 12'hE53:hst_rom_byte=8'h20;
            12'hE54:hst_rom_byte=8'h2C; 12'hE55:hst_rom_byte=8'h09; 12'hE56:hst_rom_byte=8'h06; 12'hE57:hst_rom_byte=8'h50;
            12'hE58:hst_rom_byte=8'h61; 12'hE59:hst_rom_byte=8'h75; 12'hE5A:hst_rom_byte=8'h73; 12'hE5B:hst_rom_byte=8'h65;
            12'hE5C:hst_rom_byte=8'h20; 12'hE5D:hst_rom_byte=8'h53; 12'hE5E:hst_rom_byte=8'h38; 12'hE5F:hst_rom_byte=8'h20;
            12'hE60:hst_rom_byte=8'h53; 12'hE61:hst_rom_byte=8'h65; 12'hE62:hst_rom_byte=8'h63; 12'hE63:hst_rom_byte=8'h6F;
            12'hE64:hst_rom_byte=8'h6E; 12'hE65:hst_rom_byte=8'h64; 12'hE66:hst_rom_byte=8'h73; 12'hE67:hst_rom_byte=8'h0A;
            12'hE68:hst_rom_byte=8'h2F; 12'hE69:hst_rom_byte=8'h09; 12'hE6A:hst_rom_byte=8'h0C; 12'hE6B:hst_rom_byte=8'h50;
            12'hE6C:hst_rom_byte=8'h61; 12'hE6D:hst_rom_byte=8'h75; 12'hE6E:hst_rom_byte=8'h73; 12'hE6F:hst_rom_byte=8'h65;
            12'hE70:hst_rom_byte=8'h20; 12'hE71:hst_rom_byte=8'h31; 12'hE72:hst_rom_byte=8'h32; 12'hE73:hst_rom_byte=8'h35;
            12'hE74:hst_rom_byte=8'h20; 12'hE75:hst_rom_byte=8'h6D; 12'hE76:hst_rom_byte=8'h73; 12'hE77:hst_rom_byte=8'h09;
            12'hE78:hst_rom_byte=8'h05; 12'hE79:hst_rom_byte=8'h40; 12'hE7A:hst_rom_byte=8'h09; 12'hE7B:hst_rom_byte=8'h06;
            12'hE7C:hst_rom_byte=8'h57; 12'hE7D:hst_rom_byte=8'h61; 12'hE7E:hst_rom_byte=8'h69; 12'hE7F:hst_rom_byte=8'h74;
            12'hE80:hst_rom_byte=8'h20; 12'hE81:hst_rom_byte=8'h46; 12'hE82:hst_rom_byte=8'h6F; 12'hE83:hst_rom_byte=8'h72;
            12'hE84:hst_rom_byte=8'h20; 12'hE85:hst_rom_byte=8'h51; 12'hE86:hst_rom_byte=8'h75; 12'hE87:hst_rom_byte=8'h69;
            12'hE88:hst_rom_byte=8'h65; 12'hE89:hst_rom_byte=8'h74; 12'hE8A:hst_rom_byte=8'h20; 12'hE8B:hst_rom_byte=8'h41;
            12'hE8C:hst_rom_byte=8'h6E; 12'hE8D:hst_rom_byte=8'h73; 12'hE8E:hst_rom_byte=8'h77; 12'hE8F:hst_rom_byte=8'h65;
            12'hE90:hst_rom_byte=8'h72; 12'hE91:hst_rom_byte=8'h0A; 12'hE92:hst_rom_byte=8'h21; 12'hE93:hst_rom_byte=8'h09;
            12'hE94:hst_rom_byte=8'h0C; 12'hE95:hst_rom_byte=8'h48; 12'hE96:hst_rom_byte=8'h6F; 12'hE97:hst_rom_byte=8'h6F;
            12'hE98:hst_rom_byte=8'h6B; 12'hE99:hst_rom_byte=8'h20; 12'hE9A:hst_rom_byte=8'h46; 12'hE9B:hst_rom_byte=8'h6C;
            12'hE9C:hst_rom_byte=8'h61; 12'hE9D:hst_rom_byte=8'h73; 12'hE9E:hst_rom_byte=8'h68; 12'hE9F:hst_rom_byte=8'h09;
            12'hEA0:hst_rom_byte=8'h07; 12'hEA1:hst_rom_byte=8'h3B; 12'hEA2:hst_rom_byte=8'h09; 12'hEA3:hst_rom_byte=8'h06;
            12'hEA4:hst_rom_byte=8'h52; 12'hEA5:hst_rom_byte=8'h65; 12'hEA6:hst_rom_byte=8'h74; 12'hEA7:hst_rom_byte=8'h75;
            12'hEA8:hst_rom_byte=8'h72; 12'hEA9:hst_rom_byte=8'h6E; 12'hEAA:hst_rom_byte=8'h20; 12'hEAB:hst_rom_byte=8'h54;
            12'hEAC:hst_rom_byte=8'h6F; 12'hEAD:hst_rom_byte=8'h20; 12'hEAE:hst_rom_byte=8'h43; 12'hEAF:hst_rom_byte=8'h6F;
            12'hEB0:hst_rom_byte=8'h6D; 12'hEB1:hst_rom_byte=8'h6D; 12'hEB2:hst_rom_byte=8'h61; 12'hEB3:hst_rom_byte=8'h6E;
            12'hEB4:hst_rom_byte=8'h64; 12'hEB5:hst_rom_byte=8'h20; 12'hEB6:hst_rom_byte=8'h4D; 12'hEB7:hst_rom_byte=8'h6F;
            12'hEB8:hst_rom_byte=8'h64; 12'hEB9:hst_rom_byte=8'h65;
            default: hst_rom_byte = 8'h00;
        endcase
    endfunction

    (* ramstyle = "M10K" *) reg [7:0] text_rom [0:4095];
    reg [11:0] text_rom_addr;
    reg [7:0]  text_rom_q;

    integer init_i;
    initial begin
        nv_y_sel = 1'b0;
        for (init_i = 0; init_i < 1024; init_i = init_i + 1)
            state_ram[init_i] = init_state_byte(init_i[9:0]);
        for (init_i = 0; init_i < 4096; init_i = init_i + 1)
            text_rom[init_i] = hst_rom_byte(init_i[11:0]);
    end

    always @(posedge clk) begin
        text_rom_q <= text_rom[text_rom_addr];
    end

    wire [9:0] state_mux_addr = state_we ? state_waddr : state_raddr;
    always @(posedge clk) begin
        if (state_we)
            state_ram[state_mux_addr] <= state_wdata;
        state_q <= state_ram[state_mux_addr];
    end

    // =========================================================================
    // 5. Baud Rates, DCD/CTS/Flow Control, Result Codes & BCD Helpers
    // =========================================================================
    reg [4:0] scc_rate_id;
    always @(*) begin
        if      (safe_scc_div >= 24'd35000) scc_rate_id = 5'd1;  // 300
        else if (safe_scc_div >= 24'd17000) scc_rate_id = 5'd0;  // 600
        else if (safe_scc_div >= 24'd8500)  scc_rate_id = 5'd2;  // 1200
        else if (safe_scc_div >= 24'd4200)  scc_rate_id = 5'd3;  // 2400
        else if (safe_scc_div >= 24'd2400)  scc_rate_id = 5'd4;  // 4800
        else if (safe_scc_div >= 24'd1700)  scc_rate_id = 5'd5;  // 7200
        else if (safe_scc_div >= 24'd1200)  scc_rate_id = 5'd6;  // 9600
        else if (safe_scc_div >= 24'd1080)  scc_rate_id = 5'd7;  // 12000
        else if (safe_scc_div >= 24'd870)   scc_rate_id = 5'd8;  // 14400
        else if (safe_scc_div >= 24'd520)   scc_rate_id = 5'd10; // 19200
        else if (safe_scc_div >= 24'd300)   scc_rate_id = 5'd15; // 38400
        else if (safe_scc_div >= 24'd180)   scc_rate_id = 5'd16; // 57600
        else                                scc_rate_id = 5'd17; // 115200
    end

    wire [4:0] eff_rate_id = (cfg_amp_n != 4'd0) ? {1'b0, cfg_amp_n} :
                             (s27[7] && scc_rate_id > 5'd6) ? 5'd6 :
                             (scc_rate_id == 5'd0) ? 5'd1 : scc_rate_id;

    function automatic [23:0] rate_to_val(input [4:0] rid);
        case (rid)
            5'd0:  rate_to_val = 24'd600;
            5'd1:  rate_to_val = 24'd300;
            5'd2:  rate_to_val = 24'd1200;
            5'd3:  rate_to_val = 24'd2400;
            5'd4:  rate_to_val = 24'd4800;
            5'd5:  rate_to_val = 24'd7200;
            5'd6:  rate_to_val = 24'd9600;
            5'd7:  rate_to_val = 24'd12000;
            5'd8:  rate_to_val = 24'd14400;
            5'd9:  rate_to_val = 24'd16800;
            5'd10: rate_to_val = 24'd19200;
            5'd11: rate_to_val = 24'd21600;
            5'd12: rate_to_val = 24'd24000;
            5'd13: rate_to_val = 24'd26400;
            5'd14: rate_to_val = 24'd28800;
            5'd15: rate_to_val = 24'd38400;
            5'd16: rate_to_val = 24'd57600;
            default: rate_to_val = 24'd115200;
        endcase
    endfunction

    wire [7:0] live_wordlen_ch = 8'h38 - {6'd0, scc_uart_setup[29:28]};
    wire [7:0] live_parity_ch  = !scc_uart_setup[26] ? "N" :
                                 (!scc_uart_setup[25] ? (scc_uart_setup[24] ? "E" : "O") :
                                                        (scc_uart_setup[24] ? "M" : "S"));

    wire call_connected = (m_state == M_ONLINE) || (m_state == M_ONLINE_CMD) ||
                          (m_state == M_PARSE_CMD && was_online_cmd) ||
                          (m_state == M_PROF_COPY && was_online_cmd) ||
                          (m_state == M_Z_STORE   && was_online_cmd) ||
                          (m_state == M_EMIT_RESP && (m_after_emit == M_ONLINE || m_after_emit == M_ONLINE_CMD));

    assign scc_dcd   = enable ? (cfg_amp_c ? call_connected : 1'b1) : 1'b1;
    assign scc_cts_n = (enable && (cfg_amp_h == 2'd1 || cfg_amp_h == 2'd3) && (tx_count >= 9'd384)) ? 1'b1 : 1'b0;

    wire dte_dtr_busy_out = (cfg_amp_d == 2'd2 || cfg_amp_d == 2'd3) && dtr_seen_high && !dte_dtr_high;
    wire dte_flow_hold = scc_rts_n ||
                         ((cfg_amp_r == 2'd2) && dte_sw_rts_n) ||
                         ((cfg_amp_r == 2'd2) && (cfg_amp_d == 2'd0) && dtr_seen_high && !dte_dtr_high) ||
                         ((cfg_amp_i != 3'd0) && dte_rx_xoff_hold);

    localparam [4:0]
        R_NONE        = 5'd0,
        R_OK          = 5'd1,
        R_CONNECT     = 5'd2,
        R_RING        = 5'd3,
        R_NO_CARRIER  = 5'd4,
        R_ERROR       = 5'd5,
        R_NO_DIALTONE = 5'd6,
        R_BUSY        = 5'd7,
        R_NO_ANSWER   = 5'd8,
        R_INFO_I0     = 5'd9,
        R_INFO_I1     = 5'd10,
        R_INFO_I2     = 5'd11,
        R_INFO_I3     = 5'd12,
        R_INFO_I4     = 5'd13,
        R_INFO_I5     = 5'd14,
        R_INFO_I6     = 5'd15,
        R_INFO_I7     = 5'd16,
        R_INFO_I9     = 5'd17,
        R_INFO_I11    = 5'd18,
        R_INFO_AMPV   = 5'd19,
        R_HELP_BASIC  = 5'd20,
        R_HELP_AMP    = 5'd21,
        R_HELP_SREG   = 5'd22,
        R_HELP_DIAL   = 5'd23,
        R_SREG_VAL    = 5'd24,
        R_BIT_VAL     = 5'd25,
        R_CID_RANGE   = 5'd26,
        R_LAST_DIAL   = 5'd27,
        R_Z_QUERY     = 5'd28;

    reg [4:0] resp_code;
    reg [4:0] pending_resp_code;
    reg [7:0] sreg_query_val;
    reg [1:0] z_query_slot;
    reg       z_query_is_last;

    wire x_has_dialtone = (cfg_x == 3'd2) || (cfg_x == 3'd4) || (cfg_x >= 3'd6);
    wire x_has_busy     = (cfg_x >= 3'd3);

    wire [4:0] eff_rcode = (resp_code == R_NO_DIALTONE && !x_has_dialtone) ? R_NO_CARRIER :
                           (resp_code == R_BUSY        && !x_has_busy)     ? R_NO_CARRIER :
                           (resp_code == R_NO_ANSWER   && !x_has_busy)     ? R_NO_CARRIER :
                           resp_code;
    wire       resp_is_info = (eff_rcode >= R_INFO_I0);
    wire       q2_suppress  = (cfg_quiet == 2'd2) &&
                              ((eff_rcode == R_RING) ||
                               (is_answer_mode && (eff_rcode == R_CONNECT || eff_rcode == R_NO_CARRIER)));
    wire       resp_suppressed = (eff_rcode == R_NONE) ||
                                 (!resp_is_info && ((cfg_quiet == 2'd1) || q2_suppress));

    wire conn_show_rate = (cfg_x != 3'd0) && (eff_rate_id != 5'd1);
    wire conn_show_arq  = conn_show_rate && (cfg_amp_a != 2'd0) && (cfg_amp_m != 3'd0);
    wire conn_show_hst  = conn_show_rate && (eff_rate_id == 5'd9) && (cfg_amp_a >= 2'd2);

    function automatic [11:0] rom_entry_addr(input [4:0] rc);
        case (rc)
            R_OK:          rom_entry_addr = ROM_OK;
            R_CONNECT:     rom_entry_addr = ROM_CONNECT;
            R_RING:        rom_entry_addr = ROM_RING;
            R_NO_CARRIER:  rom_entry_addr = ROM_NO_CARRIER;
            R_ERROR:       rom_entry_addr = ROM_ERROR;
            R_NO_DIALTONE: rom_entry_addr = ROM_NO_DIALTONE;
            R_BUSY:        rom_entry_addr = ROM_BUSY;
            R_NO_ANSWER:   rom_entry_addr = ROM_NO_ANSWER;
            R_INFO_I0:     rom_entry_addr = ROM_INFO_I0;
            R_INFO_I1:     rom_entry_addr = ROM_INFO_I1;
            R_INFO_I2:     rom_entry_addr = ROM_INFO_I2;
            R_INFO_I3:     rom_entry_addr = ROM_INFO_I3;
            R_INFO_I4:     rom_entry_addr = ROM_INFO_I4;
            R_INFO_I5:     rom_entry_addr = ROM_INFO_I5;
            R_INFO_I6:     rom_entry_addr = ROM_INFO_I6;
            R_INFO_I7:     rom_entry_addr = ROM_INFO_I7;
            R_INFO_I9:     rom_entry_addr = ROM_INFO_I9;
            R_INFO_I11:    rom_entry_addr = ROM_INFO_I11;
            R_INFO_AMPV:   rom_entry_addr = ROM_INFO_AMPV;
            R_HELP_BASIC:  rom_entry_addr = ROM_HELP_BASIC;
            R_HELP_AMP:    rom_entry_addr = ROM_HELP_AMP;
            R_HELP_SREG:   rom_entry_addr = ROM_HELP_SREG;
            R_HELP_DIAL:   rom_entry_addr = ROM_HELP_DIAL;
            R_SREG_VAL:    rom_entry_addr = ROM_SREG_VAL;
            R_BIT_VAL:     rom_entry_addr = ROM_BIT_VAL;
            R_CID_RANGE:   rom_entry_addr = ROM_CID_RANGE;
            R_LAST_DIAL:   rom_entry_addr = ROM_LAST_DIAL;
            default:       rom_entry_addr = ROM_Z_QUERY;
        endcase
    endfunction

    reg [7:0] v0_code;
    always @(*) begin
        case (eff_rcode)
            R_OK:          v0_code = 8'd0;
            R_RING:        v0_code = 8'd2;
            R_NO_CARRIER:  v0_code = 8'd3;
            R_ERROR:       v0_code = 8'd4;
            R_NO_DIALTONE: v0_code = 8'd6;
            R_BUSY:        v0_code = 8'd7;
            R_NO_ANSWER:   v0_code = 8'd8;
            R_CONNECT: begin
                if (!conn_show_rate) v0_code = 8'd1;
                else case (eff_rate_id)
                    5'd2:  v0_code = conn_show_arq ? 8'd15  : 8'd5;
                    5'd3:  v0_code = conn_show_arq ? 8'd16  : 8'd10;
                    5'd4:  v0_code = conn_show_arq ? 8'd19  : 8'd18;
                    5'd5:  v0_code = conn_show_arq ? 8'd24  : 8'd20;
                    5'd6:  v0_code = conn_show_arq ? 8'd17  : 8'd13;
                    5'd7:  v0_code = conn_show_arq ? 8'd22  : 8'd21;
                    5'd8:  v0_code = conn_show_arq ? 8'd26  : 8'd25;
                    5'd9:  v0_code = !conn_show_arq ? 8'd43 : (conn_show_hst ? 8'd57 : 8'd47);
                    5'd10: v0_code = conn_show_arq ? 8'd88  : 8'd85;
                    5'd11: v0_code = conn_show_arq ? 8'd94  : 8'd91;
                    5'd12: v0_code = conn_show_arq ? 8'd100 : 8'd99;
                    5'd13: v0_code = conn_show_arq ? 8'd104 : 8'd103;
                    5'd14: v0_code = conn_show_arq ? 8'd108 : 8'd107;
                    5'd15: v0_code = 8'd28;
                    5'd16: v0_code = 8'd27;
                    default: v0_code = 8'd108;
                endcase
            end
            default: v0_code = 8'd0;
        endcase
    end

    // Shared Iterative 24-bit -> 8-digit Double-Dabble BCD Converter (0 dividers, 0 multipliers)
    reg [31:0] bcd_acc;
    reg [23:0] bcd_sh;
    reg [4:0]  bcd_bit;
    reg [2:0]  bcd_didx;
    reg        bcd_nz_seen;
    reg [3:0]  bcd_zero_pad;
    reg [3:0]  bcd_space_pad;
    reg [4:0]  bcd_ret_state;

    wire [3:0] bcd_n0 = (bcd_acc[3:0]   >= 4'd5) ? (bcd_acc[3:0]   + 4'd3) : bcd_acc[3:0];
    wire [3:0] bcd_n1 = (bcd_acc[7:4]   >= 4'd5) ? (bcd_acc[7:4]   + 4'd3) : bcd_acc[7:4];
    wire [3:0] bcd_n2 = (bcd_acc[11:8]  >= 4'd5) ? (bcd_acc[11:8]  + 4'd3) : bcd_acc[11:8];
    wire [3:0] bcd_n3 = (bcd_acc[15:12] >= 4'd5) ? (bcd_acc[15:12] + 4'd3) : bcd_acc[15:12];
    wire [3:0] bcd_n4 = (bcd_acc[19:16] >= 4'd5) ? (bcd_acc[19:16] + 4'd3) : bcd_acc[19:16];
    wire [3:0] bcd_n5 = (bcd_acc[23:20] >= 4'd5) ? (bcd_acc[23:20] + 4'd3) : bcd_acc[23:20];
    wire [3:0] bcd_n6 = (bcd_acc[27:24] >= 4'd5) ? (bcd_acc[27:24] + 4'd3) : bcd_acc[27:24];
    wire [3:0] bcd_n7 = (bcd_acc[31:28] >= 4'd5) ? (bcd_acc[31:28] + 4'd3) : bcd_acc[31:28];
    wire [31:0] bcd_next_acc = {bcd_n7[2:0], bcd_n6, bcd_n5, bcd_n4, bcd_n3, bcd_n2, bcd_n1, bcd_n0, bcd_sh[23]};
    wire [3:0]  bcd_cur_dig  = bcd_acc[{bcd_didx, 2'b00} +: 4];

    // M_EMIT_RESP sub-states
    localparam [4:0]
        EM_START       = 5'd0,
        EM_LEAD_LF     = 5'd1,
        EM_ROM_STEP    = 5'd2,
        EM_NL_LF       = 5'd3,
        EM_SPACES_CNT  = 5'd4,
        EM_SPACES_EMIT = 5'd5,
        EM_LOAD_PCFG   = 5'd6,
        EM_BCD_RUN     = 5'd7,
        EM_BCD_OUT     = 5'd8,
        EM_CONN_TAIL   = 5'd9,
        EM_CALL_TIME   = 5'd10,
        EM_SGRID_STEP  = 5'd11,
        EM_STR_DUMP    = 5'd12,
        EM_PHONE_LOOP  = 5'd13,
        EM_TRAIL_CR    = 5'd14,
        EM_TRAIL_LF    = 5'd15,
        EM_V0_CR       = 5'd16,
        EM_ABORT_CR    = 5'd17,
        EM_ABORT_LF    = 5'd18,
        EM_Z_ONE_LEN   = 5'd19;

    reg [4:0]  em_state;
    reg        screen_paused;
    reg [11:0] rom_pc;
    reg        rom_wait;
    reg [11:0] rom_ret0, rom_ret1;
    reg [1:0]  rom_sp;
    reg [9:0]  prof_base;
    reg [7:0]  p_cfg [0:7];
    reg [5:0]  tok_cnt;
    reg [5:0]  tok_idx;
    reg [2:0]  tok_col;
    reg [3:0]  tok_sub;
    reg [1:0]  tok_slot;
    reg [5:0]  str_len;
    reg [5:0]  str_idx;
    reg [9:0]  str_base;
    reg [4:0]  str_ret_state;
    reg        em_ram_wait;
    reg [9:0]  em_ram_raddr;

    always @(*) begin
        text_rom_addr = rom_pc;
    end

    // Single-digit profile token lookup (0x90..0xAD)
    reg [3:0] p_tok_val;
    always @(*) begin
        case (text_rom_q)
            8'h90: p_tok_val = {3'd0, p_cfg[0][0]};    // B
            8'h91: p_tok_val = {3'd0, p_cfg[0][1]};    // C
            8'h92: p_tok_val = {3'd0, p_cfg[0][2]};    // E
            8'h93: p_tok_val = {3'd0, p_cfg[0][3]};    // F
            8'h94: p_tok_val = {3'd0, p_cfg[0][4]};    // K
            8'h95: p_tok_val = {2'd0, p_cfg[1][1:0]};  // L
            8'h96: p_tok_val = {2'd0, p_cfg[1][3:2]};  // M
            8'h97: p_tok_val = {3'd0, p_cfg[0][5]};    // N
            8'h98: p_tok_val = {2'd0, p_cfg[1][5:4]};  // Q
            8'h99: p_tok_val = {3'd0, p_cfg[0][7]};    // V
            8'h9A: p_tok_val = {2'd0, p_cfg[1][7:6]};  // W
            8'h9B: p_tok_val = {1'd0, p_cfg[2][2:0]};  // X
            8'h9C: p_tok_val = {3'd0, p_cfg[2][3]};    // Y
            8'h9D: p_tok_val = {2'd0, p_cfg[3][1:0]};  // &A
            8'h9E: p_tok_val = {2'd0, p_cfg[3][3:2]};  // &B
            8'h9F: p_tok_val = {3'd0, p_cfg[3][4]};    // &C
            8'hA0: p_tok_val = {2'd0, p_cfg[3][6:5]};  // &D
            8'hA1: p_tok_val = {2'd0, p_cfg[4][1:0]};  // &G
            8'hA2: p_tok_val = {2'd0, p_cfg[4][3:2]};  // &H
            8'hA3: p_tok_val = {1'd0, p_cfg[5][2:0]};  // &I
            8'hA4: p_tok_val = {2'd0, p_cfg[4][5:4]};  // &K
            8'hA5: p_tok_val = {3'd0, p_cfg[3][7]};    // &L
            8'hA6: p_tok_val = {1'd0, p_cfg[5][5:3]};  // &M
            8'hA7: p_tok_val = {3'd0, p_cfg[5][6]};    // &P
            8'hA8: p_tok_val = {2'd0, p_cfg[4][7:6]};  // &R
            8'hA9: p_tok_val = {3'd0, p_cfg[5][7]};    // &S
            8'hAA: p_tok_val = {2'd0, p_cfg[7][1:0]};  // &X
            8'hAB: p_tok_val = {2'd0, p_cfg[7][3:2]};  // &Y
            8'hAC: p_tok_val = {2'd0, p_cfg[2][6:5]};  // #CID
            default: p_tok_val = {3'd0, p_cfg[2][4]};  // NET
        endcase
    end

    // =========================================================================
    // 6. Command Buffer, Profile Copy, Phonebook & Dial Translator Registers
    // =========================================================================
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
    wire [7:0] nx2_cmd_ch = state_q;

    // Shared 64-byte profile copy state registers
    reg [9:0]  prof_src_base;
    reg [9:0]  prof_dst_base;
    reg [5:0]  prof_copy_idx;
    reg        prof_copy_step;
    reg [4:0]  prof_after_state;

    // &Z phonebook store micro-state registers
    reg [1:0]  z_store_slot;
    reg        z_store_from_last;
    reg [5:0]  z_store_len;
    reg [5:0]  z_store_idx;
    reg [1:0]  z_store_step;

    // Dial pre-scan & translator registers
    reg [2:0]  dpre_stage;
    reg [6:0]  dpre_save_idx;
    reg [6:0]  dpre_scan_idx;
    reg        dpre_saw_eq;
    reg [1:0]  dpre_z_slot;

    reg [7:0]  dial_raw0, dial_raw1;
    reg        dial_short_mode;
    reg [6:0]  dial_rlen, dial_bi, dial_len, dial_pos;
    reg        dial_has_alpha, dial_has_dot, dial_has_colon;
    reg [3:0]  dial_sep_cnt, dial_seg_idx;
    reg        dial_seg_nz, dial_emit_sep;
    reg [3:0]  dial_comma_cnt, dial_slash_cnt;
    reg        dial_wait_quiet;
    reg        dial_semi;
    reg [5:0]  z_load_len, z_load_idx;

    // Last Dialed # metadata (for ATDL, ATDL?, ATI4, AT&Zn=L)
    reg [6:0]  last_dial_len;
    reg        last_dial_alpha, last_dial_dot, last_dial_colon, last_dial_quiet;
    reg [3:0]  last_dial_seps;
    reg [7:0]  last_dial_raw0, last_dial_raw1;

    function automatic [7:0] to_upper(input [7:0] c);
        to_upper = (c >= "a" && c <= "z") ? (c - 8'h20) : c;
    endfunction
    function automatic is_digit(input [7:0] c);
        is_digit = (c >= "0" && c <= "9");
    endfunction
    wire [7:0] cur_cmd_up = to_upper(cur_cmd_ch);

    reg  [7:0] dial_cur_raw;
    wire [7:0] dial_nxt_raw = state_q;

    reg [15:0] parse_num;
    wire [15:0] parse_num_x10 = (parse_num << 3) + (parse_num << 1); // 0 multipliers!
    reg        parse_has_digit;
    reg [7:0]  parse_cmd_let;
    reg [5:0]  parse_sreg_idx;
    reg [2:0]  parse_bit_idx;
    reg        parse_sreg_rd_mode; // 0 = ATSr?, 1 = ATSr.b?
    reg [4:0]  parse_substate;

    // Unified state_ram read address mux
    always @(*) begin
        state_raddr = {3'b000, use_last_buf, parse_idx[5:0]};
        case (m_state)
            M_PROF_COPY: begin
                state_raddr = prof_src_base + {4'd0, prof_copy_idx};
            end
            M_PARSE_CMD: begin
                if (parse_substate == 5'd18 || parse_substate == 5'd24) begin
                    state_raddr = {4'h4, parse_sreg_idx};
                end else begin
                    case (pf_step)
                        2'd0: state_raddr = {3'b000, use_last_buf, parse_idx[5:0]};
                        2'd1: state_raddr = {3'b000, use_last_buf, parse_idx[5:0] + 6'd1};
                        default: state_raddr = {3'b000, use_last_buf, parse_idx[5:0] + 6'd2};
                    endcase
                end
            end
            M_Z_STORE: begin
                if (z_store_from_last)
                    state_raddr = 10'h080 + {4'd0, z_store_idx};
                else
                    state_raddr = {3'b000, use_last_buf, parse_idx[5:0]};
            end
            M_DIAL_PRE: begin
                if (dpre_stage <= 3'd1)
                    state_raddr = {3'b000, use_last_buf, parse_idx[5:0]};
                else
                    state_raddr = {3'b000, use_last_buf, dpre_scan_idx[5:0]};
            end
            M_DIAL_SCAN: begin
                state_raddr = {3'b000, use_last_buf, parse_idx[5:0]};
            end
            M_DIAL_LOAD_Z: begin
                state_raddr = 10'h280 + {2'b00, dpre_z_slot, z_load_idx};
            end
            M_DIAL_BUILD: begin
                if (pf_step == 2'd0)
                    state_raddr = 10'h080 + {4'd0, dial_bi[5:0]};
                else
                    state_raddr = 10'h080 + {4'd0, dial_bi[5:0] + 6'd1};
            end
            M_DIAL_SEND: begin
                state_raddr = 10'h0C0 + {4'd0, dial_pos[5:0]};
            end
            M_EMIT_RESP: begin
                state_raddr = em_ram_raddr;
            end
            default: ;
        endcase
    end

    // =========================================================================
    // 7. Zero-Array Streaming RFC 854 Telnet IAC Engine & Timers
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
    reg       tn_rem_bin, tn_rem_echo, tn_rem_sga;
    reg       tn_loc_bin, tn_loc_sga, tn_loc_ttype, tn_loc_naws;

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
            2'd2: begin
                tn_stream_len = 4'd12;
                case (tn_idx)
                    4'd0: tn_stream_byte = 8'hFF; 4'd1: tn_stream_byte = 8'hFB; 4'd2: tn_stream_byte = 8'd31;
                    4'd3: tn_stream_byte = 8'hFF; 4'd4: tn_stream_byte = 8'hFA; 4'd5: tn_stream_byte = 8'd31;
                    4'd6: tn_stream_byte = 8'd0;  4'd7: tn_stream_byte = 8'd80;
                    4'd8: tn_stream_byte = 8'd0;  4'd9: tn_stream_byte = 8'd24;
                    4'd10:tn_stream_byte = 8'hFF; default: tn_stream_byte = 8'hF0;
                endcase
            end
            2'd3: begin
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

    /* verilator lint_off WIDTHTRUNC */
    localparam [27:0] ONE_SEC_TICKS     = GUARD_TICKS;
    localparam [27:0] SLASH_TICKS       = (GUARD_TICKS >> 3);
    localparam [27:0] TICKS_20MS        = (GUARD_TICKS >= 50) ? (GUARD_TICKS / 50) : 1;
    localparam [27:0] BOOT_SETTLE_TICKS = (GUARD_TICKS >> 5);
`ifdef SIMULATION
    localparam [27:0] HANGUP_HOLD_TICKS = (GUARD_TICKS == 14318181) ? 715909 : (GUARD_TICKS / 6);
`else
    localparam [27:0] HANGUP_HOLD_TICKS = (GUARD_TICKS == 14318181) ? 17897726 : (GUARD_TICKS / 6);
`endif
    localparam [27:0] RING_HOLD_TICKS   = RING_TICKS;
    /* verilator lint_on WIDTHTRUNC */

    reg [27:0] guard_pre;
    reg [7:0]  guard_20ms_cnt;
    reg        guard_quiet_ok;
    reg [1:0]  plus_cnt;

    reg [27:0] pause_tick_cnt;
    reg [7:0]  pause_sec_cnt;
    reg [7:0]  s7_sec_cnt;

    reg [27:0] test_tick_cnt;
    reg [7:0]  test_sec_cnt;

    reg [27:0] inact_tick_cnt;
    reg [5:0]  inact_sec_cnt;
    reg [7:0]  inact_min_cnt;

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
    reg [4:0]  boot_char_idx;
    reg        tx_ff_dup_pending;

    // 12-char anchored "\nNO CARRIER\r" detector (prevents mid-text false hangups!)
    reg [3:0] nc_match_idx;
    function automatic [7:0] nc_pattern(input [3:0] idx);
        case (idx)
            4'd0:  nc_pattern = 8'h0A;
            4'd1:  nc_pattern = "N";
            4'd2:  nc_pattern = "O";
            4'd3:  nc_pattern = " ";
            4'd4:  nc_pattern = "C";
            4'd5:  nc_pattern = "A";
            4'd6:  nc_pattern = "R";
            4'd7:  nc_pattern = "R";
            4'd8:  nc_pattern = "I";
            4'd9:  nc_pattern = "E";
            4'd10: nc_pattern = "R";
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

    wire _unused_clk_hz = &{1'b0, CLK_HZ[31:0], scc_uart_setup[30], scc_uart_setup[27]};

    task write_state_ram(input [9:0] addr, input [7:0] data);
        begin
            state_we    <= 1'b1;
            state_waddr <= addr;
            state_wdata <= data;
            if (addr[9:6] == 4'h4) begin
                case (addr[5:0])
                    6'd0:  s0  <= data;
                    6'd1:  s1  <= data;
                    6'd2:  s2  <= data;
                    6'd3:  s3  <= data;
                    6'd4:  s4  <= data;
                    6'd5:  s5  <= data;
                    6'd7:  s7  <= data;
                    6'd8:  s8  <= data;
                    6'd12: s12 <= data;
                    6'd13: s13 <= data;
                    6'd14: s14 <= data;
                    6'd18: s18 <= data;
                    6'd19: s19 <= data;
                    6'd22: s22 <= data;
                    6'd23: s23 <= data;
                    6'd27: s27 <= data;
                    6'h30: begin
                        cfg_b       <= data[0];
                        cfg_c       <= data[1];
                        cfg_echo    <= data[2];
                        cfg_f       <= data[3];
                        cfg_k       <= data[4];
                        cfg_n       <= data[5];
                        cfg_pulse   <= data[6];
                        cfg_verbose <= data[7];
                    end
                    6'h31: begin
                        cfg_l     <= data[1:0];
                        cfg_m     <= data[3:2];
                        cfg_quiet <= data[5:4];
                        cfg_w     <= data[7:6];
                    end
                    6'h32: begin
                        cfg_x      <= data[2:0];
                        cfg_y      <= data[3];
                        cfg_telnet <= data[4];
                        cfg_cid    <= data[6:5];
                    end
                    6'h33: begin
                        cfg_amp_a <= data[1:0];
                        cfg_amp_b <= data[3:2];
                        cfg_amp_c <= data[4];
                        cfg_amp_d <= data[6:5];
                        cfg_amp_l <= data[7];
                    end
                    6'h34: begin
                        cfg_amp_g <= data[1:0];
                        cfg_amp_h <= data[3:2];
                        cfg_amp_k <= data[5:4];
                        cfg_amp_r <= data[7:6];
                    end
                    6'h35: begin
                        cfg_amp_i <= data[2:0];
                        cfg_amp_m <= data[5:3];
                        cfg_amp_p <= data[6];
                        cfg_amp_s <= data[7];
                    end
                    6'h36: begin
                        cfg_amp_n <= data[3:0];
                        cfg_amp_u <= data[7:4];
                    end
                    6'h37: begin
                        cfg_amp_x <= data[1:0];
                        cfg_amp_y <= data[3:2];
                    end
                    default: ;
                endcase
            end
        end
    endtask

    task start_bcd(input [23:0] val, input [3:0] zpad, input [3:0] spad, input [4:0] ret_st);
        begin
            bcd_acc       <= 32'd0;
            bcd_sh        <= val;
            bcd_bit       <= 5'd24;
            bcd_zero_pad  <= zpad;
            bcd_space_pad <= spad;
            bcd_ret_state <= ret_st;
            em_state      <= EM_BCD_RUN;
        end
    endtask

    task start_emit(input [4:0] code, input [4:0] next_st);
        begin
            resp_code     <= code;
            m_after_emit  <= next_st;
            em_state      <= EM_START;
            screen_paused <= 1'b0;
            m_state       <= M_EMIT_RESP;
        end
    endtask

    task reset_call_stats;
        begin
            tx_chars      <= 24'd0;
            rx_chars      <= 24'd0;
            retrains_cnt  <= 8'd0;
            tx_xoff_sent  <= 1'b0;
            dte_rx_xoff_hold <= 1'b0;
            inact_tick_cnt <= 28'd0;
            inact_sec_cnt  <= 6'd0;
            inact_min_cnt  <= 8'd0;
            if (!cfg_k) begin
                call_tick_cnt <= 28'd0;
                call_hh       <= 7'd0;
                call_mm       <= 6'd0;
                call_ss       <= 6'd0;
            end
        end
    endtask
    // =========================================================================
    // 8. Main Synchronous Control Loop
    // =========================================================================
    always @(posedge clk) begin
        dte_tx_wr  <= 1'b0;
        hps_tx_wr  <= 1'b0;
        rx_push    <= 1'b0;
        tx_push    <= 1'b0;
        state_we   <= 1'b0;

        if (reset || !enable) begin
            // Reload NVRAM[nv_y_sel] -> Active Profile (NVRAM0/1 & Phonebook survive warm reset!)
            prof_src_base       <= nv_y_sel ? 10'h180 : 10'h140;
            prof_dst_base       <= 10'h100;
            prof_copy_idx       <= 6'd0;
            prof_copy_step      <= 1'b0;
            prof_after_state    <= M_BOOT_INIT;
            m_state             <= M_PROF_COPY;
            m_after_emit        <= M_CMD_IDLE;
            was_online_cmd      <= 1'b0;
            hps_dtr_n           <= 1'b0;
            rx_wptr             <= 11'd0;
            rx_rptr             <= 11'd0;
            tx_wptr             <= 9'd0;
            tx_rptr             <= 9'd0;
            cmd_len             <= 7'd0;
            last_len            <= 7'd0;
            active_len          <= 7'd0;
            use_last_buf        <= 1'b0;
            prev_was_a          <= 1'b0;
            pf_step             <= 2'd0;
            cur_cmd_ch          <= 8'h00;
            nxt_cmd_ch          <= 8'h00;
            dial_cur_raw        <= 8'h00;
            dial_raw0           <= 8'h00;
            dial_raw1           <= 8'h00;
            dial_short_mode     <= 1'b0;
            last_dial_len       <= 7'd0;
            last_dial_alpha     <= 1'b0;
            last_dial_dot       <= 1'b0;
            last_dial_colon     <= 1'b0;
            last_dial_quiet     <= 1'b0;
            last_dial_seps      <= 4'd0;
            last_dial_raw0      <= 8'h00;
            last_dial_raw1      <= 8'h00;
            cmd_h0              <= 8'h00;
            cmd_h1              <= 8'h00;
            cmd_h2              <= 8'h00;
            last_wr_step        <= 2'd0;
            last_wr_idx         <= 6'd0;
            last_wr_byte        <= 8'h00;
            off_hook            <= 1'b0;
            is_answer_mode      <= 1'b0;
            cfg_amp_t           <= 4'd0;
            dtr_seen_high       <= 1'b0;
            prev_dtr_high       <= 1'b0;
            hps_carrier_seen    <= 1'b0;
            tx_xoff_sent        <= 1'b0;
            dte_rx_xoff_hold    <= 1'b0;
            flow_char_pending   <= 1'b0;
            flow_char           <= 8'h00;
            disc_reason         <= DISC_NONE;
            tx_chars            <= 24'd0;
            rx_chars            <= 24'd0;
            retrains_cnt        <= 8'd0;
            call_tick_cnt       <= 28'd0;
            call_hh             <= 7'd0;
            call_mm             <= 6'd0;
            call_ss             <= 6'd0;
            tn_state            <= TN_DATA;
            tn_kind             <= 2'd0;
            tn_idx              <= 4'd0;
            tn_rem_bin          <= 1'b0;
            tn_rem_echo         <= 1'b0;
            tn_rem_sga          <= 1'b0;
            tn_loc_bin          <= 1'b0;
            tn_loc_sga          <= 1'b0;
            tn_loc_ttype        <= 1'b0;
            tn_loc_naws         <= 1'b0;
            guard_pre           <= 28'd0;
            guard_20ms_cnt      <= 8'd0;
            guard_quiet_ok      <= 1'b0;
            plus_cnt            <= 2'd0;
            pause_tick_cnt      <= 28'd0;
            pause_sec_cnt       <= 8'd0;
            s7_sec_cnt          <= 8'd0;
            test_tick_cnt       <= 28'd0;
            test_sec_cnt        <= 8'd0;
            inact_tick_cnt      <= 28'd0;
            inact_sec_cnt       <= 6'd0;
            inact_min_cnt       <= 8'd0;
            hps_llen            <= 5'd0;
            state_timer         <= 28'd0;
            dtr_hold_timer      <= 28'd0;
            do_hangup_req       <= 1'b0;
            boot_char_idx       <= 5'd0;
            dte_echo_pending    <= 1'b0;
            rx_pop_pending      <= 1'b0;
            tx_pop_pending      <= 1'b0;
            pending_ring        <= 1'b0;
            tx_ff_dup_pending   <= 1'b0;
            nc_match_idx        <= 4'd0;
            resp_code           <= R_NONE;
            em_state            <= EM_START;
            screen_paused       <= 1'b0;
            rom_sp              <= 2'd0;
            prev_hps_cts_high   <= 1'b0;
            prev_line_plugged   <= line_plugged;
            prev_init_hps_div   <= hps_div;
            midilink_reinit_req <= 1'b0;
        end else begin
            // Background mirror of typed command bytes into last_buf (0x040..0x07F)
            if (last_wr_step == 2'd2) begin
                write_state_ram(10'h040, "A");
                last_wr_step <= 2'd3;
            end else if (last_wr_step == 2'd3) begin
                write_state_ram(10'h041, "T");
                last_wr_step <= 2'd0;
            end else if (last_wr_step == 2'd1) begin
                write_state_ram({4'h1, last_wr_idx}, last_wr_byte);
                last_wr_step <= 2'd0;
            end

            if (rx_push && !rx_full) rx_wptr <= rx_wptr + 11'd1;
            if (tx_push && !tx_full) tx_wptr <= tx_wptr + 9'd1;

            if (dtr_hold_timer != 28'd0) begin
                hps_dtr_n      <= 1'b1;
                dtr_hold_timer <= dtr_hold_timer - 28'd1;
                if (dtr_hold_timer == 28'd1) hps_dtr_n <= 1'b0;
            end

            // Live 1 Hz HH:MM:SS call duration timer (0 dividers!)
            if (call_connected) begin
                if (call_tick_cnt + 28'd1 >= ONE_SEC_TICKS) begin
                    call_tick_cnt <= 28'd0;
                    if (call_ss == 6'd59) begin
                        call_ss <= 6'd0;
                        if (call_mm == 6'd59) begin
                            call_mm <= 6'd0;
                            if (call_hh < 7'd99) call_hh <= call_hh + 7'd1;
                        end else begin
                            call_mm <= call_mm + 6'd1;
                        end
                    end else begin
                        call_ss <= call_ss + 6'd1;
                    end
                end else begin
                    call_tick_cnt <= call_tick_cnt + 28'd1;
                end
            end

            // Detect line_plugged 0 -> 1 or HPS UART speed/open change for MidiLink boot init
            prev_hps_cts_high <= hps_cts_high;
            prev_line_plugged <= line_plugged;
            if (!prev_line_plugged && line_plugged) begin
                prev_init_hps_div   <= hps_div;
                midilink_reinit_req <= 1'b1;
            end else if (line_plugged && ((prev_hps_cts_high && !hps_cts_high) || (hps_div != prev_init_hps_div))) begin
                prev_init_hps_div   <= hps_div;
                midilink_reinit_req <= 1'b1;
            end

            if (dte_dtr_high) dtr_seen_high <= 1'b1;
            prev_dtr_high <= dte_dtr_high;

            // &H2 / &H3 Software XON/XOFF TX Flow Control backpressure to DTE
            if (m_state == M_ONLINE && (cfg_amp_h == 2'd2 || cfg_amp_h == 2'd3) && !flow_char_pending) begin
                if (!tx_xoff_sent && (tx_count >= 9'd384)) begin
                    tx_xoff_sent      <= 1'b1;
                    flow_char         <= s23;
                    flow_char_pending <= 1'b1;
                end else if (tx_xoff_sent && (tx_count <= 9'd128)) begin
                    tx_xoff_sent      <= 1'b0;
                    flow_char         <= s22;
                    flow_char_pending <= 1'b1;
                end
            end

            // DTR-drop handling (&D1 = Online Command Mode, &D2 = Hangup, &D3 = Hangup + ATZ Reset)
            if (dtr_seen_high && prev_dtr_high && !dte_dtr_high &&
                (m_state == M_ONLINE || m_state == M_ONLINE_CMD)) begin
                if (cfg_amp_d == 2'd1) begin
                    start_emit(R_OK, M_ONLINE_CMD);
                end else if (cfg_amp_d == 2'd2 || cfg_amp_d == 2'd3) begin
                    hps_dtr_n        <= 1'b1;
                    hps_carrier_seen <= 1'b0;
                    off_hook         <= 1'b0;
                    cfg_amp_t        <= 4'd0;
                    was_online_cmd   <= 1'b0;
                    disc_reason      <= DISC_DTR;
                    state_timer      <= 28'd0;
                    m_after_emit     <= M_CMD_IDLE;
                    resp_code        <= R_NO_CARRIER;
                    em_state         <= EM_START;
                    screen_paused    <= 1'b0;
                    if (cfg_amp_d == 2'd3) begin
                        prof_src_base    <= nv_y_sel ? 10'h180 : 10'h140;
                        prof_dst_base    <= 10'h100;
                        prof_copy_idx    <= 6'd0;
                        prof_copy_step   <= 1'b0;
                        prof_after_state <= M_HANGUP_PULSE;
                        m_state          <= M_PROF_COPY;
                    end else begin
                        m_state <= M_HANGUP_PULSE;
                    end
                end
            end

            // Drain TX FIFO to HPS UART (when line_plugged and not in &T1 local analog loopback)
            if (!hps_tx_busy && !hps_tx_wr) begin
                if (tx_pop_pending) begin
                    if (line_plugged) begin
                        hps_tx_byte <= tx_ram_q;
                        hps_tx_wr   <= 1'b1;
                    end
                    tx_rptr        <= tx_rptr + 9'd1;
                    tx_pop_pending <= 1'b0;
                end else if (!tx_empty && line_plugged && (cfg_amp_t != 4'd1) &&
                             (m_state == M_ONLINE || m_state == M_ONLINE_CMD ||
                              m_state == M_BOOT_INIT || m_state == M_DIAL_SEND ||
                              m_state == M_DIAL_WAIT)) begin
                    tx_pop_pending <= 1'b1;
                end
            end

            // Drain 2 KB RX FIFO / XON-XOFF / DTE echo to IIgs SCC
            if (!dte_tx_busy && !dte_tx_wr) begin
                if (rx_pop_pending) begin
                    dte_tx_byte    <= rx_ram_q;
                    dte_tx_wr      <= 1'b1;
                    rx_rptr        <= rx_rptr + 11'd1;
                    rx_chars       <= rx_chars + 24'd1;
                    rx_pop_pending <= 1'b0;
                end else if (flow_char_pending) begin
                    dte_tx_byte       <= flow_char;
                    dte_tx_wr         <= 1'b1;
                    flow_char_pending <= 1'b0;
                end else if (dte_echo_pending) begin
                    dte_tx_byte      <= dte_echo_char;
                    dte_tx_wr        <= 1'b1;
                    dte_echo_pending <= 1'b0;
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

            // Concurrent HPS incoming RING detector while idle
            if ((m_state == M_CMD_IDLE || (m_state == M_EMIT_RESP && m_after_emit == M_CMD_IDLE)) &&
                !pending_ring && line_plugged && (cfg_amp_t == 4'd0)) begin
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
                        hps_llen <= hps_llen + 5'd1;
                    end
                end
            end else if (m_state == M_RINGING || (m_state == M_EMIT_RESP && m_after_emit == M_RINGING) || pending_ring) begin
                if (hps_rx_stb) begin
                    if (hps_llen == 5'd31) begin
                        if (to_upper(hps_rx_byte) == nc_pattern(nc_match_idx)) begin
                            if (nc_match_idx == 4'd11) begin
                                nc_match_idx <= 4'd0;
                                s1           <= 8'd0;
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
                            nc_match_idx <= (hps_rx_byte == 8'h0A) ? 4'd1 : 4'd0;
                            if (!rx_full) begin
                                rx_push      <= 1'b1;
                                rx_push_data <= hps_rx_byte;
                            end
                        end
                    end else if (hps_rx_byte == 8'h0A) begin
                        if (hps_llen >= 5'd7 &&
                            hps_line[0] == "C" && hps_line[1] == "O" && hps_line[2] == "N") begin
                            hps_llen     <= 5'd31;
                            nc_match_idx <= 4'd1; // just saw LF of CONNECT line
                        end else begin
                            hps_llen <= 5'd0;
                        end
                    end else if (hps_rx_byte != 8'h0D && hps_llen < 5'd30) begin
                        if (hps_llen < 5'd7) hps_line[hps_llen[2:0]] <= to_upper(hps_rx_byte);
                        hps_llen <= hps_llen + 5'd1;
                    end
                end
            end

            // Concurrent HPS -> 2 KB RX FIFO + RFC 854 Telnet IAC capture while ONLINE
            if ((m_state == M_ONLINE || (m_state == M_EMIT_RESP && m_after_emit == M_ONLINE)) &&
                (cfg_amp_t != 4'd1)) begin
                if (hps_carrier) hps_carrier_seen <= 1'b1;

                if (hps_rx_stb) begin
                    if (hps_rx_byte == nc_pattern(nc_match_idx)) begin
                        if (nc_match_idx == 4'd11) begin
                            nc_match_idx     <= 4'd0;
                            hps_carrier_seen <= 1'b0;
                            off_hook         <= 1'b0;
                            cfg_amp_t        <= 4'd0;
                            disc_reason      <= DISC_REMOTE;
                            rx_rptr          <= rx_wptr;
                            rx_pop_pending   <= 1'b0;
                            hps_dtr_n        <= 1'b1;
                            state_timer      <= 28'd0;
                            m_after_emit     <= M_CMD_IDLE;
                            resp_code        <= R_NO_CARRIER;
                            em_state         <= EM_START;
                            screen_paused    <= 1'b0;
                            m_state          <= M_HANGUP_PULSE;
                        end else begin
                            nc_match_idx <= nc_match_idx + 4'd1;
                        end
                    end else begin
                        nc_match_idx <= (hps_rx_byte == 8'h0A) ? 4'd1 : 4'd0;
                    end

                    if (cfg_amp_t == 4'd3) begin
                        // &T3 Local Digital Loopback: loop incoming HPS RX bytes back to HPS TX FIFO
                        if (!tx_full && !tx_push) begin
                            tx_push      <= 1'b1;
                            tx_push_data <= hps_rx_byte;
                        end
                    end else if (!cfg_telnet) begin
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
                                if (tn_verb == 8'hFD) begin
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
                                end else if (tn_verb == 8'hFB) begin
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
                                end else if (tn_verb == 8'hFE) begin
                                    if (hps_rx_byte == 8'd0)  tn_loc_bin   <= 1'b0;
                                    if (hps_rx_byte == 8'd3)  tn_loc_sga   <= 1'b0;
                                    if (hps_rx_byte == 8'd24) tn_loc_ttype <= 1'b0;
                                    if (hps_rx_byte == 8'd31) tn_loc_naws  <= 1'b0;
                                end else if (tn_verb == 8'hFC) begin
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
                // Shared 64-byte profile copy micro-state:
                //   Boot/Reset (NVRAM[nv_y_sel] -> Active), AT&F0..2, AT&W0..1, ATZ0..5, &D3
                M_PROF_COPY: begin
                    if (state_we) begin
                        // wait 1 tick for pending write
                    end else if (!prof_copy_step) begin
                        prof_copy_step <= 1'b1;
                    end else begin
                        prof_copy_step <= 1'b0;
                        if (prof_src_base == 10'h100) begin
                            // Saving Active -> NVRAM0/1: zero S01 and pack live cfg_* into 0x30..0x37
                            if (prof_copy_idx == 6'd1)
                                write_state_ram(prof_dst_base + {4'd0, prof_copy_idx}, 8'd0);
                            else if (prof_copy_idx >= 6'h30 && prof_copy_idx <= 6'h37)
                                write_state_ram(prof_dst_base + {4'd0, prof_copy_idx}, pack_active_cfg(prof_copy_idx[2:0]));
                            else
                                write_state_ram(prof_dst_base + {4'd0, prof_copy_idx}, state_q);
                        end else begin
                            // Loading NVRAM/Factory -> Active (write_state_ram auto-unpacks live s* & cfg_*)
                            write_state_ram(prof_dst_base + {4'd0, prof_copy_idx},
                                            (prof_copy_idx == 6'd1) ? 8'd0 : state_q);
                        end
                        if (prof_copy_idx == 6'd63) begin
                            pf_step <= 2'd0;
                            m_state <= prof_after_state;
                        end else begin
                            prof_copy_idx <= prof_copy_idx + 6'd1;
                        end
                    end
                end

                M_BOOT_INIT: begin
                    if (!line_plugged) begin
                        // UART Mode = None (hps_uart_speed == 0): emit 0 bytes on hps_txd!
                        state_timer <= 28'd0;
                        hps_llen    <= 5'd0;
                        m_state     <= M_CMD_IDLE;
                    end else if (dtr_hold_timer == 28'd0) begin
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
                    if (m_state == M_CMD_IDLE && !pending_ring) begin
                        is_answer_mode <= 1'b0;
                        // S18 Test Timer auto-termination for &T8 command-mode self-test
                        if ((cfg_amp_t == 4'd8 || cfg_amp_t == 4'd7) && (s18 != 8'd0) && !dte_rx_stb) begin
                            if (test_tick_cnt + 28'd1 >= ONE_SEC_TICKS) begin
                                test_tick_cnt <= 28'd0;
                                if (test_sec_cnt + 8'd1 >= s18) begin
                                    cfg_amp_t      <= 4'd0;
                                    off_hook       <= 1'b0;
                                    sreg_query_val <= 8'd0;
                                    start_emit(R_SREG_VAL, M_CMD_IDLE);
                                end else begin
                                    test_sec_cnt <= test_sec_cnt + 8'd1;
                                end
                            end else begin
                                test_tick_cnt <= test_tick_cnt + 28'd1;
                            end
                        end
                    end

                    if (m_state == M_CMD_IDLE && midilink_reinit_req && line_plugged &&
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
                            em_state     <= EM_START;
                            m_state      <= M_HANGUP_PULSE;
                        end else begin
                            dtr_hold_timer <= 28'd0;
                            hps_dtr_n      <= 1'b0;
                            s1             <= 8'd1;
                            is_answer_mode <= 1'b1;
                            state_timer    <= 28'd0;
                            if (force_auto_ans || s0 == 8'd1) begin
                                off_hook       <= 1'b1;
                                guard_pre      <= 28'd0;
                                guard_20ms_cnt <= 8'd0;
                                guard_quiet_ok <= 1'b0;
                                plus_cnt       <= 2'd0;
                                reset_call_stats();
                                start_emit(R_CONNECT, M_ONLINE);
                            end else begin
                                start_emit(R_RING, M_RINGING);
                            end
                        end
                    end

                    if (m_state == M_ONLINE_CMD && (cfg_amp_t == 4'd0)) begin
                        if (hps_carrier) hps_carrier_seen <= 1'b1;
                        if (hps_carrier_seen && !hps_carrier) begin
                            hps_carrier_seen <= 1'b0;
                            off_hook         <= 1'b0;
                            disc_reason      <= DISC_REMOTE;
                            start_emit(R_NO_CARRIER, M_CMD_IDLE);
                        end else if (hps_rx_stb) begin
                            if (to_upper(hps_rx_byte) == nc_pattern(nc_match_idx)) begin
                                if (nc_match_idx == 4'd11) begin
                                    nc_match_idx <= 4'd0;
                                    off_hook     <= 1'b0;
                                    disc_reason  <= DISC_REMOTE;
                                    start_emit(R_NO_CARRIER, M_CMD_IDLE);
                                end else begin
                                    nc_match_idx <= nc_match_idx + 4'd1;
                                end
                            end else begin
                                nc_match_idx <= (hps_rx_byte == 8'h0A) ? 4'd1 : 4'd0;
                            end
                        end
                    end

                    if (dte_rx_stb) begin
                        if (cmd_len == 7'd0 && (to_upper(dte_rx_byte) == "A")) begin
                            prev_was_a <= 1'b1;
                            cmd_h0     <= "A";
                            write_state_ram(10'h000, "A");
                            cmd_len    <= 7'd1;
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
                                parse_substate    <= 5'd0;
                                pending_resp_code <= R_OK;
                                do_hangup_req     <= 1'b0;
                                was_online_cmd    <= (m_state == M_ONLINE_CMD);
                                m_state           <= M_PARSE_CMD;
                            end else begin
                                start_emit(R_ERROR, m_state);
                            end
                        end else begin
                            prev_was_a <= 1'b0;
                            if (dte_rx_byte == s3) begin
                                if (cfg_echo) begin dte_echo_char <= dte_rx_byte; dte_echo_pending <= 1'b1; end
                                if (cmd_len >= 7'd2 &&
                                    to_upper(cmd_h0) == "A" && to_upper(cmd_h1) == "T") begin
                                    last_len          <= cmd_len;
                                    use_last_buf      <= 1'b0;
                                    active_len        <= cmd_len;
                                    parse_idx         <= 7'd2;
                                    pf_step           <= 2'd0;
                                    parse_substate    <= 5'd0;
                                    pending_resp_code <= R_OK;
                                    do_hangup_req     <= 1'b0;
                                    was_online_cmd    <= (m_state == M_ONLINE_CMD);
                                    m_state           <= M_PARSE_CMD;
                                end else begin
                                    cmd_len <= 7'd0;
                                end
                            end else if (!s5[7] && (dte_rx_byte == s5 || dte_rx_byte == 8'h7F)) begin
                                // S5 >= 128 disables BS; BS never deletes "AT" below index 2 once typed
                                if (cmd_len > 7'd2 || cmd_len == 7'd1) begin
                                    cmd_len <= cmd_len - 7'd1;
                                    if (cfg_echo) begin dte_echo_char <= dte_rx_byte; dte_echo_pending <= 1'b1; end
                                end
                            end else if (dte_rx_byte == s4) begin
                                // ignore LF
                            end else if (cmd_len == 7'd0) begin
                                // ignore non-'A'
                            end else if (cmd_len == 7'd1 && to_upper(dte_rx_byte) != "T") begin
                                if (to_upper(dte_rx_byte) == "A") begin
                                    cmd_h0     <= "A";
                                    write_state_ram(10'h000, "A");
                                    cmd_len    <= 7'd1;
                                    prev_was_a <= 1'b1;
                                end else begin
                                    cmd_len <= 7'd0;
                                end
                                if (cfg_echo) begin dte_echo_char <= dte_rx_byte; dte_echo_pending <= 1'b1; end
                            end else if (cmd_len < 7'd63) begin
                                write_state_ram({4'h0, cmd_len[5:0]}, dte_rx_byte);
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
                        if (dte_rx_byte == s3) begin
                            if (cmd_len >= 7'd3 &&
                                to_upper(cmd_h0) == "A" && to_upper(cmd_h1) == "T" &&
                                to_upper(cmd_h2) == "A") begin
                                cmd_len        <= 7'd0;
                                hps_llen       <= 5'd0;
                                s1             <= 8'd0;
                                off_hook       <= 1'b1;
                                is_answer_mode <= 1'b1;
                                guard_pre      <= 28'd0;
                                guard_20ms_cnt <= 8'd0;
                                guard_quiet_ok <= 1'b0;
                                plus_cnt       <= 2'd0;
                                reset_call_stats();
                                start_emit(R_CONNECT, M_ONLINE);
                            end else if (cmd_len >= 7'd3 &&
                                         to_upper(cmd_h0) == "A" && to_upper(cmd_h1) == "T" &&
                                         to_upper(cmd_h2) == "H") begin
                                cmd_len        <= 7'd0;
                                s1             <= 8'd0;
                                off_hook       <= 1'b0;
                                is_answer_mode <= 1'b0;
                                hps_dtr_n      <= 1'b1;
                                state_timer    <= 28'd0;
                                m_after_emit   <= M_CMD_IDLE;
                                resp_code      <= R_OK;
                                em_state       <= EM_START;
                                m_state        <= M_HANGUP_PULSE;
                            end else begin
                                cmd_len <= 7'd0;
                            end
                        end else if (!s5[7] && (dte_rx_byte == s5 || dte_rx_byte == 8'h7F)) begin
                            if (cmd_len > 7'd2 || cmd_len == 7'd1) cmd_len <= cmd_len - 7'd1;
                        end else if (dte_rx_byte != s4 && cmd_len < 7'd63) begin
                            write_state_ram({4'h0, cmd_len[5:0]}, dte_rx_byte);
                            if (cmd_len == 7'd0) cmd_h0 <= dte_rx_byte;
                            if (cmd_len == 7'd1) cmd_h1 <= dte_rx_byte;
                            if (cmd_len == 7'd2) cmd_h2 <= dte_rx_byte;
                            cmd_len <= cmd_len + 7'd1;
                        end
                    end else if (state_timer >= RING_HOLD_TICKS) begin
                        state_timer <= 28'd0;
                        if (s1 >= 8'd10) begin
                            s1             <= 8'd0;
                            is_answer_mode <= 1'b0;
                            hps_dtr_n      <= 1'b1;
                            m_after_emit   <= M_CMD_IDLE;
                            resp_code      <= R_NONE;
                            em_state       <= EM_START;
                            m_state        <= M_HANGUP_PULSE;
                        end else begin
                            s1 <= s1 + 8'd1;
                            if (s0 != 8'd0 && !dte_dtr_busy_out && (s1 + 8'd1) >= s0) begin
                                hps_llen       <= 5'd0;
                                s1             <= 8'd0;
                                off_hook       <= 1'b1;
                                is_answer_mode <= 1'b1;
                                guard_pre      <= 28'd0;
                                guard_20ms_cnt <= 8'd0;
                                guard_quiet_ok <= 1'b0;
                                plus_cnt       <= 2'd0;
                                reset_call_stats();
                                start_emit(R_CONNECT, M_ONLINE);
                            end else begin
                                start_emit(R_RING, M_RINGING);
                            end
                        end
                    end
                end
                M_PARSE_CMD: begin
                    if (state_we) begin
                        // wait 1 tick for pending state_ram write to commit
                    end else if (parse_substate == 5'd18 || parse_substate == 5'd24) begin
                        // Direct S-register read / bit-RMW at state_ram[0x100 + parse_sreg_idx]
                        if (pf_step == 2'd0) begin
                            pf_step <= 2'd1;
                        end else begin
                            pf_step <= 2'd0;
                            if (parse_substate == 5'd18) begin
                                if (!parse_sreg_rd_mode) begin
                                    sreg_query_val    <= (parse_sreg_idx == 6'd1) ? s1 : state_q;
                                    pending_resp_code <= R_SREG_VAL;
                                end else begin
                                    sreg_query_val    <= {7'd0, ((parse_sreg_idx == 6'd1) ? s1[parse_bit_idx] : state_q[parse_bit_idx])};
                                    pending_resp_code <= R_BIT_VAL;
                                end
                            end else begin
                                write_state_ram({4'h4, parse_sreg_idx},
                                    parse_num[0] ? (state_q | (8'd1 << parse_bit_idx))
                                                 : (state_q & ~(8'd1 << parse_bit_idx)));
                            end
                            parse_substate <= 5'd0;
                        end
                    end else if (pf_step == 2'd0) begin
                        pf_step <= 2'd1;
                    end else if (pf_step == 2'd1) begin
                        cur_cmd_ch <= state_q;
                        pf_step    <= 2'd2;
                    end else if (pf_step == 2'd2) begin
                        nxt_cmd_ch <= state_q;
                        pf_step    <= 2'd3;
                    end else begin
                        pf_step <= 2'd0;
                        if (parse_idx < active_len && cur_cmd_ch == " " && parse_substate != 5'd15) begin
                            parse_idx <= parse_idx + 7'd1;
                        end else if (parse_substate == 5'd0) begin
                            if (parse_idx >= active_len) begin
                                cmd_len      <= 7'd0;
                                m_after_emit <= was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE;
                                resp_code    <= pending_resp_code;
                                em_state     <= EM_START;
                                screen_paused <= 1'b0;
                                m_state      <= do_hangup_req ? M_HANGUP_PULSE : M_EMIT_RESP;
                            end else begin
                                case (cur_cmd_up)
                                    ";", ",": parse_idx <= parse_idx + 7'd1;
                                    "$": begin
                                        parse_idx         <= parse_idx + 7'd1;
                                        pending_resp_code <= R_HELP_BASIC;
                                    end
                                    "D": begin
                                        parse_idx      <= parse_idx + 7'd1;
                                        dpre_stage     <= 3'd0;
                                        pf_step        <= 2'd0;
                                        cmd_len        <= 7'd0;
                                        is_answer_mode <= 1'b0;
                                        m_state        <= M_DIAL_PRE;
                                    end
                                    "A": begin
                                        cmd_len        <= 7'd0;
                                        s1             <= 8'd0;
                                        is_answer_mode <= 1'b1;
                                        guard_pre      <= 28'd0;
                                        guard_20ms_cnt <= 8'd0;
                                        guard_quiet_ok <= 1'b0;
                                        plus_cnt       <= 2'd0;
                                        if (hps_carrier) begin
                                            off_hook <= 1'b1;
                                            reset_call_stats();
                                            start_emit(R_CONNECT, M_ONLINE);
                                        end else begin
                                            off_hook    <= 1'b0;
                                            disc_reason <= DISC_TIMEO;
                                            start_emit(R_NO_CARRIER, M_CMD_IDLE);
                                        end
                                    end
                                    "P": begin cfg_pulse <= 1'b1; parse_idx <= parse_idx + 7'd1; end
                                    "T": begin cfg_pulse <= 1'b0; parse_idx <= parse_idx + 7'd1; end
                                    "N": begin
                                        if (parse_idx + 7'd2 < active_len &&
                                            to_upper(nxt_cmd_ch) == "E" && to_upper(nx2_cmd_ch) == "T") begin
                                            parse_idx       <= parse_idx + 7'd3;
                                            parse_cmd_let   <= "t";
                                            parse_num       <= 16'd0;
                                            parse_has_digit <= 1'b0;
                                            parse_substate  <= 5'd1;
                                        end else begin
                                            parse_idx       <= parse_idx + 7'd1;
                                            parse_cmd_let   <= "N";
                                            parse_num       <= 16'd0;
                                            parse_has_digit <= 1'b0;
                                            parse_substate  <= 5'd1;
                                        end
                                    end
                                    "B", "C", "E", "F", "H", "I", "K", "L", "M", "O", "Q", "V", "W", "X", "Y", "Z": begin
                                        parse_idx       <= parse_idx + 7'd1;
                                        parse_cmd_let   <= cur_cmd_up;
                                        parse_num       <= 16'd0;
                                        parse_has_digit <= 1'b0;
                                        parse_substate  <= 5'd1;
                                    end
                                    "S": begin
                                        if (parse_idx + 7'd1 < active_len && nxt_cmd_ch == "$") begin
                                            parse_idx         <= parse_idx + 7'd2;
                                            pending_resp_code <= R_HELP_SREG;
                                        end else begin
                                            parse_idx       <= parse_idx + 7'd1;
                                            parse_num       <= 16'd0;
                                            parse_has_digit <= 1'b0;
                                            parse_substate  <= 5'd16;
                                        end
                                    end
                                    "&": begin parse_idx <= parse_idx + 7'd1; parse_substate <= 5'd11; end
                                    "#": begin parse_idx <= parse_idx + 7'd1; parse_substate <= 5'd21; end
                                    8'h5C, "%": begin
                                        parse_idx      <= (parse_idx + 7'd1 < active_len) ? (parse_idx + 7'd2) : active_len;
                                        parse_substate <= 5'd22;
                                    end
                                    "+": begin
                                        parse_idx      <= parse_idx + 7'd1;
                                        parse_substate <= 5'd23;
                                    end
                                    default: begin
                                        cmd_len <= 7'd0;
                                        start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                    end
                                endcase
                            end
                        end else if (parse_substate == 5'd1) begin
                            // Unified numeric collector & dispatcher for basic commands
                            if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                                parse_num       <= parse_num_x10 + {12'd0, cur_cmd_ch[3:0]};
                                parse_has_digit <= 1'b1;
                                parse_idx       <= parse_idx + 7'd1;
                            end else begin
                                case (parse_cmd_let)
                                    "B": if (parse_num <= 16'd1) begin cfg_b <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "C": if (parse_num <= 16'd1) begin cfg_c <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "E": if (parse_num <= 16'd1) begin cfg_echo <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "F": if (parse_num <= 16'd1) begin cfg_f <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "H": begin
                                        if (parse_num == 16'd0) begin
                                            if (was_online_cmd || hps_carrier || cfg_amp_t == 4'd1 || cfg_amp_t == 4'd3)
                                                disc_reason <= DISC_LOCAL;
                                            off_hook         <= 1'b0;
                                            cfg_amp_t        <= 4'd0;
                                            was_online_cmd   <= 1'b0;
                                            hps_carrier_seen <= 1'b0;
                                            do_hangup_req    <= 1'b1;
                                            parse_substate   <= 5'd0;
                                        end else if (parse_num == 16'd1) begin
                                            off_hook       <= 1'b1;
                                            parse_substate <= 5'd0;
                                        end else begin
                                            cmd_len <= 7'd0;
                                            start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                        end
                                    end
                                    "I": begin
                                        if (parse_num > 16'd11) begin
                                            cmd_len <= 7'd0;
                                            start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                        end else begin
                                            case (parse_num[3:0])
                                                4'd0:  pending_resp_code <= R_INFO_I0;
                                                4'd1:  pending_resp_code <= R_INFO_I1;
                                                4'd2:  pending_resp_code <= R_INFO_I2;
                                                4'd3:  pending_resp_code <= R_INFO_I3;
                                                4'd4:  pending_resp_code <= R_INFO_I4;
                                                4'd5:  pending_resp_code <= R_INFO_I5;
                                                4'd6:  pending_resp_code <= R_INFO_I6;
                                                4'd7:  pending_resp_code <= R_INFO_I7;
                                                4'd9:  pending_resp_code <= R_INFO_I9;
                                                4'd11: pending_resp_code <= R_INFO_I11;
                                                default: pending_resp_code <= R_OK;
                                            endcase
                                            parse_substate <= 5'd0;
                                        end
                                    end
                                    "K": if (parse_num <= 16'd1) begin cfg_k <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "L": if (parse_num <= 16'd3) begin cfg_l <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "M": if (parse_num <= 16'd3) begin cfg_m <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "N": if (parse_num <= 16'd1) begin cfg_n <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "t": if (parse_num <= 16'd1) begin cfg_telnet <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "O": begin
                                        if (parse_num > 16'd2) begin
                                            cmd_len <= 7'd0;
                                            start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                        end else if (was_online_cmd || cfg_amp_t == 4'd1 || cfg_amp_t == 4'd3) begin
                                            if (parse_num == 16'd1) retrains_cnt <= retrains_cnt + 8'd1;
                                            cmd_len        <= 7'd0;
                                            guard_pre      <= 28'd0;
                                            guard_20ms_cnt <= 8'd0;
                                            guard_quiet_ok <= 1'b0;
                                            plus_cnt       <= 2'd0;
                                            start_emit(R_CONNECT, M_ONLINE);
                                        end else begin
                                            cmd_len <= 7'd0;
                                            start_emit(R_NO_CARRIER, M_CMD_IDLE);
                                        end
                                    end
                                    "Q": if (parse_num <= 16'd2) begin cfg_quiet <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "V": if (parse_num <= 16'd1) begin cfg_verbose <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "W": if (parse_num <= 16'd2) begin cfg_w <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "X": if (parse_num <= 16'd7) begin cfg_x <= parse_num[2:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len <= 7'd0; start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE); end
                                    "Y": if (parse_num <= 16'd1) begin
                                             cfg_y          <= parse_num[0];
                                             nv_y_sel       <= parse_num[0];
                                             parse_substate <= 5'd0;
                                         end else begin
                                             cmd_len <= 7'd0;
                                             start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                         end
                                    "Z": begin
                                        if (parse_num > 16'd5) begin
                                            cmd_len <= 7'd0;
                                            start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                        end else begin
                                            off_hook  <= 1'b0;
                                            cfg_amp_t <= 4'd0;
                                            if (was_online_cmd || hps_carrier) begin
                                                was_online_cmd   <= 1'b0;
                                                hps_carrier_seen <= 1'b0;
                                                disc_reason      <= DISC_LOCAL;
                                                do_hangup_req    <= 1'b1;
                                            end
                                            case (parse_num[2:0])
                                                3'd0: prof_src_base <= nv_y_sel ? 10'h180 : 10'h140;
                                                3'd1: prof_src_base <= 10'h140;
                                                3'd2: prof_src_base <= 10'h180;
                                                3'd3: prof_src_base <= 10'h1C0;
                                                3'd4: prof_src_base <= 10'h200;
                                                default: prof_src_base <= 10'h240;
                                            endcase
                                            prof_dst_base    <= 10'h100;
                                            prof_copy_idx    <= 6'd0;
                                            prof_copy_step   <= 1'b0;
                                            prof_after_state <= M_PARSE_CMD;
                                            parse_substate   <= 5'd0;
                                            pf_step          <= 2'd0;
                                            m_state          <= M_PROF_COPY;
                                        end
                                    end
                                    default: parse_substate <= 5'd0;
                                endcase
                            end
                        end else if (parse_substate == 5'd11) begin
                            // '&' command dispatch
                            if (parse_idx >= active_len) begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end else if (cur_cmd_ch == "$") begin
                                parse_idx         <= parse_idx + 7'd1;
                                pending_resp_code <= R_HELP_AMP;
                                parse_substate    <= 5'd0;
                            end else if (cur_cmd_up == "Z") begin
                                parse_idx      <= parse_idx + 7'd1;
                                z_store_slot   <= 2'd0;
                                parse_substate <= 5'd13;
                            end else begin
                                parse_cmd_let   <= cur_cmd_up;
                                parse_idx       <= parse_idx + 7'd1;
                                parse_num       <= 16'd0;
                                parse_has_digit <= 1'b0;
                                parse_substate  <= 5'd12;
                            end
                        end else if (parse_substate == 5'd12) begin
                            if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                                parse_num       <= parse_num_x10 + {12'd0, cur_cmd_ch[3:0]};
                                parse_has_digit <= 1'b1;
                                parse_idx       <= parse_idx + 7'd1;
                            end else begin
                                case (parse_cmd_let)
                                    "A": if (parse_num <= 16'd3) begin cfg_amp_a <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "B": if (parse_num <= 16'd2) begin cfg_amp_b <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "C": if (parse_num <= 16'd1) begin cfg_amp_c <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "D": if (parse_num <= 16'd3) begin cfg_amp_d <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "F": begin
                                        if (parse_num > 16'd2) begin
                                            cmd_len <= 7'd0;
                                            start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                        end else begin
                                            if (!parse_has_digit || parse_num == 16'd1)
                                                prof_src_base <= 10'h200; // &F / &F1 (HW flow)
                                            else if (parse_num == 16'd0)
                                                prof_src_base <= 10'h1C0; // &F0 (No flow)
                                            else
                                                prof_src_base <= 10'h240; // &F2 (SW flow)
                                            prof_dst_base    <= 10'h100;
                                            prof_copy_idx    <= 6'd0;
                                            prof_copy_step   <= 1'b0;
                                            prof_after_state <= M_PARSE_CMD;
                                            parse_substate   <= 5'd0;
                                            pf_step          <= 2'd0;
                                            m_state          <= M_PROF_COPY;
                                        end
                                    end
                                    "G": if (parse_num <= 16'd2) begin cfg_amp_g <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "H": if (parse_num <= 16'd3) begin cfg_amp_h <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "I": if (parse_num <= 16'd5) begin
                                             cfg_amp_i <= parse_num[2:0];
                                             if (parse_num == 16'd0) dte_rx_xoff_hold <= 1'b0;
                                             parse_substate <= 5'd0;
                                         end else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "K": if (parse_num <= 16'd3) begin cfg_amp_k <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "L": if (parse_num <= 16'd1) begin cfg_amp_l <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "M": if (parse_num <= 16'd5) begin cfg_amp_m <= parse_num[2:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "N": if (parse_num <= 16'd14) begin cfg_amp_n <= parse_num[3:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "P": if (parse_num <= 16'd1) begin cfg_amp_p <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "R": if (parse_num <= 16'd2) begin
                                             cfg_amp_r <= parse_has_digit ? parse_num[1:0] : 2'd1;
                                             parse_substate <= 5'd0;
                                         end else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "S": if (parse_num <= 16'd1) begin cfg_amp_s <= parse_num[0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "T": begin
                                        if (parse_num > 16'd8 || (parse_has_digit && parse_num == 16'd2)) begin
                                            cmd_len <= 7'd0;
                                            start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                        end else if (parse_has_digit && parse_num == 16'd0) begin
                                            if (cfg_amp_t == 4'd8 || cfg_amp_t == 4'd7) begin
                                                sreg_query_val    <= 8'd0;
                                                pending_resp_code <= R_SREG_VAL;
                                            end
                                            if (cfg_amp_t == 4'd1 || cfg_amp_t == 4'd3) begin
                                                was_online_cmd <= 1'b0;
                                            end
                                            off_hook       <= 1'b0;
                                            cfg_amp_t      <= 4'd0;
                                            parse_substate <= 5'd0;
                                        end else if (parse_num == 16'd1 || parse_num == 16'd3) begin
                                            cfg_amp_t      <= parse_num[3:0];
                                            off_hook       <= 1'b1;
                                            test_tick_cnt  <= 28'd0;
                                            test_sec_cnt   <= 8'd0;
                                            guard_pre      <= 28'd0;
                                            guard_20ms_cnt <= 8'd0;
                                            guard_quiet_ok <= 1'b0;
                                            plus_cnt       <= 2'd0;
                                            cmd_len        <= 7'd0;
                                            rx_wptr        <= 11'd0;
                                            rx_rptr        <= 11'd0;
                                            rx_pop_pending <= 1'b0;
                                            reset_call_stats();
                                            start_emit(R_CONNECT, M_ONLINE);
                                        end else if (!parse_has_digit || parse_num == 16'd4 || parse_num == 16'd5) begin
                                            parse_substate <= 5'd0;
                                        end else if (parse_num == 16'd6 || parse_num == 16'd7) begin
                                            if (!call_connected) begin
                                                cmd_len <= 7'd0;
                                                start_emit(R_ERROR, M_CMD_IDLE);
                                            end else begin
                                                cfg_amp_t      <= parse_num[3:0];
                                                test_tick_cnt  <= 28'd0;
                                                test_sec_cnt   <= 8'd0;
                                                parse_substate <= 5'd0;
                                            end
                                        end else begin // &T8 local analog self-test in command mode
                                            cfg_amp_t      <= 4'd8;
                                            off_hook       <= 1'b1;
                                            test_tick_cnt  <= 28'd0;
                                            test_sec_cnt   <= 8'd0;
                                            parse_substate <= 5'd0;
                                        end
                                    end
                                    "U": if (parse_num <= 16'd14) begin cfg_amp_u <= parse_num[3:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "V": if (!parse_has_digit || parse_num <= 16'd1) begin
                                             pending_resp_code <= R_INFO_AMPV;
                                             parse_substate    <= 5'd0;
                                         end else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "W": begin
                                        if (parse_num > 16'd1) begin
                                            cmd_len <= 7'd0;
                                            start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                        end else begin
                                            if (!parse_has_digit || parse_num == 16'd0) begin
                                                nv_y_sel      <= cfg_y;
                                                prof_dst_base <= 10'h140;
                                            end else begin
                                                if (cfg_y) nv_y_sel <= 1'b1;
                                                prof_dst_base <= 10'h180;
                                            end
                                            prof_src_base    <= 10'h100;
                                            prof_copy_idx    <= 6'd0;
                                            prof_copy_step   <= 1'b0;
                                            prof_after_state <= M_PARSE_CMD;
                                            parse_substate   <= 5'd0;
                                            pf_step          <= 2'd0;
                                            m_state          <= M_PROF_COPY;
                                        end
                                    end
                                    "X": if (parse_num <= 16'd2) begin cfg_amp_x <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    "Y": if (parse_num <= 16'd3) begin cfg_amp_y <= parse_num[1:0]; parse_substate <= 5'd0; end
                                         else begin cmd_len<=0; start_emit(R_ERROR, was_online_cmd?M_ONLINE_CMD:M_CMD_IDLE); end
                                    default: begin
                                        cmd_len <= 7'd0;
                                        start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                                    end
                                endcase
                            end
                        end else if (parse_substate == 5'd13) begin
                            // &Z... phonebook dispatch
                            if (parse_idx < active_len && cur_cmd_up == "L" &&
                                (parse_idx + 7'd1 < active_len) && nxt_cmd_ch == "?") begin
                                z_query_is_last   <= 1'b1;
                                pending_resp_code <= R_Z_QUERY;
                                parse_idx         <= parse_idx + 7'd2;
                                parse_substate    <= 5'd0;
                            end else if (parse_idx < active_len && cur_cmd_ch >= "0" && cur_cmd_ch <= "3") begin
                                z_store_slot   <= cur_cmd_ch[1:0];
                                parse_idx      <= parse_idx + 7'd1;
                                parse_substate <= 5'd14;
                            end else if (parse_idx < active_len && cur_cmd_ch == "?") begin
                                z_query_is_last   <= 1'b0;
                                z_query_slot      <= 2'd0;
                                pending_resp_code <= R_Z_QUERY;
                                parse_idx         <= parse_idx + 7'd1;
                                parse_substate    <= 5'd0;
                            end else if (parse_idx < active_len && cur_cmd_ch == "=") begin
                                z_store_slot   <= 2'd0;
                                parse_idx      <= parse_idx + 7'd1;
                                parse_substate <= 5'd15;
                            end else begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end
                        end else if (parse_substate == 5'd14) begin
                            if (parse_idx < active_len && cur_cmd_ch == "?") begin
                                z_query_is_last   <= 1'b0;
                                z_query_slot      <= z_store_slot;
                                pending_resp_code <= R_Z_QUERY;
                                parse_idx         <= parse_idx + 7'd1;
                                parse_substate    <= 5'd0;
                            end else if (parse_idx < active_len && cur_cmd_ch == "=") begin
                                parse_idx      <= parse_idx + 7'd1;
                                parse_substate <= 5'd15;
                            end else begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end
                        end else if (parse_substate == 5'd15) begin
                            if (parse_idx < active_len && cur_cmd_ch == " ") begin
                                parse_idx <= parse_idx + 7'd1;
                            end else if (parse_idx >= active_len) begin
                                write_state_ram(10'h280 + {2'b00, z_store_slot, 6'd0}, 8'd0);
                                parse_substate <= 5'd0;
                            end else if (cur_cmd_up == "L" &&
                                         (parse_idx + 7'd1 >= active_len ||
                                          (nxt_cmd_ch == " " && (parse_idx + 7'd2 >= active_len || nx2_cmd_ch == " ")))) begin
                                z_store_from_last <= 1'b1;
                                z_store_len       <= last_dial_len[5:0];
                                z_store_idx       <= 6'd0;
                                z_store_step      <= 2'd0;
                                parse_idx         <= active_len;
                                m_state           <= M_Z_STORE;
                            end else begin
                                z_store_from_last <= 1'b0;
                                z_store_len       <= 6'd0;
                                z_store_idx       <= 6'd0;
                                z_store_step      <= 2'd0;
                                m_state           <= M_Z_STORE;
                            end
                        end else if (parse_substate == 5'd16) begin
                            // S-register index r
                            if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                                parse_num       <= parse_num_x10 + {12'd0, cur_cmd_ch[3:0]};
                                parse_has_digit <= 1'b1;
                                parse_idx       <= parse_idx + 7'd1;
                            end else if (parse_num > 16'd47) begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end else if (parse_idx < active_len && cur_cmd_ch == "=") begin
                                parse_sreg_idx  <= parse_num[5:0];
                                parse_num       <= 16'd0;
                                parse_has_digit <= 1'b0;
                                parse_idx       <= parse_idx + 7'd1;
                                parse_substate  <= 5'd17;
                            end else if (parse_idx < active_len && cur_cmd_ch == "?") begin
                                parse_sreg_idx     <= parse_num[5:0];
                                parse_sreg_rd_mode <= 1'b0;
                                parse_idx          <= parse_idx + 7'd1;
                                pf_step            <= 2'd0;
                                parse_substate     <= 5'd18;
                            end else if (parse_idx < active_len && cur_cmd_ch == ".") begin
                                parse_sreg_idx  <= parse_num[5:0];
                                parse_num       <= 16'd0;
                                parse_has_digit <= 1'b0;
                                parse_idx       <= parse_idx + 7'd1;
                                parse_substate  <= 5'd19;
                            end else begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end
                        end else if (parse_substate == 5'd17) begin
                            // ATSr=n value
                            if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                                parse_num       <= parse_num_x10 + {12'd0, cur_cmd_ch[3:0]};
                                parse_has_digit <= 1'b1;
                                parse_idx       <= parse_idx + 7'd1;
                            end else if (!parse_has_digit || parse_num > 16'd255) begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end else begin
                                write_state_ram({4'h4, parse_sreg_idx}, parse_num[7:0]);
                                parse_substate <= 5'd0;
                            end
                        end else if (parse_substate == 5'd19) begin
                            // ATSr.b bit index (0..7)
                            if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                                parse_num       <= parse_num_x10 + {12'd0, cur_cmd_ch[3:0]};
                                parse_has_digit <= 1'b1;
                                parse_idx       <= parse_idx + 7'd1;
                            end else if (!parse_has_digit || parse_num > 16'd7) begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end else if (parse_idx < active_len && cur_cmd_ch == "?") begin
                                parse_bit_idx      <= parse_num[2:0];
                                parse_sreg_rd_mode <= 1'b1;
                                parse_idx          <= parse_idx + 7'd1;
                                pf_step            <= 2'd0;
                                parse_substate     <= 5'd18;
                            end else if (parse_idx < active_len && cur_cmd_ch == "=") begin
                                parse_bit_idx   <= parse_num[2:0];
                                parse_num       <= 16'd0;
                                parse_has_digit <= 1'b0;
                                parse_idx       <= parse_idx + 7'd1;
                                parse_substate  <= 5'd20;
                            end else begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end
                        end else if (parse_substate == 5'd20) begin
                            // ATSr.b=n bit value (0..1)
                            if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                                parse_num       <= parse_num_x10 + {12'd0, cur_cmd_ch[3:0]};
                                parse_has_digit <= 1'b1;
                                parse_idx       <= parse_idx + 7'd1;
                            end else if (!parse_has_digit || parse_num > 16'd1) begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end else begin
                                pf_step        <= 2'd0;
                                parse_substate <= 5'd24;
                            end
                        end else if (parse_substate == 5'd21) begin
                            // #CID=0..2 / #CID? / #CID=?
                            if (parse_idx + 7'd2 < active_len &&
                                cur_cmd_up == "C" && to_upper(nxt_cmd_ch) == "I" && to_upper(nx2_cmd_ch) == "D") begin
                                parse_idx      <= parse_idx + 7'd3;
                                parse_substate <= 5'd25;
                            end else begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end
                        end else if (parse_substate == 5'd25) begin
                            if (parse_idx < active_len && cur_cmd_ch == "?") begin
                                sreg_query_val    <= {6'd0, cfg_cid};
                                pending_resp_code <= R_BIT_VAL;
                                parse_idx         <= parse_idx + 7'd1;
                                parse_substate    <= 5'd0;
                            end else if (parse_idx < active_len && cur_cmd_ch == "=") begin
                                if (parse_idx + 7'd1 < active_len && nxt_cmd_ch == "?") begin
                                    pending_resp_code <= R_CID_RANGE;
                                    parse_idx         <= parse_idx + 7'd2;
                                    parse_substate    <= 5'd0;
                                end else begin
                                    parse_idx       <= parse_idx + 7'd1;
                                    parse_num       <= 16'd0;
                                    parse_has_digit <= 1'b0;
                                    parse_substate  <= 5'd26;
                                end
                            end else begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end
                        end else if (parse_substate == 5'd26) begin
                            if (parse_idx < active_len && is_digit(cur_cmd_ch)) begin
                                parse_num       <= parse_num_x10 + {12'd0, cur_cmd_ch[3:0]};
                                parse_has_digit <= 1'b1;
                                parse_idx       <= parse_idx + 7'd1;
                            end else if (!parse_has_digit || parse_num > 16'd2) begin
                                cmd_len <= 7'd0;
                                start_emit(R_ERROR, was_online_cmd ? M_ONLINE_CMD : M_CMD_IDLE);
                            end else begin
                                cfg_cid        <= parse_num[1:0];
                                parse_substate <= 5'd0;
                            end
                        end else if (parse_substate == 5'd22) begin
                            // '%' / '\' compatibility shim: consume optional '=', '?', digits
                            if (parse_idx < active_len &&
                                (is_digit(cur_cmd_ch) || cur_cmd_ch == "=" || cur_cmd_ch == "?")) begin
                                parse_idx <= parse_idx + 7'd1;
                            end else begin
                                parse_substate <= 5'd0;
                            end
                        end else if (parse_substate == 5'd23) begin
                            // '+' ITU V.250 shim: consume arguments cleanly up to ';' or end-of-line
                            if (parse_idx < active_len && cur_cmd_ch != ";") begin
                                parse_idx <= parse_idx + 7'd1;
                            end else begin
                                if (parse_idx < active_len && cur_cmd_ch == ";")
                                    parse_idx <= parse_idx + 7'd1;
                                parse_substate <= 5'd0;
                            end
                        end
                    end
                end

                M_Z_STORE: begin
                    if (state_we) begin
                        // wait 1 tick
                    end else if (z_store_from_last) begin
                        if (z_store_idx >= z_store_len) begin
                            write_state_ram(10'h280 + {2'b00, z_store_slot, 6'd0}, {2'd0, z_store_len});
                            pf_step        <= 2'd0;
                            parse_substate <= 5'd0;
                            m_state        <= M_PARSE_CMD;
                        end else if (z_store_step == 2'd0) begin
                            z_store_step <= 2'd1;
                        end else begin
                            write_state_ram(10'h280 + {2'b00, z_store_slot, z_store_idx + 6'd1}, state_q);
                            z_store_idx  <= z_store_idx + 6'd1;
                            z_store_step <= 2'd0;
                        end
                    end else begin
                        if (parse_idx >= active_len || z_store_len >= 6'd54) begin
                            write_state_ram(10'h280 + {2'b00, z_store_slot, 6'd0}, {2'd0, z_store_len});
                            parse_idx      <= active_len;
                            pf_step        <= 2'd0;
                            parse_substate <= 5'd0;
                            m_state        <= M_PARSE_CMD;
                        end else if (z_store_step == 2'd0) begin
                            z_store_step <= 2'd1;
                        end else begin
                            write_state_ram(10'h280 + {2'b00, z_store_slot, z_store_len + 6'd1}, state_q);
                            z_store_len  <= z_store_len + 6'd1;
                            parse_idx    <= parse_idx + 7'd1;
                            z_store_step <= 2'd0;
                        end
                    end
                end
                M_DIAL_PRE: begin
                    if (state_we) begin
                        // wait 1 tick
                    end else if (dpre_stage == 3'd0) begin
                        // At exact char 0 immediately after 'D' (before any space): consume at most ONE 'T' or 'P'
                        if (parse_idx >= active_len) begin
                            if (!line_plugged && cfg_amp_t != 4'd1) begin
                                disc_reason <= DISC_NODIALTONE;
                                off_hook    <= 1'b0;
                                start_emit(R_NO_DIALTONE, M_CMD_IDLE);
                            end else begin
                                start_emit(R_OK, M_CMD_IDLE);
                            end
                        end else if (pf_step == 2'd0) begin
                            pf_step <= 2'd1;
                        end else begin
                            pf_step <= 2'd0;
                            if (to_upper(state_q) == "T") begin
                                cfg_pulse <= 1'b0;
                                parse_idx <= parse_idx + 7'd1;
                            end else if (to_upper(state_q) == "P") begin
                                cfg_pulse <= 1'b1;
                                parse_idx <= parse_idx + 7'd1;
                            end
                            dpre_stage <= 3'd1;
                        end
                    end else if (dpre_stage == 3'd1) begin
                        // Skip leading spaces, then check '$', 'L'/'L?', 'Sn'/'S=n', or normal dial
                        if (parse_idx >= active_len) begin
                            if (!line_plugged && cfg_amp_t != 4'd1) begin
                                disc_reason <= DISC_NODIALTONE;
                                off_hook    <= 1'b0;
                                start_emit(R_NO_DIALTONE, M_CMD_IDLE);
                            end else begin
                                start_emit(R_OK, M_CMD_IDLE);
                            end
                        end else if (pf_step == 2'd0) begin
                            pf_step <= 2'd1;
                        end else begin
                            pf_step <= 2'd0;
                            if (state_q == " ") begin
                                parse_idx <= parse_idx + 7'd1;
                            end else if (state_q == "$") begin
                                parse_idx         <= parse_idx + 7'd1;
                                pending_resp_code <= R_HELP_DIAL;
                                parse_substate    <= 5'd0;
                                m_state           <= M_PARSE_CMD;
                            end else if (to_upper(state_q) == "L") begin
                                dpre_save_idx <= parse_idx;
                                dpre_scan_idx <= parse_idx + 7'd1;
                                dpre_stage    <= 3'd2;
                            end else if (to_upper(state_q) == "S") begin
                                dpre_save_idx <= parse_idx;
                                dpre_scan_idx <= parse_idx + 7'd1;
                                dpre_saw_eq   <= 1'b0;
                                dpre_stage    <= 3'd4;
                            end else begin
                                dial_rlen       <= 7'd0;
                                dial_has_alpha  <= 1'b0;
                                dial_has_dot    <= 1'b0;
                                dial_has_colon  <= 1'b0;
                                dial_sep_cnt    <= 4'd0;
                                dial_comma_cnt  <= 4'd0;
                                dial_slash_cnt  <= 4'd0;
                                dial_wait_quiet <= 1'b0;
                                dial_semi       <= 1'b0;
                                m_state         <= M_DIAL_SCAN;
                            end
                        end
                    end else if (dpre_stage == 3'd2) begin
                        // Disambiguate ATDL? / ATDL vs hostname starting with 'l' (e.g. level29.bbs.io)
                        if (dpre_scan_idx >= active_len) begin
                            dial_semi       <= 1'b0;
                            parse_idx       <= active_len;
                            dial_rlen       <= last_dial_len;
                            dial_has_alpha  <= last_dial_alpha;
                            dial_has_dot    <= last_dial_dot;
                            dial_has_colon  <= last_dial_colon;
                            dial_sep_cnt    <= last_dial_seps;
                            dial_raw0       <= last_dial_raw0;
                            dial_raw1       <= last_dial_raw1;
                            dial_wait_quiet <= last_dial_quiet;
                            dial_comma_cnt  <= 4'd0;
                            dial_slash_cnt  <= 4'd0;
                            pause_tick_cnt  <= 28'd0;
                            pause_sec_cnt   <= 8'd0;
                            m_state         <= M_DIAL_PAUSE;
                        end else if (pf_step == 2'd0) begin
                            pf_step <= 2'd1;
                        end else begin
                            pf_step <= 2'd0;
                            if (state_q == "?" && dpre_scan_idx == dpre_save_idx + 7'd1) begin
                                parse_idx         <= dpre_scan_idx + 7'd1;
                                pending_resp_code <= R_LAST_DIAL;
                                parse_substate    <= 5'd0;
                                m_state           <= M_PARSE_CMD;
                            end else if (state_q == " ") begin
                                dpre_scan_idx <= dpre_scan_idx + 7'd1;
                            end else if (state_q == ";") begin
                                dial_semi       <= 1'b1;
                                parse_idx       <= dpre_scan_idx + 7'd1;
                                dial_rlen       <= last_dial_len;
                                dial_has_alpha  <= last_dial_alpha;
                                dial_has_dot    <= last_dial_dot;
                                dial_has_colon  <= last_dial_colon;
                                dial_sep_cnt    <= last_dial_seps;
                                dial_raw0       <= last_dial_raw0;
                                dial_raw1       <= last_dial_raw1;
                                dial_wait_quiet <= last_dial_quiet;
                                dial_comma_cnt  <= 4'd0;
                                dial_slash_cnt  <= 4'd0;
                                pause_tick_cnt  <= 28'd0;
                                pause_sec_cnt   <= 8'd0;
                                m_state         <= M_DIAL_PAUSE;
                            end else begin
                                parse_idx       <= dpre_save_idx;
                                dial_rlen       <= 7'd0;
                                dial_has_alpha  <= 1'b0;
                                dial_has_dot    <= 1'b0;
                                dial_has_colon  <= 1'b0;
                                dial_sep_cnt    <= 4'd0;
                                dial_comma_cnt  <= 4'd0;
                                dial_slash_cnt  <= 4'd0;
                                dial_wait_quiet <= 1'b0;
                                dial_semi       <= 1'b0;
                                m_state         <= M_DIAL_SCAN;
                            end
                        end
                    end else if (dpre_stage == 3'd4) begin
                        // Disambiguate ATDSn / ATDS=n (n=0..3) vs hostname starting with 's' (e.g. sanctumbbs.com)
                        if (dpre_scan_idx >= active_len) begin
                            parse_idx       <= dpre_save_idx;
                            dial_rlen       <= 7'd0;
                            dial_has_alpha  <= 1'b0;
                            dial_has_dot    <= 1'b0;
                            dial_has_colon  <= 1'b0;
                            dial_sep_cnt    <= 4'd0;
                            dial_comma_cnt  <= 4'd0;
                            dial_slash_cnt  <= 4'd0;
                            dial_wait_quiet <= 1'b0;
                            dial_semi       <= 1'b0;
                            m_state         <= M_DIAL_SCAN;
                        end else if (pf_step == 2'd0) begin
                            pf_step <= 2'd1;
                        end else begin
                            pf_step <= 2'd0;
                            if (!dpre_saw_eq && state_q == "=") begin
                                dpre_saw_eq   <= 1'b1;
                                dpre_scan_idx <= dpre_scan_idx + 7'd1;
                            end else if (state_q >= "0" && state_q <= "3") begin
                                dpre_z_slot   <= state_q[1:0];
                                dpre_scan_idx <= dpre_scan_idx + 7'd1;
                                dpre_stage    <= 3'd5;
                            end else begin
                                parse_idx       <= dpre_save_idx;
                                dial_rlen       <= 7'd0;
                                dial_has_alpha  <= 1'b0;
                                dial_has_dot    <= 1'b0;
                                dial_has_colon  <= 1'b0;
                                dial_sep_cnt    <= 4'd0;
                                dial_comma_cnt  <= 4'd0;
                                dial_slash_cnt  <= 4'd0;
                                dial_wait_quiet <= 1'b0;
                                dial_semi       <= 1'b0;
                                m_state         <= M_DIAL_SCAN;
                            end
                        end
                    end else begin // dpre_stage == 3'd5
                        // Verify Sn / S=n is followed ONLY by optional spaces up to ';' or end-of-line
                        if (dpre_scan_idx >= active_len) begin
                            dial_semi  <= 1'b0;
                            parse_idx  <= active_len;
                            z_load_idx <= 6'd0;
                            pf_step    <= 2'd0;
                            m_state    <= M_DIAL_LOAD_Z;
                        end else if (pf_step == 2'd0) begin
                            pf_step <= 2'd1;
                        end else begin
                            pf_step <= 2'd0;
                            if (state_q == " ") begin
                                dpre_scan_idx <= dpre_scan_idx + 7'd1;
                            end else if (state_q == ";") begin
                                dial_semi  <= 1'b1;
                                parse_idx  <= dpre_scan_idx + 7'd1;
                                z_load_idx <= 6'd0;
                                pf_step    <= 2'd0;
                                m_state    <= M_DIAL_LOAD_Z;
                            end else begin
                                parse_idx       <= dpre_save_idx;
                                dial_rlen       <= 7'd0;
                                dial_has_alpha  <= 1'b0;
                                dial_has_dot    <= 1'b0;
                                dial_has_colon  <= 1'b0;
                                dial_sep_cnt    <= 4'd0;
                                dial_comma_cnt  <= 4'd0;
                                dial_slash_cnt  <= 4'd0;
                                dial_wait_quiet <= 1'b0;
                                dial_semi       <= 1'b0;
                                m_state         <= M_DIAL_SCAN;
                            end
                        end
                    end
                end

                M_DIAL_SCAN: begin
                    if (parse_idx >= active_len || dial_rlen >= 7'd54) begin
                        if (dial_rlen != 7'd0) begin
                            last_dial_len   <= dial_rlen;
                            last_dial_alpha <= dial_has_alpha;
                            last_dial_dot   <= dial_has_dot;
                            last_dial_colon <= dial_has_colon;
                            last_dial_seps  <= dial_sep_cnt;
                            last_dial_raw0  <= dial_raw0;
                            last_dial_raw1  <= dial_raw1;
                            last_dial_quiet <= dial_wait_quiet;
                        end
                        pause_tick_cnt <= 28'd0;
                        pause_sec_cnt  <= 8'd0;
                        m_state        <= M_DIAL_PAUSE;
                    end else if (state_we) begin
                        // wait 1 tick
                    end else if (pf_step == 2'd0) begin
                        pf_step <= 2'd1;
                    end else begin
                        pf_step   <= 2'd0;
                        parse_idx <= parse_idx + 7'd1;
                        if (state_q == ";") begin
                            dial_semi <= 1'b1;
                            if (dial_rlen != 7'd0) begin
                                last_dial_len   <= dial_rlen;
                                last_dial_alpha <= dial_has_alpha;
                                last_dial_dot   <= dial_has_dot;
                                last_dial_colon <= dial_has_colon;
                                last_dial_seps  <= dial_sep_cnt;
                                last_dial_raw0  <= dial_raw0;
                                last_dial_raw1  <= dial_raw1;
                                last_dial_quiet <= dial_wait_quiet;
                            end
                            pause_tick_cnt <= 28'd0;
                            pause_sec_cnt  <= 8'd0;
                            m_state        <= M_DIAL_PAUSE;
                        end else if (state_q == ",") begin
                            if (dial_comma_cnt < 4'd15) dial_comma_cnt <= dial_comma_cnt + 4'd1;
                        end else if (state_q == "/") begin
                            if (dial_slash_cnt < 4'd15) dial_slash_cnt <= dial_slash_cnt + 4'd1;
                        end else if (state_q == "@") begin
                            dial_wait_quiet <= 1'b1;
                        end else if (state_q == "!" || state_q == "(" || state_q == ")") begin
                            // hook flash / parens stripped
                        end else if (state_q == " ") begin
                            if ((dial_has_dot || dial_has_alpha) && !dial_has_colon && dial_rlen > 7'd0) begin
                                write_state_ram(10'h080 + {4'd0, dial_rlen[5:0]}, ":");
                                if (dial_rlen == 7'd1) dial_raw1 <= ":";
                                dial_rlen      <= dial_rlen + 7'd1;
                                dial_has_colon <= 1'b1;
                            end
                        end else begin
                            if ((state_q >= "A" && state_q <= "Z") ||
                                (state_q >= "a" && state_q <= "z")) dial_has_alpha <= 1'b1;
                            if (state_q == ".") dial_has_dot   <= 1'b1;
                            if (state_q == ":") dial_has_colon <= 1'b1;
                            if (state_q == "*" || state_q == "#" || state_q == "-")
                                dial_sep_cnt <= (dial_sep_cnt < 4'd15) ? (dial_sep_cnt + 4'd1) : 4'd15;
                            write_state_ram(10'h080 + {4'd0, dial_rlen[5:0]}, state_q);
                            if (dial_rlen == 7'd0) dial_raw0 <= state_q;
                            if (dial_rlen == 7'd1) dial_raw1 <= state_q;
                            dial_rlen <= dial_rlen + 7'd1;
                        end
                    end
                end

                M_DIAL_LOAD_Z: begin
                    // Copy stored phonebook entry &Z[dpre_z_slot] into dial_raw and classify
                    if (state_we) begin
                        // wait 1 tick
                    end else if (pf_step == 2'd0) begin
                        pf_step <= 2'd1;
                    end else begin
                        pf_step <= 2'd0;
                        if (z_load_idx == 6'd0) begin
                            z_load_len      <= (state_q > 8'd54) ? 6'd54 : state_q[5:0];
                            z_load_idx      <= 6'd1;
                            dial_rlen       <= 7'd0;
                            dial_has_alpha  <= 1'b0;
                            dial_has_dot    <= 1'b0;
                            dial_has_colon  <= 1'b0;
                            dial_sep_cnt    <= 4'd0;
                            dial_comma_cnt  <= 4'd0;
                            dial_slash_cnt  <= 4'd0;
                            dial_wait_quiet <= 1'b0;
                        end else if (z_load_idx <= z_load_len) begin
                            z_load_idx <= z_load_idx + 6'd1;
                            if (state_q == ",") begin
                                if (dial_comma_cnt < 4'd15) dial_comma_cnt <= dial_comma_cnt + 4'd1;
                            end else if (state_q == "/") begin
                                if (dial_slash_cnt < 4'd15) dial_slash_cnt <= dial_slash_cnt + 4'd1;
                            end else if (state_q == "@") begin
                                dial_wait_quiet <= 1'b1;
                            end else if (state_q == "!" || state_q == "(" || state_q == ")" || state_q == ";") begin
                                if (state_q == ";") dial_semi <= 1'b1;
                            end else if (state_q == " ") begin
                                if ((dial_has_dot || dial_has_alpha) && !dial_has_colon && dial_rlen > 7'd0) begin
                                    write_state_ram(10'h080 + {4'd0, dial_rlen[5:0]}, ":");
                                    if (dial_rlen == 7'd1) dial_raw1 <= ":";
                                    dial_rlen      <= dial_rlen + 7'd1;
                                    dial_has_colon <= 1'b1;
                                end
                            end else begin
                                if ((state_q >= "A" && state_q <= "Z") ||
                                    (state_q >= "a" && state_q <= "z")) dial_has_alpha <= 1'b1;
                                if (state_q == ".") dial_has_dot   <= 1'b1;
                                if (state_q == ":") dial_has_colon <= 1'b1;
                                if (state_q == "*" || state_q == "#" || state_q == "-")
                                    dial_sep_cnt <= (dial_sep_cnt < 4'd15) ? (dial_sep_cnt + 4'd1) : 4'd15;
                                write_state_ram(10'h080 + {4'd0, dial_rlen[5:0]}, state_q);
                                if (dial_rlen == 7'd0) dial_raw0 <= state_q;
                                if (dial_rlen == 7'd1) dial_raw1 <= state_q;
                                dial_rlen <= dial_rlen + 7'd1;
                            end
                        end else begin
                            if (dial_rlen != 7'd0) begin
                                last_dial_len   <= dial_rlen;
                                last_dial_alpha <= dial_has_alpha;
                                last_dial_dot   <= dial_has_dot;
                                last_dial_colon <= dial_has_colon;
                                last_dial_seps  <= dial_sep_cnt;
                                last_dial_raw0  <= dial_raw0;
                                last_dial_raw1  <= dial_raw1;
                                last_dial_quiet <= dial_wait_quiet;
                            end
                            pause_tick_cnt <= 28'd0;
                            pause_sec_cnt  <= 8'd0;
                            m_state        <= M_DIAL_PAUSE;
                        end
                    end
                end

                M_DIAL_PAUSE: begin
                    // Check line_plugged first (unless in &T1 local analog loopback!)
                    if (!line_plugged && cfg_amp_t != 4'd1) begin
                        disc_reason <= DISC_NODIALTONE;
                        off_hook    <= 1'b0;
                        start_emit(R_NO_DIALTONE, M_CMD_IDLE);
                    end else if (dte_rx_stb) begin
                        // Keystroke abort during dial pause
                        disc_reason <= DISC_ABORT;
                        off_hook    <= 1'b0;
                        start_emit(R_NO_CARRIER, M_CMD_IDLE);
                    end else if (dial_comma_cnt != 4'd0) begin
                        if (s8 == 8'd0) begin
                            dial_comma_cnt <= 4'd0;
                        end else if (pause_tick_cnt + 28'd1 >= ONE_SEC_TICKS) begin
                            pause_tick_cnt <= 28'd0;
                            if (pause_sec_cnt + 8'd1 >= s8) begin
                                pause_sec_cnt  <= 8'd0;
                                dial_comma_cnt <= dial_comma_cnt - 4'd1;
                            end else begin
                                pause_sec_cnt <= pause_sec_cnt + 8'd1;
                            end
                        end else begin
                            pause_tick_cnt <= pause_tick_cnt + 28'd1;
                        end
                    end else if (dial_slash_cnt != 4'd0) begin
                        if (pause_tick_cnt + 28'd1 >= SLASH_TICKS) begin
                            pause_tick_cnt <= 28'd0;
                            dial_slash_cnt <= dial_slash_cnt - 4'd1;
                        end else begin
                            pause_tick_cnt <= pause_tick_cnt + 28'd1;
                        end
                    end else begin
                        off_hook <= 1'b1;
                        if (dial_semi) begin
                            // ';' modifier: stay off-hook in command mode and continue parsing after ';'!
                            pf_step        <= 2'd0;
                            parse_substate <= 5'd0;
                            m_state        <= M_PARSE_CMD;
                        end else if (cfg_amp_t == 4'd1) begin
                            // &T1 local analog loopback connect
                            guard_pre      <= 28'd0;
                            guard_20ms_cnt <= 8'd0;
                            guard_quiet_ok <= 1'b0;
                            plus_cnt       <= 2'd0;
                            rx_wptr        <= 11'd0;
                            rx_rptr        <= 11'd0;
                            rx_pop_pending <= 1'b0;
                            reset_call_stats();
                            start_emit(R_CONNECT, M_ONLINE);
                        end else if (dial_rlen == 7'd0) begin
                            start_emit(R_OK, M_CMD_IDLE);
                        end else begin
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
                            dial_short_mode  <= 1'b0;
                            dial_len         <= 7'd4;
                            dial_bi          <= 7'd0;
                            pf_step          <= 2'd0;
                            dial_seg_idx     <= 4'd0;
                            dial_seg_nz      <= 1'b0;
                            dial_emit_sep    <= 1'b0;
                            m_state          <= M_DIAL_BUILD;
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
                        write_state_ram(10'h0C0 + {4'd0, dial_len[5:0]}, 8'h0D);
                        dial_len <= dial_len + 7'd1;
                        dial_pos <= 7'd0;
                        pf_step  <= 2'd0;
                        m_state  <= M_DIAL_SEND;
                    end else if (state_we) begin
                        // wait 1 tick
                    end else if (pf_step == 2'd0) begin
                        pf_step <= 2'd1;
                    end else if (pf_step == 2'd1) begin
                        dial_cur_raw <= state_q;
                        pf_step      <= 2'd2;
                    end else begin
                        pf_step <= 2'd0;
                        if (!dial_has_alpha && !dial_has_dot && !dial_has_colon &&
                            (dial_sep_cnt == 4'd3 || dial_sep_cnt == 4'd4)) begin
                            dial_bi <= dial_bi + 7'd1;
                            if (dial_cur_raw == "*" || dial_cur_raw == "#" || dial_cur_raw == "-") begin
                                write_state_ram(10'h0C0 + {4'd0, dial_len[5:0]}, (dial_seg_idx == 4'd3) ? ":" : ".");
                                dial_len     <= dial_len + 7'd1;
                                dial_seg_idx <= dial_seg_idx + 4'd1;
                                dial_seg_nz  <= 1'b0;
                            end else if (dial_cur_raw == "0" && !dial_seg_nz &&
                                         (dial_bi + 7'd1 < dial_rlen) && is_digit(dial_nxt_raw)) begin
                                // octal-safe leading zero strip
                            end else begin
                                if (dial_cur_raw != "0") dial_seg_nz <= 1'b1;
                                write_state_ram(10'h0C0 + {4'd0, dial_len[5:0]}, dial_cur_raw);
                                dial_len <= dial_len + 7'd1;
                            end
                        end else if (!dial_has_alpha && !dial_has_dot && !dial_has_colon &&
                                     dial_sep_cnt == 4'd0 && dial_rlen >= 7'd12 && dial_rlen <= 7'd17) begin
                            if (dial_emit_sep) begin
                                write_state_ram(10'h0C0 + {4'd0, dial_len[5:0]}, (dial_bi == 7'd12) ? ":" : ".");
                                dial_len      <= dial_len + 7'd1;
                                dial_seg_nz   <= 1'b0;
                                dial_emit_sep <= 1'b0;
                            end else begin
                                dial_bi <= dial_bi + 7'd1;
                                if (dial_bi == 7'd2 || dial_bi == 7'd5 || dial_bi == 7'd8 || dial_bi == 7'd11) begin
                                    write_state_ram(10'h0C0 + {4'd0, dial_len[5:0]}, dial_cur_raw);
                                    dial_len <= dial_len + 7'd1;
                                    if (dial_bi + 7'd1 < dial_rlen) dial_emit_sep <= 1'b1;
                                end else if (dial_cur_raw == "0" && !dial_seg_nz && (dial_bi + 7'd1 < dial_rlen)) begin
                                end else begin
                                    if (dial_cur_raw != "0") dial_seg_nz <= 1'b1;
                                    write_state_ram(10'h0C0 + {4'd0, dial_len[5:0]}, dial_cur_raw);
                                    dial_len <= dial_len + 7'd1;
                                end
                            end
                        end else begin
                            // Hostname / standard string: NEVER convert letters to digits; convert first '*' to ':'
                            dial_bi <= dial_bi + 7'd1;
                            if (dial_cur_raw == "*" && (dial_has_alpha || dial_has_dot) && !dial_has_colon) begin
                                write_state_ram(10'h0C0 + {4'd0, dial_len[5:0]}, ":");
                                dial_has_colon <= 1'b1;
                            end else begin
                                write_state_ram(10'h0C0 + {4'd0, dial_len[5:0]}, dial_cur_raw);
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
                            end else if (state_we) begin
                                // wait 1 tick
                            end else if (pf_step == 2'd0) begin
                                pf_step <= 2'd1;
                            end else if (!tx_full && !tx_push) begin
                                tx_push      <= 1'b1;
                                tx_push_data <= state_q;
                                dial_pos     <= dial_pos + 7'd1;
                                pf_step      <= 2'd0;
                            end
                        end else begin
                            hps_llen    <= 5'd0;
                            state_timer <= 28'd0;
                            s7_sec_cnt  <= 8'd0;
                            m_state     <= M_DIAL_WAIT;
                        end
                    end
                end

                M_DIAL_WAIT: begin
                    if (state_timer + 28'd1 >= ONE_SEC_TICKS) begin
                        state_timer <= 28'd0;
                        s7_sec_cnt  <= s7_sec_cnt + 8'd1;
                    end else begin
                        state_timer <= state_timer + 28'd1;
                    end

                    if (dte_rx_stb) begin
                        // Keystroke abort
                        hps_dtr_n     <= 1'b1;
                        off_hook      <= 1'b0;
                        disc_reason   <= DISC_ABORT;
                        state_timer   <= 28'd0;
                        m_after_emit  <= M_CMD_IDLE;
                        resp_code     <= R_NO_CARRIER;
                        em_state      <= EM_START;
                        screen_paused <= 1'b0;
                        m_state       <= M_HANGUP_PULSE;
                    end else if ((hps_cts_high && (s7_sec_cnt >= 8'd1)) ||
                                 (s7_sec_cnt >= ((s7 == 8'd0) ? 8'd1 : s7))) begin
                        // S7 carrier-wait timeout (or HPS UART closed): @ modifier arms NO ANSWER when X >= 3!
                        hps_dtr_n     <= 1'b1;
                        off_hook      <= 1'b0;
                        disc_reason   <= DISC_TIMEO;
                        state_timer   <= 28'd0;
                        m_after_emit  <= M_CMD_IDLE;
                        resp_code     <= dial_wait_quiet ? R_NO_ANSWER : R_NO_CARRIER;
                        em_state      <= EM_START;
                        screen_paused <= 1'b0;
                        m_state       <= M_HANGUP_PULSE;
                    end else if (hps_rx_stb) begin
                        if (hps_rx_byte == 8'h0A) begin
                            if (hps_llen >= 5'd7 &&
                                hps_line[0] == "C" && hps_line[1] == "O" && hps_line[2] == "N" &&
                                hps_line[3] == "N" && hps_line[4] == "E" && hps_line[5] == "C" &&
                                hps_line[6] == "T") begin
                                hps_llen       <= 5'd0;
                                off_hook       <= 1'b1;
                                guard_pre      <= 28'd0;
                                guard_20ms_cnt <= 8'd0;
                                guard_quiet_ok <= 1'b0;
                                plus_cnt       <= 2'd0;
                                nc_match_idx   <= 4'd1; // just saw LF of CONNECT
                                tn_state       <= TN_DATA;
                                tn_rem_bin     <= 1'b0;
                                tn_rem_echo    <= 1'b0;
                                tn_rem_sga     <= 1'b0;
                                tn_loc_bin     <= 1'b0;
                                tn_loc_sga     <= 1'b0;
                                tn_loc_ttype   <= 1'b0;
                                tn_loc_naws    <= 1'b0;
                                reset_call_stats();
                                start_emit(R_CONNECT, M_ONLINE);
                            end else if (hps_llen >= 5'd4 &&
                                         hps_line[0] == "B" && hps_line[1] == "U" &&
                                         hps_line[2] == "S" && hps_line[3] == "Y") begin
                                hps_llen    <= 5'd0;
                                off_hook    <= 1'b0;
                                disc_reason <= DISC_BUSY;
                                start_emit(R_BUSY, M_CMD_IDLE);
                            end else if ((hps_llen >= 5'd5 &&
                                          hps_line[0] == "E" && hps_line[1] == "R" && hps_line[2] == "R") ||
                                         (hps_llen >= 5'd10 &&
                                          hps_line[0] == "N" && hps_line[1] == "O" && hps_line[3] == "C")) begin
                                hps_llen    <= 5'd0;
                                off_hook    <= 1'b0;
                                disc_reason <= DISC_TIMEO;
                                start_emit(R_NO_CARRIER, M_CMD_IDLE);
                            end else begin
                                hps_llen <= 5'd0;
                            end
                        end else if (hps_rx_byte != 8'h0D && hps_llen < 5'd30) begin
                            if (hps_llen < 5'd7) hps_line[hps_llen[2:0]] <= to_upper(hps_rx_byte);
                            hps_llen <= hps_llen + 5'd1;
                        end
                    end
                end

                M_ONLINE: begin
                    if (cfg_amp_t == 4'd0 && hps_carrier_seen && !hps_carrier) begin
                        hps_carrier_seen <= 1'b0;
                        off_hook         <= 1'b0;
                        disc_reason      <= DISC_REMOTE;
                        start_emit(R_NO_CARRIER, M_CMD_IDLE);
                    end

                    // S18 Test Timer auto-termination for &T1 / &T3 / &T6 / &T7 online loopback
                    if (cfg_amp_t != 4'd0 && s18 != 8'd0) begin
                        if (test_tick_cnt + 28'd1 >= ONE_SEC_TICKS) begin
                            test_tick_cnt <= 28'd0;
                            if (test_sec_cnt + 8'd1 >= s18) begin
                                if (cfg_amp_t == 4'd7) begin
                                    cfg_amp_t      <= 4'd0;
                                    sreg_query_val <= 8'd0;
                                    start_emit(R_SREG_VAL, M_ONLINE_CMD);
                                end else begin
                                    cfg_amp_t <= 4'd0;
                                    off_hook  <= 1'b0;
                                    start_emit(R_OK, M_CMD_IDLE);
                                end
                            end else begin
                                test_sec_cnt <= test_sec_cnt + 8'd1;
                            end
                        end else begin
                            test_tick_cnt <= test_tick_cnt + 28'd1;
                        end
                    end

                    // S19 Inactivity Timer (in minutes, 0 = disabled, 0 multipliers!)
                    if (cfg_amp_t == 4'd0 && s19 != 8'd0) begin
                        if (dte_rx_stb || hps_rx_stb) begin
                            inact_tick_cnt <= 28'd0;
                            inact_sec_cnt  <= 6'd0;
                            inact_min_cnt  <= 8'd0;
                        end else if (inact_tick_cnt + 28'd1 >= ONE_SEC_TICKS) begin
                            inact_tick_cnt <= 28'd0;
                            if (inact_sec_cnt == 6'd59) begin
                                inact_sec_cnt <= 6'd0;
                                if (inact_min_cnt + 8'd1 >= s19) begin
                                    off_hook         <= 1'b0;
                                    hps_carrier_seen <= 1'b0;
                                    disc_reason      <= DISC_TIMEO;
                                    m_after_emit     <= M_CMD_IDLE;
                                    resp_code        <= R_NO_CARRIER;
                                    em_state         <= EM_START;
                                    screen_paused    <= 1'b0;
                                    m_state          <= M_HANGUP_PULSE;
                                end else begin
                                    inact_min_cnt <= inact_min_cnt + 8'd1;
                                end
                            end else begin
                                inact_sec_cnt <= inact_sec_cnt + 6'd1;
                            end
                        end else begin
                            inact_tick_cnt <= inact_tick_cnt + 28'd1;
                        end
                    end

                    // 20 ms prescaled S12 +++ Escape Guard Timer (0 multipliers! S2 >= 128 disables +++)
                    if (s12 == 8'd0) begin
                        guard_quiet_ok <= 1'b1;
                    end else if (!guard_quiet_ok) begin
                        if (guard_pre + 28'd1 >= TICKS_20MS) begin
                            guard_pre <= 28'd0;
                            if (guard_20ms_cnt + 8'd1 >= s12) begin
                                guard_quiet_ok <= 1'b1;
                            end else begin
                                guard_20ms_cnt <= guard_20ms_cnt + 8'd1;
                            end
                        end else begin
                            guard_pre <= guard_pre + 28'd1;
                        end
                    end

                    if (guard_quiet_ok && plus_cnt == 2'd3 && !s2[7] && !dte_rx_stb) begin
                        plus_cnt       <= 2'd0;
                        guard_pre      <= 28'd0;
                        guard_20ms_cnt <= 8'd0;
                        guard_quiet_ok <= 1'b0;
                        cmd_len        <= 7'd0;
                        if (s13[7] || s14[0]) begin
                            // S13.7 or S14.0: disconnect/hangup on +++ escape!
                            cfg_amp_t        <= 4'd0;
                            off_hook         <= 1'b0;
                            hps_carrier_seen <= 1'b0;
                            disc_reason      <= DISC_LOCAL;
                            m_after_emit     <= M_CMD_IDLE;
                            resp_code        <= R_NO_CARRIER;
                            em_state         <= EM_START;
                            screen_paused    <= 1'b0;
                            m_state          <= M_HANGUP_PULSE;
                        end else begin
                            start_emit(R_OK, M_ONLINE_CMD);
                        end
                    end

                    if (dte_rx_stb) begin
                        guard_pre      <= 28'd0;
                        guard_20ms_cnt <= 8'd0;
                        if (!s2[7] && dte_rx_byte == s2) begin
                            if (plus_cnt == 2'd0 && guard_quiet_ok) begin
                                plus_cnt       <= 2'd1;
                                guard_quiet_ok <= 1'b0;
                            end else if (plus_cnt == 2'd1 || plus_cnt == 2'd2) begin
                                plus_cnt       <= plus_cnt + 2'd1;
                                guard_quiet_ok <= 1'b0;
                            end else begin
                                plus_cnt       <= 2'd0;
                                guard_quiet_ok <= 1'b0;
                            end
                        end else begin
                            plus_cnt       <= 2'd0;
                            guard_quiet_ok <= 1'b0;
                        end

                        // &I1..5 RX Software XON/XOFF intercept
                        if ((cfg_amp_i != 3'd0) && (dte_rx_byte == s23))
                            dte_rx_xoff_hold <= 1'b1;
                        else if ((cfg_amp_i != 3'd0) && (dte_rx_byte == s22))
                            dte_rx_xoff_hold <= 1'b0;

                        if (!((cfg_amp_i == 3'd1 || cfg_amp_i == 3'd2 || cfg_amp_i == 3'd4) &&
                              (dte_rx_byte == s23 || dte_rx_byte == s22))) begin
                            tx_chars <= tx_chars + 24'd1;
                            if (cfg_amp_t == 4'd1) begin
                                // &T1 Local Analog Loopback: dte_rx -> rx_fifo -> dte_tx
                                if (!rx_full) begin
                                    rx_push      <= 1'b1;
                                    rx_push_data <= dte_rx_byte;
                                end
                            end else begin
                                // F0 Online Local Echo
                                if (!cfg_f) begin
                                    dte_echo_char    <= dte_rx_byte;
                                    dte_echo_pending <= 1'b1;
                                end
                                if (!tx_full && !tx_push && (cfg_amp_t != 4'd3)) begin
                                    tx_push      <= 1'b1;
                                    tx_push_data <= dte_rx_byte;
                                    if (cfg_telnet && dte_rx_byte == 8'hFF)
                                        tx_ff_dup_pending <= 1'b1;
                                end
                            end
                        end
                    end
                end

                M_HANGUP_PULSE: begin
                    if (line_plugged) begin
                        hps_dtr_n      <= 1'b1;
                        dtr_hold_timer <= HANGUP_HOLD_TICKS;
                    end
                    do_hangup_req     <= 1'b0;
                    tx_rptr           <= tx_wptr;
                    tx_pop_pending    <= 1'b0;
                    tn_kind           <= 2'd0;
                    tx_ff_dup_pending <= 1'b0;
                    tx_xoff_sent      <= 1'b0;
                    dte_rx_xoff_hold  <= 1'b0;
                    state_timer       <= 28'd0;
                    hps_llen          <= 5'd0;
                    s1                <= 8'd0;
                    em_state          <= EM_START;
                    screen_paused     <= 1'b0;
                    m_state           <= M_EMIT_RESP;
                end
                M_EMIT_RESP: begin
                    if (rom_wait) rom_wait <= 1'b0;

                    // <Ctrl-S> (S23) pause, <Ctrl-Q> (S22) resume, <Ctrl-C>/<Ctrl-K> abort on multi-line screens
                    if (dte_rx_stb && resp_is_info) begin
                        if (dte_rx_byte == 8'h03 || dte_rx_byte == 8'h0B) begin
                            screen_paused <= 1'b0;
                            em_state      <= EM_ABORT_CR;
                        end else if (dte_rx_byte == s23) begin
                            screen_paused <= 1'b1;
                        end else if (dte_rx_byte == s22) begin
                            screen_paused <= 1'b0;
                        end
                    end else if (!screen_paused) begin
                        case (em_state)
                            EM_START: begin
                                if (resp_suppressed) begin
                                    m_state <= m_after_emit;
                                end else if (!cfg_verbose && !resp_is_info) begin
                                    start_bcd({16'd0, v0_code}, 4'd1, 4'd0, EM_V0_CR);
                                end else if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                             !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte <= s3;
                                    dte_tx_wr   <= 1'b1;
                                    rom_pc      <= rom_entry_addr(eff_rcode);
                                    rom_wait    <= 1'b1;
                                    rom_sp      <= 2'd0;
                                    em_state    <= EM_LEAD_LF;
                                end
                            end

                            EM_LEAD_LF, EM_NL_LF: begin
                                if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                    !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte <= s4;
                                    dte_tx_wr   <= 1'b1;
                                    em_state    <= EM_ROM_STEP;
                                end
                            end

                            EM_V0_CR: begin
                                if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                    !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte <= s3;
                                    dte_tx_wr   <= 1'b1;
                                    m_state     <= m_after_emit;
                                end
                            end

                            EM_TRAIL_CR: begin
                                if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                    !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte <= s3;
                                    dte_tx_wr   <= 1'b1;
                                    em_state    <= EM_TRAIL_LF;
                                end
                            end

                            EM_TRAIL_LF: begin
                                if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                    !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte <= s4;
                                    dte_tx_wr   <= 1'b1;
                                    if (resp_is_info) begin
                                        resp_code <= R_OK;
                                        em_state  <= EM_START;
                                    end else begin
                                        m_state <= m_after_emit;
                                    end
                                end
                            end

                            EM_ABORT_CR: begin
                                if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                    !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte <= s3;
                                    dte_tx_wr   <= 1'b1;
                                    em_state    <= EM_ABORT_LF;
                                end
                            end

                            EM_ABORT_LF: begin
                                if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                    !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte <= s4;
                                    dte_tx_wr   <= 1'b1;
                                    m_state     <= m_after_emit;
                                end
                            end

                            EM_BCD_RUN: begin
                                if (bcd_bit != 5'd0) begin
                                    bcd_acc <= bcd_next_acc;
                                    bcd_sh  <= {bcd_sh[22:0], 1'b0};
                                    bcd_bit <= bcd_bit - 5'd1;
                                end else begin
                                    bcd_didx    <= 3'd7;
                                    bcd_nz_seen <= 1'b0;
                                    em_state    <= EM_BCD_OUT;
                                end
                            end

                            EM_BCD_OUT: begin
                                if (bcd_cur_dig != 4'd0 || bcd_nz_seen || bcd_didx == 3'd0 ||
                                    ({1'b0, bcd_didx} < bcd_zero_pad)) begin
                                    if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                        !flow_char_pending && !dte_echo_pending) begin
                                        dte_tx_byte <= 8'h30 + {4'd0, bcd_cur_dig};
                                        dte_tx_wr   <= 1'b1;
                                        if (bcd_cur_dig != 4'd0) bcd_nz_seen <= 1'b1;
                                        if (bcd_didx == 3'd0) em_state <= bcd_ret_state;
                                        else bcd_didx <= bcd_didx - 3'd1;
                                    end
                                end else if ({1'b0, bcd_didx} < bcd_space_pad) begin
                                    if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                        !flow_char_pending && !dte_echo_pending) begin
                                        dte_tx_byte <= " ";
                                        dte_tx_wr   <= 1'b1;
                                        bcd_didx    <= bcd_didx - 3'd1;
                                    end
                                end else begin
                                    bcd_didx <= bcd_didx - 3'd1;
                                end
                            end

                            EM_SPACES_CNT: begin
                                if (!rom_wait) begin
                                    tok_cnt  <= text_rom_q[5:0];
                                    rom_pc   <= rom_pc + 12'd1;
                                    rom_wait <= 1'b1;
                                    em_state <= EM_SPACES_EMIT;
                                end
                            end

                            EM_SPACES_EMIT: begin
                                if (tok_cnt == 6'd0) begin
                                    em_state <= EM_ROM_STEP;
                                end else if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                             !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte <= " ";
                                    dte_tx_wr   <= 1'b1;
                                    tok_cnt     <= tok_cnt - 6'd1;
                                end
                            end

                            EM_LOAD_PCFG: begin
                                if (state_we) begin
                                    // wait 1 tick
                                end else if (em_ram_wait) begin
                                    em_ram_wait <= 1'b0;
                                end else begin
                                    p_cfg[tok_idx[2:0]] <= state_q;
                                    if (tok_idx == 6'd7) begin
                                        em_state <= EM_ROM_STEP;
                                    end else begin
                                        tok_idx      <= tok_idx + 6'd1;
                                        em_ram_raddr <= prof_base + 10'h030 + {7'd0, tok_idx[2:0]} + 10'd1;
                                        em_ram_wait  <= 1'b1;
                                    end
                                end
                            end

                            EM_CONN_TAIL: begin
                                if (tok_sub == 4'd0) begin
                                    if (conn_show_arq) tok_sub <= 4'd1;
                                    else if (conn_show_hst) tok_sub <= 4'd5;
                                    else em_state <= EM_ROM_STEP;
                                end else if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                             !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_wr <= 1'b1;
                                    case (tok_sub)
                                        4'd1: begin dte_tx_byte <= "/"; tok_sub <= 4'd2; end
                                        4'd2: begin dte_tx_byte <= "A"; tok_sub <= 4'd3; end
                                        4'd3: begin dte_tx_byte <= "R"; tok_sub <= 4'd4; end
                                        4'd4: begin
                                            dte_tx_byte <= "Q";
                                            if (conn_show_hst) tok_sub <= 4'd5;
                                            else em_state <= EM_ROM_STEP;
                                        end
                                        4'd5: begin dte_tx_byte <= "/"; tok_sub <= 4'd6; end
                                        4'd6: begin dte_tx_byte <= "H"; tok_sub <= 4'd7; end
                                        4'd7: begin dte_tx_byte <= "S"; tok_sub <= 4'd8; end
                                        default: begin dte_tx_byte <= "T"; em_state <= EM_ROM_STEP; end
                                    endcase
                                end
                            end

                            EM_CALL_TIME: begin
                                if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                    !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte <= ":";
                                    dte_tx_wr   <= 1'b1;
                                    if (tok_sub == 4'd0) begin
                                        tok_sub <= 4'd1;
                                        start_bcd({18'd0, call_mm}, 4'd2, 4'd0, EM_CALL_TIME);
                                    end else begin
                                        tok_sub <= 4'd2;
                                        start_bcd({18'd0, call_ss}, 4'd2, 4'd0, EM_ROM_STEP);
                                    end
                                end
                            end

                            EM_SGRID_STEP: begin
                                if (tok_sub <= 4'd4) begin
                                    if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                        !flow_char_pending && !dte_echo_pending) begin
                                        dte_tx_wr <= 1'b1;
                                        case (tok_sub)
                                            4'd0: begin dte_tx_byte <= " "; tok_sub <= 4'd1; end
                                            4'd1: begin dte_tx_byte <= " "; tok_sub <= (tok_col == 3'd0) ? 4'd2 : 4'd3; end
                                            4'd2: begin dte_tx_byte <= " "; tok_sub <= 4'd3; end
                                            4'd3: begin
                                                dte_tx_byte <= "S";
                                                tok_sub     <= 4'd4;
                                                start_bcd({18'd0, tok_idx}, 4'd2, 4'd0, EM_SGRID_STEP);
                                            end
                                            default: begin
                                                dte_tx_byte  <= "=";
                                                em_ram_raddr <= prof_base + {4'd0, tok_idx};
                                                em_ram_wait  <= 1'b1;
                                                tok_sub      <= 4'd5;
                                            end
                                        endcase
                                    end
                                end else if (tok_sub == 4'd5) begin
                                    if (state_we) begin
                                        // wait
                                    end else if (em_ram_wait) begin
                                        em_ram_wait <= 1'b0;
                                    end else begin
                                        tok_sub <= 4'd6;
                                        start_bcd({16'd0, ((prof_base == 10'h100 && tok_idx == 6'd1) ? s1 : state_q)},
                                                  4'd3, 4'd0, EM_SGRID_STEP);
                                    end
                                end else if (tok_sub == 4'd6) begin
                                    if (tok_idx == 6'd38 || tok_col == 3'd5) begin
                                        if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                            !flow_char_pending && !dte_echo_pending) begin
                                            dte_tx_byte <= s3;
                                            dte_tx_wr   <= 1'b1;
                                            tok_sub     <= 4'd7;
                                        end
                                    end else begin
                                        tok_col <= tok_col + 3'd1;
                                        tok_idx <= tok_idx + 6'd1;
                                        tok_sub <= 4'd0;
                                    end
                                end else begin // tok_sub == 4'd7
                                    if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                        !flow_char_pending && !dte_echo_pending) begin
                                        dte_tx_byte <= s4;
                                        dte_tx_wr   <= 1'b1;
                                        if (tok_idx == 6'd38) begin
                                            em_state <= EM_ROM_STEP;
                                        end else begin
                                            tok_col <= 3'd0;
                                            tok_idx <= tok_idx + 6'd1;
                                            tok_sub <= 4'd0;
                                        end
                                    end
                                end
                            end

                            EM_STR_DUMP: begin
                                if (str_idx >= str_len) begin
                                    em_state <= str_ret_state;
                                end else if (state_we) begin
                                    // wait
                                end else if (em_ram_wait) begin
                                    em_ram_wait <= 1'b0;
                                end else if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                             !flow_char_pending && !dte_echo_pending) begin
                                    dte_tx_byte  <= state_q;
                                    dte_tx_wr    <= 1'b1;
                                    str_idx      <= str_idx + 6'd1;
                                    em_ram_raddr <= str_base + {4'd0, str_idx} + 10'd1;
                                    em_ram_wait  <= 1'b1;
                                end
                            end

                            EM_PHONE_LOOP: begin
                                if (tok_sub <= 4'd5) begin
                                    if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                        !flow_char_pending && !dte_echo_pending) begin
                                        dte_tx_wr <= 1'b1;
                                        case (tok_sub)
                                            4'd0: begin dte_tx_byte <= " "; tok_sub <= 4'd1; end
                                            4'd1: begin dte_tx_byte <= " "; tok_sub <= 4'd2; end
                                            4'd2: begin dte_tx_byte <= " "; tok_sub <= 4'd3; end
                                            4'd3: begin dte_tx_byte <= 8'h30 + {6'd0, tok_slot}; tok_sub <= 4'd4; end
                                            4'd4: begin dte_tx_byte <= ":"; tok_sub <= 4'd5; end
                                            default: begin
                                                dte_tx_byte  <= " ";
                                                em_ram_raddr <= 10'h280 + {2'b00, tok_slot, 6'd0};
                                                em_ram_wait  <= 1'b1;
                                                tok_sub      <= 4'd6;
                                            end
                                        endcase
                                    end
                                end else if (tok_sub == 4'd6) begin
                                    if (state_we) begin
                                        // wait
                                    end else if (em_ram_wait) begin
                                        em_ram_wait <= 1'b0;
                                    end else begin
                                        if (state_q == 8'd0) begin
                                            tok_sub <= 4'd7;
                                        end else begin
                                            str_base      <= 10'h280 + {2'b00, tok_slot, 6'd1};
                                            str_len       <= (state_q > 8'd54) ? 6'd54 : state_q[5:0];
                                            str_idx       <= 6'd0;
                                            em_ram_raddr  <= 10'h280 + {2'b00, tok_slot, 6'd1};
                                            em_ram_wait   <= 1'b1;
                                            str_ret_state <= EM_PHONE_LOOP;
                                            tok_sub       <= 4'd7;
                                            em_state      <= EM_STR_DUMP;
                                        end
                                    end
                                end else if (tok_sub == 4'd7) begin
                                    if (tok_slot == 2'd3) begin
                                        em_state <= EM_ROM_STEP;
                                    end else if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                                 !flow_char_pending && !dte_echo_pending) begin
                                        dte_tx_byte <= s3;
                                        dte_tx_wr   <= 1'b1;
                                        tok_sub     <= 4'd8;
                                    end
                                end else begin // tok_sub == 4'd8
                                    if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                        !flow_char_pending && !dte_echo_pending) begin
                                        dte_tx_byte <= s4;
                                        dte_tx_wr   <= 1'b1;
                                        tok_slot    <= tok_slot + 2'd1;
                                        tok_sub     <= 4'd0;
                                    end
                                end
                            end

                            EM_ROM_STEP: begin
                                if (!rom_wait) begin
                                    if (text_rom_q == TOK_END) begin
                                        if (rom_sp != 2'd0) begin
                                            rom_sp   <= rom_sp - 2'd1;
                                            rom_pc   <= (rom_sp == 2'd2) ? rom_ret1 : rom_ret0;
                                            rom_wait <= 1'b1;
                                        end else begin
                                            em_state <= EM_TRAIL_CR;
                                        end
                                    end else if (text_rom_q >= 8'h20 && text_rom_q <= 8'h7E) begin
                                        if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                            !flow_char_pending && !dte_echo_pending) begin
                                            dte_tx_byte <= text_rom_q;
                                            dte_tx_wr   <= 1'b1;
                                            rom_pc      <= rom_pc + 12'd1;
                                            rom_wait    <= 1'b1;
                                        end
                                    end else if (text_rom_q == TOK_NL) begin
                                        if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                            !flow_char_pending && !dte_echo_pending) begin
                                            dte_tx_byte <= s3;
                                            dte_tx_wr   <= 1'b1;
                                            rom_pc      <= rom_pc + 12'd1;
                                            rom_wait    <= 1'b1;
                                            em_state    <= EM_NL_LF;
                                        end
                                    end else if (text_rom_q == TOK_SPACES) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        em_state <= EM_SPACES_CNT;
                                    end else if (text_rom_q == TOK_SUB_ACT || text_rom_q == TOK_SUB_NV0 || text_rom_q == TOK_SUB_NV1) begin
                                        if (rom_sp == 2'd0) rom_ret0 <= rom_pc + 12'd1;
                                        else rom_ret1 <= rom_pc + 12'd1;
                                        rom_sp   <= rom_sp + 2'd1;
                                        rom_pc   <= ROM_SUB_PROF;
                                        rom_wait <= 1'b1;
                                        if (text_rom_q == TOK_SUB_ACT) begin
                                            prof_base <= 10'h100;
                                            p_cfg[0]  <= pack_active_cfg(3'd0);
                                            p_cfg[1]  <= pack_active_cfg(3'd1);
                                            p_cfg[2]  <= pack_active_cfg(3'd2);
                                            p_cfg[3]  <= pack_active_cfg(3'd3);
                                            p_cfg[4]  <= pack_active_cfg(3'd4);
                                            p_cfg[5]  <= pack_active_cfg(3'd5);
                                            p_cfg[6]  <= pack_active_cfg(3'd6);
                                            p_cfg[7]  <= pack_active_cfg(3'd7);
                                        end else begin
                                            prof_base    <= (text_rom_q == TOK_SUB_NV0) ? 10'h140 : 10'h180;
                                            tok_idx      <= 6'd0;
                                            em_ram_raddr <= ((text_rom_q == TOK_SUB_NV0) ? 10'h140 : 10'h180) + 10'h030;
                                            em_ram_wait  <= 1'b1;
                                            em_state     <= EM_LOAD_PCFG;
                                        end
                                    end else if (text_rom_q == TOK_BANNER ||
                                                 text_rom_q == TOK_DIAL_MODE || text_rom_q == TOK_HOOK_STATE ||
                                                 text_rom_q == TOK_COMP_STR  || text_rom_q == TOK_PROT_STR   ||
                                                 text_rom_q == TOK_DISC_STR  || text_rom_q == TOK_MOD_STR) begin
                                        if (rom_sp == 2'd0) rom_ret0 <= rom_pc + 12'd1;
                                        else rom_ret1 <= rom_pc + 12'd1;
                                        rom_sp   <= rom_sp + 2'd1;
                                        rom_wait <= 1'b1;
                                        case (text_rom_q)
                                            TOK_BANNER:     rom_pc <= ROM_INFO_I3;
                                            TOK_DIAL_MODE:  rom_pc <= p_cfg[0][6] ? ROM_W_PULSE : ROM_W_TONE;
                                            TOK_HOOK_STATE: rom_pc <= (off_hook || call_connected) ? ROM_W_OFF_HOOK : ROM_W_ON_HOOK;
                                            TOK_COMP_STR:   rom_pc <= (cfg_amp_m == 3'd0 || cfg_amp_k == 2'd0) ? ROM_W_NONE :
                                                                      (cfg_amp_k == 2'd3) ? ROM_W_MNP5 : ROM_W_V42BIS;
                                            TOK_PROT_STR:   rom_pc <= (cfg_amp_m == 3'd0) ? ROM_W_NONE : ROM_W_LAPM;
                                            TOK_DISC_STR: begin
                                                case (disc_reason)
                                                    DISC_DTR:        rom_pc <= ROM_W_DISC_DTR;
                                                    DISC_LOCAL:      rom_pc <= ROM_W_DISC_LOCAL;
                                                    DISC_REMOTE:     rom_pc <= ROM_W_DISC_REMOTE;
                                                    DISC_TIMEO:      rom_pc <= ROM_W_DISC_TIMEO;
                                                    DISC_ABORT:      rom_pc <= ROM_W_DISC_ABORT;
                                                    DISC_NODIALTONE: rom_pc <= ROM_NO_DIALTONE;
                                                    DISC_BUSY:       rom_pc <= ROM_BUSY;
                                                    default:         rom_pc <= ROM_W_NONE;
                                                endcase
                                            end
                                            default: rom_pc <= (eff_rate_id == 5'd9) ? ROM_W_MOD_HST :
                                                               (eff_rate_id <= 5'd8) ? ROM_W_MOD_V32B : ROM_W_MOD_V34;
                                        endcase
                                    end else if (text_rom_q >= 8'h90 && text_rom_q <= 8'hAD) begin
                                        if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                            !flow_char_pending && !dte_echo_pending) begin
                                            dte_tx_byte <= 8'h30 + {4'd0, p_tok_val};
                                            dte_tx_wr   <= 1'b1;
                                            rom_pc      <= rom_pc + 12'd1;
                                            rom_wait    <= 1'b1;
                                        end
                                    end else if (text_rom_q == TOK_LIVE_PARITY || text_rom_q == TOK_LIVE_WLEN ||
                                                 text_rom_q == TOK_BIT_1D) begin
                                        if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                            !flow_char_pending && !dte_echo_pending) begin
                                            dte_tx_byte <= (text_rom_q == TOK_LIVE_PARITY) ? live_parity_ch :
                                                           (text_rom_q == TOK_LIVE_WLEN)   ? live_wordlen_ch :
                                                           (8'h30 + {6'd0, sreg_query_val[1:0]});
                                            dte_tx_wr   <= 1'b1;
                                            rom_pc      <= rom_pc + 12'd1;
                                            rom_wait    <= 1'b1;
                                        end
                                    end else if (text_rom_q == TOK_CONN_TAIL) begin
                                        if (!conn_show_rate) begin
                                            rom_pc   <= rom_pc + 12'd1;
                                            rom_wait <= 1'b1;
                                        end else if (!dte_tx_busy && !dte_tx_wr && !rx_pop_pending &&
                                                     !flow_char_pending && !dte_echo_pending) begin
                                            dte_tx_byte <= " ";
                                            dte_tx_wr   <= 1'b1;
                                            rom_pc      <= rom_pc + 12'd1;
                                            rom_wait    <= 1'b1;
                                            tok_sub     <= 4'd0;
                                            start_bcd(rate_to_val(eff_rate_id), 4'd1, 4'd0, EM_CONN_TAIL);
                                        end
                                    end else if (text_rom_q == TOK_AMP_N) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd({20'd0, p_cfg[6][3:0]}, 4'd1, 4'd0, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_AMP_U) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd({20'd0, p_cfg[6][7:4]}, 4'd1, 4'd0, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_LIVE_BAUD) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd(rate_to_val(scc_rate_id), 4'd1, 4'd0, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_SREG_3D) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd({16'd0, sreg_query_val}, 4'd3, 4'd0, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_TX_CHARS) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd(tx_chars, 4'd1, 4'd8, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_RX_CHARS) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd(rx_chars, 4'd1, 4'd8, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_TX_BLKS) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd((tx_chars >> 7) + {23'd0, |tx_chars[6:0]}, 4'd1, 4'd8, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_RX_BLKS) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd((rx_chars >> 7) + {23'd0, |rx_chars[6:0]}, 4'd1, 4'd8, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_RETRAINS) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd({16'd0, retrains_cnt}, 4'd1, 4'd8, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_CALL_TIME) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        tok_sub  <= 4'd0;
                                        start_bcd({17'd0, call_hh}, 4'd2, 4'd0, EM_CALL_TIME);
                                    end else if (text_rom_q == TOK_EFF_SPEED) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        start_bcd(rate_to_val(eff_rate_id), 4'd1, 4'd0, EM_ROM_STEP);
                                    end else if (text_rom_q == TOK_SREG_GRID) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        tok_idx  <= 6'd0;
                                        tok_col  <= 3'd0;
                                        tok_sub  <= 4'd0;
                                        em_state <= EM_SGRID_STEP;
                                    end else if (text_rom_q == TOK_LAST_DIAL ||
                                                 (text_rom_q == TOK_Z_ONE && z_query_is_last)) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        if (last_dial_len != 7'd0) begin
                                            str_base      <= 10'h080;
                                            str_len       <= last_dial_len[5:0];
                                            str_idx       <= 6'd0;
                                            em_ram_raddr  <= 10'h080;
                                            em_ram_wait   <= 1'b1;
                                            str_ret_state <= EM_ROM_STEP;
                                            em_state      <= EM_STR_DUMP;
                                        end
                                    end else if (text_rom_q == TOK_Z_ONE) begin
                                        // Read length byte of &Z[z_query_slot] first via tok_sub=6 helper
                                        rom_pc        <= rom_pc + 12'd1;
                                        rom_wait      <= 1'b1;
                                        em_ram_raddr  <= 10'h280 + {2'b00, z_query_slot, 6'd0};
                                        em_ram_wait   <= 1'b1;
                                        em_state      <= EM_Z_ONE_LEN;
                                    end else if (text_rom_q == TOK_PHONE_ALL) begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                        tok_slot <= 2'd0;
                                        tok_sub  <= 4'd0;
                                        em_state <= EM_PHONE_LOOP;
                                    end else begin
                                        rom_pc   <= rom_pc + 12'd1;
                                        rom_wait <= 1'b1;
                                    end
                                end
                            end

                            EM_Z_ONE_LEN: begin
                                if (state_we) begin
                                    // wait
                                end else if (em_ram_wait) begin
                                    em_ram_wait <= 1'b0;
                                end else if (state_q == 8'd0) begin
                                    em_state <= EM_ROM_STEP;
                                end else begin
                                    str_base      <= 10'h280 + {2'b00, z_query_slot, 6'd1};
                                    str_len       <= (state_q > 8'd54) ? 6'd54 : state_q[5:0];
                                    str_idx       <= 6'd0;
                                    em_ram_raddr  <= 10'h280 + {2'b00, z_query_slot, 6'd1};
                                    em_ram_wait   <= 1'b1;
                                    str_ret_state <= EM_ROM_STEP;
                                    em_state      <= EM_STR_DUMP;
                                end
                            end

                            default: em_state <= EM_START;
                        endcase
                    end
                end

                default: m_state <= M_CMD_IDLE;
            endcase
        end
    end

endmodule
