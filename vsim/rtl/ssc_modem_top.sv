`timescale 1ns / 1ps

module ssc_modem_top (
    input  wire        clk,
    input  wire        reset,
    input  wire        ssc_enable,
    input  wire        turbo_57k6,
    input  wire        modem_enable,
    input  wire        listen_enable,
    input  wire        force_auto_ans,
    input  wire        cts_force_high,

    // CPU bus to Slot 2 Super Serial Card
    input  wire        io_sel,
    input  wire        rom_sel,
    input  wire        c8_sel,
    input  wire [10:0] addr11,
    input  wire  [7:0] addr,
    input  wire        we,
    input  wire  [7:0] din,
    output wire  [7:0] dout,
    input  wire        cycle_end,
    output wire        irq,

    // Observe SSC internal control lines
    output wire        ssc_rts_n,
    output wire        ssc_fifo_rts_n,
    output wire        ssc_sw_rts_n,
    output wire        ssc_dtr_n,
    output wire        mdm_cts_n,
    output wire        mdm_dcd,

    // HPS /dev/ttyS1 (MidiLink) side
    output wire        hps_txd,
    input  wire        hps_rxd,
    output wire        hps_rts_n,
    input  wire        hps_cts_n,
    output wire        hps_dtr_n,
    input  wire        hps_dsr_n,
    input  wire [31:0] hps_uart_speed,

    // Passport 6850 + 6840 MIDI Card test interface (MIDI TX looped back to MIDI RX)
    input  wire        pm_enable,
    input  wire        pm_ph0_en,
    input  wire        pm_dev_sel,
    output wire  [7:0] pm_dout,
    output wire        pm_irq,
    output wire [23:0] ssc_baud_div_out
);

    wire        ssc_txd;
    wire        mdm_rxd;
    wire [23:0] ssc_div;
    wire [30:0] ssc_setup;

    hayes_modem #(
        .GUARD_TICKS(20000),
        .RING_TICKS(250000)
    ) mdm (
        .clk            (clk),
        .reset          (reset),
        .enable         (modem_enable),
        .listen_enable  (listen_enable),
        .force_auto_ans (force_auto_ans),
        .scc_txd        (ssc_txd),
        .scc_rxd        (mdm_rxd),
        .scc_rts_n      (ssc_fifo_rts_n),
        .scc_sw_rts_n   (ssc_sw_rts_n),
        .scc_dtr_n      (ssc_dtr_n),
        .scc_cts_n      (mdm_cts_n),
        .scc_dcd        (mdm_dcd),
        .scc_baud_div   (ssc_div),
        .scc_uart_setup (ssc_setup),
        .hps_txd        (hps_txd),
        .hps_rxd        (hps_rxd),
        .hps_rts_n      (hps_rts_n),
        .hps_cts_n      (hps_cts_n),
        .hps_dtr_n      (hps_dtr_n),
        .hps_dsr_n      (hps_dsr_n),
        .hps_uart_speed (hps_uart_speed)
    );

    super_serial_card ssc (
        .clk        (clk),
        .reset      (reset),
        .enable     (ssc_enable),
        .turbo_57k6 (turbo_57k6),
        .io_sel     (io_sel),
        .rom_sel    (rom_sel),
        .c8_sel     (c8_sel),
        .addr11     (addr11),
        .addr       (addr),
        .we         (we),
        .din        (din),
        .dout       (dout),
        .cycle_end  (cycle_end),
        .irq        (irq),
        .txd        (ssc_txd),
        .rxd        (modem_enable ? mdm_rxd : hps_rxd),
        .rts_n      (ssc_rts_n),
        .fifo_rts_n (ssc_fifo_rts_n),
        .sw_rts_n   (ssc_sw_rts_n),
        .dtr_n      (ssc_dtr_n),
        .cts_n      (cts_force_high ? 1'b1 : (modem_enable ? mdm_cts_n : hps_cts_n)),
        .dcd        (modem_enable ? mdm_dcd : ~hps_dsr_n),
        .dsr_n      (1'b0),
        .baud_div   (ssc_div),
        .uart_setup (ssc_setup)
    );
    assign ssc_baud_div_out = ssc_div;

    wire pm_midi_wire;
    passport_midi pm_inst (
        .clk     (clk),
        .reset   (reset),
        .enable  (pm_enable),
        .ph0_en  (pm_ph0_en),
        .bus_ce  (cycle_end),
        .dev_sel (pm_dev_sel),
        .addr    (addr[3:0]),
        .we      (we),
        .din     (din),
        .dout    (pm_dout),
        .irq     (pm_irq),
        .midi_tx (pm_midi_wire),
        .midi_rx (pm_midi_wire)
    );

endmodule
