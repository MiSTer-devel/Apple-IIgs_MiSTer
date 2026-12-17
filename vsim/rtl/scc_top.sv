`timescale 1ns / 1ps

module scc_top (
    input  wire        clk,
    input  wire        reset,
    input  wire        scc_cs,
    input  wire        scc_we,
    input  wire [1:0]  scc_rs,
    input  wire [7:0]  scc_wdata,
    output wire [7:0]  scc_rdata,
    output wire        scc_irq_n,
    input  wire        scc_ext_loop,
    input  wire        cts_a,
    input  wire        cts_b,
    input  wire        dcd_a,
    input  wire        dcd_b,
    output wire        rts_a,
    output wire        rts_b,
    output wire        dtr_a,
    output wire        dtr_b,
    output wire        txd_a,
    output wire        txd_b,
    output wire [23:0] baud_divid_a,
    output wire [23:0] baud_divid_b
);

    wire scc_txd_a, scc_txd_b;
    assign txd_a = scc_txd_a;
    assign txd_b = scc_txd_b;
    wire scc_rxd_a = scc_ext_loop ? scc_txd_b : 1'b1;
    wire scc_rxd_b = scc_ext_loop ? scc_txd_a : 1'b1;

    scc dut_scc (
        .clk(clk),
        .cep(1'b1),
        .cen(scc_cs),
        .reset_hw(reset),
        .cs(scc_cs),
        .we(scc_we),
        .rs(scc_rs),
        .wdata(scc_wdata),
        .rdata(scc_rdata),
        ._irq(scc_irq_n),
        .rxd(scc_rxd_a),
        .txd(scc_txd_a),
        .cts(cts_a),
        .rts(rts_a),
        .rxd_b(scc_rxd_b),
        .txd_b_out(scc_txd_b),
        .cts_b(cts_b),
        .rts_b(rts_b),
        .dcd_a(dcd_a),
        .dcd_b(dcd_b),
        .dtr_a(dtr_a),
        .dtr_b(dtr_b),
        .baud_divid_a(baud_divid_a),
        .baud_divid_b(baud_divid_b),
        .uart_setup_a(),
        .uart_setup_b(),
        .wreq()
    );

endmodule
