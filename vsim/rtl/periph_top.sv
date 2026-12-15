`timescale 1ns / 1ps

module periph_top (
    input  wire        clk,
    input  wire        reset,
    input  wire        cold_reset,
    input  wire        rom_select,

    // --- ADB DUT ports ---
    input  wire        adb_cen,
    input  wire [7:0]  adb_addr,
    input  wire        adb_rw,
    input  wire [7:0]  adb_din,
    input  wire        adb_strobe,
    input  wire [10:0] ps2_key,
    input  wire [24:0] ps2_mouse,
    input  wire        selftest_override,
    output wire [7:0]  adb_dout_comb,
    output wire        adb_irq,
    output wire        adb_open_apple,
    output wire        adb_closed_apple,
    output wire        adb_shift,
    output wire        adb_ctrl,
    output wire        adb_akd,
    output wire        adb_reset_key,
    output wire        adb_sys_reset,

    // --- PRTC DUT ports ---
    input  wire        prtc_cen,
    input  wire        prtc_addr,
    input  wire        prtc_rw,
    input  wire [7:0]  prtc_din,
    input  wire        prtc_strobe,
    input  wire [32:0] prtc_timestamp,
    output wire [7:0]  prtc_dout,
    output wire        prtc_1sec_irq,
    output wire        prtc_qsec_irq,

    // --- Paddle Timer DUT ports ---
    input  wire        pdl_trigger,
    input  wire [7:0]  pdl_value,
    input  wire [31:0] pdl_ticks,
    output wire        pdl_expired,

    // --- Z8530 SCC DUT ports ---
    input  wire        scc_cs,
    input  wire        scc_we,
    input  wire [1:0]  scc_rs,
    input  wire [7:0]  scc_wdata,
    output wire [7:0]  scc_rdata,
    output wire        scc_irq_n,
    input  wire        scc_ext_loop,

    // --- WOZ Floppy Controller DUT ports ---
    output wire [31:0] woz_sd_lba,
    output wire        woz_sd_rd,
    output wire        woz_sd_wr,
    input  wire        woz_sd_ack,
    input  wire [8:0]  woz_sd_buff_addr,
    input  wire [4:0]  woz_sd_buff_blk,
    output wire [5:0]  woz_sd_blk_cnt,
    input  wire [7:0]  woz_sd_buff_dout,
    output wire [7:0]  woz_sd_buff_din,
    input  wire        woz_sd_buff_wr,
    input  wire        woz_img_mounted,
    input  wire        woz_img_readonly,
    input  wire [63:0] woz_img_size,
    input  wire [7:0]  woz_track_id,
    output wire        woz_ready,
    output wire        woz_busy,
    input  wire        woz_active,
    output wire [31:0] woz_bit_count,
    input  wire [15:0] woz_bit_addr,
    output wire [7:0]  woz_bit_data,
    input  wire [7:0]  woz_bit_data_in,
    input  wire        woz_bit_we,
    input  wire [15:0] woz_bit_wr_addr,
    output wire        woz_is_flux,
    output wire        woz_wp
);

    adb dut_adb (
        .CLK_14M(clk),
        .cen(adb_cen),
        .reset(reset),
        .cold_reset(cold_reset),
        .addr(adb_addr),
        .rw(adb_rw),
        .din(adb_din),
        .dout(),
        .dout_comb(adb_dout_comb),
        .irq(adb_irq),
        .kbd_srq_irq(),
        .strobe(adb_strobe),
        .ps2_key(ps2_key),
        .ps2_mouse(ps2_mouse),
        .vbl_count(9'd0),
        .CLR80COL(), .STORE80(), .RAMRD(), .RAMWRT(), .ALTZP(),
        .capslock(),
        .selftest_override(selftest_override),
        .open_apple(adb_open_apple),
        .closed_apple(adb_closed_apple),
        .apple_shift(adb_shift),
        .apple_ctrl(adb_ctrl),
        .akd(adb_akd),
        .K(),
        .reset_key_pressed(adb_reset_key),
        .sys_reset_req(adb_sys_reset),
        .rom_select(rom_select)
    );

    prtc dut_prtc (
        .CLK_14M(clk),
        .cen(prtc_cen),
        .reset(reset),
        .addr(prtc_addr),
        .timestamp(prtc_timestamp),
        .din(prtc_din),
        .dout(prtc_dout),
        .onesecond_irq(prtc_1sec_irq),
        .qtrsecond_irq(prtc_qsec_irq),
        .rw(prtc_rw),
        .strobe(prtc_strobe),
        .bk_addr(8'h00),
        .bk_wr(1'b0),
        .bk_data(8'h00),
        .bk_q()
    );

    paddle_timer dut_pdl (
        .clk(clk),
        .reset(reset),
        .trigger(pdl_trigger),
        .paddle_value(pdl_value),
        .tick_counter(pdl_ticks),
        .timer_expired(pdl_expired)
    );

    wire scc_txd_a, scc_txd_b;
    wire scc_rxd_a = scc_ext_loop ? scc_txd_b : 1'b1;
    wire scc_rxd_b = scc_ext_loop ? scc_txd_a : 1'b1;

    scc dut_scc (
        .clk(clk),
        .cep(scc_cs),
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
        .cts(1'b0),
        .rts(),
        .rxd_b(scc_rxd_b),
        .txd_b_out(scc_txd_b),
        .cts_b(1'b0),
        .rts_b(),
        .dcd_a(1'b1),
        .dcd_b(1'b1),
        .dtr_a(),
        .dtr_b(),
        .baud_divid_a(),
        .baud_divid_b(),
        .uart_setup_a(),
        .uart_setup_b(),
        .wreq()
    );

    /* verilator lint_off PINMISSING */
    woz_floppy_controller #(
        .IS_35_INCH(0)
    ) dut_woz (
        .clk(clk),
        .reset(reset),
        .sd_lba(woz_sd_lba),
        .sd_rd(woz_sd_rd),
        .sd_wr(woz_sd_wr),
        .sd_ack(woz_sd_ack),
        .sd_buff_addr(woz_sd_buff_addr),
        .sd_buff_blk(woz_sd_buff_blk),
        .sd_blk_cnt(woz_sd_blk_cnt),
        .sd_buff_dout(woz_sd_buff_dout),
        .sd_buff_din(woz_sd_buff_din),
        .sd_buff_wr(woz_sd_buff_wr),
        .img_mounted(woz_img_mounted),
        .img_readonly(woz_img_readonly),
        .img_size(woz_img_size),
        .track_id(woz_track_id),
        .ready(woz_ready),
        .disk_mounted(),
        .busy(woz_busy),
        .active(woz_active),
        .bit_count(woz_bit_count),
        .bit_addr(woz_bit_addr),
        .stable_side(1'b0),
        .bit_data(woz_bit_data),
        .bit_data_in(woz_bit_data_in),
        .bit_we(woz_bit_we),
        .bit_wr_addr(woz_bit_wr_addr),
        .track_load_complete(),
        .is_flux_track(woz_is_flux),
        .flux_data_size(),
        .flux_total_ticks(),
        .track_data_valid(),
        .disk_type_mismatch(),
        .disk_write_protected(woz_wp),
        .optimal_bit_timing(),
        .dbg_load_sum(),
        .dbg_load_bytes(),
        .dbg_load_blocks()
    );
    /* verilator lint_on PINMISSING */

endmodule
