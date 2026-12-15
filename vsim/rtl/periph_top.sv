// SPDX-License-Identifier: GPL-3.0-or-later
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

    // --- Paddle Timer DUT ports ---
    input  wire        pdl_trigger,
    input  wire [7:0]  pdl_value,
    input  wire [31:0] pdl_ticks,
    output wire        pdl_expired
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
        .rom_select(rom_select)
    );

    paddle_timer dut_pdl (
        .clk(clk),
        .reset(reset),
        .trigger(pdl_trigger),
        .paddle_value(pdl_value),
        .tick_counter(pdl_ticks),
        .timer_expired(pdl_expired)
    );

endmodule
