`timescale 1ns / 1ps

module vgc_top (
    input  wire        clk_vid,
    input  wire        ce_pix,
    input  wire        clk_cpu,
    input  wire        clk_114,
    input  wire        geo_ce_in,
    input  wire        geo_stretch_en,

    // CPU-side Mega II slowram port (for testbench setup & NEWVIDEO[7:6] linearize verification)
    input  wire        cpu_ce,
    input  wire        cpu_we,
    input  wire        cpu_bank0,
    input  wire [15:0] cpu_addr,
    input  wire [7:0]  cpu_din,
    output wire [7:0]  cpu_dout,

    // Video registers / soft switches
    input  wire [7:0]  NEWVIDEO,
    input  wire [7:0]  C02BVAL,
    input  wire [7:0]  TEXTCOLOR,
    input  wire [3:0]  BORDERCOLOR,
    input  wire        MONOCOLOR,
    input  wire [2:0]  monitor_type,
    input  wire        HIRES_MODE,
    input  wire        AN3,
    input  wire        STORE80,
    input  wire        ALTCHARSET,
    input  wire        EIGHTYCOL,
    input  wire        PAGE2,
    input  wire        TEXTG,
    input  wire        MIXG,

    // Outputs for inspection
    output wire [9:0]  H,
    output wire [8:0]  V,
    output wire [7:0]  R,
    output wire [7:0]  G,
    output wire [7:0]  B,
    output wire        scanline_irq,
    output wire        vbl_irq,
    output wire        mega2_vbl,
    output wire [7:0]  video_data,
    output wire [7:0]  shr_bus_byte,
    output wire        geo_ce_out,
    output wire [23:0] geo_rgb_out,
    output wire        geo_hs_out,
    output wire        geo_vs_out,
    output wire        geo_hb_out,
    output wire        geo_vb_out,
    output wire        geo_shr_frame,
    output wire [6:0]  hchar,
    output wire        vblank
);

    wire [10:0] vt_hpos;
    wire [9:0]  vt_vpos;
    wire [9:0]  vt_m2v;
    wire [6:0]  vt_hchar;
    wire [3:0]  vt_ph0_phase;
    wire        vt_ph0_stb, vt_line_stb;
    wire        hs, vs, hb, vb;

    assign H = vt_hpos[9:0];
    assign V = vt_vpos[8:0];
    assign hchar  = vt_hchar;
    assign vblank = vb;

    video_timing vt (
        .clk_vid(clk_vid),
        .ce_pix(ce_pix),
        .pal(C02BVAL[4]),
        .hsync(hs),
        .vsync(vs),
        .hblank(hb),
        .vblank(vb),
        .mega2_vbl(mega2_vbl),
        .hpos(vt_hpos),
        .vpos(vt_vpos),
        .m2_vpos(vt_m2v),
        .hchar(vt_hchar),
        .ph0_phase(vt_ph0_phase),
        .ph0_stb(vt_ph0_stb),
        .line_stb(vt_line_stb)
    );

    wire [22:0] video_addr;

    // Mega II Aux DRAM ($E1:2000-$9FFF) SHR linearize mux (matches iigs.sv)
    wire [14:0] slow_a_off  = cpu_addr[14:0] - 15'h2000;
    wire        slow_a_lin  = cpu_bank0 && (cpu_addr >= 16'h2000) && (cpu_addr < 16'hA000) && (NEWVIDEO[7] | NEWVIDEO[6]);
    wire [16:0] slow_a_addr = slow_a_lin ? {1'b1, 16'h2000 + {1'b0, slow_a_off[0], slow_a_off[14:1]}}
                                         : {cpu_bank0, cpu_addr};
    wire [14:0] slow_b_off  = video_addr[14:0] - 15'h2000;
    wire        slow_b_lin  = video_addr[16] && (video_addr[15:0] >= 16'h2000) && (video_addr[15:0] < 16'hA000) && (NEWVIDEO[7] | video_addr[17]);
    wire [16:0] slow_b_addr = slow_b_lin ? {1'b1, 16'h2000 + {1'b0, slow_b_off[0], slow_b_off[14:1]}}
                                         : video_addr[16:0];

    /* verilator lint_off PINMISSING */
    dpram #(.widthad_a(17)) slowram (
        .clock_a(clk_cpu),
        .address_a(slow_a_addr),
        .data_a(cpu_din),
        .q_a(cpu_dout),
        .wren_a(cpu_we),
        .ce_a(cpu_ce),
        .clock_b(clk_vid),
        .address_b(slow_b_addr),
        .data_b(8'h00),
        .q_b(video_data),
        .wren_b(1'b0),
        .enable_b(ce_pix)
    );
    /* verilator lint_on PINMISSING */

    wire vgc_pix_shr;

    vgc dut_vgc (
        .CLK_28M(clk_vid),
        .CLK_14M(clk_cpu),
        .clk_vid(clk_vid),
        .ce_pix(ce_pix),
        .H(H),
        .V(V),
        .scanline_irq(scanline_irq),
        .vbl_irq(vbl_irq),
        .R(R),
        .G(G),
        .B(B),
        .video_addr(video_addr),
        .video_data(video_data),
        .TEXTCOLOR(TEXTCOLOR),
        .BORDERCOLOR(BORDERCOLOR),
        .HIRES_MODE(HIRES_MODE),
        .AN3(AN3),
        .STORE80(STORE80),
        .ALTCHARSET(ALTCHARSET),
        .EIGHTYCOL(EIGHTYCOL),
        .PAGE2(PAGE2),
        .TEXTG(TEXTG),
        .MIXG(MIXG),
        .SHRG(NEWVIDEO[7]),
        .DHRG_MONO(NEWVIDEO[5]),
        .MONOCOLOR(MONOCOLOR),
        .LANGSEL(C02BVAL[3] ? C02BVAL[7:5] : 3'd0),
        .monitor_type(monitor_type),
        .shr_bus_byte(shr_bus_byte),
        .pix_shr(vgc_pix_shr)
    );

    video_geom dut_geom (
        .clk(clk_114),
        .ce_in(geo_ce_in),
        .rgb_in({R, G, B}),
        .hs_in(~hs),
        .vs_in(~vs),
        .hb_in(hb),
        .vb_in(vb),
        .shr_in(NEWVIDEO[7]),
        .pix_shr_in(vgc_pix_shr),
        .stretch_en(geo_stretch_en),
        .ce_out(geo_ce_out),
        .rgb_out(geo_rgb_out),
        .hs_out(geo_hs_out),
        .vs_out(geo_vs_out),
        .hb_out(geo_hb_out),
        .vb_out(geo_vb_out),
        .shr_frame(geo_shr_frame)
    );

endmodule
