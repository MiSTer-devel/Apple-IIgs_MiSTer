//============================================================================
//  VGC -- Video Graphics Controller (Apple II modes + Super Hi-Res)
//
//  Copyright (c) Pierre Cornier
//  Copyright (c) Steven A. Wilson
//  Copyright (c) Alan Steremberg
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program. If not, see <https://www.gnu.org/licenses/>.
//============================================================================

/* verilator lint_off TIMESCALEMOD */
module vgc (
input CLK_28M,
input CLK_14M,
input clk_vid,
input ce_pix,
input[9:0] H,
input[8:0] V,
output reg scanline_irq,

output vbl_irq,
output reg [7:0] R,
output reg [7:0] G,
output reg [7:0] B,
output [22:0] video_addr,
input [7:0] video_data,
input [7:0] TEXTCOLOR, // 7:4 text color 3:0 background
input [3:0] BORDERCOLOR,
input HIRES_MODE,
input AN3,
input STORE80,
input ALTCHARSET,
input EIGHTYCOL,
input PAGE2,
input TEXTG,
input MIXG,
input SHRG,
input DHRG_MONO,
input MONOCOLOR,
input [2:0] LANGSEL,
input [2:0] monitor_type,
// SHR pixel byte on the real Mega II fetch schedule (floating-bus view)
output [7:0] shr_bus_byte,
// 1 when {R,G,B} is an active 640-window SHR pixel (for mid-line hybrid video_geom)
output reg pix_shr
);

// Counter values for the border boundaries

// NB: Top border range is non-monotonic due to the legacy counter reset.
// It spans counts 499 to 511, then 250 to 255.
// See comments in video_timing.v for more information.
localparam HTOTAL = 10'd911;      // count 911, 912 total pixel clocks
localparam V_SCAN_PRE = 9'd255;   // Line before buffer scan
localparam V_SCAN = 9'd256;       // Buffer line 0
localparam BBE = V_SCAN + 9'd192; // bottom border (IIe)
localparam BB = V_SCAN + 9'd200;  // bottom border (SHRG)
localparam BT = 9'd499;           // top border start

// Horizontal layout, derived from the Mega II horizontal counter (TN.IIGS.039).
// Active video = chars $58..$7F (40 columns). The Apple II active region is the
// Mega II active area itself (40 chars * 14 px = 560 px); SHRG widens it by 40 px
// each side (to 640 px), borrowing from the border. Single anchor: HACTIVE = the
// pixel where char $58 (active video) begins -- matches video_timing.v HACTIVE_PIX.
localparam HACTIVE = 10'd84;          // active display start (char $58)
localparam BLE = HACTIVE;             // IIe active start  (= 84)
localparam BRE = BLE + 10'd560;       // IIe active end    (= 644)
localparam BL  = BLE - 10'd40;        // SHRG active start (= 44)
localparam BR  = BL + 10'd640;        // SHRG active end   (= 684)

// Bit 17 tags SHR-layout fetches (active SHRG + HBL SCB/palette prefetch) so
// slowram port B always applies SHR linearization on SHR fetches even when
// NEWVIDEO[7] is still 0 during HBL before a late-HBL 0->1 raster split.
assign video_addr = (SHRG || (H >= 10'd750 && H < 10'd872 && shr_next_valid))
                    ? {5'd0, 1'b1, video_addr_shrg[16:0]}
                    : video_addr_ii;
// NEWVIDEO[6] controls CPU memory mapping for Double Hi-Res, but per the IIgs Hardware Reference,
// when NEWVIDEO[7]=1 (SHR mode), bit 6 is overridden and VGC always uses linear addressing.
// The video buffer is $E1/2000-$9CFF with SCBs at $9D00 and palettes at $9E00.

/* SHRG */
reg [22:0] video_addr_shrg;
reg [3:0] r_shrg[16];
reg [3:0] g_shrg[16];
reg [3:0] b_shrg[16];

// --- SHR floating-bus & HBL SCB/palette prefetch schedule ------------------
// The real VGC fetches the 160 pixel bytes during the 40 active Mega II
// chars (4 per 1MHz slot, H 84..644) and the NEXT line's SCB + 32 palette
// bytes in HBL (SCB + $C023 scanline IRQ ~8 Mega II cycles after H_M2_WRAP,
// 32 palette bytes across the 8 Mega II cycles H=758..869 with byte 4m+3
// lingering on the bus for FLOATBUS spot #7, and SCB|1 at H=870 for spot #8).
// During active display our BRAM read port alternates between the display
// walk (on h_counter==2'b10) and prefetching the next 1MHz slot's last group
// byte (4*c+3, on h_counter==2'b00), so ALL 40 columns (c=0..39) present the
// current scanline's byte on shr_bus_byte without a 160-byte line buffer.
reg [7:0]  shr_bus_byte_r;
reg [7:0]  shr_next_bus_byte;
reg [7:0]  shr_disp_byte;
reg [22:0] shr_disp_addr;
reg [22:0] shr_line_base;
reg [22:0] shr_pal_base;   // HBL palette base ($9E00 + SCB[3:0]*32)
reg [2:0]  shr_pal_slot;   // palette slot 0..7 (4 bytes each, 14 ticks/slot)
reg [3:0]  shr_pal_sub;    // sub-tick 0..13 within each 14-tick HBL palette slot
reg [5:0]  shr_rd_char;    // active Mega II char 0..39
reg [3:0]  shr_rd_sub;     // pixel within char 0..13
wire [5:0] shr_prefetch_char = (H < (BLE - 10'd1))  ? 6'd0 :
                               (shr_rd_char < 6'd39) ? (shr_rd_char + 6'd1) : 6'd39;
always @(posedge clk_vid) if (ce_pix) begin
    if (H == BLE-1) begin
        shr_rd_char    <= 6'd0;
        shr_rd_sub     <= 4'd0;
        shr_bus_byte_r <= shr_next_bus_byte;
    end else if (shr_rd_sub == 4'd13) begin
        shr_rd_sub     <= 4'd0;
        shr_rd_char    <= shr_rd_char + 6'd1;
        shr_bus_byte_r <= shr_next_bus_byte;
    end else
        shr_rd_sub <= shr_rd_sub + 4'd1;
end
assign shr_bus_byte = shr_bus_byte_r;
// ---------------------------------------------------------------------------


// debug with a fixed palette
/*
initial begin
r_shrg[0]=0;
g_shrg[0]=0;
b_shrg[0]=0;
r_shrg[1]=4'hd;
g_shrg[1]=4'h0;
b_shrg[1]=4'h3;
r_shrg[2]=4'h0;
g_shrg[2]=4'h0;
b_shrg[2]=4'h9;
r_shrg[3]=4'hd;
g_shrg[3]=4'h0;
b_shrg[3]=4'hd;
r_shrg[4]=4'h0;
g_shrg[4]=4'h7;
b_shrg[4]=4'h0;
r_shrg[5]=0;
g_shrg[5]=0;
b_shrg[5]=0;
r_shrg[6]=4'hd;
g_shrg[6]=4'h0;
b_shrg[6]=4'h3;
r_shrg[7]=4'h0;
g_shrg[7]=4'h0;
b_shrg[7]=4'h9;
r_shrg[8]=4'hd;
g_shrg[8]=4'h0;
b_shrg[8]=4'hd;
r_shrg[9]=4'hf;
g_shrg[9]=4'hf;
b_shrg[9]=4'hf;
r_shrg[10]=4'h5;
g_shrg[10]=4'h5;
b_shrg[10]=4'h5;
r_shrg[11]=0;
g_shrg[11]=0;
b_shrg[11]=0;
r_shrg[12]=4'hd;
g_shrg[12]=4'h0;
b_shrg[12]=4'h3;
r_shrg[13]=4'h0;
g_shrg[13]=4'h0;
b_shrg[13]=4'h9;
r_shrg[14]=4'hd;
g_shrg[14]=4'h0;
b_shrg[14]=4'hd;
r_shrg[15]=4'h7;
g_shrg[15]=4'h7;
b_shrg[15]=4'h0;
end
*/

reg [3:0] shrg_r_pix;
reg [3:0] shrg_g_pix;
reg [3:0] shrg_b_pix;

// First pixel combinational computation - bypasses pipeline latency for H=32
// At H=32, video_data has first pixel byte, compute color combinationally
// 320 mode: high nibble is the first pixel. In fill mode a zero first pixel
// repeats the line's seeded fill colour (last_pixel, set at H==BL-1).
wire [3:0] first_pix_idx_320 = (scb[5] && video_data[7:4] == 4'd0) ? last_pixel : video_data[7:4];
wire [3:0] first_pix_idx_640 = {2'b10, video_data[7:6]};  // 640 mode: bits 7:6, palette colors 8-11
wire [3:0] first_pix_r = scb[7] ? r_shrg[first_pix_idx_640] : r_shrg[first_pix_idx_320];
wire [3:0] first_pix_g = scb[7] ? g_shrg[first_pix_idx_640] : g_shrg[first_pix_idx_320];
wire [3:0] first_pix_b = scb[7] ? b_shrg[first_pix_idx_640] : b_shrg[first_pix_idx_320];

// one cycle before the end of the left border, pull down the scp
reg [7:0] scb;
reg [1:0] h_counter;
reg [3:0] last_pixel;

// Valid V range for prefetching the NEXT SHR scanline (0..199 -> V = 255..454).
// At V == 455 (last SHR scanline 199), V+1 is bottom border (not scanline 200),
// so $9DC8 must NOT be fetched or checked for a spurious 201st scanline IRQ.
wire shr_next_valid = (V >= V_SCAN_PRE) && (V < (BB - 9'd1));
reg        shrg_prev;
reg        shrg_fall_d1;
reg  [2:0] shrg_fall_hold;
reg        line_started_shr;
reg        shr_mid_split;
reg  [9:0] shr_h0    = BL;
reg  [9:0] shr_end_h = BR;
wire       shrg_mid_rise = SHRG && !shrg_prev && !line_started_shr && !shr_mid_split &&
                           (H >= BLE) && (H < BRE) && (V >= V_SCAN) && (V < BB);
wire       shrg_mid_fall = !SHRG && shrg_prev && (H >= BLE) && (H < BRE) && (V >= V_SCAN) && (V < BB);
wire [9:0] mid_shr_p_raw = {chram_x, 4'b0000} + {6'd0, m2_sub} + ((m2_sub >= 4'd7) ? 10'd1 : 10'd0);
// Compensate for the 4-dot slow_d display delay so SHR picks up at the exact displayed beam column
wire [9:0] mid_shr_p     = (mid_shr_p_raw >= 10'd4) ? (mid_shr_p_raw - 10'd4) : 10'd0;
wire [7:0] mid_shr_boff  = mid_shr_p[9:2];
wire [9:0] mid_shr_rem   = 10'd640 - {mid_shr_boff, 2'b00};
wire       shrg_eff      = SHRG || (shrg_fall_hold != 3'd0);
wire [7:0] shr_byte = (h_counter == 2'b00 || H == (shr_h0 + 10'd1)) ? video_data : shr_disp_byte;
always @(posedge clk_vid) if(ce_pix)
begin
	shrg_prev    <= SHRG;
	shrg_fall_d1 <= shrg_mid_fall;
	if (H == 10'd0 || shrg_mid_rise)
		shrg_fall_hold <= 3'd0;
	else if (shrg_mid_fall)
		shrg_fall_hold <= 3'd6;
	else if (shrg_fall_hold != 3'd0)
		shrg_fall_hold <= shrg_fall_hold - 3'd1;
	if (H == 10'd0 || H == 10'd754)
		scanline_irq <= 1'b0;
	if (H == 10'd0) begin
		shr_mid_split <= 1'b0;
		shr_h0        <= BL;
		shr_end_h     <= BR;
	end

	if (H==(BL-1)) begin
	   line_started_shr <= SHRG;
	   shr_mid_split    <= 1'b0;
	   shr_h0           <= BL;
	   shr_end_h        <= BR;
	   // Fill mode starts each line with a colour chosen by SCB[4:0] (MAME's
	   // fillmode_init, from John Brooks' hardware tests: index 2 when
	   // SCB[4:0] is 0, else SCB[3:0]). Without this, a line whose first pixels are 0
	   // inherited the previous line's last colour (#7 Delta Demo brown band).
	   last_pixel <= (scb[4:0] == 5'd0) ? 4'd2 : scb[3:0];
	   // Setup pixel data address: $2000 + (scanline * 160 bytes/line)
	   shr_line_base <= 23'h12000 + ({15'd0, V[7:0]} * 23'd160);
	   shr_disp_addr <= 23'h12000 + ({15'd0, V[7:0]} * 23'd160);
	   video_addr_shrg <= 23'h12000 + ({15'd0, V[7:0]} * 23'd160);
	   h_counter<=0;
	end else if (shrg_mid_rise) begin
	   shr_mid_split   <= 1'b1;
	   shr_h0          <= H + 10'd1;
	   shr_end_h       <= H + 10'd1 + mid_shr_rem;
	   last_pixel      <= (scb[4:0] == 5'd0) ? 4'd2 : scb[3:0];
	   shr_disp_addr   <= shr_line_base + {15'd0, mid_shr_boff};
	   video_addr_shrg <= shr_line_base + {15'd0, mid_shr_boff};
	   h_counter       <= 2'd0;
	end else if (H >= shr_h0 && H < shr_end_h) begin
		h_counter<=h_counter+1'b1;
		if (H == (shr_h0 + 10'd1) || (h_counter == 2'b00 && H >= (shr_h0 + 10'd4)))
			shr_disp_byte <= video_data;
		if (h_counter == 2'b00 && H >= (shr_h0 + 10'd4)) begin
			video_addr_shrg <= shr_line_base + {15'd0, shr_prefetch_char, 2'b11};
		end else if (h_counter == 2'd2) begin
			if (H >= (shr_h0 + 10'd6))
				shr_next_bus_byte <= video_data;
			if (H < (shr_end_h - 10'd4)) begin
				shr_disp_addr <= shr_disp_addr + 1'b1;
				video_addr_shrg <= shr_disp_addr + 1'b1;
			end
		end
		if (H >= (shr_h0 + 10'd1)) begin
		if (scb[7]) begin
			case(h_counter)
				'b00: 
				begin
					shrg_r_pix <= r_shrg[ {2'b10,shr_byte[7:6]}];
					shrg_g_pix <= g_shrg[ {2'b10,shr_byte[7:6]}];
					shrg_b_pix <= b_shrg[ {2'b10,shr_byte[7:6]}];
				end
				'b01:
				begin
					shrg_r_pix <= r_shrg[ {2'b11,shr_byte[5:4]}];
					shrg_g_pix <= g_shrg[ {2'b11,shr_byte[5:4]}];
					shrg_b_pix <= b_shrg[ {2'b11,shr_byte[5:4]}];
				end
				'b10:
				begin
					shrg_r_pix <= r_shrg[ {2'b00,shr_byte[3:2]}];
					shrg_g_pix <= g_shrg[ {2'b00,shr_byte[3:2]}];
					shrg_b_pix <= b_shrg[ {2'b00,shr_byte[3:2]}];
				end
				'b11:
				begin
					shrg_r_pix <= r_shrg[ {2'b01,shr_byte[1:0]}];
					shrg_g_pix <= g_shrg[ {2'b01,shr_byte[1:0]}];
					shrg_b_pix <= b_shrg[ {2'b01,shr_byte[1:0]}];
				end
			endcase
		end else begin
			case(h_counter)
				'b00: 
				begin
					if (shr_byte[7:4]==4'b0 && scb[5]) begin
						shrg_r_pix <= r_shrg[ last_pixel ];
						shrg_g_pix <= g_shrg[ last_pixel ];
						shrg_b_pix <= b_shrg[ last_pixel ];
					end else begin
						last_pixel<=shr_byte[7:4];
						shrg_r_pix <= r_shrg[  shr_byte[7:4]];
						shrg_g_pix <= g_shrg[  shr_byte[7:4]];
						shrg_b_pix <= b_shrg[  shr_byte[7:4]];
					end
				end
				'b10:
				begin
					if (shr_byte[3:0]==4'b0 && scb[5]) begin
						shrg_r_pix <= r_shrg[ last_pixel ];
						shrg_g_pix <= g_shrg[ last_pixel ];
						shrg_b_pix <= b_shrg[ last_pixel ];
					end else begin
						last_pixel<=shr_byte[3:0];
						shrg_r_pix <= r_shrg[  shr_byte[3:0]];
						shrg_g_pix <= g_shrg[  shr_byte[3:0]];
						shrg_b_pix <= b_shrg[  shr_byte[3:0]];
					end
				end
			endcase
		end
		end
		// The first 320-mode pixel bypasses this pipeline (first_pix at
		// H==shr_h0+1), so it has to update the fill colour here.
		if (H == (shr_h0+10'd1) && !scb[7] && !(scb[5] && video_data[7:4] == 4'd0))
			last_pixel <= video_data[7:4];

	end else if (H == 10'd750 && shr_next_valid) begin
		// True hardware HBL SCB prefetch (~8 Mega II cycles after H_M2_WRAP = 643)
		video_addr_shrg <= 23'h19D00 + {14'b0, (V[7:0]+8'd1)};
	end else if (H == 10'd752 && shr_next_valid) begin
		scb <= video_data;
		if (SHRG && video_data[6])
			scanline_irq <= 1'b1;
		shr_pal_base <= 23'h19E00 + {14'b0, video_data[3:0], 5'b00000};
		shr_pal_slot <= 3'd0;
		shr_pal_sub  <= 4'd0;
	end else if (H >= 10'd758 && H < 10'd870 && shr_next_valid) begin
		// Fetch all 32 palette bytes across the 8 Mega II HBL slots (4 bytes per
		// 14-tick slot) and leave byte 4m+3 on video_addr_shrg during ticks 3..13
		// so FLOATBUS capture cols 9..16 sample the exact hardware latch byte.
		case (shr_pal_sub)
			4'd0: video_addr_shrg <= shr_pal_base + {18'b0, shr_pal_slot, 2'd0};
			4'd1: video_addr_shrg <= shr_pal_base + {18'b0, shr_pal_slot, 2'd1};
			4'd2: begin
				video_addr_shrg <= shr_pal_base + {18'b0, shr_pal_slot, 2'd2};
				g_shrg[{shr_pal_slot, 1'b0}] <= video_data[7:4];
				b_shrg[{shr_pal_slot, 1'b0}] <= video_data[3:0];
			end
			4'd3: begin
				video_addr_shrg <= shr_pal_base + {18'b0, shr_pal_slot, 2'd3};
				r_shrg[{shr_pal_slot, 1'b0}] <= video_data[3:0];
			end
			4'd4: begin
				g_shrg[{shr_pal_slot, 1'b1}] <= video_data[7:4];
				b_shrg[{shr_pal_slot, 1'b1}] <= video_data[3:0];
			end
			4'd5: begin
				r_shrg[{shr_pal_slot, 1'b1}] <= video_data[3:0];
			end
			default: ;
		endcase
		if (shr_pal_sub == 4'd13) begin
			shr_pal_sub  <= 4'd0;
			shr_pal_slot <= shr_pal_slot + 3'd1;
		end else begin
			shr_pal_sub  <= shr_pal_sub + 4'd1;
		end
	end else if (H == 10'd870 && SHRG && shr_next_valid) begin
		// SCB even/odd pair for the NEXT row; the odd byte is what the CPU
		// samples at FLOATBUS capture col 17 (~H=886)
		video_addr_shrg <= 23'h19D00 + {14'b0, (V[7:0]+8'd1) | 8'd1};
	end

	// Clear SHRG pixel registers during left border to ensure clean start
	// Also clear at right border for completeness
	if (SHRG && (H < shr_h0 || H >= shr_end_h)) begin
		shrg_r_pix <= 4'b0;
		shrg_g_pix <= 4'b0;
		shrg_b_pix <= 4'b0;
	end

end





/* APPLE IIe */

// Mega II hardware text flash counter: toggles every 16 VBL frames (~1.87 Hz NTSC / ~1.56 Hz PAL)
reg [4:0] flash_vbl_cnt = 5'd0;
always @(posedge clk_vid) if (ce_pix && vbl_irq) flash_vbl_cnt <= flash_vbl_cnt + 5'd1;
wire flash_state = flash_vbl_cnt[4];

// Apple IIgs VGC 16-color RGB ROM palette (unified across Border, Text, Lo-Res, HGR & DHGR)
reg [11:0] palette_rgb_r[0:15] = '{
    12'h000, // 0   Black
    12'hd03, // 1   Deep Red
    12'h009, // 2   Dark Blue
    12'hd2d, // 3   Purple
    12'h072, // 4   Dark Green
    12'h555, // 5   Dark Gray
    12'h22f, // 6   Medium Blue
    12'h6af, // 7   Light Blue
    12'h850, // 8   Brown
    12'hf60, // 9   Orange
    12'haaa, // 10  Light Gray
    12'hf98, // 11  Pink
    12'h1d0, // 12  Light Green
    12'hff0, // 13  Yellow
    12'h4f9, // 14  Aquamarine
    12'hfff  // 15  White
};

// Live border color ($C034[3:0]): unlatched so mid-scanline raster splits and
// overscan border plasmas update on the exact pixel clock, matching real VGC.
wire [11:0] BORGB = palette_rgb_r[BORDERCOLOR];
wire [11:0] TRGB = palette_rgb_r[TEXTCOLOR[7:4]];
wire [11:0] BRGB = palette_rgb_r[TEXTCOLOR[3:0]];
// Authentic Apple II NTSC Color Artifacting Algorithm  
// Based on apple2hack reference implementation
// Uses 6-pixel shift register and color basis vectors

// Apple II color basis vectors (RGB values from reference)
reg [7:0] basis_r[0:3];
reg [7:0] basis_g[0:3]; 
reg [7:0] basis_b[0:3];

// Initialize color basis vectors for Apple II NTSC colors
initial begin
    basis_r[0] = 8'h88; basis_g[0] = 8'h22; basis_b[0] = 8'h2C; // Color 0
    basis_r[1] = 8'h38; basis_g[1] = 8'h24; basis_b[1] = 8'hA0; // Color 1  
    basis_r[2] = 8'h07; basis_g[2] = 8'h67; basis_b[2] = 8'h2C; // Color 2
    basis_r[3] = 8'h38; basis_g[3] = 8'h52; basis_b[3] = 8'h07; // Color 3
end

// --- Double hi-res 16-color decode (AppleColor RGB card behavior) ----------
// Ported from gssquared displaypp (VideoScanGenerator_RGB + HiresColorTable):
// an 11-bit sliding window over the 560-bit DHR pixel stream (oldest bit at
// [10], matching the reference's shiftreg<<1) indexes a 2048x16 LUT that
// yields four 4-bit colors per 4 pixels consumed (MSB nibble = leftmost).
// A group lookup latches every 4th pixel; the decoded image therefore trails
// the bit stream by 6 pixels and the dhires-color display window is shifted
// to match. NEWVIDEO[5] (DHRG_MONO) = 1 keeps the raw 1bpp mono rendering.
reg [15:0] dhr_lut [0:2047];
`include "dhr_lut.vh"

// GSHGR 16-color palette (4 bits/channel), index 0 = white .. 15 = black
function automatic [11:0] dhr_pal(input [3:0] c);
    case (c)
        4'h0: dhr_pal = 12'hFFF; // white
        4'h1: dhr_pal = 12'hFF0; // yellow
        4'h2: dhr_pal = 12'hF60; // orange
        4'h3: dhr_pal = 12'hD03; // deep red
        4'h4: dhr_pal = 12'hF98; // pink
        4'h5: dhr_pal = 12'hD2D; // purple
        4'h6: dhr_pal = 12'h009; // dark blue
        4'h7: dhr_pal = 12'h6AF; // light blue
        4'h8: dhr_pal = 12'h1D0; // green
        4'h9: dhr_pal = 12'h072; // dark green
        4'hA: dhr_pal = 12'h850; // brown
        4'hB: dhr_pal = 12'h4F9; // aquamarine
        4'hC: dhr_pal = 12'hAAA; // light gray
        4'hD: dhr_pal = 12'h22F; // medium blue
        4'hE: dhr_pal = 12'h555; // dark gray
        4'hF: dhr_pal = 12'h000; // black
    endcase
endfunction

// Group latch phase: the reference preloads 3-phase_offset bits (DHR
// phase_offset=1 -> 2), making lookups land on stream index 4k+5 -- but our
// graphics_pixel is registered (one tick behind graphics_pix_shift[0]), so
// the matching H phase is one later, wrapping to H[1:0] == 0. Verified
// against the real Prince of Persia title screen (phase sweep: 1,2,3 all
// produce rotated hues; 0 matches orange dome / dark blue tapestry / red
// borders exactly).
localparam [1:0] DHR_PHASE = 2'b00;
localparam [1:0] HGR_PHASE = 2'b10;

reg [10:0] dhr_win;
reg [15:0] dhr_hold;
reg [1:0]  dhr_nib;
wire hires40_mode;
wire [1:0] rgb_lut_phase = hires40_mode ? HGR_PHASE : DHR_PHASE;
wire [9:0] rgb_lut_hmin  = hires40_mode ? (BLE + 10'd6) : (BLE + 10'd4);
always @(posedge clk_vid) if (ce_pix) begin
    // Start one tick early so the window also holds head-start bit 0 (BLE-2).
    if (H < BLE - 10'd1 || H >= BRE + 10'd8) begin
        dhr_win  <= 11'd0;
        dhr_nib  <= 2'd0;
    end else begin
        dhr_win <= {dhr_win[9:0], graphics_pixel};
        // First group latch at BLE+4 (DHR, po=5) or BLE+6 (HIRES40, po=4),
        // valid when each mode's window opens one tick later.
        if (H[1:0] == rgb_lut_phase && H >= rgb_lut_hmin) begin
            dhr_hold <= dhr_lut[{dhr_win[9:0], graphics_pixel}];
            dhr_nib  <= 2'd0;
        end else
            dhr_nib  <= dhr_nib + 2'd1;
    end
end
wire [3:0]  dhr_color = (dhr_nib == 2'd0) ? dhr_hold[15:12] :
                        (dhr_nib == 2'd1) ? dhr_hold[11:8]  :
                        (dhr_nib == 2'd2) ? dhr_hold[7:4]   : dhr_hold[3:0];
wire [11:0] dhr_rgb   = dhr_pal(dhr_color);

// Where each graphics stream lands. Dhires: with the head-start (init emits
// bits 0/1 at BLE-2/BLE-1, pre-shifted preload from bit 2), mono stream bit j
// displays at H = BLE-1+j. The color decode consumes the same corrected stream
// with its 6px LUT latency next to it, so color dhires and hires (dhr_lut /
// apple2_shift_reg) put pixel j at BLE+5+j. Lores goes through lores_rgb_d and
// lands with the text, at BLE+1+j. The output stage lines them all up at
// BLE+5 (see iie_rgb).
// ---------------------------------------------------------------------------

// Effective monochrome display mode:
//   monitor_type == 0: Color RGB (Std) -- $C021 MONOCOLOR only affects composite on real IIgs
//   monitor_type == 1: Composite ($C021) -- $C021[7]=1 disables chroma & HIRES40 artifacting
//   monitor_type >= 2: Monochrome White (2), Green P31 (3), Amber P3 (4)
wire eff_mono = (monitor_type == 3'd1) ? MONOCOLOR : (monitor_type >= 3'd2);

// Apple II color generation logic (HIRES40 & Composite DHIRES are rendered via 24-bit hgr_rgb24 below)
reg [7:0] apple2_r, apple2_g, apple2_b;
always @(*) begin
    apple2_r = 8'h00;
    apple2_g = 8'h00;
    apple2_b = 8'h00;
    if (hires_mode && dhires_mode) begin
        if (DHRG_MONO || eff_mono) begin
            apple2_r = graphics_pixel ? 8'hff : 8'h00;
            apple2_g = graphics_pixel ? 8'hff : 8'h00;
            apple2_b = graphics_pixel ? 8'hff : 8'h00;
        end else begin
            // Color double-hi-res (Color RGB mode): AppleColor RGB 16-color decode.
            apple2_r = {dhr_rgb[11:8], dhr_rgb[11:8]};
            apple2_g = {dhr_rgb[7:4],  dhr_rgb[7:4]};
            apple2_b = {dhr_rgb[3:0],  dhr_rgb[3:0]};
        end
    end
end

// Graphics RGB calculation - different for lores vs hires
// Lores colour is valid one tick before text bit 0 (graphics_color loads at
// the byte reload, text_shift_reg a tick later), so delay it one pixel to
// register lores with text. Without the delay it sat 1px left of the text.
reg [11:0] lores_rgb_d;
reg [3:0]  lores_col_d;
always @(posedge clk_vid) if (ce_pix) begin
	lores_rgb_d <= palette_rgb_r[graphics_color];
	lores_col_d <= graphics_color;
end
wire [11:0] graphics_rgb = lores_mode ? lores_rgb_d : 
                                       {apple2_r[7:4], apple2_g[7:4], apple2_b[7:4]};

// ce(ce_pix): gate the char-ROM read to the pixel-clock enable so it samples
// chrom_addr once per pipeline step, aligned with the ce_pix-gated text logic.
// With ce(1'b1) the ROM reads every clk_vid (2x ce_pix); on silicon the extra
// intermediate read latches a transitional address, so consecutive 80-col
// characters load the SAME glyph (aux char doubled, main dropped) -- garbled
// text on FPGA that the sim can't reproduce (SignalTap-confirmed 2026-07-06).
rom #(.memfile("chr.mem"),.AW(12)) charrom(
  .clock(clk_vid),
  .address(chrom_addr),
  .q(chrom_data_out),
  .ce(ce_pix)
);

wire [7:0] chrom_data_out;
// KEGS font data: 1 = foreground pixel, 0 = background pixel
// No inversion needed for KEGS-based chr.mem
wire [7:0] chrom_data_inv = chrom_data_out;
wire [11:0] chram_addr;
wire [11:0] chrom_addr;

// Text mode shift register for FPGA-compatible timing
// The character ROM has 1-cycle latency, so we need to pre-fetch and buffer
// Load the ROM data into a shift register, then shift out pixels
reg [6:0] text_shift_reg;

//
// 40 and 80 column video modes
//
//wire [2:0] chpos_y = V[2:0];
reg [5:0] chram_x;
// Anticipated column index for the dhires video address, 2 cycles ahead of chram_x
// (see aux_bank_early). chram_x increments at xpos==4 (a16==0), one cycle too late for
// the next column's aux-byte reload; chram_x_early increments at the aux_bank_early
// column boundary so the address (column + bank) is settled before each reload.
reg [5:0] chram_x_early;
//wire [12:0] chram_y = BASEADDR;


//  in EIGHTCOL mode we need each pixel, in 40 we pixel double
// Apple II character ROM: 7 pixels wide (bits 0-6), bit 7 unused for text
// In 80-column mode: xpos 0-6 maps directly to character bits 0-6
// In 40-column mode: xpos 0-13 maps to character bits 0-6 (pixel doubled)
// Text pixel output from shift register (FPGA-compatible with sync ROM)
wire textpixel = text_shift_reg[0];

    // Regular Hires - Apple II hi-res: 7 pixels per byte (bits 0-6), bit 7 is color/palette
    // Emit 7 pixel bits LSB-first and replicate the last pixel into the pad bit.
    // This prevents a black seam if an extra shift occurs before the next reload.
    function automatic bit [7:0] expandHires40([7:0] vd);
        reg [7:0] vs;
        vs = {vd[6], vd[6:0]};  // replicate last pixel instead of zero padding
        return vs;
    endfunction

    // Double Hires
    function automatic bit [6:0] expandHires80([7:0] vd);
        reg [6:0] vs;
        vs = vd[6:0];
        return vs;
    endfunction

    // Regular Text
    function automatic bit [6:0] expandText40([7:0] vd);
        reg [6:0] vs;
        vs = vd[6:0];
        return vs;
    endfunction

    // Regular Lores
    function automatic bit [6:0] expandLores40([7:0] vd, bit seg);
        reg [6:0] vs;
        case (seg)
            1'b0: vs = {
                vd[3],vd[2],vd[1],vd[0],
                vd[3],vd[2],vd[1]
            };
            1'b1: vs = {
                vd[7],vd[6],vd[5],vd[4],
                vd[7],vd[6],vd[5]
            };
        endcase
        return vs;
    endfunction


        // Double Lores: Aux-bank 4-bit nibbles are phase-rotated left by 1 bit
        // ({nib[2:0], nib[3]}) relative to Main-bank nibbles per Sather Ch. 8.
    function automatic bit [3:0] loresNibble(input [7:0] vd, input bit seg, input bit rot_aux);
        reg [3:0] raw;
        raw = seg ? vd[7:4] : vd[3:0];
        return rot_aux ? {raw[2:0], raw[3]} : raw;
    endfunction

    function automatic bit [6:0] expandLores80([7:0] vd, bit seg);
        reg [6:0] vs;
        case (seg)
            1'b0: vs = {
                vd[3],vd[2],vd[1],vd[0],
                vd[3],vd[2],vd[1]
            };
            1'b1: vs = {
                vd[7],vd[6],vd[5],vd[4],
                vd[7],vd[6],vd[5]
            };
        endcase
        return vs;
    endfunction

    // Mega II character-clocked Apple II soft-switch latches:
    // Address/reload phase (c_*) updates continuously in blank/border and on the
    // 1 MHz Mega II column advance (m2_sub == 11); display phase (d_*) updates on
    // the exact character display boundary (m2_sub == 0 -> H = BLE+1+14*col) so
    // mid-scanline $C050-$C057 / $C05E-$C05F / $C00C-$C00F writes never tear a cell.
    reg c_HIRES_MODE, c_AN3, c_STORE80, c_ALTCHARSET, c_EIGHTYCOL, c_PAGE2, c_TEXTG, c_MIXG;
    reg d_HIRES_MODE, d_AN3, d_EIGHTYCOL, d_TEXTG, d_MIXG;

    // Memory address generation, per Sather
    function automatic bit [15:0] lineaddr([9:0] y);
        reg [15:0] a;
        a[2:0] = 3'b0;
        a[6:3] = ({ 1'b1, y[6], 1'b1, 1'b1}) +
                 ({ y[7], 1'b1, y[7], 1'b1}) +
                 ({ 3'b000,           y[6]});
        a[9:7] = y[5:3];
        a[14:10] = (c_HIRES_MODE & GR_c) == 1'b0 ?
            {2'b00, 1'b0, c_PAGE2 &  ~c_STORE80, ~(c_PAGE2 &  ~c_STORE80)} :
            {c_PAGE2 &  ~c_STORE80, ~(c_PAGE2 &  ~c_STORE80), y[2:0]};
        a[15] = 1'b0;
        return a;
    endfunction

    localparam [2:0] TEXT40_LINE = 0;
    localparam [2:0] TEXT80_LINE = 1;
    localparam [2:0] LORES40_LINE = 4;
    localparam [2:0] LORES80_LINE = 5;
    localparam [2:0] HIRES40_LINE = 6;
    localparam [2:0] HIRES80_LINE = 7;


        // Line type detection for Apple II video modes
// AN3 controls whether EIGHTYCOL selects double-width modes:
// - AN3=1: Standard Apple II modes (40-column), EIGHTYCOL ignored for graphics
// - AN3=0: IIgs double modes (80-column) when EIGHTYCOL=1
// For text modes, EIGHTYCOL always controls 40/80 column selection
wire [2:0] line_type_c = (!GR_c & !c_EIGHTYCOL) ? TEXT40_LINE :
        (!GR_c & c_EIGHTYCOL) ? TEXT80_LINE :
        (GR_c & !c_HIRES_MODE & (c_AN3 | !c_EIGHTYCOL)) ? LORES40_LINE :
        (GR_c & !c_HIRES_MODE & !c_AN3 & c_EIGHTYCOL) ? LORES80_LINE :
        (GR_c & c_HIRES_MODE & (c_AN3 | !c_EIGHTYCOL)) ? HIRES40_LINE :
        (GR_c & c_HIRES_MODE & !c_AN3 & c_EIGHTYCOL) ? HIRES80_LINE :
        TEXT40_LINE;
wire [2:0] line_type_w = (!GR & !d_EIGHTYCOL) ? TEXT40_LINE :
        (!GR & d_EIGHTYCOL) ? TEXT80_LINE :
        (GR & !d_HIRES_MODE & (d_AN3 | !d_EIGHTYCOL)) ? LORES40_LINE :  // Standard Apple II lores (AN3=1 OR EIGHTYCOL=0)
        (GR & !d_HIRES_MODE & !d_AN3 & d_EIGHTYCOL) ? LORES80_LINE :    // IIgs double lores (AN3=0 AND EIGHTYCOL=1)
        (GR & d_HIRES_MODE & (d_AN3 | !d_EIGHTYCOL)) ? HIRES40_LINE :   // Standard Apple II hires (AN3=1 OR EIGHTYCOL=0)
        (GR & d_HIRES_MODE & !d_AN3 & d_EIGHTYCOL) ? HIRES80_LINE :     // IIgs double hires (AN3=0 AND EIGHTYCOL=1)
        TEXT40_LINE;

// True when THIS line uses 80-column (1:1, no pixel-doubling) pixel timing:
// text80, lores80, and dhires. Standard hi-res/lores with EIGHTYCOL set but
// AN3=1 is a 40-column line and must NOT use the 80-column pixel cadence --
// the pixel pipeline keys off this, not the raw EIGHTYCOL bit, so that
// HIRES40+EIGHTYCOL=1 (e.g. the diagnostic keyboard test, 8bit-Slicks) keeps
// correct pixel doubling and hi-res color artifacting.
wire line_is_80_c = (line_type_c == TEXT80_LINE) | (line_type_c == LORES80_LINE) |
                    (line_type_c == HIRES80_LINE);
wire line_is_80 = (line_type_w == TEXT80_LINE) | (line_type_w == LORES80_LINE) |
                  (line_type_w == HIRES80_LINE);

//
// Apple II Graphics Mode Support - Pixel Buffer System
//

// Pixel buffer system (inspired by apple_video.sv but adapted for vgc.v memory timing)
reg [7:0] graphics_pix_shift;    // Shifts out one pixel per clock
reg [3:0] graphics_color;        // Current pixel color
reg graphics_pixel;              // Current pixel value
reg buffer_needs_reload;         // Flag to reload buffer when chram_x increments

// Color artifacting for hires mode (simplified version of apple2hack logic)

// Current mode detection using existing line_type_w (and reload-phase line_type_c)
wire lores80_mode_c = (line_type_c == LORES80_LINE);
wire lores_mode_c   = (line_type_c == LORES40_LINE) | lores80_mode_c;
wire hires40_mode_c = (line_type_c == HIRES40_LINE);
wire hires_mode_c   = hires40_mode_c | (line_type_c == HIRES80_LINE);
wire graphics_mode_c = lores_mode_c | hires_mode_c;
wire lores80_mode = (line_type_w == LORES80_LINE);
wire lores_mode = (line_type_w == LORES40_LINE) | lores80_mode;
assign hires40_mode = (line_type_w == HIRES40_LINE);
wire hires_mode = hires40_mode | (line_type_w == HIRES80_LINE);
wire graphics_mode = lores_mode | hires_mode;

// HIRES40 14M half-pixel delay shifter (Sather Ch. 8 Fig. 8.11):
// Each 7-bit Hi-Res byte expands to 14 14M subpixels; when bit 7 is set (and
// AN3=1; clearing AN3 without 80COL disables bit 7 to emulate a Rev. 0 Apple ][),
// the stream is delayed by 1 14M tick (70 ns), shifting in the previous byte's
// unshifted bit 6 (0 at left border, clamped to 0 at right border col 40).
reg  [13:0] hgr_shift14;
reg         hgr_prev_sub;
wire [13:0] hgr_raw14  = {video_data[6], video_data[6], video_data[5], video_data[5],
                          video_data[4], video_data[4], video_data[3], video_data[3],
                          video_data[2], video_data[2], video_data[1], video_data[1],
                          video_data[0], video_data[0]};
wire        hgr_dly    = c_AN3 & video_data[7];
wire [13:0] hgr_init14 = hgr_dly ? {hgr_raw14[12:0], 1'b0}         : hgr_raw14;
wire [13:0] hgr_load14 = hgr_dly ? {hgr_raw14[12:0], hgr_prev_sub} : hgr_raw14;

// Current graphics pixel output (combinational for immediate display, no pipeline delay)
// During buffer reload, output the first pixel of the new byte directly
// For lores mode, bit 0 of expanded data is the high nibble bit 0 (upper half) or low nibble bit 0 (lower half)
// For hires mode, bit 0 of video_data is first pixel (LSB-first)
// Note: expandLores40 returns {nibble[3],nibble[2],nibble[1],nibble[0],nibble[3],nibble[2],nibble[1]}
// so bit 0 is nibble[1], but we just need any valid pixel - use nibble bit directly

//
// Text Mode chars are 7 bits wide, not 8
//

// LDPS_N equivalent for memory loading control (inspired by Apple IIe timing)
// This signal controls when to load new character/graphics data
wire ldps_load;
//wire text80_mode = (!GR & EIGHTYCOL);
// ldps_load triggers buffer reload. For 40-col mode, we need 2+ cycles between
// chram_x increment and reload for memory latency:
// - xpos=10: ldps_load triggers buffer_needs_reload
// - xpos=11: chram_x increments (address changes, registered)
// - xpos=12: video_addr_ii updates (combinational from new chram_x)
// - xpos=13: video_data valid (after memory latency)
// - xpos=0 (next char): reload from valid video_data
// So ldps_load at xpos=10 gives us reload at xpos=11, which is still too early.
// We need reload to happen AFTER video_data is valid at xpos=13.
// Solution: change ldps_load to xpos=12 so reload happens at xpos=13 when data is ready.
wire [3:0] ii_reload_xpos = lores80_mode_c ? 4'd5 : (line_is_80_c ? 4'd3 : 4'd12);
assign ldps_load = ((H >= (BLE-4) && H < BLE) || (H >= BLE && (xpos == ii_reload_xpos)));

reg  [3:0] m2_sub;
wire       eff_is_80 = line_is_80_c;
wire [3:0] xpos      = (eff_is_80 && (m2_sub >= 4'd7)) ? (m2_sub - 4'd7) : m2_sub;
reg [16:0] aux;
// Double-hi-res anticipated aux/main bank select for the video address. video_data
// has a 1-cycle BRAM latency and the per-byte reload reads it ~1 cycle after the
// aux[16] bank toggle (xpos==4), so the reload latches the stale aux byte into the
// main slot -> the byte (mouse cursor / first character) displays twice. aux_bank_early
// toggles 2 cycles sooner (xpos==2) and drives the dhires address only, so the main
// byte is addressed early enough to settle before its reload. aux[16] still drives the
// chram_x increment cadence unchanged.
reg aux_bank_early;
// ---- IIe output alignment (#4): see the "Mode-dependent output" comment below.
// iie_slow is text / lores / IIe border on the text window [BLE+1, BRE]; it and
// the mono dhires stream are delayed so they land with hires at BLE+5. The
// taps step on ce_pix: after a step, slow_d[n] is the pixel n+1 steps back,
// so slow_d[3] is 4 pixels and mono_d[5] 6 pixels behind the live pixel.
wire        iie_v      = (V >= V_SCAN) && (V < BBE);
wire        iie_txtwin = iie_v && (H >= BLE + 10'd1) && (H < BRE + 10'd1);
wire        iie_gfxwin = iie_v && (H >= BLE + 10'd5) && (H <= BRE + 10'd4);
wire        iie_fast   = GR && dhires_mode && !(DHRG_MONO || eff_mono); // color dhires
wire        iie_mono   = GR && dhires_mode && (DHRG_MONO || eff_mono);
wire [11:0] iie_slow   = !iie_txtwin ? BORGB :
                         GR          ? graphics_rgb :
                         textpixel   ? TRGB : BRGB;

// Unified 14.318 MHz Composite NTSC pipeline & HIRES40/DHIRES 24-bit path:
// - HIRES40 and DHIRES (1-bit 14.318 MHz dot streams) demodulate through the
//   4-phase NTSC subcarrier basis vectors.
// - BORDER, TEXT40/80, and LORES40/80 map through the exact 16-color NTSC
//   palette (sum of active basis phases, matching HIRES40/DHIRES bit-for-bit on
//   solid colors) with full-bandwidth per-pixel Luma Y and a 3-tap [1,2,1]/4
//   horizontal Chroma low-pass so 1-dot 80-col and 2-dot 40-col vertical text
//   stems stay 100% sharp on colored backgrounds ($C022 = $F6 White-on-Blue).
function automatic [23:0] ntsc_pal24(input [3:0] c);
	case (c)
		4'h0: ntsc_pal24 = 24'h000000; // Black
		4'h1: ntsc_pal24 = 24'h88222C; // Magenta
		4'h2: ntsc_pal24 = 24'h3824A0; // Dark Blue
		4'h3: ntsc_pal24 = 24'hC046CC; // Purple
		4'h4: ntsc_pal24 = 24'h07672C; // Dark Green
		4'h5: ntsc_pal24 = 24'h8F8958; // Gray 1
		4'h6: ntsc_pal24 = 24'h3F8BCC; // Medium Blue
		4'h7: ntsc_pal24 = 24'hC7ADF8; // Light Blue
		4'h8: ntsc_pal24 = 24'h385207; // Brown
		4'h9: ntsc_pal24 = 24'hC07433; // Orange
		4'hA: ntsc_pal24 = 24'h7076A7; // Gray 2
		4'hB: ntsc_pal24 = 24'hF898D3; // Pink
		4'hC: ntsc_pal24 = 24'h3FB933; // Light Green
		4'hD: ntsc_pal24 = 24'hC7DB5F; // Yellow
		4'hE: ntsc_pal24 = 24'h77DDD3; // Aquamarine
		4'hF: ntsc_pal24 = 24'hFFFFFF; // White
	endcase
endfunction

function automatic [7:0] clamp_u8_s11(input signed [10:0] v);
	if (v < 11'sd0)        clamp_u8_s11 = 8'h00;
	else if (v > 11'sd255) clamp_u8_s11 = 8'hFF;
	else                   clamp_u8_s11 = v[7:0];
endfunction

wire        ii_comp_mode    = !SHRG && (monitor_type == 3'd1) && !eff_mono;
wire [3:0]  iie_slow_nib    = !iie_txtwin ? BORDERCOLOR :
                              GR          ? lores_col_d :
                              textpixel   ? TEXTCOLOR[7:4] : TEXTCOLOR[3:0];
wire        raw_is_dhr      = iie_txtwin && GR && dhires_mode && !DHRG_MONO;
wire        raw_is_hgr      = (iie_txtwin && hires40_mode) || (raw_is_dhr && ii_comp_mode);

reg  [3:0]  slow_nib_p [0:6];
reg  [5:0]  mode_is_hgr_p;
reg  [5:0]  mode_is_dhr_p;
integer     sni;
always @(posedge clk_vid) if (ce_pix) begin
	slow_nib_p[0] <= iie_slow_nib;
	for (sni = 1; sni < 7; sni = sni + 1)
		slow_nib_p[sni] <= slow_nib_p[sni - 1];
	mode_is_hgr_p <= {mode_is_hgr_p[4:0], raw_is_hgr};
	mode_is_dhr_p <= {mode_is_dhr_p[4:0], raw_is_dhr};
end

wire [23:0] sn_r_rgb = ntsc_pal24(slow_nib_p[4]);
wire [23:0] sn_c_rgb = ntsc_pal24(slow_nib_p[5]);
wire [23:0] sn_l_rgb = ntsc_pal24(slow_nib_p[6]);
wire [9:0]  sn_yr4   = {2'b00, sn_r_rgb[23:16]} + {1'b0, sn_r_rgb[15:8], 1'b0} + {2'b00, sn_r_rgb[7:0]};
wire [9:0]  sn_yc4   = {2'b00, sn_c_rgb[23:16]} + {1'b0, sn_c_rgb[15:8], 1'b0} + {2'b00, sn_c_rgb[7:0]};
wire [9:0]  sn_yl4   = {2'b00, sn_l_rgb[23:16]} + {1'b0, sn_l_rgb[15:8], 1'b0} + {2'b00, sn_l_rgb[7:0]};
wire [9:0]  sn_yavg  = ({2'b00, sn_yl4[9:2]} + {1'b0, sn_yc4[9:2], 1'b0} + {2'b00, sn_yr4[9:2]} + 10'd2) >> 2;
wire signed [10:0] sn_dy   = {3'b000, sn_yc4[9:2]} - {3'b000, sn_yavg[7:0]};
wire [9:0]  sn_ravg  = ({2'b00, sn_l_rgb[23:16]} + {1'b0, sn_c_rgb[23:16], 1'b0} + {2'b00, sn_r_rgb[23:16]} + 10'd2) >> 2;
wire [9:0]  sn_gavg  = ({2'b00, sn_l_rgb[15:8]}  + {1'b0, sn_c_rgb[15:8],  1'b0} + {2'b00, sn_r_rgb[15:8]}  + 10'd2) >> 2;
wire [9:0]  sn_bavg  = ({2'b00, sn_l_rgb[7:0]}   + {1'b0, sn_c_rgb[7:0],   1'b0} + {2'b00, sn_r_rgb[7:0]}   + 10'd2) >> 2;
wire [23:0] slow_comp_rgb24 = {
	clamp_u8_s11({3'b000, sn_ravg[7:0]} + sn_dy),
	clamp_u8_s11({3'b000, sn_gavg[7:0]} + sn_dy),
	clamp_u8_s11({3'b000, sn_bavg[7:0]} + sn_dy)
};

wire        hgr_pix_active  = iie_v && mode_is_hgr_p[5] && (H >= BLE + 10'd7) && (H <= BRE + 10'd6);
wire        hgr_dhr_active  = mode_is_dhr_p[5];
wire        hgr_win         = ii_comp_mode || hgr_pix_active;
wire [5:0]  ntsc_taps       = hgr_dhr_active ? dhr_win[9:4] : dhr_win[8:3];
wire [1:0]  hgr_ntsc_phase  = (H[1:0] + (hgr_dhr_active ? 2'b10 : 2'b01)) & 2'b11;
wire        hgr_ntsc_tint   = (ntsc_taps[5] == ntsc_taps[1]) && (ntsc_taps[0] == ntsc_taps[4]);
reg  [9:0]  bsum_r, bsum_g, bsum_b;
reg  [9:0]  nedge_r, nedge_g, nedge_b;
reg  [7:0]  fast_y;
reg  [7:0]  hgr_ntsc_r, hgr_ntsc_g, hgr_ntsc_b;
always @(*) begin
	bsum_r = 10'd0;
	bsum_g = 10'd0;
	bsum_b = 10'd0;
	if (ntsc_taps[2]) begin
		bsum_r = bsum_r + {2'b00, basis_r[(hgr_ntsc_phase + 2'd1) & 2'b11]};
		bsum_g = bsum_g + {2'b00, basis_g[(hgr_ntsc_phase + 2'd1) & 2'b11]};
		bsum_b = bsum_b + {2'b00, basis_b[(hgr_ntsc_phase + 2'd1) & 2'b11]};
	end
	if (ntsc_taps[1]) begin
		bsum_r = bsum_r + {2'b00, basis_r[(hgr_ntsc_phase + 2'd2) & 2'b11]};
		bsum_g = bsum_g + {2'b00, basis_g[(hgr_ntsc_phase + 2'd2) & 2'b11]};
		bsum_b = bsum_b + {2'b00, basis_b[(hgr_ntsc_phase + 2'd2) & 2'b11]};
	end
	if (ntsc_taps[4]) begin
		bsum_r = bsum_r + {2'b00, basis_r[(hgr_ntsc_phase + 2'd3) & 2'b11]};
		bsum_g = bsum_g + {2'b00, basis_g[(hgr_ntsc_phase + 2'd3) & 2'b11]};
		bsum_b = bsum_b + {2'b00, basis_b[(hgr_ntsc_phase + 2'd3) & 2'b11]};
	end
	if (ntsc_taps[3]) begin
		bsum_r = bsum_r + {2'b00, basis_r[hgr_ntsc_phase]};
		bsum_g = bsum_g + {2'b00, basis_g[hgr_ntsc_phase]};
		bsum_b = bsum_b + {2'b00, basis_b[hgr_ntsc_phase]};
	end
	case ({ntsc_taps[2], ntsc_taps[3]})
		2'b11:         fast_y = 8'hFF;
		2'b01, 2'b10:  fast_y = 8'h80;
		default:       fast_y = 8'h00;
	endcase
	nedge_r = bsum_r + {2'b00, fast_y};
	nedge_g = bsum_g + {2'b00, fast_y};
	nedge_b = bsum_b + {2'b00, fast_y};
	if (hgr_ntsc_tint) begin
		hgr_ntsc_r = bsum_r[7:0];
		hgr_ntsc_g = bsum_g[7:0];
		hgr_ntsc_b = bsum_b[7:0];
	end else begin
		hgr_ntsc_r = nedge_r[8:1];
		hgr_ntsc_g = nedge_g[8:1];
		hgr_ntsc_b = nedge_b[8:1];
	end
end
wire [23:0] hgr_mono_rgb = !ntsc_taps[3]          ? 24'h000000 :
                           (monitor_type == 3'd3) ? 24'h3FFF3F :
                           (monitor_type == 3'd4) ? 24'hFFBE0F :
                                                    24'hFFFFFF;
wire [23:0] hgr_rgb24    = eff_mono               ? hgr_mono_rgb :
                           (monitor_type == 3'd1) ? (hgr_pix_active ? {hgr_ntsc_r, hgr_ntsc_g, hgr_ntsc_b}
                                                                    : slow_comp_rgb24) :
                                                    {dhr_rgb[11:8], dhr_rgb[11:8],
                                                     dhr_rgb[7:4],  dhr_rgb[7:4],
                                                     dhr_rgb[3:0],  dhr_rgb[3:0]};
reg  [23:0] hgr_d0, hgr_d1;
reg         hgr_win_d0, hgr_win_d1;
// Clock hgr_d0 on free-running clk_vid (matching r0) and hgr_d1 on ce_pix so
// hgr_d1 aligns identically with centre_d[2] on both dual-rate FPGA and sim.
always @(posedge clk_vid) begin
	hgr_d0     <= hgr_rgb24;
	hgr_win_d0 <= hgr_win;
end
always @(posedge clk_vid) if (ce_pix) begin
	hgr_d1     <= hgr_d0;
	hgr_win_d1 <= hgr_win_d0;
end
reg  [11:0] slow_d [0:3];
reg  [11:0] mono_d [0:5];
always @(posedge clk_vid) if (ce_pix) begin
	slow_d[0] <= iie_slow;     slow_d[1] <= slow_d[0];
	slow_d[2] <= slow_d[1];    slow_d[3] <= slow_d[2];
	mono_d[0] <= graphics_rgb; mono_d[1] <= mono_d[0]; mono_d[2] <= mono_d[1];
	mono_d[3] <= mono_d[2];    mono_d[4] <= mono_d[3]; mono_d[5] <= mono_d[4];
end
wire [11:0] iie_rgb = (iie_gfxwin && iie_fast) ? graphics_rgb :
                      (iie_gfxwin && iie_mono) ? mono_d[5]    : slow_d[3];

always @(posedge clk_vid) 
begin
   if (ce_pix)
   begin
	if (H < (BLE - 10'd4) || H >= BRE) begin
		c_HIRES_MODE <= HIRES_MODE; c_AN3       <= AN3;
		c_STORE80    <= STORE80;    c_ALTCHARSET <= ALTCHARSET;
		c_EIGHTYCOL  <= EIGHTYCOL;  c_PAGE2      <= PAGE2;
		c_TEXTG      <= TEXTG;      c_MIXG       <= MIXG;
		d_HIRES_MODE <= HIRES_MODE; d_AN3        <= AN3;
		d_EIGHTYCOL  <= EIGHTYCOL;  d_TEXTG      <= TEXTG;
		d_MIXG       <= MIXG;
	end else begin
		if (m2_sub == 4'd11) begin
			c_HIRES_MODE <= HIRES_MODE; c_AN3       <= AN3;
			c_STORE80    <= STORE80;    c_ALTCHARSET <= ALTCHARSET;
			c_EIGHTYCOL  <= EIGHTYCOL;  c_PAGE2      <= PAGE2;
			c_TEXTG      <= TEXTG;      c_MIXG       <= MIXG;
		end
		if (m2_sub == 4'd0) begin
			d_HIRES_MODE <= c_HIRES_MODE; d_AN3       <= c_AN3;
			d_EIGHTYCOL  <= c_EIGHTYCOL;  d_TEXTG     <= c_TEXTG;
			d_MIXG       <= c_MIXG;
		end
	end

	if (H < BLE)
	begin
		// Apple II modes: always keep the 40x14 Mega II character grid phase-locked
		// to BLE..BRE even if the scanline started in SHR (mid-scanline SHR -> IIe split).
		if (H == BLE-4) begin
			buffer_needs_reload <= 1'b0;
			hgr_prev_sub   <= 1'b0;
			chram_x        <= 6'd0;
			chram_x_early  <= 6'd0;
			aux            <= 17'h10000;
			aux_bank_early <= 1'b1;
		end else if (H == (BLE-1)) begin
			if (hires40_mode_c) begin
				hgr_shift14 <= {1'b0, hgr_init14[13:1]};
				hgr_prev_sub <= video_data[6];
				graphics_color <= {3'b0, video_data[7]};
				buffer_needs_reload <= 1'b0;
			end else if (hires_mode_c) begin
				graphics_pix_shift <= {video_data[6], video_data[6], video_data[6], video_data[6:2]};
				graphics_color <= {3'b0, video_data[7]};
			end else if (lores_mode_c) begin
				graphics_pix_shift <= {expandLores40(video_data, window_y_w[2]), 1'b0};
				graphics_color <= loresNibble(video_data, window_y_w[2], lores80_mode_c & aux[16]);
			end
		end

		m2_sub <= 4'd0;
		// Only clear graphics shift register early in the line (before pre-load)
		if (H < 71) begin
			graphics_pix_shift <= 8'b0;
			graphics_color <= 4'b0;
			hgr_shift14 <= 14'd0;
			hgr_prev_sub <= 1'b0;
		end
		graphics_pixel <= 1'b0;
		if (dhires_mode_c && H == (BLE-2)) graphics_pixel <= video_data[0];
		if (dhires_mode_c && H == (BLE-1)) graphics_pixel <= video_data[1];
		if (hires40_mode_c && H == (BLE-1)) graphics_pixel <= hgr_init14[0];
		text_shift_reg <= 7'b0;
	end
	else
	begin
		// Graphics pixel buffer system - coordinate with memory timing
		// Debug start and end of line to check horizontal alignment
`ifdef VGC_DEBUG
		if (((H >= 70 && H <= 90) || (H >= 620 && H <= 640)) && V == 100 && hires_mode)
			$display("HPIX: H=%d xpos=%d chram_x=%d reload=%b shift=%b pixel=%b video_data=%h",
			         H, xpos, chram_x, buffer_needs_reload, graphics_pix_shift, graphics_pix_shift[0], video_data);
`endif
		if ((graphics_mode && GR) || ((buffer_needs_reload || shrg_fall_d1) && graphics_mode_c && GR_c)) begin
			if ((buffer_needs_reload || shrg_fall_d1) ? hires40_mode_c : hires40_mode) begin
				if (buffer_needs_reload || shrg_fall_d1) begin
					if (chram_x < 6'd40) begin
						graphics_pixel <= hgr_load14[0];
						hgr_shift14    <= {1'b0, hgr_load14[13:1]};
						hgr_prev_sub   <= video_data[6];
						graphics_color <= {3'b0, video_data[7]};
					end else begin
						// Right border after col 39: clamp lookahead stream to 0 (black)
						graphics_pixel <= 1'b0;
						hgr_shift14    <= 14'd0;
						hgr_prev_sub   <= 1'b0;
					end
					buffer_needs_reload <= 1'b0;
				end else begin
					graphics_pixel <= hgr_shift14[0];
					hgr_shift14    <= {1'b0, hgr_shift14[13:1]};
				end
			end else begin
				// Reload buffer when chram_x changes (new memory data available)
				// Only reload if chram_x is within valid range (0-39 for 40-col, 0-59 for 80-col)
				if (buffer_needs_reload || shrg_fall_d1) begin
					// chram_x is the 0..39 byte column offset in both 40-col and 80-col modes
					if (chram_x < 6'd40) begin
						if (lores_mode_c) begin
							// Lores: expand nibbles based on line position (rotate Aux nibbles in LORES80)
							graphics_pix_shift <= {expandLores40(video_data, window_y_w[2]), 1'b0};
							graphics_color <= loresNibble(video_data, window_y_w[2], lores80_mode_c & aux[16]);
`ifdef VGC_DEBUG
							if (H >= BL && H <= 100 && V == BT)
								$display("  LORES RELOAD: H=%d video_data=%h expanded=%b color=%h", H, video_data, {expandLores40(video_data, window_y_w[2]), 1'b0}, window_y_w[2] ? video_data[7:4] : video_data[3:0]);
`endif
						end else if (hires_mode_c) begin
							graphics_pix_shift <= expandHires40(video_data);
							graphics_color <= {3'b0, video_data[7]};
						end
					end
					// Always clear reload flag, even if we skipped loading due to out-of-bounds
					buffer_needs_reload <= 1'b0;
				end else begin
					// Shift pixels out: every clock in 80-col, every 2 clocks in 40-col (pixel doubling)
					// In 40-col mode: shift on odd xpos (1,3,5,7,9,11,13) so each pixel displays twice
					if (line_is_80 || xpos[0] == 1'b1) begin
						// Shift with last-pixel fill to avoid introducing black seams
						graphics_pix_shift <= {graphics_pix_shift[0], graphics_pix_shift[7:1]};
`ifdef VGC_DEBUG
						if (H >= BL && H <= 100 && V == BT)
							$display("  PIXEL SHIFT: H=%d xpos=%d shift_before=%b shift_after=%b pixel_out=%b", H, xpos, graphics_pix_shift, {graphics_pix_shift[0], graphics_pix_shift[7:1]}, graphics_pix_shift[0]);
`endif
					end else begin
						// Hold pixel for doubling in 40-column mode
`ifdef VGC_DEBUG
						if (H >= BL && H <= 100 && V == BT)
							$display("  PIXEL HOLD: H=%d xpos=%d shift=%b pixel_out=%b", H, xpos, graphics_pix_shift, graphics_pix_shift[0]);
`endif
					end
				end
				graphics_pixel <= graphics_pix_shift[0];
			end
		end

		m2_sub <= (m2_sub == 4'd13) ? 4'd0 : (m2_sub + 4'd1);

		// Text mode shift register management (FPGA-compatible sync ROM timing)
		// ROM has 1-cycle latency, so we pre-fetch and buffer in shift register
		if (!GR || ((xpos == 'd0 || shrg_fall_d1) && !GR_c)) begin
			if ((xpos == 'd0 || shrg_fall_d1) ? c_EIGHTYCOL : d_EIGHTYCOL) begin
				// 80-column text mode: 7 pixels per character (xpos 0-6)
				// Timing: xpos=4: set address, xpos=5: video_data ready, xpos=6: ROM ready
				// At xpos=0: load shift register with pre-fetched ROM data
				if (xpos == 'd0 || shrg_fall_d1) begin
					// Load shift register with ROM data (ready from pre-fetch)
					text_shift_reg <= chrom_data_inv[6:0];
					// Latch video_data for this character's ROM addressing
				end else begin
					// Shift out pixels LSB first (shift right, read bit 0)
					text_shift_reg <= {1'b0, text_shift_reg[6:1]};
				end
			end else begin
				// 40-column text mode: 14 pixels per character (xpos 0-13), pixel doubled
				// Each pixel displays twice (even xpos shows pixel, odd xpos shifts to next)
				if (xpos == 'd0 || shrg_fall_d1) begin
					// Load shift register with ROM data
					text_shift_reg <= chrom_data_inv[6:0];
				end else if (xpos[0] == 1'b0 && xpos != 'd0) begin
					// Shift on EVEN xpos (2,4,6,8,10,12) for pixel doubling
					// This way: xpos 0-1 show bit0, xpos 2-3 show bit1, etc.
					text_shift_reg <= {1'b0, text_shift_reg[6:1]};
				end
				// Odd xpos (1,3,5,7,9,11,13): hold for pixel doubling
			end
		end

		// Free-running Mega II 14-dot character cell scanner (mode-independent so
		// mid-scanline 40 <-> 80, AN3, PAGE2, and TEXT/LORES/HIRES/DHIRES switches
		// stay phase-locked to the Mega II Aux/Main column grid).
		case (m2_sub)
			4'd2:  aux_bank_early <= 1'b0;
			4'd4:  aux[16]        <= 1'b0;
			4'd9:  begin aux_bank_early <= 1'b1; chram_x_early <= chram_x_early + 6'd1; end
			4'd11: begin aux[16]        <= 1'b1; chram_x       <= chram_x + 6'd1;       end
			default: ;
		endcase

		// Clear shift registers at right border to prevent stray pixels
		// Text mode right border starts at H=632, Graphics at H=637
		if (!SHRG && !GR && H >= BRE) begin
			text_shift_reg <= 7'b0;
		end
		if (!SHRG && GR && H > (BRE+4)) begin
			graphics_pix_shift <= 8'b0;
			hgr_shift14 <= 14'd0;
			hgr_prev_sub <= 1'b0;
			graphics_pixel <= 1'b0;
			graphics_color <= 4'b0;  // Clear color to prevent stale palette lookups
		end

		// Use LDPS equivalent for buffer reload timing - but only trigger on edges
		if (ldps_load && !buffer_needs_reload) begin
			buffer_needs_reload <= 1'b1;
		end
	end
     end
//$display("xpos[2:0] %x xpos[3:1] %x xpos %x",xpos[2:0],xpos[3:1],xpos);
//$display("chram_x[6:1] %x chram_x %x chrom_data_out %x chrom_addr %x",chram_x[6:1],chram_x,chrom_data_out,chrom_addr);

// VBL starts at V=208 (scanline 192), per TN.IIGS.040




// Mode-dependent output. Each window is exactly 560 (IIe) or 640 (SHR) pixels.
// Where each IIe pipeline produces pixel 0:
//   text, lores:          H = BLE+1  (text_shift_reg / lores_rgb_d)
//   hires, color dhires:  H = BLE+5  (apple2_shift_reg / dhr_lut look-ahead)
//   mono dhires:          H = BLE-1  (head-start bits at BLE-2/BLE-1)
// Hires can't come earlier without fetching earlier, and the IIe floating bus
// reads video_data on this fetch schedule (tuned to FLOATBUS captures). So the
// others wait for it instead (#4): text, lores and the IIe border go through a
// 4-pixel delay and mono dhires a 6-pixel one, and every IIe mode shows pixel
// j at H = BLE+5+j, window BLE+5 .. BRE+4. Display only: the fetch, the
// floating bus and SHR are unchanged.
//   SHR:                  H = BL+1  .. BR (pixel 639 is computed at H = BR-1
//   and held at BR; the border used to start at BR and hid it)
if ((shrg_eff && (!shr_mid_split || ((H >= (shr_h0 + 10'd1)) && (H <= shr_end_h)))) && ((H < (shr_h0+10'd1) || H > shr_end_h || V < V_SCAN || V >= BB)))  // SHRG: pixel j at H = shr_h0+1+j
begin
r0 <= {BORGB[11:8],BORGB[11:8]};
g0 <= {BORGB[7:4],BORGB[7:4]};
b0 <= {BORGB[3:0],BORGB[3:0]};
end
else
begin
    if (shrg_eff && (!shr_mid_split || ((H >= (shr_h0 + 10'd1)) && (H <= shr_end_h)))) begin
        // SHRG mode - use combinational first_pix to bypass pipeline latency
        if (H == (shr_h0+10'd1) || (H == (shr_h0+10'd2) && !scb[7])) begin
            r0 <= {first_pix_r, first_pix_r};
            g0 <= {first_pix_g, first_pix_g};
            b0 <= {first_pix_b, first_pix_b};
        end else begin
            r0 <= {shrg_r_pix,shrg_r_pix};
            g0 <= {shrg_g_pix,shrg_g_pix};
            b0 <= {shrg_b_pix,shrg_b_pix};
        end
    end else begin
        // Apple II modes, aligned (see iie_rgb)
        r0 <= {iie_rgb[11:8],iie_rgb[11:8]};
        g0 <= {iie_rgb[7:4],iie_rgb[7:4]};
        b0 <= {iie_rgb[3:0],iie_rgb[3:0]};
    end
end
end
// Centring (display only). The VGC draws SHR at H 45..683 and the IIe modes at
// H 89..648 inside the 744-pixel visible line (0..743), which leaves both a
// few pixels left of centre. A short delay on the finished pixel moves each
// picture to the middle: SHR by 7 (borders 52/53) and IIe by 3 (92/92). The
// fetch schedule, floating bus and Mega II counters don't move. R/G/B come
// straight from the ce_pix-gated chain, so they now change on the ce_pix edge
// together with sync and blank (they used to change one clk_vid later). A
// free-running output register here would cost no time on the FPGA but a
// whole pixel in the default sim, where ce_pix is always 1.
localparam [2:0] CENTRE_SHR = 3'd7;
localparam [2:0] CENTRE_IIE = 3'd3;
reg  [7:0] r0, g0, b0;
wire [15:0] mono_y_sum = (16'd77 * {8'd0, r0}) + (16'd150 * {8'd0, g0}) + (16'd29 * {8'd0, b0});
wire [7:0]  mono_y     = mono_y_sum[15:8];
wire [7:0]  r0_out = !eff_mono               ? r0 :
                     (monitor_type == 3'd3)  ? {2'b00, mono_y[7:2]} :
                                               mono_y;
wire [7:0]  g0_out = !eff_mono               ? g0 :
                     (monitor_type == 3'd4)  ? ({1'b0, mono_y[7:1]} + {2'b00, mono_y[7:2]}) :
                                               mono_y;
wire [7:0]  b0_out = !eff_mono               ? b0 :
                     (monitor_type == 3'd3)  ? {2'b00, mono_y[7:2]} :
                     (monitor_type == 3'd4)  ? {4'b0000, mono_y[7:4]} :
                                               mono_y;
reg [23:0] centre_d [0:6];
reg [23:0] centre_d7, centre_d8;
reg [8:0]  shr_act_pipe;
reg [8:0]  shr_640_pipe;
reg [6:0]  shr_full_mode_pipe;
reg [4:0]  shr_mid_act_pipe;
reg [4:0]  shr_mid_640_pipe;
reg        shr_act_r0;
reg        shr_640_r0;
reg        shr_full_mode_r0;
reg        shr_mid_act_r0;
reg        shr_mid_640_r0;
// Clock shr_*_r0 on free-running clk_vid (not ce_pix) to match r0's exact
// latency on both dual-rate FPGA clk_vid (28.636 MHz, 0.5px before ce_pix) and
// single-rate Verilator sim, so shr_act_pipe[6] aligns identically with
// centre_d[6] (H=52..691) and never leaks into video_geom's SHR_END=692 border.
always @(posedge clk_vid) begin
	shr_act_r0       <= shrg_eff && !shr_mid_split && (H >= (BL + 10'd1)) && (H <= BR) && (V >= V_SCAN) && (V < BB);
	shr_640_r0       <= shrg_eff && !shr_mid_split && scb[7] && (H >= (BL + 10'd1)) && (H <= BR) && (V >= V_SCAN) && (V < BB);
	shr_full_mode_r0 <= shrg_eff && !shr_mid_split;
	shr_mid_act_r0   <= shrg_eff && shr_mid_split && (H >= (shr_h0 + 10'd1)) && (H <= shr_end_h) && (V >= V_SCAN) && (V < BB);
	shr_mid_640_r0   <= shrg_eff && shr_mid_split && scb[7] && (H >= (shr_h0 + 10'd1)) && (H <= shr_end_h) && (V >= V_SCAN) && (V < BB);
end
always @(posedge clk_vid) if (ce_pix) begin
	shr_act_pipe       <= {shr_act_pipe[7:0], shr_act_r0};
	shr_640_pipe       <= {shr_640_pipe[7:0], shr_640_r0};
	shr_full_mode_pipe <= {shr_full_mode_pipe[5:0], shr_full_mode_r0};
	shr_mid_act_pipe   <= {shr_mid_act_pipe[3:0], shr_mid_act_r0};
	shr_mid_640_pipe   <= {shr_mid_640_pipe[3:0], shr_mid_640_r0};
	centre_d[0] <= {r0_out, g0_out, b0_out};
	centre_d[1] <= centre_d[0]; centre_d[2] <= centre_d[1]; centre_d[3] <= centre_d[2];
	centre_d[4] <= centre_d[3]; centre_d[5] <= centre_d[4]; centre_d[6] <= centre_d[5];
	centre_d7   <= centre_d[6];
	centre_d8   <= centre_d7;
end
wire shr_comp_en     = (monitor_type == 3'd1) && !MONOCOLOR && shr_act_pipe[6];
wire shr_mid_comp_en = (monitor_type == 3'd1) && !MONOCOLOR && shr_mid_act_pipe[2];
wire shr_is_640      = shr_640_pipe[6];
// Select boundary-clamped 4-tap window [p_p1, p_0, p_m1, p_m2] strictly inside active SHR [0..639]
wire [23:0] sp_p1 = shr_act_pipe[5] ? centre_d[5] : centre_d[6];
wire [23:0] sp_0  = centre_d[6];
wire [23:0] sp_m1 = shr_act_pipe[7] ? centre_d7   : centre_d[6];
wire [23:0] sp_m2 = shr_act_pipe[8] ? centre_d8   : sp_m1;
wire [23:0] mp_p1 = shr_mid_act_pipe[1] ? centre_d[1] : centre_d[2];
wire [23:0] mp_0  = centre_d[2];
wire [23:0] mp_m1 = shr_mid_act_pipe[3] ? centre_d[3] : centre_d[2];
wire [23:0] mp_m2 = shr_mid_act_pipe[4] ? centre_d[4] : mp_m1;
// 640 mode: 4-tap [1,1,1,1]/4 subcarrier filter fuses full 4-column 16-color dither cells
// (and blends 2-column White/Black dither to exact 0x7F7F7F); 320 mode: [1,2,1]/4 smoothing.
wire [9:0] shr_c640_r = {2'b00, sp_p1[23:16]} + {2'b00, sp_0[23:16]} + {2'b00, sp_m1[23:16]} + {2'b00, sp_m2[23:16]};
wire [9:0] shr_c640_g = {2'b00, sp_p1[15:8]}  + {2'b00, sp_0[15:8]}  + {2'b00, sp_m1[15:8]}  + {2'b00, sp_m2[15:8]};
wire [9:0] shr_c640_b = {2'b00, sp_p1[7:0]}   + {2'b00, sp_0[7:0]}   + {2'b00, sp_m1[7:0]}   + {2'b00, sp_m2[7:0]};
wire [9:0] shr_c320_r = {2'b00, sp_p1[23:16]} + {1'b0, sp_0[23:16], 1'b0} + {2'b00, sp_m1[23:16]};
wire [9:0] shr_c320_g = {2'b00, sp_p1[15:8]}  + {1'b0, sp_0[15:8],  1'b0} + {2'b00, sp_m1[15:8]};
wire [9:0] shr_c320_b = {2'b00, sp_p1[7:0]}   + {1'b0, sp_0[7:0],   1'b0} + {2'b00, sp_m1[7:0]};
wire [9:0] mid_c640_r = {2'b00, mp_p1[23:16]} + {2'b00, mp_0[23:16]} + {2'b00, mp_m1[23:16]} + {2'b00, mp_m2[23:16]};
wire [9:0] mid_c640_g = {2'b00, mp_p1[15:8]}  + {2'b00, mp_0[15:8]}  + {2'b00, mp_m1[15:8]}  + {2'b00, mp_m2[15:8]};
wire [9:0] mid_c640_b = {2'b00, mp_p1[7:0]}   + {2'b00, mp_0[7:0]}   + {2'b00, mp_m1[7:0]}   + {2'b00, mp_m2[7:0]};
wire [9:0] mid_c320_r = {2'b00, mp_p1[23:16]} + {1'b0, mp_0[23:16], 1'b0} + {2'b00, mp_m1[23:16]};
wire [9:0] mid_c320_g = {2'b00, mp_p1[15:8]}  + {1'b0, mp_0[15:8],  1'b0} + {2'b00, mp_m1[15:8]};
wire [9:0] mid_c320_b = {2'b00, mp_p1[7:0]}   + {1'b0, mp_0[7:0],   1'b0} + {2'b00, mp_m1[7:0]};
always @(*) begin
	pix_shr = shr_mid_act_pipe[2] | shr_act_pipe[6];
	if (shr_mid_act_pipe[2]) begin
		if (shr_mid_comp_en)
			{R, G, B} = shr_mid_640_pipe[2] ? {mid_c640_r[9:2], mid_c640_g[9:2], mid_c640_b[9:2]}
			                                : {mid_c320_r[9:2], mid_c320_g[9:2], mid_c320_b[9:2]};
		else
			{R, G, B} = centre_d[CENTRE_IIE - 3'd1];
	end else if (shr_act_pipe[6]) begin
		if (shr_comp_en)
			{R, G, B} = shr_is_640 ? {shr_c640_r[9:2], shr_c640_g[9:2], shr_c640_b[9:2]}
			                       : {shr_c320_r[9:2], shr_c320_g[9:2], shr_c320_b[9:2]};
		else
			{R, G, B} = centre_d[CENTRE_SHR - 3'd1];
	end else if (!shr_full_mode_pipe[6] && hgr_win_d1) begin
		{R, G, B} = hgr_d1;
	end else begin
		{R, G, B} = centre_d[(shr_full_mode_pipe[6] ? CENTRE_SHR : CENTRE_IIE) - 3'd1];
	end
end


//assign a = chrom_data_out[chpos_x[2:0]];
// Window coordinates derived from H and V
// Apple II modes: Active display H=72-632 (560 pixels for 40 chars × 14 pixels)
// SHRG modes: Active display H=32-672 (640 pixels)
wire [9:0] window_y_w = (V >= V_SCAN) ? {2'b0, V[7:0]} : 10'b0;  // Apple II display starts at V=16 (scanline 0)

// Apple II coordinate mapping: Now properly centered, window_y_w is 0-191 (192 lines)
// No clamping needed since we're properly centered within the 200-line area
wire [7:0] apple_ii_y_clamped = window_y_w[7:0];

// GR signal calculation for mixed mode support  
// Mixed mode should switch to text at y=160 in Apple II coordinates (192-line system)
wire mixed_mode_active_c = (apple_ii_y_clamped >= 160) & c_MIXG;
wire GR_c                = ~(c_TEXTG | mixed_mode_active_c);
wire mixed_mode_active   = (apple_ii_y_clamped >= 160) & d_MIXG;
wire GR                  = ~(d_TEXTG | mixed_mode_active);

// Apple II address generation using lineaddr() function with clamped coordinates
wire [15:0] lineaddr_result = lineaddr({2'b0, apple_ii_y_clamped});
wire [22:0] video_addr_ii_base = {7'b0, lineaddr_result} + {17'b0, (dhires_mode_c ? chram_x_early : chram_x)};

// 80-column modes (text80, double lo-res, double hi-res) need aux memory bank switching
wire text80_mode_c = (!GR_c & c_EIGHTYCOL);
wire dhires_mode_c = (GR_c & c_HIRES_MODE & c_EIGHTYCOL & !c_AN3);
wire text80_mode = (!GR & d_EIGHTYCOL);
wire dhires_mode = (GR & d_HIRES_MODE & d_EIGHTYCOL & !d_AN3);  // Double Hi-Res mode
wire use_aux_bank = (text80_mode_c | lores80_mode_c | dhires_mode_c) & (dhires_mode_c ? aux_bank_early : aux[16]);
// 80-column floating-bus fetch: on real Mega II hardware, only the MAIN RAM
// byte of each column is connected to the CPU-visible 8-bit bus ("col80 is a
// nop" for FLOATBUS). Drive the MAIN address on every idle BRAM cycle where
// the display pipeline is not reading Aux so video_data holds the MAIN byte
// across the entire CPU sample window (including the 2px NTSC stretch shift).
wire fb_80_main   = (text80_mode_c | lores80_mode_c) &
                    ((H == (BLE - 10'd1)) | ((H >= BLE) & aux[16] & ((xpos == 4'd6) | (xpos <= 4'd4))));
wire fb_dhr_main  = dhires_mode_c &
                    ((H == (BLE - 10'd1)) | ((H >= BLE) & aux[16] & aux_bank_early));
wire fb_main_slot = fb_80_main | fb_dhr_main;
wire [22:0] video_addr_ii = fb_main_slot ? video_addr_ii_base :
                            use_aux_bank ? video_addr_ii_base + 23'h10000 :
                                           video_addr_ii_base;

// Character Y position within 8-pixel character cell (using clamped coordinates)
wire [2:0] chpos_y = apple_ii_y_clamped[2:0];

// Character ROM address calculation with proper attribute handling (a2fpga-style)
// The Apple II character set uses bits 6-7 for display attributes:
//   $00-$3F (bit 7=0, bit 6=0): Inverse characters
//   $40-$7F (bit 7=0, bit 6=1): Flash (primary) or MouseText (alternate charset)
//   $80-$FF (bit 7=1): Normal characters
// ROM address format (12 bits total):
//   bit 11: always 0
//   bit 10: normal char OR (flash char AND flash_state AND primary charset)
//   bit 9:  flash/mousetext bit AND (ALTCHARSET OR normal char)
//   bits 8:3: character code lower 6 bits (video_data[5:0])
//   bits 2:0: row within character (chpos_y)
wire chrom_bit10 = video_data[7] | (video_data[6] & flash_state & ~c_ALTCHARSET);
wire chrom_bit9 = video_data[6] & (c_ALTCHARSET | video_data[7]);
wire [7:0] base_glyph = {chrom_bit10, chrom_bit9, video_data[5:0]};
reg        intl_hit;
reg  [3:0] intl_idx;
always @(*) begin
    intl_hit = 1'b1;
    intl_idx = 4'd0;
    case (base_glyph)
        8'h23, 8'hA3:        intl_idx = 4'd0; // #
        8'h00, 8'h80, 8'hC0: intl_idx = 4'd1; // @
        8'h1B, 8'h9B, 8'hDB: intl_idx = 4'd2; // [
        8'h1C, 8'h9C, 8'hDC: intl_idx = 4'd3; // \
        8'h1D, 8'h9D, 8'hDD: intl_idx = 4'd4; // ]
        8'h60, 8'hE0:        intl_idx = 4'd5; // `
        8'h7B, 8'hFB:        intl_idx = 4'd6; // {
        8'h7C, 8'hFC:        intl_idx = 4'd7; // |
        8'h7D, 8'hFD:        intl_idx = 4'd8; // }
        8'h7E, 8'hFE:        intl_idx = 4'd9; // ~
        default:             intl_hit = 1'b0;
    endcase
end
assign chrom_addr = ((LANGSEL != 3'd0) && intl_hit)
                  ? {1'b1, LANGSEL, chrom_bit10, intl_idx, chpos_y}
                  : {1'b0, chrom_bit10, chrom_bit9, video_data[5:0], chpos_y};

// Debug: trace MouseText character rendering
// Uncomment to see what's happening with specific characters
// `define DEBUG_MOUSETEXT 1
`ifdef DEBUG_MOUSETEXT
always @(posedge clk_vid) if (ce_pix) begin
    // Trace any MouseText character (0x40-0x5F range with ALTCHARSET)
    if (H >= BLE && H <= 200 && V >= 80 && V <= 88 && !GR && text80_mode &&
        ALTCHARSET && video_data >= 8'h40 && video_data < 8'h60 && xpos == 0) begin
        $display("MT: H=%d V=%d chpos_y=%d vdata=%h addr=%h data=%h bits=%b%b%b%b%b%b%b",
                 H, V, chpos_y, video_data, chrom_addr, chrom_data_out,
                 chrom_data_out[6], chrom_data_out[5], chrom_data_out[4],
                 chrom_data_out[3], chrom_data_out[2], chrom_data_out[1], chrom_data_out[0]);
    end
end
`endif

always @(posedge clk_vid) if (ce_pix)
begin
    
    // Debug disabled
    // if (H >= 72 && H <= 130 && V == 56 && !GR && text80_mode) begin
    //     $display("  80COL: H=%d V=%d video_data=%h aux=%b chram_x=%d xpos=%d addr=%h use_aux=%b",
    //              H, V, video_data, aux[16], chram_x, xpos, video_addr_ii, use_aux_bank);
    // end
//	$display("V %x oldV %x chram_y %x base_y %x offset %x video_addr %x video_data %x video_data %x %c %x \n",V[8:3],oldV,chram_y,base_y,offset,video_addr,video_data,video_data[6:0],video_data[6:0],chrom_data_out);
end



`ifdef VGC_DEBUG
/*
    reg [8:0] V_d;
    always @(posedge clk_vid) if(ce_pix) begin
        V_d <= V;
        if (V != V_d) begin
            $display("VGC_DEBUG @ %0t: V counter changed to %d", $time, V);
        end
    end
*/
`endif


// VBL Pulse Generation
// Fire on the authentic Mega II VBL rising edge (V == BBE-1, H > H_M2_WRAP=643),
// matching $C019 (mega2_vbl) and $C02E/$C02F line-192 entry in video_timing.v.
wire v_blank = ((V == (BBE - 9'd1)) && (H > 10'd643)) || (V >= BBE);
reg v_blank_d;
always @(posedge clk_vid) if(ce_pix) v_blank_d <= v_blank;
assign vbl_irq = v_blank & ~v_blank_d;

endmodule
