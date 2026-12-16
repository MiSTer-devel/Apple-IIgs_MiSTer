//============================================================================
//  Ensoniq ES5503 DOC (Digital Oscillator Chip)
//
//  32-oscillator wavetable sound generator, as fitted to the Apple IIgs with
//  64K of dedicated sound RAM.
//
//  Copyright (c) Steven A. Wilson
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

`timescale 1ns/1ns

module es5503
   (input             CLK_14M,
    input             clk_7M_en,
    input             reset,
    input             wr,
    input             host_en,
    input [7:0]       reg_addr,
    input [7:0]       reg_data_in,
    input [7:0]       sample_data_in,
    output reg [7:0]  data_out,
    output [16:0]     addr_out,
    output reg [15:0] sound_out,
    output reg [3:0]  ca,
    output reg        voice_active,
    output reg        round_end,
    output            irq,
    output            osc_en,
    output            glu_en
    );

   localparam [4:0] IDLE_SCAN = 5'd21;

   reg [4:0]  oscs_enabled;
   reg [4:0]  current_osc;
   reg        refreshing;
   reg        current_refresh;
   reg        scan_off;

   (* ramstyle = "M10K, no_rw_check" *) reg [7:0]  mem_freq_low    [0:31];
   (* ramstyle = "M10K, no_rw_check" *) reg [7:0]  mem_freq_high   [0:31];
   (* ramstyle = "M10K, no_rw_check" *) reg [7:0]  mem_volume      [0:31];
   (* ramstyle = "M10K, no_rw_check" *) reg [7:0]  mem_sample_data [0:31];
   (* ramstyle = "M10K, no_rw_check" *) reg [7:0]  mem_table_ptr   [0:31];
   (* ramstyle = "M10K, no_rw_check" *) reg [7:0]  mem_table_size  [0:31];
   (* ramstyle = "M10K, no_rw_check" *) reg [23:0] mem_accumulator [0:31];

   reg [31:0] v_f0, v_f1, v_vol, v_sdata, v_tptr, v_tsize, v_acc;
   reg [7:0]  r_control [31:0];

   reg [31:0] prevhalt;
   reg [31:0] irq_pending;
   reg [4:0]  oir_osc;
   reg        oir_active;
   reg        oir_just_presented;

   reg [2:0]  clk_phase;
   reg        osc_en_d;

   wire [4:0] next_osc = current_osc + 5'd1;
   wire [4:0] partner_osc = current_osc ^ 5'd1;
   wire       osc_prep = (clk_phase == 3'b110) & clk_7M_en;
   assign     glu_en   = (clk_phase == 3'b011) & clk_7M_en;
   assign     osc_en   = (clk_phase == 3'b111) & clk_7M_en;
   assign     irq      = oir_active;

   always @(posedge CLK_14M) begin
      osc_en_d <= osc_en;
      if (clk_7M_en)
         clk_phase <= reset ? 3'b000 : clk_phase + 3'b001;
   end

   // Time-sliced M10K read port:
   //   clk_phase < 5 (ticks 0..9, incl. ST_EXEC=8 & ST_FINISHING=9): host readback (reg_addr[4:0])
   //   clk_phase >= 5 (ticks 10..15): active oscillator prefetch (current_osc)
   wire       osc_fetch_win = (clk_phase >= 3'b101);
   wire [4:0] mem_rd_idx    = osc_fetch_win ? current_osc : reg_addr[4:0];
   reg  [4:0] rd_idx_d;

   reg [7:0]  q_f0, q_f1, q_vol, q_sdata, q_tptr, q_tsize;
   reg [23:0] q_acc;

   reg        we_f0, we_f1, we_vol, we_sdata, we_tptr, we_tsize, we_acc;
   reg [4:0]  waddr_vol;
   reg [7:0]  wdata_vol;
   reg [23:0] wdata_acc;

   reg        byp_vol_en, byp_sdata_en;
   reg [7:0]  byp_vol_val, byp_sdata_val;

   always @(posedge CLK_14M) begin
      if (we_f0)    mem_freq_low[reg_addr[4:0]]    <= reg_data_in;
      if (we_f1)    mem_freq_high[reg_addr[4:0]]   <= reg_data_in;
      if (we_vol)   mem_volume[waddr_vol]          <= wdata_vol;
      if (we_sdata) mem_sample_data[current_osc]   <= sample_data_in;
      if (we_tptr)  mem_table_ptr[reg_addr[4:0]]   <= reg_data_in;
      if (we_tsize) mem_table_size[reg_addr[4:0]]  <= reg_data_in;
      if (we_acc)   mem_accumulator[current_osc]   <= wdata_acc;

      q_f0     <= mem_freq_low[mem_rd_idx];
      q_f1     <= mem_freq_high[mem_rd_idx];
      q_vol    <= mem_volume[mem_rd_idx];
      q_sdata  <= mem_sample_data[mem_rd_idx];
      q_tptr   <= mem_table_ptr[mem_rd_idx];
      q_tsize  <= mem_table_size[mem_rd_idx];
      q_acc    <= mem_accumulator[mem_rd_idx];
      rd_idx_d <= mem_rd_idx;

      byp_vol_en    <= we_vol   && (waddr_vol   == mem_rd_idx);
      byp_vol_val   <= wdata_vol;
      byp_sdata_en  <= we_sdata && (current_osc == mem_rd_idx);
      byp_sdata_val <= sample_data_in;
   end

   wire [7:0]  rd_f0    = v_f0[rd_idx_d]    ? q_f0    : 8'h00;
   wire [7:0]  rd_f1    = v_f1[rd_idx_d]    ? q_f1    : 8'h00;
   wire [7:0]  rd_vol   = byp_vol_en        ? byp_vol_val   : (v_vol[rd_idx_d]   ? q_vol   : 8'h00);
   wire [7:0]  rd_sdata = byp_sdata_en      ? byp_sdata_val : (v_sdata[rd_idx_d] ? q_sdata : 8'h80);
   wire [7:0]  rd_tptr  = v_tptr[rd_idx_d]  ? q_tptr  : 8'h00;
   wire [7:0]  rd_tsize = v_tsize[rd_idx_d] ? q_tsize : 8'h00;
   wire [23:0] rd_acc   = v_acc[rd_idx_d]   ? q_acc   : 24'd0;

   // Latched active-oscillator parameters held across osc_en (tick 15) and osc_en_d (tick 0)
   reg [7:0]  cur_f0, cur_f1, cur_vol, cur_tptr, cur_tsize;
   reg [23:0] cur_acc;

   always @(posedge CLK_14M) begin
      if (reset) begin
         cur_f0    <= 8'h00;
         cur_f1    <= 8'h00;
         cur_vol   <= 8'h00;
         cur_tptr  <= 8'h00;
         cur_tsize <= 8'h00;
         cur_acc   <= 24'd0;
      end else if (osc_fetch_win && (rd_idx_d == current_osc)) begin
         cur_f0    <= rd_f0;
         cur_f1    <= rd_f1;
         cur_vol   <= rd_vol;
         cur_tptr  <= rd_tptr;
         cur_tsize <= rd_tsize;
         cur_acc   <= (osc_prep && !scan_off && !refreshing && prevhalt[current_osc] && r_control[current_osc][1])
                      ? 24'd0 : rd_acc;
      end
   end

   wire [23:0] top_mask    = 24'hFF_FFFF >> (3'd7 - cur_tsize[2:0]);
   wire [23:0] acc_masked  = cur_acc & top_mask;
   wire [24:0] acc_sum     = {1'b0, acc_masked} +
                             {9'b0, cur_f1, cur_f0};
   wire        acc_wrapped = acc_sum > {1'b0, top_mask};
   wire [23:0] acc_next    = acc_sum[23:0] & top_mask;

   function [15:0] mux_addr (input [23:0] acc,
                             input [7:0]  tbl_ptr,
                             input [2:0]  tbl_index,
                             input [2:0]  res_index);
      reg [7:0]  ptr_mask;
      reg [15:0] acc_mask;
      reg [23:0] acc_shifted;
      reg [15:0] acc_bits;
      reg [15:0] ptr_bits;
      begin
         ptr_mask    = 8'hff << tbl_index;
         acc_mask    = (16'hffff >> (8 - tbl_index));
         acc_shifted = acc >> (9 + res_index - tbl_index);
         acc_bits    = acc_shifted[15:0] & acc_mask;
         ptr_bits    = ({8'h0, tbl_ptr} & {8'h0, ptr_mask[7:0]}) << 8;
         mux_addr    = acc_bits[15:0] | ptr_bits;
      end
   endfunction

   function signed [17:0] vol_q8 (input [7:0] v);
      begin
         case (v)
            8'd  0: vol_q8 =  18'sd0   ; 8'd  1: vol_q8 = -18'sd274 ; 8'd  2: vol_q8 = -18'sd274 ; 8'd  3: vol_q8 = -18'sd274 ;
            8'd  4: vol_q8 = -18'sd274 ; 8'd  5: vol_q8 = -18'sd274 ; 8'd  6: vol_q8 = -18'sd273 ; 8'd  7: vol_q8 = -18'sd273 ;
            8'd  8: vol_q8 = -18'sd272 ; 8'd  9: vol_q8 = -18'sd272 ; 8'd 10: vol_q8 = -18'sd270 ; 8'd 11: vol_q8 = -18'sd268 ;
            8'd 12: vol_q8 = -18'sd266 ; 8'd 13: vol_q8 = -18'sd261 ; 8'd 14: vol_q8 = -18'sd255 ; 8'd 15: vol_q8 = -18'sd246 ;
            8'd 16: vol_q8 = -18'sd233 ; 8'd 17: vol_q8 = -18'sd215 ; 8'd 18: vol_q8 = -18'sd189 ; 8'd 19: vol_q8 = -18'sd152 ;
            8'd 20: vol_q8 = -18'sd103 ; 8'd 21: vol_q8 = -18'sd38  ; 8'd 22: vol_q8 =  18'sd45  ; 8'd 23: vol_q8 =  18'sd147 ;
            8'd 24: vol_q8 =  18'sd269 ; 8'd 25: vol_q8 =  18'sd409 ; 8'd 26: vol_q8 =  18'sd567 ; 8'd 27: vol_q8 =  18'sd740 ;
            8'd 28: vol_q8 =  18'sd925 ; 8'd 29: vol_q8 =  18'sd1120; 8'd 30: vol_q8 =  18'sd1324; 8'd 31: vol_q8 =  18'sd1534;
            8'd 32: vol_q8 =  18'sd1749; 8'd 33: vol_q8 =  18'sd1969; 8'd 34: vol_q8 =  18'sd2193; 8'd 35: vol_q8 =  18'sd2419;
            8'd 36: vol_q8 =  18'sd2648; 8'd 37: vol_q8 =  18'sd2880; 8'd 38: vol_q8 =  18'sd3113; 8'd 39: vol_q8 =  18'sd3348;
            8'd 40: vol_q8 =  18'sd3585; 8'd 41: vol_q8 =  18'sd3823; 8'd 42: vol_q8 =  18'sd4063; 8'd 43: vol_q8 =  18'sd4304;
            8'd 44: vol_q8 =  18'sd4547; 8'd 45: vol_q8 =  18'sd4790; 8'd 46: vol_q8 =  18'sd5035; 8'd 47: vol_q8 =  18'sd5280;
            8'd 48: vol_q8 =  18'sd5527; 8'd 49: vol_q8 =  18'sd5775; 8'd 50: vol_q8 =  18'sd6024; 8'd 51: vol_q8 =  18'sd6273;
            8'd 52: vol_q8 =  18'sd6524; 8'd 53: vol_q8 =  18'sd6775; 8'd 54: vol_q8 =  18'sd7028; 8'd 55: vol_q8 =  18'sd7281;
            8'd 56: vol_q8 =  18'sd7535; 8'd 57: vol_q8 =  18'sd7789; 8'd 58: vol_q8 =  18'sd8045; 8'd 59: vol_q8 =  18'sd8301;
            8'd 60: vol_q8 =  18'sd8558; 8'd 61: vol_q8 =  18'sd8816; 8'd 62: vol_q8 =  18'sd9074; 8'd 63: vol_q8 =  18'sd9333;
            8'd 64: vol_q8 =  18'sd9592; 8'd 65: vol_q8 =  18'sd9853; 8'd 66: vol_q8 =  18'sd10114; 8'd 67: vol_q8 =  18'sd10375;
            8'd 68: vol_q8 =  18'sd10637; 8'd 69: vol_q8 =  18'sd10900; 8'd 70: vol_q8 =  18'sd11163; 8'd 71: vol_q8 =  18'sd11427;
            8'd 72: vol_q8 =  18'sd11692; 8'd 73: vol_q8 =  18'sd11957; 8'd 74: vol_q8 =  18'sd12222; 8'd 75: vol_q8 =  18'sd12488;
            8'd 76: vol_q8 =  18'sd12755; 8'd 77: vol_q8 =  18'sd13022; 8'd 78: vol_q8 =  18'sd13290; 8'd 79: vol_q8 =  18'sd13558;
            8'd 80: vol_q8 =  18'sd13827; 8'd 81: vol_q8 =  18'sd14096; 8'd 82: vol_q8 =  18'sd14365; 8'd 83: vol_q8 =  18'sd14635;
            8'd 84: vol_q8 =  18'sd14906; 8'd 85: vol_q8 =  18'sd15177; 8'd 86: vol_q8 =  18'sd15448; 8'd 87: vol_q8 =  18'sd15720;
            8'd 88: vol_q8 =  18'sd15992; 8'd 89: vol_q8 =  18'sd16265; 8'd 90: vol_q8 =  18'sd16538; 8'd 91: vol_q8 =  18'sd16812;
            8'd 92: vol_q8 =  18'sd17086; 8'd 93: vol_q8 =  18'sd17360; 8'd 94: vol_q8 =  18'sd17635; 8'd 95: vol_q8 =  18'sd17910;
            8'd 96: vol_q8 =  18'sd18186; 8'd 97: vol_q8 =  18'sd18462; 8'd 98: vol_q8 =  18'sd18738; 8'd 99: vol_q8 =  18'sd19015;
            8'd100: vol_q8 =  18'sd19292; 8'd101: vol_q8 =  18'sd19569; 8'd102: vol_q8 =  18'sd19847; 8'd103: vol_q8 =  18'sd20125;
            8'd104: vol_q8 =  18'sd20404; 8'd105: vol_q8 =  18'sd20683; 8'd106: vol_q8 =  18'sd20962; 8'd107: vol_q8 =  18'sd21242;
            8'd108: vol_q8 =  18'sd21522; 8'd109: vol_q8 =  18'sd21802; 8'd110: vol_q8 =  18'sd22083; 8'd111: vol_q8 =  18'sd22364;
            8'd112: vol_q8 =  18'sd22645; 8'd113: vol_q8 =  18'sd22926; 8'd114: vol_q8 =  18'sd23208; 8'd115: vol_q8 =  18'sd23491;
            8'd116: vol_q8 =  18'sd23773; 8'd117: vol_q8 =  18'sd24056; 8'd118: vol_q8 =  18'sd24339; 8'd119: vol_q8 =  18'sd24623;
            8'd120: vol_q8 =  18'sd24907; 8'd121: vol_q8 =  18'sd25191; 8'd122: vol_q8 =  18'sd25475; 8'd123: vol_q8 =  18'sd25760;
            8'd124: vol_q8 =  18'sd26045; 8'd125: vol_q8 =  18'sd26330; 8'd126: vol_q8 =  18'sd26616; 8'd127: vol_q8 =  18'sd26902;
            8'd128: vol_q8 =  18'sd27188; 8'd129: vol_q8 =  18'sd27474; 8'd130: vol_q8 =  18'sd27761; 8'd131: vol_q8 =  18'sd28048;
            8'd132: vol_q8 =  18'sd28335; 8'd133: vol_q8 =  18'sd28623; 8'd134: vol_q8 =  18'sd28910; 8'd135: vol_q8 =  18'sd29198;
            8'd136: vol_q8 =  18'sd29487; 8'd137: vol_q8 =  18'sd29775; 8'd138: vol_q8 =  18'sd30064; 8'd139: vol_q8 =  18'sd30353;
            8'd140: vol_q8 =  18'sd30643; 8'd141: vol_q8 =  18'sd30932; 8'd142: vol_q8 =  18'sd31222; 8'd143: vol_q8 =  18'sd31512;
            8'd144: vol_q8 =  18'sd31803; 8'd145: vol_q8 =  18'sd32093; 8'd146: vol_q8 =  18'sd32384; 8'd147: vol_q8 =  18'sd32675;
            8'd148: vol_q8 =  18'sd32967; 8'd149: vol_q8 =  18'sd33258; 8'd150: vol_q8 =  18'sd33550; 8'd151: vol_q8 =  18'sd33842;
            8'd152: vol_q8 =  18'sd34135; 8'd153: vol_q8 =  18'sd34427; 8'd154: vol_q8 =  18'sd34720; 8'd155: vol_q8 =  18'sd35013;
            8'd156: vol_q8 =  18'sd35306; 8'd157: vol_q8 =  18'sd35600; 8'd158: vol_q8 =  18'sd35893; 8'd159: vol_q8 =  18'sd36187;
            8'd160: vol_q8 =  18'sd36481; 8'd161: vol_q8 =  18'sd36776; 8'd162: vol_q8 =  18'sd37070; 8'd163: vol_q8 =  18'sd37365;
            8'd164: vol_q8 =  18'sd37660; 8'd165: vol_q8 =  18'sd37956; 8'd166: vol_q8 =  18'sd38251; 8'd167: vol_q8 =  18'sd38547;
            8'd168: vol_q8 =  18'sd38843; 8'd169: vol_q8 =  18'sd39139; 8'd170: vol_q8 =  18'sd39435; 8'd171: vol_q8 =  18'sd39731;
            8'd172: vol_q8 =  18'sd40028; 8'd173: vol_q8 =  18'sd40325; 8'd174: vol_q8 =  18'sd40622; 8'd175: vol_q8 =  18'sd40920;
            8'd176: vol_q8 =  18'sd41217; 8'd177: vol_q8 =  18'sd41515; 8'd178: vol_q8 =  18'sd41813; 8'd179: vol_q8 =  18'sd42111;
            8'd180: vol_q8 =  18'sd42409; 8'd181: vol_q8 =  18'sd42708; 8'd182: vol_q8 =  18'sd43006; 8'd183: vol_q8 =  18'sd43305;
            8'd184: vol_q8 =  18'sd43605; 8'd185: vol_q8 =  18'sd43904; 8'd186: vol_q8 =  18'sd44203; 8'd187: vol_q8 =  18'sd44503;
            8'd188: vol_q8 =  18'sd44803; 8'd189: vol_q8 =  18'sd45103; 8'd190: vol_q8 =  18'sd45403; 8'd191: vol_q8 =  18'sd45704;
            8'd192: vol_q8 =  18'sd46004; 8'd193: vol_q8 =  18'sd46305; 8'd194: vol_q8 =  18'sd46606; 8'd195: vol_q8 =  18'sd46907;
            8'd196: vol_q8 =  18'sd47209; 8'd197: vol_q8 =  18'sd47510; 8'd198: vol_q8 =  18'sd47812; 8'd199: vol_q8 =  18'sd48114;
            8'd200: vol_q8 =  18'sd48416; 8'd201: vol_q8 =  18'sd48718; 8'd202: vol_q8 =  18'sd49020; 8'd203: vol_q8 =  18'sd49323;
            8'd204: vol_q8 =  18'sd49626; 8'd205: vol_q8 =  18'sd49929; 8'd206: vol_q8 =  18'sd50232; 8'd207: vol_q8 =  18'sd50535;
            8'd208: vol_q8 =  18'sd50839; 8'd209: vol_q8 =  18'sd51142; 8'd210: vol_q8 =  18'sd51446; 8'd211: vol_q8 =  18'sd51750;
            8'd212: vol_q8 =  18'sd52054; 8'd213: vol_q8 =  18'sd52358; 8'd214: vol_q8 =  18'sd52663; 8'd215: vol_q8 =  18'sd52968;
            8'd216: vol_q8 =  18'sd53272; 8'd217: vol_q8 =  18'sd53577; 8'd218: vol_q8 =  18'sd53882; 8'd219: vol_q8 =  18'sd54188;
            8'd220: vol_q8 =  18'sd54493; 8'd221: vol_q8 =  18'sd54799; 8'd222: vol_q8 =  18'sd55105; 8'd223: vol_q8 =  18'sd55410;
            8'd224: vol_q8 =  18'sd55717; 8'd225: vol_q8 =  18'sd56023; 8'd226: vol_q8 =  18'sd56329; 8'd227: vol_q8 =  18'sd56636;
            8'd228: vol_q8 =  18'sd56942; 8'd229: vol_q8 =  18'sd57249; 8'd230: vol_q8 =  18'sd57556; 8'd231: vol_q8 =  18'sd57863;
            8'd232: vol_q8 =  18'sd58171; 8'd233: vol_q8 =  18'sd58478; 8'd234: vol_q8 =  18'sd58786; 8'd235: vol_q8 =  18'sd59094;
            8'd236: vol_q8 =  18'sd59402; 8'd237: vol_q8 =  18'sd59710; 8'd238: vol_q8 =  18'sd60018; 8'd239: vol_q8 =  18'sd60326;
            8'd240: vol_q8 =  18'sd60635; 8'd241: vol_q8 =  18'sd60943; 8'd242: vol_q8 =  18'sd61252; 8'd243: vol_q8 =  18'sd61561;
            8'd244: vol_q8 =  18'sd61870; 8'd245: vol_q8 =  18'sd62180; 8'd246: vol_q8 =  18'sd62489; 8'd247: vol_q8 =  18'sd62799;
            8'd248: vol_q8 =  18'sd63108; 8'd249: vol_q8 =  18'sd63418; 8'd250: vol_q8 =  18'sd63728; 8'd251: vol_q8 =  18'sd64038;
            8'd252: vol_q8 =  18'sd64348; 8'd253: vol_q8 =  18'sd64659; 8'd254: vol_q8 =  18'sd64969; 8'd255: vol_q8 =  18'sd65280;
         endcase
      end
   endfunction

   (* ramstyle = "M10K" *) reg signed [17:0] vol_rom [0:255];
   integer vi;
   initial begin
      for (vi = 0; vi < 256; vi = vi + 1)
         vol_rom[vi] = vol_q8(vi[7:0]);
   end

   reg signed [17:0] osc_vol_s;
   always @(posedge CLK_14M) begin
      osc_vol_s <= vol_rom[cur_vol];
   end

   wire signed [7:0]  sample_s   = $signed(sample_data_in ^ 8'h80);
   wire signed [25:0] osc_prod_s = (sample_s * osc_vol_s) + 26'sd128;
   wire signed [15:0] osc_out_s  = osc_prod_s[23:8];

   assign addr_out = {cur_tsize[6],
                      mux_addr(acc_masked,
                               cur_tptr,
                               cur_tsize[5:3],
                               cur_tsize[2:0])};

   always @(*) begin
      case (reg_addr[7:5])
         3'd0: data_out = rd_f0;
         3'd1: data_out = rd_f1;
         3'd2: data_out = rd_vol;
         3'd3: data_out = rd_sdata;
         3'd4: data_out = rd_tptr;
         3'd5: data_out = r_control[reg_addr[4:0]];
         3'd6: data_out = {1'b1, rd_tsize[6:0]};
         3'd7: begin
            case (reg_addr[4:0])
               5'h00:   data_out = {~oir_active, 1'b1, oir_osc, 1'b1};
               5'h01:   data_out = {2'b11, oscs_enabled, 1'b1};
               5'h02:   data_out = 8'h80;
               default: data_out = 8'hFF;
            endcase
         end
      endcase
   end

   wire       was_halted      = r_control[current_osc][0];
   wire [1:0] mode            = r_control[current_osc][2:1];
   wire       even_osc        = ~current_osc[0];
   wire       partner_swapped = r_control[partner_osc][0] && (r_control[partner_osc][2:1] == 2'd3);

   wire       am_vol_wr       = osc_en_d && !scan_off && !refreshing && !was_halted &&
                                (sample_data_in != 8'h00) && (mode == 2'd2) && !even_osc &&
                                (current_osc != 5'd31) && !r_control[next_osc][0];
   wire       sync_zero_acc   = osc_en_d && !scan_off && !refreshing && !was_halted &&
                                (sample_data_in != 8'h00) && acc_wrapped && (mode == 2'd2) && even_osc;

   always @(*) begin
      we_f0     = 1'b0;
      we_f1     = 1'b0;
      we_vol    = 1'b0;
      we_sdata  = 1'b0;
      we_tptr   = 1'b0;
      we_tsize  = 1'b0;
      we_acc    = 1'b0;
      waddr_vol = reg_addr[4:0];
      wdata_vol = reg_data_in;
      wdata_acc = acc_next;

      if (!reset) begin
         if (osc_en_d && !scan_off && !refreshing) begin
            if (sample_data_in != 8'h00)
               we_sdata = 1'b1;
            if (!was_halted && !sync_zero_acc)
               we_acc = 1'b1;
            if (am_vol_wr) begin
               we_vol    = 1'b1;
               waddr_vol = next_osc;
               wdata_vol = sample_data_in;
            end
         end

         if (host_en && wr) begin
            case (reg_addr[7:5])
               3'd0: we_f0    = 1'b1;
               3'd1: we_f1    = 1'b1;
               3'd2: begin
                  we_vol    = 1'b1;
                  waddr_vol = reg_addr[4:0];
                  wdata_vol = reg_data_in;
               end
               3'd4: we_tptr  = 1'b1;
               3'd6: we_tsize = 1'b1;
               default: ;
            endcase
         end
      end
   end

   integer i;
   reg     ended;
   reg     will_be_halted;
   reg     next_irq_pend;

   always @(posedge CLK_14M) begin
      round_end <= 1'b0;

      if (osc_prep && !scan_off && !refreshing) begin
         if (prevhalt[current_osc] && r_control[current_osc][1])
            v_acc[current_osc] <= 1'b0;
         prevhalt[current_osc] <= r_control[current_osc][0];
      end

      if (osc_en_d) begin
         oir_just_presented <= 1'b0;

         if (!scan_off) begin
            if (!refreshing) begin
               ca <= r_control[current_osc][7:4];

               if (sample_data_in != 8'h00)
                  v_sdata[current_osc] <= 1'b1;

               ended = 1'b0;
               will_be_halted = was_halted;

               if (!was_halted) begin
                  if (sample_data_in == 8'h00) begin
                     sound_out    <= 16'h0000;
                     voice_active <= 1'b0;
                  end else if (mode == 2'd2 && !even_osc) begin
                     sound_out    <= 16'h0000;
                     voice_active <= 1'b0;
                     if (current_osc != 5'd31 && !r_control[next_osc][0])
                        v_vol[next_osc] <= 1'b1;
                  end else begin
                     sound_out    <= osc_out_s;
                     voice_active <= 1'b1;
                  end

                  if (sample_data_in == 8'h00) begin
                     v_acc[current_osc]        <= 1'b1;
                     r_control[current_osc][0] <= 1'b1;
                     ended          = 1'b1;
                     will_be_halted = 1'b1;
                  end else if (acc_wrapped) begin
                     v_acc[current_osc] <= 1'b1;
                     ended = 1'b1;
                     case (mode)
                        2'd1: begin
                           if (!even_osc || !partner_swapped) begin
                              r_control[current_osc][0] <= 1'b1;
                              will_be_halted = 1'b1;
                           end
                        end
                        2'd2: begin
                           if (even_osc) begin
                              v_acc[current_osc] <= 1'b0;
                              v_acc[partner_osc] <= 1'b0;
                           end
                        end
                        2'd3: begin
                           r_control[current_osc][0] <= 1'b1;
                           will_be_halted = 1'b1;
                        end
                        default: ;
                     endcase
                  end else begin
                     v_acc[current_osc] <= 1'b1;
                  end
               end else begin
                  sound_out    <= 16'h0000;
                  voice_active <= 1'b0;
                  ended        = (sample_data_in == 8'h00);
                  if (even_osc && partner_swapped && (sample_data_in != 8'h00)) begin
                     r_control[current_osc][0] <= 1'b0;
                     will_be_halted = 1'b0;
                  end
               end

               next_irq_pend = irq_pending[current_osc];
               if (ended) begin
                  if (r_control[current_osc][3])
                     next_irq_pend = 1'b1;
                  if (even_osc && (mode == 2'd3) && will_be_halted)
                     r_control[partner_osc][0] <= 1'b0;
               end
               irq_pending[current_osc] <= next_irq_pend;

               if (next_irq_pend && !oir_active) begin
                  oir_osc            <= current_osc;
                  oir_active         <= 1'b1;
                  oir_just_presented <= 1'b1;
               end

               if (current_osc == oscs_enabled) begin
                  refreshing      <= 1'b1;
                  current_refresh <= 1'b0;
                  current_osc     <= IDLE_SCAN;
               end else begin
                  current_osc <= next_osc;
                  if (next_osc == 5'd0)
                     round_end <= 1'b1;
               end
            end else begin
               sound_out    <= 16'h0000;
               voice_active <= 1'b0;
               if (current_refresh) begin
                  round_end       <= 1'b1;
                  refreshing      <= 1'b0;
                  current_refresh <= 1'b0;
                  current_osc     <= 5'd0;
               end else begin
                  current_refresh <= 1'b1;
                  current_osc     <= IDLE_SCAN + 5'd1;
               end
            end
         end else begin
            sound_out    <= 16'h0000;
            voice_active <= 1'b0;
         end
      end

      if (host_en) begin
         if (wr) begin
            case (reg_addr[7:5])
               3'd0: v_f0[reg_addr[4:0]]    <= 1'b1;
               3'd1: v_f1[reg_addr[4:0]]    <= 1'b1;
               3'd2: v_vol[reg_addr[4:0]]   <= 1'b1;
               3'd3: ;
               3'd4: v_tptr[reg_addr[4:0]]  <= 1'b1;
               3'd5: begin
                  r_control[reg_addr[4:0]]   <= reg_data_in;
                  irq_pending[reg_addr[4:0]] <= 1'b0;
               end
               3'd6: v_tsize[reg_addr[4:0]] <= 1'b1;
               3'd7: begin
                  if (reg_addr[4:0] == 5'h01) begin
                     oscs_enabled <= reg_data_in[5:1];
                     scan_off     <= 1'b0;
                     if (scan_off || refreshing) begin
                        if (current_osc == reg_data_in[5:1]) begin
                           refreshing      <= 1'b1;
                           current_refresh <= 1'b0;
                           current_osc     <= IDLE_SCAN;
                        end else begin
                           refreshing      <= 1'b0;
                           current_refresh <= 1'b0;
                           current_osc     <= next_osc;
                           if (next_osc == 5'd0)
                              round_end <= 1'b1;
                        end
                     end
                  end
               end
            endcase
         end else begin
            if (reg_addr == 8'hE0 && oir_active && !oir_just_presented) begin
               irq_pending[oir_osc] <= 1'b0;
               oir_active           <= 1'b0;
            end
         end
      end

      if (reset) begin
         current_osc        <= IDLE_SCAN;
         oscs_enabled       <= 5'd0;
         refreshing         <= 1'b1;
         current_refresh    <= 1'b0;
         scan_off           <= 1'b1;
         v_f0               <= 32'd0;
         v_f1               <= 32'd0;
         v_vol              <= 32'd0;
         v_sdata            <= 32'd0;
         v_tptr             <= 32'd0;
         v_tsize            <= 32'd0;
         v_acc              <= 32'd0;
         for (i = 0; i < 32; i = i + 1) begin
            r_control[i]    <= 8'h01;
         end
         prevhalt           <= 32'hFFFF_FFFF;
         irq_pending        <= 32'd0;
         oir_osc            <= 5'h1F;
         oir_active         <= 1'b0;
         oir_just_presented <= 1'b0;
         sound_out          <= 16'h0000;
         ca                 <= 4'd0;
         voice_active       <= 1'b0;
         round_end          <= 1'b0;
      end
   end
endmodule
