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
    output            osc_en
    );

   reg [4:0]  oscs_enabled;
   reg [4:0]  current_osc;
   reg        refreshing;
   reg        current_refresh;

   reg [7:0]  r_freq_low    [31:0];
   reg [7:0]  r_freq_high   [31:0];
   reg [7:0]  r_volume      [31:0];
   reg [7:0]  r_sample_data [31:0];
   reg [7:0]  r_table_ptr   [31:0];
   reg [7:0]  r_control     [31:0];
   reg [7:0]  r_table_size  [31:0];

   reg [23:0] accumulator   [31:0];
   reg [31:0] prevhalt;
   reg [31:0] irq_pending;
   reg [4:0]  oir_osc;
   reg        oir_active;

   reg [2:0]  clk_phase;
   reg        osc_en_d;

   wire [4:0] next_osc = current_osc + 5'd1;
   wire [4:0] partner_osc = current_osc ^ 5'd1;
   wire       osc_prep = (clk_phase == 3'b110) & clk_7M_en;
   assign     osc_en   = (clk_phase == 3'b111) & clk_7M_en;
   assign     irq      = oir_active;

   always @(posedge CLK_14M) begin
      osc_en_d <= osc_en;
      if (clk_7M_en)
         clk_phase <= reset ? 3'b000 : clk_phase + 3'b001;
   end

   wire [23:0] top_mask    = 24'hFF_FFFF >> (3'd7 - r_table_size[current_osc][2:0]);
   wire [23:0] acc_masked  = accumulator[current_osc] & top_mask;
   wire [24:0] acc_sum     = {1'b0, acc_masked} +
                             {9'b0, r_freq_high[current_osc], r_freq_low[current_osc]};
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

   assign addr_out = {r_table_size[current_osc][6],
                      mux_addr(acc_masked,
                               r_table_ptr[current_osc],
                               r_table_size[current_osc][5:3],
                               r_table_size[current_osc][2:0])};

   always @(*) begin
      case (reg_addr[7:5])
         3'd0: data_out = r_freq_low[reg_addr[4:0]];
         3'd1: data_out = r_freq_high[reg_addr[4:0]];
         3'd2: data_out = r_volume[reg_addr[4:0]];
         3'd3: data_out = r_sample_data[reg_addr[4:0]];
         3'd4: data_out = r_table_ptr[reg_addr[4:0]];
         3'd5: data_out = r_control[reg_addr[4:0]];
         3'd6: data_out = {1'b1, r_table_size[reg_addr[4:0]][6:0]};
         3'd7: begin
            case (reg_addr[1:0])
               2'd0: data_out = {~oir_active, 1'b1, oir_osc, 1'b1};
               2'd1: data_out = {2'b11, oscs_enabled, 1'b1};
               2'd2: data_out = 8'h80;
               2'd3: data_out = 8'hFF;
            endcase
         end
      endcase
   end

   wire       was_halted      = r_control[current_osc][0];
   wire [1:0] mode            = r_control[current_osc][2:1];
   wire       even_osc        = ~current_osc[0];
   wire       partner_swapped = r_control[partner_osc][0] && (r_control[partner_osc][2:1] == 2'd3);

   integer i;
   reg     ended;
   reg     will_be_halted;
   reg     next_irq_pend;

   always @(posedge CLK_14M) begin
      round_end <= 1'b0;

      if (osc_prep && !refreshing) begin
         if (prevhalt[current_osc] && r_control[current_osc][1])
            accumulator[current_osc] <= 24'd0;
         prevhalt[current_osc] <= r_control[current_osc][0];
      end

      if (osc_en_d) begin
         if (!refreshing) begin
            ca <= r_control[current_osc][7:4];

            if (sample_data_in != 8'h00)
               r_sample_data[current_osc] <= sample_data_in;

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
                     r_volume[next_osc] <= sample_data_in;
               end else begin
                  sound_out    <= $signed(sample_data_in ^ 8'h80) *
                                  $signed({8'b0, r_volume[current_osc]});
                  voice_active <= 1'b1;
               end

               if (sample_data_in == 8'h00) begin
                  accumulator[current_osc]  <= acc_next;
                  r_control[current_osc][0] <= 1'b1;
                  ended          = 1'b1;
                  will_be_halted = 1'b1;
               end else if (acc_wrapped) begin
                  accumulator[current_osc] <= acc_next;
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
                           accumulator[current_osc] <= 24'd0;
                           accumulator[partner_osc] <= 24'd0;
                        end
                     end
                     2'd3: begin
                        r_control[current_osc][0] <= 1'b1;
                        will_be_halted = 1'b1;
                     end
                     default: ;
                  endcase
               end else begin
                  accumulator[current_osc] <= acc_next;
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
               oir_osc    <= current_osc;
               oir_active <= 1'b1;
            end
         end else begin
            voice_active <= 1'b0;
            if (current_refresh)
               round_end <= 1'b1;
         end

         if (current_osc == oscs_enabled && !refreshing) begin
            refreshing      <= 1'b1;
            current_refresh <= 1'b0;
         end else if (refreshing) begin
            if (current_refresh) begin
               refreshing  <= 1'b0;
               current_osc <= 5'd0;
            end else begin
               current_refresh <= 1'b1;
            end
         end else begin
            current_osc <= next_osc;
         end
      end

      if (host_en) begin
         if (wr) begin
            case (reg_addr[7:5])
               3'd0: r_freq_low[reg_addr[4:0]]  <= reg_data_in;
               3'd1: r_freq_high[reg_addr[4:0]] <= reg_data_in;
               3'd2: r_volume[reg_addr[4:0]]    <= reg_data_in;
               3'd3: ;
               3'd4: r_table_ptr[reg_addr[4:0]] <= reg_data_in;
               3'd5: begin
                  r_control[reg_addr[4:0]]   <= reg_data_in;
                  irq_pending[reg_addr[4:0]] <= 1'b0;
               end
               3'd6: r_table_size[reg_addr[4:0]] <= reg_data_in;
               3'd7: begin
                  if (reg_addr[1:0] == 2'd1) begin
                     oscs_enabled    <= reg_data_in[5:1];
                     refreshing      <= 1'b0;
                     current_refresh <= 1'b0;
                  end
               end
            endcase
         end else begin
            if (reg_addr[7:5] == 3'd7 && reg_addr[1:0] == 2'd0 && oir_active) begin
               irq_pending[oir_osc] <= 1'b0;
               oir_active           <= 1'b0;
            end
         end
      end

      if (reset) begin
         current_osc     <= 5'd0;
         oscs_enabled    <= 5'd0;
         refreshing      <= 1'b0;
         current_refresh <= 1'b0;
         for (i = 0; i < 32; i = i + 1) begin
            accumulator[i]   <= 24'd0;
            r_freq_low[i]    <= 8'h00;
            r_freq_high[i]   <= 8'h00;
            r_volume[i]      <= 8'h00;
            r_sample_data[i] <= 8'h80;
            r_table_ptr[i]   <= 8'h00;
            r_control[i]     <= 8'h01;
            r_table_size[i]  <= 8'h00;
         end
         prevhalt     <= 32'hFFFF_FFFF;
         irq_pending  <= 32'd0;
         oir_osc      <= 5'h1F;
         oir_active   <= 1'b0;
         sound_out    <= 16'h0000;
         ca           <= 4'd0;
         voice_active <= 1'b0;
         round_end    <= 1'b0;
      end
   end
endmodule
