`timescale 1ns/1ns

module sound
   (input             CLK_14M,
    input             clk_7M_en,
    input             ph0_en,
    input             select,
    input             reset,
    input             wr,
    input [1:0]       host_addr,
    input [7:0]       host_data_in,
    output [7:0]      host_data_out,
    output [15:0]     sound_out_l,
    output [15:0]     sound_out_r,
    output [3:0]      ca,
    output            irq,
    output            busy,
    input             speaker_state,
    input [1:0]       audio_mode);

   wire [16:0]       doc_addr_out;
   wire [15:0]       ram_addr;
   wire [15:0]       glu_addr_out;
   wire [7:0]        glu_data_in;
   wire [7:0]        glu_data_out;
   wire [7:0]        ram_data_out;
   wire [7:0]        doc_data_out;
   wire              doc_host_en;
   wire              ram_wr;
   wire              doc_wr;
   wire              ram_select;
   wire              osc_en;
   wire [15:0]       doc_sound_out;
   wire              doc_voice_active;
   wire              doc_round_end;
   wire [3:0]        glu_volume;
   wire [15:0]       iir_sound_out_l;
   wire [15:0]       iir_sound_out_r;

   assign glu_data_in = ram_select ? ram_data_out : doc_data_out;
   assign ram_addr    = osc_en ? doc_addr_out[15:0] : glu_addr_out;

   reg osc_en_d, osc_en_d2, osc_en_d3;
   always @(posedge CLK_14M) begin
      osc_en_d  <= osc_en;
      osc_en_d2 <= osc_en_d;
      osc_en_d3 <= osc_en_d2;
   end

   reg round_ca0_seen;
   reg round_ca1_seen;
   reg mono_mirror;
   always @(posedge CLK_14M) begin
      if (reset) begin
         round_ca0_seen <= 1'b0;
         round_ca1_seen <= 1'b0;
         mono_mirror    <= 1'b1;
      end else if (osc_en_d) begin
         if (doc_round_end) begin
            if (round_ca0_seen | round_ca1_seen)
               mono_mirror <= (round_ca0_seen ^ round_ca1_seen);
            round_ca0_seen <= 1'b0;
            round_ca1_seen <= 1'b0;
         end else if (doc_voice_active) begin
            if (ca[0])
               round_ca1_seen <= 1'b1;
            else
               round_ca0_seen <= 1'b1;
         end
      end
   end

   // audio_mode: 0 = Auto (Stereo/Mono), 1 = Stereo Card, 2 = Mono (Stock IIgs)
   wire use_mono = (audio_mode == 2'd2) || ((audio_mode == 2'd0) && mono_mirror);
   wire [15:0] doc_sound_l = (use_mono ||  ca[0]) ? doc_sound_out : 16'd0;
   wire [15:0] doc_sound_r = (use_mono || !ca[0]) ? doc_sound_out : 16'd0;

   function [15:0] vol_q15(input [3:0] v);
      begin
         case (v)
            4'd0:  vol_q15 = 16'd0;
            4'd1:  vol_q15 = 16'd1304;
            4'd2:  vol_q15 = 16'd1642;
            4'd3:  vol_q15 = 16'd2067;
            4'd4:  vol_q15 = 16'd2604;
            4'd5:  vol_q15 = 16'd3277;
            4'd6:  vol_q15 = 16'd4124;
            4'd7:  vol_q15 = 16'd5194;
            4'd8:  vol_q15 = 16'd6539;
            4'd9:  vol_q15 = 16'd8232;
            4'd10: vol_q15 = 16'd10370;
            4'd11: vol_q15 = 16'd13046;
            4'd12: vol_q15 = 16'd16416;
            4'd13: vol_q15 = 16'd20662;
            4'd14: vol_q15 = 16'd26052;
            4'd15: vol_q15 = 16'd32768;
         endcase
      end
   endfunction

   reg [29:0] vol_rc = {16'd16416, 14'd0};
   wire [29:0] vol_target = {vol_q15(glu_volume), 14'd0};
   wire signed [30:0] vol_diff = $signed({1'b0, vol_target}) - $signed({1'b0, vol_rc});
   wire signed [30:0] vol_step = (vol_diff + ((vol_diff > 0) ? 31'sd16383 : 31'sd0)) >>> 14;
   wire signed [30:0] vol_next = $signed({1'b0, vol_rc}) + vol_step;

   always @(posedge CLK_14M) begin
      if (osc_en)
         vol_rc <= vol_next[29:0];
   end

   wire [15:0] vol_gain = vol_rc[29:14];

   wire signed [18:0] speaker_raw = speaker_state ? 19'sd2048 : -19'sd2048;
   wire signed [18:0] raw_l = ($signed({{3{iir_sound_out_l[15]}}, iir_sound_out_l}) <<< 2) + speaker_raw;
   wire signed [18:0] raw_r = ($signed({{3{iir_sound_out_r[15]}}, iir_sound_out_r}) <<< 2) + speaker_raw;

   wire signed [35:0] scaled_l = raw_l * $signed({1'b0, vol_gain});
   wire signed [35:0] scaled_r = raw_r * $signed({1'b0, vol_gain});
   wire signed [20:0] post_l   = scaled_l[35:15];
   wire signed [20:0] post_r   = scaled_r[35:15];

   assign sound_out_l = (post_l > 21'sd32767)  ? 16'sh7FFF :
                        (post_l < -21'sd32768) ? 16'sh8000 : post_l[15:0];
   assign sound_out_r = (post_r > 21'sd32767)  ? 16'sh7FFF :
                        (post_r < -21'sd32768) ? 16'sh8000 : post_r[15:0];

   soundglu glu
     (.CLK_14M(CLK_14M),
      .clk_7M_en(clk_7M_en),
      .ph0_en(ph0_en),
      .reset(reset),
      .select(select),
      .wr(wr),
      .host_addr(host_addr),
      .host_data_in(host_data_in),
      .sound_data_in(glu_data_in),
      .osc_en(osc_en),
      .ram_access(ram_select),
      .host_data_out(host_data_out),
      .sound_addr(glu_addr_out),
      .sound_data_out(glu_data_out),
      .volume(glu_volume),
      .ram_wr(ram_wr),
      .doc_wr(doc_wr),
      .doc_host_en(doc_host_en),
      .busy(busy));

   syncram ram(
      .clk(CLK_14M),
      .we(ram_wr),
      .data_in(glu_data_out),
      .addr(ram_addr),
      .data_out(ram_data_out));

   es5503 doc(
      .CLK_14M(CLK_14M),
      .clk_7M_en(clk_7M_en),
      .reset(reset),
      .wr(doc_wr),
      .host_en(doc_host_en),
      .reg_addr(glu_addr_out[7:0]),
      .reg_data_in(glu_data_out),
      .sample_data_in(ram_data_out),
      .data_out(doc_data_out),
      .addr_out(doc_addr_out),
      .sound_out(doc_sound_out),
      .ca(ca),
      .voice_active(doc_voice_active),
      .round_end(doc_round_end),
      .irq(irq),
      .osc_en(osc_en));

   wire iir_ce = osc_en_d2 | osc_en_d3;

   // 10khz 1st + AA, fs=894886
   IIR_filter
     #(
       .use_params(1),
       .stereo(1),
       .coeff_x (0.00138604585989953941),
       .coeff_x0(3),
       .coeff_x1(3),
       .coeff_x2(1),
       .coeff_y0(-2.79476671867831694129),
       .coeff_y1( 2.61357669738641673618),
       .coeff_y2(-0.81781102634857016920))
   psg_iir
     (
      .cx(), .cx0(), .cx1(), .cx2(), .cy0(), .cy1(), .cy2(),
      .clk(CLK_14M),
      .reset(reset),
      .ce(iir_ce),
      .sample_ce(1'b1),
      .input_l(doc_sound_l),
      .input_r(doc_sound_r),
      .output_l(iir_sound_out_l),
      .output_r(iir_sound_out_r));

endmodule
