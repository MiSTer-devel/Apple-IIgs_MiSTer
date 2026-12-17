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
    input [1:0]       audio_mode,
    input [7:0]       adc_data);

   wire [16:0]       doc_addr_out;
   wire [15:0]       ram_addr;
   wire [15:0]       glu_addr_out;
   wire [15:0]       glu_exec_addr;
   wire [7:0]        glu_data_in;
   wire [7:0]        glu_data_out;
   wire [7:0]        ram_data_out;
   wire [7:0]        doc_data_out;
   wire              doc_host_en;
   wire              ram_wr;
   wire              doc_wr;
   wire              ram_select;
   wire              exec_ram_select;
   wire              osc_en;
   wire              glu_en;
   wire [15:0]       doc_sound_out;
   wire              doc_voice_active;
   wire              doc_round_end;
   wire [3:0]        glu_volume;
   wire [15:0]       iir_sound_out_l;
   wire [15:0]       iir_sound_out_r;

   assign glu_data_in = exec_ram_select ? ram_data_out : doc_data_out;
   assign ram_addr    = osc_en ? doc_addr_out[15:0] : glu_exec_addr;

   reg osc_en_d, osc_en_d2, osc_en_d3, osc_en_d4;
   always @(posedge CLK_14M) begin
      osc_en_d  <= osc_en;
      osc_en_d2 <= osc_en_d;
      osc_en_d3 <= osc_en_d2;
      osc_en_d4 <= osc_en_d3;
   end

   // Per-round / per-channel sample-and-hold accumulation:
   // Eliminates the up to 11.3x (21 dB) loudness swing across $E1 oscillator counts
   // and removes zero-stuffed TDM pulse-train carrier energy above the round rate.
   // Note: es5503 registers sound_out, ca, voice_active, and round_end on osc_en_d,
   // so all four outputs are valid and aligned on osc_en_d2.
   reg signed [21:0] acc_ch0;
   reg signed [21:0] acc_ch1;
   reg signed [21:0] held_ch0;
   reg signed [21:0] held_ch1;
   reg               round_ca0_seen;
   reg               round_ca1_seen;
   reg               mono_mirror;
   reg        [7:0]  stereo_hold_cnt;

   wire signed [21:0] slot_sample = {{6{doc_sound_out[15]}}, doc_sound_out};
   wire               slot_is_ch1 = doc_voice_active &&  ca[0];
   wire               slot_is_ch0 = doc_voice_active && !ca[0];
   wire signed [21:0] next_ch1    = acc_ch1 + (slot_is_ch1 ? slot_sample : 22'sd0);
   wire signed [21:0] next_ch0    = acc_ch0 + (slot_is_ch0 ? slot_sample : 22'sd0);
   wire               next_seen1  = round_ca1_seen | slot_is_ch1;
   wire               next_seen0  = round_ca0_seen | slot_is_ch0;

   always @(posedge CLK_14M) begin
      if (reset) begin
         acc_ch0         <= 22'sd0;
         acc_ch1         <= 22'sd0;
         held_ch0        <= 22'sd0;
         held_ch1        <= 22'sd0;
         round_ca0_seen  <= 1'b0;
         round_ca1_seen  <= 1'b0;
         mono_mirror     <= 1'b1;
         stereo_hold_cnt <= 8'd0;
      end else if (osc_en_d2) begin
         if (doc_round_end) begin
            held_ch0       <= next_ch0;
            held_ch1       <= next_ch1;
            acc_ch0        <= 22'sd0;
            acc_ch1        <= 22'sd0;
            if (next_seen1) begin
               // CA0=1 (Left) is exclusively used by stereo IIgs software: engage
               // stereo immediately and hold across brief CA0=0-only note gaps.
               mono_mirror     <= 1'b0;
               stereo_hold_cnt <= 8'd160;
            end else if (next_seen0) begin
               if (stereo_hold_cnt != 8'd0) begin
                  stereo_hold_cnt <= stereo_hold_cnt - 8'd1;
                  mono_mirror     <= 1'b0;
               end else begin
                  mono_mirror     <= 1'b1;
               end
            end
            round_ca0_seen <= 1'b0;
            round_ca1_seen <= 1'b0;
         end else begin
            acc_ch0        <= next_ch0;
            acc_ch1        <= next_ch1;
            round_ca0_seen <= next_seen0;
            round_ca1_seen <= next_seen1;
         end
      end
   end

   function [15:0] clamp16_shr2(input signed [21:0] v);
      reg signed [21:0] s;
      begin
         s = v >>> 2;
         if (s > 22'sd32767)       clamp16_shr2 = 16'sh7FFF;
         else if (s < -22'sd32768) clamp16_shr2 = 16'sh8000;
         else                      clamp16_shr2 = s[15:0];
      end
   endfunction

   // audio_mode: 0 = Auto (Stereo/Mono), 1 = Stereo Card, 2 = Mono (Stock IIgs)
   wire               use_mono    = (audio_mode == 2'd2) || ((audio_mode == 2'd0) && mono_mirror);
   wire signed [21:0] mix_l_22    = use_mono ? (held_ch0 + held_ch1) : held_ch1;
   wire signed [21:0] mix_r_22    = use_mono ? (held_ch0 + held_ch1) : held_ch0;
   wire [15:0]        doc_sound_l = clamp16_shr2(mix_l_22);
   wire [15:0]        doc_sound_r = clamp16_shr2(mix_r_22);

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

   // $C030 Apple II speaker 14.318 MHz sub-period boxcar integrator + 1-pole AC high-pass filter
   // (~17.4 Hz @ 894.886 kHz, tau = 9.15 ms): integrates speaker_state on every CLK_14M tick so
   // narrow <16-tick RMW/PWM speaker pulses are never aliased between osc_en strobes, while steady
   // DC (0 or 1) still decays cleanly to exact 0.
   localparam signed [29:0] SPK_STEP_Q13 = 30'sd67108864; // 16 << 22 == 8192 << 13 (+-4096 swing)
   localparam signed [29:0] SPK_MAX_Q13  = 30'sd67100672; // 8191 << 13
   localparam signed [29:0] SPK_MIN_Q13  = -30'sd67108864;

   reg        [4:0]  spk_hi_acc;
   reg        [4:0]  spk_prev_hi;
   reg signed [29:0] spk_hp;
   wire       [4:0]  spk_cur_hi = spk_hi_acc + {4'd0, speaker_state};
   wire signed [29:0] spk_leak  = (spk_hp > 30'sd0) ? ((spk_hp + 30'sd8191) >>> 13) :
                                  (spk_hp < 30'sd0) ? -(((-spk_hp) + 30'sd8191) >>> 13) : 30'sd0;
   wire signed [5:0]  spk_delta = $signed({1'b0, spk_cur_hi}) - $signed({1'b0, spk_prev_hi});
   wire signed [29:0] spk_step  = {{2{spk_delta[5]}}, spk_delta, 22'd0};
   wire signed [30:0] spk_sum   = $signed({spk_hp[29], spk_hp}) -
                                  $signed({spk_leak[29], spk_leak}) +
                                  $signed({spk_step[29], spk_step});

   always @(posedge CLK_14M) begin
      if (reset) begin
         vol_rc      <= {vol_q15(glu_volume), 14'd0};
         spk_hi_acc  <= 5'd0;
         spk_prev_hi <= speaker_state ? 5'd16 : 5'd0;
         spk_hp      <= 30'sd0;
      end else if (osc_en) begin
         vol_rc      <= vol_next[29:0];
         spk_hi_acc  <= 5'd0;
         spk_prev_hi <= spk_cur_hi;
         if (spk_sum > $signed({1'b0, SPK_MAX_Q13}))
            spk_hp <= SPK_MAX_Q13;
         else if (spk_sum < $signed({1'b1, SPK_MIN_Q13}))
            spk_hp <= SPK_MIN_Q13;
         else
            spk_hp <= spk_sum[29:0];
      end else begin
         spk_hi_acc <= spk_cur_hi;
      end
   end

   wire [15:0]        vol_gain   = vol_rc[29:14];
   wire signed [19:0] speaker_ac = {{3{spk_hp[29]}}, spk_hp[29:13]};

   // Post-IIR gain 2.25x ((x <<< 1) + (x >>> 2)) * pre-IIR 0.25x = 9/16 (0.5625x) per voice,
   // completely invariant to $E1 oscs_enabled, with zero extra DSP multipliers.
   wire signed [19:0] iir_l_ext  = $signed({{4{iir_sound_out_l[15]}}, iir_sound_out_l});
   wire signed [19:0] iir_r_ext  = $signed({{4{iir_sound_out_r[15]}}, iir_sound_out_r});
   wire signed [19:0] doc_post_l = (iir_l_ext <<< 1) + (iir_l_ext >>> 2);
   wire signed [19:0] doc_post_r = (iir_r_ext <<< 1) + (iir_r_ext >>> 2);

   wire signed [19:0] raw_l      = doc_post_l + speaker_ac;
   wire signed [19:0] raw_r      = doc_post_r + speaker_ac;

   wire signed [36:0] scaled_l   = raw_l * $signed({1'b0, vol_gain});
   wire signed [36:0] scaled_r   = raw_r * $signed({1'b0, vol_gain});
   wire signed [21:0] post_l     = scaled_l[36:15];
   wire signed [21:0] post_r     = scaled_r[36:15];

   assign sound_out_l = (post_l > 22'sd32767)  ? 16'sh7FFF :
                        (post_l < -22'sd32768) ? 16'sh8000 : post_l[15:0];
   assign sound_out_r = (post_r > 22'sd32767)  ? 16'sh7FFF :
                        (post_r < -22'sd32768) ? 16'sh8000 : post_r[15:0];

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
      .osc_en(glu_en),
      .ram_access(ram_select),
      .exec_ram(exec_ram_select),
      .host_data_out(host_data_out),
      .sound_addr(glu_addr_out),
      .exec_addr(glu_exec_addr),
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
      .reg_addr(glu_exec_addr[7:0]),
      .reg_data_in(glu_data_out),
      .sample_data_in(ram_data_out),
      .adc_data(adc_data),
      .data_out(doc_data_out),
      .addr_out(doc_addr_out),
      .sound_out(doc_sound_out),
      .ca(ca),
      .voice_active(doc_voice_active),
      .round_end(doc_round_end),
      .irq(irq),
      .osc_en(osc_en),
      .glu_en(glu_en));

   wire iir_ce = osc_en_d3 | osc_en_d4;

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
