//============================================================================
//  Apple IIgs for MiSTer -- top level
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

`timescale 1ns / 1ps
// Debug instrumentation for the 14.3 wedge hunt (pixel overlay + ddr_trace).
// NOTE: qsf VERILOG_MACRO does not reach SystemVerilog synthesis in this
// Quartus -- uncomment here to enable. DEPLOY TO /media/fat/Apple-IIgs.rbf
// (the SD ROOT): Main resolves MGL <rbf> from the root before _Computer/.
//`define DEBUG_PIXEL_OVERLAY 1
//`define DEBUG_DDR_TRACE 1
/*============================================================================
===========================================================================*/

module emu
(
	`include "sys/emu_ports.vh"
);

///////// Default values for ports not used in this core /////////

// Live LTC2308 48 kHz A/D audio digitizer input for ES5503 DOC register $E2
// (SoundSmith / FutureSound / AudioZap; defaults to 8'h80 silence when no ADC board is connected).
wire        adc_sync;
wire [11:0] adc_raw12;

ltc2308 #(.NUM_CH(1), .ADC_RATE(48000), .CLK_RATE(28636363)) adc_inst (
	.reset(reset),
	.clk(clk_vid),
	.ADC_BUS(ADC_BUS),
	.dout_sync(adc_sync),
	.dout(adc_raw12)
);

reg  [2:0] adc_sync_s = 3'd0;
reg  [2:0] adc_good_cnt = 3'd0;
reg        adc_active = 1'b0;
reg  [7:0] adc_sample_8 = 8'h80;
always @(posedge clk_sys) begin
	if (cold_reset) begin
		adc_sync_s   <= 3'd0;
		adc_good_cnt <= 3'd0;
		adc_active   <= 1'b0;
		adc_sample_8 <= 8'h80;
	end else begin
		adc_sync_s <= {adc_sync_s[1:0], adc_sync};
		if (adc_sync_s[2] ^ adc_sync_s[1]) begin
			adc_sample_8 <= adc_raw12[11:4];
			if (adc_raw12 != 12'h000 && adc_raw12 != 12'hFFF) begin
				if (adc_good_cnt == 3'd3)
					adc_active <= 1'b1;
				else
					adc_good_cnt <= adc_good_cnt + 3'd1;
			end else begin
				adc_good_cnt <= 3'd0;
			end
		end
	end
end
wire [7:0] doc_adc_data = adc_active ? adc_sample_8 : 8'h80;

assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
`ifdef DEBUG_DDR_TRACE
// DDRAM is driven by the ddr_trace debug recorder (instantiated near the
// memory bridge). wickerwaka's technique (github.com/wickerwaka/ddr_trace):
// on-change signal records stream to HPS DDR3 at 0x30000000; read via
// /dev/mem over SSH, decode offline with trace2vcd.py.
`else
// DDRAM carries the Uthernet II card's W5100 memory window (rtl/uthernet2.sv).
assign DDRAM_CLK = clk_sys;
`endif

assign VGA_F1 = 0;
assign VGA_SCALER = 0;
assign VGA_DISABLE = 0;

assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

assign AUDIO_S = 1;
// AUDIO_R now comes from iigs module (was hardcoded to 0)
assign AUDIO_MIX = 1;

assign LED_DISK = 0;
assign LED_POWER = 0;
assign LED_USER = 0;
assign BUTTONS = 0;

//////////////////////////////////////////////////////////////////

// Video settings (P3). They change the monitor picture, not the machine, so
// they act at once. VIDEO_ARX/ARY come from video_freak (video out block).
wire [1:0] ar    = status[122:121];
wire [1:0] scale = status[32:31];
wire       vcrop = status[33];
wire [2:0] sfx   = status[36:34];          // 0 None, 1 HQ2x, 2-4 CRT 25/50/75%
wire [2:0] sl    = sfx ? sfx - 3'd1 : 3'd0;
// Super Hi-Res frames run at 16.36 MHz (rtl/video_geom.sv), 7 CLK_VIDEO
// clocks a pixel, so Fx, HQ2x and gamma work in every mode.
wire       shr_frame;
wire       scandoubler = forced_scandoubler || (sfx != 3'd0);
assign VGA_SL = sl[1:0];
wire [21:0] gamma_bus;

`include "build_id.v" 
localparam CONF_STR = {
	"Apple-IIgs;UART115200:57600:38400:19200:9600:4800:2400:1200:300;",
	"-;",
	"S0,HDVPO 2MGISOIMG;",
	"S1,HDVPO 2MGISOIMG;",
	"S2,WOZPO 2MGDSK,WOZ 3.5 D1;",
	"S5,WOZPO 2MGDSK,WOZ 3.5 D2;",
	"S3,WOZDSKDO PO NIB2MG,WOZ 5.25 D1;",
	"S6,WOZDSKDO PO NIB2MG,WOZ 5.25 D2;",
	"-;",
	"O[14:12],CPU Speed,2.8 MHz (Std),3.6 MHz,4.8 MHz,7.2 MHz,14.3 MHz;",
	"P1,Accelerator;",
	"P1-;",
	"P1O[16:15],Card,ZipGS,TransWarp GS,None (OSD speed only);",
	"H0P1O[17],Speaker Delay,Enabled,Disabled;",
	"H0P1O[18],Joystick Delay,Enabled,Disabled;",
	"H0P1O[20],Counter Delay,Enabled,Disabled;",
	"H0P1O[19],Sync to Sys 1MHz (CPS),Off,On;",
	"P1O[23],AppleTalk/IRQ Delay,Enabled,Disabled;",
	"h0P1O[24],Startup Graphics,On,Off;",
	"h0P1O[25],Startup Sound,On,Off;",
	"P2,System;",
	"P2-;",
	"P2O[11],ROM Version,ROM1,ROM3;",
	"P2O[55:53],Fast RAM,8 MB (Std),4 MB,1.25 MB,1 MB (ROM3),256 KB (ROM1);",
	"P2O[10],Force Self Test,OFF,ON;",
	"P2O[44:43],Audio Output,Auto (Stereo/Mono),Stereo Card,Mono (Stock IIgs);",
	"P2O[62],Gameport,2 Joysticks,2 Paddles;",
	"P2O[71:70],User Port,MT32-pi,SNAC Joy 1,SNAC Joy 2;",
	"P2-;",
	"P2S7,HDVPO 2MGISOIMG,Hard Disk 3;",
	"P2S8,HDVPO 2MGISOIMG,Hard Disk 4;",
	"P2-;",
	"P2SC4,RAM,PRAM NVRAM;",
	"P2R[21],Save NVRAM;",
	"P2R[22],Load NVRAM;",
	"P2-;",
	"P2O[61:59],Uthernet II,Off,Slot 3,Slot 4,Slot 1,Slot 2,Slot 5;",
	"P2O[30:29],Network,eth0,macvlan,tap0,eth1;",
	"P3,Video;",
	"P3-;",
	"P3O[47:45],Monitor,Color RGB (Std),Composite ($C021),Mono White,Mono Green,Mono Amber;",
	"P3O[122:121],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P3O[32:31],Scale,Normal,V-Integer,Narrower HV-Integer,Wider HV-Integer;",
	"P3O[33],Vertical crop,Off,216p(5x);",
	"P3O[36:34],Scandoubler Fx,None,HQ2x,CRT 25%,CRT 50%,CRT 75%;",
	"P4,Serial & Modem;",
	"P4-;",
	"P4O[41:40],Serial Port,IIgs Modem (S2),Super Serial S2,IIgs Printer S1;",
	"h1P4O[42],SSC Speed,57.6K Turbo,Stock (19.2K);",
	"P4O[37],Modem,Direct UART,USR Courier HST;",
	"h2P4O[39:38],Incoming Calls,Ring / ATA,Auto-Answer,Off;",
	"P5,Sound & MIDI;",
	"P5-;",
	"P5O[49:48],Sound Card,Off,Phasor (12-Voice),Mockingboard,Echo+;",
	"h3P5O[50],Card Slot,Slot 4,Slot 5;",
	"h3P5O[52:51],Card Volume,100%,75%,50%,25%;",
	"P5-;",
	"P5O[58:56],MIDI Interface,Off,Apple MIDI (Modem S2),Apple MIDI (Printer S1),Passport MIDI (Slot 2),Passport MIDI (Slot 4);",
	"h4P5O[64:63],MT32-pi Synth,Default,MT-32,SoundFont;",
	"h4P5O[66:65],MT32-pi ROM,MT-32 Old,MT-32 New,CM-32L;",
	"h4P5O[69:67],MT32-pi SoundFont,0,1,2,3,4,5,6,7;",
	"-;",

	"R0,Warm Reset;",
	"R1,Cold Reset;",
	"JA,Fire 1,Fire 2,Fire 3,Fire 4;",
	"jn,A|P,B,Y,X;",
	"jp,Y|P,B,Y,X;",
	"V,v",`BUILD_DATE
};

wire forced_scandoubler;
wire  [1:0] buttons;
wire [127:0] status;

wire [31:0] sd_lba[9];
reg   [8:0] sd_rd;         // slots 0-3,5-8 (disks); slot 4 = bk_sd_rd below
reg   [8:0] sd_wr;
wire  [8:0] sd_ack;
wire [13:0] sd_buff_addr;   // [13:9] = block index within a multi-block request
wire  [5:0] sd_blk_cnt[9];
assign sd_blk_cnt[0] = 6'd0;
assign sd_blk_cnt[1] = 6'd0;
assign sd_blk_cnt[4] = 6'd0;
assign sd_blk_cnt[7] = 6'd0;
assign sd_blk_cnt[8] = 6'd0;
wire  [7:0] sd_buff_dout;
wire  [7:0] sd_buff_din[9];
wire        sd_buff_wr;
wire  [8:0] img_mounted;
wire        img_readonly;
wire [63:0] img_size;    


wire [32:0] TIMESTAMP;
wire [31:0] joystick_0;
wire [31:0] joystick_1;
wire [15:0] joystick_l_analog_0;
wire [15:0] joystick_l_analog_1;
wire  [7:0] paddle_0;
wire  [7:0] paddle_1;
wire  [7:0] paddle_2;
wire  [7:0] paddle_3;

wire [10:0] ps2_key;
wire [24:0] ps2_mouse;

wire ioctl_download;
wire ioctl_wr;
wire [26:0] ioctl_addr;
wire [7:0] ioctl_dout;
wire [15:0] ioctl_index;
reg ioctl_wait = 0;
wire [1:0] eff_ser_port = (status[41:40] != 2'd0) ? status[41:40] : (status[26] ? 2'd2 : 2'd0);

hps_io #(.CONF_STR(CONF_STR),.VDNUM(9)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(gamma_bus),

	.forced_scandoubler(forced_scandoubler),

	.sd_lba(sd_lba),
	.sd_blk_cnt(sd_blk_cnt),
	.sd_rd({sd_rd[8:5], bk_sd_rd, sd_rd[3:0]}),
	.sd_wr({sd_wr[8:5], bk_sd_wr, sd_wr[3:0]}),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr),
	.img_mounted(img_mounted),
	.img_readonly(img_readonly),
	.img_size(img_size),
	
	.TIMESTAMP(TIMESTAMP),
	
	.buttons(buttons),
	.status(status),
	// bit0: 1 = TransWarp GS selected -> the delay/CPS toggles hide (a real
	// TWGS's slowdowns are automatic and always on; the RTL forces them).
	// bit1: 1 = Super Serial S2 selected -> show SSC Speed option.
	// bit2: 1 = USR Courier HST modem enabled -> show Incoming Calls option.
	// bit3: 1 = Sound Card enabled -> show Card Slot and Card Volume options.
	// bit4: 1 = User Port is MT32-pi, mt32-pi detected & MIDI Interface enabled -> show MT32-pi Synth/ROM/SoundFont options.
	.status_menumask({11'd0, (status[71:70] == 2'd0) && mt32_available && (midi_mode != 3'd0), status[49:48] != 2'd0, status[37], eff_ser_port == 2'd1, accel_card == 2'd1}),
	.status_in(status_mirror),
	.status_set(status_mirror_set),

	.ps2_key(ps2_key),
	.ps2_mouse(ps2_mouse),

	// PS/2 keyboard LEDs (HPS-side passthrough). Bit ordering per MiSTer
	// convention: {scrl_lock, num_lock, caps_lock}. We only own Caps Lock
	// on the IIgs (there's no Num Lock or Scroll Lock on the ADB keyboard),
	// so led_use[0]=1 to take ownership of that LED and leave the others to
	// the HPS. The status bit is fed from the ADB's caps_lock_state output.
	.ps2_kbd_led_status({2'b00, capslock_led}),
	.ps2_kbd_led_use(3'b001),

	.joystick_0(joystick_0),
	.joystick_1(joystick_1),
	.joystick_l_analog_0(joystick_l_analog_0),
	.joystick_l_analog_1(joystick_l_analog_1),
	.paddle_0(paddle_0),
	.paddle_1(paddle_1),
	.paddle_2(paddle_2),
	.paddle_3(paddle_3),

	.ioctl_download(ioctl_download),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_index(ioctl_index),
	.ioctl_wait(ioctl_wait),

	.uart_mode(hps_uart_mode),
	.uart_speed(hps_uart_speed)

);

wire  [7:0] hps_uart_mode;
wire [31:0] hps_uart_speed;
// Serial & Modem OSD page (P4):
//   status[41:40] Serial Port:    0 = IIgs Modem (S2), 1 = Super Serial S2, 2 = IIgs Printer S1
//   status[42]    SSC Speed:      0 = 57.6K Turbo, 1 = Stock (19.2K / 115.2K ext)
//   status[37]    Modem:          0 = Direct UART (default), 1 = USR Courier HST (yields to Console=2 / MIDI=3 / Printer=7)
//   status[39:38] Incoming Calls: 0 = Ring / ATA, 1 = Auto-Answer, 2 = Off
// Note: MiSTer Main user_io.cpp maps UART Mode 'Modem' (SetUARTMode(4)) to spi code 1 (same as PPP),
// while Console = 2, MIDI = 3, and Printer (mister_printerd) = 7. Auto-bypass USR HST for 2, 3, and 7.
wire modem_enable        = status[37] && (hps_uart_mode != 8'd2 && hps_uart_mode != 8'd3 && hps_uart_mode != 8'd7);
wire modem_listen_enable = (status[39:38] != 2'd2);
wire modem_auto_answer   = (status[39:38] == 2'd1);

///////////////////////   CLOCKS   ///////////////////////////////

wire clk_mem,clk_sys,clk_vid,locked,clk_28;
wire clk_114;

assign clk_mem=clk_114;
assign clk_vid = clk_28;
pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_114),//114.545456
	.outclk_1(),       //70
	.outclk_2(),       //57.272728
	.outclk_3(clk_28),//28.636364
	.outclk_4(clk_sys),//14.318181
	.locked(locked)
);

// Reset logic - status[0] = Warm Reset, status[1] = Cold Reset
// Keyboard reset signals come from iigs module (Ctrl+F11, Ctrl+OpenApple+F11)
wire keyboard_reset;
wire keyboard_cold_reset;

// Caps Lock LED passthrough from the ADB to HPS PS/2 keyboard LEDs
wire capslock_led;

// Combine all reset sources
// Include ~locked to hold reset until PLL is stable (critical for FPGA)
// Note: Ctrl+OpenApple+Reset (keyboard_cold_reset) asserts /RESET + Open-Apple ($C061)
// without setting power-on CYAREG[6], matching real Apple IIgs hardware.
// MGL mount boot race guard (<file delay="0" .../> and <file delay="1" .../>):
// Main_MiSTer starts MGL mount timers after uploading boot.rom (ioctl_download).
// At delay="0", WOZ chunk scanning + Track 0 BRAM loading over SD/CIFS is still in
// flight when the IIgs ROM begins its Slot 5/6 scan (causing boot retry seeks); at
// delay="1" (1.0 s), the mount arrives right around the Slot 7 scan. For any MGL
// mount arriving within ~3.5 s of ROM upload before the user opens the OSD, hold
// cold reset until WOZ Track 0 is loaded into BRAM (or HDD mount latches), then
// finish with a clean ~1.1 ms reset pulse.
reg  [1:0] osd_status_sync = 2'd0;
reg        ioctl_dl_prev   = 1'b0;
reg        mgl_osd_seen    = 1'b0;
reg        mgl_wait_woz    = 1'b0;
reg  [2:0] mgl_woz_arm     = 3'd0;
reg [22:0] mgl_woz_tmo     = 23'd0;
reg [25:0] mgl_boot_win    = 26'd0;
reg [13:0] mgl_reset_cnt   = 14'd0;
wire       any_hdd_mnt_stb = (img_mounted[0] | img_mounted[1] | img_mounted[7] | img_mounted[8]) && (img_size != 64'd0);
wire       any_flp_mnt_stb = (img_mounted[2] | img_mounted[3] | img_mounted[5] | img_mounted[6]) && (img_size != 64'd0);
wire       all_mounted_woz_ready;
always @(posedge clk_sys) begin
	if (RESET | ~locked) begin
		ioctl_dl_prev <= 1'b0;
		mgl_osd_seen  <= 1'b0;
		mgl_wait_woz  <= 1'b0;
		mgl_woz_arm   <= 3'd0;
		mgl_woz_tmo   <= 23'd0;
		mgl_boot_win  <= 26'd50_113_636; // ~3.5 s at 14.318 MHz
		mgl_reset_cnt <= 14'd0;
	end else begin
		ioctl_dl_prev <= ioctl_download;
		if (ioctl_download) begin
			mgl_osd_seen <= 1'b0;
			mgl_boot_win <= 26'd50_113_636;
		end else begin
			if (osd_status_sync[1])
				mgl_osd_seen <= 1'b1;
			if (ioctl_dl_prev)
				mgl_boot_win <= 26'd50_113_636;
			else if (mgl_boot_win != 26'd0)
				mgl_boot_win <= mgl_boot_win - 26'd1;
		end

		if (mgl_reset_cnt != 14'd0)
			mgl_reset_cnt <= mgl_reset_cnt - 14'd1;
		if (mgl_woz_arm != 3'd0)
			mgl_woz_arm <= mgl_woz_arm - 3'd1;
		if (mgl_woz_tmo != 23'd0)
			mgl_woz_tmo <= mgl_woz_tmo - 23'd1;

		if (!ioctl_download && !mgl_osd_seen && (mgl_boot_win != 26'd0) && (any_hdd_mnt_stb || any_flp_mnt_stb)) begin
			if (any_flp_mnt_stb) begin
				mgl_wait_woz <= 1'b1;
				mgl_woz_arm  <= 3'd7;
				mgl_woz_tmo  <= 23'd7_159_090; // ~500 ms fallback for blank/unmapped Track 0
			end else if (!mgl_wait_woz) begin
				mgl_reset_cnt <= 14'h3FFF;     // ~1.1 ms cold reset after HDD mount latches
			end
		end else if (mgl_wait_woz && (mgl_woz_arm == 3'd0)) begin
			if (all_mounted_woz_ready || (mgl_woz_tmo == 23'd0)) begin
				mgl_wait_woz  <= 1'b0;
				mgl_reset_cnt <= 14'h3FFF;
			end
		end
	end
end
wire mgl_mount_reset = mgl_wait_woz | (mgl_reset_cnt != 14'd0);

wire warm_reset_trigger = status[0] | keyboard_reset | nv_load_reset;
// ioctl_download: hold the machine in cold reset while ROM is uploading so
// CPU SDRAM traffic can't collide with the upload channel
wire cold_reset_trigger = status[1] | keyboard_cold_reset | rom_switch_reset | ioctl_download | mgl_mount_reset;
wire reset = RESET | ~locked | warm_reset_trigger | cold_reset_trigger | buttons[1];

// cold_reset is 1 for power-on (RESET/~locked) or explicit OSD cold reset or ROM switch, 0 for warm reset
wire cold_reset = RESET | ~locked | cold_reset_trigger;

// Auto-release Force Self Test (~1.5s after reset deasserts or OSD toggle) so the
// diagnostic pass doesn't loop forever or see stuck joystick buttons 0 & 1.
reg [24:0] selftest_hold_cnt = 25'd0;
reg        status10_prev = 1'b0;
always @(posedge clk_sys) begin
	status10_prev <= status[10];
	if (!status[10]) begin
		selftest_hold_cnt <= 25'd0;
	end else if (reset || (status[10] && !status10_prev)) begin
		selftest_hold_cnt <= 25'd21_477_272; // ~1.50 s at 14.318 MHz
	end else if (selftest_hold_cnt != 25'd0) begin
		selftest_hold_cnt <= selftest_hold_cnt - 25'd1;
	end
end
wire selftest_override = status[10] && (reset || (selftest_hold_cnt != 25'd0));
wire rom_select = ~status[11];  // iigs.sv: 0=ROM3, 1=ROM1 (status=0 default -> ROM1)

// OSD CPU speed (shares state with the ZipGS $C058-$C05F software interface):
// 0 = native 2.86 MHz, 1 = 3.58, 2 = 4.77, 3 = 7.16, 4 = 14.32.
// The burst+cache SDRAM path (formerly the ACCEL_SDRAM compile option) is
// always built in; it was hardware-validated at 7.16 MHz (2-FF mem_ack
// synchronizer fix). Default OSD speed is native 2.8 MHz.
wire cache_disable;   // ZipGS $C059 bit 7 -> sdram_cache bypass

// Uthernet II (OSD Network page): [61:59] slot (legacy [28:27] migrated via status_mirror), [30:29] host interface.
wire  [2:0] legacy_uth_opt = (status[28:27] <= 2'd2) ? {1'b0, status[28:27]} : 3'd0;
wire  [2:0] eff_uth_opt    = (status[61:59] != 3'd0) ? status[61:59] : legacy_uth_opt;
wire  [7:0] uth_ddr_burstcnt;
wire [28:0] uth_ddr_addr;
wire [63:0] uth_ddr_din;
wire  [7:0] uth_ddr_be;
wire        uth_ddr_rd, uth_ddr_we;
`ifdef DEBUG_DDR_TRACE
wire  [2:0] uth_slot = 3'd0;            // DDRAM belongs to the trace recorder
wire        uth_ddr_busy = 1'b1;
wire [63:0] uth_ddr_dout = 64'd0;
wire        uth_ddr_dout_ready = 1'b0;
`else
wire [2:0] uth_opt  = eff_uth_opt;
wire [2:0] uth_slot = (uth_opt == 3'd1) ? 3'd3 :
                      (uth_opt == 3'd2) ? 3'd4 :
                      (uth_opt == 3'd3) ? 3'd1 :
                      (uth_opt == 3'd4) ? 3'd2 :
                      (uth_opt == 3'd5) ? 3'd5 : 3'd0;
wire        uth_ddr_busy = DDRAM_BUSY;
wire [63:0] uth_ddr_dout = DDRAM_DOUT;
wire        uth_ddr_dout_ready = DDRAM_DOUT_READY;
assign DDRAM_BURSTCNT = uth_ddr_burstcnt;
assign DDRAM_ADDR     = uth_ddr_addr;
assign DDRAM_DIN      = uth_ddr_din;
assign DDRAM_BE       = uth_ddr_be;
assign DDRAM_RD       = uth_ddr_rd;
assign DDRAM_WE       = uth_ddr_we;
`endif
// 14.32 MHz (step 4) re-enabled: the 1-tick races the old cap protected
// against are now closed -- write back-pressure
// into mem_stall, cache write-forwarding, and the clock_divider fast-escape
// gate. Clamp anything above step 4 (3-bit status can encode 5-7).
wire [2:0] host_speed = (status[14:12] > 3'd4) ? 3'd4 : status[14:12];
wire accel_capable = 1'b1;
wire mem_stall;   // driven by the icache (cache miss in flight)
// OSD "Accelerator > Card": which accelerator the software can SEE. Mutually
// exclusive (a real machine holds one card); the OSD CPU Speed above works
// with any of them (it is the card's host/hardware speed, or a footprint-free
// host-only turbo when no card is present).
//   0 = ZipGS (default): $C058-$C05F register interface
//   1 = TransWarp GS:    bank $BC detection ROM + $BC0000 latch + NVRAM
//   2 = None:            OSD speed only, no software-visible accelerator
wire [1:0] accel_card = status[16:15];
wire zip_regs_en  = (accel_card == 2'd0);
wire twgs_present = (accel_card == 2'd1);

// Per-delay OSD toggles. These are VIEWS of the ZipGS delay registers (the
// single source of truth): the OSD value edge-applies into the register, and
// software writes mirror back into these status bits below -- flip either the
// OSD or the Zip Control Panel and both stay in sync. Defaults (all-zero
// status) match the zipgs_regs power-on values: delays enabled, CPS off.
// Hidden + forced-on with the TWGS card (its slowdowns are non-configurable).
wire osd_spkr_delay = ~status[17];  // 0 = Enabled
wire osd_pdl_delay  = ~status[18];  // 0 = Enabled
wire osd_ctr_delay  = ~status[20];  // 0 = Enabled
wire osd_cps_follow =  status[19];  // 0 = Off (deliberate divergence from a
                                    // real Zip's default-on; see iigs.sv)
wire osd_irq_delay  = ~status[23];  // 0 = Enabled (visible for all cards: the
                                    // TWGS CDA exposes this one too)
wire osd_twgs_gfx   = ~status[24];  // 0 = On (TWGS NVRAM config bit2)
wire osd_twgs_snd   = ~status[25];  // 0 = On (TWGS NVRAM config bit3)
// Serial port routing selector from OSD menu (status[41:40]):
//   0 = IIgs Modem (Port 2 / Slot 2, SCC Channel B: $C038/$C03A) routed to MiSTer UART
//   1 = Super Serial Card in Slot 2 ($C0A8-$C0AB + $C200/$C800 ROM)
//   2 = IIgs Printer (Port 1 / Slot 1, SCC Channel A: $C039/$C03B) routed to MiSTer UART
// Reference: Apple IIgs Hardware Reference Chapter 7 (Built-in I/O Ports) and Chapter 8 (Slot Register $C02D).
// Note: Classic Apple II assigns Slot 1 = Printer, Slot 2 = Modem. Unlike Macintosh (where Ch A=Modem, Ch B=Printer),
// Apple IIgs uses SCC Channel A for Slot 1 (Printer) and Channel B for Slot 2 (Modem).
// In MiSTer UART Mode 7 (Printer -> mister_printerd), auto-route Z8530 Channel A (IIgs Printer Port S1)
// unless the user explicitly selected Super Serial S2.
wire serial_port_printer = (eff_ser_port == 2'd2) || ((eff_ser_port == 2'd0) && (hps_uart_mode == 8'd7));
wire ssc_enable          = (eff_ser_port == 2'd1);
wire ssc_turbo           = ssc_enable & ~status[42];

// OSD status write-back ("the OSD is a live display"): when software (Zip CP
// via $C059/$C05C/$C05D, TWGS via $BC0000) changes the accelerator state, push
// the new values into the MiSTer status word so the menu shows reality. The
// edge-apply guards in zipgs_regs/twgs_regs absorb the resulting status
// change (it equals the card state by construction), so no feedback loop.
// Also migrates legacy upstream .CFG bits status[28:27] (Uthernet II) and
// status[26] (Printer Port) into status[61:59] and status[41:40] and clears
// status[28:26] so migrated options display in the OSD and can be toggled off.
wire [2:0] accel_cfg_speed;
wire accel_spkr_delay, accel_pdl_delay, accel_ctr_delay, accel_cps_follow;
wire accel_irq_delay;
wire accel_twgs_gfx, accel_twgs_snd;
wire [127:0] status_mirror_view;
assign status_mirror_view = {status[127:62], eff_uth_opt, status[58:42],
                             eff_ser_port, status[39:29], 3'b000,
                             ~accel_twgs_snd, ~accel_twgs_gfx,
                             ~accel_irq_delay, status[22:21],
                             ~accel_ctr_delay, accel_cps_follow,
                             ~accel_pdl_delay, ~accel_spkr_delay, status[16:15],
                             accel_cfg_speed, status[11:0]};
reg  [127:0] status_mirror;
reg          status_mirror_set;
reg  [7:0]   mirror_hold;   // post-reset grace window (see below)
reg  [11:0]  mirror_last;   // {snd,gfx,irq,ctr,cps,pdl,spkr,card(2),speed(3)}
reg  [2:0]   legacy_cfg_last = 3'b000;
wire [11:0]  mirror_now = {~accel_twgs_snd, ~accel_twgs_gfx,
                           ~accel_irq_delay, ~accel_ctr_delay, accel_cps_follow,
                           ~accel_pdl_delay, ~accel_spkr_delay, status[16:15],
                           accel_cfg_speed};
wire [11:0]  mirror_osd = {status[25], status[24],
                           status[23], status[20], status[19], status[18],
                           status[17], status[16:15], status[14:12]};
// No write-back until Main has sent its first status word. hps_io latches
// status_in on each status_set edge and Main reads that snapshot on its next
// poll, even one that comes after it has loaded the saved .CFG. A push made
// while the core boots with status = 0 (before Main loads the config) is
// therefore read back later and wipes every saved OSD setting. Main sets
// status[0] (warm reset) right after it loads the .CFG, so that is the signal.
reg status_from_hps = 1'b0;
always @(posedge clk_sys) if (status[0]) status_from_hps <= 1'b1;

// Detect ROM version, Fast RAM size, or Accelerator Card change and trigger cold reset
wire [7:0] ram_banks = (status[55:53] == 3'd1) ? 8'd64  :
                       (status[55:53] == 3'd2) ? 8'd20  :
                       (status[55:53] == 3'd3) ? 8'd16  :
                       (status[55:53] == 3'd4) ? 8'd4   : 8'd128;
reg       rom_select_prev;
reg [7:0] ram_banks_prev = 8'd128;
reg [1:0] accel_card_prev = 2'd0;
reg [4:0] cfg_reset_cnt  = 5'd0;
wire      accel_card_changed = (accel_card != accel_card_prev);
always @(posedge clk_sys) begin
	rom_select_prev <= rom_select;
	ram_banks_prev  <= ram_banks;
	accel_card_prev <= accel_card;
	if ((rom_select != rom_select_prev) || (ram_banks != ram_banks_prev) || accel_card_changed)
		cfg_reset_cnt <= 5'd31;
	else if (cfg_reset_cnt != 5'd0)
		cfg_reset_cnt <= cfg_reset_cnt - 5'd1;
end
wire rom_switch_reset = (rom_select != rom_select_prev) ||
                        (ram_banks  != ram_banks_prev)  ||
                        accel_card_changed              ||
                        (cfg_reset_cnt != 5'd0);

always @(posedge clk_sys) begin
	status_mirror_set <= 1'b0;
	if (!status_from_hps)
		legacy_cfg_last <= 3'b000;
	if (reset || !status_from_hps || accel_card_changed) begin
		mirror_hold <= 8'd255;
		mirror_last <= mirror_osd;   // adopt the OSD state at reset/card-switch: no push
	end else if (mirror_hold != 8'd0) begin
		// Keep adopting for a moment after reset deasserts: the card cores
		// re-apply the OSD speed on their first CLK_14M cycles (host_prev
		// resets to 0, so a non-zero OSD speed re-engages -- DIP-switch
		// semantics). Without this window the clk_sys mirror sees the card's
		// reset state (native) before that re-apply lands and pushes 2.8 MHz
		// back into the OSD, wiping the user's speed on every reset.
		// 255 clk_sys cycles ~ 60+ CLK_14M cycles; the re-apply needs ~2.
		mirror_hold <= mirror_hold - 8'd1;
		mirror_last <= mirror_osd;
	end else if (status[28:26] != legacy_cfg_last) begin
		legacy_cfg_last <= status[28:26];
		if (status[28:26] != 3'b000) begin
			status_mirror     <= status_mirror_view;
			status_mirror_set <= 1'b1;
		end
	end else if (mirror_now != mirror_last) begin
		mirror_last <= mirror_now;
		if (mirror_now != mirror_osd) begin
			status_mirror     <= status_mirror_view;
			status_mirror_set <= 1'b1;   // rising edge = one status update
		end
	end
end

wire phi2;
wire phi0;
wire clk_7M;
wire drive35_eject_req;
wire drive35_2_eject_req;
wire [7:0] iigs_r, iigs_g, iigs_b;
wire       iigs_shrg;
wire       iigs_pix_shr;

wire [15:0] iigs_audio_l, iigs_audio_r;
wire [15:0] mt32_i2s_l, mt32_i2s_r;
wire        mt32_available;
wire        mt32_midi_rx;
wire        midi_tx;
wire  [1:0] snac_mode = status[71:70];
wire        snac_en   = (snac_mode != 2'd0);
wire  [6:0] mt32_user_out;
assign      USER_OUT  = snac_en ? 7'h7F : mt32_user_out;

// 2-FF synchronize active-low MiSTer DE-9 SNAC inputs (Pin1=Up[1], Pin2=Down[0], Pin3=Left[5],
// Pin4=Right[3], Pin6=Fire1[2], Pin9=Fire2[6], Pin5=Fire3[4]) into clk_sys.
reg  [6:0] snac_in_s1 = 7'h7F;
reg  [6:0] snac_in_s2 = 7'h7F;
always @(posedge clk_sys) begin
	snac_in_s1 <= USER_IN;
	snac_in_s2 <= snac_in_s1;
end
wire [6:0] snac_joy_bits = {
	~snac_in_s2[4], // Fire 3 (Pin 5)
	~snac_in_s2[6], // Fire 2 (Pin 9)
	~snac_in_s2[2], // Fire 1 (Pin 6)
	~snac_in_s2[1], // Up     (Pin 1)
	~snac_in_s2[0], // Down   (Pin 2)
	~snac_in_s2[5], // Left   (Pin 3)
	~snac_in_s2[3]  // Right  (Pin 4)
};
wire [31:0] eff_joystick_0 = (snac_mode == 2'd1) ? (joystick_0 | {25'd0, snac_joy_bits}) : joystick_0;
wire [31:0] eff_joystick_1 = (snac_mode == 2'd2) ? (joystick_1 | {25'd0, snac_joy_bits}) : joystick_1;

wire  [2:0] midi_mode = status[58:56];
wire        midi_hps_en = (midi_mode != 3'd0) && (hps_uart_mode == 8'd3);
wire        midi_rx = (snac_en ? 1'b1 : mt32_midi_rx) & (midi_hps_en ? UART_RXD : 1'b1);
wire        iigs_uart_txd;
assign      UART_TXD = midi_hps_en ? midi_tx : iigs_uart_txd;

reg  [1:0]  mt32_synth_prev = 2'd0;
reg  [5:0]  mt32_def_rst_cnt = 6'd0;
always @(posedge clk_sys) begin
	mt32_synth_prev <= status[64:63];
	if (status[64:63] == 2'd0 && mt32_synth_prev != 2'd0)
		mt32_def_rst_cnt <= 6'd63;
	else if (mt32_def_rst_cnt != 6'd0)
		mt32_def_rst_cnt <= mt32_def_rst_cnt - 6'd1;
end
wire mt32_reset = cold_reset | (mt32_def_rst_cnt != 6'd0) | snac_en;

mt32pi mt32pi_inst (
	.CLK_AUDIO       (CLK_AUDIO),
	.CLK_VIDEO       (CLK_VIDEO),
	.CE_PIXEL        (CE_PIXEL),
	.VGA_VS          (VGA_VS),
	.VGA_DE          (VGA_DE),
	.USER_IN         (snac_en ? 7'h7F : USER_IN),
	.USER_OUT        (mt32_user_out),
	.reset           (mt32_reset),
	.midi_tx         ((!snac_en && midi_mode != 3'd0) ? midi_tx : 1'b1),
	.midi_rx         (mt32_midi_rx),
	.mt32_i2s_r      (mt32_i2s_r),
	.mt32_i2s_l      (mt32_i2s_l),
	.mt32_available  (mt32_available),
	.mt32_mode_req   (status[64:63] == 2'd2),
	.mt32_rom_req    (status[66:65]),
	.mt32_sf_req     ({5'd0, status[69:67]}),
	.mt32_mode       (),
	.mt32_rom        (),
	.mt32_sf         (),
	.mt32_newmode    (),
	.mt32_lcd_en     (),
	.mt32_lcd_pix    (),
	.mt32_lcd_update ()
);

wire mt32_aud_en = !snac_en && mt32_available && (midi_mode != 3'd0);
wire signed [16:0] final_aud_l = $signed({iigs_audio_l[15], iigs_audio_l}) +
                                 (mt32_aud_en ? $signed({mt32_i2s_l[15], mt32_i2s_l}) : 17'sd0);
wire signed [16:0] final_aud_r = $signed({iigs_audio_r[15], iigs_audio_r}) +
                                 (mt32_aud_en ? $signed({mt32_i2s_r[15], mt32_i2s_r}) : 17'sd0);
assign AUDIO_L = (final_aud_l > 17'sd32767)  ? 16'h7FFF :
                 (final_aud_l < -17'sd32768) ? 16'h8000 : final_aud_l[15:0];
assign AUDIO_R = (final_aud_r > 17'sd32767)  ? 16'h7FFF :
                 (final_aud_r < -17'sd32768) ? 16'h8000 : final_aud_r[15:0];

iigs iigs (
	.reset(reset),
	.cold_reset(cold_reset),
	.CLK_28M(clk_28),
	.CLK_14M(clk_sys),
	.clk_vid(clk_vid),
	.ce_pix(ce_pix),
	.phi2(phi2),
	.phi0(phi0),
	.clk_7M(clk_7M),
	.timestamp(TIMESTAMP),
	.floppy_wp(1'b1),
	.R(iigs_r),
	.G(iigs_g),
	.B(iigs_b),
	.HBlank(hblank),
	.VBlank(vblank),
	.HS(hsync),
	.VS(vsync),
	.SHRG(iigs_shrg),
	.PIX_SHR(iigs_pix_shr),
	.AUDIO_L(iigs_audio_l),
	.AUDIO_R(iigs_audio_r),
	/* hard drive (supports 4 SmartPort / Extended SmartPort units, 32-bit LBA) */
	.HDD_SECTOR(hdd_sector),
	.HDD_READ({sd_rd[8:7], sd_rd[1:0]}),
	.HDD_WRITE({sd_wr[8:7], sd_wr[1:0]}),
	.HDD_MOUNTED({img_mounted[8:7], img_mounted[1:0]}),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.HDD_RAM_ADDR(sd_buff_addr[8:0]),
	.HDD_RAM_DI(sd_buff_dout),
	.HDD_RAM_DO(hdd_ram_do),
	.HDD_RAM_WE(sd_buff_wr & (|{sd_ack[8:7], sd_ack[1:0]})),
	.HDD_ACK({sd_ack[8:7], sd_ack[1:0]}),
	//-- WOZ bit interfaces for flux-based IWM
	// 3.5" drive 1
	.WOZ_TRACK3(WOZ_TRACK3),
	.WOZ_TRACK3_BIT_ADDR(WOZ_TRACK3_BIT_ADDR),
	.WOZ_TRACK3_STABLE_SIDE(WOZ_TRACK3_STABLE_SIDE),
	.WOZ_TRACK3_BIT_DATA(WOZ_TRACK3_BIT_DATA),
	.WOZ_TRACK3_BIT_COUNT(WOZ_TRACK3_BIT_COUNT),
	.WOZ_TRACK3_LOAD_COMPLETE(WOZ_TRACK3_LOAD_COMPLETE),
	.WOZ_TRACK3_IS_FLUX(WOZ_TRACK3_IS_FLUX),
	.WOZ_TRACK3_FLUX_SIZE(WOZ_TRACK3_FLUX_SIZE),
	.WOZ_TRACK3_FLUX_TOTAL_TICKS(WOZ_TRACK3_FLUX_TOTAL_TICKS),
	.WOZ_TRACK3_WP(WOZ_TRACK3_WP),
	.WOZ_TRACK3_SYNC(WOZ_TRACK3_SYNC),
	.WOZ_TRACK3_EASY(WOZ_TRACK3_EASY),
	.WOZ_TRACK3_READY(WOZ_TRACK3_READY),
	.WOZ_TRACK3_DATA_VALID(WOZ_TRACK3_DATA_VALID),
	.WOZ_TRACK3_BIT_DATA_IN(WOZ_TRACK3_BIT_DATA_IN),
	.WOZ_TRACK3_BIT_WE(WOZ_TRACK3_BIT_WE),
	.WOZ_TRACK3_BIT_WR_ADDR(WOZ_TRACK3_BIT_WR_ADDR),
	// 3.5" drive 2
	.WOZ_TRACK4(WOZ_TRACK4),
	.WOZ_TRACK4_BIT_ADDR(WOZ_TRACK4_BIT_ADDR),
	.WOZ_TRACK4_STABLE_SIDE(WOZ_TRACK4_STABLE_SIDE),
	.WOZ_TRACK4_BIT_DATA(WOZ_TRACK4_BIT_DATA),
	.WOZ_TRACK4_BIT_COUNT(WOZ_TRACK4_BIT_COUNT),
	.WOZ_TRACK4_LOAD_COMPLETE(WOZ_TRACK4_LOAD_COMPLETE),
	.WOZ_TRACK4_IS_FLUX(WOZ_TRACK4_IS_FLUX),
	.WOZ_TRACK4_FLUX_SIZE(WOZ_TRACK4_FLUX_SIZE),
	.WOZ_TRACK4_FLUX_TOTAL_TICKS(WOZ_TRACK4_FLUX_TOTAL_TICKS),
	.WOZ_TRACK4_WP(WOZ_TRACK4_WP),
	.WOZ_TRACK4_SYNC(WOZ_TRACK4_SYNC),
	.WOZ_TRACK4_EASY(WOZ_TRACK4_EASY),
	.WOZ_TRACK4_READY(WOZ_TRACK4_READY),
	.WOZ_TRACK4_DATA_VALID(WOZ_TRACK4_DATA_VALID),
	.WOZ_TRACK4_BIT_DATA_IN(WOZ_TRACK4_BIT_DATA_IN),
	.WOZ_TRACK4_BIT_WE(WOZ_TRACK4_BIT_WE),
	.WOZ_TRACK4_BIT_WR_ADDR(WOZ_TRACK4_BIT_WR_ADDR),
	// 5.25" drive 1
	.WOZ_TRACK1(WOZ_TRACK1),
	.WOZ_TRACK1_QTRACK(WOZ_TRACK1_QTRACK),
	.WOZ_TRACK1_DATA_VALID(WOZ_TRACK1_DATA_VALID),
	.WOZ_TRACK1_BIT_ADDR(WOZ_TRACK1_BIT_ADDR),
	.WOZ_TRACK1_BIT_DATA(WOZ_TRACK1_BIT_DATA),
	.WOZ_TRACK1_BIT_COUNT(WOZ_TRACK1_BIT_COUNT),
	.WOZ_TRACK1_LOAD_COMPLETE(WOZ_TRACK1_LOAD_COMPLETE),
	.WOZ_TRACK1_IS_FLUX(WOZ_TRACK1_IS_FLUX),
	.WOZ_525_BIT_TIMING(WOZ_525_BIT_TIMING),
	.WOZ_TRACK1_FLUX_SIZE(WOZ_TRACK1_FLUX_SIZE),
	.WOZ_TRACK1_FLUX_TOTAL_TICKS(WOZ_TRACK1_FLUX_TOTAL_TICKS),
	.WOZ_TRACK1_WP(WOZ_TRACK1_WP),
	.WOZ_TRACK1_SYNC(WOZ_TRACK1_SYNC),
	.WOZ_TRACK1_BIT_DATA_IN(WOZ_TRACK1_BIT_DATA_IN),
	.WOZ_TRACK1_BIT_WE(WOZ_TRACK1_BIT_WE),
	.WOZ_TRACK1_BIT_WR_ADDR(WOZ_TRACK1_BIT_WR_ADDR),
	// 5.25" drive 2
	.WOZ_TRACK2(WOZ_TRACK2),
	.WOZ_TRACK2_QTRACK(WOZ_TRACK2_QTRACK),
	.WOZ_TRACK2_DATA_VALID(WOZ_TRACK2_DATA_VALID),
	.WOZ_TRACK2_BIT_ADDR(WOZ_TRACK2_BIT_ADDR),
	.WOZ_TRACK2_BIT_DATA(WOZ_TRACK2_BIT_DATA),
	.WOZ_TRACK2_BIT_COUNT(WOZ_TRACK2_BIT_COUNT),
	.WOZ_TRACK2_LOAD_COMPLETE(WOZ_TRACK2_LOAD_COMPLETE),
	.WOZ_TRACK2_IS_FLUX(WOZ_TRACK2_IS_FLUX),
	.WOZ_525_2_BIT_TIMING(WOZ_525_2_BIT_TIMING),
	.WOZ_TRACK2_FLUX_SIZE(WOZ_TRACK2_FLUX_SIZE),
	.WOZ_TRACK2_FLUX_TOTAL_TICKS(WOZ_TRACK2_FLUX_TOTAL_TICKS),
	.WOZ_TRACK2_WP(WOZ_TRACK2_WP),
	.WOZ_TRACK2_SYNC(WOZ_TRACK2_SYNC),
	.WOZ_TRACK2_BIT_DATA_IN(WOZ_TRACK2_BIT_DATA_IN),
	.WOZ_TRACK2_BIT_WE(WOZ_TRACK2_BIT_WE),
	.WOZ_TRACK2_BIT_WR_ADDR(WOZ_TRACK2_BIT_WR_ADDR),
	// Disk ready to IWM (all 4 drives)
	.DISK_READY(DISK_READY),
	// Floppy motor status
	.floppy_motor_on(floppy_motor_on),
	.floppy525_2_motor_on(floppy525_2_motor_on),
	.floppy35_motor_on(floppy35_motor_on),
	.floppy35_2_motor_on(floppy35_2_motor_on),
	.drive35_eject_req(drive35_eject_req),
	.drive35_2_eject_req(drive35_2_eject_req),
	.top_addr(addr_bus),
	.rom_bankaddr(rom_bankaddr),
	.top_din(sdram_dout),
	.top_dout(iigs_dout),
	.we(we),
	.fastram_ce(fastram_ce),
	.rom_ce(rom_ce),
	.rom_select(rom_select),
	.ps2_key(ps2_key),
	.ps2_mouse(ps2_mouse),
	.selftest_override(selftest_override),
	.host_speed(host_speed),
	.accel_capable(accel_capable),
	.accel_active(accel_active),
	.zip_regs_en(zip_regs_en),
	.twgs_present(twgs_present),
	.osd_spkr_delay(osd_spkr_delay),
	.osd_pdl_delay(osd_pdl_delay),
	.osd_ctr_delay(osd_ctr_delay),
	.osd_cps_follow(osd_cps_follow),
	.accel_cfg_speed(accel_cfg_speed),
	.accel_spkr_delay(accel_spkr_delay),
	.accel_pdl_delay(accel_pdl_delay),
	.accel_ctr_delay(accel_ctr_delay),
	.accel_cps_follow(accel_cps_follow),
	.osd_irq_delay(osd_irq_delay),
	.accel_irq_delay(accel_irq_delay),
	.osd_twgs_gfx(osd_twgs_gfx),
	.osd_twgs_snd(osd_twgs_snd),
	.accel_twgs_gfx(accel_twgs_gfx),
	.accel_twgs_snd(accel_twgs_snd),
	.nv_addr(nv_addr),
	.nv_wr(nv_wr),
	.nv_din(nv_din),
	.nv_dout(nv_dout),
	.nv_dirty_stb(nv_dirty_stb),
	.mem_stall(mem_stall),

	// Joystick and paddle inputs
	.joystick_0(eff_joystick_0),
	.joystick_1(eff_joystick_1),
	.joystick_l_analog_0(joystick_l_analog_0),
	.joystick_l_analog_1(joystick_l_analog_1),
	.paddle_0(paddle_0),
	.paddle_1(paddle_1),
	.paddle_2(paddle_2),
	.paddle_3(paddle_3),
	.paddle_2p_mode(status[62]),

	.UART_TXD(iigs_uart_txd),
	.UART_RXD(midi_hps_en ? 1'b1 : UART_RXD),
	.UART_RTS(UART_RTS),
	.UART_CTS(UART_CTS),
	.UART_DTR(UART_DTR),
	.UART_DSR(UART_DSR),
	.serial_port_printer(serial_port_printer),
	.ssc_enable(ssc_enable),
	.ssc_turbo(ssc_turbo),
	.modem_enable(modem_enable),
	.modem_listen_enable(modem_listen_enable),
	.modem_auto_answer(modem_auto_answer),
	.hps_uart_mode(hps_uart_mode),
	.hps_uart_speed(hps_uart_speed),
	.audio_mode(status[44:43]),
	.monitor_type(status[47:45]),
	.phasor_mode(status[49:48]),
	.phasor_slot_sel(status[50]),
	.phasor_vol(status[52:51]),
	.ram_banks(ram_banks),
	.midi_mode(midi_mode),
	.midi_tx(midi_tx),
	.midi_rx(midi_rx),
	.adc_data(doc_adc_data),

	// Keyboard-triggered reset outputs (Ctrl+F11, Ctrl+OpenApple+F11)
	.keyboard_reset(keyboard_reset),
	.keyboard_cold_reset(keyboard_cold_reset),
	.capslock(capslock_led),
	.cache_disable(cache_disable),

	.uth_slot(uth_slot),
	.uth_ddr_busy(uth_ddr_busy),
	.uth_ddr_burstcnt(uth_ddr_burstcnt),
	.uth_ddr_addr(uth_ddr_addr),
	.uth_ddr_dout(uth_ddr_dout),
	.uth_ddr_dout_ready(uth_ddr_dout_ready),
	.uth_ddr_rd(uth_ddr_rd),
	.uth_ddr_din(uth_ddr_din),
	.uth_ddr_be(uth_ddr_be),
	.uth_ddr_we(uth_ddr_we)
);

wire [23:0] addr_bus;
wire [1:0] rom_bankaddr;
wire [7:0] iigs_dout;
wire we;
wire fastram_ce;
wire rom_ce;

// ROM3 (256KB) loaded at FC0000 via boot.rom  (ioctl_index[15:6]==0)
// ROM1 (128KB) loaded at F80000 via boot1.rom (ioctl_index[15:6]==1)
wire rom3_loading = ioctl_download && (ioctl_index[15:6] == 10'd0);

// CPU byte address into the 16MB SDRAM map (fast RAM low, ROM at top)
wire [23:0] cpu_sdram_addr =
                    (rom_ce & ~we & ~rom_select)  ? {6'b111111, rom_bankaddr, addr_bus[15:0]} :
                    (rom_ce & ~we &  rom_select)  ? {7'b1111100, rom_bankaddr[0], addr_bus[15:0]} :
                    {1'b0, addr_bus[22:0]};

// SDRAM write channel (ch0, highest priority): commit the closing cycle's
// write at the phi2 edge, sampling address/data just before the bus moves
// on -- the same point in the cycle where the real 65816 bus latches write
// data at the PHI2 fall. This matters for the HDD DMA engine, whose
// combinational DMA_ADDR advances at the phi2 edge while its data pipeline
// (sector BRAM + registered readback) lags by a cycle: address and data
// only describe the same byte at the END of the window. Writes go on the
// higher-priority channel so the read of the following CPU cycle can never
// be served ahead of them (write-then-read-same-address hazard).
reg         wr_req = 0;
wire        wr_ack;
reg  [24:1] wr_addr;
reg         wr_wrl, wr_wrh;
reg  [15:0] wr_din;

// Speed-selected CPU read path. Confirmed on hardware (textfunk / FTA demo
// bisect, 2026-07-04): the burst+cache miss path is slower than the old
// single-word read and its mem_stall stretches CPU cycles at NATIVE speed,
// breaking cycle-exact beam racing. So:
//   accel_r=0 (native 2.8): ch3 single-word reads, registered byte, NEVER
//     stalls -- identical semantics/latency class to the old rtl/sdram.sv
//     path (data registered ~phi2+3, before the native sample point).
//   accel_r=1 (any fast step): burst-8 (ch1) + line cache + stall-on-miss,
//     as hardware-validated at 7.16 MHz.
// accel_r follows the LIVE speed state from iigs.sv (OSD *and* the ZipGS
// software protocol), registered at phi2 so the path is stable per cycle.
wire        accel_active;
reg         accel_r = 0;

wire        rd_req;
wire        rd_ack;
wire [24:1] rd_addr;
wire [127:0] rd_line;
wire        cache_rd    = phi2_d & ~we & (fastram_ce | rom_ce) & use_cache_path;
wire [24:1] cache_addr  = {1'b0, cpu_sdram_addr[23:1]};
wire [15:0] cache_data;
wire        cache_hit_now;
wire [15:0] cache_data_now;
wire        cache_ready, cache_stall;
// Stall rule with the combinational hit path (accelerated only): hold the
// CPU whenever the current cycle reads fast RAM / ROM and the cache does not
// (yet) hit. A miss launches its fill from the cache_rd strobe, the fill
// lands, hit_now rises, the stall drops and the comb byte is already valid.
// Sampled synchronously by the CPU's RDY, so comb glitches are fine.
//
// Write back-pressure (the 14.3 MHz killer):
// the write channel is fire-and-forget, but one controller write takes
// ~9 clk_mem (~78.6ns) while a 1-tick CPU can commit one write per 69.8ns.
// Without back-pressure a second wr_req toggle lands while the first write
// is in flight and the controller's "ack0 <= req0" silently absorbs it --
// the write never reaches SDRAM (the cache snoop masks it until the line is
// evicted: delayed corruption under load). So: hold the CPU on an
// accelerated fastram WRITE while the previously posted write is still
// unacknowledged. wr_ack toggles in clk_mem; 2-FF sync like mem_ack in
// sdram_cache (31bf1a lesson). Native (accel_r=0) is untouched: a write
// retires in ~1.2 ticks, far inside the 5-tick cycle.
reg         wr_ack_s1, wr_ack_s2;
wire        wr_pending = (wr_req != wr_ack_s2);
// Keyed on use_cache_path (== accel_r, extended 2 cycles past a datapath
// switch): during the switch guard, reads are served by the cache, so misses
// must stall exactly as when accelerated.
assign mem_stall = use_cache_path & ( (~we & (fastram_ce | rom_ce) & ~cache_hit_now)
                                    | ( we & fastram_ce & wr_pending) );
reg         snoop_stb;

// Native single-word read channel (ch3): launch one clk_sys cycle after the
// phi2 edge, once the new cycle's address has settled; data byte registered
// continuously from dout3 (no ack wait), exactly like the old sdram.v path.
reg         nat_req = 0;
wire        nat_ack;
reg  [24:1] nat_addr;
reg         nat_bsel;
wire [15:0] nat_dout;
reg  [7:0]  nat_data;

// Datapath-switch guard: for the first 2 committed cycles after accel_r
// changes, keep serving reads through the CACHE path (comb hit +
// stall-on-miss is correct at any cycle length) while the ch3 pipeline warms
// up. Without this, the first native-path reads right after a fast->native
// switch (IWM hold-off, HDD DMA) sample a cold/late nat_data: ch3 wasn't
// launching while accelerated, and its first ack can also queue behind an
// in-flight line fill -- stale operand bytes with no stall (caught by the
// SDRAM_SIM checker at the boot drive scan: BIT $C0ED fetched as BIT $2C8F,
// wedging the Sony handshake loop; the 14.3 "stuck at splash" freeze).
// Native-only operation (accelerator off) never transitions, so this is a
// structural no-op there and native cycle-exactness is untouched.
reg  [1:0]  accel_switch_guard = 0;
wire        use_cache_path = accel_r | (accel_switch_guard != 2'd0);

// CPU read byte: comb cache byte when accelerated (or just after a datapath
// switch), registered ch3 byte native
wire [7:0]  sdram_dout  = use_cache_path ? (cpu_sdram_addr[0] ? cache_data_now[15:8] : cache_data_now[7:0])
                                         : nat_data;

reg phi2_d;
always @(posedge clk_sys) begin
	phi2_d <= phi2;
	if (phi2 & ~mem_stall) begin
		accel_r <= accel_active;
		if (accel_r != accel_active)          accel_switch_guard <= 2'd2;
		else if (accel_switch_guard != 2'd0)  accel_switch_guard <= accel_switch_guard - 2'd1;
	end
	wr_ack_s1 <= wr_ack;
	wr_ack_s2 <= wr_ack_s1;

	if (phi2_d & ~we & (fastram_ce | rom_ce) & ~accel_r) begin
		nat_addr <= {1'b0, cpu_sdram_addr[23:1]};
		nat_bsel <= cpu_sdram_addr[0];
		nat_req  <= ~nat_req;
	end
	nat_data <= nat_bsel ? nat_dout[15:8] : nat_dout[7:0];

	// Post gate mirrors the write-stall (use_cache_path & wr_pending): while a
	// prior write is pending on the cache path (incl. accel_switch_guard), RDY is
	// held low so this cycle has NOT committed -- do not post (or snoop) it yet.
	if (phi2 & we & fastram_ce & ~(use_cache_path & wr_pending)) begin
		wr_addr <= {2'b00, addr_bus[22:1]};
		wr_din  <= {iigs_dout, iigs_dout};
		wr_wrl  <= ~addr_bus[0];
		wr_wrh  <=  addr_bus[0];
		wr_req  <= ~wr_req;
	end

	// snoop ch0 writes one cycle late, when wr_addr/wr_din hold the committed write
	snoop_stb <= phi2 & we & fastram_ce & ~(use_cache_path & wr_pending);
end

// SDRAM upload channel (ch2): HPS ROM upload, throttled via ioctl_wait
reg         up_req = 0;
wire        up_ack;
reg         up_ack_s1 = 0, up_ack_s2 = 0;
reg  [24:1] up_addr;
reg         up_wrl, up_wrh;
reg  [15:0] up_din;

wire [23:0] ioctl_sdram_addr = rom3_loading ? {6'b111111, ioctl_addr[17:0]}
                                            : {7'b1111100, ioctl_addr[16:0]};
always @(posedge clk_sys) begin
	up_ack_s1 <= up_ack;
	up_ack_s2 <= up_ack_s1;
	if (ioctl_wr & ioctl_download) begin
		up_addr    <= {1'b0, ioctl_sdram_addr[23:1]};
		up_din     <= {ioctl_dout, ioctl_dout};
		up_wrl     <= ~ioctl_sdram_addr[0];
		up_wrh     <=  ioctl_sdram_addr[0];
		up_req     <= ~up_req;
		ioctl_wait <= 1;
	end
	else if (up_req == up_ack_s2) ioctl_wait <= 0;
end
// ---- accelerator: burst-8 controller + line buffer (see vsim/sdram_accel/) ----
sdram_burst sdram
(
	.SDRAM_DQ(SDRAM_DQ), .SDRAM_A(SDRAM_A), .SDRAM_DQML(SDRAM_DQML), .SDRAM_DQMH(SDRAM_DQMH),
	.SDRAM_BA(SDRAM_BA), .SDRAM_nCS(SDRAM_nCS), .SDRAM_nWE(SDRAM_nWE),
	.SDRAM_nRAS(SDRAM_nRAS), .SDRAM_nCAS(SDRAM_nCAS), .SDRAM_CLK(SDRAM_CLK), .SDRAM_CKE(SDRAM_CKE),
	.init(~locked), .clk(clk_mem),
	.addr0(wr_addr), .wrl0(wr_wrl), .wrh0(wr_wrh), .din0(wr_din), .dout0(), .req0(wr_req), .ack0(wr_ack),
	.addr1(rd_addr), .wrl1(1'b0), .wrh1(1'b0), .din1(16'd0), .dout1(rd_line), .req1(rd_req), .ack1(rd_ack),
	.addr2(up_addr), .wrl2(up_wrl), .wrh2(up_wrh), .din2(up_din), .dout2(), .req2(up_req), .ack2(up_ack),
	.addr3(nat_addr), .dout3(nat_dout), .req3(nat_req), .ack3(nat_ack)
);

// Line buffer on the CPU read path. Runs in clk_sys; talks to ch1 via toggle req/ack (the
// controller is in clk_mem). At native 2.8 MHz a miss (one ~19-cycle clk_mem burst) completes
// well within a CPU cycle, so no CPU stall is needed; cache_stall is exposed for the future
// higher clock steps (drive it into the CPU RDY at that point -- see vsim/sdram_accel/03).
sdram_cache #(.LINES(8), .LINE_WORDS(8), .ADDR_W(24)) icache
(
	.clk(clk_sys), .reset(reset), .cache_off(cache_disable), .cpu_commit(phi2 & ~mem_stall),
	.cpu_addr(cache_addr), .cpu_rd(cache_rd), .cpu_data(cache_data),
	.cpu_ready(cache_ready), .cpu_stall(cache_stall),
	.hit_now(cache_hit_now), .cpu_data_now(cache_data_now),
	.wr_addr(wr_addr), .wr_data(wr_din), .wr_be({wr_wrh, wr_wrl}), .wr_stb(snoop_stb),
	.mem_addr(rd_addr), .mem_req(rd_req), .mem_ack(rd_ack), .mem_line(rd_line)
);

`ifdef DEBUG_DDR_TRACE
// ---- TEMPORARY: 14.3 MHz wedge hunt -- deep bus trace to HPS DDR3 ----
// Trigger arms at the FIRST IWM access ($C0E0-EF, bank 0) after reset, i.e.
// the start of the ROM's drive scan where the hardware wedges. From then on
// every change of the packed bus snapshot is recorded (2M records = 16MB at
// 0x30000000, ~50-150ms of full-resolution history). Read from the MiSTer:
//   dd if=/dev/mem of=/tmp/trace.bin bs=1M skip=768 count=16 iflag=skip_bytes
// then decode offline (trace2vcd.py or scripts/decode).
wire dtrace_active;
reg trace_trig = 0;
reg [24:0] trace_boot_ctr = 0;
always @(posedge clk_sys) begin
	if (reset) begin
		trace_trig <= 0;
		trace_boot_ctr <= 0;
	end else begin
		// IWM access in bank 00 or the E0/E1 fold (physical/translated bus)
		if (phi2 && addr_bus[15:4] == 12'hC0E &&
		    (addr_bus[23:16] == 8'h00 || addr_bus[23:16] == 8'hE0 || addr_bus[23:16] == 8'hE1))
			trace_trig <= 1;
		// fallback: arm ~1.17s after reset regardless (2^24 clk_sys), so the
		// wedge steady-state is captured even if the address arm never fires
		if (!trace_boot_ctr[24]) trace_boot_ctr <= trace_boot_ctr + 25'd1;
		if (trace_boot_ctr[24]) trace_trig <= 1;
	end
end
ddr_trace #(.CYCLE_BITS(8), .FIFO_BITS(12), .ADDR(32'h3000_0000), .RECORDS('h20_0000)) dtrace (
	.clk(clk_sys),
	.data({25'd0, use_cache_path, wr_pending, cache_hit_now, mem_stall, accel_r, we, phi2, addr_bus[23:0]}),
	.trigger(trace_trig),
	.DDRAM_CLK(DDRAM_CLK), .DDRAM_BUSY(DDRAM_BUSY), .DDRAM_BURSTCNT(DDRAM_BURSTCNT),
	.DDRAM_ADDR(DDRAM_ADDR), .DDRAM_RD(DDRAM_RD), .DDRAM_DIN(DDRAM_DIN),
	.DDRAM_BE(DDRAM_BE), .DDRAM_WE(DDRAM_WE),
	.dbg_active(dtrace_active)
);
`endif


/*
reg ce_pix;
always @(posedge clk_vid) begin
	reg [1:0] div;
	
	div <= div + 1'd1;
	ce_pix <= !div;
end
*/
// Deterministically lock ce_pix (14.318 MHz on 28.636 MHz clk_vid) to clk_sys
// so video_timing/vgc edges always coincide with posedge clk_sys across boots.
reg sys_tgl_ce = 1'b0;
reg sys_tgl_v  = 1'b0;
reg ce_pix     = 1'b0;
always @(posedge clk_sys) sys_tgl_ce <= ~sys_tgl_ce;
always @(posedge clk_vid) begin
	sys_tgl_v <= sys_tgl_ce;
	ce_pix    <= (sys_tgl_ce != sys_tgl_v);
end

wire hsync,vsync;
wire hblank,vblank;
wire vga_de_raw = ~(vblank | hblank);

// ---- Scaler: aspect ratio, integer scale, vertical crop (sys/video_freak) ----
// The picture sent is 52 Mega II cycles wide (6 border + 40 picture + 6
// border, rtl/video_geom.sv) by 240 (NTSC) or 290 (PAL, LANGSEL bit 4) lines:
// 728 dots at 14.318 MHz in the Apple II modes, 832 at 16.36 MHz in Super
// Hi-Res. Both are the same width on the screen, so one aspect fits both.
//   PAR (NTSC) = 6.1364 / 14.3182 = 3/7: 728 x 3/7 : 240 = 312:240 = 13:10 (1.300)
//   PAR (PAL)  = 7.3750 / 14.3182      : 728 x 0.515 : 290 = 481:372     (1.293)
// Vertical crop at 1080p HDMI: NTSC keeps 216 lines (240 -> 5x, cuts 24 border
// lines; the picture is lines 19-218, the centred window 12-227). A PAL frame
// has 50 more top-border lines and 216 would cut picture at any CROP_OFF, so
// PAL keeps 270 lines (290 -> 4x instead of 3x; window 10-279, picture 69-268).
reg  [9:0] vid_lines, vid_lines_cnt;
always @(posedge clk_vid) if (ce_pix) begin
	reg old_de, old_vs;
	old_de <= vga_de_raw;
	old_vs <= vsync;
	if (vga_de_raw & ~old_de) vid_lines_cnt <= vid_lines_cnt + 1'd1;
	if (vsync & ~old_vs) begin           // vsync is active low: end of sync
		vid_lines     <= vid_lines_cnt;
		vid_lines_cnt <= 10'd0;
	end
end
wire vid_pal  = vid_lines > 10'd260;
// The crop counts the lines it receives, so it is off when the scandoubler is.
wire vcrop_en = vcrop && HDMI_WIDTH == 12'd1920 && HDMI_HEIGHT == 12'd1080
                && !scandoubler;
// Cross into the mixer's clock: one bit, changes only on a LANGSEL write.
reg vid_pal_v;
wire mix_de;                            // video_mixer DE, into video_freak
always @(posedge CLK_VIDEO) vid_pal_v <= vid_pal;

video_freak video_freak
(
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(CE_PIXEL),
	.VGA_VS(VGA_VS),
	.HDMI_WIDTH(HDMI_WIDTH),
	.HDMI_HEIGHT(HDMI_HEIGHT),
	.VGA_DE(VGA_DE),
	.VIDEO_ARX(VIDEO_ARX),
	.VIDEO_ARY(VIDEO_ARY),
	.VGA_DE_IN(mix_de),
	// Vertical crop at 1080p HDMI: both NTSC (240 lines: 19+200+21) and centered
	// PAL (290 lines: 44+200+46) frame all 200 active lines inside a centered
	// 216-line window for clean 5x integer scaling at 1080p.
	.ARX((!ar) ? (vid_pal_v ? 12'd481 : 12'd13) : (ar - 1'd1)),
	.ARY((!ar) ? (vid_pal_v ? 12'd372 : 12'd10) : 12'd0),
	.CROP_SIZE(vcrop_en ? 12'd216 : 12'd0),
	.CROP_OFF(5'd0),
	.SCALE({1'b0, scale})
);

`ifdef DEBUG_PIXEL_OVERLAY
// ---- TEMPORARY: floppy-boot chain probe (no floppy boots on HW 2026-07-09) ----
// One row of 16px bit-blocks at py 100-132, MSB first:
//   idx 0  img_mounted[3] pulse seen (sticky)      idx 1  woz_ctrl_525_mount (live)
//   idx 2  woz_ctrl_525_disk_mounted (live)        idx 3  woz_ctrl_525_ready (live)
//   idx 4  woz_ctrl_525_busy (live)                idx 5  sd_rd[3] seen (sticky)
//   idx 6  sd_ack[3] seen (sticky)                 idx 7  track_load_complete 525 (live)
//   idx 8  floppy_motor_on seen (sticky)           idx 9  floppy_motor_on (live)
//   idx 10 IWM $C0Ex phi2 access seen (sticky)     idx 11 img_mounted[2] seen (sticky)
//   idx 12 qtrack exceeded clamp (sticky)          idx 13 HPS same-LBA double-serve seen (sticky)
//   idx 14-21 WOZ_TRACK1_QTRACK[7:0] (live)        idx 22-29 woz_sd_525_lba[7:0] (live)
reg dbg_mnt3_seen, dbg_rd3_seen, dbg_ack3_seen, dbg_motor_seen;
reg dbg_iwm_seen, dbg_mnt2_seen;
// Tear-proof head-position forensics, latched in the SAME clock domain as
// WOZ_TRACK1_QTRACK (clk_sys) so pixel-sampling artifacts are impossible:
//   dbg_max_qtrack  - highest head position ever reached
//   dbg_impossible  - sticky: head exceeded the 5.25" stepper clamp (139+3)
reg [8:0] dbg_max_qtrack;
reg       dbg_impossible;
// HPS double-serve forensics: latch sd_lba at each slot-3 ack RISE. If Main
// re-serves the same LBA back-to-back, lba_hist0==lba_hist1 and dup_seen sets.
reg       dbg_ack3_d;
reg [7:0] dbg_lba_hist0, dbg_lba_hist1;
reg       dbg_dup_seen;
always @(posedge clk_sys) begin
	if (img_mounted[3])      dbg_mnt3_seen  <= 1'b1;
	if (sd_rd[3])            dbg_rd3_seen   <= 1'b1;
	if (sd_ack[3])           dbg_ack3_seen  <= 1'b1;
	if (floppy_motor_on)     dbg_motor_seen <= 1'b1;
	if (img_mounted[2])      dbg_mnt2_seen  <= 1'b1;
	if (WOZ_TRACK1_QTRACK > dbg_max_qtrack) dbg_max_qtrack <= WOZ_TRACK1_QTRACK;
	if (WOZ_TRACK1_QTRACK > 9'd142)         dbg_impossible <= 1'b1;
	dbg_ack3_d <= sd_ack[3];
	if (~dbg_ack3_d & sd_ack[3]) begin
		dbg_lba_hist1 <= dbg_lba_hist0;
		dbg_lba_hist0 <= woz_sd_525_lba[7:0];
		if (woz_sd_525_lba[7:0] == dbg_lba_hist0) dbg_dup_seen <= 1'b1;
	end
	if (phi2 && addr_bus[15:4] == 12'hC0E &&
	    (addr_bus[23:16] == 8'h00 || addr_bus[23:16] == 8'h01 ||
	     addr_bus[23:16] == 8'hE0 || addr_bus[23:16] == 8'hE1))
		dbg_iwm_seen <= 1'b1;
end
wire vga_de_dbg = ~(vblank | hblank);
reg [9:0]  dbg_px; reg [8:0] dbg_py;
reg        dbg_de_d, dbg_vs_d;
reg [29:0] dbg_sample;
always @(posedge clk_vid) if (ce_pix) begin
	dbg_de_d <= vga_de_dbg;  dbg_vs_d <= vsync;
	if (vsync & ~dbg_vs_d) begin
		dbg_sample <= {dbg_mnt3_seen, woz_ctrl_525_mount, woz_ctrl_525_disk_mounted,
		               woz_ctrl_525_ready, woz_ctrl_525_busy, dbg_rd3_seen,
		               dbg_ack3_seen, woz_ctrl_525_track_load_complete,
		               dbg_motor_seen, floppy_motor_on, dbg_iwm_seen, dbg_mnt2_seen,
		               dbg_impossible, dbg_dup_seen,
		               WOZ_TRACK1_QTRACK[7:0], woz_sd_525_lba[7:0]};
		dbg_py <= 9'd0;  dbg_px <= 10'd0;
	end else if (vga_de_dbg) begin
		dbg_px <= dbg_px + 10'd1;
	end else if (dbg_de_d & ~vga_de_dbg) begin
		dbg_px <= 10'd0;  dbg_py <= dbg_py + 9'd1;
	end
end
wire       dbg_area = (dbg_py >= 9'd100) && (dbg_py < 9'd132) &&
                      (dbg_px >= 10'd16) && (dbg_px < 10'd16 + 10'd480);
wire [4:0] dbg_idx  = (dbg_px - 10'd16) >> 4;
wire       dbg_bit  = dbg_sample[5'd29 - dbg_idx];
wire [7:0] pix_r = dbg_area ? (dbg_bit ? 8'hFF : 8'h18) : iigs_r;
wire [7:0] pix_g = dbg_area ? (dbg_bit ? 8'hFF : 8'h18) : iigs_g;
wire [7:0] pix_b = dbg_area ? 8'h00                     : iigs_b;
`else
wire [7:0] pix_r = iigs_r;
wire [7:0] pix_g = iigs_g;
wire [7:0] pix_b = iigs_b;
`endif

// ---- Video out: video_mixer (Scandoubler Fx, gamma) ----
// The machine side runs on clk_vid (28.6 MHz) and steps one pixel on each
// ce_pix (14.318 MHz). The mixer and scaler run on clk_114 (114.55 MHz, the
// same PLL, edge-aligned with clk_vid), 8 clocks per machine pixel, so that
// video_geom can play Super Hi-Res back at exactly 7 clocks a pixel
// (16.36 MHz) and still give the scandoubler and gamma 4+ clocks a pixel.
// Sync, blank and RGB all change on the ce_pix edge (E) and hold for 8
// clk_114 clocks; they are captured three clk_114 edges after the toggle.
assign CLK_VIDEO = clk_114;

reg ce_tgl = 1'b0;                       // flips once per machine pixel
always @(posedge clk_vid) if (ce_pix) ce_tgl <= ~ce_tgl;

reg       mix_ce;
reg [7:0] mix_r, mix_g, mix_b;
reg       mix_hs, mix_vs, mix_hb, mix_vb, mix_pix_shr;
always @(posedge CLK_VIDEO) begin
	reg tgl_d1, tgl_d2, tgl_d3;
	tgl_d1 <= ce_tgl;                    // E+1 clk_114
	tgl_d2 <= tgl_d1;                    // E+2
	tgl_d3 <= tgl_d2;                    // E+3
	mix_ce <= tgl_d2 ^ tgl_d3;
	if (tgl_d2 ^ tgl_d3) begin
		{mix_r, mix_g, mix_b} <= {pix_r, pix_g, pix_b};
		mix_hs      <= ~hsync;           // video_timing syncs are active low
		mix_vs      <= ~vsync;
		mix_hb      <= hblank;
		mix_vb      <= vblank;
		mix_pix_shr <= iigs_pix_shr;
	end
end

// Hardware border geometry (rtl/video_geom.sv): a 728-dot window (6 Mega II
// cycles of border each side) in every mode, and Super Hi-Res at 16 dots per
// cycle so its 640 pixels fill the same 40 cycles as the 560 Apple II dots.
reg [1:0] shrg_s;
always @(posedge CLK_VIDEO) shrg_s <= {shrg_s[0], iigs_shrg};
wire        geo_ce, geo_hs, geo_vs, geo_hb, geo_vb;
wire [23:0] geo_rgb;
video_geom video_geom
(
	.clk(CLK_VIDEO),
	.ce_in(mix_ce),
	.rgb_in({mix_r, mix_g, mix_b}),
	.hs_in(mix_hs),
	.vs_in(mix_vs),
	.hb_in(mix_hb),
	.vb_in(mix_vb),
	.shr_in(shrg_s[1]),
	.pix_shr_in(mix_pix_shr),
	.stretch_en(1'b1),
	.ce_out(geo_ce),
	.rgb_out(geo_rgb),
	.hs_out(geo_hs),
	.vs_out(geo_vs),
	.hb_out(geo_hb),
	.vb_out(geo_vb),
	.shr_frame(shr_frame)
);

video_mixer #(.LINE_LENGTH(832), .GAMMA(1)) video_mixer
(
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(CE_PIXEL),
	.ce_pix(geo_ce),
	.scandoubler(scandoubler),
	.hq2x(sfx == 3'd1),
	.gamma_bus(gamma_bus),
	.R(geo_rgb[23:16]),
	.G(geo_rgb[15:8]),
	.B(geo_rgb[7:0]),
	.HSync(geo_hs),
	.VSync(geo_vs),
	.HBlank(geo_hb),
	.VBlank(geo_vb),
	.HDMI_FREEZE(1'b0),
	.freeze_sync(),
	.VGA_R(VGA_R),
	.VGA_G(VGA_G),
	.VGA_B(VGA_B),
	.VGA_VS(VGA_VS),
	.VGA_HS(VGA_HS),
	.VGA_DE(mix_de)
);



// HARD DRIVE PARTS (supports 4 SmartPort / Extended SmartPort units, 32-bit LBA)
wire [31:0] hdd_sector;

// All 4 HDD units share the 32-bit sector bus (routed to their block device indices)
assign sd_lba[0] = hdd_sector;  // Unit 0 (S0)
assign sd_lba[1] = hdd_sector;  // Unit 1 (S1)
assign sd_lba[2] = woz_sd_lba;
reg        bk_lba      = 1'b0;
assign sd_lba[3] = woz_sd_525_lba;
assign sd_lba[4] = {31'd0, bk_lba};  // latched rom_select: 0=ROM3, 1=ROM1
assign sd_lba[5] = woz_sd_2_lba;
assign sd_lba[6] = woz_sd_525_2_lba;
assign sd_lba[7] = hdd_sector;  // Unit 2 (S7)
assign sd_lba[8] = hdd_sector;  // Unit 3 (S8)

// ---- PRAM / TWGS NVRAM save-restore (slot 4) ----------------------------
// X68000-style: mountable SD file (SC4: remounted automatically at core
// start) + explicit Save/Load OSD commands. Auto-load fires on mount and on a
// ROM-version switch (to fetch that ROM's block); a completed load pulses a
// warm reset so the ROM re-reads PRAM into its live settings (they are only
// consulted at boot). A zeroed/blank block fails the ROM's PRAM checksum and
// the firmware re-defaults itself, so a fresh file can't brick anything.
// Block layout: [0-255]=PRAM, [256-287]=TWGS X2444, rest pads $FF.
wire       bk_save_cmd = status[21];
wire       bk_load_cmd = status[22];
wire [8:0] nv_addr = sd_buff_addr[8:0];
wire [7:0] nv_din  = sd_buff_dout;
wire [7:0] nv_dout;
wire       nv_dirty_stb;
reg        bk_sd_rd = 1'b0, bk_sd_wr = 1'b0;
reg        bk_state = 1'b0, bk_loading = 1'b0;
reg        bk_mounted = 1'b0; // slot-4 file currently mounted (nonzero size)
reg [63:0] bk_img_size = 64'd0; // mounted slot-4 file byte length
wire       bk_valid_mount = bk_mounted && (bk_img_size >= (rom_select ? 64'd1024 : 64'd512));
reg        nv_dirty = 1'b0;   // 1 = PRAM or TWGS X2444 written since last load/save
reg [23:0] nv_idle_cnt = 24'd0; // ~1.0s write-idle countdown before auto-save
reg        nv_osd_prev = 1'b0;
reg [15:0] nv_reset_cnt = 16'd0; // stretched (~1ms) warm reset after a load
wire       nv_load_reset = (nv_reset_cnt != 16'd0);
wire       nv_wr = bk_state & bk_loading & sd_buff_wr & sd_ack[4];
assign     sd_buff_din[4] = nv_dout;

reg bk_old_load = 1'b0, bk_old_save = 1'b0, bk_old_ack = 1'b0, bk_old_mounted = 1'b0, bk_old_rom = 1'b0;
always @(posedge clk_sys) begin
	bk_old_load    <= bk_load_cmd;
	bk_old_save    <= bk_save_cmd;
	bk_old_ack     <= sd_ack[4];
	bk_old_mounted <= img_mounted[4];
	nv_osd_prev    <= osd_status_sync[1];
	if (nv_reset_cnt != 16'd0) nv_reset_cnt <= nv_reset_cnt - 16'd1;

	// img_mounted pulses on mount AND unmount; img_size==0 = unmount
	if (~bk_old_mounted & img_mounted[4]) begin
		bk_mounted  <= (img_size != 64'd0);
		bk_img_size <= img_size;
		nv_dirty    <= 1'b0;
		nv_idle_cnt <= 24'd0;
	end else if (nv_dirty_stb) begin
		nv_dirty    <= 1'b1;
		nv_idle_cnt <= 24'd14_318_181; // ~1.0 s settle window
	end else if (nv_idle_cnt != 24'd0) begin
		nv_idle_cnt <= nv_idle_cnt - 24'd1;
	end

	if (~bk_old_ack & sd_ack[4]) {bk_sd_rd, bk_sd_wr} <= 2'b00;

	if (!bk_state) begin
		bk_old_rom <= rom_select;
		if ((bk_valid_mount && ~bk_old_load & bk_load_cmd) ||
		    (~bk_old_mounted & img_mounted[4] && img_size >= (rom_select ? 64'd1024 : 64'd512)) ||
		    (bk_mounted && (rom_select != bk_old_rom) && bk_img_size >= (rom_select ? 64'd1024 : 64'd512))) begin
			bk_lba      <= rom_select;
			bk_state    <= 1'b1;
			bk_loading  <= 1'b1;
			bk_sd_rd    <= 1'b1;
			nv_dirty    <= 1'b0;
			nv_idle_cnt <= 24'd0;
		end else if (bk_valid_mount &&
		             ((~bk_old_save & bk_save_cmd) ||
		              (nv_dirty && ((nv_idle_cnt == 24'd1) || (osd_status_sync[1] && ~nv_osd_prev))))) begin
			bk_lba      <= rom_select;
			bk_state    <= 1'b1;
			bk_loading  <= 1'b0;
			bk_sd_wr    <= 1'b1;
			nv_dirty    <= 1'b0;
			nv_idle_cnt <= 24'd0;
		end
	end else if (bk_old_ack & ~sd_ack[4]) begin
		bk_state   <= 1'b0;   // single 512-byte block per transfer
		if (bk_loading) nv_reset_cnt <= 16'hFFFF;  // warm reset: ROM re-reads PRAM
		bk_loading <= 1'b0;
	end
end

// HDD RAM output - shared buffer routed to all 4 HDD unit indices
wire [7:0] hdd_ram_do;
assign sd_buff_din[0] = hdd_ram_do;  // Unit 0
assign sd_buff_din[1] = hdd_ram_do;  // Unit 1
assign sd_buff_din[7] = hdd_ram_do;  // Unit 2
assign sd_buff_din[8] = hdd_ram_do;  // Unit 3

// Route sd_rd/sd_wr to the correct index based on active unit
always @(*) begin
       sd_rd[2] = woz_sd_rd;
       sd_wr[2] = woz_sd_wr;
       sd_rd[3] = woz_sd_525_rd;
       sd_wr[3] = woz_sd_525_wr;
       sd_rd[4] = 1'b0;
       sd_wr[4] = 1'b0;
       sd_rd[5] = woz_sd_2_rd;
       sd_wr[5] = woz_sd_2_wr;
       sd_rd[6] = woz_sd_525_2_rd;
       sd_wr[6] = woz_sd_525_2_wr;
end

// WOZ bit interfaces for flux-based IWM
// 3.5" drive 1 WOZ bit interface
wire [7:0]  WOZ_TRACK3;
wire [15:0] WOZ_TRACK3_BIT_ADDR;  // 16-bit for FLUX tracks up to 64KB
wire        WOZ_TRACK3_STABLE_SIDE;
wire [7:0]  WOZ_TRACK3_BIT_DATA;
wire [31:0] WOZ_TRACK3_BIT_COUNT;
wire        WOZ_TRACK3_LOAD_COMPLETE;
wire        WOZ_TRACK3_IS_FLUX;
wire [31:0] WOZ_TRACK3_FLUX_SIZE;
wire [31:0] WOZ_TRACK3_FLUX_TOTAL_TICKS;
wire        WOZ_TRACK3_WP;
wire        WOZ_TRACK3_SYNC;
wire        WOZ_TRACK3_EASY;
wire        WOZ_TRACK3_READY;
wire        WOZ_TRACK3_DATA_VALID;
wire [7:0]  WOZ_TRACK3_BIT_DATA_IN;  // Write byte from IWM to BRAM
wire        WOZ_TRACK3_BIT_WE;       // Write enable from IWM
wire [15:0] WOZ_TRACK3_BIT_WR_ADDR;  // Write address (latched)

// 5.25" drive 1 WOZ bit interface
wire [5:0]  WOZ_TRACK1;
wire [8:0]  WOZ_TRACK1_QTRACK;    // Full quarter-track head position (half-track seeks)
wire        WOZ_TRACK1_DATA_VALID; // BRAM data matches the requested 5.25" track
// 5.25" TMAP index from the head position, at quarter-track resolution.
// This drive model's head coordinate sits +2 quarter-tracks above the WOZ TMAP
// convention (4am/Applesauce): e.g. the loader energizes PH3 for half-track 27
// (track 13.5, TMAP index 54) but the head model rests at quarter-track 56.
// Subtracting 2 aligns the head with the TMAP index so half-track copy
// protection (Lode Runner stores track 14 at index 54/58) reads the real track
// instead of the empty whole-track slot. For whole-track rests (head_phase
// congruent to 2 mod 4) this yields exactly the old (head>>2)*4 index, so normal
// disks are unaffected.
wire [7:0]  woz_track1_id = (WOZ_TRACK1_QTRACK >= 9'd2)
                            ? (WOZ_TRACK1_QTRACK[7:0] - 8'd2)
                            : 8'd0;
wire [15:0] WOZ_TRACK1_BIT_ADDR;  // 16-bit for FLUX tracks
wire [7:0]  WOZ_TRACK1_BIT_DATA;
wire [31:0] WOZ_TRACK1_BIT_COUNT;
wire        WOZ_TRACK1_LOAD_COMPLETE;
wire        WOZ_TRACK1_IS_FLUX;
wire [31:0] WOZ_TRACK1_FLUX_SIZE;
wire [31:0] WOZ_TRACK1_FLUX_TOTAL_TICKS;
wire        WOZ_TRACK1_WP;
wire        WOZ_TRACK1_SYNC;
wire [7:0] WOZ_525_BIT_TIMING;   // WOZ INFO byte 39 (optimal bit timing) for the 5.25" disk
wire [7:0]  WOZ_TRACK1_BIT_DATA_IN;  // Write byte from IWM to BRAM
wire        WOZ_TRACK1_BIT_WE;       // Write enable from IWM
wire [15:0] WOZ_TRACK1_BIT_WR_ADDR;  // Write address (latched)

// Floppy motor state (for dirty track flush on motor-off)
wire        floppy_motor_on;
wire        floppy525_2_motor_on;
wire        floppy35_motor_on;
wire        floppy35_2_motor_on;

// 3.5" drive 2 WOZ bit interface
wire [7:0]  WOZ_TRACK4;
wire [15:0] WOZ_TRACK4_BIT_ADDR;
wire        WOZ_TRACK4_STABLE_SIDE;
wire [7:0]  WOZ_TRACK4_BIT_DATA;
wire [31:0] WOZ_TRACK4_BIT_COUNT;
wire        WOZ_TRACK4_LOAD_COMPLETE;
wire        WOZ_TRACK4_IS_FLUX;
wire [31:0] WOZ_TRACK4_FLUX_SIZE;
wire [31:0] WOZ_TRACK4_FLUX_TOTAL_TICKS;
wire        WOZ_TRACK4_WP;
wire        WOZ_TRACK4_SYNC;
wire        WOZ_TRACK4_EASY;
wire        WOZ_TRACK4_READY;
wire        WOZ_TRACK4_DATA_VALID;
wire [7:0]  WOZ_TRACK4_BIT_DATA_IN;
wire        WOZ_TRACK4_BIT_WE;
wire [15:0] WOZ_TRACK4_BIT_WR_ADDR;
wire        woz_ctrl_2_ready, woz_ctrl_2_disk_mounted, woz_ctrl_2_busy;
wire [31:0] woz_sd_2_lba;
wire        woz_sd_2_rd, woz_sd_2_wr;
reg         img_mounted5_d = 0, woz_ctrl_2_mount = 0, woz_ctrl_2_remount_pending = 0, woz_ctrl_2_ro = 0;
reg         woz4_stable_side_reg = 0;
reg         drive35_2_eject_pend = 0;
reg  [1:0]  drive35_2_eject_wait = 2'd0;

// 5.25" drive 2 WOZ bit interface
wire [5:0]  WOZ_TRACK2;
wire [8:0]  WOZ_TRACK2_QTRACK;
wire        WOZ_TRACK2_DATA_VALID;
wire [7:0]  woz_track2_id = (WOZ_TRACK2_QTRACK >= 9'd2) ? (WOZ_TRACK2_QTRACK[7:0] - 8'd2) : 8'd0;
wire [15:0] WOZ_TRACK2_BIT_ADDR;
wire [7:0]  WOZ_TRACK2_BIT_DATA;
wire [31:0] WOZ_TRACK2_BIT_COUNT;
wire        WOZ_TRACK2_LOAD_COMPLETE;
wire        WOZ_TRACK2_IS_FLUX;
wire [31:0] WOZ_TRACK2_FLUX_SIZE;
wire [31:0] WOZ_TRACK2_FLUX_TOTAL_TICKS;
wire        WOZ_TRACK2_WP;
wire        WOZ_TRACK2_SYNC;
wire [7:0]  WOZ_525_2_BIT_TIMING;
wire [7:0]  WOZ_TRACK2_BIT_DATA_IN;
wire        WOZ_TRACK2_BIT_WE;
wire [15:0] WOZ_TRACK2_BIT_WR_ADDR;
wire        woz_ctrl_525_2_ready, woz_ctrl_525_2_disk_mounted, woz_ctrl_525_2_busy;
wire [31:0] woz_sd_525_2_lba;
wire        woz_sd_525_2_rd, woz_sd_525_2_wr;
reg         img_mounted6_d = 0, woz_ctrl_525_2_mount = 0, woz_ctrl_525_2_remount_pending = 0, woz_ctrl_525_2_ro = 0;

wire [3:0] DISK_READY;

// WOZ controller outputs
wire        woz_ctrl_ready;
wire        woz_ctrl_disk_mounted;
wire        woz_ctrl_busy;
wire [31:0] woz_ctrl_bit_count;
wire [7:0]  woz_ctrl_bit_data;
wire        woz_ctrl_track_load_complete;
wire [31:0] woz_ctrl_flux_total_ticks;
wire [31:0] woz_sd_lba;
wire        woz_sd_rd;
wire        woz_sd_wr;

// 5.25" WOZ controller outputs
wire        woz_ctrl_525_ready;
wire        woz_ctrl_525_disk_mounted;
wire        woz_ctrl_525_busy;
wire [31:0] woz_ctrl_525_bit_count;
wire [7:0]  woz_ctrl_525_bit_data;
wire        woz_ctrl_525_track_load_complete;
wire        woz_ctrl_525_is_flux;
wire [31:0] woz_ctrl_525_flux_size;
wire [31:0] woz_ctrl_525_flux_total_ticks;
wire [31:0] woz_sd_525_lba;
wire        woz_sd_525_rd;
wire        woz_sd_525_wr;

reg         img_mounted2_d = 0;
reg         woz_ctrl_mount = 0;
reg         woz_ctrl_remount_pending = 0;
reg         woz3_stable_side_reg;

reg         img_mounted3_d = 0;
reg         woz_ctrl_525_mount = 0;
reg         woz_ctrl_525_remount_pending = 0;
reg         woz_ctrl_ro = 0;
reg         woz_ctrl_525_ro = 0;
reg  [63:0] woz_ctrl_size = 64'd0;
reg  [63:0] woz_ctrl_525_size = 64'd0;
reg  [63:0] woz_ctrl_2_size = 64'd0;
reg  [63:0] woz_ctrl_525_2_size = 64'd0;
reg         drive35_eject_pend = 0;
reg  [1:0]  drive35_eject_wait = 2'd0;

assign all_mounted_woz_ready =
	(!woz_ctrl_mount       || WOZ_TRACK3_READY     || !woz_ctrl_disk_mounted) &&
	(!woz_ctrl_525_mount   || woz_ctrl_525_ready   || !woz_ctrl_525_disk_mounted) &&
	(!woz_ctrl_2_mount     || WOZ_TRACK4_READY     || !woz_ctrl_2_disk_mounted) &&
	(!woz_ctrl_525_2_mount || woz_ctrl_525_2_ready || !woz_ctrl_525_2_disk_mounted);

always @(posedge clk_sys) begin
	osd_status_sync <= {osd_status_sync[0], OSD_STATUS};
	img_mounted2_d <= img_mounted[2];
	if (drive35_eject_req && woz_ctrl_mount && !drive35_eject_pend) begin
		// Drop motor-active first so woz_ctrl flushes any dirty track before unmount
		drive35_eject_pend <= 1'b1;
		drive35_eject_wait <= 2'd3;
		woz_ctrl_remount_pending <= 1'b0;
	end else if (drive35_eject_pend) begin
		if (drive35_eject_wait != 2'd0)
			drive35_eject_wait <= drive35_eject_wait - 2'd1;
		else if (!woz_ctrl_busy) begin
			woz_ctrl_mount <= 1'b0;
			drive35_eject_pend <= 1'b0;
		end
	end else if (~img_mounted2_d & img_mounted[2]) begin
		woz_ctrl_ro <= img_readonly;
		woz_ctrl_size <= img_size;
		if (woz_ctrl_mount) begin
			// Already mounted: force unmount first, then remount next cycle
			woz_ctrl_mount <= 0;
			woz_ctrl_remount_pending <= (img_size != 0);
		end else begin
			woz_ctrl_mount <= (img_size != 0);
		end
	end else if (woz_ctrl_remount_pending) begin
		// One cycle after unmount: complete the remount
		woz_ctrl_mount <= 1;
		woz_ctrl_remount_pending <= 0;
	end
	woz3_stable_side_reg <= WOZ_TRACK3_STABLE_SIDE;

	img_mounted3_d <= img_mounted[3];
	if (~img_mounted3_d & img_mounted[3]) begin
		woz_ctrl_525_ro <= img_readonly;
		woz_ctrl_525_size <= img_size;
		if (woz_ctrl_525_mount) begin
			woz_ctrl_525_mount <= 0;
			woz_ctrl_525_remount_pending <= (img_size != 0);
		end else begin
			woz_ctrl_525_mount <= (img_size != 0);
		end
	end else if (woz_ctrl_525_remount_pending) begin
		woz_ctrl_525_mount <= 1;
		woz_ctrl_525_remount_pending <= 0;
	end

	// 3.5" Drive 2 (SD index 5)
	img_mounted5_d <= img_mounted[5];
	if (drive35_2_eject_req && woz_ctrl_2_mount && !drive35_2_eject_pend) begin
		drive35_2_eject_pend <= 1'b1;
		drive35_2_eject_wait <= 2'd3;
		woz_ctrl_2_remount_pending <= 1'b0;
	end else if (drive35_2_eject_pend) begin
		if (drive35_2_eject_wait != 2'd0)
			drive35_2_eject_wait <= drive35_2_eject_wait - 2'd1;
		else if (!woz_ctrl_2_busy) begin
			woz_ctrl_2_mount <= 1'b0;
			drive35_2_eject_pend <= 1'b0;
		end
	end else if (~img_mounted5_d & img_mounted[5]) begin
		woz_ctrl_2_ro <= img_readonly;
		woz_ctrl_2_size <= img_size;
		if (woz_ctrl_2_mount) begin
			woz_ctrl_2_mount <= 0;
			woz_ctrl_2_remount_pending <= (img_size != 0);
		end else begin
			woz_ctrl_2_mount <= (img_size != 0);
		end
	end else if (woz_ctrl_2_remount_pending) begin
		woz_ctrl_2_mount <= 1;
		woz_ctrl_2_remount_pending <= 0;
	end
	woz4_stable_side_reg <= WOZ_TRACK4_STABLE_SIDE;

	// 5.25" Drive 2 (SD index 6)
	img_mounted6_d <= img_mounted[6];
	if (~img_mounted6_d & img_mounted[6]) begin
		woz_ctrl_525_2_ro <= img_readonly;
		woz_ctrl_525_2_size <= img_size;
		if (woz_ctrl_525_2_mount) begin
			woz_ctrl_525_2_mount <= 0;
			woz_ctrl_525_2_remount_pending <= (img_size != 0);
		end else begin
			woz_ctrl_525_2_mount <= (img_size != 0);
		end
	end else if (woz_ctrl_525_2_remount_pending) begin
		woz_ctrl_525_2_mount <= 1;
		woz_ctrl_525_2_remount_pending <= 0;
	end
end

assign WOZ_TRACK3_BIT_DATA = woz_ctrl_bit_data;
assign WOZ_TRACK3_BIT_COUNT = woz_ctrl_bit_count;
assign WOZ_TRACK3_LOAD_COMPLETE = woz_ctrl_track_load_complete;
assign WOZ_TRACK3_FLUX_TOTAL_TICKS = woz_ctrl_flux_total_ticks;
assign WOZ_TRACK3_READY = woz_ctrl_ready;
assign WOZ_TRACK1_BIT_DATA = woz_ctrl_525_bit_data;
assign WOZ_TRACK1_BIT_COUNT = woz_ctrl_525_bit_count;
assign WOZ_TRACK1_LOAD_COMPLETE = woz_ctrl_525_track_load_complete;
assign WOZ_TRACK1_IS_FLUX = woz_ctrl_525_is_flux;
assign WOZ_TRACK1_FLUX_SIZE = woz_ctrl_525_flux_size;
assign WOZ_TRACK1_FLUX_TOTAL_TICKS = woz_ctrl_525_flux_total_ticks;

assign DISK_READY[0] = woz_ctrl_525_disk_mounted;
assign DISK_READY[1] = woz_ctrl_525_2_disk_mounted;
assign DISK_READY[2] = woz_ctrl_disk_mounted;
assign DISK_READY[3] = woz_ctrl_2_disk_mounted;

wire woz_hw_reset = RESET | ~locked;

woz_floppy_controller #(
	.IS_35_INCH(1)
) woz_ctrl (
	.clk(clk_sys),
	.reset(woz_hw_reset),

	// SD Block Device Interface (index 2)
	.sd_lba(woz_sd_lba),
	.sd_rd(woz_sd_rd),
	.sd_wr(woz_sd_wr),
	.sd_ack(sd_ack[2]),
	.sd_buff_addr(sd_buff_addr[8:0]),
	.sd_buff_blk(sd_buff_addr[13:9]),
	.sd_blk_cnt(sd_blk_cnt[2]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din[2]),
	.sd_buff_wr(sd_buff_wr),

	// Disk Status
	.img_mounted(woz_ctrl_mount),
	.img_readonly(woz_ctrl_ro),
	.img_size(woz_ctrl_size),

	// Drive Interface
	.track_id(WOZ_TRACK3),
	.ready(woz_ctrl_ready),
	.disk_mounted(woz_ctrl_disk_mounted),
	.busy(woz_ctrl_busy),
	.active(floppy35_motor_on & ~drive35_eject_pend),  // 3.5" motor state; drops on eject to flush dirty tracks
	.flush_req(osd_status_sync[1]),

	// Bitstream Interface
	.bit_count(woz_ctrl_bit_count),
	.bit_addr(WOZ_TRACK3_BIT_ADDR),
	.stable_side(woz3_stable_side_reg),
	.bit_data(woz_ctrl_bit_data),
	.bit_data_in(WOZ_TRACK3_BIT_DATA_IN),
	.bit_we(WOZ_TRACK3_BIT_WE),
	.bit_wr_addr(WOZ_TRACK3_BIT_WR_ADDR),

	// Track load notification
	.track_load_complete(woz_ctrl_track_load_complete),

	// FLUX track support (WOZ v3)
	.is_flux_track(WOZ_TRACK3_IS_FLUX),
	.flux_data_size(WOZ_TRACK3_FLUX_SIZE),
	.flux_total_ticks(woz_ctrl_flux_total_ticks),

	// Track data validity (independent of controller state)
	.track_data_valid(WOZ_TRACK3_DATA_VALID),

	// Disk type mismatch
	.disk_type_mismatch(),

	// Write-protect flag from WOZ INFO chunk
	.disk_write_protected(WOZ_TRACK3_WP),
	.disk_synchronized(WOZ_TRACK3_SYNC),
	.easy_woz_disk(WOZ_TRACK3_EASY),
	.dbg_load_sum(),
	.dbg_load_bytes(),
	.dbg_load_blocks()
);

// =========================================================================
// 5.25" WOZ Floppy Controller (SD index 3)
// =========================================================================
woz_floppy_controller #(
	.IS_35_INCH(0)
) woz_ctrl_525 (
	.clk(clk_sys),
	.reset(woz_hw_reset),

	// SD Block Device Interface (index 3)
	.sd_lba(woz_sd_525_lba),
	.sd_rd(woz_sd_525_rd),
	.sd_wr(woz_sd_525_wr),
	.sd_ack(sd_ack[3]),
	.sd_buff_addr(sd_buff_addr[8:0]),
	.sd_buff_blk(sd_buff_addr[13:9]),
	.sd_blk_cnt(sd_blk_cnt[3]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din[3]),
	.sd_buff_wr(sd_buff_wr),

	// Disk Status
	.img_mounted(woz_ctrl_525_mount),
	.img_readonly(woz_ctrl_525_ro),
	.img_size(woz_ctrl_525_size),

	// Drive Interface
	.track_id(woz_track1_id),          // Quarter-track TMAP index (half-track aware; see woz_track1_id)
	.ready(woz_ctrl_525_ready),
	.disk_mounted(woz_ctrl_525_disk_mounted),
	.busy(woz_ctrl_525_busy),
	.active(floppy_motor_on),
	.flush_req(osd_status_sync[1]),

	// Bitstream Interface
	.bit_count(woz_ctrl_525_bit_count),
	.bit_addr(WOZ_TRACK1_BIT_ADDR),
	.stable_side(1'b0),                    // 5.25" is single-sided
	.bit_data(woz_ctrl_525_bit_data),
	.bit_data_in(WOZ_TRACK1_BIT_DATA_IN),
	.bit_we(WOZ_TRACK1_BIT_WE),
	.bit_wr_addr(WOZ_TRACK1_BIT_WR_ADDR),

	// Track load notification
	.track_load_complete(woz_ctrl_525_track_load_complete),

	// FLUX track support
	.is_flux_track(woz_ctrl_525_is_flux),
	.flux_data_size(woz_ctrl_525_flux_size),
	.flux_total_ticks(woz_ctrl_525_flux_total_ticks),

	// Track data validity
	.track_data_valid(WOZ_TRACK1_DATA_VALID),

	// Disk type mismatch
	.disk_type_mismatch(),

	// Write-protect flag from WOZ INFO chunk
	.disk_write_protected(WOZ_TRACK1_WP),
	.disk_synchronized(WOZ_TRACK1_SYNC),
	.optimal_bit_timing(WOZ_525_BIT_TIMING),
	.easy_woz_disk(),
	.dbg_load_sum(),
	.dbg_load_bytes(),
	.dbg_load_blocks()
);

// =========================================================================
// 3.5" Drive 2 WOZ Floppy Controller (SD index 5)
// =========================================================================
woz_floppy_controller #(
	.IS_35_INCH(1)
) woz_ctrl_2 (
	.clk(clk_sys),
	.reset(woz_hw_reset),
	.sd_lba(woz_sd_2_lba),
	.sd_rd(woz_sd_2_rd),
	.sd_wr(woz_sd_2_wr),
	.sd_ack(sd_ack[5]),
	.sd_buff_addr(sd_buff_addr[8:0]),
	.sd_buff_blk(sd_buff_addr[13:9]),
	.sd_blk_cnt(sd_blk_cnt[5]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din[5]),
	.sd_buff_wr(sd_buff_wr),
	.img_mounted(woz_ctrl_2_mount),
	.img_readonly(woz_ctrl_2_ro),
	.img_size(woz_ctrl_2_size),
	.track_id(WOZ_TRACK4),
	.ready(WOZ_TRACK4_READY),
	.disk_mounted(woz_ctrl_2_disk_mounted),
	.busy(woz_ctrl_2_busy),
	.active(floppy35_2_motor_on & ~drive35_2_eject_pend),
	.flush_req(osd_status_sync[1]),
	.bit_count(WOZ_TRACK4_BIT_COUNT),
	.bit_addr(WOZ_TRACK4_BIT_ADDR),
	.stable_side(woz4_stable_side_reg),
	.bit_data(WOZ_TRACK4_BIT_DATA),
	.bit_data_in(WOZ_TRACK4_BIT_DATA_IN),
	.bit_we(WOZ_TRACK4_BIT_WE),
	.bit_wr_addr(WOZ_TRACK4_BIT_WR_ADDR),
	.track_load_complete(WOZ_TRACK4_LOAD_COMPLETE),
	.is_flux_track(WOZ_TRACK4_IS_FLUX),
	.flux_data_size(WOZ_TRACK4_FLUX_SIZE),
	.flux_total_ticks(WOZ_TRACK4_FLUX_TOTAL_TICKS),
	.track_data_valid(WOZ_TRACK4_DATA_VALID),
	.disk_type_mismatch(),
	.disk_write_protected(WOZ_TRACK4_WP),
	.disk_synchronized(WOZ_TRACK4_SYNC),
	.optimal_bit_timing(),
	.easy_woz_disk(WOZ_TRACK4_EASY),
	.dbg_load_sum(),
	.dbg_load_bytes(),
	.dbg_load_blocks()
);

// =========================================================================
// 5.25" Drive 2 WOZ Floppy Controller (SD index 6)
// =========================================================================
woz_floppy_controller #(
	.IS_35_INCH(0)
) woz_ctrl_525_2 (
	.clk(clk_sys),
	.reset(woz_hw_reset),
	.sd_lba(woz_sd_525_2_lba),
	.sd_rd(woz_sd_525_2_rd),
	.sd_wr(woz_sd_525_2_wr),
	.sd_ack(sd_ack[6]),
	.sd_buff_addr(sd_buff_addr[8:0]),
	.sd_buff_blk(sd_buff_addr[13:9]),
	.sd_blk_cnt(sd_blk_cnt[6]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din[6]),
	.sd_buff_wr(sd_buff_wr),
	.img_mounted(woz_ctrl_525_2_mount),
	.img_readonly(woz_ctrl_525_2_ro),
	.img_size(woz_ctrl_525_2_size),
	.track_id(woz_track2_id),
	.ready(woz_ctrl_525_2_ready),
	.disk_mounted(woz_ctrl_525_2_disk_mounted),
	.busy(woz_ctrl_525_2_busy),
	.active(floppy525_2_motor_on),
	.flush_req(osd_status_sync[1]),
	.bit_count(WOZ_TRACK2_BIT_COUNT),
	.bit_addr(WOZ_TRACK2_BIT_ADDR),
	.stable_side(1'b0),
	.bit_data(WOZ_TRACK2_BIT_DATA),
	.bit_data_in(WOZ_TRACK2_BIT_DATA_IN),
	.bit_we(WOZ_TRACK2_BIT_WE),
	.bit_wr_addr(WOZ_TRACK2_BIT_WR_ADDR),
	.track_load_complete(WOZ_TRACK2_LOAD_COMPLETE),
	.is_flux_track(WOZ_TRACK2_IS_FLUX),
	.flux_data_size(WOZ_TRACK2_FLUX_SIZE),
	.flux_total_ticks(WOZ_TRACK2_FLUX_TOTAL_TICKS),
	.track_data_valid(WOZ_TRACK2_DATA_VALID),
	.disk_type_mismatch(),
	.disk_write_protected(WOZ_TRACK2_WP),
	.disk_synchronized(WOZ_TRACK2_SYNC),
	.optimal_bit_timing(WOZ_525_2_BIT_TIMING),
	.easy_woz_disk(),
	.dbg_load_sum(),
	.dbg_load_bytes(),
	.dbg_load_blocks()
);

endmodule
