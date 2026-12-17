//============================================================================
//  ADB -- Apple Desktop Bus controller (keyboard and mouse)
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

// Define DEBUG_ADB to enable verbose ADB debug output
//`define DEBUG_ADB
//`define DEBUG_DESKMGR

module adb(
  input CLK_14M,
  input cen,
  input reset,
  input cold_reset,           // 1 = cold/power-on reset (wipe keyuc power-up flag)
  input [7:0] addr,
  input rw,
  input [7:0] din,
  output reg [7:0] dout,
  output [7:0] dout_comb,  // Combinational output for same-cycle reads
  output irq,
  output kbd_srq_irq,      // ADB keyboard Service Request interrupt (Wolf3D-style raw SRQ)
  input strobe,
  input [10:0] ps2_key,
  input [24:0] ps2_mouse,
  input [8:0] vbl_count,   // VBL counter from video system for key repeat timing
  output reg CLR80COL,
  output reg STORE80,
  output reg RAMRD,
  output reg RAMWRT,
  output reg ALTZP,
  output reg capslock,
  input selftest_override,
  output reg open_apple,
  output reg closed_apple,
  output reg apple_shift,
  output reg apple_ctrl,
  output reg akd,
  output reg [7:0] K,
  output reset_key_pressed,  // Reset key (F11/0x7F) is currently pressed
  output sys_reset_req,      // ADB command $10 (resetSys) warm reset request
  input rom_select            // 0=ROM3, 1=ROM1
);

// Version - determined at runtime by rom_select
// ROM3 (1MB Apple IIgs) = version 6, ROM1 (256K Apple IIgs) = version 5
wire [7:0] VERSION = rom_select ? 8'd5 : 8'd6;

// ADB microcontroller ROM (4KB, loaded from file)
// Always use ROM3 ADB microcontroller ROM (superset of ROM1)
wire [11:0] adb_rom_addr;
wire [7:0] adb_rom_data= rom_select ? adb_rom_data_1 : adb_rom_data_3;
wire [7:0] adb_rom_data_3;
wire [7:0] adb_rom_data_1;
reg [11:0] adb_rom_addr_reg;

rom #(12, 8, "rtl/roms/adb_rom3.hex") adb_rom_inst (
  .clock(CLK_14M),
  .ce(1'b1),
  .address(adb_rom_addr),
  .q(adb_rom_data_3)
);
rom #(12, 8, "rtl/roms/adb_rom1.hex") adb_rom1_inst (
  .clock(CLK_14M),
  .ce(1'b1),
  .address(adb_rom_addr),
  .q(adb_rom_data_1)
);

// ROM address is derived from cmd_data when reading ROM area
assign adb_rom_addr = {cmd_data[3:0], cmd_data[15:8]};

// State machine states (from working stub)
parameter
  IDLE = 3'd0,
  CMD = 3'd1,
  DATA = 3'd2,
  CMD_EXEC = 3'd3;  // Wait state for ROM read latency

reg [2:0] state;
reg soft_reset;

// Core ADB registers (minimal set from stub)
reg [7:0] interrupt;
reg pending_irq;
reg [2:0] pending_data;
reg [31:0] data;
reg [7:0] cmd;
reg [3:0] cmd_len;
reg [15:0] cmd_timeout;  // Timeout counter for stuck commands
reg [71:0] cmd_data;
reg [3:0] initial_cmd_len;
reg cmd_response_ready;  // Flag indicating command completed with response
reg strobe_prev;  // Previous strobe value for edge detection
reg rw_prev;      // Previous rw value to detect read->write transitions
reg c024_was_read;  // Track if C024 was read on previous strobe (for falling edge handling)
reg c026_status_read_with_data;  // Track if C026 status was read with pending data (for IDLE->DATA transition)
reg deskmgr_read_with_pending;   // Track if C026 status was read while desk-mgr (0x20) pending (clear on strobe falling edge)
reg flush_read_with_pending;     // Track if C026 status was read while flush-kbd (0x10) pending (clear on strobe falling edge)
reg c026_data_byte_read;         // Track if C026 DATA payload byte was read this strobe (advance on strobe falling edge)

// Device configuration registers
reg [7:0] adb_mode;
reg [7:0] kbd_ctl_addr = 8'd2;
reg [7:0] mouse_ctl_addr = 8'd3;
reg [3:0] kbd_dev_addr = 4'd2;
reg [3:0] mouse_dev_addr = 4'd3;
reg [7:0] kbd_handler_id = 8'h02;
reg [7:0] mouse_handler_id = 8'h01;
reg [7:0] kbd_reg2_lo = 8'hFF;
reg [15:0] srq_enable = 16'h0004;
reg [5:0] sys_reset_cnt = 6'd0;
assign sys_reset_req = (sys_reset_cnt != 6'd0);
reg [7:0] char_set = 8'd0;
reg [7:0] layout = 8'd0;
reg [7:0] repeat_info = 8'h23;  // Key repeat configuration: delay[6:4], rate[3:0]

// Interrupt and status flags
reg data_int, mouse_int, kbd_int;
reg valid_mouse_data;
reg valid_kbd;
reg mouse_coord;
reg cmd_full;

// Device simulation - 16 possible devices, 4 registers each
reg [7:0] device_registers [15:0][3:0];  // [device][register]
reg [15:0] device_present;               // Bit mask of present devices
reg [7:0] device_data_pending [15:0];    // Pending data count per device

// Keyboard FIFO and management
parameter MAX_KBD_BUF = 8;
reg [7:0] kbd_fifo [MAX_KBD_BUF-1:0];    // Keyboard FIFO buffer
reg [3:0] kbd_fifo_head;                 // FIFO head pointer
reg [3:0] kbd_fifo_tail;                 // FIFO tail pointer
reg [3:0] kbd_fifo_count;                // Number of keys in FIFO
reg kbd_strobe;                          // Keyboard strobe bit

// Any-key-down ($C010 bit 7, GLU register 5), following the ADB
// microcontroller firmware (see threefivefixes doc/adb_firmware/README.md):
// the firmware sets AKD when it delivers a key and clears it once no key is
// waiting and the release condition holds. ROM 3 (M50741) clears when the
// most recently pressed character key is released; ROM 01 (M50740) only
// when no character key is held at all.
reg [127:0] akd_held;                    // ADB keycodes of character keys held (ROM 01 rule)
reg   [6:0] akd_last_key;                // last character key pressed (ROM 3 rule)
reg         akd_last_released;           // ...and it has been released

// ADB-side 1-deep staging buffer for Register 0 events. When a press
// arrives and the host hasn't yet read the previous event
// (device_data_pending[2] still 1), subsequent press/release events land
// here and get promoted to device_registers[2][0] as soon as the host
// drains. Without this, a fast tap (press immediately followed by
// release, before the test's next TALK R0) would overwrite the press with
// the release and the diag keyboard test would see an unexpected release
// and flag "key stuck in down position".
// ADB-side 16-entry circular FIFO for Register 0 make/break events so 3+ key
// rollover in raw-SRQ games (Wolf3D, Out of This World, Rastan) never drops
// break codes or leaves stuck keys.
reg [7:0] kbd_r0_fifo [0:15];
reg [3:0] kbd_r0_head;
reg [3:0] kbd_r0_tail;
reg [4:0] kbd_r0_cnt;

// Modifier key tracking for selftest override and keyboard processing
reg pwr_init_done = 1'b0; // One-time power-on zeroing; modifiers survive warm/kbd resets
reg shift_l = 1'b0, shift_r = 1'b0;
reg ctrl_l  = 1'b0, ctrl_r  = 1'b0;
reg opt_l   = 1'b0, opt_r   = 1'b0;
reg cmd_l   = 1'b0, cmd_r   = 1'b0;
reg shift_down = 1'b0;    // Bit 0: Shift key down
reg ctrl_down = 1'b0;     // Bit 1: Control key down
reg option_down = 1'b0;   // Bit 6: Option key down
reg cmd_down = 1'b0;      // Bit 7: Command key down
reg mod_latch = 1'b0;     // Bit 5: Modifier changed without character keypress ($C025[5])
reg keypad_mod = 1'b0;    // Bit 4: Numeric keypad key flag ($C025)
reg reset_key_down = 1'b0;// Reset key (F11 mapped to 0x7F) is pressed
reg selftest_override_prev = 1'b0; // Edge-detect selftest_override to release forced keys
reg signed [10:0] mouse_acc_x = 11'sd0;
reg signed [10:0] mouse_acc_y = 11'sd0;

function signed [6:0] clamp_adb7(input signed [10:0] v);
  begin
    if (v > 11'sd63)       clamp_adb7 = 7'sd63;
    else if (v < -11'sd63) clamp_adb7 = -7'sd63;
    else                   clamp_adb7 = v[6:0];
  end
endfunction

wire signed [6:0] mouse_emit_x = clamp_adb7(mouse_acc_x);
wire signed [6:0] mouse_emit_y = clamp_adb7(mouse_acc_y);
reg mouse_btn0 = 1'b0;
reg mouse_btn1 = 1'b0;
reg [7:0] c024_y_latch = 8'h80;
reg mouse_new_during_pair = 1'b0;
reg c025_was_read = 1'b0;
reg e2_50hz = 1'b0;
reg [7:0] cmd12_b0 = 8'h00, cmd12_b1 = 8'h00;
reg [7:0] cmd13_b0 = 8'h00, cmd13_b1 = 8'h00;

// Reset key output - active when Reset key is pressed
// The ROM checks for Ctrl+Reset to trigger reset
assign reset_key_pressed = reset_key_down;

// Key repeat state - GSplus-style approach (repeat on C000 read when strobe clear)
reg ps2_key_held;                    // A key is currently held down
reg [8:0] held_ps2_key;              // PS/2 scancode of held key
reg [7:0] held_iie_char;             // ASCII character for repeat
reg [15:0] repeat_vbl_target;        // VBL count when next repeat should occur
reg c010_processed_this_strobe;      // Prevent multiple C010 processing per bus cycle
reg prev_strobe;                     // For edge detection

// 60Hz timing for repeat
reg [17:0] clk_60hz_counter;
reg [15:0] hz60_count;
localparam CLK_60HZ_PERIOD = 18'd233333; // 14MHz / 60Hz

// Repeat timing configuration (in VBL counts at 60Hz)
reg [7:0] repeat_delay_vbl;          // Initial delay before repeat starts
reg [7:0] repeat_rate_vbl;           // Interval between repeats

// IRQ generation (MAME keyglu_regen_irqs & Apple IIgs ROM $FF:BE5A):
// All $C026 data/status interrupts (response header, response payload, SRQ,
// Ctrl-OA-Esc Desk Manager, and Ctrl-OA-Delete Flush Buffer) share KeyGLU's
// DATA_FULL status bit ($C027[5]) and are gated on DATA_IRQEN ($C027[4]).
reg  kbd_srq_pending;
reg  mouse_srq_pending;
wire kbd_autopoll_off   = adb_mode[0];  // Set Modes bit0 = disable keyboard autopoll
wire mouse_autopoll_off = adb_mode[1];  // Set Modes bit1 = disable mouse autopoll
wire kbd_autopoll_active   = !kbd_autopoll_off   && ({4'd0, kbd_dev_addr}   == kbd_ctl_addr);
wire mouse_autopoll_active = !mouse_autopoll_off && ({4'd0, mouse_dev_addr} == mouse_ctl_addr);
reg  desk_mgr_pending;
reg  flush_kbd_pending;
reg  deskmgr_esc_held;
reg  flush_del_held;

wire c026_data_valid = cmd_response_ready | (pending_data > 3'd0) |
                       kbd_srq_pending | mouse_srq_pending |
                       desk_mgr_pending | flush_kbd_pending | pending_irq;
wire data_irq  = data_int & c026_data_valid;
wire mouse_irq = mouse_int & valid_mouse_data;
wire kbd_irq   = kbd_int & valid_kbd;
assign kbd_srq_irq = data_irq;
assign irq = mouse_irq | kbd_irq | data_irq;

// ADB controller internal RAM using bram module
reg [7:0] ram_addr;
reg [7:0] ram_din;
wire [7:0] ram_dout;
reg ram_wen;

// READ address is combinational (mirrors adb_rom_addr) so the registered BRAM
// output ram_dout is valid when CMD_EXEC captures it -- the same one-cycle
// settle the CMD->CMD_EXEC step gives the ROM. A registered ram_addr would make
// q_a lag one cycle, so a READ_MEM right after reset (ram_addr==0) returned
// mem[0] instead of the requested cell. That made ROM1's power-up check read
// keyuc $51 as $00 and cold-boot on every warm reset. WRITEs still use the
// registered ram_addr (set with ram_din/ram_wen together in the $08 handler).
wire [7:0] ram_addr_eff = ram_wen ? ram_addr : cmd_data[15:8];

bram #(
    .width_a(8),
    .widthad_a(8)
) adb_ram (
    .clock_a(CLK_14M),
    .wren_a(ram_wen),
    .address_a(ram_addr_eff),
    .data_a(ram_din),
    .q_a(ram_dout),

    // Port B unused
    .clock_b(CLK_14M),
    .wren_b(1'b0),
    .address_b(8'h00),
    .data_b(8'h00),
    .q_b()
);

// Apple IIe compatibility registers
reg [7:0] c025;

// PS/2 input handling - track toggle bits for edge detection
reg ps2_key_toggle_prev = 1'b0, ps2_mouse_toggle_prev = 1'b0;

// Modifier key states (moved up above with other regs)
reg caps_lock_state = 1'b0;

// PS/2 to Apple IIgs keyboard translation function
function [7:0] ps2_to_apple_key;
  input [8:0] ps2_scancode;  // ps2_key[8:0] - includes extended bit
  begin
    case(ps2_scancode) // PS/2 Scan Code Set 2 to Apple IIgs translation
      9'h000: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h001: ps2_to_apple_key = 8'h65;  // F9
      9'h002: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h003: ps2_to_apple_key = 8'h60;  // F5
      9'h004: ps2_to_apple_key = 8'h63;  // F3
      9'h005: ps2_to_apple_key = 8'h7A;  // F1
      9'h006: ps2_to_apple_key = 8'h78;  // F2
      9'h007: ps2_to_apple_key = 8'h7F;  // F12 (unmapped)
      9'h008: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h009: ps2_to_apple_key = 8'h6D;  // F10
      9'h00a: ps2_to_apple_key = 8'h64;  // F8
      9'h00b: ps2_to_apple_key = 8'h61;  // F6
      9'h00c: ps2_to_apple_key = 8'h76;  // F4
      9'h00d: ps2_to_apple_key = 8'h30;  // TAB
      9'h00e: ps2_to_apple_key = 8'h32;  // ~ (`)
      9'h00f: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h010: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h011: ps2_to_apple_key = 8'h37;  // LEFT ALT (command)
      9'h012: ps2_to_apple_key = 8'h38;  // LEFT SHIFT
      9'h013: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h014: ps2_to_apple_key = 8'h36;  // CTRL
      9'h015: ps2_to_apple_key = 8'h0C;  // Q
      9'h016: ps2_to_apple_key = 8'h12;  // 1
      9'h017: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h018: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h019: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h01a: ps2_to_apple_key = 8'h06;  // Z
      9'h01b: ps2_to_apple_key = 8'h01;  // S
      9'h01c: ps2_to_apple_key = 8'h00;  // A
      9'h01d: ps2_to_apple_key = 8'h0D;  // W
      9'h01e: ps2_to_apple_key = 8'h13;  // 2
      9'h01f: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h020: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h021: ps2_to_apple_key = 8'h08;  // C
      9'h022: ps2_to_apple_key = 8'h07;  // X
      9'h023: ps2_to_apple_key = 8'h02;  // D
      9'h024: ps2_to_apple_key = 8'h0E;  // E
      9'h025: ps2_to_apple_key = 8'h15;  // 4
      9'h026: ps2_to_apple_key = 8'h14;  // 3
      9'h027: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h028: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h029: ps2_to_apple_key = 8'h31;  // SPACE
      9'h02a: ps2_to_apple_key = 8'h09;  // V
      9'h02b: ps2_to_apple_key = 8'h03;  // F
      9'h02c: ps2_to_apple_key = 8'h11;  // T
      9'h02d: ps2_to_apple_key = 8'h0F;  // R
      9'h02e: ps2_to_apple_key = 8'h17;  // 5
      9'h02f: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h030: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h031: ps2_to_apple_key = 8'h2D;  // N
      9'h032: ps2_to_apple_key = 8'h0B;  // B
      9'h033: ps2_to_apple_key = 8'h04;  // H
      9'h034: ps2_to_apple_key = 8'h05;  // G
      9'h035: ps2_to_apple_key = 8'h10;  // Y
      9'h036: ps2_to_apple_key = 8'h16;  // 6
      9'h037: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h038: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h039: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h03a: ps2_to_apple_key = 8'h2E;  // M
      9'h03b: ps2_to_apple_key = 8'h26;  // J
      9'h03c: ps2_to_apple_key = 8'h20;  // U
      9'h03d: ps2_to_apple_key = 8'h1A;  // 7
      9'h03e: ps2_to_apple_key = 8'h1C;  // 8
      9'h03f: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h040: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h041: ps2_to_apple_key = 8'h2B;  // < (,)
      9'h042: ps2_to_apple_key = 8'h28;  // K
      9'h043: ps2_to_apple_key = 8'h22;  // I
      9'h044: ps2_to_apple_key = 8'h1F;  // O
      9'h045: ps2_to_apple_key = 8'h1D;  // 0
      9'h046: ps2_to_apple_key = 8'h19;  // 9
      9'h047: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h048: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h049: ps2_to_apple_key = 8'h2F;  // > (.)
      9'h04a: ps2_to_apple_key = 8'h2C;  // FORWARD SLASH
      9'h04b: ps2_to_apple_key = 8'h25;  // L
      9'h04c: ps2_to_apple_key = 8'h29;  // ;
      9'h04d: ps2_to_apple_key = 8'h23;  // P
      9'h04e: ps2_to_apple_key = 8'h1B;  // - (minus)
      9'h04f: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h050: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h051: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h052: ps2_to_apple_key = 8'h27;  // ' ("")
      9'h053: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h054: ps2_to_apple_key = 8'h21;  // [
      9'h055: ps2_to_apple_key = 8'h18;  // = 
      9'h056: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h057: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h058: ps2_to_apple_key = 8'h39;  // CAPSLOCK
      9'h059: ps2_to_apple_key = 8'h7B;  // RIGHT SHIFT
      9'h05a: ps2_to_apple_key = 8'h24;  // ENTER
      9'h05b: ps2_to_apple_key = 8'h1E;  // ]
      9'h05c: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h05d: ps2_to_apple_key = 8'h2A;  // BACKSLASH
      9'h05e: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h05f: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h060: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h061: ps2_to_apple_key = 8'h7F;  // International left shift (German <> key)
      9'h062: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h063: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h064: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h065: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h066: ps2_to_apple_key = 8'h33;  // BACKSPACE
      9'h067: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h068: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h069: ps2_to_apple_key = 8'h53;  // KP 1
      9'h06a: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h06b: ps2_to_apple_key = 8'h56;  // KP 4
      9'h06c: ps2_to_apple_key = 8'h59;  // KP 7
      9'h06d: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h06e: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h06f: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h070: ps2_to_apple_key = 8'h52;  // KP 0
      9'h071: ps2_to_apple_key = 8'h41;  // KP .
      9'h072: ps2_to_apple_key = 8'h54;  // KP 2
      9'h073: ps2_to_apple_key = 8'h57;  // KP 5
      9'h074: ps2_to_apple_key = 8'h58;  // KP 6
      9'h075: ps2_to_apple_key = 8'h5B;  // KP 8
      9'h076: ps2_to_apple_key = 8'h35;  // ESCAPE
      9'h077: ps2_to_apple_key = 8'h47;  // NUMLOCK (Mac keypad clear)
      9'h078: ps2_to_apple_key = 8'h7F;  // F11 -> Apple Reset key (was 0x67/F11)
      9'h079: ps2_to_apple_key = 8'h45;  // KP +
      9'h07a: ps2_to_apple_key = 8'h55;  // KP 3
      9'h07b: ps2_to_apple_key = 8'h4E;  // KP -
      9'h07c: ps2_to_apple_key = 8'h43;  // KP *
      9'h07d: ps2_to_apple_key = 8'h5C;  // KP 9
      9'h07e: ps2_to_apple_key = 8'h7F;  // SCROLL LOCK
      9'h07f: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h080: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h081: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h082: ps2_to_apple_key = 8'h7F;  // Invalid
      9'h083: ps2_to_apple_key = 8'h62;  // F7
      9'h084: ps2_to_apple_key = 8'h7F;  // Invalid
      // Extended keys (ps2_key[8] = 1) - these require special handling
      9'h111: ps2_to_apple_key = 8'h37;  // RIGHT ALT (command)
      9'h114: ps2_to_apple_key = 8'h36;  // RIGHT CTRL (extended ctrl)
      9'h11f: ps2_to_apple_key = 8'h3A;  // WINDOWS/APPLICATION KEY (option)
      9'h127: ps2_to_apple_key = 8'h3A;  // RIGHT GUI KEY (option)
      9'h12f: ps2_to_apple_key = 8'h3A;  // MENU/APPLICATION KEY (option)
      9'h14a: ps2_to_apple_key = 8'h4B;  // KP /
      9'h15a: ps2_to_apple_key = 8'h4C;  // KP ENTER
      9'h169: ps2_to_apple_key = 8'h77;  // END
      9'h16b: ps2_to_apple_key = 8'h3B;  // ARROW LEFT
      9'h16c: ps2_to_apple_key = 8'h73;  // HOME
      9'h170: ps2_to_apple_key = 8'h72;  // INSERT (HELP)
      9'h171: ps2_to_apple_key = 8'h75;  // DELETE
      9'h172: ps2_to_apple_key = 8'h3D;  // ARROW DOWN
      9'h174: ps2_to_apple_key = 8'h3C;  // ARROW RIGHT
      9'h175: ps2_to_apple_key = 8'h3E;  // ARROW UP
      9'h17a: ps2_to_apple_key = 8'h79;  // PGDN
      9'h17c: ps2_to_apple_key = 8'h69;  // PRTSCR (F13)
      9'h17d: ps2_to_apple_key = 8'h74;  // PGUP
      9'h17e: ps2_to_apple_key = 8'h71;  // CTRL+BREAK (F15)
      default: ps2_to_apple_key = 8'h7F;  // Unmapped keys
    endcase
  end
endfunction

// Key repeat timing calculation functions

function is_fast_repeat_key;
  input [7:0] key_code;  // Apple ADB key code
  begin
    // Fast repeat keys: arrows (0x3B-0x3E), space (0x31), delete (0x33)
    is_fast_repeat_key = (key_code == 8'h31) ||  // Space
                        (key_code == 8'h33) ||   // Delete  
                        (key_code >= 8'h3B && key_code <= 8'h3E); // Arrow keys
  end
endfunction

function is_repeatable_key;
  input [7:0] key_code;  // Apple ADB key code
  begin
    // Repeatable keys are ASCII keys (not modifiers / locks)
    is_repeatable_key = (key_code != 8'h36) &&   // Control
                       (key_code != 8'h37) &&    // Command
                       (key_code != 8'h38) &&    // Left Shift
                       (key_code != 8'h39) &&    // Caps Lock (state toggle, not repeat)
                       (key_code != 8'h3A) &&    // Option
                       (key_code != 8'h7B) &&    // Right Shift
                       (key_code != 8'h7F);      // Invalid
  end
endfunction


function is_keypad_key;
  input [6:0] adb_key;
  begin
    case (adb_key)
      7'h41, 7'h43, 7'h45, 7'h47, 7'h4B, 7'h4C, 7'h4E,
      7'h51, 7'h52, 7'h53, 7'h54, 7'h55, 7'h56, 7'h57, 7'h58, 7'h59, 7'h5B, 7'h5C:
        is_keypad_key = 1'b1;
      default:
        is_keypad_key = 1'b0;
    endcase
  end
endfunction

// Apple IIe ASCII conversion function 
function [7:0] adb_to_apple_iie_ascii;
  input [6:0] adb_key;     // ADB key code (0x00-0x7F)
  input       shift_mod;   // Shift modifier active
  input       ctrl_mod;    // Control modifier active  
  input       caps_mod;    // Caps lock active
  
  reg [7:0] normal_ascii;
  reg [7:0] shift_ascii;
  reg [7:0] ctrl_ascii;
  reg       is_letter;
  
  begin
    // Default values
    normal_ascii = 8'hFF;
    shift_ascii = 8'hFF;
    ctrl_ascii = 8'hFF;
    is_letter = 1'b0;
    
    // Basic character mappings
    case(adb_key)
      // Letters
      7'h00: begin normal_ascii = "a"; shift_ascii = "A"; ctrl_ascii = 8'h01; is_letter = 1'b1; end // A
      7'h01: begin normal_ascii = "s"; shift_ascii = "S"; ctrl_ascii = 8'h13; is_letter = 1'b1; end // S
      7'h02: begin normal_ascii = "d"; shift_ascii = "D"; ctrl_ascii = 8'h04; is_letter = 1'b1; end // D
      7'h03: begin normal_ascii = "f"; shift_ascii = "F"; ctrl_ascii = 8'h06; is_letter = 1'b1; end // F
      7'h04: begin normal_ascii = "h"; shift_ascii = "H"; ctrl_ascii = 8'h08; is_letter = 1'b1; end // H
      7'h05: begin normal_ascii = "g"; shift_ascii = "G"; ctrl_ascii = 8'h07; is_letter = 1'b1; end // G
      7'h06: begin normal_ascii = "z"; shift_ascii = "Z"; ctrl_ascii = 8'h1A; is_letter = 1'b1; end // Z
      7'h07: begin normal_ascii = "x"; shift_ascii = "X"; ctrl_ascii = 8'h18; is_letter = 1'b1; end // X
      7'h08: begin normal_ascii = "c"; shift_ascii = "C"; ctrl_ascii = 8'h03; is_letter = 1'b1; end // C
      7'h09: begin normal_ascii = "v"; shift_ascii = "V"; ctrl_ascii = 8'h16; is_letter = 1'b1; end // V
      7'h0B: begin normal_ascii = "b"; shift_ascii = "B"; ctrl_ascii = 8'h02; is_letter = 1'b1; end // B
      7'h0C: begin normal_ascii = "q"; shift_ascii = "Q"; ctrl_ascii = 8'h11; is_letter = 1'b1; end // Q
      7'h0D: begin normal_ascii = "w"; shift_ascii = "W"; ctrl_ascii = 8'h17; is_letter = 1'b1; end // W
      7'h0E: begin normal_ascii = "e"; shift_ascii = "E"; ctrl_ascii = 8'h05; is_letter = 1'b1; end // E
      7'h0F: begin normal_ascii = "r"; shift_ascii = "R"; ctrl_ascii = 8'h12; is_letter = 1'b1; end // R
      7'h10: begin normal_ascii = "y"; shift_ascii = "Y"; ctrl_ascii = 8'h19; is_letter = 1'b1; end // Y
      7'h11: begin normal_ascii = "t"; shift_ascii = "T"; ctrl_ascii = 8'h14; is_letter = 1'b1; end // T
      7'h1F: begin normal_ascii = "o"; shift_ascii = "O"; ctrl_ascii = 8'h0F; is_letter = 1'b1; end // O
      7'h20: begin normal_ascii = "u"; shift_ascii = "U"; ctrl_ascii = 8'h15; is_letter = 1'b1; end // U
      7'h22: begin normal_ascii = "i"; shift_ascii = "I"; ctrl_ascii = 8'h09; is_letter = 1'b1; end // I
      7'h23: begin normal_ascii = "p"; shift_ascii = "P"; ctrl_ascii = 8'h10; is_letter = 1'b1; end // P
      7'h25: begin normal_ascii = "l"; shift_ascii = "L"; ctrl_ascii = 8'h0C; is_letter = 1'b1; end // L
      7'h26: begin normal_ascii = "j"; shift_ascii = "J"; ctrl_ascii = 8'h0A; is_letter = 1'b1; end // J
      7'h28: begin normal_ascii = "k"; shift_ascii = "K"; ctrl_ascii = 8'h0B; is_letter = 1'b1; end // K
      7'h2D: begin normal_ascii = "n"; shift_ascii = "N"; ctrl_ascii = 8'h0E; is_letter = 1'b1; end // N
      7'h2E: begin normal_ascii = "m"; shift_ascii = "M"; ctrl_ascii = 8'h0D; is_letter = 1'b1; end // M
      
      // Numbers
      7'h12: begin normal_ascii = "1"; shift_ascii = "!"; ctrl_ascii = 8'hFF; end // 1
      7'h13: begin normal_ascii = "2"; shift_ascii = "@"; ctrl_ascii = 8'h00; end // 2  
      7'h14: begin normal_ascii = "3"; shift_ascii = "#"; ctrl_ascii = 8'hFF; end // 3
      7'h15: begin normal_ascii = "4"; shift_ascii = "$"; ctrl_ascii = 8'hFF; end // 4
      7'h17: begin normal_ascii = "5"; shift_ascii = "%"; ctrl_ascii = 8'hFF; end // 5
      7'h16: begin normal_ascii = "6"; shift_ascii = "^"; ctrl_ascii = 8'h1E; end // 6
      7'h1A: begin normal_ascii = "7"; shift_ascii = "&"; ctrl_ascii = 8'hFF; end // 7
      7'h1C: begin normal_ascii = "8"; shift_ascii = "*"; ctrl_ascii = 8'hFF; end // 8
      7'h19: begin normal_ascii = "9"; shift_ascii = "("; ctrl_ascii = 8'hFF; end // 9
      7'h1D: begin normal_ascii = "0"; shift_ascii = ")"; ctrl_ascii = 8'hFF; end // 0
      
      // Special keys
      7'h35: begin normal_ascii = 8'h1B; shift_ascii = 8'h1B; ctrl_ascii = 8'hFF; end // ESC
      7'h30: begin normal_ascii = 8'h09; shift_ascii = 8'h09; ctrl_ascii = 8'hFF; end // TAB
      7'h31: begin normal_ascii = 8'h20; shift_ascii = 8'h20; ctrl_ascii = 8'hFF; end // SPACE
      7'h24: begin normal_ascii = 8'h0D; shift_ascii = 8'h0D; ctrl_ascii = 8'hFF; end // RETURN
      7'h33: begin normal_ascii = 8'h7F; shift_ascii = 8'h7F; ctrl_ascii = 8'hFF; end // DELETE
      
      // Punctuation
      7'h29: begin normal_ascii = ";"; shift_ascii = ":"; ctrl_ascii = 8'hFF; end // ;
      7'h27: begin normal_ascii = "'"; shift_ascii = "\""; ctrl_ascii = 8'hFF; end // '
      7'h21: begin normal_ascii = "["; shift_ascii = "{"; ctrl_ascii = 8'h1B; end // [
      7'h1E: begin normal_ascii = "]"; shift_ascii = "}"; ctrl_ascii = 8'h1D; end // ]
      7'h2A: begin normal_ascii = 8'h5C; shift_ascii = "|"; ctrl_ascii = 8'h1C; end // \
      7'h2B: begin normal_ascii = ","; shift_ascii = "<"; ctrl_ascii = 8'hFF; end // ,
      7'h2F: begin normal_ascii = "."; shift_ascii = ">"; ctrl_ascii = 8'hFF; end // .
      7'h2C: begin normal_ascii = "/"; shift_ascii = "?"; ctrl_ascii = 8'h7F; end // /
      7'h32: begin normal_ascii = "`"; shift_ascii = "~"; ctrl_ascii = 8'hFF; end // `
      7'h1B: begin normal_ascii = "-"; shift_ascii = "_"; ctrl_ascii = 8'h1F; end // -
      7'h18: begin normal_ascii = "="; shift_ascii = "+"; ctrl_ascii = 8'hFF; end // =
      
      // Arrow keys
      7'h3B: begin normal_ascii = 8'h08; shift_ascii = 8'h08; ctrl_ascii = 8'hFF; end // LEFT
      7'h3C: begin normal_ascii = 8'h15; shift_ascii = 8'h15; ctrl_ascii = 8'hFF; end // RIGHT  
      7'h3D: begin normal_ascii = 8'h0A; shift_ascii = 8'h0A; ctrl_ascii = 8'hFF; end // DOWN
      7'h3E: begin normal_ascii = 8'h0B; shift_ascii = 8'h0B; ctrl_ascii = 8'hFF; end // UP

      // Numeric keypad (Apple IIgs Hardware Reference Table B-1: unaffected by Shift)
      7'h52: begin normal_ascii = "0";   shift_ascii = "0";   ctrl_ascii = 8'hFF; end // KP 0
      7'h53: begin normal_ascii = "1";   shift_ascii = "1";   ctrl_ascii = 8'hFF; end // KP 1
      7'h54: begin normal_ascii = "2";   shift_ascii = "2";   ctrl_ascii = 8'hFF; end // KP 2
      7'h55: begin normal_ascii = "3";   shift_ascii = "3";   ctrl_ascii = 8'hFF; end // KP 3
      7'h56: begin normal_ascii = "4";   shift_ascii = "4";   ctrl_ascii = 8'hFF; end // KP 4
      7'h57: begin normal_ascii = "5";   shift_ascii = "5";   ctrl_ascii = 8'hFF; end // KP 5
      7'h58: begin normal_ascii = "6";   shift_ascii = "6";   ctrl_ascii = 8'hFF; end // KP 6
      7'h59: begin normal_ascii = "7";   shift_ascii = "7";   ctrl_ascii = 8'hFF; end // KP 7
      7'h5B: begin normal_ascii = "8";   shift_ascii = "8";   ctrl_ascii = 8'hFF; end // KP 8
      7'h5C: begin normal_ascii = "9";   shift_ascii = "9";   ctrl_ascii = 8'hFF; end // KP 9
      7'h41: begin normal_ascii = ".";   shift_ascii = ".";   ctrl_ascii = 8'hFF; end // KP .
      7'h43: begin normal_ascii = "*";   shift_ascii = "*";   ctrl_ascii = 8'hFF; end // KP *
      7'h45: begin normal_ascii = "+";   shift_ascii = "+";   ctrl_ascii = 8'hFF; end // KP +
      7'h47: begin normal_ascii = 8'h1B; shift_ascii = 8'h1B; ctrl_ascii = 8'hFF; end // KP Clear (ESC)
      7'h4B: begin normal_ascii = "/";   shift_ascii = "/";   ctrl_ascii = 8'hFF; end // KP /
      7'h4C: begin normal_ascii = 8'h0D; shift_ascii = 8'h0D; ctrl_ascii = 8'hFF; end // KP Enter (CR)
      7'h4E: begin normal_ascii = "-";   shift_ascii = "-";   ctrl_ascii = 8'hFF; end // KP -
      7'h51: begin normal_ascii = "=";   shift_ascii = "=";   ctrl_ascii = 8'hFF; end // KP =
      
      default: begin 
        normal_ascii = 8'hFF; 
        shift_ascii = 8'hFF; 
        ctrl_ascii = 8'hFF; 
      end
    endcase
    
    // Apply modifier logic
    if (ctrl_mod && ctrl_ascii != 8'hFF) begin
      adb_to_apple_iie_ascii = ctrl_ascii;
    end else if (caps_mod && is_letter && normal_ascii >= "a" && normal_ascii <= "z") begin
      adb_to_apple_iie_ascii = shift_ascii;  // Caps lock = uppercase
    end else if (shift_mod) begin
      adb_to_apple_iie_ascii = (shift_ascii != 8'hFF) ? shift_ascii : normal_ascii;
    end else begin
      adb_to_apple_iie_ascii = normal_ascii;
    end
  end
endfunction

(* ramstyle = "M10K" *) reg [7:0] ps2_key_rom [0:511];
(* ramstyle = "M10K" *) reg [7:0] adb_ascii_rom [0:1023];
integer adb_rom_i;
initial begin
  for (adb_rom_i = 0; adb_rom_i < 512; adb_rom_i = adb_rom_i + 1)
    ps2_key_rom[adb_rom_i] = ps2_to_apple_key(adb_rom_i[8:0]);
  for (adb_rom_i = 0; adb_rom_i < 1024; adb_rom_i = adb_rom_i + 1)
    adb_ascii_rom[adb_rom_i] = adb_to_apple_iie_ascii(adb_rom_i[6:0], adb_rom_i[7], adb_rom_i[8], adb_rom_i[9]);
end

reg [7:0] held_apple_key;
reg       p1_valid;
reg [8:0] p1_scancode;
reg       p1_down;
reg       p1_is_mod;
reg       p1_mod_emit_r0;
reg       p2_valid;
reg [8:0] p2_scancode;
reg       p2_down;
reg [7:0] p2_apple_key;
reg       p2_ctrl_down;
reg       p2_cmd_down;

reg [7:0] ps2_rom_out;
always @(posedge CLK_14M) begin
  ps2_rom_out <= ps2_key_rom[ps2_key[8:0]];
end

wire [7:0] p1_apple_key  = (p1_scancode == 9'h059 && kbd_handler_id != 8'h03) ? 8'h38 : ps2_rom_out;
wire [6:0] ascii_rom_key = p1_valid ? p1_apple_key[6:0] :
                           ((state == CMD && cmd_len == 4'd0 && cmd == 8'h11) ? cmd_data[6:0] : held_apple_key[6:0]);
reg  [7:0] ascii_rom_out;
always @(posedge CLK_14M) begin
  ascii_rom_out <= adb_ascii_rom[{caps_lock_state, ctrl_down, shift_down, ascii_rom_key}];
end

// VBL-based timing conversion functions (matching GSplus exactly)
function [7:0] delay_to_vbl_count;
  input [2:0] delay_setting;  // ADB delay setting (0-7)
  begin
    // GSplus: if(tmp1 == 4) g_adb_repeat_delay = 0; else g_adb_repeat_delay = (tmp1 + 1) * 15;
    case (delay_setting)
      3'd0: delay_to_vbl_count = 8'd15;  // (0+1)*15 = 15 VBL
      3'd1: delay_to_vbl_count = 8'd30;  // (1+1)*15 = 30 VBL  
      3'd2: delay_to_vbl_count = 8'd45;  // (2+1)*15 = 45 VBL
      3'd3: delay_to_vbl_count = 8'd60;  // (3+1)*15 = 60 VBL
      3'd4: delay_to_vbl_count = 8'd0;   // No repeat (GSplus: tmp1 == 4)
      default: delay_to_vbl_count = 8'd45; // Default to 45 VBL for invalid values
    endcase
  end
endfunction

function [7:0] rate_to_vbl_count;
  input [3:0] rate_setting;    // ADB rate setting (0-9)
  input       fast_repeat;     // Fast repeat enabled for this key  
  reg [7:0] base_rate;
  reg [3:0] tmp1;
  begin
    // GSplus logic: if(g_rom_version >= 3) tmp1 = 9 - tmp1; (assume ROM3)
    tmp1 = 4'd9 - rate_setting;
    
    // GSplus rate conversion
    case (tmp1)
      4'd0: base_rate = 8'd1;    // GSplus: g_adb_repeat_rate = 1
      4'd1: base_rate = 8'd2;    // GSplus: g_adb_repeat_rate = 2  
      4'd2: base_rate = 8'd3;    // GSplus: g_adb_repeat_rate = 3
      4'd3: base_rate = 8'd3;    // GSplus: g_adb_repeat_rate = 3
      4'd4: base_rate = 8'd4;    // GSplus: g_adb_repeat_rate = 4
      4'd5: base_rate = 8'd5;    // GSplus: g_adb_repeat_rate = 5
      4'd6: base_rate = 8'd7;    // GSplus: g_adb_repeat_rate = 7
      4'd7: base_rate = 8'd15;   // GSplus: g_adb_repeat_rate = 15
      4'd8: base_rate = 8'd30;   // GSplus: g_adb_repeat_rate = 30 (ROM3)
      4'd9: base_rate = 8'd60;   // GSplus: g_adb_repeat_rate = 60 (ROM3)
      default: base_rate = 8'd3; // Default to 3 VBL
    endcase
    
    // Apply fast repeat (GSplus doesn't seem to implement this in the rates)
    // Keep simple for now - fast repeat handled elsewhere in GSplus
    rate_to_vbl_count = base_rate;
  end
endfunction

// Combinational output for same-cycle reads (bypasses registered dout)
// This is needed because the CPU reads data in the same cycle as the address is presented
reg [7:0] dout_comb_reg;
assign dout_comb = dout_comb_reg;

always @(*) begin
  // Default to registered dout
  dout_comb_reg = dout;

  // Override for specific addresses that need combinational response
  casez (addr)
    8'h24: begin  // $C024 - Mouse Data
      if (rw) begin
        if (valid_mouse_data) begin
          if (mouse_coord)
            dout_comb_reg = c024_y_latch;                  // Frozen Y + ~btn0 from X read
          else
            dout_comb_reg = {~mouse_btn1, mouse_emit_x};    // Clamped X + ~btn1
        end else begin
          // No new data - return appropriate "no movement" value with live button0/button1 bits
          if (mouse_coord)
            dout_comb_reg = {~mouse_btn0, 7'b0000000};     // Y: ~btn0, dy=0
          else
            dout_comb_reg = {~mouse_btn1, 7'b0000000};     // X: ~btn1, dx=0
        end
      end
    end
    8'h25: begin  // $C025 - Modifier Key Register
      // Must be combinational: the registered `dout` default (above) can hold a
      // stale value from a prior ADB read. The ROM's Ctrl-OA-Esc handler reads
      // $C025 (FF:BE8E) immediately AFTER the $C026 desk-mgr read, so the stale
      // dout still held 0x20 -> bit0 (shift) read as 0 and Ctrl-OA-SHIFT-Esc fell
      // through to the Desk Accessories menu instead of the direct Control Panel.
      if (rw)
        dout_comb_reg = {cmd_down, option_down, mod_latch, keypad_mod, c025[3], caps_lock_state, ctrl_down, shift_down};
    end
    8'h27: begin  // $C027 - ADB Status
      if (rw) begin
        dout_comb_reg = {
          valid_mouse_data,                        // bit 7: mouse data valid ONLY (see $C027 reg path)
          mouse_int,                               // bit 6: mouse interrupt enable
          c026_data_valid,                         // bit 5: data valid (cmd response, SRQ, DeskMgr, or Flush)
          data_int,                                // bit 4: data interrupt enable
          valid_kbd,                               // bit 3: keyboard data valid
          kbd_int,                                 // bit 2: keyboard interrupt enable
          mouse_coord,                             // bit 1: mouse coordinate flag
          cmd_full                                 // bit 0: command full
        };
      end
    end
    8'h26: begin  // $C026 - ADB Command/Data
      if (rw) begin
        case (state)
          IDLE: begin
            if (cmd_response_ready) begin
              if (pending_data > 3'd0)
                dout_comb_reg = 8'h80 | {5'd0, pending_data - 3'd1};
              else
                dout_comb_reg = 8'h80;
            end else begin
              dout_comb_reg = ((kbd_srq_pending | mouse_srq_pending) ? 8'h08 : 8'h00) |
                              ((pending_irq | flush_kbd_pending) ? 8'h10 : 8'h00) |
                              (desk_mgr_pending ? 8'h20 : 8'h00);
            end
          end
          DATA: dout_comb_reg = data[7:0];
          default: dout_comb_reg = dout;
        endcase
`ifdef DEBUG_VERBOSE
        if (strobe && cmd_response_ready)
          $display("ADB C026_COMB: state=%0d rw=%d cmd_ready=%d pending=%d data[7:0]=%02h -> comb=%02h",
                   state, rw, cmd_response_ready, pending_data, data[7:0], dout_comb_reg);
`endif
      end
    end
    8'b0000_????: begin  // $C000-$C00F - Keyboard data readback
      if (rw) begin
        dout_comb_reg = K;
      end
    end
    8'h10: begin  // $C010 - bit 7 any-key-down (GLU register 5), bits 6:0 key
      if (rw) begin
        dout_comb_reg = {akd, K[6:0]};
      end
    end
    default: begin
      // Use registered dout for other addresses
      dout_comb_reg = dout;
    end
  endcase
end

always @(posedge CLK_14M) begin

  // Stretch command $10 (resetSys) warm reset across >= 2 1MHz CPU cycles
  if (cold_reset)
    sys_reset_cnt <= 6'd0;
  else if (sys_reset_cnt != 6'd0)
    sys_reset_cnt <= sys_reset_cnt - 6'd1;

  // Reset handling
  if (reset | soft_reset) begin
    soft_reset <= 1'b0;
    if (reset) begin
      data_int <= 1'b0;
      mouse_int <= 1'b0;
      kbd_int <= 1'b0;
    end
    state <= IDLE;
    pending_data <= 3'd0;
    pending_irq <= 1'b0;
    cmd_full <= 1'b0;
    cmd_timeout <= 16'd0;
    valid_mouse_data <= 1'b0;
    valid_kbd <= 1'b0;
    mouse_coord <= 1'b0;
    cmd_response_ready <= 1'b0;
    strobe_prev <= 1'b0;
    rw_prev <= 1'b1;  // Initialize to read (high) so first write is detected
    c024_was_read <= 1'b0;
    c025_was_read <= 1'b0;
    c026_status_read_with_data <= 1'b0;
    deskmgr_read_with_pending <= 1'b0;
    flush_read_with_pending <= 1'b0;
    c026_data_byte_read <= 1'b0;

    // Initialize command processing registers
    cmd <= 8'd0;
    cmd_len <= 4'd0;
    cmd_data <= 72'd0;
    initial_cmd_len <= 4'd0;
    cmd12_b0 <= 8'h00;
    cmd12_b1 <= 8'h00;
    cmd13_b0 <= 8'h00;
    cmd13_b1 <= 8'h00;

    // Initialize repeat timing registers

    // Initialize Apple IIe compatibility register
    c025 <= 8'd0;

    // Initialize output register
    dout <= 8'd0;

    // Initialize data register with ADB ready status (GSplus-style)
    // Set bit 3 (0x08) = SRQ flag to indicate ADB controller is ready
    data <= 32'h00000008;  // SRQ bit set, indicating ADB ready for keyboard operations
    
    // Initialize device addresses
    kbd_ctl_addr <= 8'd2;
    mouse_ctl_addr <= 8'd3;
    kbd_dev_addr <= 4'd2;
    mouse_dev_addr <= 4'd3;
    kbd_handler_id <= 8'h02;
    mouse_handler_id <= 8'h01;
    kbd_reg2_lo <= 8'hFF;
    srq_enable <= 16'h0004;
    adb_mode <= 8'd0;
    repeat_info <= 8'h23;
    char_set <= 8'd0;
    layout <= 8'd0;
    
    // Keyuc (ADB micro) RAM control during reset. On a COLD/power-on reset,
    // wipe the power-up flag at $51 ($A5) so ROM1's power-up check sees a fresh
    // machine and does a full cold boot. On a WARM reset (Ctrl-F11) the flag is
    // PRESERVED -- the real ADB micro keeps power across a Ctrl-Reset -- so ROM1
    // reads $A5 and warm-boots. (Paired with the READ_MEM 1-cycle latency fix;
    // without both, ROM1 always cold-boots on every reset.) ROM3 ignores this
    // and uses CYAREG bit 6 instead, so it is unaffected either way.
    if (cold_reset) begin
      ram_addr <= 8'h51;
      ram_din  <= 8'h00;
      ram_wen  <= 1'b1;
      e2_50hz  <= 1'b0;
    end else begin
      ram_wen  <= 1'b0;
      ram_addr <= 8'h00;
      ram_din  <= 8'h00;
    end
    
    // PS/2 input tracking & held modifier preservation across warm/kbd resets:
    // Only zero modifier states on initial power-up (!pwr_init_done). During
    // reset, keep tracking PS/2 modifier & F11 make/break events so Ctrl+F11
    // releases cleanly and held Open-Apple / Closed-Apple survive reset into
    // the ROM's self-test / boot-override check!
    ps2_mouse_toggle_prev <= ps2_mouse[24];
    mouse_acc_x <= 11'sd0;
    mouse_acc_y <= 11'sd0;
    c024_y_latch <= {~mouse_btn0, 7'b0000000};
    mouse_new_during_pair <= 1'b0;
    mod_latch   <= 1'b0;
    keypad_mod  <= 1'b0;
    if (!pwr_init_done) begin
      pwr_init_done       <= 1'b1;
      ps2_key_toggle_prev <= ps2_key[10];
      shift_l             <= 1'b0; shift_r <= 1'b0;
      ctrl_l              <= 1'b0; ctrl_r  <= 1'b0;
      cmd_l               <= 1'b0; cmd_r   <= 1'b0;
      opt_l               <= 1'b0; opt_r   <= 1'b0;
      shift_down          <= 1'b0;
      ctrl_down           <= 1'b0;
      cmd_down            <= 1'b0;
      option_down         <= 1'b0;
      caps_lock_state     <= 1'b0;
      reset_key_down      <= 1'b0;
      selftest_override_prev <= 1'b0;
      capslock            <= 1'b0;
      open_apple          <= 1'b0;
      closed_apple        <= 1'b0;
      apple_shift         <= 1'b0;
      apple_ctrl          <= 1'b0;
      mouse_btn0          <= 1'b0;
      mouse_btn1          <= 1'b0;
      c024_y_latch        <= 8'h80;
      e2_50hz             <= 1'b0;
    end else begin
      ps2_key_toggle_prev <= ps2_key[10];
      // For a 3-key Ctrl+Alt+F11 cold reset (Open-Apple held WITHOUT Closed-Apple),
      // clear the latched Open-Apple state during reset so a finger lingering on Alt
      // across our millisecond SmartPort boot doesn't trigger A2DeskTop's Open-Apple
      // quit-to-Bitsy-Bye shortcut, while preserving both modifiers when Open-Apple +
      // Closed-Apple are held together for the 4-key Apple IIgs ROM Self-Test.
      if (!((cmd_l | cmd_r) && (opt_l | opt_r)) && !selftest_override) begin
        cmd_l <= 1'b0; cmd_r <= 1'b0;
        cmd_down <= 1'b0; open_apple <= 1'b0;
      end
      if (ps2_key[10] != ps2_key_toggle_prev) begin
        case (ps2_key[8:0])
          9'h012: begin shift_l <= ps2_key[9]; if (!selftest_override) begin shift_down <= ps2_key[9] | shift_r; apple_shift <= ps2_key[9] | shift_r; end end
          9'h059: begin shift_r <= ps2_key[9]; if (!selftest_override) begin shift_down <= shift_l | ps2_key[9]; apple_shift <= shift_l | ps2_key[9]; end end
          9'h014: begin ctrl_l  <= ps2_key[9]; if (!selftest_override) begin ctrl_down  <= ps2_key[9] | ctrl_r;  apple_ctrl  <= ps2_key[9] | ctrl_r;  end end
          9'h114: begin ctrl_r  <= ps2_key[9]; if (!selftest_override) begin ctrl_down  <= ctrl_l  | ps2_key[9]; apple_ctrl  <= ctrl_l  | ps2_key[9]; end end
          9'h011: begin cmd_l   <= ps2_key[9]; if (!selftest_override) begin cmd_down   <= ps2_key[9] | cmd_r;   open_apple  <= ps2_key[9] | cmd_r;   end end
          9'h111: begin cmd_r   <= ps2_key[9]; if (!selftest_override) begin cmd_down   <= cmd_l   | ps2_key[9]; open_apple  <= cmd_l   | ps2_key[9]; end end
          9'h11f: begin opt_l   <= ps2_key[9]; if (!selftest_override) begin option_down <= ps2_key[9] | opt_r;  closed_apple <= ps2_key[9] | opt_r;  end end
          9'h127, 9'h12f: begin opt_r <= ps2_key[9]; if (!selftest_override) begin option_down <= opt_l | ps2_key[9]; closed_apple <= opt_l | ps2_key[9]; end end
          default: ;
        endcase
        if (ps2_key[8:0] == 9'h078)
          reset_key_down <= ps2_key[9];
      end
      if (selftest_override) begin
        cmd_down <= 1'b1; option_down <= 1'b1; ctrl_down <= 1'b1;
        open_apple <= 1'b1; closed_apple <= 1'b1; apple_ctrl <= 1'b1;
      end else if (selftest_override_prev) begin
        cmd_down <= cmd_l | cmd_r; option_down <= opt_l | opt_r; ctrl_down <= ctrl_l | ctrl_r;
        open_apple <= cmd_l | cmd_r; closed_apple <= opt_l | opt_r; apple_ctrl <= ctrl_l | ctrl_r;
      end
      selftest_override_prev <= selftest_override;
    end

    // Apple IIe compatibility
    CLR80COL <= 1'b0;
    STORE80 <= 1'b0;
    RAMRD <= 1'b0;
    RAMWRT <= 1'b0;
    ALTZP <= 1'b0;
    
    // Keyboard status outputs (character latch & AKD clear on reset; modifiers preserved above)
    akd <= 1'b0;
    akd_held <= 128'd0;
    akd_last_key <= 7'd0;
    akd_last_released <= 1'b1;
    K <= 8'd0;
    kbd_strobe <= 1'b0;
    
    // Initialize ADB devices
    device_present <= 16'b0000_0000_0000_1100;  // Devices 2 (kbd) and 3 (mouse) present
    for (int i = 0; i < 16; i++) begin
      device_data_pending[i] <= 8'h00;
      for (int j = 0; j < 4; j++) begin
        device_registers[i][j] <= 8'h00;
      end
    end
    
    // Set up keyboard device (address 2) default registers
    device_registers[2][0] <= 8'h00;  // Register 0: Key data
    device_registers[2][1] <= 8'h00;  // Register 1: LEDs (if any)
    device_registers[2][2] <= 8'h00;  // Register 2: Exceptional event data
    device_registers[2][3] <= 8'h02;  // Register 3: Device ID - keyboard handler ID
    
    // Set up mouse device (address 3) default registers (bit 7 = 1 = buttons released)
    device_registers[3][0] <= 8'h80;  // Register 0 MSB: ~btn0 (1=up) + dy=0
    device_registers[3][1] <= 8'h80;  // Register 0 LSB: ~btn1 (1=up) + dx=0
    device_registers[3][2] <= 8'h00;  // Register 2: Class data
    device_registers[3][3] <= 8'h01;  // Register 3: Device ID - mouse handler ID
    
    // Initialize keyboard FIFO
    kbd_fifo_head <= 4'd0;
    kbd_fifo_tail <= 4'd0;
    kbd_fifo_count <= 4'd0;
    kbd_strobe <= 1'b0;
    for (int i = 0; i < MAX_KBD_BUF; i++) begin
      kbd_fifo[i] <= 8'h00;
    end

    // ADB R0 16-entry FIFO
    kbd_r0_head <= 4'd0;
    kbd_r0_tail <= 4'd0;
    kbd_r0_cnt  <= 5'd0;
    for (int i = 0; i < 16; i++) begin
      kbd_r0_fifo[i] <= 8'h00;
    end
    kbd_srq_pending <= 1'b0;
    mouse_srq_pending <= 1'b0;
    desk_mgr_pending <= 1'b0;
    flush_kbd_pending <= 1'b0;
    deskmgr_esc_held <= 1'b0;
    flush_del_held <= 1'b0;
    
    // Initialize key repeat state
    ps2_key_held <= 1'b0;
    held_ps2_key <= 9'd0;
    held_apple_key <= 8'h7F;
    held_iie_char <= 8'd0;
    p1_valid <= 1'b0;
    p1_scancode <= 9'd0;
    p1_down <= 1'b0;
    p1_is_mod <= 1'b0;
    p1_mod_emit_r0 <= 1'b0;
    p2_valid <= 1'b0;
    p2_scancode <= 9'd0;
    p2_down <= 1'b0;
    p2_apple_key <= 8'h7F;
    p2_ctrl_down <= 1'b0;
    p2_cmd_down <= 1'b0;
    repeat_vbl_target <= 16'd0;
    c010_processed_this_strobe <= 1'b0;
    prev_strobe <= 1'b0;

    // Initialize 60Hz timing
    clk_60hz_counter <= 18'd0;
    hz60_count <= 16'd0;
    repeat_delay_vbl <= 8'd45;              // Default: 45 VBL = 750ms @ 60Hz
    repeat_rate_vbl <= 8'd3;                // Default: 3 VBL = ~20 repeats/sec
  end else begin
    // Default RAM control signals (override when needed)
    ram_wen <= 1'b0;
    p1_valid <= 1'b0;
    p2_valid <= 1'b0;
    
    // Track PS/2 toggle bits for edge detection
    ps2_key_toggle_prev <= ps2_key[10];
    ps2_mouse_toggle_prev <= ps2_mouse[24];
    
    // Track strobe signal to detect transaction boundaries
    prev_strobe <= strobe;
    
    // Clear C010 processing flag when strobe goes low (end of bus transaction)
    if (prev_strobe && !strobe) begin
      c010_processed_this_strobe <= 1'b0;
    end
    
    // Generate 60Hz counter from 14MHz clock
    if (clk_60hz_counter >= CLK_60HZ_PERIOD - 1) begin
      clk_60hz_counter <= 18'd0;
      hz60_count <= hz60_count + 16'd1;  // Increment 60Hz counter
    end else begin
      clk_60hz_counter <= clk_60hz_counter + 18'd1;
    end
    
    // Any-key-down release. Runs every clock; a key press in the same cycle
    // is handled below and wins (later non-blocking assignment).
    if (akd && kbd_fifo_count <= 4'd1 &&
        (rom_select ? (akd_held == 128'd0) : akd_last_released))
      akd <= 1'b0;

    // Release forced selftest modifiers cleanly if selftest_override drops after reset
    if (selftest_override) begin
      cmd_down <= 1'b1; option_down <= 1'b1; ctrl_down <= 1'b1;
      open_apple <= 1'b1; closed_apple <= 1'b1; apple_ctrl <= 1'b1;
    end else if (selftest_override_prev) begin
      cmd_down <= cmd_l | cmd_r; option_down <= opt_l | opt_r; ctrl_down <= ctrl_l | ctrl_r;
      open_apple <= cmd_l | cmd_r; closed_apple <= opt_l | opt_r; apple_ctrl <= ctrl_l | ctrl_r;
    end
    selftest_override_prev <= selftest_override;

    // PS/2 keyboard event processing
    // MiSTer toggles bit 10 on every key press/release - if toggle changed, it's a valid new event
    if (ps2_key[10] != ps2_key_toggle_prev) begin
`ifdef DEBUG_VERBOSE
      $display("ADB: PS2 KEY EVENT: key=%03h down=%0d", ps2_key[8:0], ps2_key[9]);
`endif
      
      // Handle Caps Lock on the physical key-down edge only. MiSTer PS/2
      // input reports both press and release, so toggling on every event
      // would immediately cancel the latch when the key is released.
      // Synthesize a full ADB press+release pair for each activation so
      // the diag ADB keyboard test sees both halves.
      if (ps2_key[8:0] == 9'h058 && ps2_key[9]) begin
        caps_lock_state <= ~caps_lock_state;
        capslock <= ~caps_lock_state;
        mod_latch <= 1'b1;
        if (kbd_r0_cnt <= 5'd14) begin
          kbd_r0_fifo[kbd_r0_head]        <= 8'h39; // press (bit7=0)
          kbd_r0_fifo[kbd_r0_head + 4'd1] <= 8'hB9; // release (bit7=1)
          kbd_r0_head <= kbd_r0_head + 4'd2;
          kbd_r0_cnt  <= kbd_r0_cnt + 5'd2;
          device_data_pending[2] <= 8'h01;
        end else if (kbd_r0_cnt == 5'd15) begin
          kbd_r0_fifo[kbd_r0_head] <= 8'h39;
          kbd_r0_head <= kbd_r0_head + 4'd1;
          kbd_r0_cnt  <= 5'd16;
          device_data_pending[2] <= 8'h01;
        end
        // If both slots full, the tap is dropped silently; the test
        // accepts the next one after the host drains via TALK R0.
        if (kbd_autopoll_active)
          valid_kbd <= 1'b1;
        else if (srq_enable[kbd_dev_addr])
          kbd_srq_pending <= 1'b1;
      end
      
      // Handle modifier keys independently for Left & Right sides
      case(ps2_key[8:0])
        9'h012: begin
          shift_l <= ps2_key[9];
          if (!selftest_override) begin
            if ((ps2_key[9] | shift_r) != shift_down) mod_latch <= 1'b1;
            shift_down  <= ps2_key[9] | shift_r;
            apple_shift <= ps2_key[9] | shift_r;
          end
        end
        9'h059: begin
          shift_r <= ps2_key[9];
          if (!selftest_override) begin
            if ((shift_l | ps2_key[9]) != shift_down) mod_latch <= 1'b1;
            shift_down  <= shift_l | ps2_key[9];
            apple_shift <= shift_l | ps2_key[9];
          end
        end
        9'h014: begin
          ctrl_l <= ps2_key[9];
          if (!selftest_override) begin
            if ((ps2_key[9] | ctrl_r) != ctrl_down) mod_latch <= 1'b1;
            ctrl_down  <= ps2_key[9] | ctrl_r;
            apple_ctrl <= ps2_key[9] | ctrl_r;
          end
        end
        9'h114: begin
          ctrl_r <= ps2_key[9];
          if (!selftest_override) begin
            if ((ctrl_l | ps2_key[9]) != ctrl_down) mod_latch <= 1'b1;
            ctrl_down  <= ctrl_l | ps2_key[9];
            apple_ctrl <= ctrl_l | ps2_key[9];
          end
        end
        9'h011: begin
          cmd_l <= ps2_key[9];
          if (!selftest_override) begin
            if ((ps2_key[9] | cmd_r) != cmd_down) mod_latch <= 1'b1;
            cmd_down   <= ps2_key[9] | cmd_r;
            open_apple <= ps2_key[9] | cmd_r;
          end
        end
        9'h111: begin
          cmd_r <= ps2_key[9];
          if (!selftest_override) begin
            if ((cmd_l | ps2_key[9]) != cmd_down) mod_latch <= 1'b1;
            cmd_down   <= cmd_l | ps2_key[9];
            open_apple <= cmd_l | ps2_key[9];
          end
        end
        9'h11f: begin
          opt_l <= ps2_key[9];
          if (!selftest_override) begin
            if ((ps2_key[9] | opt_r) != option_down) mod_latch <= 1'b1;
            option_down  <= ps2_key[9] | opt_r;
            closed_apple <= ps2_key[9] | opt_r;
          end
        end
        9'h127, 9'h12f: begin
          opt_r <= ps2_key[9];
          if (!selftest_override) begin
            if ((opt_l | ps2_key[9]) != option_down) mod_latch <= 1'b1;
            option_down  <= opt_l | ps2_key[9];
            closed_apple <= opt_l | ps2_key[9];
          end
        end
        default: ;
      endcase
      
      // Track F11 (PS/2 0x078) as the Apple Reset key
      // Reset key is special - it doesn't generate characters but signals reset intent
      if (ps2_key[8:0] == 9'h078) begin  // F11 -> Reset key
        reset_key_down <= ps2_key[9];  // Track press/release state
`ifdef DEBUG_ADB
        if (ps2_key[9]) begin
          $display("ADB: RESET KEY (F11) PRESSED - ctrl_down=%0d open_apple=%0d closed_apple=%0d", ctrl_down, open_apple, closed_apple);
        end else begin
          $display("ADB: RESET KEY (F11) RELEASED");
        end
`endif
      end

      // Process normal keys (not caps lock or reset key), and — when keyboard
      // autopoll is OFF — also the modifier keys.
      //
      // A real ADB keyboard emits Register-0 make/break keycodes for the
      // modifier keys (Control=$36, Command=$37, Shift=$38, Option=$3A) exactly
      // like any other key; the $C025 modifier byte is maintained separately by
      // the ADB GLU. Games that disable autopoll and read raw keycodes via SRQ
      // (e.g. Wolfenstein 3D IIgs: Control=fire, Option=strafe, Shift=run) rely
      // on those R0 events. So in autopoll-OFF mode we let modifiers generate R0
      // keycodes too. In autopoll-ON mode we keep them OUT of R0 (state via
      // $C025 only) to match the normal IIgs keyboard path and the ADB diag
      // test. Modifiers have temp_iie_char==$FF so they never reach the IIe
      // ASCII FIFO or the auto-repeat path regardless of mode.
      //
      // Caps Lock (0x058) is handled above with a synthesized press+release
      // pair — skip it here. F11 (0x078) is bound to the Apple Reset key combo.
      // Stage 0 of 2-M10K keyboard translation pipeline: ps2_key_rom reads ps2_key[8:0] on this posedge.
      if (((ps2_key[8:0] != 9'h012 && ps2_key[8:0] != 9'h059 &&  // Shift
            ps2_key[8:0] != 9'h014 && ps2_key[8:0] != 9'h114 &&  // Ctrl
            ps2_key[8:0] != 9'h011 && ps2_key[8:0] != 9'h111 &&  // Alt (Command)
            ps2_key[8:0] != 9'h11f && ps2_key[8:0] != 9'h127 && ps2_key[8:0] != 9'h12f) // Win/Menu (Option)
           || !kbd_autopoll_active) &&
          ps2_key[8:0] != 9'h058 &&                             // Caps Lock
          ps2_key[8:0] != 9'h078) begin                         // F11 (Reset key)
        p1_valid    <= 1'b1;
        p1_scancode <= ps2_key[8:0];
        p1_down     <= ps2_key[9];
        p1_is_mod   <= ((ps2_key[8:0] == 9'h012 || ps2_key[8:0] == 9'h059) && kbd_handler_id != 8'h03) ||
                       ps2_key[8:0] == 9'h014 || ps2_key[8:0] == 9'h114 ||
                       ps2_key[8:0] == 9'h011 || ps2_key[8:0] == 9'h111 ||
                       ps2_key[8:0] == 9'h11f || ps2_key[8:0] == 9'h127 || ps2_key[8:0] == 9'h12f;
        case (ps2_key[8:0])
          9'h012: p1_mod_emit_r0 <= !shift_r;
          9'h059: p1_mod_emit_r0 <= !shift_l;
          9'h014: p1_mod_emit_r0 <= !ctrl_r;
          9'h114: p1_mod_emit_r0 <= !ctrl_l;
          9'h011: p1_mod_emit_r0 <= !cmd_r;
          9'h111: p1_mod_emit_r0 <= !cmd_l;
          9'h11f: p1_mod_emit_r0 <= !opt_r;
          9'h127, 9'h12f: p1_mod_emit_r0 <= !opt_l;
          default: p1_mod_emit_r0 <= 1'b1;
        endcase
      end
    end

    // Stage 1: ps2_rom_out (p1_apple_key) is valid; adb_ascii_rom reads {mods, p1_apple_key} on this posedge.
    if (p1_valid) begin
      p2_valid     <= (p1_apple_key != 8'h7F) && (!p1_is_mod || p1_mod_emit_r0);
      p2_scancode  <= p1_scancode;
      p2_down      <= p1_down;
      p2_apple_key <= p1_apple_key;
      p2_ctrl_down <= ctrl_down;
      p2_cmd_down  <= cmd_down;
    end

    // Stage 2: ascii_rom_out is valid; commit FIFO / K / AKD / R0 / repeat state.
    if (p2_valid) begin
      if (p2_down) begin  // Key pressed (not released)
`ifdef DEBUG_VERBOSE
        $display("ADB: PS2 KEY DOWN: PS2=%03h Apple=%02h", p2_scancode, p2_apple_key);
`endif
        // Special Apple IIgs microcontroller combos intercepted BEFORE $C000/FIFO:
        //   1. Ctrl-Command-Esc    -> Desk Manager ($C026 bit 5 = 0x20, NO ESC in $C000!)
        //   2. Ctrl-Command-Delete -> Flush Buffer ($C026 bit 4 = 0x10, flushes FIFO/K!)
        if (p2_apple_key == 8'h35 && p2_ctrl_down && p2_cmd_down) begin
          desk_mgr_pending <= 1'b1;
          deskmgr_esc_held <= 1'b1;
`ifdef DEBUG_DESKMGR
          $display("DESKMGR: Esc down ctrl=%0d cmd=%0d shift=%0d data_int=%0d -> intercepted",
                   p2_ctrl_down, p2_cmd_down, shift_down, data_int);
`endif
        end else if ((p2_apple_key == 8'h33 || p2_apple_key == 8'h75) && p2_ctrl_down && p2_cmd_down) begin
          flush_kbd_pending <= 1'b1;
          flush_del_held <= 1'b1;
          ps2_key_held <= 1'b0;
          held_ps2_key <= 9'd0;
          held_apple_key <= 8'h7F;
          held_iie_char <= 8'd0;
          repeat_vbl_target <= 16'd0;
          c025[3] <= 1'b0;
          kbd_fifo_head <= 4'd0;
          kbd_fifo_tail <= 4'd0;
          kbd_fifo_count <= 4'd0;
          K <= {1'b0, K[6:0]};
          kbd_strobe <= 1'b0;
          valid_kbd <= 1'b0;
          akd <= 1'b0;
        end else begin
          // Track physical held state for TALK Kbd R2 Delete bit in both modes
          if (ascii_rom_out != 8'hFF)
            akd_held[p2_apple_key[6:0]] <= 1'b1;

          if (kbd_autopoll_active) begin
            // Character key down in autopoll mode: update $C000/FIFO/AKD/$C025/$C027[3]
            if (ascii_rom_out != 8'hFF) begin
              akd <= 1'b1;
              akd_last_key <= p2_apple_key[6:0];
              akd_last_released <= 1'b0;
              mod_latch <= 1'b0;
              valid_kbd <= 1'b1;
            end

            // Only ASCII keys auto-repeat (matches the IIe $C000 repeat path).
            if (is_repeatable_key(p2_apple_key) && ascii_rom_out != 8'hFF) begin
              ps2_key_held <= 1'b1;
              held_ps2_key <= p2_scancode;       // Store PS/2 scancode
              held_apple_key <= p2_apple_key;    // Cache ADB keycode for 0-ROM repeat
              held_iie_char <= ascii_rom_out;    // Store ASCII for repeat
              repeat_vbl_target <= hz60_count + {8'd0, repeat_delay_vbl};
            end

            // Only populate the IIe keyboard FIFO / K register for keys
            // that produce an ASCII character. Bit 7 of each FIFO entry carries
            // the keypad flag ($C025[4]) so queued keys retain their keypad bit.
            if (ascii_rom_out != 8'hFF &&
                kbd_fifo_count < MAX_KBD_BUF[3:0]) begin
              kbd_fifo[kbd_fifo_head[2:0]] <= {is_keypad_key(p2_apple_key[6:0]), ascii_rom_out[6:0]};
              kbd_fifo_head <= (kbd_fifo_head + 4'd1) & 4'd7;  // MAX_KBD_BUF-1 mask
              kbd_fifo_count <= kbd_fifo_count + 4'd1;

`ifdef DEBUG_ADB
              $display("ADB: Setting K register: PS2=%03h Apple=%02h ASCII=%02h", p2_scancode, p2_apple_key, ascii_rom_out);
`endif
              if (kbd_fifo_count == 4'd0) begin
                K <= {1'b1, ascii_rom_out[6:0]};  // Set strobe bit + 7-bit ASCII
                keypad_mod <= is_keypad_key(p2_apple_key[6:0]);
                kbd_strobe <= 1'b1;
              end
            end
          end else if (srq_enable[kbd_dev_addr]) begin
            // Raise keyboard SRQ for raw-event consumers (autopoll off & device SRQ enabled).
            kbd_srq_pending <= 1'b1;
          end

          if (kbd_r0_cnt < 5'd16) begin
            kbd_r0_fifo[kbd_r0_head] <= {1'b0, p2_apple_key[6:0]};
            kbd_r0_head <= kbd_r0_head + 4'd1;
            kbd_r0_cnt  <= kbd_r0_cnt + 5'd1;
            device_data_pending[2] <= 8'h01;
          end
        end
      end else begin
        // Key released
`ifdef DEBUG_VERBOSE
        $display("ADB: PS2 KEY UP: PS2=%03h (held=%03h held_flag=%0d)", p2_scancode, held_ps2_key, ps2_key_held);
`endif
        // Stop repeat if this was the held PS/2 key
        if (ps2_key_held && (p2_scancode == held_ps2_key)) begin
          ps2_key_held <= 1'b0;
          held_ps2_key <= 9'd0;
          held_apple_key <= 8'h7F;
          held_iie_char <= 8'd0;
          repeat_vbl_target <= 16'd0;
          c025[3] <= 1'b0;  // Clear repeat function flag
        end

        if (p2_apple_key == 8'h35 && deskmgr_esc_held) begin
          deskmgr_esc_held <= 1'b0;
        end else if ((p2_apple_key == 8'h33 || p2_apple_key == 8'h75) && flush_del_held) begin
          flush_del_held <= 1'b0;
        end else begin
          if (kbd_r0_cnt < 5'd16) begin
            kbd_r0_fifo[kbd_r0_head] <= {1'b1, p2_apple_key[6:0]};
            kbd_r0_head <= kbd_r0_head + 4'd1;
            kbd_r0_cnt  <= kbd_r0_cnt + 5'd1;
            device_data_pending[2] <= 8'h01;
          end
          if (!kbd_autopoll_active && srq_enable[kbd_dev_addr]) kbd_srq_pending <= 1'b1;

          akd_held[p2_apple_key[6:0]] <= 1'b0;
          if (p2_apple_key[6:0] == akd_last_key)
            akd_last_released <= 1'b1;
        end
      end
    end
    
    // Key repeat. Gate only on the ADB-side event register having been
    // drained (device_data_pending[2] == 0) and on the VBL-count-based
    // target time having been reached. We deliberately DO NOT gate on
    // kbd_fifo_count here — the FIFO is consumed by the IIe $C000/$C010
    // path, and a test that reads only the ADB TALK R0 path (e.g. the diag
    // ADB keyboard test) wouldn't drain it, which would otherwise wedge
    // repeat forever. We also use `>=` (with modulo-16 wraparound) rather
    // than `==` so a missed cycle doesn't cost a full 60Hz-counter
    // rollover. `repeat_delay_vbl == 0` means "no repeat" per ADB config.
    // ADB key auto-repeat (autopoll-on / IIe $C000 path only). Suppressed when
    // keyboard autopoll is OFF: SRQ raw-event consumers track held state from
    // clean down/up transitions, and the byte-order fix already lets a single
    // held "down" register (its key-state slot stays set until the up event).
    if (ps2_key_held && !reset_key_down && kbd_autopoll_active &&
        device_data_pending[2] == 8'h00 &&
        repeat_delay_vbl != 8'd0 &&
        ((hz60_count - repeat_vbl_target) < 16'h8000)) begin
      if (held_apple_key != 8'h7F) begin
        if (kbd_r0_cnt < 5'd16) begin
          kbd_r0_fifo[kbd_r0_head] <= {1'b0, held_apple_key[6:0]};
          kbd_r0_head <= kbd_r0_head + 4'd1;
          kbd_r0_cnt  <= kbd_r0_cnt + 5'd1;
          device_data_pending[2] <= 8'h01;
        end
        valid_kbd <= 1'b1;
        c025[3] <= 1'b1;                    // Report "repeat-active" on $C025 bit3
        // Schedule the next repeat at the post-initial-delay rate.
        repeat_vbl_target <= hz60_count + {8'd0, repeat_rate_vbl};
      end
    end


    // PS/2 mouse event processing with signed delta accumulation between host polls.
    // Note: if the CPU finishes reading $C024 X on this exact clock edge, consume
    // the previous mouse_acc_x/y first (base = 0) so no concurrent PS/2 motion is lost.
    if (ps2_mouse[24] != ps2_mouse_toggle_prev) begin
      reg signed [10:0] base_x;
      reg signed [10:0] base_y;
      reg signed [11:0] dx_in;
      reg signed [11:0] dy_in;
      reg signed [11:0] sum_x;
      reg signed [11:0] sum_y;
      reg signed [10:0] acc_x;
      reg signed [10:0] acc_y;
      reg               c024_x_consuming_now;

      c024_x_consuming_now = (~strobe & strobe_prev & c024_was_read & valid_mouse_data & ~mouse_coord);
      base_x = c024_x_consuming_now ? (mouse_acc_x - $signed({{4{mouse_emit_x[6]}}, mouse_emit_x})) : mouse_acc_x;
      base_y = c024_x_consuming_now ? (mouse_acc_y - $signed({{4{mouse_emit_y[6]}}, mouse_emit_y})) : mouse_acc_y;

      // Full 9-bit signed PS/2 motion decode using sign bits ps2_mouse[4:5] and overflow bits [6:7]
      dx_in = ps2_mouse[6] ? (ps2_mouse[4] ? -12'sd255 : 12'sd255)
                           : $signed({{3{ps2_mouse[4]}}, ps2_mouse[4], ps2_mouse[15:8]});
      dy_in = ps2_mouse[7] ? (ps2_mouse[5] ? -12'sd255 : 12'sd255)
                           : $signed({{3{ps2_mouse[5]}}, ps2_mouse[5], ps2_mouse[23:16]});

      sum_x = $signed({base_x[10], base_x}) + dx_in;
      sum_y = $signed({base_y[10], base_y}) - dy_in;

      if (sum_x > 12'sd511)        acc_x = 11'sd511;
      else if (sum_x < -12'sd512)  acc_x = -11'sd512;
      else                         acc_x = sum_x[10:0];

      if (sum_y > 12'sd511)        acc_y = 11'sd511;
      else if (sum_y < -12'sd512)  acc_y = -11'sd512;
      else                         acc_y = sum_y[10:0];

      mouse_acc_x <= acc_x;
      mouse_acc_y <= acc_y;
      mouse_btn0  <= ps2_mouse[0];
      mouse_btn1  <= ps2_mouse[1];

      // Always keep Mouse R0 updated for TALK R0 (MSB = {~btn0, dy}, LSB = {~btn1, dx})
      device_registers[3][1] <= {~ps2_mouse[1], clamp_adb7(acc_x)};
      device_registers[3][0] <= {~ps2_mouse[0], clamp_adb7(acc_y)};
      device_data_pending[3] <= 8'h02;

      if (mouse_autopoll_active) begin
        valid_mouse_data <= 1'b1;
        if (mouse_coord | c024_x_consuming_now)
          mouse_new_during_pair <= 1'b1;
      end else if (srq_enable[mouse_dev_addr] &&
                   (dx_in != 12'sd0 || dy_in != 12'sd0 || ps2_mouse[1:0] != {mouse_btn1, mouse_btn0})) begin
        mouse_srq_pending <= 1'b1;
      end
    end
    
    // Timeout handling for stuck commands
    if (state == CMD) begin
      cmd_timeout <= cmd_timeout + 16'd1;
      if (cmd_timeout >= 16'd32000) begin  // ~2ms timeout at 14MHz
        state <= IDLE;
        cmd_full <= 1'b0;
        cmd_timeout <= 16'd0;
      end
    end else begin
      cmd_timeout <= 16'd0;
    end
    
    // CMD state machine: When all bytes received, transition to CMD_EXEC for 1-cycle delay
    // This delay is needed because ROM reads are synchronous (1-cycle latency)
    if (state == CMD && cmd_len == 4'd0 && !(cmd == 8'h11 && p1_valid)) begin
`ifdef DEBUG_ADB
      $display("ADB CMD: All bytes received, transitioning to CMD_EXEC for cmd=0x%02h cmd_data=%016x", cmd, cmd_data);
`endif
      state <= CMD_EXEC;  // Wait one cycle for ROM/RAM data to be ready
    end

    // CMD_EXEC state: Execute command after ROM data is ready
    if (state == CMD_EXEC) begin
`ifdef DEBUG_ADB
      $display("ADB CMD EXEC: cmd=0x%02h cmd_data=%016x", cmd, cmd_data);
`endif
      state <= IDLE;
      // Don't set cmd_response_ready here - each command sets it as needed
      // Microcontroller commands go directly to DATA state (no status byte)

      case (cmd)
        8'h09: begin
          // READ_MEM - Read byte from ADB controller memory (2 bytes)
          // cmd_data[15:8] = address LOW byte (first byte sent)
          // cmd_data[7:0] = address HIGH byte (second byte sent)
          // Full 16-bit address = (cmd_data[7:0] << 8) | cmd_data[15:8]

`ifdef DEBUG_ADB
          $display("ADB READ_MEM: addr=0x%04h (bytes: low=0x%02h high=0x%02h)", {cmd_data[7:0], cmd_data[15:8]}, cmd_data[15:8], cmd_data[7:0]);
`endif

          if ({cmd_data[7:0], cmd_data[15:8]} < 16'h0100) begin
            // RAM area (0x00-0xFF): Read from RAM
            ram_addr <= cmd_data[15:8];  // Only low byte matters for RAM
            ram_wen <= 1'b0;

            // Special handling for specific addresses (from gsplus)
            case (cmd_data[15:8])
              8'h01: begin
                // ROM checksum low byte - ROM3=0x6330, ROM1=0xAAEA
                data <= { 24'd0, (VERSION >= 6) ? 8'h30 : 8'hEA };
              end
              8'h03: begin
                // ROM checksum high byte - ROM3=0x63, ROM1=0xAA (from actual ROM files)
                if (VERSION >= 6) begin
                  data <= { 24'd0, 8'h63 };
`ifdef DEBUG_ADB
                  $display("ADB READ_MEM: Special addr 0x03 -> 0x63 (ROM checksum high ROM3)");
`endif
                end else begin
                  data <= { 24'd0, 8'hAA };  // ROM1 checksum is 0xAAEA
`ifdef DEBUG_ADB
                  $display("ADB READ_MEM: Special addr 0x03 -> 0xAA (ROM checksum high ROM1)");
`endif
                end
              end
              8'h0B: begin
                // M50740 (ROM 01, $1A80/$1B1D): 2-bit modifier counters {cmd[1:0], opt[1:0], shift[1:0], caps, ctrl}
                // M50741 (ROM 03, $F0E4/$F104): mouse button status {6'd0, btn0, btn1}
                if (rom_select)
                  data <= { 24'd0,
                            {(cmd_l & cmd_r), (cmd_l ^ cmd_r)},
                            {(opt_l & opt_r), (opt_l ^ opt_r)},
                            {(shift_l & shift_r), (shift_l ^ shift_r)},
                            caps_lock_state,
                            ctrl_down };
                else
                  data <= { 24'd0, 6'd0, mouse_btn0, mouse_btn1 };
              end
              8'h0C: begin
                // M50741 (ROM 03, $FA30/$FB0F): live modifier byte {cmd, opt, 000, caps, ctrl, shift} (Out of This World)
                // M50740 (ROM 01, $15E4): {mouse_ctl_addr[3:0], kbd_ctl_addr[3:0]}
                if (!rom_select)
                  data <= { 24'd0, cmd_down, option_down, 3'b000, caps_lock_state, ctrl_down, shift_down };
                else
                  data <= { 24'd0, mouse_ctl_addr[3:0], kbd_ctl_addr[3:0] };
              end
              8'hE2: begin
                // Port P0: bits 2:1 = 2'b11 (no IIe kbd matrix), bit 3 = 50/60 Hz flag (ROM 03 cmd $14)
                data <= { 24'd0, 4'b0000, (!rom_select && e2_50hz), 3'b110 };
              end
              8'hE8: begin
                // Port P2 ($FF69): bit 5 = Open-Apple/Command, bit 4 = Option/Closed-Apple
                data <= { 24'd0, 2'b00, cmd_down, option_down, 4'b0000 };
              end
              default: begin
                // Normal RAM read
                data <= { 24'd0, ram_dout };
`ifdef DEBUG_ADB
                $display("ADB READ_MEM: RAM addr=0x%02h data=0x%02h", cmd_data[15:8], ram_dout);
`endif
              end
            endcase
          end else if ((cmd_data[7:0] >= 8'h10 && cmd_data[7:0] < 8'h20) ||
                       (!rom_select && cmd_data[7:0] >= 8'hF0)) begin
            // ROM area: Mitsubishi 740 13-bit bus maps 4KB mask ROM at $1000-$1FFF
            // (read by both ROM 01 and ROM 03 FF:6F27 Self-Test 09!) and mirrors
            // $F000-$FFFF on ROM 03 M50741 (ORG $F000, reset vector $F13E).
            data <= { 24'd0, adb_rom_data };
`ifdef DEBUG_ADB
            $display("ADB READ_MEM: ROM addr 0x%04h idx=0x%03h -> 0x%02h",
                     {cmd_data[7:0], cmd_data[15:8]},
                     {cmd_data[3:0], cmd_data[15:8]},
                     adb_rom_data);
`endif
          end else begin
            // Out of range
            data <= { 24'd0, 8'h00 };
`ifdef DEBUG_ADB
            $display("ADB READ_MEM: addr 0x%04h out of range -> 0x00", {cmd_data[7:0], cmd_data[15:8]});
`endif
          end
          pending_data <= 3'd1;
          // KEGS goes directly to SENDING_DATA (no status byte) for microcontroller commands
          // The first C026 read returns the data directly
          state <= DATA;
        end
        // ----------------------------------------------------------------
        // Microcontroller "register" commands. These MUST execute here in
        // CMD_EXEC (the real completion path) using the bytes collected into
        // cmd_data. Previously the handlers lived in a dead write-handler
        // branch (cmd_len==0) that never ran because state transitions to
        // CMD_EXEC first, so e.g. Set Modes never took effect and keyboard
        // autopoll could never be disabled (breaking SRQ-based games like
        // Wolfenstein 3D). Use cmd_data[7:0] for the last data byte (NOT din,
        // which is stale by the time CMD_EXEC runs).
        // ----------------------------------------------------------------
        8'h04: begin
          // SET MODES: OR mode bits into adb_mode (bit0=kbd autopoll off, bit1=mouse).
          adb_mode <= cmd_data[7:0] | adb_mode;
        end
        8'h05: begin
          // CLEAR MODES: clear requested mode bits.
          adb_mode <= adb_mode & ~cmd_data[7:0];
        end
        8'h06: begin
          // SET CONFIG (3 bytes, $F256): byte1={mouse_addr,kbd_addr}, byte2={char_set,layout}, byte3=repeat_info.
          mouse_ctl_addr <= {4'd0, cmd_data[23:20]};
          kbd_ctl_addr   <= {4'd0, cmd_data[19:16]};
          if (cmd_data[11:8] < 4'd10) begin
            char_set <= {4'd0, cmd_data[15:12]};
            layout   <= {4'd0, cmd_data[11:8]};
          end else begin
            char_set <= 8'd0;
            layout   <= 8'd0;
          end
          repeat_info    <= cmd_data[7:0];
          repeat_delay_vbl <= delay_to_vbl_count(cmd_data[6:4]);
          repeat_rate_vbl  <= rate_to_vbl_count(cmd_data[3:0], (adb_mode & 8'h08) != 8'h00);
        end
        8'h07: begin
          // SYNC: ROM1 = 4 bytes ($15FD), ROM3 = 8 bytes ($F271).
          if (initial_cmd_len == 4'd4) begin // ROM1
            adb_mode       <= cmd_data[31:24];
            mouse_ctl_addr <= {4'd0, cmd_data[23:20]};
            kbd_ctl_addr   <= {4'd0, cmd_data[19:16]};
            if (cmd_data[11:8] < 4'd10) begin
              char_set <= {4'd0, cmd_data[15:12]};
              layout   <= {4'd0, cmd_data[11:8]};
            end else begin
              char_set <= 8'd0;
              layout   <= 8'd0;
            end
            repeat_info    <= cmd_data[7:0];
            repeat_delay_vbl <= delay_to_vbl_count(cmd_data[6:4]);
            repeat_rate_vbl  <= rate_to_vbl_count(cmd_data[3:0], (cmd_data[31:24] & 8'h08) != 8'h00);
          end else begin // ROM3 (8 bytes: mode, addrs, charset/layout, repeat, cmd12[2], cmd13[2])
            adb_mode       <= cmd_data[63:56];
            mouse_ctl_addr <= {4'd0, cmd_data[55:52]};
            kbd_ctl_addr   <= {4'd0, cmd_data[51:48]};
            if (cmd_data[43:40] < 4'd10) begin
              char_set <= {4'd0, cmd_data[47:44]};
              layout   <= {4'd0, cmd_data[43:40]};
            end else begin
              char_set <= 8'd0;
              layout   <= 8'd0;
            end
            repeat_info    <= cmd_data[39:32];
            cmd12_b0       <= cmd_data[31:24];
            cmd12_b1       <= cmd_data[23:16];
            cmd13_b0       <= cmd_data[15:8];
            cmd13_b1       <= cmd_data[7:0];
            repeat_delay_vbl <= delay_to_vbl_count(cmd_data[38:36]);
            repeat_rate_vbl  <= rate_to_vbl_count(cmd_data[35:32], (cmd_data[63:56] & 8'h08) != 8'h00);
          end
`ifdef DEBUG_ADB
          $display("ADB_SYNC: mode=%02h", (initial_cmd_len==4'd4) ? cmd_data[31:24] : cmd_data[63:56]);
`endif
        end
        8'h08: begin
          // WRITE MEM (2 bytes): addr=cmd_data[15:8], value=cmd_data[7:0].
          // M50740 (ROM 01) has 96B RAM ($00-$5F); M50741 (ROM 03) has 128B RAM ($00-$7F).
          if (cmd_data[15:8] < (rom_select ? 8'h60 : 8'h80)) begin
            ram_addr <= cmd_data[15:8];
            ram_din  <= cmd_data[7:0];
            ram_wen  <= 1'b1;
          end
        end
        8'h11: begin
          // SEND ADB KEYCODE (1 byte): bit 7 = up/down, bits 6:0 = ADB keycode (ascii_rom_out pre-read on CMD->CMD_EXEC)
          if (!cmd_data[7] && ascii_rom_out != 8'hFF && kbd_fifo_count < MAX_KBD_BUF[3:0]) begin
            kbd_fifo[kbd_fifo_head[2:0]] <= {is_keypad_key(cmd_data[6:0]), ascii_rom_out[6:0]};
            kbd_fifo_head <= (kbd_fifo_head + 4'd1) & 4'd7;
            kbd_fifo_count <= kbd_fifo_count + 4'd1;
            valid_kbd <= 1'b1;
            if (kbd_fifo_count == 4'd0) begin
              K <= {1'b1, ascii_rom_out[6:0]};
              keypad_mod <= is_keypad_key(cmd_data[6:0]);
              kbd_strobe <= 1'b1;
            end
          end
        end
        8'h12: begin // ROM3 ($F2D3): store 2-byte mouse scaling parameters (read back by $20)
          cmd12_b0 <= cmd_data[15:8];
          cmd12_b1 <= cmd_data[7:0];
        end
        8'h13: begin // ROM3 ($F2F3): store 2-byte parameters ($4B/$4C, read back by $21)
          cmd13_b0 <= cmd_data[15:8];
          cmd13_b1 <= cmd_data[7:0];
        end
        8'h14: begin // ROM3 ($F30B): set/clear $E2[3] 50/60 Hz flag
          e2_50hz <= (cmd_data[7:0] != 8'h00);
        end
        8'h16, 8'h17, 8'h18: ; // ROM3 internal state toggles consumed cleanly
        8'h48: begin
          // RECEIVE BYTES ($48 + 1 raw ADB wire byte %AAAA_CC_RR)
          reg [3:0] r_dev;
          reg [1:0] r_cmd;
          reg [1:0] r_reg;
          r_dev = cmd_data[7:4];
          r_cmd = cmd_data[3:2];
          r_reg = cmd_data[1:0];
          pending_data <= 3'd0;
          if (r_cmd == 2'b11) begin
            if (r_dev == kbd_dev_addr) begin
              case (r_reg)
                2'd0: if (kbd_r0_cnt > 5'd0) begin
                  reg [7:0] ev0, ev1;
                  ev0 = kbd_r0_fifo[kbd_r0_tail];
                  ev1 = (kbd_r0_cnt >= 5'd2) ? kbd_r0_fifo[kbd_r0_tail + 4'd1] : 8'hFF;
                  data <= {16'd0, ev0, ev1};
                  pending_data <= 3'd2;
                  if (kbd_r0_cnt >= 5'd2) begin
                    kbd_r0_tail <= kbd_r0_tail + 4'd2;
                    kbd_r0_cnt  <= kbd_r0_cnt - 5'd2;
                    if (kbd_r0_cnt == 5'd2) begin
                      device_data_pending[2] <= 8'h00;
                      kbd_srq_pending <= 1'b0;
                      if ((ev0[7] | ev1[7])) valid_kbd <= 1'b0;
                    end
                  end else begin
                    kbd_r0_tail <= kbd_r0_tail + 4'd1;
                    kbd_r0_cnt  <= 5'd0;
                    device_data_pending[2] <= 8'h00;
                    kbd_srq_pending <= 1'b0;
                    if (ev0[7]) valid_kbd <= 1'b0;
                  end
                end
                2'd2: begin
                  data <= {16'd0,
                           {~akd_held[7'h33], ~caps_lock_state, ~reset_key_down, ~ctrl_down,
                            ~shift_down, ~option_down, ~cmd_down, 1'b1},
                           {kbd_reg2_lo[7:2], (kbd_reg2_lo[1] & ~caps_lock_state), kbd_reg2_lo[0]}};
                  pending_data <= 3'd2;
                end
                2'd3: begin
                  data <= {16'd0, {2'b00, srq_enable[kbd_dev_addr], 1'b0, kbd_dev_addr}, kbd_handler_id};
                  pending_data <= 3'd2;
                end
                default: ;
              endcase
            end else if (r_dev == mouse_dev_addr) begin
              case (r_reg)
                2'd0: if (device_data_pending[3] > 8'd0) begin
                  reg signed [10:0] rem_x, rem_y;
                  rem_x = mouse_acc_x - $signed({{4{mouse_emit_x[6]}}, mouse_emit_x});
                  rem_y = mouse_acc_y - $signed({{4{mouse_emit_y[6]}}, mouse_emit_y});
                  data <= {16'd0, {~mouse_btn0, mouse_emit_y}, {~mouse_btn1, mouse_emit_x}};
                  pending_data <= 3'd2;
                  mouse_acc_x <= rem_x;
                  mouse_acc_y <= rem_y;
                  device_registers[3][1] <= {~mouse_btn1, clamp_adb7(rem_x)};
                  device_registers[3][0] <= {~mouse_btn0, clamp_adb7(rem_y)};
                  if (rem_x == 11'sd0 && rem_y == 11'sd0) begin
                    device_data_pending[3] <= 8'h00;
                    valid_mouse_data <= 1'b0;
                    mouse_srq_pending <= 1'b0;
                  end
                end
                2'd3: begin
                  data <= {16'd0, {2'b01, srq_enable[mouse_dev_addr], 1'b0, mouse_dev_addr}, mouse_handler_id};
                  pending_data <= 3'd2;
                end
                default: ;
              endcase
            end
          end
          cmd_response_ready <= 1'b1;
        end
        8'h49: begin
          // TRANSMIT 2 BYTES via $49 (wire_cmd in [23:16], MSB in [15:8], LSB in [7:0])
          if (cmd_data[19:18] == 2'b10) begin
            if (cmd_data[23:20] == kbd_dev_addr) begin
              if (cmd_data[17:16] == 2'd2) kbd_reg2_lo <= cmd_data[7:0];
              else if (cmd_data[17:16] == 2'd3) begin
                if (cmd_data[7:0] == 8'h00 || cmd_data[7:0] == 8'hFE || cmd_data[7:0] == 8'hFD ||
                    (cmd_data[7:0] >= 8'h01 && cmd_data[7:0] <= 8'h7F)) begin
                  srq_enable[kbd_dev_addr] <= 1'b0;
                  srq_enable[cmd_data[11:8]] <= cmd_data[13];
                  kbd_dev_addr <= cmd_data[11:8];
                  if (cmd_data[7:0] >= 8'h01 && cmd_data[7:0] <= 8'h7F)
                    kbd_handler_id <= cmd_data[7:0];
                end
              end
            end else if (cmd_data[23:20] == mouse_dev_addr && cmd_data[17:16] == 2'd3) begin
              if (cmd_data[7:0] == 8'h00 || cmd_data[7:0] == 8'hFE || cmd_data[7:0] == 8'hFD ||
                  (cmd_data[7:0] >= 8'h01 && cmd_data[7:0] <= 8'h7F)) begin
                srq_enable[mouse_dev_addr] <= 1'b0;
                srq_enable[cmd_data[11:8]] <= cmd_data[13];
                mouse_dev_addr <= cmd_data[11:8];
                if (cmd_data[7:0] >= 8'h01 && cmd_data[7:0] <= 8'h7F)
                  mouse_handler_id <= cmd_data[7:0];
              end
            end
          end
        end
        8'h4A, 8'h4B, 8'h4C, 8'h4D, 8'h4E, 8'h4F: ; // Multi-byte raw ADB transmit consumed cleanly
        default: begin
          // IIgs LISTEN / Transmit Two Bytes ($80-$BF = %10_rr_abcd, MSB=cmd_data[15:8], LSB=cmd_data[7:0])
          if (cmd[7:6] == 2'b10) begin
            if (cmd[3:0] == kbd_dev_addr) begin
              device_registers[2][cmd[5:4]] <= cmd_data[15:8];
              if (cmd[5:4] == 2'd2) begin
                kbd_reg2_lo <= cmd_data[7:0];
              end else if (cmd[5:4] == 2'd3) begin
                if (cmd_data[7:0] == 8'h00 || cmd_data[7:0] == 8'hFE || cmd_data[7:0] == 8'hFD ||
                    (cmd_data[7:0] >= 8'h01 && cmd_data[7:0] <= 8'h7F)) begin
                  srq_enable[kbd_dev_addr] <= 1'b0;
                  srq_enable[cmd_data[11:8]] <= cmd_data[13];
                  kbd_dev_addr <= cmd_data[11:8];
                  if (cmd_data[7:0] >= 8'h01 && cmd_data[7:0] <= 8'h7F)
                    kbd_handler_id <= cmd_data[7:0];
                end
              end
            end else if (cmd[3:0] == mouse_dev_addr) begin
              if (cmd[5:4] == 2'd3) begin
                if (cmd_data[7:0] == 8'h00 || cmd_data[7:0] == 8'hFE || cmd_data[7:0] == 8'hFD ||
                    (cmd_data[7:0] >= 8'h01 && cmd_data[7:0] <= 8'h7F)) begin
                  srq_enable[mouse_dev_addr] <= 1'b0;
                  srq_enable[cmd_data[11:8]] <= cmd_data[13];
                  mouse_dev_addr <= cmd_data[11:8];
                  if (cmd_data[7:0] >= 8'h01 && cmd_data[7:0] <= 8'h7F)
                    mouse_handler_id <= cmd_data[7:0];
                end
              end
            end
          end
        end
      endcase
    end

    // Address decoding and register access
    // Note: removed noisy debug output that fired every clock
    casez (addr)

      8'h25: begin  // $C025 - Modifier Key Register
        if (rw) begin
          dout <= {cmd_down, option_down, mod_latch, keypad_mod, c025[3], caps_lock_state, ctrl_down, shift_down};
          if (strobe)
            c025_was_read <= 1'b1;
        end else if (cen & strobe) begin
          c025 <= din;
        end
      end

      8'h26: begin
        // Read $C026 - ADB Command/Data Register
        if (rw) begin
          case (state)
            IDLE: begin
              // Build response byte per documentation (Table 6-3):
              // Bit 7: Response received (set when command completes)
              // Bit 6: Abort/error
              // Bit 5: Reset key sequence
              // Bit 4: Buffer flush key sequence
              // Bit 3: SRQ (keyboard ready)
              // Bits 2-0: Number of data bytes to return
              if (cmd_response_ready) begin
                // Command completed - return response with bit 7 set
                // Format: bit 7=response, bits 2-0=(count-1) where count is # of data
                // bytes to follow. Matches Clemens ADB protocol exactly.
                if (pending_data > 3'd0) begin
                  dout <= 8'h80 | {5'd0, pending_data - 3'd1};
                  // Mark that the response header was read while a read strobe is
                  // active. The IDLE->DATA transition is performed on the strobe
                  // FALLING edge (handler below), AFTER the CPU has latched the
                  // header. The previous rising-edge transition gated on cen (phi2)
                  // could silently miss when the strobe rising edge did not
                  // coincide with cen, leaving C026 stuck returning the header
                  // forever (e.g. the autopoll-off ADB-SRQ command-response path
                  // the ROM IRQ handler at FF:BE67 / FC:DB30 walks). Falling-edge
                  // delivery mirrors the working C024 mouse register mechanism.
                  if (strobe & (addr == 8'h26)) c026_status_read_with_data <= 1'b1;
                end else begin
                  dout <= 8'h80;  // Response received, no data
                  // Keep the header visible for the whole CPU read; it is
                  // acknowledged on the strobe falling edge below.
                  if (strobe & (addr == 8'h26)) c026_status_read_with_data <= 1'b1;
                end
              end else begin
                // No command response - return SRQ (0x08), Flush key sequence (0x10),
                // or Desk Manager key sequence (0x20).
                dout <= ((kbd_srq_pending | mouse_srq_pending) ? 8'h08 : 8'h00) |
                        ((pending_irq | flush_kbd_pending) ? 8'h10 : 8'h00) |
                        (desk_mgr_pending ? 8'h20 : 8'h00);
`ifdef DEBUG_DESKMGR
                if (desk_mgr_pending)
                  $display("DESKMGR: C026 IDLE read while pending (strobe=%0d prev=%0d data_int=%0d) -> 0x20 delivered",
                           strobe, strobe_prev, data_int);
`endif
                if (desk_mgr_pending & strobe & (addr == 8'h26))
                  deskmgr_read_with_pending <= 1'b1;
                if ((flush_kbd_pending | pending_irq) & strobe & (addr == 8'h26))
                  flush_read_with_pending <= 1'b1;
              end
            end
            CMD: begin
              // Return 0x00 during CMD state (waiting for data bytes)
              // KEGS returns 0 here - returning 0x80 would make ROM think command completed
              dout <= 8'h00;
              // No debug here - too noisy
            end
            DATA: begin
              dout <= data[7:0];
              // Hold data[7:0] stable across the entire CPU read cycle; shift/advance
              // on the strobe falling edge below AFTER phi2 has latched dout_comb.
              if (strobe & (addr == 8'h26))
                c026_data_byte_read <= 1'b1;
            end
            default: ;
          endcase
          // Note: State transitions for IDLE->DATA moved outside address case block
          // (see c026_status_read_with_data handling below c024_was_read handling)
        end
        // Write $C026 - ADB Commands
        // Detect write on: (1) strobe rising edge, OR (2) read->write transition while strobe high
        // Case 2 handles back-to-back read->write where strobe doesn't go low between accesses
        else if ((strobe & ~strobe_prev) | (strobe & ~rw & rw_prev)) begin
`ifdef DEBUG_ADB
          $display("ADB_MODULE_WR_C026: cen=%b strobe=%b din=%02h [PROCESSING]", cen, strobe, din);
`endif
          case (state)

            IDLE, DATA: begin
`ifdef DEBUG_ADB
              $display("ADB WRITE C026 (state=%0d): din=0x%02h", state, din);
`endif
              // Preempt any in-progress DATA response cleanly before starting new command
              state <= IDLE;
              pending_data <= 3'd0;
              cmd_response_ready <= 1'b0;
              c026_status_read_with_data <= 1'b0;
              c026_data_byte_read <= 1'b0;

              cmd <= din;
              cmd_timeout <= 16'd0;
              cmd_data <= 72'd0;
              initial_cmd_len <= 4'd0;
              casez (din)
                8'h01: begin
                  // ABORT ($01) - clear current command & key repeat
                  ps2_key_held <= 1'b0;
                  repeat_vbl_target <= 16'd0;
                end
                8'h02: begin
                  // RESET KEYBOARD MICRO ($02)
                  soft_reset <= 1'b1;
                end
                8'h03: begin
                  // FLUSH KEYBOARD BUFFER ($03)
                  ps2_key_held <= 1'b0;
                  repeat_vbl_target <= 16'd0;
                  kbd_fifo_head <= 4'd0;
                  kbd_fifo_tail <= 4'd0;
                  kbd_fifo_count <= 4'd0;
                  K <= {1'b0, K[6:0]};
                  kbd_strobe <= 1'b0;
                  valid_kbd <= 1'b0;
                end
                8'h04, 8'h05, 8'h11: begin
                  cmd_len <= 4'd1;
                  initial_cmd_len <= 4'd1;
                  state <= CMD;
                end
                8'h06: begin
                  cmd_len <= 4'd3;
                  initial_cmd_len <= 4'd3;
                  state <= CMD;
                end
                8'h07: begin
                  // SYNC: ROM1 (VERSION=5) = 4 bytes, ROM3 (VERSION=6) = 8 bytes
                  cmd_len <= (VERSION < 8'd6) ? 4'd4 : 4'd8;
                  initial_cmd_len <= (VERSION < 8'd6) ? 4'd4 : 4'd8;
                  state <= CMD;
                end
                8'h08, 8'h09: begin
                  cmd_len <= 4'd2;
                  initial_cmd_len <= 4'd2;
                  state <= CMD;
                end
                8'h0a: begin
                  data <= {24'd0, adb_mode};
                  pending_data <= 3'd1;
                  state <= DATA;
                end
                8'h0b: begin
                  // READ CONFIG ($0B, $F202/$1590): 3 bytes in hardware order:
                  //   byte 1 = {mouse_ctl_addr[3:0], kbd_ctl_addr[3:0]}
                  //   byte 2 = {char_set[3:0], layout[3:0]}
                  //   byte 3 = repeat_info
                  data <= {
                    8'd0,
                    repeat_info,
                    {char_set[3:0], layout[3:0]},
                    {mouse_ctl_addr[3:0], kbd_ctl_addr[3:0]}
                  };
                  pending_data <= 3'd3;
                  state <= DATA;
                end
                8'h0c: begin
                  // READ ADB ERROR ($0C) -> 0x00
                  data <= 32'd0;
                  pending_data <= 3'd1;
                  state <= DATA;
                end
                8'h0d: begin
                  data <= {24'd0, VERSION[7:0]};
                  pending_data <= 3'd1;
                  state <= DATA;
                end
                8'h0e, 8'h0f: begin
                  data <= {16'd0, 8'd0, 8'd1};
                  pending_data <= 3'd2;
                  state <= DATA;
                end
                8'h10: begin
                  // SYSTEM RESET ($10) - M50740 pulls P2[5] (/RESET) low
                  sys_reset_cnt <= 6'd31;
                  soft_reset <= 1'b1;
                end
                8'h12, 8'h13, 8'h18: begin
                  if (VERSION >= 8'd6) begin
                    cmd_len <= 4'd2;
                    initial_cmd_len <= 4'd2;
                    state <= CMD;
                  end
                end
                8'h14, 8'h16, 8'h17: begin
                  if (VERSION >= 8'd6) begin
                    cmd_len <= 4'd1;
                    initial_cmd_len <= 4'd1;
                    state <= CMD;
                  end
                end
                8'h15: ; // ROM3 ($F302): 0-byte strobe pulse
                8'h20: begin
                  if (VERSION >= 8'd6) begin
                    data <= {16'd0, cmd12_b1, cmd12_b0};
                    pending_data <= 3'd2;
                    state <= DATA;
                  end
                end
                8'h21: begin
                  if (VERSION >= 8'd6) begin
                    data <= {16'd0, cmd13_b1, cmd13_b0};
                    pending_data <= 3'd2;
                    state <= DATA;
                  end
                end
                8'h40: begin
                  // RESET ADB BUS ($40) - restore default addresses, handlers, SRQ enables
                  kbd_dev_addr <= 4'd2;
                  mouse_dev_addr <= 4'd3;
                  kbd_handler_id <= 8'h02;
                  mouse_handler_id <= 8'h01;
                  kbd_reg2_lo <= 8'hFF;
                  srq_enable <= 16'h0004;
                  device_data_pending[2] <= 8'h00;
                  device_data_pending[3] <= 8'h00;
                  kbd_r0_head <= 4'd0;
                  kbd_r0_tail <= 4'd0;
                  kbd_r0_cnt  <= 5'd0;
                  kbd_srq_pending <= 1'b0;
                  mouse_srq_pending <= 1'b0;
                  valid_mouse_data <= 1'b0;
                  mouse_new_during_pair <= 1'b0;
                  mouse_acc_x <= 11'sd0;
                  mouse_acc_y <= 11'sd0;
                  ps2_key_held <= 1'b0;
                end
                8'h48: begin
                  // RECEIVE BYTES ($48 + 1 wire cmd byte)
                  cmd_len <= 4'd1;
                  initial_cmd_len <= 4'd1;
                  state <= CMD;
                end
                8'h49, 8'h4A, 8'h4B, 8'h4C, 8'h4D, 8'h4E, 8'h4F: begin
                  // TRANSMIT NUM BYTES ($49-$4F: 1 wire cmd byte + (din[2:0]+1) data bytes)
                  cmd_len <= {1'b0, din[2:0]} + 4'd2;
                  initial_cmd_len <= {1'b0, din[2:0]} + 4'd2;
                  state <= CMD;
                end
                8'b0101????: begin
                  // ENABLE DEVICE SRQ ($50-$5F = %0101_abcd)
                  srq_enable[din[3:0]] <= 1'b1;
                end
                8'b0110????: begin
                  // FLUSH DEVICE BUFFER ($60-$6F = %0110_abcd)
                  if (din[3:0] == kbd_dev_addr) begin
                    device_data_pending[2] <= 8'h00;
                    kbd_r0_head <= 4'd0;
                    kbd_r0_tail <= 4'd0;
                    kbd_r0_cnt  <= 5'd0;
                    kbd_srq_pending <= 1'b0;
                  end else if (din[3:0] == mouse_dev_addr) begin
                    device_data_pending[3] <= 8'h00;
                    valid_mouse_data <= 1'b0;
                    mouse_srq_pending <= 1'b0;
                    mouse_new_during_pair <= 1'b0;
                    mouse_acc_x <= 11'sd0;
                    mouse_acc_y <= 11'sd0;
                  end
                end
                8'b0111????: begin
                  // DISABLE DEVICE SRQ ($70-$7F = %0111_abcd)
                  srq_enable[din[3:0]] <= 1'b0;
                  if (din[3:0] == kbd_dev_addr)
                    kbd_srq_pending <= 1'b0;
                  if (din[3:0] == mouse_dev_addr)
                    mouse_srq_pending <= 1'b0;
                end
                8'b10??????: begin
                  // LISTEN / TRANSMIT TWO BYTES ($80-$BF = %10_rr_abcd, +2 bytes MSB then LSB)
                  cmd_len <= 4'd2;
                  initial_cmd_len <= 4'd2;
                  state <= CMD;
                end
                8'b11??????: begin
                  // TALK / POLL DEVICE ($C0-$FF = %11_rr_abcd -> header $80|(len-1) + LSB..MSB)
                  pending_data <= 3'd0;
                  if (din[3:0] == kbd_dev_addr) begin
                    case (din[5:4])
                      2'd0: begin
                        if (kbd_r0_cnt > 5'd0) begin
                          reg [7:0] ev0, ev1;
                          ev0 = kbd_r0_fifo[kbd_r0_tail];
                          ev1 = (kbd_r0_cnt >= 5'd2) ? kbd_r0_fifo[kbd_r0_tail + 4'd1] : 8'hFF;
                          data <= {16'd0, ev0, ev1};
                          pending_data <= 3'd2;
                          if (kbd_r0_cnt >= 5'd2) begin
                            kbd_r0_tail <= kbd_r0_tail + 4'd2;
                            kbd_r0_cnt  <= kbd_r0_cnt - 5'd2;
                            if (kbd_r0_cnt == 5'd2) begin
                              device_data_pending[2] <= 8'h00;
                              kbd_srq_pending <= 1'b0;
                              if ((ev0[7] | ev1[7])) valid_kbd <= 1'b0;
                            end
                          end else begin
                            kbd_r0_tail <= kbd_r0_tail + 4'd1;
                            kbd_r0_cnt  <= 5'd0;
                            device_data_pending[2] <= 8'h00;
                            kbd_srq_pending <= 1'b0;
                            if (ev0[7]) valid_kbd <= 1'b0;
                          end
                        end
                      end
                      2'd1: ; // Keyboard R1: no data ($80)
                      2'd2: begin
                        // Keyboard R2: active-low modifier state (MSB) + LEDs (LSB)
                        data <= {16'd0,
                                 {~akd_held[7'h33], ~caps_lock_state, ~reset_key_down, ~ctrl_down,
                                  ~shift_down, ~option_down, ~cmd_down, 1'b1},
                                 {kbd_reg2_lo[7:2], (kbd_reg2_lo[1] & ~caps_lock_state), kbd_reg2_lo[0]}};
                        pending_data <= 3'd2;
                      end
                      2'd3: begin
                        // Keyboard R3: {00, srq_en, 0, addr} (MSB) + handler ID (LSB)
                        data <= {16'd0, {2'b00, srq_enable[kbd_dev_addr], 1'b0, kbd_dev_addr}, kbd_handler_id};
                        pending_data <= 3'd2;
                      end
                    endcase
                  end else if (din[3:0] == mouse_dev_addr) begin
                    case (din[5:4])
                      2'd0: begin
                        if (device_data_pending[3] > 8'd0) begin
                          reg signed [10:0] rem_x, rem_y;
                          rem_x = mouse_acc_x - $signed({{4{mouse_emit_x[6]}}, mouse_emit_x});
                          rem_y = mouse_acc_y - $signed({{4{mouse_emit_y[6]}}, mouse_emit_y});
                          // Mouse R0: MSB = {~btn0, dy}, LSB = {~btn1, dx} (returned LSB first for ROM $FC:DB58!)
                          data <= {16'd0, {~mouse_btn0, mouse_emit_y}, {~mouse_btn1, mouse_emit_x}};
                          pending_data <= 3'd2;
                          mouse_acc_x <= rem_x;
                          mouse_acc_y <= rem_y;
                          device_registers[3][1] <= {~mouse_btn1, clamp_adb7(rem_x)};
                          device_registers[3][0] <= {~mouse_btn0, clamp_adb7(rem_y)};
                          if (rem_x == 11'sd0 && rem_y == 11'sd0) begin
                            device_data_pending[3] <= 8'h00;
                            valid_mouse_data <= 1'b0;
                            mouse_srq_pending <= 1'b0;
                            mouse_new_during_pair <= 1'b0;
                          end
                        end
                      end
                      2'd1, 2'd2: ; // Mouse R1/R2: no data ($80)
                      2'd3: begin
                        // Mouse R3: {01, srq_en, 0, addr} (MSB) + handler ID (LSB)
                        data <= {16'd0, {2'b01, srq_enable[mouse_dev_addr], 1'b0, mouse_dev_addr}, mouse_handler_id};
                        pending_data <= 3'd2;
                      end
                    endcase
                  end
                  cmd_response_ready <= 1'b1;
                end
                default: ;
              endcase
            end

            CMD: begin
`ifdef DEBUG_ADB
              $display("ADB CMD state: din=0x%02h cmd=0x%02h cmd_len=%d initial_cmd_len=%d", din, cmd, cmd_len, initial_cmd_len);
`endif
              if (cmd_len > 4'd0) begin
                cmd_data[(cmd_len - 4'd1)*8 +: 8] <= din;
                cmd_len <= cmd_len - 4'd1;
              end
            end
            default: ;
          endcase
        end else if (strobe) begin
`ifdef DEBUG_ADB
          $display("ADB_MODULE_WR_C026: cen=%b strobe=%b din=%02h [BLOCKED - CEN NOT HIGH]", cen, strobe, din);
`endif
        end
      end

      8'h27: begin
        // $C027 - ADB Control Register
        if (rw) begin
          // Read $C027 - Status bits
          // bit 7: Mouse Data register full (valid_mouse_data) OR command response ready
          // bit 6: Mouse interrupt enable
          // bit 5: Data register contains valid data (pending_data)
          // bit 4: Data interrupt enable
          // bit 3: Keyboard data valid
          // bit 2: Keyboard interrupt enable
          // bit 1: Mouse coordinate flag (0=X next, 1=Y next)
          // bit 0: Command full
          // bit 7 (MOUSE_DATA) is mouse-data-only. It must NOT reflect a pending
          // command/keyboard response: the ROM IRQ dispatcher (FF:BE31..BE3D)
          // reads $C027 and treats bit7&bit6 as "mouse interrupt", so a command
          // response (pending_data>0) or kbd SRQ leaking into bit7 makes the
          // firmware misroute every ADB IRQ to the mouse handler and never drain
          // the keyboard SRQ -> wedge. gsplus sets bit7 from mouse data only and
          // signals response data via bit5 (DATA_VALID) instead.
          // bit 5 (DATA_VALID) reflects a command response OR a pending keyboard
          // SRQ so the firmware knows there's a byte to read at $C026 (gsplus:
          // DATA_VALID set when interrupt_byte!=0 or data_pending>0).
          dout <= {
            valid_mouse_data,      // bit 7: mouse data valid ONLY
            mouse_int,             // bit 6: mouse interrupt enable
            c026_data_valid,       // bit 5: valid data (cmd response, SRQ, DeskMgr, or Flush)
            data_int,              // bit 4: data interrupt enable
            valid_kbd,             // bit 3: keyboard data valid
            kbd_int,               // bit 2: keyboard interrupt enable
            mouse_coord,           // bit 1: mouse coordinate flag
            cmd_full               // bit 0: command full
          };
`ifdef DEBUG_ADB
          if (strobe && valid_mouse_data) begin
            $display("C027 READ: mouse_valid=1 mouse_coord=%b -> 0x%02h",
                     mouse_coord,
                     {valid_mouse_data | (pending_data > 0), mouse_int, pending_data > 0 ? 1'b1 : 1'b0, data_int, valid_kbd, kbd_int, mouse_coord, cmd_full});
          end
`endif
        end else if (cen & strobe) begin
          // Write $C027 - Interrupt enables
          mouse_int <= din[6];
          data_int <= din[4];
          kbd_int <= din[2];
        end
      end

      // Apple IIe keyboard compatibility registers ($C000-$C00F readback)
      8'b0000_????: begin
        if (rw) begin
          dout <= K;  // Return current key with strobe bit

          // GSplus-style key repeat: generate repeat on $C000 READ
          // Only trigger on RISING edge of strobe to prevent multiple repeats per bus cycle
          if (addr == 8'h00 && strobe && !strobe_prev && !K[7] && !p1_valid && !p2_valid && ps2_key_held && held_iie_char != 8'hFF && repeat_delay_vbl != 8'd0) begin
            if ($signed(hz60_count - repeat_vbl_target) >= 0) begin
              reg [7:0] dyn_rep_chr;
              dyn_rep_chr = (held_apple_key != 8'h7F) ? ascii_rom_out : held_iie_char;
              if (dyn_rep_chr != 8'hFF) begin
                K <= {1'b1, dyn_rep_chr[6:0]};
                held_iie_char <= dyn_rep_chr;
                c025[3] <= 1'b1;
              end
              repeat_vbl_target <= hz60_count + {8'd0, repeat_rate_vbl};
`ifdef DEBUG_VERBOSE
              $display("ADB REPEAT: char=%02h at hz60=%d next_target=%d", dyn_rep_chr, hz60_count, hz60_count + {8'd0, repeat_rate_vbl});
`endif
            end
          end
        end
      end
      
      8'h10: begin  // $C010 - Keyboard strobe clear (ANY access clears strobe)
        if (rw) begin
          dout <= {akd, K[6:0]};  // Any-key-down + key (Hardware Reference, ADB firmware)
        end
        // Clear strobe on ANY access (read or write) - matches GSplus behavior
        if (cen & strobe & !c010_processed_this_strobe) begin
`ifdef DEBUG_ADB
          $display("ADB C010 WRITE PROCESSED (cen=%b, strobe=%b) - processing C010 clear", cen, strobe);
          $display("ADB C010: K before clear = %02h, fifo_count=%d", K, kbd_fifo_count);
`endif
          c010_processed_this_strobe <= 1'b1;  // Mark that we processed C010 this strobe transaction
          K <= {1'b0, K[6:0]};  // Clear strobe bit
          kbd_strobe <= 1'b0;  // Clear ADB strobe
          c025[3] <= 1'b0;  // Clear repeat function flag (GSplus: g_c025_val &= ~0x08)

          // Advance FIFO to next character
          if (kbd_fifo_count > 0) begin
            kbd_fifo_tail <= (kbd_fifo_tail + 4'd1) & 4'd7;  // MAX_KBD_BUF-1 mask
            kbd_fifo_count <= kbd_fifo_count - 1'd1;

            // Load next character if available (kbd_fifo_count > 1 means there's another after this one)
            if (kbd_fifo_count > 1) begin
              // Next FIFO entry (already Apple IIe ASCII)
              reg [7:0] next_char;
              next_char = kbd_fifo[(kbd_fifo_tail + 1) % MAX_KBD_BUF];

              // Load next character - duplicates are allowed (e.g., "tt")
              K <= {1'b1, next_char[6:0]};
              keypad_mod <= next_char[7];
              kbd_strobe <= 1'b1;
              valid_kbd <= 1'b1;
`ifdef DEBUG_ADB
              $display("ADB C010: Loaded next FIFO char=%02h", next_char);
`endif
            end else begin
              valid_kbd <= 1'b0;
            end
          end else begin
            valid_kbd <= 1'b0;
          end
        end else if (cen & strobe & c010_processed_this_strobe) begin
`ifdef DEBUG_ADB
          $display("ADB C010 WRITE REJECTED - already processed this strobe transaction (cen=%b, strobe=%b)", cen, strobe);
`endif
        end
      end
      
      // Paddle/Joystick registers (stub)
      8'h60, 8'h61, 8'h62, 8'h63: begin
        dout <= 8'd0;
      end

      8'h64, 8'h65, 8'h66, 8'h67: begin
        dout <= 8'd0;
      end

      8'h24: begin
        // $C024 - Mouse Data Register (read-only)
        // Returns X delta then Y delta on alternating reads
        if (rw) begin
          if (valid_mouse_data) begin
            if (mouse_coord) begin
              dout <= c024_y_latch;
            end else begin
              dout <= {~mouse_btn1, mouse_emit_x};
            end
          end else begin
            if (mouse_coord) begin
              dout <= {~mouse_btn0, 7'b0000000};
            end else begin
              dout <= {~mouse_btn1, 7'b0000000};
            end
          end

          // Mark that C024 was read this strobe cycle (for falling edge handling)
          if (strobe) begin
            c024_was_read <= 1'b1;
          end
        end
      end

      default: dout <= 8'd0;
    endcase

    // Clear $C025[5] update-modifier latch on falling edge after $C025 read
    if (~strobe & strobe_prev & c025_was_read) begin
      mod_latch <= 1'b0;
      c025_was_read <= 1'b0;
    end

    // Handle C024 mouse_coord toggle on falling edge of strobe.
    // Freeze Y onto c024_y_latch and zero mouse_acc_x/y on the X read so any
    // PS/2 packet arriving between the X and Y reads accumulates cleanly for
    // the NEXT poll without corrupting Y or being wiped on the Y read!
    if (~strobe & strobe_prev & c024_was_read) begin
      if (valid_mouse_data) begin
        if (mouse_coord) begin
          mouse_coord <= 1'b0;
          if (!(mouse_new_during_pair || (mouse_acc_x != 11'sd0) || (mouse_acc_y != 11'sd0) ||
                ((ps2_mouse[24] != ps2_mouse_toggle_prev) && mouse_autopoll_active))) begin
            valid_mouse_data <= 1'b0;
            device_data_pending[3] <= 8'h00;
          end
          mouse_new_during_pair <= ((mouse_acc_x != 11'sd0) || (mouse_acc_y != 11'sd0) ||
                                    ((ps2_mouse[24] != ps2_mouse_toggle_prev) && mouse_autopoll_active));
        end else begin
          c024_y_latch <= {~mouse_btn0, mouse_emit_y};
          if (ps2_mouse[24] == ps2_mouse_toggle_prev) begin
            reg signed [10:0] rem_x, rem_y;
            rem_x = mouse_acc_x - $signed({{4{mouse_emit_x[6]}}, mouse_emit_x});
            rem_y = mouse_acc_y - $signed({{4{mouse_emit_y[6]}}, mouse_emit_y});
            mouse_acc_x <= rem_x;
            mouse_acc_y <= rem_y;
            device_registers[3][1] <= {~mouse_btn1, clamp_adb7(rem_x)};
            device_registers[3][0] <= {~mouse_btn0, clamp_adb7(rem_y)};
            mouse_new_during_pair <= (rem_x != 11'sd0) || (rem_y != 11'sd0);
          end
          mouse_coord <= 1'b1;
        end
      end else begin
        // Toggle coord even when no data (maintains alternating pattern)
        mouse_coord <= ~mouse_coord;
      end
      c024_was_read <= 1'b0;  // Clear the flag after handling
    end

    // Clear c024_was_read / c025_was_read on falling edge even if not handled above
    if (~strobe & strobe_prev) begin
      c024_was_read <= 1'b0;
      c025_was_read <= 1'b0;
    end

    // IDLE->DATA transition: on the strobe FALLING edge after the response
    // header was read (flag set in the C026 IDLE read block). Doing this on the
    // falling edge guarantees the CPU has already latched the header byte, and
    // is robust to phi2/strobe-edge alignment (the rising-edge+cen approach
    // could miss, stranding the response). Mirrors the C024 falling-edge handler.
    if (~strobe & strobe_prev & c026_data_byte_read) begin
      c026_data_byte_read <= 1'b0;
      if (state == DATA) begin
        if (pending_data <= 3'd1) begin
          pending_data <= 3'd0;
          state <= IDLE;
          data <= 32'h00000008;
        end else begin
          data <= {8'd0, data[31:8]};
          pending_data <= pending_data - 3'd1;
        end
      end
    end

    if (~strobe & strobe_prev & c026_status_read_with_data) begin
      // Enter DATA only when payload bytes follow the header.
      state <= (pending_data > 3'd0) ? DATA : IDLE;
      cmd_response_ready <= 1'b0;
      c026_status_read_with_data <= 1'b0;
`ifdef DEBUG_ADB
      $display("ADB C026 HEADER->DATA (falling): pending=%d data=%08h", pending_data, data);
`endif
    end

    // Ctrl-OA-Esc desk-mgr byte (0x20): clear desk_mgr_pending on the strobe
    // FALLING edge, AFTER the CPU has latched the combinational dout_comb=0x20.
    // (Clearing on the rising edge raced the CPU read -> it latched 0x00 and the
    // ROM ADB IRQ handler at FF:BE67 never saw the desk-mgr bit, so the Control
    // Panel never opened.) Mirrors the c026_status_read_with_data handler above.
    if (~strobe & strobe_prev & deskmgr_read_with_pending) begin
      desk_mgr_pending <= 1'b0;
      deskmgr_read_with_pending <= 1'b0;
`ifdef DEBUG_DESKMGR
      $display("DESKMGR: 0x20 consumed on strobe falling edge -> desk_mgr_pending cleared");
`endif
    end

    if (~strobe & strobe_prev & flush_read_with_pending) begin
      flush_kbd_pending <= 1'b0;
      pending_irq <= 1'b0;
      flush_read_with_pending <= 1'b0;
    end

    // Update edge detection register on every cycle
    strobe_prev <= strobe;
    rw_prev <= rw;  // Track read/write transitions

    // Note: removed noisy ADB_STATE_TRACK debug output
  end
end

endmodule
