//============================================================================
//  WOZ floppy controller -- track streaming and write-back
//
//  Copyright (c) 2026 Alan Steremberg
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


module woz_floppy_controller #(
    parameter IS_35_INCH = 0,
    parameter BRAM_ADDR_WIDTH = 14, // 16KB per buffer (bitstream <=10KB; >16KB FLUX streams via 2x8KB ping-pong)
    parameter [13:0] EASY_FMT_MIN_BYTES = 14'd4096 // Multi-sector format threshold (~5.5+ 3.5" sectors; single sector is ~730B)
) (
    input             clk,
    input             reset,

    // SD Block Device Interface
    output reg [31:0] sd_lba,
    output reg        sd_rd,
    output reg        sd_wr,
    input             sd_ack,
    input      [8:0]  sd_buff_addr,
    input      [4:0]  sd_buff_blk,   // block index within a multi-block read (hps_io sd_buff_addr[13:9])
    output     [5:0]  sd_blk_cnt,    // blocks-1 for the current request (track reads only)
    input      [7:0]  sd_buff_dout,
    output     [7:0]  sd_buff_din,
    input             sd_buff_wr,

    // Disk Status
    input             img_mounted,
    input             img_readonly,
    input      [63:0] img_size,

    // Drive Interface
    input      [7:0]  track_id,      // TMAP Index: 3.5"={track[6:0],side}, 5.25"={2'b0,qtr_track}
    output reg        ready,         // High when valid WOZ loaded and track ready
    output wire       disk_mounted,  // High when valid WOZ is loaded (stays high, doesn't toggle during seeks)
    output reg        busy,          // High during load/save operations
    input             active,        // Motor active (used for save triggers)
    input             flush_req,     // Pre-swap / OSD open immediate flush request

    // Bitstream Interface (to IWM)
    output wire [31:0] bit_count,    // Number of bits in current track (combinational mux)
    input      [15:0] bit_addr,      // Read address (16-bit for FLUX tracks up to 64KB)
    input             stable_side,   // Stable side for data reads (captured when motor starts)
    output     [7:0]  bit_data,      // Read data
    input      [7:0]  bit_data_in,   // Write data
    input             bit_we,        // Write enable (sets dirty)
    input      [15:0] bit_wr_addr,   // Write address (latched, may differ from bit_addr)

    // Track load notification (for flux_drive to reset position)
    output reg        track_load_complete,  // Pulses high for 1 cycle when physical track finishes loading

    // FLUX track support (WOZ v3)
    output wire       is_flux_track,        // Current track uses flux timing data (not bitstream)
    output wire [31:0] flux_data_size,      // Size in bytes of flux timing data (when is_flux_track=1)
    output wire [31:0] flux_total_ticks,    // Sum of FLUX bytes for timing normalization

    // Track data validity (independent of controller state)
    // Unlike `ready` (which requires state == S_IDLE), this signal indicates that the BRAM
    // data for the currently selected side matches the requested track. It stays high even
    // while the controller is loading the OTHER side. This prevents flux playback from being
    // suppressed during dual-side track loads.
    output wire       track_data_valid,

    // Disk type mismatch detection
    output wire       disk_type_mismatch, // High when loaded WOZ disk_type doesn't match IS_35_INCH

    // Write-protect flag from WOZ INFO chunk (byte offset 2).
    // Some copy-protection (e.g. Wizardry) refuses to boot unless the disk reports WP=1.
    output wire       disk_write_protected,

    // Optimal bit timing from WOZ INFO chunk (byte offset 39), in 125ns units.
    // 32 = the 4us standard for 5.25"; a handful of titles master at 28/29/34.
    // 0 when absent (WOZ1 has no such field) -- consumers treat 0 as "standard".
    output wire [7:0] optimal_bit_timing,
    output wire       easy_woz_disk,

    // DEBUG: running sum of all sd_buff bytes received during track loads
    // (S_READ_TRACK). Reset at each load start. Compared between sim (golden)
    // and FPGA overlay to detect HPS data-delivery corruption.
    output reg [15:0] dbg_load_sum,
    // DEBUG: byte count and ack-fall (block) count for the same load window.
    output reg [13:0] dbg_load_bytes,
    output reg [7:0]  dbg_load_blocks
);

    //=========================================================================
    // Internal State
    //=========================================================================
    
    // Meta RAM: 2KB (Stores exact LBA 0..2 = bytes 0..1535 of standard WOZ2, or LBA 0 of WOZ1, plus FLUX map)
    // - Header: 0-11 (CRC32 at 8-11)
    // - INFO:   12-79 (payload 20-79)
    // - TMAP:   80-247 (payload 88-247 = META_TMAP_BASE)
    // - TRKS:   248-255 hdr + 256-1535 table (= META_TRKS_BASE; in WOZ1, 256-511 mirrors LBA 0 bytes 256-511)
    // - FLUX:   1536-1695 (= META_FLUX_BASE)
    reg  [10:0] meta_addr;
    wire [7:0]  meta_dout;
    reg         meta_we;
    reg  [7:0]  meta_din;
    wire        saving_meta_active;
    wire [10:0] meta_addr_a;

    bram #(.width_a(8), .widthad_a(11)) meta_ram (
        .clock_a(clk),
        .address_a(meta_addr_a),
        .wren_a(meta_we && !saving_meta_active),
        .data_a(meta_din),
        .q_a(meta_dout),
        .clock_b(clk),
        .address_b(meta_read_addr), // Port B used for lookups
        .wren_b(1'b0),
        .data_b(8'h00),
        .q_b(meta_read_data)
    );

    // Track RAM: 16KB per side (3.5") (Stores bitstream)
    //
    // IMPORTANT: On the IIgs, the Sony protocol uses HDSEL/SEL (bit7 of $C031) as both:
    // - the "SEL" bit in the 4-bit command/address nibble, and
    // - the physical head select.
    //
    // The ROM frequently toggles SEL as part of status reads (e.g. /READY is addr $0B),
    // which would cause a naïve SD-backed loader to thrash-reload side 0/1 repeatedly.
    // Real hardware switches heads instantly; emulate that by caching each side's track
    // bitstream independently and just muxing the output on SEL changes.
    reg  [15:0] track_load_addr;  // 16-bit to support tracks up to 128 blocks (64KB)
    reg         track_load_we;
    reg  [7:0]  track_load_data;
    wire [7:0]  track_ram_dout0;
    wire [7:0]  track_ram_dout1;
    wire [7:0]  bit_data0;
    wire [7:0]  bit_data1;
    reg         load_side;   // Which side is currently being DMA-loaded/saved (3.5" only)
    reg         track_load_side; // Side captured with track_load_* for synchronous BRAM write

    // During S_SAVE_TRACK, sd_buff_addr drives BRAM directly. Port A is synchronous, so
    // q_a updates on clk edges; register the save-side output before handing it to the
    // block device so the address/data pairing is stable at the simulator boundary.
    // For WOZ1 (trks_byte_offset != 0, typically 256), track N's 6656 bytes sit at
    // raw offset [trks_byte_offset .. trks_byte_offset+6655] inside the 14-block span,
    // while [0 .. trks_byte_offset-1] (WOZ1 header/TMAP or prev track) were stashed at
    // BRAM [6656 .. 6656+trks_byte_offset-1] and [trks_byte_offset+6656 .. 7167] (next
    // track) were stashed at BRAM [trks_byte_offset+6656 .. 7167] during S_READ_TRACK.
    wire [15:0] raw_save_off = {blocks_processed[6:0], sd_buff_addr};
    wire [15:0] v1_save_off  = (raw_save_off < {7'd0, trks_byte_offset})
                             ? (16'd6656 + raw_save_off)
                             : ((raw_save_off - {7'd0, trks_byte_offset}) < 16'd6656)
                               ? (raw_save_off - {7'd0, trks_byte_offset})
                               : raw_save_off;
    wire [BRAM_ADDR_WIDTH-1:0] save_bram_addr = is_woz_v1
        ? v1_save_off[BRAM_ADDR_WIDTH-1:0]
        : {blocks_processed[BRAM_ADDR_WIDTH-10:0], sd_buff_addr};
    wire saving_active = (state == S_SAVE_TRACK);
    assign saving_meta_active = (state == S_SAVE_META) || (state == S_WRITE_CRC);
    assign meta_addr_a = saving_meta_active ? {blocks_processed[1:0], sd_buff_addr} : meta_addr;
    wire [BRAM_ADDR_WIDTH-1:0] bram_addr_a = saving_active ? save_bram_addr : track_load_addr[BRAM_ADDR_WIDTH-1:0];

    // sd_buff_din is always registered. In save mode this avoids exposing BRAM q_a as a raw
    // combinational path to the C++ block-device shim, which can otherwise sample stale data
    // around sd_buff_addr changes.
    reg  [7:0]  sd_buff_din_reg;
    reg  [10:0] save_meta_addr_d1;
    reg  [31:0] crc_reg;
    reg  [31:0] crc_final;
    wire [7:0]  save_trk_din = (IS_35_INCH && save_side) ? track_ram_dout1 : track_ram_dout0;
    wire [7:0]  crc_override_byte =
        (save_meta_addr_d1 == 11'd8)  ? ((state == S_WRITE_CRC) ? crc_final[7:0]   : 8'h00) :
        (save_meta_addr_d1 == 11'd9)  ? ((state == S_WRITE_CRC) ? crc_final[15:8]  : 8'h00) :
        (save_meta_addr_d1 == 11'd10) ? ((state == S_WRITE_CRC) ? crc_final[23:16] : 8'h00) :
                                        ((state == S_WRITE_CRC) ? crc_final[31:24] : 8'h00);
    wire [7:0]  save_meta_din = (save_meta_addr_d1 >= 11'd8 && save_meta_addr_d1 <= 11'd11)
                              ? crc_override_byte : meta_dout;
    wire [7:0]  save_din = saving_meta_active ? save_meta_din : save_trk_din;
    assign sd_buff_din = sd_buff_din_reg;

    function automatic [31:0] crc32_byte(input [31:0] c, input [7:0] d);
        integer i;
        reg [31:0] v;
        begin
            v = c ^ {24'd0, d};
            for (i = 0; i < 8; i = i + 1)
                v = v[0] ? ((v >> 1) ^ 32'hEDB88320) : (v >> 1);
            crc32_byte = v;
        end
    endfunction

    // Per-side dirty flags (track which side was modified by IWM writes)
    reg         dirty_side0;
    reg         dirty_side1;
`ifdef DEBUG_VERBOSE
    reg [31:0]  bit_we_count;
`endif
    // Per-side track location metadata (for correct save-back to WOZ file)
    reg  [15:0] trk_start_block_side0;
    reg  [15:0] trk_start_block_side1;
    reg  [15:0] trk_block_count_side0;
    reg  [15:0] trk_block_count_side1;
    // Save state tracking
    reg         save_side;          // Which side is currently being saved
    reg         saving_second_side; // Need to save the other side after current save
    reg         save_is_flush;      // Save triggered by motor-off (return to IDLE, not SEEK)

    // BRAM port B address mux: use latched write address during writes, read address otherwise.
    // The read-modify-write in flux_drive latches BRAM_ADDR at read time (cycle N), but by
    // write time (cycle N+1) bit_position has advanced so bit_addr may point to a different byte.
    // Using the latched address ensures the modified byte is written back to the correct location.
    // TMAP and FLUX each have 160 entries. Leave cached tracks and any
    // pending save intact if the mechanism reports an out-of-range index.
    // Tagged 2x8KB ping-pong FLUX chunk cache inside the 16KB track BRAM:
    // Bitstream tracks (<=16KB) address [13:0] linearly. FLUX tracks >16KB map
    // two 8KB halves (half 0 = 0x0000..0x1FFF, half 1 = 0x2000..0x3FFF) by 8KB
    // chunk tag (bit_addr[15:13]) so the idle half reloads ahead of playback
    // without ever overwriting the active half.
    reg  [3:0]  flux_h0_chunk_s0, flux_h1_chunk_s0;
    reg  [3:0]  flux_h0_chunk_s1, flux_h1_chunk_s1;
    reg         chunk_target_half;
    reg  [3:0]  chunk_target_id;

    reg         latched_readonly;
    reg [15:0]  flux_chunk_lba;
    reg  [8:0]  flux_map_off;
    reg         flux_page_valid;
    reg         flux_meta_dirty;
    reg         upd_clear_flux;
    reg  [7:0]  cached_trks_idx_side1 = 8'hFF;

    wire        write_side_is_flux = (IS_35_INCH && track_id[0]) ? is_flux_side1 : is_flux_side0;
    wire [15:0] write_side_blks    = (IS_35_INCH && track_id[0]) ? trk_block_count_side1 : trk_block_count_side0;
    wire [7:0]  write_side_tidx    = (IS_35_INCH && track_id[0]) ? cached_trks_idx_side1 : cached_trks_idx_side0;
    wire        flux_can_promote_w;
    wire        write_blocked      = latched_readonly || (info_wp != 8'd0) || (write_side_is_flux && !flux_can_promote_w);
    wire track_id_in_map = track_id < 8'd160;
    wire mapped_bit_we = bit_we && track_id_in_map && woz_valid && !write_blocked;
    wire [15:0] raw_addr_b = mapped_bit_we ? bit_wr_addr : bit_addr;
    wire        flux_rd_h1_s0 = is_flux_side0 && (flux_size_side0 > 32'd16384) && ({1'b0, bit_addr[15:13]} == flux_h1_chunk_s0);
    wire        flux_rd_h1_s1 = is_flux_side1 && (flux_size_side1 > 32'd16384) && ({1'b0, bit_addr[15:13]} == flux_h1_chunk_s1);
    wire [BRAM_ADDR_WIDTH-1:0] bram_addr_b_s0 = (!mapped_bit_we && is_flux_side0 && (flux_size_side0 > 32'd16384))
                                              ? {flux_rd_h1_s0, bit_addr[12:0]}
                                              : raw_addr_b[BRAM_ADDR_WIDTH-1:0];
    wire [BRAM_ADDR_WIDTH-1:0] bram_addr_b_s1 = (!mapped_bit_we && is_flux_side1 && (flux_size_side1 > 32'd16384))
                                              ? {flux_rd_h1_s1, bit_addr[12:0]}
                                              : raw_addr_b[BRAM_ADDR_WIDTH-1:0];

    // Independent Port-A GAP4 orphan-sector wipe for stock Main_MiSTer easy-WOZ 3.5" formats:
    // Stock Main_MiSTer's a2_po_to_woz35() pads tracks ~750B longer than GS/OS's physical track
    // format stream and scans linearly from bit 0 for D5 AA AD without checking D5 AA 96 headers.
    // Wiping the untouched tail gap [last_addr+1 .. start_addr-1] to 0xFF via idle Port A (114.55 MHz,
    // ~6.5 us per side, independent of HDSEL switches on Port B) eliminates orphaned pre-format sectors.
    reg        s0_wr_open = 1'b0, s1_wr_open = 1'b0;
    reg [13:0] s0_start_addr = 14'd0, s0_last_addr = 14'd0, s0_bytes_touched = 14'd0;
    reg [13:0] s1_start_addr = 14'd0, s1_last_addr = 14'd0, s1_bytes_touched = 14'd0;
    reg [11:0] s0_idle_cnt = 12'd0, s1_idle_cnt = 12'd0;
    reg        wipe0_active = 1'b0, wipe1_active = 1'b0;
    reg [13:0] wipe0_addr = 14'd0, wipe0_stop = 14'd0, wipe0_max = 14'd0, wipe0_guard = 14'd0;
    reg [13:0] wipe1_addr = 14'd0, wipe1_stop = 14'd0, wipe1_max = 14'd0, wipe1_guard = 14'd0;
    wire       wipe0_run = (IS_35_INCH != 0) && wipe0_active && (state == S_IDLE) && !track_load_we;
    wire       wipe1_run = (IS_35_INCH != 0) && wipe1_active && (state == S_IDLE) && !track_load_we;
    wire       ez_wipe_busy = (IS_35_INCH != 0) && (wipe0_active || wipe1_active ||
                              (easy_woz_disk && ((s0_wr_open && (s0_bytes_touched >= EASY_FMT_MIN_BYTES)) ||
                                                 (s1_wr_open && (s1_bytes_touched >= EASY_FMT_MIN_BYTES)))));

    // Dual port RAM for Track Data (Side 0) — used by both 3.5" and 5.25"
    bram #(.width_a(8), .widthad_a(BRAM_ADDR_WIDTH)) track_ram_side0 (
        .clock_a(clk),
        .address_a(wipe0_run ? wipe0_addr : bram_addr_a),
        .wren_a((track_load_we && (!IS_35_INCH || (track_load_side == 1'b0))) || wipe0_run),
        .data_a(wipe0_run ? 8'hFF : track_load_data),
        .q_a(track_ram_dout0),

        .clock_b(clk),
        .address_b(bram_addr_b_s0),
        .wren_b(mapped_bit_we && (!IS_35_INCH || (track_id[0] == 1'b0))),
        .data_b(bit_data_in),
        .q_b(bit_data0)
    );

    // Dual port RAM for Track Data (Side 1) — 3.5" only (double-sided)
    generate
        if (IS_35_INCH) begin : gen_side1_ram
            bram #(.width_a(8), .widthad_a(BRAM_ADDR_WIDTH)) track_ram_side1 (
                .clock_a(clk),
                .address_a(wipe1_run ? wipe1_addr : bram_addr_a),
                .wren_a((track_load_we && (track_load_side == 1'b1)) || wipe1_run),
                .data_a(wipe1_run ? 8'hFF : track_load_data),
                .q_a(track_ram_dout1),

                .clock_b(clk),
                .address_b(bram_addr_b_s1),
                .wren_b(mapped_bit_we && (track_id[0] == 1'b1)),
                .data_b(bit_data_in),
                .q_b(bit_data1)
            );
        end else begin : gen_no_side1
            assign track_ram_dout1 = 8'd0;
            assign bit_data1 = 8'd0;
        end
    endgenerate

    // Use stable_side for data reads - this prevents SEL toggling during status reads
    // from causing the mux to return data from the wrong side
    assign bit_data = (IS_35_INCH && stable_side) ? bit_data1 : bit_data0;

    // bit_count: Return the correct bit_count for the requested track.
    //
    // The single-track-per-side BRAM cache means only ONE track per side is stored.
    // When seeking to a new track, we need to return the CORRECT bit_count:
    //
    // 1. If requested track matches cached track → return cached bit_count (correct data in BRAM)
    // 2. If currently loading a track → return the pending track's bit_count (trk_bit_count)
    //    This gives flux_drive a reasonable bit_count during loading (data is garbage anyway)
    // 3. Otherwise → return cached side's bit_count (best effort for rapid SEL toggles)
    //
    // The key insight: returning bit_count=0 causes no flux transitions, which makes
    // the ROM timeout waiting for data. Returning a reasonable non-zero value lets
    // flux_drive generate flux (even from garbage data) which keeps the ROM responsive.
    //
    // After track load completes, current_track_id_sideX is updated and the correct
    // bit_count is returned for subsequent reads.
    wire track_side0_match = (current_track_id_side0 == track_id);
    wire track_side1_match = (current_track_id_side1 == track_id);
    // Use stable_side for all runtime selections to prevent toggling during status reads
    wire selected_track_match = (IS_35_INCH && stable_side) ? track_side1_match : track_side0_match;
    wire [31:0] selected_bit_count = (IS_35_INCH && stable_side) ? bit_count_side1 : bit_count_side0;
    wire is_loading = (state == S_SEEK_LOOKUP) || (state == S_READ_TRACK);

    // track_data_valid: BRAM data for the selected side matches the requested track.
    // Unlike `ready`, this does NOT require state == S_IDLE. It stays true when the
    // controller is busy loading the other side, allowing flux playback to continue.
    // Use track_id[0] (not stable_side) for side selection to avoid 1-cycle phase mismatch:
    // track_id already encodes the side, so this stays in sync regardless of stable_side timing.
    wire track_data_valid_match = (IS_35_INCH && track_id[0]) ? track_side1_match : track_side0_match;
    assign track_data_valid = woz_valid && track_id_in_map && track_data_valid_match;
    // During loading, use the pending track's bit_count IF we're loading the stable_side.
    // If we're loading the other side, keep using selected_bit_count to avoid glitches.
    wire loading_matches_stable = (!IS_35_INCH) || (load_side == stable_side);
    wire [31:0] loading_bit_count = (trk_bit_count > 0 && loading_matches_stable) ? trk_bit_count : selected_bit_count;
    assign bit_count = woz_valid ? (selected_track_match ? selected_bit_count :
                                    (is_loading ? loading_bit_count : selected_bit_count)) : 32'd0;

    // FLUX track format selection - use stable_side like bit_count
    wire selected_is_flux = (IS_35_INCH && stable_side) ? is_flux_side1 : is_flux_side0;
    wire [31:0] selected_flux_size = (IS_35_INCH && stable_side) ? flux_size_side1 : flux_size_side0;
    wire [31:0] selected_flux_total_ticks = (IS_35_INCH && stable_side) ?
                                            flux_total_ticks_side1 : flux_total_ticks_side0;
    assign is_flux_track = woz_valid ? (selected_track_match ? selected_is_flux :
                                        (is_loading ? pending_is_flux : selected_is_flux)) : 1'b0;
    assign flux_data_size = woz_valid ? (selected_track_match ? selected_flux_size :
                                         (is_loading && pending_is_flux ? trk_bit_count : selected_flux_size)) : 32'd0;
    assign flux_total_ticks = woz_valid ? (selected_track_match ? selected_flux_total_ticks :
                                           (is_loading && pending_is_flux ? pending_flux_total_ticks : selected_flux_total_ticks)) : 32'd0;

    // State Machine
    localparam S_INIT             = 4'd0;
    localparam S_DETECT           = 4'd1;
    localparam S_SCAN_WOZ         = 4'd2; // Scan header + chunks to cache INFO/TMAP/TRKS
    localparam S_IDLE             = 4'd3;
    localparam S_SEEK_LOOKUP      = 4'd4;
    localparam S_READ_TRACK       = 4'd5;
    localparam S_SAVE_TRACK       = 4'd6;
    localparam S_READ_FLUX_CHUNK  = 4'd7; // Background 8KB ping-pong prefetch for FLUX tracks >16KB
    localparam S_ZERO_EMPTY_TRACK = 4'd8; // Zero-fill BRAM for unmapped (TMAP==FF) track before IDLE
    localparam S_PREP_WOZ1_SAVE   = 4'd9; // Populate WOZ1 footer & neighbor prefix/suffix before saving new slot
    localparam S_SAVE_META        = 4'd10;// Write updated TMAP/TRKS metadata (LBA 0 or LBA 0..2)
    localparam S_CALC_CRC         = 4'd11;// Stream file bytes 12..EOF through IEEE CRC-32 on flush
    localparam S_WRITE_CRC        = 4'd12;// Commit updated header CRC32 at LBA 0 bytes 8..11

    reg [3:0] state = S_INIT;
    reg [7:0] current_track_id_side0;
    reg [7:0] current_track_id_side1;
    reg [7:0] cached_trks_idx_side0 = 8'hFF;
    reg [7:0] pending_trks_idx      = 8'hFF;
    reg [7:0] pending_track_id;
    reg       woz_valid;
    reg       old_ack;

    // For 3.5" dual-side loading: load both sides when physical track changes
    reg       loading_second_side;    // Set after side 0 loaded, cleared after side 1
    reg [6:0] target_physical_track;  // Physical track being loaded (track_id[7:1])

    // Settling time: wait for PHYSICAL track to be stable before loading
    // During fast seeks (boot), the head steps rapidly through tracks.
    // Starting a load before settling causes thrashing restarts.
    // IMPORTANT: Use physical track (track_id[7:1]) NOT full track_id,
    // because SEL toggles (track_id[0]) shouldn't reset settling.
    reg [6:0]  last_physical_track;   // Previous physical track for change detection
    reg [19:0] settle_counter;        // Cycles since last physical track change
    localparam SETTLE_THRESHOLD = 20'd50000;   // 3.5": ~3.5ms head settle
    // 5.25": with the debounced (physical) head walk, seek code rests ~19ms per
    // quarter-track transit and the physical-track pair changes every 2 rests
    // (~38ms). Loading every transit position lets slow real-SD track loads lag
    // the head (boot read races -> intermittent boots on HW). 45ms only loads
    // truly settled positions. Half-track hops within the same physical pair
    // (copy-protection nudges) do NOT reset the counter and still load at once.
    localparam SETTLE_525 = 20'd50000;         // 3.5ms (same as 3.5"): with the
    // data-valid playback gate below, transit loads only cost time and never
    // feed stale data, so no long settle is needed (45ms made boots crawl)
    wire [19:0] settle_lim = IS_35_INCH ? SETTLE_THRESHOLD : SETTLE_525;

    // Dirty flush timer: flush dirty tracks to disk after writes stop
    // Handles the case where the ROM writes to a track and reads back without
    // changing tracks or stopping the motor.
    reg [23:0] dirty_flush_timer;
    localparam [23:0] DIRTY_FLUSH_DELAY = 24'd7000000; // ~500ms at 14MHz

    reg [31:0] bit_count_side0;
    reg [31:0] bit_count_side1;
    reg [31:0] flux_total_ticks_side0;
    reg [31:0] flux_total_ticks_side1;
    reg [31:0] pending_flux_total_ticks;

    // Motor-off save trigger: flush dirty tracks when motor spins down
    reg         prev_active;

    // Debug
    reg [7:0] last_debug_track_id;

    // disk_mounted is a stable "media present" signal and should go true as soon as the
    // image is mounted. The old C++ WOZ path reported media present immediately; delaying
    // until the metadata scan completes can cause ROM timeouts while it polls /DIP.
`ifdef WOZ_DISK_MOUNTED_AFTER_PARSE
    assign disk_mounted = img_mounted && woz_valid;
`else
    assign disk_mounted = img_mounted && !scan_failed;
`endif

    // Disk type mismatch: WOZ INFO disk_type 1=5.25", 2=3.5"
    assign disk_type_mismatch = woz_valid && ((IS_35_INCH && info_disk_type == 8'd1) || (!IS_35_INCH && info_disk_type == 8'd2));
    wire [15:0] sel_side_blks    = (IS_35_INCH && stable_side) ? trk_block_count_side1 : trk_block_count_side0;
    wire [7:0]  sel_side_tidx    = (IS_35_INCH && stable_side) ? cached_trks_idx_side1 : cached_trks_idx_side0;
    wire        sel_flux_prom_ok = !is_woz_v1 && std_header_layout && flux_page_valid &&
                                   (sel_side_tidx != 8'hFF) &&
                                   ((sel_side_blks >= alloc_zone_blks) ||
                                    (has_free_trks && ({16'd0, next_free_block} + {16'd0, alloc_zone_blks} <= {16'd0, woz2_alloc_blk_lim})));
    assign disk_write_protected = woz_valid && ((info_wp != 8'd0) || latched_readonly || (selected_is_flux && !sel_flux_prom_ok));
    assign optimal_bit_timing   = woz_valid ? info_bit_timing : 8'd0;
    assign easy_woz_disk        = (IS_35_INCH != 0) && woz_valid && !is_woz_v1 && is_easy_woz;

    // WOZ Parsing
    reg [10:0] meta_read_addr;
    wire [7:0] meta_read_data;

    localparam [10:0] META_TMAP_BASE = 11'd88;
    localparam [10:0] META_TRKS_BASE = 11'd256;
    localparam [10:0] META_FLUX_BASE = 11'd1536;  // After TRKS (256 + 160*8 = 1536)

    // Unmapped-track dynamic formatting & header CRC32 tracking
    reg [159:0] trks_used_bitmap;
    reg [15:0]  next_free_block;
    reg [31:0]  trks_chunk_size;
    reg         seen_trks_hdr;
    reg         have_chunk_after_trks;
    reg         std_header_layout;
    reg [15:0]  info_largest_trk;
    reg [31:0]  latched_img_size;
    reg [15:0]  scan_trk_start;
    reg [7:0]   scan_trk_blks_lo;
    reg         meta_dirty;
    reg         crc_dirty;
    reg         woz1_new_side0;
    reg  [1:0]  woz1_prep_step;
    reg  [13:0] zero_fill_cnt;

    // Background 17-clock micro-sequencer to commit newly formatted TMAP/TRKS entry into meta_ram
    reg  [4:0]  meta_upd_step;
    reg  [7:0]  upd_track_id;
    reg  [7:0]  upd_trks_idx;
    reg  [15:0] upd_start_blk;
    reg  [15:0] upd_blks;
    reg  [31:0] upd_bits;

    reg [7:0] free_trks_idx;
    reg       has_free_trks;
    reg [3:0] free_scan_grp;
    reg [7:0] free_scan_cand;
    reg       free_scan_found;

    wire [15:0] free_grp_bits = trks_used_bitmap[{free_scan_grp, 4'b0000} +: 16];
    reg  [3:0]  free_grp_off;
    reg         free_grp_has0;
    always @(*) begin : blk_find_free_grp
        if      (!free_grp_bits[0])  begin free_grp_off = 4'd0;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[1])  begin free_grp_off = 4'd1;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[2])  begin free_grp_off = 4'd2;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[3])  begin free_grp_off = 4'd3;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[4])  begin free_grp_off = 4'd4;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[5])  begin free_grp_off = 4'd5;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[6])  begin free_grp_off = 4'd6;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[7])  begin free_grp_off = 4'd7;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[8])  begin free_grp_off = 4'd8;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[9])  begin free_grp_off = 4'd9;  free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[10]) begin free_grp_off = 4'd10; free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[11]) begin free_grp_off = 4'd11; free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[12]) begin free_grp_off = 4'd12; free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[13]) begin free_grp_off = 4'd13; free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[14]) begin free_grp_off = 4'd14; free_grp_has0 = 1'b1; end
        else if (!free_grp_bits[15]) begin free_grp_off = 4'd15; free_grp_has0 = 1'b1; end
        else                         begin free_grp_off = 4'd0;  free_grp_has0 = 1'b0; end
    end

    wire [8:0]  free_trks_plus1    = {1'b0, free_trks_idx} + 9'd1;
    wire [12:0] free_trks_plus1_13 = ({4'd0, free_trks_plus1} << 3)
                                   + ({4'd0, free_trks_plus1} << 2)
                                   +  {4'd0, free_trks_plus1};
    wire [31:0] free_woz1_end_off  = {10'd0, free_trks_plus1_13, 9'd0}; // (free_trks_idx + 1) * 6656

    wire [15:0] alloc_zone_blks = IS_35_INCH ?
        ((track_id[7:5] == 3'd0) ? 16'd19 :
         (track_id[7:5] == 3'd1) ? 16'd18 :
         (track_id[7:5] == 3'd2) ? 16'd16 :
         (track_id[7:5] == 3'd3) ? 16'd15 : 16'd13) :
        (is_woz_v1 && (trks_byte_offset != 9'd0) ? 16'd14 : 16'd13);
    wire [31:0] alloc_zone_bits = IS_35_INCH ?
        ((track_id[7:5] == 3'd0) ? 32'd76928 :
         (track_id[7:5] == 3'd1) ? 32'd70592 :
         (track_id[7:5] == 3'd2) ? 32'd64192 :
         (track_id[7:5] == 3'd3) ? 32'd57856 : 32'd51456) :
        32'd51200;
    wire [31:0] trks_pool_blocks_32 = (trks_chunk_size >= 32'd1280) ? ((trks_chunk_size - 32'd1280) >> 9) : 32'd0;
    wire [15:0] trks_pool_end_blk   = 16'd3 + trks_pool_blocks_32[15:0];
    wire [15:0] img_total_blocks    = latched_img_size[24:9];
    wire [15:0] woz2_alloc_blk_lim  = have_chunk_after_trks ? trks_pool_end_blk : img_total_blocks;
    wire [31:0] woz1_alloc_byte_lim = have_chunk_after_trks ? (32'd256 + trks_chunk_size) : latched_img_size;
    wire [15:0] crc_total_blocks    = (latched_img_size == 32'd0) ? 16'd0 :
                                      16'((latched_img_size + 32'd511) >> 9);
    assign flux_can_promote_w = !is_woz_v1 && std_header_layout && flux_page_valid &&
                                (write_side_tidx != 8'hFF) &&
                                ((write_side_blks >= alloc_zone_blks) ||
                                 (has_free_trks && ({16'd0, next_free_block} + {16'd0, alloc_zone_blks} <= {16'd0, woz2_alloc_blk_lim})));

    // Streaming WOZ parser: caches INFO/TMAP/TRKS by scanning file chunks (WOZ1/WOZ2).
    reg        have_info;
    reg        have_tmap;
    reg        have_trks;
    reg [15:0] scan_blocks;

    // WOZ header is 12 bytes:
    // 4 bytes signature ("WOZ1"/"WOZ2"), 4 bytes 0xFF 0x0A 0x0D 0x0A, 4 bytes CRC32.
    reg  [3:0] hdr_pos;          // 0..11
    reg  [2:0] chunk_hdr_pos;    // 0..7  (chunk header is 8 bytes)
    reg [31:0] chunk_id;
    reg [31:0] chunk_size_acc;
    reg [31:0] chunk_left;
    reg [31:0] chunk_index;

    // INFO fields (mostly for debug)
    reg  [7:0] info_version;
    reg  [7:0] info_disk_type;
    reg  [7:0] info_wp;           // INFO byte 2: write-protected (1=WP, 0=writable)
    reg  [7:0] info_bit_timing;
    reg        is_easy_woz;       // 1 = "MiSTer ... easy-WOZ" synthesized buffer from Main_MiSTer

    // WOZ v3 FLUX support
    reg [15:0] info_flux_block;      // Starting block for flux data in TRKS (INFO offset 46-47)
    reg        have_flux;            // FLUX chunk was parsed
    reg        pending_is_flux;      // Track being loaded is flux format
    reg        is_flux_side0;        // Side 0 has flux data (not bitstream)
    reg        is_flux_side1;        // Side 1 has flux data (not bitstream)
    reg [31:0] flux_size_side0;      // Flux data size in bytes for side 0
    reg [31:0] flux_size_side1;      // Flux data size in bytes for side 1

    // Parser is done when we have all required chunks.
    // For INFO v3 with flux_block set, we also need the FLUX chunk.
    wire need_flux = (info_version >= 8'd3) && (info_flux_block != 16'd0);
    wire parser_done = have_info && have_tmap && have_trks && (!need_flux || have_flux);
    localparam [15:0] SCAN_BLOCK_LIMIT = 16'd16000; // safety: stop scanning after ~8MB (FLUX chunk comes after large TRKS in v3 files)
    reg scan_failed;

    // TRKS skip optimization: after parsing TRKS metadata, skip remaining data blocks
    reg [15:0] scan_skip_target;   // Target block to skip to (0 = no skip pending)
    reg        scan_skip_active;   // Skip is in progress
    reg        scan_skip_discard;  // Discard remaining bytes in current block after skip

    // WOZ v1 support (5.25" only): v1 TRKS contains raw track data inline (35 × 6656 bytes),
    // not the v2 metadata table. Gate with !IS_35_INCH so Quartus sweeps v1 logic from 3.5".
    reg        is_woz_v1_r;            // WOZ v1 format latch
    wire       is_woz_v1 = (!IS_35_INCH) && is_woz_v1_r;
    reg [15:0] trks_base_block;        // File block number where TRKS data starts
    reg [8:0]  trks_byte_offset;       // Byte offset within that block
    reg [15:0] v1_bit_count;           // Captured bit count during v1 DMA (from track bytes 6648-6649)
    
    // Current Track Info
    reg [15:0] trk_start_block;
    reg [15:0] trk_block_count;
    reg [31:0] trk_bit_count;
    
    // SD Operation
    reg [15:0] blocks_processed;

    // Track reads ask hps_io for up to 32 blocks (16 KB, its limit) per request.
    // Every request is a round trip through MiSTer Main, which can take a
    // millisecond or more when the HPS is busy; one request per 512-byte block
    // made a 3.5" side (19 blocks) slow enough after a step that copy-protected
    // loaders timed out. Writes and the header scan stay single-block.
    wire [15:0] rd_blocks_left = trk_block_count - blocks_processed;
    wire [5:0]  rd_chunk_m1    = (rd_blocks_left > 16'd32) ? 6'd31 :
                                 (rd_blocks_left == 16'd0) ? 6'd0 : rd_blocks_left[5:0] - 6'd1;
    assign sd_blk_cnt = (state == S_READ_TRACK || state == S_READ_FLUX_CHUNK || state == S_CALC_CRC) ? rd_chunk_m1 : 6'd0;
    // Main may answer with fewer blocks than requested: its IIgs disk layer
    // (support/a2/iigs_disk.cpp iigs_read, used for zipped WOZ and for floppies
    // it converts to WOZ in RAM) always sends exactly one block. Advance by the
    // blocks that actually arrived. rd_last_blk holds the block index of the
    // most recent byte; every request starts at index 0, so it needs no reset.
    reg  [4:0]  rd_last_blk;
    wire [15:0] rd_chunk       = {11'd0, rd_last_blk} + 16'd1;
    // BRAM block index of the byte currently arriving
    wire [6:0]  rd_blk_index   = blocks_processed[6:0] + {2'd0, sd_buff_blk};

    // Mount Edge Detection
    reg prev_mounted;

    // Track active transfers to filter spurious sd_ack falling edges
    // transfer_active is set when sd_ack rises after sd_rd/sd_wr was asserted
    // It's cleared when the transfer completes (sd_ack falls)
    reg transfer_active;

    // Track when we've issued a new request that the C++ hasn't processed yet
    // This prevents attributing an old transfer's sd_ack to our new request
    reg request_issued;

    always @(posedge clk) begin
        old_ack <= sd_ack;

        // Track when a real transfer is in progress
        // Rising edge of sd_ack after we issued a request means OUR transfer started
        // Only accept if request_issued is true (we sent a NEW request)
        if (!old_ack && sd_ack && request_issued) begin
            transfer_active <= 1'b1;
            request_issued <= 1'b0;  // Request has been acknowledged
        end
        // Falling edge of sd_ack means transfer complete - clear for next one
        if (old_ack && !sd_ack) begin
            transfer_active <= 1'b0;
        end

        // Set request_issued when we assert sd_rd/sd_wr while no transfer is active
        // This marks the start of OUR request
        if ((sd_rd || sd_wr) && !sd_ack && !transfer_active && !request_issued) begin
            request_issued <= 1'b1;
        end

	        if (reset) begin
	            state <= S_INIT;
	            ready <= 0;
	            busy <= 0;
	            woz_valid <= 0;
	            prev_mounted <= 0;
	            sd_rd <= 0;
	            sd_wr <= 0;
	            dirty_side0 <= 0;
	            dirty_side1 <= 0;
	            dirty_flush_timer <= 24'd0;
`ifdef DEBUG_VERBOSE
                bit_we_count <= 0;
`endif
            current_track_id_side0 <= 8'hFF;
            current_track_id_side1 <= 8'hFF;
            cached_trks_idx_side0  <= 8'hFF;
            cached_trks_idx_side1  <= 8'hFF;
            pending_trks_idx       <= 8'hFF;
	            pending_track_id <= 8'h00;
	            load_side <= 1'b0;
	            track_load_side <= 1'b0;
            save_side <= 1'b0;
            saving_second_side <= 1'b0;
            save_is_flush <= 1'b0;
            prev_active <= 1'b0;
            trk_start_block_side0 <= 16'd0;
            trk_start_block_side1 <= 16'd0;
            trk_block_count_side0 <= 16'd0;
            trk_block_count_side1 <= 16'd0;
            old_ack <= 1'b0;
            transfer_active <= 1'b0;
            request_issued <= 1'b0;
            loading_second_side <= 1'b0;
            target_physical_track <= 7'h7F;
            last_physical_track <= 7'h7F;
            settle_counter <= 20'd0;
            bit_count_side0 <= 32'd0;
            bit_count_side1 <= 32'd0;
            flux_total_ticks_side0 <= 32'd0;
            flux_total_ticks_side1 <= 32'd0;
            pending_flux_total_ticks <= 32'd0;
            track_load_complete <= 1'b0;
	            // bit_count is now a wire (combinational mux), no reset needed
	            sd_buff_din_reg <= 8'h00;
	            save_meta_addr_d1 <= 11'd0;
	            crc_reg <= 32'hFFFF_FFFF;
	            crc_final <= 32'd0;
	            trks_used_bitmap <= 160'd0;
	            free_trks_idx <= 8'hFF;
	            has_free_trks <= 1'b0;
	            free_scan_grp <= 4'd0;
	            free_scan_cand <= 8'hFF;
	            free_scan_found <= 1'b0;
	            next_free_block <= 16'd3;
	            trks_chunk_size <= 32'd0;
	            seen_trks_hdr <= 1'b0;
	            have_chunk_after_trks <= 1'b0;
	            std_header_layout <= 1'b1;
	            info_largest_trk <= 16'd0;
	            latched_img_size <= 32'd0;
	            scan_trk_start <= 16'd0;
	            scan_trk_blks_lo <= 8'd0;
	            meta_dirty <= 1'b0;
	            flux_meta_dirty <= 1'b0;
	            flux_chunk_lba <= 16'd0;
	            flux_map_off <= 9'd0;
	            flux_page_valid <= 1'b0;
	            upd_clear_flux <= 1'b0;
	            crc_dirty <= 1'b0;
	            woz1_new_side0 <= 1'b0;
	            woz1_prep_step <= 2'd0;
	            zero_fill_cnt <= 14'd0;
	            meta_upd_step <= 5'd0;
	            upd_track_id <= 8'd0;
	            upd_trks_idx <= 8'd0;
	            upd_start_blk <= 16'd0;
	            upd_blks <= 16'd0;
	            upd_bits <= 32'd0;
	            have_info <= 1'b0;
	            have_tmap <= 1'b0;
	            have_trks <= 1'b0;
	            scan_blocks <= 16'd0;
	            scan_skip_target <= 16'd0;
	            scan_skip_active <= 1'b0;
	            scan_skip_discard <= 1'b0;
	            hdr_pos <= 4'd0;
	            chunk_hdr_pos <= 3'd0;
	            chunk_id <= 32'd0;
	            chunk_size_acc <= 32'd0;
	            chunk_left <= 32'd0;
	            chunk_index <= 32'd0;
	            info_version <= 8'd0;
	            info_disk_type <= 8'd0;
	            info_wp <= 8'd0;
	            info_bit_timing <= 8'd0;
	            is_easy_woz <= 1'b0;
	            s0_wr_open <= 1'b0; s1_wr_open <= 1'b0;
	            wipe0_active <= 1'b0; wipe1_active <= 1'b0;
	            info_flux_block <= 16'd0;
	            have_flux <= 1'b0;
	            pending_is_flux <= 1'b0;
	            is_flux_side0 <= 1'b0;
	            is_flux_side1 <= 1'b0;
                flux_size_side0 <= 32'd0;
                flux_size_side1 <= 32'd0;
                scan_failed <= 1'b0;
                is_woz_v1_r <= 1'b0;
                trks_base_block <= 16'd0;
                trks_byte_offset <= 9'd0;
                v1_bit_count <= 16'd0;
                latched_readonly <= 1'b0;
                flux_h0_chunk_s0 <= 4'd0; flux_h1_chunk_s0 <= 4'd1;
                flux_h0_chunk_s1 <= 4'd0; flux_h1_chunk_s1 <= 4'd1;
                chunk_target_half <= 1'b0;
                chunk_target_id <= 4'd0;
	        end else begin

            // Default signals
            meta_we <= 0;
            track_load_we <= 0;
            track_load_complete <= 1'b0;  // Default low, pulse high when track load finishes
            // SD requests are level-based in the MiSTer-style block device interface.
            // Assert a request only while we are waiting for `sd_ack` to go high, then
            // deassert during the transfer to avoid re-triggering when the transfer ends.
            sd_rd <= 1'b0;
            sd_wr <= 1'b0;
            save_meta_addr_d1 <= {blocks_processed[1:0], sd_buff_addr};
            if (saving_active || saving_meta_active) begin
                if (sd_ack) begin
                    sd_buff_din_reg <= save_din;
                    // Keep WOZ1 LBA 0 bytes 256..511 mirrored in meta_ram so subsequent
                    // S_SAVE_META / S_WRITE_CRC writes to LBA 0 preserve Track 0 data!
                    if (saving_active && is_woz_v1 && (sd_lba == 32'd0) && (sd_buff_addr >= 9'd256)) begin
                        meta_addr <= {2'b00, sd_buff_addr};
                        meta_din  <= save_trk_din;
                        meta_we   <= 1'b1;
                    end
                end
            end else begin
                sd_buff_din_reg <= 8'h00;
            end

            // bit_count is now combinational (assigned above), no registered assignment needed

            // Debug: show bit_count selection when track_id changes
            if (IS_35_INCH && track_id != last_debug_track_id) begin
                $display("WOZ_BIT_COUNT: track_id=%0d track_id[0]=%0d -> selecting %s (side0=%0d side1=%0d)",
                         track_id, track_id[0],
                         track_id[0] ? "side1" : "side0",
                         bit_count_side0, bit_count_side1);
                last_debug_track_id <= track_id;
            end

            // Default: ready when the selected side is cached for the current track_id.
            // Keep ready asserted during S_READ_FLUX_CHUNK so background 8KB ping-pong
            // prefetch does not interrupt active FLUX playback!
            if (IS_35_INCH) begin
                ready <= woz_valid && track_id_in_map && (state == S_IDLE || state == S_READ_FLUX_CHUNK) &&
                         ((track_id[0] ? current_track_id_side1 : current_track_id_side0) == track_id);
            end else begin
                ready <= woz_valid && track_id_in_map && (state == S_IDLE || state == S_READ_FLUX_CHUNK) && (current_track_id_side0 == track_id);
            end
            
            // Background 10-clock (16-bit/clk) free-TRKS index scanner (finishes well inside 17-clk meta_upd_step)
            if (state == S_SCAN_WOZ || state == S_DETECT || state == S_INIT) begin
                free_trks_idx   <= 8'hFF;
                has_free_trks   <= 1'b0;
                free_scan_grp   <= 4'd0;
                free_scan_cand  <= 8'hFF;
                free_scan_found <= 1'b0;
            end else if (free_scan_grp == 4'd9) begin
                free_trks_idx   <= free_scan_found ? free_scan_cand : (free_grp_has0 ? {4'd9, free_grp_off} : 8'hFF);
                has_free_trks   <= free_scan_found | free_grp_has0;
                free_scan_grp   <= 4'd0;
                free_scan_cand  <= 8'hFF;
                free_scan_found <= 1'b0;
            end else begin
                if (!free_scan_found && free_grp_has0) begin
                    free_scan_cand  <= {free_scan_grp, free_grp_off};
                    free_scan_found <= 1'b1;
                end
                free_scan_grp <= free_scan_grp + 4'd1;
            end

	            // Mount detection
	            if (img_mounted && !prev_mounted) begin
	                state <= S_DETECT;
	                latched_readonly <= img_readonly;
	                latched_img_size <= img_size[31:0];
	                ready <= 0;
	                busy <= 1;
	                woz_valid <= 0;
	                dirty_side0 <= 0;
	                dirty_side1 <= 0;
	                dirty_flush_timer <= 24'd0;
	                meta_dirty <= 1'b0;
	                flux_meta_dirty <= 1'b0;
	                flux_chunk_lba <= 16'd0;
	                flux_map_off <= 9'd0;
	                flux_page_valid <= 1'b0;
	                upd_clear_flux <= 1'b0;
	                crc_dirty <= 1'b0;
	                woz1_new_side0 <= 1'b0;
	                woz1_prep_step <= 2'd0;
	                meta_upd_step <= 5'd0;
	                trks_used_bitmap <= 160'd0;
	                free_trks_idx <= 8'hFF;
	                has_free_trks <= 1'b0;
	                free_scan_grp <= 4'd0;
	                free_scan_cand <= 8'hFF;
	                free_scan_found <= 1'b0;
	                next_free_block <= 16'd3;
	                trks_chunk_size <= 32'd0;
	                seen_trks_hdr <= 1'b0;
	                have_chunk_after_trks <= 1'b0;
	                std_header_layout <= 1'b1;
	                info_largest_trk <= 16'd0;
	                current_track_id_side0 <= 8'hFF;
	                current_track_id_side1 <= 8'hFF;
	                cached_trks_idx_side0  <= 8'hFF;
	                cached_trks_idx_side1  <= 8'hFF;
	                pending_trks_idx       <= 8'hFF;
                bit_count_side0 <= 32'd0;
                bit_count_side1 <= 32'd0;
                flux_total_ticks_side0 <= 32'd0;
                flux_total_ticks_side1 <= 32'd0;
                pending_flux_total_ticks <= 32'd0;
	                // We will load the requested track after parsing metadata.
	                pending_track_id <= track_id;
	                load_side <= track_id[0];
	                loading_second_side <= 1'b0;
	                target_physical_track <= track_id[7:1];
	                track_load_side <= 1'b0;
	                have_info <= 1'b0;
	                have_tmap <= 1'b0;
	                have_trks <= 1'b0;
	                scan_blocks <= 16'd0;
	                scan_skip_target <= 16'd0;
	                scan_skip_active <= 1'b0;
	                hdr_pos <= 4'd0;
	                chunk_hdr_pos <= 3'd0;
	                chunk_id <= 32'd0;
	                chunk_size_acc <= 32'd0;
	                chunk_left <= 32'd0;
	                chunk_index <= 32'd0;
	                info_version <= 8'd0;
	                info_disk_type <= 8'd0;
	                info_wp <= 8'd0;
	                info_bit_timing <= 8'd0;
	                is_easy_woz <= 1'b0;
	                info_flux_block <= 16'd0;
	                have_flux <= 1'b0;
	                pending_is_flux <= 1'b0;
	                is_flux_side0 <= 1'b0;
	                is_flux_side1 <= 1'b0;
	                flux_size_side0 <= 32'd0;
	                flux_size_side1 <= 32'd0;
	                scan_failed <= 1'b0;
	                is_woz_v1_r <= 1'b0;
	                trks_base_block <= 16'd0;
	                trks_byte_offset <= 9'd0;
	                v1_bit_count <= 16'd0;
	            end
	            // Unmount: drop validity immediately.
	            if (!img_mounted && prev_mounted) begin
	                woz_valid <= 1'b0;
	                latched_readonly <= 1'b0;
	                ready <= 1'b0;
	                busy <= 1'b0;
	                dirty_side0 <= 1'b0;
	                dirty_side1 <= 1'b0;
	                dirty_flush_timer <= 24'd0;
	                meta_dirty <= 1'b0;
	                flux_meta_dirty <= 1'b0;
	                flux_page_valid <= 1'b0;
	                upd_clear_flux <= 1'b0;
	                crc_dirty <= 1'b0;
	                woz1_new_side0 <= 1'b0;
	                meta_upd_step <= 5'd0;
	                current_track_id_side0 <= 8'hFF;
	                current_track_id_side1 <= 8'hFF;
	                cached_trks_idx_side0  <= 8'hFF;
	                cached_trks_idx_side1  <= 8'hFF;
	                pending_trks_idx       <= 8'hFF;
                bit_count_side0 <= 32'd0;
                bit_count_side1 <= 32'd0;
                flux_total_ticks_side0 <= 32'd0;
                flux_total_ticks_side1 <= 32'd0;
                pending_flux_total_ticks <= 32'd0;
                track_load_side <= 1'b0;
	                have_info <= 1'b0;
	                have_tmap <= 1'b0;
	                have_trks <= 1'b0;
	                have_flux <= 1'b0;
	                is_flux_side0 <= 1'b0;
	                is_flux_side1 <= 1'b0;
	                flux_size_side0 <= 32'd0;
	                flux_size_side1 <= 32'd0;
	                state <= S_INIT;
	                scan_failed <= 1'b0;
	                s0_wr_open <= 1'b0; s1_wr_open <= 1'b0;
	                wipe0_active <= 1'b0; wipe1_active <= 1'b0;
	            end
	            prev_mounted <= img_mounted;
            
            // Global dirty-flush countdown (tracked across all states so writes arriving
            // while loading the opposite 3.5" side still arm the 500ms flush timer).
            if (mapped_bit_we)
                dirty_flush_timer <= DIRTY_FLUSH_DELAY;
            else if (dirty_flush_timer != 24'd0)
                dirty_flush_timer <= dirty_flush_timer - 24'd1;

            if (IS_35_INCH) begin : blk_ez_wipe
                reg [13:0] max_b0, next_b0, next_w0;
                reg [13:0] max_b1, next_b1, next_w1;
                max_b0  = (bit_count_side0 > 32'd0) ? 14'((bit_count_side0 - 32'd1) >> 3) : 14'd0;
                next_b0 = (s0_last_addr >= max_b0)  ? 14'd0 : (s0_last_addr + 14'd1);
                next_w0 = (wipe0_addr >= wipe0_max) ? 14'd0 : (wipe0_addr + 14'd1);
                max_b1  = (bit_count_side1 > 32'd0) ? 14'((bit_count_side1 - 32'd1) >> 3) : 14'd0;
                next_b1 = (s1_last_addr >= max_b1)  ? 14'd0 : (s1_last_addr + 14'd1);
                next_w1 = (wipe1_addr >= wipe1_max) ? 14'd0 : (wipe1_addr + 14'd1);

                if (track_load_we && (track_load_side == 1'b0)) begin
                    s0_wr_open   <= 1'b0;
                    wipe0_active <= 1'b0;
                end else if (mapped_bit_we && (track_id[0] == 1'b0)) begin
                    wipe0_active <= 1'b0;
                    s0_idle_cnt  <= 12'd0;
                    if (!s0_wr_open) begin
                        s0_wr_open       <= 1'b1;
                        s0_start_addr    <= bit_wr_addr[13:0];
                        s0_last_addr     <= bit_wr_addr[13:0];
                        s0_bytes_touched <= 14'd1;
                    end else if (bit_wr_addr[13:0] != s0_last_addr) begin
                        s0_last_addr <= bit_wr_addr[13:0];
                        if (s0_bytes_touched != 14'h3FFF)
                            s0_bytes_touched <= s0_bytes_touched + 14'd1;
                    end
                end else begin
                    if (s0_wr_open) begin
                        if ((s0_idle_cnt >= 12'd2048) || !active || flush_req ||
                            (track_id[7:1] != current_track_id_side0[7:1])) begin
                            s0_wr_open <= 1'b0;
                            if (easy_woz_disk && !is_flux_side0 && (bit_count_side0 > 32'd64) &&
                                (s0_bytes_touched >= EASY_FMT_MIN_BYTES) &&
                                (s0_bytes_touched <= max_b0) && (next_b0 != s0_start_addr)) begin
                                wipe0_active <= 1'b1;
                                wipe0_addr   <= next_b0;
                                wipe0_stop   <= s0_start_addr;
                                wipe0_max    <= max_b0;
                                wipe0_guard  <= max_b0;
                            end
                        end else begin
                            s0_idle_cnt <= s0_idle_cnt + 12'd1;
                        end
                    end
                    if (wipe0_run) begin
                        if ((next_w0 == wipe0_stop) || (wipe0_guard == 14'd0))
                            wipe0_active <= 1'b0;
                        else begin
                            wipe0_addr  <= next_w0;
                            wipe0_guard <= wipe0_guard - 14'd1;
                        end
                    end
                end

                if (track_load_we && (track_load_side == 1'b1)) begin
                    s1_wr_open   <= 1'b0;
                    wipe1_active <= 1'b0;
                end else if (mapped_bit_we && (track_id[0] == 1'b1)) begin
                    wipe1_active <= 1'b0;
                    s1_idle_cnt  <= 12'd0;
                    if (!s1_wr_open) begin
                        s1_wr_open       <= 1'b1;
                        s1_start_addr    <= bit_wr_addr[13:0];
                        s1_last_addr     <= bit_wr_addr[13:0];
                        s1_bytes_touched <= 14'd1;
                    end else if (bit_wr_addr[13:0] != s1_last_addr) begin
                        s1_last_addr <= bit_wr_addr[13:0];
                        if (s1_bytes_touched != 14'h3FFF)
                            s1_bytes_touched <= s1_bytes_touched + 14'd1;
                    end
                end else begin
                    if (s1_wr_open) begin
                        if ((s1_idle_cnt >= 12'd2048) || !active || flush_req ||
                            (track_id[7:1] != current_track_id_side1[7:1])) begin
                            s1_wr_open <= 1'b0;
                            if (easy_woz_disk && !is_flux_side1 && (bit_count_side1 > 32'd64) &&
                                (s1_bytes_touched >= EASY_FMT_MIN_BYTES) &&
                                (s1_bytes_touched <= max_b1) && (next_b1 != s1_start_addr)) begin
                                wipe1_active <= 1'b1;
                                wipe1_addr   <= next_b1;
                                wipe1_stop   <= s1_start_addr;
                                wipe1_max    <= max_b1;
                                wipe1_guard  <= max_b1;
                            end
                        end else begin
                            s1_idle_cnt <= s1_idle_cnt + 12'd1;
                        end
                    end
                    if (wipe1_run) begin
                        if ((next_w1 == wipe1_stop) || (wipe1_guard == 14'd0))
                            wipe1_active <= 1'b0;
                        else begin
                            wipe1_addr  <= next_w1;
                            wipe1_guard <= wipe1_guard - 14'd1;
                        end
                    end
                end
            end

            // Background 19-clock micro-sequencer committing newly formatted TMAP/TRKS into meta_ram
            if ((meta_upd_step != 5'd0) && (state != S_SCAN_WOZ) && !saving_meta_active && (state != S_CALC_CRC)) begin
                case (meta_upd_step)
                    5'd1: begin
                        meta_addr <= META_TMAP_BASE + {3'b000, upd_track_id};
                        meta_din  <= upd_trks_idx;
                        meta_we   <= 1'b1;
                        meta_read_addr <= META_TMAP_BASE + {3'b000, upd_track_id} + 11'd1;
                        meta_upd_step  <= 5'd2;
                    end
                    5'd2: meta_upd_step <= 5'd3;
                    5'd3: begin
                        if ((!IS_35_INCH) && (upd_track_id[1:0] == 2'b00) && (upd_track_id < 8'd159) && (meta_read_data == 8'hFF)) begin
                            meta_addr <= META_TMAP_BASE + {3'b000, upd_track_id} + 11'd1;
                            meta_din  <= upd_trks_idx;
                            meta_we   <= 1'b1;
                        end
                        meta_read_addr <= (upd_track_id > 8'd0) ? (META_TMAP_BASE + {3'b000, upd_track_id} - 11'd1) : META_TMAP_BASE;
                        meta_upd_step  <= 5'd4;
                    end
                    5'd4: meta_upd_step <= 5'd5;
                    5'd5: begin
                        if ((!IS_35_INCH) && (upd_track_id[1:0] == 2'b00) && (upd_track_id > 8'd0) && (meta_read_data == 8'hFF)) begin
                            meta_addr <= META_TMAP_BASE + {3'b000, upd_track_id} - 11'd1;
                            meta_din  <= upd_trks_idx;
                            meta_we   <= 1'b1;
                        end
                        meta_upd_step <= is_woz_v1 ? 5'd14 : 5'd6;
                    end
                    5'd6:  begin meta_addr <= META_TRKS_BASE + {upd_trks_idx, 3'd0}; meta_din <= upd_start_blk[7:0];  meta_we <= 1'b1; meta_upd_step <= 5'd7;  end
                    5'd7:  begin meta_addr <= META_TRKS_BASE + {upd_trks_idx, 3'd1}; meta_din <= upd_start_blk[15:8]; meta_we <= 1'b1; meta_upd_step <= 5'd8;  end
                    5'd8:  begin meta_addr <= META_TRKS_BASE + {upd_trks_idx, 3'd2}; meta_din <= upd_blks[7:0];       meta_we <= 1'b1; meta_upd_step <= 5'd9;  end
                    5'd9:  begin meta_addr <= META_TRKS_BASE + {upd_trks_idx, 3'd3}; meta_din <= upd_blks[15:8];      meta_we <= 1'b1; meta_upd_step <= 5'd10; end
                    5'd10: begin meta_addr <= META_TRKS_BASE + {upd_trks_idx, 3'd4}; meta_din <= upd_bits[7:0];       meta_we <= 1'b1; meta_upd_step <= 5'd11; end
                    5'd11: begin meta_addr <= META_TRKS_BASE + {upd_trks_idx, 3'd5}; meta_din <= upd_bits[15:8];      meta_we <= 1'b1; meta_upd_step <= 5'd12; end
                    5'd12: begin meta_addr <= META_TRKS_BASE + {upd_trks_idx, 3'd6}; meta_din <= upd_bits[23:16];     meta_we <= 1'b1; meta_upd_step <= 5'd13; end
                    5'd13: begin meta_addr <= META_TRKS_BASE + {upd_trks_idx, 3'd7}; meta_din <= upd_bits[31:24];     meta_we <= 1'b1; meta_upd_step <= 5'd14; end
                    5'd14: begin meta_addr <= 11'd252; meta_din <= trks_chunk_size[7:0];   meta_we <= 1'b1; meta_upd_step <= 5'd15; end
                    5'd15: begin meta_addr <= 11'd253; meta_din <= trks_chunk_size[15:8];  meta_we <= 1'b1; meta_upd_step <= 5'd16; end
                    5'd16: begin meta_addr <= 11'd254; meta_din <= trks_chunk_size[23:16]; meta_we <= 1'b1; meta_upd_step <= 5'd17; end
                    5'd17: begin
                        meta_addr <= 11'd255;
                        meta_din  <= trks_chunk_size[31:24];
                        meta_we   <= 1'b1;
                        meta_upd_step <= is_woz_v1 ? 5'd0 : 5'd18;
                    end
                    5'd18: begin meta_addr <= 11'd64; meta_din <= info_largest_trk[7:0];  meta_we <= 1'b1; meta_upd_step <= 5'd19; end
                    5'd19: begin
                        meta_addr <= 11'd65;
                        meta_din  <= info_largest_trk[15:8];
                        meta_we   <= 1'b1;
                        meta_upd_step <= upd_clear_flux ? 5'd20 : 5'd0;
                    end
                    5'd20: begin
                        meta_addr <= META_FLUX_BASE + {2'b00, flux_map_off} + {3'b000, upd_track_id};
                        meta_din  <= 8'hFF;
                        meta_we   <= 1'b1;
                        meta_read_addr <= META_FLUX_BASE + {2'b00, flux_map_off} + {3'b000, upd_track_id} + 11'd1;
                        meta_upd_step  <= 5'd21;
                    end
                    5'd21: meta_upd_step <= 5'd22;
                    5'd22: begin
                        if ((!IS_35_INCH) && (upd_track_id[1:0] == 2'b00) && (upd_track_id < 8'd159) && (meta_read_data == upd_trks_idx)) begin
                            meta_addr <= META_FLUX_BASE + {2'b00, flux_map_off} + {3'b000, upd_track_id} + 11'd1;
                            meta_din  <= 8'hFF;
                            meta_we   <= 1'b1;
                        end
                        meta_read_addr <= (upd_track_id > 8'd0)
                                        ? (META_FLUX_BASE + {2'b00, flux_map_off} + {3'b000, upd_track_id} - 11'd1)
                                        : (META_FLUX_BASE + {2'b00, flux_map_off});
                        meta_upd_step  <= 5'd23;
                    end
                    5'd23: meta_upd_step <= 5'd24;
                    5'd24: begin
                        if ((!IS_35_INCH) && (upd_track_id[1:0] == 2'b00) && (upd_track_id > 8'd0) && (meta_read_data == upd_trks_idx)) begin
                            meta_addr <= META_FLUX_BASE + {2'b00, flux_map_off} + {3'b000, upd_track_id} - 11'd1;
                            meta_din  <= 8'hFF;
                            meta_we   <= 1'b1;
                        end
                        upd_clear_flux <= 1'b0;
                        meta_upd_step  <= 5'd0;
                    end
                    default: meta_upd_step <= 5'd0;
                endcase
            end

            // Set per-side dirty flag on bit writes, dynamically allocating a new TRKS entry
            // and TMAP mapping when formatting an unmapped (TMAP==FF) track or promoting a FLUX track to BITS!
            if (mapped_bit_we) begin
                if (IS_35_INCH && track_id[0]) begin
                    if (is_flux_side1) begin
                        if ((meta_upd_step == 5'd0) && (current_track_id_side1 == track_id) && flux_can_promote_w) begin
                            is_flux_side1   <= 1'b0;
                            flux_size_side1 <= 32'd0;
                            if (trk_block_count_side1 >= alloc_zone_blks) begin
                                trk_block_count_side1 <= alloc_zone_blks;
                                bit_count_side1       <= alloc_zone_bits;
                                upd_trks_idx          <= cached_trks_idx_side1;
                                upd_start_blk         <= trk_start_block_side1;
                            end else begin
                                trks_used_bitmap[free_trks_idx] <= 1'b1;
                                has_free_trks   <= 1'b0;
                                free_scan_grp   <= 4'd0;
                                free_scan_cand  <= 8'hFF;
                                free_scan_found <= 1'b0;
                                cached_trks_idx_side1 <= free_trks_idx;
                                trk_start_block_side1 <= next_free_block;
                                trk_block_count_side1 <= alloc_zone_blks;
                                bit_count_side1       <= alloc_zone_bits;
                                next_free_block       <= next_free_block + alloc_zone_blks;
                                if (!have_chunk_after_trks &&
                                    ((32'd1280 + ({16'd0, (next_free_block + alloc_zone_blks) - 16'd3} << 9)) > trks_chunk_size))
                                    trks_chunk_size <= 32'd1280 + ({16'd0, (next_free_block + alloc_zone_blks) - 16'd3} << 9);
                                upd_trks_idx          <= free_trks_idx;
                                upd_start_blk         <= next_free_block;
                            end
                            if (alloc_zone_blks > info_largest_trk)
                                info_largest_trk <= alloc_zone_blks;
                            upd_track_id    <= track_id;
                            upd_blks        <= alloc_zone_blks;
                            upd_bits        <= alloc_zone_bits;
                            upd_clear_flux  <= 1'b1;
                            flux_meta_dirty <= 1'b1;
                            meta_upd_step   <= 5'd1;
                            meta_dirty      <= 1'b1;
                            dirty_side1     <= 1'b1;
                        end
                    end else if (trk_block_count_side1 != 16'd0) begin
                        dirty_side1 <= 1'b1;
                    end else if (!is_woz_v1 && std_header_layout && (meta_upd_step == 5'd0) &&
                                 has_free_trks && (current_track_id_side1 == track_id) &&
                                 ({16'd0, next_free_block} + {16'd0, alloc_zone_blks} <= {16'd0, woz2_alloc_blk_lim})) begin
                        trks_used_bitmap[free_trks_idx] <= 1'b1;
                        has_free_trks   <= 1'b0;
                        free_scan_grp   <= 4'd0;
                        free_scan_cand  <= 8'hFF;
                        free_scan_found <= 1'b0;
                        cached_trks_idx_side1 <= free_trks_idx;
                        trk_start_block_side1 <= next_free_block;
                        trk_block_count_side1 <= alloc_zone_blks;
                        bit_count_side1       <= alloc_zone_bits;
                        next_free_block       <= next_free_block + alloc_zone_blks;
                        if (!have_chunk_after_trks &&
                            ((32'd1280 + ({16'd0, (next_free_block + alloc_zone_blks) - 16'd3} << 9)) > trks_chunk_size)) begin
                            trks_chunk_size <= 32'd1280 + ({16'd0, (next_free_block + alloc_zone_blks) - 16'd3} << 9);
                        end
                        if (alloc_zone_blks > info_largest_trk)
                            info_largest_trk <= alloc_zone_blks;
                        upd_track_id   <= track_id;
                        upd_trks_idx   <= free_trks_idx;
                        upd_start_blk  <= next_free_block;
                        upd_blks       <= alloc_zone_blks;
                        upd_bits       <= alloc_zone_bits;
                        upd_clear_flux <= 1'b0;
                        meta_upd_step  <= 5'd1;
                        meta_dirty     <= 1'b1;
                        dirty_side1    <= 1'b1;
                    end
                end else begin
                    if (is_flux_side0) begin
                        if ((meta_upd_step == 5'd0) && (current_track_id_side0 == track_id) && flux_can_promote_w) begin
                            is_flux_side0   <= 1'b0;
                            flux_size_side0 <= 32'd0;
                            if (trk_block_count_side0 >= alloc_zone_blks) begin
                                trk_block_count_side0 <= alloc_zone_blks;
                                bit_count_side0       <= alloc_zone_bits;
                                upd_trks_idx          <= cached_trks_idx_side0;
                                upd_start_blk         <= trk_start_block_side0;
                            end else begin
                                trks_used_bitmap[free_trks_idx] <= 1'b1;
                                has_free_trks   <= 1'b0;
                                free_scan_grp   <= 4'd0;
                                free_scan_cand  <= 8'hFF;
                                free_scan_found <= 1'b0;
                                cached_trks_idx_side0 <= free_trks_idx;
                                trk_start_block_side0 <= next_free_block;
                                trk_block_count_side0 <= alloc_zone_blks;
                                bit_count_side0       <= alloc_zone_bits;
                                next_free_block       <= next_free_block + alloc_zone_blks;
                                if (!have_chunk_after_trks &&
                                    ((32'd1280 + ({16'd0, (next_free_block + alloc_zone_blks) - 16'd3} << 9)) > trks_chunk_size))
                                    trks_chunk_size <= 32'd1280 + ({16'd0, (next_free_block + alloc_zone_blks) - 16'd3} << 9);
                                upd_trks_idx          <= free_trks_idx;
                                upd_start_blk         <= next_free_block;
                            end
                            if (alloc_zone_blks > info_largest_trk)
                                info_largest_trk <= alloc_zone_blks;
                            upd_track_id    <= track_id;
                            upd_blks        <= alloc_zone_blks;
                            upd_bits        <= alloc_zone_bits;
                            upd_clear_flux  <= 1'b1;
                            flux_meta_dirty <= 1'b1;
                            meta_upd_step   <= 5'd1;
                            meta_dirty      <= 1'b1;
                            dirty_side0     <= 1'b1;
                        end
                    end else if (trk_block_count_side0 != 16'd0) begin
                        dirty_side0 <= 1'b1;
                    end else if (std_header_layout && (meta_upd_step == 5'd0) &&
                                 has_free_trks && (current_track_id_side0 == track_id)) begin
                        if (is_woz_v1) begin
                            if ((32'd256 + free_woz1_end_off) <= woz1_alloc_byte_lim) begin
                                reg [15:0] v1_alloc_blk;
                                v1_alloc_blk = trks_base_block
                                             + ({8'd0, free_trks_idx} << 3)
                                             + ({8'd0, free_trks_idx} << 2)
                                             + {8'd0, free_trks_idx};
                                trks_used_bitmap[free_trks_idx] <= 1'b1;
                                has_free_trks   <= 1'b0;
                                free_scan_grp   <= 4'd0;
                                free_scan_cand  <= 8'hFF;
                                free_scan_found <= 1'b0;
                                cached_trks_idx_side0 <= free_trks_idx;
                                trk_start_block_side0 <= v1_alloc_blk;
                                trk_block_count_side0 <= alloc_zone_blks;
                                bit_count_side0       <= 32'd51200;
                                if (!have_chunk_after_trks &&
                                    (free_woz1_end_off > trks_chunk_size)) begin
                                    trks_chunk_size <= free_woz1_end_off;
                                end
                                upd_track_id   <= track_id;
                                upd_trks_idx   <= free_trks_idx;
                                upd_start_blk  <= v1_alloc_blk;
                                upd_blks       <= alloc_zone_blks;
                                upd_bits       <= 32'd51200;
                                upd_clear_flux <= 1'b0;
                                meta_upd_step  <= 5'd1;
                                meta_dirty     <= 1'b1;
                                woz1_new_side0 <= 1'b1;
                                dirty_side0    <= 1'b1;
                            end
                        end else if ({16'd0, next_free_block} + {16'd0, alloc_zone_blks} <= {16'd0, woz2_alloc_blk_lim}) begin
                            trks_used_bitmap[free_trks_idx] <= 1'b1;
                            has_free_trks   <= 1'b0;
                            free_scan_grp   <= 4'd0;
                            free_scan_cand  <= 8'hFF;
                            free_scan_found <= 1'b0;
                            cached_trks_idx_side0 <= free_trks_idx;
                            trk_start_block_side0 <= next_free_block;
                            trk_block_count_side0 <= alloc_zone_blks;
                            bit_count_side0       <= alloc_zone_bits;
                            next_free_block       <= next_free_block + alloc_zone_blks;
                            if (!have_chunk_after_trks &&
                                ((32'd1280 + ({16'd0, (next_free_block + alloc_zone_blks) - 16'd3} << 9)) > trks_chunk_size)) begin
                                trks_chunk_size <= 32'd1280 + ({16'd0, (next_free_block + alloc_zone_blks) - 16'd3} << 9);
                            end
                            if (alloc_zone_blks > info_largest_trk)
                                info_largest_trk <= alloc_zone_blks;
                            upd_track_id   <= track_id;
                            upd_trks_idx   <= free_trks_idx;
                            upd_start_blk  <= next_free_block;
                            upd_blks       <= alloc_zone_blks;
                            upd_bits       <= alloc_zone_bits;
                            upd_clear_flux <= 1'b0;
                            meta_upd_step  <= 5'd1;
                            meta_dirty     <= 1'b1;
                            dirty_side0    <= 1'b1;
                        end
                    end
                end
`ifdef DEBUG_VERBOSE
                // Log dirty transitions (always) and first/periodic writes
                if (!dirty_side0 && !(IS_35_INCH && track_id[0]))
                    $display("WOZ_DIRTY_SET[%0d]: side0 now dirty, bit_we_count=%0d track_id=%0d state=%0d bram_b=%04X",
                             IS_35_INCH, bit_we_count, track_id, state, bram_addr_b);
                if (!dirty_side1 && IS_35_INCH && track_id[0])
                    $display("WOZ_DIRTY_SET[%0d]: side1 now dirty, bit_we_count=%0d track_id=%0d state=%0d bram_b=%04X",
                             IS_35_INCH, bit_we_count, track_id, state, bram_addr_b);
                if (bit_we_count < 32'd200 || (bit_we_count & 32'hFFFF) == 0)
                    $display("WOZ_WRITE[%0d]: bit_we #%0d rd_addr=%0d wr_addr=%0d bram_b=%04X data_in=%02X track_id=%0d side=%0d state=%0d dirty_s0=%0d dirty_s1=%0d",
                             IS_35_INCH, bit_we_count, bit_addr, bit_wr_addr, bram_addr_b, bit_data_in, track_id, track_id[0], state, dirty_side0, dirty_side1);
                bit_we_count <= bit_we_count + 1'd1;
`endif
            end
            
            // State Machine
            case (state)
	                S_INIT: begin
	                    busy <= 0;
	                    ready <= 0;
	                    if (img_mounted && !scan_failed) begin
	                        state <= S_DETECT;
	                        $display("WOZ_CTRL: Mount detected, starting WOZ scan");
	                    end
	                end
	                
	                S_DETECT: begin
	                    // Prepare to scan WOZ header/chunks from start of file.
	                    state <= S_SCAN_WOZ;
	                    sd_lba <= 32'd0;
	                    scan_blocks <= 16'd0;
	                    scan_skip_target <= 16'd0;
	                    scan_skip_active <= 1'b0;
	                    scan_skip_discard <= 1'b0;
	                    if (!sd_ack) sd_rd <= 1'b1;
	                end

	                S_SCAN_WOZ: begin
	                    // Assert sd_rd while waiting for ack, but NOT when completing a transfer
	                    // (completing happens when sd_ack just fell, sd_ack is 0 but we shouldn't
	                    // trigger another read immediately)
	                    if (!sd_ack && !(old_ack && transfer_active)) begin
	                        sd_rd <= 1'b1;
	                    end

	                    // SKIP HANDLING: When scan_skip_active, jump directly to target block
	                    // This avoids reading 2000+ unnecessary blocks.
	                    // Set sd_lba one less than target since block completion will increment it.
	                    if (scan_skip_active) begin
	                        // Seek directly to target block (subtract 1 because block completion will +1)
	                        sd_lba <= {16'b0, scan_skip_target} - 32'd1;
	                        scan_blocks <= scan_skip_target - 16'd1;
	                        scan_skip_active <= 1'b0;
	                        scan_skip_discard <= 1'b1;  // Discard remaining bytes in current block
	                        // Reset chunk state to parse new chunk header at target position
	                        chunk_id <= 32'd0;
	                        chunk_hdr_pos <= 3'd0;
	                        chunk_size_acc <= 32'd0;
	                        chunk_left <= 32'd0;
	                        chunk_index <= 32'd0;
	                        $display("WOZ_SCAN: Skip - setting sd_lba to %0d (target %0d), discarding rest of current block",
	                                 scan_skip_target - 16'd1, scan_skip_target);
	                    end
	                    // Only count block completion if we had an active transfer (normal parsing)
	                    else if (!scan_skip_active && old_ack && !sd_ack && transfer_active) begin
	                        scan_blocks <= scan_blocks + 1'd1;
	                        scan_skip_discard <= 1'b0;  // Clear discard flag - new block starts fresh
	                        if (parser_done) begin
	                            woz_valid <= 1'b1;
	                            busy <= 0;
	                            state <= S_IDLE;
	                            $display("WOZ_CTRL: Parsed INFO/TMAP/TRKS%s (ver=%0d type=%0d timing=%0d flux_block=%0d), entering IDLE",
	                                     have_flux ? "/FLUX" : "     ", info_version, info_disk_type, info_bit_timing, info_flux_block);
	                            if ((IS_35_INCH && info_disk_type == 8'd1) || (!IS_35_INCH && info_disk_type == 8'd2))
	                                $display("WOZ_CTRL: WARNING: disk type mismatch! IS_35_INCH=%0d but WOZ disk_type=%0d (1=5.25\", 2=3.5\")",
	                                         IS_35_INCH, info_disk_type);
	                            pending_track_id <= track_id;
	                            load_side <= track_id[0];
	                        end else if (scan_blocks >= SCAN_BLOCK_LIMIT) begin
	                            woz_valid <= 1'b0;
	                            busy <= 0;
	                            state <= S_INIT;
	                            scan_failed <= 1'b1;
	                            $display("WOZ_CTRL: ERROR: WOZ scan limit reached without required chunks (INFO=%0d TMAP=%0d TRKS=%0d FLUX=%0d need_flux=%0d)",
	                                     have_info, have_tmap, have_trks, have_flux, need_flux);
	                        end else begin
	                            sd_lba <= sd_lba + 1'd1;
	                        end
	                    end
	                end
                
                S_IDLE: begin
                    busy <= (meta_upd_step != 5'd0) || ez_wipe_busy;
                    prev_active <= active;

                    // Flush dirty tracks & metadata on motor-off (!active), OSD pre-swap flush_req,
                    // or 500ms write-idle timeout (once meta_upd_step has finished updating meta_ram).
                    if ((meta_upd_step == 5'd0) && !ez_wipe_busy && !mapped_bit_we && woz_valid &&
                        (!active || flush_req || (dirty_flush_timer == 24'd1) || (dirty_flush_timer == 24'd0)) &&
                        (dirty_side0 || dirty_side1)) begin
                        busy <= 1'b1;
                        blocks_processed <= 16'd0;
                        old_ack <= sd_ack;
                        transfer_active <= 1'b0;
                        request_issued <= 1'b0;
                        if (dirty_side0) begin
                            save_side <= 1'b0;
                            saving_second_side <= (IS_35_INCH != 0) & dirty_side1;
                            sd_lba <= {16'b0, trk_start_block_side0};
                            trk_block_count <= trk_block_count_side0;
                        end else begin
                            save_side <= 1'b1;
                            saving_second_side <= 1'b0;
                            sd_lba <= {16'b0, trk_start_block_side1};
                            trk_block_count <= trk_block_count_side1;
                        end
                        save_is_flush <= 1'b1;
                        if (is_woz_v1 && woz1_new_side0 && dirty_side0) begin
                            state <= S_PREP_WOZ1_SAVE;
                            woz1_prep_step <= 2'd0;
                            zero_fill_cnt <= 14'd0;
                        end else begin
                            state <= S_SAVE_TRACK;
                            sd_wr <= 1'b1;
                        end
                    end else if ((meta_upd_step == 5'd0) && !mapped_bit_we && woz_valid &&
                                 meta_dirty && std_header_layout &&
                                 (!active || flush_req || (dirty_flush_timer == 24'd0))) begin
                        // Dirty tracks were already saved on a seek; commit deferred TMAP/TRKS + CRC32 on flush
                        state <= S_SAVE_META;
                        busy <= 1'b1;
                        save_is_flush <= 1'b1;
                        sd_lba <= 32'd0;
                        trk_block_count <= is_woz_v1 ? 16'd1 : 16'd3;
                        blocks_processed <= 16'd0;
                        old_ack <= sd_ack;
                        transfer_active <= 1'b0;
                        request_issued <= 1'b0;
                        if (!sd_ack) sd_wr <= 1'b1;
                    end else if ((meta_upd_step == 5'd0) && !mapped_bit_we && woz_valid &&
                                 crc_dirty && std_header_layout && (crc_total_blocks != 16'd0) &&
                                 (!active || flush_req || (dirty_flush_timer == 24'd0))) begin
                        // Tracks & metadata were saved on a prior seek; now that drive is idle/flushing,
                        // recompute and commit the WOZ header CRC32!
                        state <= S_CALC_CRC;
                        busy <= 1'b1;
                        sd_lba <= 32'd0;
                        trk_block_count <= crc_total_blocks;
                        blocks_processed <= 16'd0;
                        crc_reg <= 32'hFFFF_FFFF;
                        old_ack <= sd_ack;
                        transfer_active <= 1'b0;
                        request_issued <= 1'b0;
                        if (!sd_ack) sd_rd <= 1'b1;
                    end

                    // Settling time: track how long PHYSICAL track has been stable
                    // Use track_id[7:1] for 3.5" (physical track without side bit)
                    // SEL toggles (side bit) should NOT reset settling
                    if (track_id[7:1] != last_physical_track) begin
                        // Physical track changed - reset settle counter
                        last_physical_track <= track_id[7:1];
                        settle_counter <= 20'd0;
                        // Debug: show track change detected
                        if (settle_counter > 20'd100) begin
                            $display("WOZ_SETTLE: Physical track changed %0d -> %0d, resetting settle counter",
                                     last_physical_track, track_id[7:1]);
                        end
                    end else if (settle_counter < settle_lim) begin
                        // Physical track stable but not yet settled
                        settle_counter <= settle_counter + 1'd1;
                    end

                    // Check for Track Change - only proceed if settled
                    if (IS_35_INCH) begin
                        // 3.5" DUAL-SIDE LOADING:
                        // When physical track changes (track_id[7:1]), load BOTH sides.
                        // When only side bit changes (SEL toggle), use cached data - no load.
                        // This prevents thrashing when ROM polls status via SEL toggles.

                        reg [6:0] requested_physical;
                        reg [6:0] cached_physical_s0;
                        reg [6:0] cached_physical_s1;
                        reg       side0_cached;
                        reg       side1_cached;
                        reg       both_sides_cached;

                        requested_physical = track_id[7:1];
                        cached_physical_s0 = current_track_id_side0[7:1];
                        cached_physical_s1 = current_track_id_side1[7:1];

                        // Track-side cache validity
                        side0_cached = (current_track_id_side0 == {requested_physical, 1'b0});
                        side1_cached = (current_track_id_side1 == {requested_physical, 1'b1});
                        both_sides_cached = side0_cached && side1_cached;

                        // Only start loading if track is not cached AND head has settled
                        // This prevents thrashing during fast seeks (boot)
                        if ((state == S_IDLE) && (meta_upd_step == 5'd0) && !ez_wipe_busy && track_id_in_map && !both_sides_cached && (settle_counter >= SETTLE_THRESHOLD)) begin
                            $display("WOZ_SETTLE: Settled after %0d cycles, starting load for physical track %0d",
                                     settle_counter, requested_physical);
                            // Physical track change - need to load both sides
                            target_physical_track <= requested_physical;
                            loading_second_side <= 1'b0;
                            // If the requested side is already cached, load the other side first.
                            // This avoids overwriting the active side while the ROM is reading it.
                            if (side0_cached && !side1_cached) begin
                                pending_track_id <= {requested_physical, 1'b1};
                                load_side <= 1'b1;
                            end else if (side1_cached && !side0_cached) begin
                                pending_track_id <= {requested_physical, 1'b0};
                                load_side <= 1'b0;
                            end else begin
                                // Neither side cached: start with the requested side
                                pending_track_id <= track_id;
                                load_side <= track_id[0];
                            end
                            $display("WOZ_CTRL: Physical track change: %0d -> %0d (loading both sides)",
                                     cached_physical_s0, requested_physical);

                            // If any side is dirty, save before seeking
                            if ((dirty_side0 || dirty_side1) && woz_valid) begin
                                state <= S_SAVE_TRACK;
                                busy <= 1;
                                blocks_processed <= 0;
                                old_ack <= sd_ack;  // Prevent spurious falling edge detection
                                // Save side 0 first if dirty, else side 1
                                if (dirty_side0) begin
                                    save_side <= 1'b0;
                                    saving_second_side <= dirty_side1;  // Also save side 1 after
                                    sd_lba <= {16'b0, trk_start_block_side0};
                                    trk_block_count <= trk_block_count_side0;
                                end else begin
                                    save_side <= 1'b1;
                                    saving_second_side <= 1'b0;
                                    sd_lba <= {16'b0, trk_start_block_side1};
                                    trk_block_count <= trk_block_count_side1;
                                end
                                sd_wr <= 1;
                                save_is_flush <= 1'b0;
                                $display("WOZ_CTRL: Track dirty (s0=%0d s1=%0d), saving before seek start_blk=%0d blk_cnt=%0d",
                                         dirty_side0, dirty_side1,
                                         dirty_side0 ? trk_start_block_side0 : trk_start_block_side1,
                                         dirty_side0 ? trk_block_count_side0 : trk_block_count_side1);
                            end else begin
                                state <= S_SEEK_LOOKUP;
                                busy <= 1;
                                blocks_processed <= 0;
                            end
                        end
                        // else: both sides cached, SEL toggle just uses mux - no action needed
                    end else begin
                        // 5.25" SINGLE-SIDED:
                        // Only one side, simpler logic. Also use settling time.
                        if ((state == S_IDLE) && (meta_upd_step == 5'd0) && track_id_in_map && (track_id != current_track_id_side0) && (settle_counter >= settle_lim)) begin
                            $display("WOZ_SETTLE: 5.25\" settled after %0d cycles, starting load for track %0d",
                                     settle_counter, track_id);
                            pending_track_id <= track_id;
                            load_side <= 1'b0;
                            loading_second_side <= 1'b0;  // Not used for 5.25" but keep clean
                            $display("WOZ_CTRL: Seek request: %0d -> %0d", current_track_id_side0, track_id);

                            // If dirty, save first (5.25" is single-sided, only side 0)
                            if (dirty_side0 && woz_valid) begin
                                busy <= 1;
                                save_side <= 1'b0;
                                saving_second_side <= 1'b0;
                                sd_lba <= {16'b0, trk_start_block_side0};
                                trk_block_count <= trk_block_count_side0;
                                blocks_processed <= 0;
                                old_ack <= sd_ack;  // Prevent spurious falling edge detection
                                save_is_flush <= 1'b0;
                                if (is_woz_v1 && woz1_new_side0) begin
                                    state <= S_PREP_WOZ1_SAVE;
                                    woz1_prep_step <= 2'd0;
                                    zero_fill_cnt <= 14'd0;
                                end else begin
                                    state <= S_SAVE_TRACK;
                                    sd_wr <= 1;
                                end
                                $display("WOZ_CTRL: Track %0d is dirty, saving before seek", current_track_id_side0);
                            end else begin
                                state <= S_SEEK_LOOKUP;
                                busy <= 1;
                                blocks_processed <= 0;
                            end
                        end
                    end

                    // Background 8KB ping-pong FLUX chunk prefetch when track > 16KB
                    begin : blk_flux_chunk_check
                        reg [3:0] cur_c8k, next_c8k, h0_tag, h1_tag;
                        reg [15:0] sel_start_blk, sel_blk_cnt, chunk_blk_off;
                        cur_c8k = {1'b0, bit_addr[15:13]};
                        next_c8k = ({15'd0, cur_c8k + 4'd1, 13'd0} < selected_flux_size) ? (cur_c8k + 4'd1) : 4'd0;
                        h0_tag = (IS_35_INCH && stable_side) ? flux_h0_chunk_s1 : flux_h0_chunk_s0;
                        h1_tag = (IS_35_INCH && stable_side) ? flux_h1_chunk_s1 : flux_h1_chunk_s0;
                        sel_start_blk = (IS_35_INCH && stable_side) ? trk_start_block_side1 : trk_start_block_side0;
                        sel_blk_cnt   = (IS_35_INCH && stable_side) ? trk_block_count_side1 : trk_block_count_side0;
                        chunk_blk_off = {8'd0, next_c8k, 4'd0}; // next_c8k * 16 blocks (8KB)
                        if (state == S_IDLE && woz_valid && selected_track_match && selected_is_flux &&
                            (selected_flux_size > 32'd16384) &&
                            (cur_c8k == h0_tag || cur_c8k == h1_tag) &&
                            (next_c8k != h0_tag) && (next_c8k != h1_tag) &&
                            (chunk_blk_off < sel_blk_cnt)) begin
                            state <= S_READ_FLUX_CHUNK;
                            busy <= 1'b1;
                            chunk_target_half <= (cur_c8k == h0_tag) ? 1'b1 : 1'b0;
                            chunk_target_id   <= next_c8k;
                            track_load_side   <= (IS_35_INCH && stable_side) ? 1'b1 : 1'b0;
                            sd_lba            <= {16'd0, sel_start_blk + chunk_blk_off};
                            trk_block_count   <= ((sel_blk_cnt - chunk_blk_off) > 16'd16) ? 16'd16 : (sel_blk_cnt - chunk_blk_off);
                            blocks_processed  <= 16'd0;
                            old_ack           <= sd_ack;
                            transfer_active   <= 1'b0;
                            request_issued    <= 1'b0;
                            if (!sd_ack) sd_rd <= 1'b1;
                        end
                    end
                end

                // Lookup FLUX (if available) then TMAP, then TRKS
	                S_SEEK_LOOKUP: begin
	                    case (blocks_processed)
	                        // Step 0: Start lookup - check FLUX first if available
	                        0: begin
	                             pending_is_flux <= 1'b0;  // Default to bitstream
	                             if (have_flux && info_version >= 8'd3) begin
	                                 // WOZ v3 with FLUX chunk - check FLUX map first
	                                 meta_read_addr <= META_FLUX_BASE + (flux_page_valid ? {2'b00, flux_map_off} : 11'd0) + {3'b0, pending_track_id};
	                                 blocks_processed <= 1;
	                                 $display("WOZ_CTRL: Checking FLUX[%0d] (have_flux=%0d ver=%0d)",
	                                          pending_track_id, have_flux, info_version);
	                             end else begin
	                                 // No FLUX support - go directly to TMAP
	                                 meta_read_addr <= META_TMAP_BASE + {3'b0, pending_track_id};
	                                 blocks_processed <= 21;  // Skip to TMAP check
	                             end
	                        end
	                        // Step 1: Wait for FLUX RAM read
                        1: begin
                             blocks_processed <= 2;
                        end
                        // Step 2: Check FLUX result
                        2: begin
                             reg [7:0] flux_index;
                             flux_index = meta_read_data;

                             if (flux_index != 8'hFF) begin
                                 // FLUX data available for this track!
                                 pending_is_flux  <= 1'b1;
                                 pending_trks_idx <= flux_index;
                                 if (!IS_35_INCH && (cached_trks_idx_side0 != 8'hFF) &&
                                     (flux_index == cached_trks_idx_side0) && is_flux_side0 &&
                                     (flux_size_side0 <= 32'd16384)) begin
                                     // Quarter-track FLUX cache hit: 0 SD reads, preserve rotational phase!
                                     current_track_id_side0 <= pending_track_id;
                                     state <= S_IDLE;
                                     busy  <= 1'b0;
                                 end else begin
                                     $display("WOZ_CTRL: Track %0d has FLUX data at TRKS entry %0d", pending_track_id, flux_index);
                                     meta_read_addr <= META_TRKS_BASE + {flux_index, 3'b000};
                                     blocks_processed <= 3;  // Continue to TRKS lookup
                                 end
                             end else begin
                                 // No FLUX data - fall back to TMAP
                                 $display("WOZ_CTRL: No FLUX for track %0d (0xFF), checking TMAP", pending_track_id);
                                 meta_read_addr <= META_TMAP_BASE + {3'b0, pending_track_id};
                                 blocks_processed <= 21;  // Go to TMAP check
                             end
                        end
                        // Steps 21-22: TMAP check (fallback from FLUX or direct for non-v3)
                        21: begin // Wait for TMAP RAM read
                             blocks_processed <= 22;
                        end
                        22: begin
                             // meta_read_data is TMAP[id]
                             reg [7:0] trks_index;
                             trks_index = meta_read_data;
                             pending_is_flux <= 1'b0;  // TMAP = bitstream

                             if (trks_index == 8'hFF) begin
                                 $display("WOZ_CTRL: Track %0d is empty (FF in TMAP)", pending_track_id);
                                 trk_block_count <= 0;
                                 trk_bit_count <= 0;
                                 // Store empty track info to appropriate side
                                 // Also invalidate this side's block pointers. They are
                                 // only assigned on the successful-load path, so leaving
                                 // them alone here keeps them aimed at the PREVIOUS track:
                                 // a later write to this unmapped track would set dirty and
                                 // flush BRAM over that track's blocks, corrupting the image.
                                 if (IS_35_INCH && pending_track_id[0]) begin
                                     current_track_id_side1 <= pending_track_id;
                                     cached_trks_idx_side1  <= 8'hFF;
                                     bit_count_side1 <= 32'd0;
                                     is_flux_side1 <= 1'b0;
                                     flux_size_side1 <= 32'd0;
                                     flux_total_ticks_side1 <= 32'd0;
                                     trk_start_block_side1 <= 16'd0;
                                     trk_block_count_side1 <= 16'd0;
                                 end else begin
                                     current_track_id_side0 <= pending_track_id;
                                     cached_trks_idx_side0  <= 8'hFF;
                                     bit_count_side0 <= 32'd0;
                                     is_flux_side0 <= 1'b0;
                                     flux_size_side0 <= 32'd0;
                                     flux_total_ticks_side0 <= 32'd0;
                                     trk_start_block_side0 <= 16'd0;
                                     trk_block_count_side0 <= 16'd0;
                                 end
                                 // Clear dirty for the side being loaded (empty track replaces it)
                                 if (IS_35_INCH && pending_track_id[0])
                                     dirty_side1 <= 0;
                                 else begin
                                     dirty_side0 <= 0;
                                     woz1_new_side0 <= 1'b0;
                                 end

                                 // Zero-fill track BRAM (~0.68ms) so formatting an empty track starts clean
                                 track_load_side <= load_side;
                                 zero_fill_cnt   <= 14'd0;
                                 state           <= S_ZERO_EMPTY_TRACK;
	                             end else if (!IS_35_INCH && (cached_trks_idx_side0 != 8'hFF) &&
	                                          (trks_index == cached_trks_idx_side0) && !is_flux_side0) begin
	                                 // Quarter-track TMAP cache hit (e.g. 4t +/- 1 -> same TRKS entry):
	                                 // Complete immediately with 0 SD reads and no rotational phase jump!
	                                 current_track_id_side0 <= pending_track_id;
	                                 state <= S_IDLE;
	                                 busy  <= 1'b0;
	                             end else if (is_woz_v1) begin
	                                 pending_trks_idx <= trks_index;
	                                 // WOZ v1: compute track parameters directly from file position.
	                                 // Each v1 TRKS entry is 6656 bytes = 13 × 512 blocks.
	                                 // Entry N starts at: trks_base_block + N * 13 (+ trks_byte_offset within block)
	                                 $display("WOZ_CTRL: V1 Track %0d maps to TRKS entry %0d", pending_track_id, trks_index);
	                                 trk_start_block <= trks_base_block
	                                     + ({8'd0, trks_index} << 3)
	                                     + ({8'd0, trks_index} << 2)
	                                     + {8'd0, trks_index};  // trks_index * 13
	                                 trk_block_count <= (trks_byte_offset != 9'd0) ? 16'd14 : 16'd13;
	                                 trk_bit_count <= 32'd51200;  // Placeholder; real value captured during DMA
	                                 v1_bit_count <= 16'd0;
	                                 blocks_processed <= 19;  // Skip to "done reading" step
	                             end else begin
	                                 pending_trks_idx <= trks_index;
	                                 $display("WOZ_CTRL: Track %0d maps to TRKS entry %0d (bitstream)", pending_track_id, trks_index);
	                                 // Start reading TRK entry (StartBlock, BlockCount, BitCount)
	                                 meta_read_addr <= META_TRKS_BASE + {trks_index, 3'b000}; // Byte 0
	                                 blocks_processed <= 3;
	                             end
	                        end
                        3: begin // Wait for TRK entry read (StartBlock LSB)
                             blocks_processed <= 4;
                        end
                        4: begin
                             trk_start_block[7:0] <= meta_read_data;
                             meta_read_addr <= meta_read_addr + 1'd1; // -> Byte 1
                             blocks_processed <= 5;
                        end
                        5: begin // Wait for Byte 1
                             blocks_processed <= 6;
                        end
                        6: begin
                             trk_start_block[15:8] <= meta_read_data;
                             meta_read_addr <= meta_read_addr + 1'd1; // -> Byte 2
                             blocks_processed <= 7;
                        end
                        7: begin // Wait for Byte 2
                             blocks_processed <= 8;
                        end
                        8: begin
                             trk_block_count[7:0] <= meta_read_data;
                             meta_read_addr <= meta_read_addr + 1'd1; // -> Byte 3
                             blocks_processed <= 9;
                        end
                        9: begin // Wait for Byte 3
                             blocks_processed <= 10;
                        end
                        10: begin
                             trk_block_count[15:8] <= meta_read_data;
                             meta_read_addr <= meta_read_addr + 1'd1; // -> Byte 4
                             blocks_processed <= 11;
                        end
                        11: begin // Wait for Byte 4
                             blocks_processed <= 12;
                        end
                        12: begin
                             trk_bit_count[7:0] <= meta_read_data;
                             meta_read_addr <= meta_read_addr + 1'd1; // -> Byte 5
                             blocks_processed <= 13;
                        end
                        13: begin // Wait for Byte 5
                             blocks_processed <= 14;
                        end
                        14: begin
                             trk_bit_count[15:8] <= meta_read_data;
                             meta_read_addr <= meta_read_addr + 1'd1; // -> Byte 6
                             blocks_processed <= 15;
                        end
                        15: begin // Wait for Byte 6
                             blocks_processed <= 16;
                        end
                        16: begin
                             trk_bit_count[23:16] <= meta_read_data;
                             meta_read_addr <= meta_read_addr + 1'd1; // -> Byte 7
                             blocks_processed <= 17;
                        end
                        17: begin // Wait for Byte 7
                             blocks_processed <= 18;
                        end
                        18: begin
                             trk_bit_count[31:24] <= meta_read_data;
                             
                             // Done reading
                             blocks_processed <= 19;
                        end
                        19: begin
                             // Set flux track info based on pending_is_flux
                             // For flux tracks: trk_bit_count contains flux data size in BYTES
                             // For flux tracks: trk_bit_count contains flux data size in BYTES
                             // For bitstream tracks: trk_bit_count contains bit count
                             // pending_is_flux is already set; per-side flags will be set on load completion
                             if (pending_is_flux) begin
                                 $display("WOZ_CTRL: FLUX Track Info: StartBlock=%0d BlockCount=%0d FluxBytes=%0d",
                                          trk_start_block, trk_block_count, trk_bit_count);
                             end else begin
                                 $display("WOZ_CTRL: Track Info: StartBlock=%0d BlockCount=%0d BitCount=%0d",
                                          trk_start_block, trk_block_count, trk_bit_count);
                             end
                             // Start Loading Track
                             state <= S_READ_TRACK;
                             sd_lba <= {16'b0, trk_start_block};
                             blocks_processed <= 0; // Reset for block counting
                             old_ack <= sd_ack;  // Prevent spurious falling edge detection on state entry
                             transfer_active <= 1'b0;  // Clear stale transfer_active from previous track load
                             track_load_side <= load_side; // Latch side before DMA begins
                             if (!IS_35_INCH || !load_side)
                                 cached_trks_idx_side0 <= 8'hFF; // Invalidate before BRAM DMA overwrites side 0
                             else
                                 cached_trks_idx_side1 <= 8'hFF;
                             pending_flux_total_ticks <= 32'd0;
                             $display("WOZ_TRACK_ENTER: track=%0d sd_ack=%0d sd_rd will be %0d old_ack will be %0d lba=%0d",
                                      pending_track_id, sd_ack, !sd_ack, sd_ack, trk_start_block);
                             if (!sd_ack) sd_rd <= 1'b1;
                        end
                    endcase
                end
                
                S_READ_TRACK: begin
                    // IMPORTANT: Do NOT abort track loads when physical track changes!
                    // During fast seeks (boot-time seeking from track 0 to ~45), the ROM
                    // steps rapidly through intermediate tracks. If we abort and restart
                    // on each step, we never complete any load and the boot hangs.
                    //
                    // Instead, continue loading the current track. When the load completes
                    // (in S_IDLE), we'll see the new track_id and start loading it.
                    // The ROM doesn't expect valid data while stepping anyway - it only
                    // reads after settle time. bit_count returning 0 for non-cached tracks
                    // is fine during the seek phase.
                    //
                    // Detect physical track changes during load and abort to settling
                    // This prevents wasting time loading the wrong track during fast seeks
                    if (IS_35_INCH && (track_id[7:1] != target_physical_track)) begin
                        $display("WOZ_CTRL: Physical track change during load (%0d -> %0d), aborting to settle",
                                 target_physical_track, track_id[7:1]);
                        state <= S_IDLE;
                        busy <= 0;
                        settle_counter <= 20'd0;
                        sd_rd <= 1'b0;
                        transfer_active <= 1'b0;
                        request_issued <= 1'b0;
                    end
                    // If only the side bit changes while loading the same physical track:
                    // ONLY restart if the requested side is NOT already cached.
                    // The ROM frequently toggles SEL to read status; if the requested side
                    // is already cached, just continue loading the other side.
                    // This prevents thrashing where side changes cause endless restarts.
                    if (IS_35_INCH && (track_id[7:1] == target_physical_track) && (track_id != pending_track_id)) begin
                        // Check if the requested side is already cached
                        reg requested_side_cached;
                        requested_side_cached = (track_id[0] == 1'b0) ? (current_track_id_side0 == track_id)
                                                                      : (current_track_id_side1 == track_id);
                        if (!requested_side_cached) begin
                            $display("WOZ_CTRL: Side change during load (pending=%0d -> req=%0d), restarting load",
                                     pending_track_id, track_id);
                            pending_track_id <= track_id;
                            load_side <= track_id[0];
                            loading_second_side <= 1'b0;
                            state <= S_SEEK_LOOKUP;
                            busy <= 1'b1;
                            sd_rd <= 1'b0;
                            blocks_processed <= 0;
                            old_ack <= sd_ack;
                            transfer_active <= 1'b0;
                            request_issued <= 1'b0;
                        end
                        // else: requested side is cached, continue loading the other side
                    end

                    // Assert sd_rd while waiting for ack, but NOT when completing a transfer
                    if (!sd_ack && !(old_ack && transfer_active)) begin
                        sd_rd <= 1'b1;
                    end
                    // Only count block completion if we had an active transfer
                    // This prevents spurious falling edge detection on state entry
                    if (old_ack && !sd_ack && transfer_active) begin
                        // Block complete
                        // $display("WOZ_DMA: Block %0d complete for track %0d (lba=%0d)",
                        //          blocks_processed, pending_track_id, sd_lba);
                        blocks_processed <= blocks_processed + rd_chunk;
                        if (blocks_processed + rd_chunk >= trk_block_count) begin
                            // Track load complete - store to appropriate RAM
                            $display("WOZ_CTRL: Track %0d load complete (%0d blocks)", pending_track_id, blocks_processed + rd_chunk);

                            if (IS_35_INCH && pending_track_id[0]) begin
                                current_track_id_side1 <= pending_track_id;
                                cached_trks_idx_side1  <= pending_trks_idx;
                                bit_count_side1 <= is_woz_v1 ? {16'd0, v1_bit_count} : trk_bit_count;
                                is_flux_side1 <= pending_is_flux;
                                flux_size_side1 <= pending_is_flux ? trk_bit_count : 32'd0;
                                flux_total_ticks_side1 <= pending_is_flux ? pending_flux_total_ticks : 32'd0;
                                flux_h0_chunk_s1 <= 4'd0;
                                flux_h1_chunk_s1 <= 4'd1;
                                // Store per-side track location for save-back
                                trk_start_block_side1 <= trk_start_block;
                                trk_block_count_side1 <= trk_block_count;
                                $display("WOZ_CTRL: Stored track %0d to side1 RAM, %s=%0d is_flux=%0d",
                                         pending_track_id, pending_is_flux ? "flux_bytes" : "bit_count",
                                         is_woz_v1 ? {16'd0, v1_bit_count} : trk_bit_count, pending_is_flux);
                            end else begin
                                current_track_id_side0 <= pending_track_id;
                                cached_trks_idx_side0  <= pending_trks_idx;
                                bit_count_side0 <= is_woz_v1 ? {16'd0, v1_bit_count} : trk_bit_count;
                                is_flux_side0 <= pending_is_flux;
                                flux_size_side0 <= pending_is_flux ? trk_bit_count : 32'd0;
                                flux_total_ticks_side0 <= pending_is_flux ? pending_flux_total_ticks : 32'd0;
                                flux_h0_chunk_s0 <= 4'd0;
                                flux_h1_chunk_s0 <= 4'd1;
                                // Store per-side track location for save-back
                                trk_start_block_side0 <= trk_start_block;
                                trk_block_count_side0 <= trk_block_count;
                                $display("WOZ_CTRL: Stored track %0d to side0 RAM, %s=%0d is_flux=%0d%s",
                                         pending_track_id, pending_is_flux ? "flux_bytes" : "bit_count",
                                         is_woz_v1 ? {16'd0, v1_bit_count} : trk_bit_count, pending_is_flux,
                                         is_woz_v1 ? " (v1)" : "     ");
                            end
                            if (pending_is_flux) begin
                                $display("WOZ_CTRL: Flux ticks sum=%0d", pending_flux_total_ticks);
                            end

                            // 3.5" DUAL-SIDE: After first side, check if track changed, then load other side
                            if (IS_35_INCH && !loading_second_side) begin
                                // First check if physical track changed during first side load
                                if (track_id[7:1] != target_physical_track) begin
                                    // Physical track changed - go to IDLE to let settling logic decide
                                    // This prevents thrashing during fast seeks
                                    state <= S_IDLE;
                                    busy <= 0;
                                    settle_counter <= 20'd0;  // Reset settle counter for new track
                                    $display("WOZ_CTRL: Physical track moved during first side: %0d -> %0d, waiting for settle",
                                             target_physical_track, track_id[7:1]);
                                end else begin
                                    // First side done for correct track, now load the opposite side
                                    loading_second_side <= 1'b1;
                                    pending_track_id <= {target_physical_track, ~pending_track_id[0]};
                                    load_side <= ~pending_track_id[0];
                                    state <= S_SEEK_LOOKUP;
                                    blocks_processed <= 0;
                                    $display("WOZ_CTRL: First side complete, starting other side load for physical track %0d",
                                             target_physical_track);
                                end
                            end else begin
                                // 5.25" single-sided OR 3.5" side 1 complete
                                loading_second_side <= 1'b0;
                                track_load_complete <= 1'b1;  // Pulse to signal flux_drive to reset position
                                $display("WOZ_CTRL: LOAD_SUM track %0d sum=%04x bytes=%0d blocks=%0d",
                                         pending_track_id, dbg_load_sum, dbg_load_bytes, dbg_load_blocks);

                                // Check if physical track changed during load
                                // This can happen if the drive head stepped while we were loading
                                if (IS_35_INCH && (track_id[7:1] != target_physical_track)) begin
                                    // Physical track changed during load - go to IDLE for settling
                                    // This prevents thrashing during fast seeks
                                    state <= S_IDLE;
                                    busy <= 0;
                                    settle_counter <= 20'd0;  // Reset settle counter for new track
                                    $display("WOZ_CTRL: Physical track moved during load: %0d -> %0d, waiting for settle",
                                             target_physical_track, track_id[7:1]);
                                end else begin
                                    // No change, normal completion
                                    state <= S_IDLE;
                                    busy <= 0;
                                    if (IS_35_INCH) begin
                                        $display("WOZ_CTRL: Both sides loaded for physical track %0d", target_physical_track);
                                    end else begin
                                        $display("WOZ_CTRL: Track %0d loaded (5.25\")", pending_track_id);
                                    end
                                end
                            end
                            // Clear dirty for the side just loaded (fresh data from disk)
                            if (IS_35_INCH && pending_track_id[0])
                                dirty_side1 <= 0;
                            else begin
                                dirty_side0 <= 0;
                                woz1_new_side0 <= 1'b0;
                            end
                        end else if (!IS_35_INCH && (track_id[7:2] != pending_track_id[7:2])) begin
                            // 5.25" clean block-boundary seek abort: head stepped to a different
                            // whole track while loading; abort without stranding an in-flight sd_ack!
                            current_track_id_side0 <= 8'hFF;
                            cached_trks_idx_side0  <= 8'hFF;
                            state          <= S_IDLE;
                            busy           <= 1'b0;
                            settle_counter <= 20'd0;
                        end else begin
                            // Next request
                            sd_lba <= sd_lba + {16'd0, rd_chunk};
                        end
                    end
                end

                S_ZERO_EMPTY_TRACK: begin
                    track_load_addr <= {2'b00, zero_fill_cnt};
                    track_load_data <= 8'h00;
                    track_load_we   <= 1'b1;
                    if (zero_fill_cnt >= (IS_35_INCH ? 14'd9727 : 14'd7167)) begin
                        if (IS_35_INCH && !loading_second_side) begin
                            if (track_id[7:1] != target_physical_track) begin
                                state <= S_IDLE;
                                busy <= 1'b0;
                                settle_counter <= 20'd0;
                            end else begin
                                loading_second_side <= 1'b1;
                                pending_track_id <= {target_physical_track, ~pending_track_id[0]};
                                load_side <= ~pending_track_id[0];
                                blocks_processed <= 16'd0;
                                state <= S_SEEK_LOOKUP;
                            end
                        end else begin
                            state <= S_IDLE;
                            busy <= 1'b0;
                            loading_second_side <= 1'b0;
                        end
                    end else begin
                        zero_fill_cnt <= zero_fill_cnt + 14'd1;
                    end
                end

                S_PREP_WOZ1_SAVE: begin
                    // Populate 10-byte WOZ1 track footer at 6646..6655 and pre-read neighbor prefix/suffix
                    // blocks so saving a newly allocated unaligned 6656B WOZ1 slot preserves neighbors!
                    track_load_side <= 1'b0;
                    case (woz1_prep_step)
                        2'd0: begin
                            track_load_addr <= 16'd6646 + {2'b00, zero_fill_cnt};
                            track_load_we   <= 1'b1;
                            case (zero_fill_cnt[3:0])
                                4'd0: track_load_data <= 8'h00; // bytes_used = 6400 (0x1900)
                                4'd1: track_load_data <= 8'h19;
                                4'd2: track_load_data <= 8'h00; // bit_count  = 51200 (0xC800)
                                4'd3: track_load_data <= 8'hC8;
                                4'd4: track_load_data <= 8'hFF; // splice_point = 0xFFFF
                                4'd5: track_load_data <= 8'hFF;
                                4'd6: track_load_data <= 8'hFF; // splice_nibble
                                default: track_load_data <= 8'h00;
                            endcase
                            if (zero_fill_cnt >= 14'd9) begin
                                if (trks_byte_offset != 9'd0) begin
                                    woz1_prep_step  <= 2'd1;
                                    sd_lba          <= {16'd0, trk_start_block_side0};
                                    old_ack         <= sd_ack;
                                    transfer_active <= 1'b0;
                                    request_issued  <= 1'b0;
                                    if (!sd_ack) sd_rd <= 1'b1;
                                end else begin
                                    woz1_new_side0  <= 1'b0;
                                    state           <= S_SAVE_TRACK;
                                    sd_lba          <= {16'd0, trk_start_block_side0};
                                    trk_block_count <= trk_block_count_side0;
                                    blocks_processed <= 16'd0;
                                    old_ack         <= sd_ack;
                                    transfer_active <= 1'b0;
                                    request_issued  <= 1'b0;
                                    sd_wr           <= 1'b1;
                                end
                            end else begin
                                zero_fill_cnt <= zero_fill_cnt + 14'd1;
                            end
                        end
                        2'd1: begin
                            if (!sd_ack && !(old_ack && transfer_active)) sd_rd <= 1'b1;
                            if (old_ack && !sd_ack && transfer_active) begin
                                woz1_prep_step  <= 2'd2;
                                sd_lba          <= {16'd0, trk_start_block_side0 + 16'd13};
                                transfer_active <= 1'b0;
                                request_issued  <= 1'b0;
                                if (!sd_ack) sd_rd <= 1'b1;
                            end
                        end
                        2'd2: begin
                            if (!sd_ack && !(old_ack && transfer_active)) sd_rd <= 1'b1;
                            if (old_ack && !sd_ack && transfer_active) begin
                                woz1_new_side0   <= 1'b0;
                                state            <= S_SAVE_TRACK;
                                sd_lba           <= {16'd0, trk_start_block_side0};
                                trk_block_count  <= trk_block_count_side0;
                                blocks_processed <= 16'd0;
                                old_ack          <= sd_ack;
                                transfer_active  <= 1'b0;
                                request_issued   <= 1'b0;
                                sd_wr            <= 1'b1;
                            end
                        end
                        default: woz1_prep_step <= 2'd0;
                    endcase
                end

                S_SAVE_TRACK: begin
                    crc_dirty <= 1'b1;
`ifdef DEBUG_VERBOSE
                    // Debug: log first few bytes of each save block
                    if (sd_ack && sd_buff_addr < 9'd8 && IS_35_INCH) begin
                        $display("WOZ_SAVE_DBG[%0d]: blk=%0d addr=%0d bram_a=%04X dout0=%02X dout1=%02X save_side=%0d save_din=%02X sd_buff_din=%02X",
                                 IS_35_INCH, blocks_processed, sd_buff_addr,
                                 bram_addr_a, track_ram_dout0, track_ram_dout1,
                                 save_side, save_din, sd_buff_din);
                    end
`endif
                    // Assert sd_wr while waiting for ack, but NOT when completing a transfer
                    if (!sd_ack && !(old_ack && transfer_active)) begin
                        sd_wr <= 1'b1;
                    end
                    // Only count block completion if we had an active transfer
                    if (old_ack && !sd_ack && transfer_active) begin
                        // Block saved
                        blocks_processed <= blocks_processed + 1'd1;
                        if (blocks_processed + 1 >= trk_block_count) begin
                            // Done saving this side
                            if (save_side)
                                dirty_side1 <= 0;
                            else
                                dirty_side0 <= 0;

                            // Check if other side also needs saving
                            if (saving_second_side) begin
                                saving_second_side <= 1'b0;
                                save_side <= 1'b1;  // Second save is always side 1
                                sd_lba <= {16'b0, trk_start_block_side1};
                                trk_block_count <= trk_block_count_side1;
                                blocks_processed <= 0;
                                old_ack <= sd_ack;
                                transfer_active <= 1'b0;
                                request_issued <= 1'b0;
                                sd_wr <= 1;
                                $display("WOZ_CTRL: Side 0 saved, now saving side 1");
                            end else if (save_is_flush && meta_dirty && std_header_layout) begin
                                // Commit updated TMAP/TRKS blocks on flush (avoids 240 redundant LBA 0..2 writes mid-format)
                                state <= S_SAVE_META;
                                sd_lba <= 32'd0;
                                trk_block_count <= is_woz_v1 ? 16'd1 : 16'd3;
                                blocks_processed <= 16'd0;
                                old_ack <= sd_ack;
                                transfer_active <= 1'b0;
                                request_issued <= 1'b0;
                                sd_wr <= 1'b1;
                            end else if (save_is_flush && std_header_layout && (crc_total_blocks != 16'd0)) begin
                                // Recompute and commit WOZ header CRC32 on flush
                                state <= S_CALC_CRC;
                                sd_lba <= 32'd0;
                                trk_block_count <= crc_total_blocks;
                                blocks_processed <= 16'd0;
                                crc_reg <= 32'hFFFF_FFFF;
                                old_ack <= sd_ack;
                                transfer_active <= 1'b0;
                                request_issued <= 1'b0;
                                sd_rd <= 1'b1;
                            end else begin
                                // All dirty sides saved
                                if (save_is_flush) begin
                                    state <= S_IDLE;
                                    busy <= 0;
                                    save_is_flush <= 1'b0;
                                    $display("WOZ_CTRL: Motor-off flush complete");
                                end else begin
                                    state <= S_SEEK_LOOKUP;
                                    blocks_processed <= 0;
                                end
                            end
                        end else begin
                            // Next block
                            sd_lba <= sd_lba + 1'd1;
                        end
                    end
                end

                S_SAVE_META: begin
                    if (!sd_ack && !(old_ack && transfer_active)) begin
                        sd_wr <= 1'b1;
                    end
                    if (old_ack && !sd_ack && transfer_active) begin
                        if (blocks_processed + 16'd1 >= trk_block_count) begin
                            if (flux_meta_dirty && flux_page_valid) begin
                                flux_meta_dirty  <= 1'b0;
                                blocks_processed <= 16'd3;
                                trk_block_count  <= 16'd4;
                                sd_lba           <= {16'd0, flux_chunk_lba};
                            end else begin
                                meta_dirty <= 1'b0;
                                if (save_is_flush && std_header_layout && (crc_total_blocks != 16'd0)) begin
                                    state <= S_CALC_CRC;
                                    sd_lba <= 32'd0;
                                    trk_block_count <= crc_total_blocks;
                                    blocks_processed <= 16'd0;
                                    crc_reg <= 32'hFFFF_FFFF;
                                    old_ack <= sd_ack;
                                    transfer_active <= 1'b0;
                                    request_issued <= 1'b0;
                                    sd_rd <= 1'b1;
                                end else if (save_is_flush) begin
                                    state <= S_IDLE;
                                    busy <= 1'b0;
                                    save_is_flush <= 1'b0;
                                end else begin
                                    state <= S_SEEK_LOOKUP;
                                    blocks_processed <= 16'd0;
                                end
                            end
                        end else begin
                            blocks_processed <= blocks_processed + 16'd1;
                            sd_lba <= sd_lba + 32'd1;
                        end
                    end
                end

                S_CALC_CRC: begin
                    if (!sd_ack && !(old_ack && transfer_active)) begin
                        sd_rd <= 1'b1;
                    end
                    if (old_ack && !sd_ack && transfer_active) begin
                        blocks_processed <= blocks_processed + rd_chunk;
                        if (blocks_processed + rd_chunk >= trk_block_count) begin
                            crc_final <= ~crc_reg;
                            state <= S_WRITE_CRC;
                            sd_lba <= 32'd0;
                            trk_block_count <= 16'd1;
                            blocks_processed <= 16'd0;
                            old_ack <= sd_ack;
                            transfer_active <= 1'b0;
                            request_issued <= 1'b0;
                            sd_wr <= 1'b1;
                        end else begin
                            sd_lba <= sd_lba + {16'd0, rd_chunk};
                        end
                    end
                end

                S_WRITE_CRC: begin
                    if (!sd_ack && !(old_ack && transfer_active)) begin
                        sd_wr <= 1'b1;
                    end
                    if (old_ack && !sd_ack && transfer_active) begin
                        crc_dirty <= 1'b0;
                        save_is_flush <= 1'b0;
                        state <= S_IDLE;
                        busy <= 1'b0;
                    end
                end

                default: begin
                    state <= S_IDLE;
                    busy <= 1'b0;
                end

                S_READ_FLUX_CHUNK: begin
                    if (!sd_ack && !(old_ack && transfer_active)) begin
                        sd_rd <= 1'b1;
                    end
                    if (old_ack && !sd_ack && transfer_active) begin
                        blocks_processed <= blocks_processed + rd_chunk;
                        if (blocks_processed + rd_chunk >= trk_block_count) begin
                            if (IS_35_INCH && track_load_side) begin
                                if (chunk_target_half) flux_h1_chunk_s1 <= chunk_target_id;
                                else                   flux_h0_chunk_s1 <= chunk_target_id;
                            end else begin
                                if (chunk_target_half) flux_h1_chunk_s0 <= chunk_target_id;
                                else                   flux_h0_chunk_s0 <= chunk_target_id;
                            end
                            state <= S_IDLE;
                            busy <= 1'b0;
                        end else begin
                            sd_lba <= sd_lba + {16'd0, rd_chunk};
                        end
                    end
                end
                
            endcase
            
            // Data Loading/Saving DMA
            // This runs in parallel with state machine waiting for sd_ack
	            if (state == S_SEEK_LOOKUP) begin
	                dbg_load_sum    <= 16'd0;   // new track load starting
	                dbg_load_bytes  <= 14'd0;
	                dbg_load_blocks <= 8'd0;
	            end
	            if (sd_ack && sd_buff_wr && state == S_READ_TRACK &&
	                (transfer_active || (!old_ack && sd_ack))) begin
	                dbg_load_sum   <= dbg_load_sum + {8'd0, sd_buff_dout};
	                dbg_load_bytes <= dbg_load_bytes + 14'd1;
	            end
	            if (old_ack && !sd_ack && state == S_READ_TRACK) begin
	                dbg_load_blocks <= dbg_load_blocks + 8'd1;
	            end
	            if (sd_ack) begin
	                if (sd_buff_wr) begin // Reading from SD -> RAM
	                     // Gate on transfer_active (like the S_READ_TRACK BRAM path):
	                     // the real HPS sometimes re-serves the same LBA unsolicited
	                     // (measured on HW: dup ack with unchanged sd_lba). Without
	                     // this gate the streaming parser consumes those bytes twice
	                     // and mis-parses the WOZ chunks.
	                     if (state == S_SCAN_WOZ && !scan_skip_discard && !scan_skip_active &&
	                         (transfer_active || (!old_ack && sd_ack))) begin
	                         // Streaming parser: process file bytes sequentially.
	                         // Skip processing if scan_skip_discard is set (discarding current block)
	                         reg [7:0]  b;
	                         reg [31:0] scan_file_off;
	                         reg [31:0] parsed_chunk_sz;
	                         b = sd_buff_dout;
	                         scan_file_off = {7'd0, scan_blocks, sd_buff_addr[8:0]};

	                         // Cache LBA 0 (bytes 0..511) for WOZ1/WOZ2 and LBA 1..2 (bytes 512..1535) for WOZ2
	                         // so header/INFO/TMAP/TRKS blocks can be updated in place on disk!
	                         // Also mirror the 512-byte LBA holding the FLUX chunk into Page 3 (1536..2047)
	                         // so FLUX[t]->0xFF promotion can write back flux_chunk_lba preserving trailing META bytes.
	                         if (scan_file_off < (is_woz_v1 ? 32'd512 : 32'd1536)) begin
	                             meta_addr <= scan_file_off[10:0];
	                             meta_din  <= b;
	                             meta_we   <= 1'b1;
	                         end else if (!is_woz_v1 && (!have_flux || (flux_page_valid && (scan_blocks == flux_chunk_lba)))) begin
	                             meta_addr <= {2'b11, sd_buff_addr[8:0]};
	                             meta_din  <= b;
	                             meta_we   <= 1'b1;
	                         end

	                         if (hdr_pos < 4'd12) begin
	                             // Header format:
	                             // 0..3  = "WOZ1"/"WOZ2"
	                             // 4..7  = 0xFF 0x0A 0x0D 0x0A
	                             // 8..11 = CRC32
	                             hdr_pos <= hdr_pos + 1'd1;
	                         end else begin
	                             // Parse chunks: [id:4][size:4][data:size]
	                             if (chunk_left == 32'd0) begin
	                                 // Chunk header
	                                 if (chunk_hdr_pos < 3'd4) begin
	                                     chunk_id <= {chunk_id[23:0], b};
	                                     chunk_hdr_pos <= chunk_hdr_pos + 1'd1;
	                                 end else begin
	                                     // size is little-endian
	                                     chunk_size_acc <= chunk_size_acc | ({{24{1'b0}}, b} << ((chunk_hdr_pos - 3'd4) * 8));
	                                     chunk_hdr_pos <= chunk_hdr_pos + 1'd1;
	                                     if (chunk_hdr_pos == 3'd7) begin
	                                         parsed_chunk_sz = chunk_size_acc | ({{24{1'b0}}, b} << 24);
	                                         chunk_left <= parsed_chunk_sz;
	                                         chunk_index <= 32'd0;
	                                         chunk_hdr_pos <= 3'd0;
	                                         chunk_size_acc <= 32'd0;
	                                         if (chunk_id == "TRKS") begin
	                                             trks_chunk_size <= parsed_chunk_sz;
	                                             seen_trks_hdr <= 1'b1;
	                                         end else if (seen_trks_hdr) begin
	                                             have_chunk_after_trks <= 1'b1;
	                                         end
	                                         // Debug: show chunk being parsed
	                                         $display("WOZ_CHUNK: Parsing '%c%c%c%c' size=%0d",
	                                                  chunk_id[31:24], chunk_id[23:16], chunk_id[15:8], chunk_id[7:0],
	                                                  parsed_chunk_sz);
	                                     end
	                                 end
	                             end else begin
	                                 // Chunk data
	                                 if (chunk_id == "INFO") begin
	                                     if (chunk_index == 32'd0) begin
	                                         info_version <= b;
	                                         have_info <= 1'b1;
	                                         is_woz_v1_r <= (b == 8'd1);
	                                         is_easy_woz <= (b == 8'd2);
	                                     end
	                                     if (chunk_index == 32'd1) info_disk_type <= b;
	                                     if (chunk_index == 32'd2)  info_wp <= b;
	                                     case (chunk_index)
	                                         32'd5:  if (b != "M") is_easy_woz <= 1'b0;
	                                         32'd6:  if (b != "i") is_easy_woz <= 1'b0;
	                                         32'd7:  if (b != "S") is_easy_woz <= 1'b0;
	                                         32'd8:  if (b != "T") is_easy_woz <= 1'b0;
	                                         32'd9:  if (b != "e") is_easy_woz <= 1'b0;
	                                         32'd10: if (b != "r") is_easy_woz <= 1'b0;
	                                         32'd17: if (b != "e") is_easy_woz <= 1'b0;
	                                         32'd18: if (b != "a") is_easy_woz <= 1'b0;
	                                         32'd19: if (b != "s") is_easy_woz <= 1'b0;
	                                         32'd20: if (b != "y") is_easy_woz <= 1'b0;
	                                         32'd21: if (b != "-") is_easy_woz <= 1'b0;
	                                         32'd22: if (b != "W") is_easy_woz <= 1'b0;
	                                         32'd23: if (b != "O") is_easy_woz <= 1'b0;
	                                         32'd24: if (b != "Z") is_easy_woz <= 1'b0;
	                                         default: ;
	                                     endcase
	                                     if (chunk_index == 32'd39) info_bit_timing <= b;
	                                     if (chunk_index == 32'd44) info_largest_trk[7:0] <= b;
	                                     if (chunk_index == 32'd45) info_largest_trk[15:8] <= b;
	                                     if (chunk_index == 32'd46) info_flux_block[7:0] <= b;
	                                     if (chunk_index == 32'd47) begin
	                                         info_flux_block[15:8] <= b;
	                                         $display("WOZ_SCAN: INFO v%0d flux_block=%0d", info_version, {b, info_flux_block[7:0]});
	                                     end
	                                 end else if (chunk_id == "FLUX") begin
	                                     // FLUX chunk: 160-byte map (same as TMAP)
	                                     if (chunk_index == 32'd0) begin
	                                         if ({1'b0, sd_buff_addr[8:0]} + 10'd160 <= 10'd512) begin
	                                             flux_chunk_lba  <= scan_blocks;
	                                             flux_map_off    <= sd_buff_addr[8:0];
	                                             flux_page_valid <= 1'b1;
	                                         end else begin
	                                             flux_page_valid <= 1'b0;
	                                             flux_map_off    <= 9'd0;
	                                         end
	                                     end
	                                     if (chunk_index < 32'd160) begin
	                                         if ((chunk_index == 32'd0 && ({1'b0, sd_buff_addr[8:0]} + 10'd160 > 10'd512)) ||
	                                             (chunk_index != 32'd0 && !flux_page_valid)) begin
	                                             meta_addr <= META_FLUX_BASE + chunk_index[10:0];
	                                             meta_din  <= b;
	                                             meta_we   <= 1'b1;
	                                         end
	                                         if (b < 8'd160)
	                                             trks_used_bitmap[b] <= 1'b1;
	                                         if (chunk_index < 5 || chunk_index == 80) begin
	                                             $display("FLUX_SCAN: FLUX[%0d] = %0d (0x%02X)", chunk_index, b, b);
	                                         end
	                                         if (chunk_index == 32'd159) begin
	                                             have_flux <= 1'b1;
	                                             $display("WOZ_SCAN: FLUX chunk parsed (160 bytes)");
	                                         end
	                                     end
	                                 end else if (chunk_id == "TMAP") begin
	                                     if (chunk_index == 32'd0 && scan_file_off != 32'd88)
	                                         std_header_layout <= 1'b0;
	                                     if (chunk_index < 32'd160) begin
	                                         meta_addr <= META_TMAP_BASE + chunk_index[10:0];
	                                         meta_din <= b;
	                                         meta_we <= 1'b1;
	                                         if (b < 8'd160)
	                                             trks_used_bitmap[b] <= 1'b1;
	                                         if (chunk_index < 5 || chunk_index == 80) begin
	                                             $display("TMAP_SCAN: TMAP[%0d] = %0d (0x%02X)", chunk_index, b, b);
	                                         end
	                                         if (chunk_index == 32'd159) have_tmap <= 1'b1;
	                                     end
	                                 end else if (chunk_id == "TRKS") begin
	                                     if (chunk_index == 32'd0 && scan_file_off != 32'd256)
	                                         std_header_layout <= 1'b0;
	                                     if (is_woz_v1) begin
	                                         if (chunk_index == 32'd0) begin
	                                             trks_base_block <= scan_blocks;
	                                             trks_byte_offset <= sd_buff_addr[8:0];
	                                             have_trks <= 1'b1;
	                                             $display("WOZ_CTRL: V1 TRKS data at file block %0d offset %0d (size=%0d)",
	                                                      scan_blocks, sd_buff_addr, chunk_left);
	                                         end
	                                     end else begin
	                                         // WOZ v2+: First 1280 bytes are 160 × 8-byte metadata entries
	                                         if (chunk_index < 32'd1280) begin
	                                             meta_addr <= META_TRKS_BASE + chunk_index[10:0];
	                                             meta_din <= b;
	                                             meta_we <= 1'b1;
	                                             case (chunk_index[2:0])
	                                                 3'd0: scan_trk_start[7:0]  <= b;
	                                                 3'd1: scan_trk_start[15:8] <= b;
	                                                 3'd2: scan_trk_blks_lo     <= b;
	                                                 3'd3: begin
	                                                     if ({b, scan_trk_blks_lo} != 16'd0) begin
	                                                         trks_used_bitmap[chunk_index[10:3]] <= 1'b1;
	                                                         if ((scan_trk_start + {b, scan_trk_blks_lo}) > next_free_block)
	                                                             next_free_block <= scan_trk_start + {b, scan_trk_blks_lo};
	                                                     end
	                                                 end
	                                                 default: ;
	                                             endcase
	                                             if (chunk_index == 32'd1279) have_trks <= 1'b1;
	                                         end
	                                     end
	                                 end

	                                 chunk_index <= chunk_index + 1'd1;
	                                 chunk_left <= chunk_left - 1'd1;

	                                 // TRKS SKIP OPTIMIZATION: After parsing first 1280 bytes of TRKS metadata,
	                                 // skip the rest of the chunk (track data) if we need FLUX.
	                                 // WOZ file layout: Header(12) + INFO(68) + TMAP(168) + TRKS(8+data) + FLUX
	                                 // FLUX position = 256 + TRKS_data_size
	                                 // We're at chunk_index=1280, chunk_left = TRKS_size - 1280
	                                 // FLUX block = (256 + chunk_left + 1280) / 512 = (1536 + chunk_left) / 512
	                                 //            ≈ 3 + chunk_left/512 (since 1536/512 = 3)
	                                 if (chunk_id == "TRKS" && chunk_index == 32'd1280 && chunk_left > 32'd512 && need_flux && !scan_skip_active) begin
	                                     scan_skip_target <= 16'd3 + chunk_left[24:9];
	                                     scan_skip_active <= 1'b1;
	                                     $display("WOZ_SCAN: TRKS skip - seeking to FLUX at block %0d (chunk_left=%0d)",
	                                              16'd3 + chunk_left[24:9], chunk_left);
	                                 end

	                                 if (chunk_left == 32'd1) begin
	                                     // End of chunk; next bytes start a new header.
	                                     chunk_id <= 32'd0;
	                                     chunk_hdr_pos <= 3'd0;
	                                     chunk_size_acc <= 32'd0;
	                                 end
	                             end
	                         end
                     end else if (state == S_READ_TRACK && (transfer_active || (!old_ack && sd_ack))) begin
                         rd_last_blk <= sd_buff_blk;
                         if (is_woz_v1) begin
                             // WOZ v1: Track data starts at trks_byte_offset within the first block.
                             // Adjust BRAM write address so track data (0..6655) starts at BRAM[0],
                             // while preserving prefix bytes (0..trks_byte_offset-1 -> header/prev track)
                             // at BRAM[6656..6656+trks_byte_offset-1] and suffix bytes
                             // (trks_byte_offset+6656..7167 -> next track) at BRAM[raw_addr] so
                             // S_SAVE_TRACK writes back all 13/14 blocks without corrupting neighbors!
                             reg [15:0] v1_raw_addr;
                             reg [15:0] v1_track_byte;
                             v1_raw_addr = {rd_blk_index, sd_buff_addr};
                             v1_track_byte = v1_raw_addr - {7'd0, trks_byte_offset};

                             if (v1_raw_addr < {7'd0, trks_byte_offset}) begin
                                 track_load_addr <= 16'd6656 + v1_raw_addr;
                                 track_load_data <= sd_buff_dout;
                                 track_load_we <= 1;
                             end else if (v1_track_byte < 16'd6656) begin
                                 track_load_addr <= v1_track_byte;
                                 track_load_data <= sd_buff_dout;
                                 track_load_we <= 1;
                             end else if (v1_raw_addr < 16'd7168) begin
                                 track_load_addr <= v1_raw_addr;
                                 track_load_data <= sd_buff_dout;
                                 track_load_we <= 1;
                             end

                             // Capture bit count from v1 track entry (16-bit LE at bytes 6648-6649)
                             if (v1_raw_addr == ({7'd0, trks_byte_offset} + 16'd6648))
                                 v1_bit_count[7:0] <= sd_buff_dout;
                             if (v1_raw_addr == ({7'd0, trks_byte_offset} + 16'd6649))
                                 v1_bit_count[15:8] <= sd_buff_dout;
                         end else begin
                             // WOZ v2+: Direct BRAM mapping (cap initial BRAM fill to first 16KB = 32 blocks,
                             // while summing pending_flux_total_ticks across the entire FLUX track!)
                             track_load_addr <= {rd_blk_index, sd_buff_addr};
                             track_load_data <= sd_buff_dout;
                             track_load_we   <= (rd_blk_index < 7'd32);
                             if (pending_is_flux) begin
                                 pending_flux_total_ticks <= pending_flux_total_ticks + {24'd0, sd_buff_dout};
                             end
                         end
                     end else if (state == S_READ_FLUX_CHUNK && (transfer_active || (!old_ack && sd_ack))) begin
                         rd_last_blk <= sd_buff_blk;
                         if (rd_blk_index < 7'd16) begin
                             track_load_addr <= {2'b00, chunk_target_half, rd_blk_index[3:0], sd_buff_addr};
                             track_load_data <= sd_buff_dout;
                             track_load_we   <= 1'b1;
                         end
                     end else if (state == S_PREP_WOZ1_SAVE && (transfer_active || (!old_ack && sd_ack))) begin
                         if (woz1_prep_step == 2'd1 && (sd_buff_addr < trks_byte_offset)) begin
                             track_load_addr <= 16'd6656 + {7'd0, sd_buff_addr};
                             track_load_data <= sd_buff_dout;
                             track_load_we   <= 1'b1;
                         end else if (woz1_prep_step == 2'd2 && (sd_buff_addr >= trks_byte_offset)) begin
                             track_load_addr <= 16'd6656 + {7'd0, sd_buff_addr};
                             track_load_data <= sd_buff_dout;
                             track_load_we   <= 1'b1;
                         end
                     end else if (state == S_CALC_CRC && (transfer_active || (!old_ack && sd_ack))) begin
                         reg [31:0] crc_byte_pos;
                         rd_last_blk <= sd_buff_blk;
                         crc_byte_pos = {7'd0, (blocks_processed + {11'd0, sd_buff_blk}), sd_buff_addr};
                         if (crc_byte_pos < 32'd512) begin
                             meta_addr <= crc_byte_pos[10:0];
                             meta_din  <= sd_buff_dout;
                             meta_we   <= 1'b1;
                         end
                         if ((crc_byte_pos >= 32'd12) && (crc_byte_pos < latched_img_size)) begin
                             crc_reg <= crc32_byte(crc_reg, sd_buff_dout);
                         end
	                     end
	                end
	                // Writing RAM -> SD: handled combinationally via bram_addr_a and save_din
            end
        end
    end

endmodule
