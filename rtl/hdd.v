//============================================================================
//  Slot 7 ProDOS + SmartPort + Extended SmartPort HDD Controller
//
//  Modelled on the AppleWin ProDOS hard-disk controller (source/Harddisk.cpp)
//  extended with a hardware SmartPort / Extended SmartPort DMA command engine
//  for Apple IIgs (4 units, 32-bit LBA >32 MB, 24-bit DMA buffer addressing,
//  and full SmartPort STATUS / DIB generation).
//
//  Copyright (c) Steven A. Wilson
//  Copyright (c) the AppleWin project -- original controller interface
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
// Registers ($C0F0-$C0FF):
// C0F0 (r)   ProDOS EXECUTE AND RETURN ERROR CODE ($00=OK, $27=IO, $28=NODEV, $2B=WP)
// C0F1 (r)   STATUS (b7=busy, b0=error; writes ignored)
// C0F2 (r/w) COMMAND (writing also clears block[31:16] for 16-bit callers)
// C0F3 (r/w) UNIT NUMBER (ProDOS: b7=unit 0/1, or b2=1 -> b[1:0]=unit 0..3; SmartPort: caller PBR)
// C0F4 (r/w) BUFFER / JSR RETURN ADDR LOW
// C0F5 (r/w) BUFFER / JSR RETURN ADDR HIGH
// C0F6 (r/w) BLOCK[7:0]
// C0F7 (r/w) BLOCK[15:8]
// C0F9 (r)   PRODOS DISK SIZE LOW  (saturated to $FFFF when blocks > 65535)
// C0FA (r)   PRODOS DISK SIZE HIGH (saturated to $FFFF when blocks > 65535)
// C0FB (r/w) (r) SmartPort updated return addr low  / (w) BLOCK[23:16]
// C0FC (r/w) (r) SmartPort updated return addr high / (w) BLOCK[31:24]
// C0FD (r)   SmartPort returned X (byte count low)
// C0FE (r)   SmartPort returned Y (byte count high)
// C0FF (r/w) (w) SmartPort EXECUTE DMA / (r) SmartPort error code ($00=OK)
//-----------------------------------------------------------------------------

module hdd(
    input             CLK_14M,
    input             phi0,
    input             IO_SELECT,      // $C700-$C7FF slot ROM
    input             DEVICE_SELECT,  // $C0F0-$C0FF I/O registers
    input             RESET,
    input      [15:0] A,
    input             RD,             // 1 = CPU read, 0 = CPU write
    input      [7:0]  D_IN,           // From CPU / RAM read bus during DMA
    output reg [7:0]  D_OUT,          // To CPU / RAM write bus during DMA
    output reg        DMA,
    output reg [15:0] DMA_ADDR,
    output reg [7:0]  DMA_BANK,
    output reg        DMA_BANK_EN,
    output reg        DMA_WE,
    output     [31:0] sector,         // 32-bit LBA sector number
    output reg [3:0]  sd_rd,
    output reg [3:0]  sd_wr,
    input      [3:0]  img_mounted,
    input             img_readonly,
    input      [63:0] img_size,
    input      [8:0]  hps_ram_addr,
    input      [7:0]  ram_di,
    output reg [7:0]  ram_do,
    input             ram_we,
    input      [3:0]  sd_ack
);

    wire [7:0] sector_dout;
    wire [7:0] rom_dout;
    wire [7:0] sector_dma_q;

    // ProDOS & SmartPort error/command constants
    localparam PRODOS_COMMAND_STATUS  = 8'h00;
    localparam PRODOS_COMMAND_READ    = 8'h01;
    localparam PRODOS_COMMAND_WRITE   = 8'h02;
    localparam PRODOS_COMMAND_FORMAT  = 8'h03;

    localparam ERR_OK                 = 8'h00;
    localparam ERR_BADCMD             = 8'h01;
    localparam ERR_BADPCNT            = 8'h04;
    localparam ERR_BADUNIT            = 8'h11;
    localparam ERR_BADCTL             = 8'h21;
    localparam PRODOS_STATUS_IO_ERR   = 8'h27;
    localparam PRODOS_STATUS_NO_DEVICE= 8'h28;
    localparam PRODOS_STATUS_PROTECT  = 8'h2B;
    localparam ERR_BADBLOCK           = 8'h2D;
    localparam ERR_OFFLINE            = 8'h2F;

    // Interface registers (names kept for sim_main.cpp forensics)
    reg [7:0]  reg_status;
    reg [7:0]  reg_command;
    reg [7:0]  reg_unit;
    reg [7:0]  reg_mem_l;
    reg [7:0]  reg_mem_h;
    reg [7:0]  reg_block_l;
    reg [7:0]  reg_block_h;
    reg [7:0]  reg_block_2;
    reg [7:0]  reg_block_3;

    wire [31:0] req_sector = {reg_block_3, reg_block_2, reg_block_h, reg_block_l};

    // Per-unit mount state, write-protect flag, hot-swap disk_switched latch,
    // physical SD backing index, LBA partition offset, and 32-bit block count
    reg [3:0]  hdd_mounted      = 4'b0000;
    reg [3:0]  hdd_ever_mounted = 4'b0000;
    reg [3:0]  hdd_switched     = 4'b0000;
    reg [3:0]  hdd_protect      = 4'b0000;
    reg [3:0]  hdd_is_child     = 4'b0000;
    reg [1:0]  hdd_phys_sd[0:3];
    reg [31:0] hdd_lba_base[0:3];
    reg [31:0] hdd_blocks[0:3];
    reg [3:0]  apm_scan_pend    = 4'b0000;

    initial begin
        hdd_phys_sd[0]    = 2'd0;  hdd_phys_sd[1]    = 2'd1;
        hdd_phys_sd[2]    = 2'd2;  hdd_phys_sd[3]    = 2'd3;
        hdd_lba_base[0]   = 32'd0; hdd_lba_base[1]   = 32'd0;
        hdd_lba_base[2]   = 32'd0; hdd_lba_base[3]   = 32'd0;
        hdd_blocks[0]     = 32'd0; hdd_blocks[1]     = 32'd0;
        hdd_blocks[2]     = 32'd0; hdd_blocks[3]     = 32'd0;
    end

    // Mount-time APM / ISO-9660 scanner state
    reg        apm_active     = 1'b0;
    reg [1:0]  apm_unit       = 2'd0;
    reg [31:0] apm_lba        = 32'd0;
    reg [1:0]  apm_phase      = 2'd0;
    reg [1:0]  apm_scale_sh   = 2'd0;
    reg        apm_tried_512  = 1'b0;
    reg        apm_saw_ack    = 1'b0;
    reg [6:0]  apm_idx        = 7'd1;
    reg [6:0]  apm_max_idx    = 7'd1;
    reg [2:0]  apm_ncand      = 3'd0;
    reg [2:0]  apm_nprodos    = 3'd0;
    reg [31:0] apm_cand_start[0:3];
    reg [31:0] apm_cand_cnt[0:3];
    reg        apm_commit_stb = 1'b0;
    reg        apm_iso_ro_stb = 1'b0;
    reg        apm_done_stb   = 1'b0;

    wire [1:0] active_lba_unit = (dma_state == ST_IDLE) ? prodos_unit : dma_unit;
    assign sector = apm_active ? apm_lba : (hdd_lba_base[active_lba_unit] + req_sector);

    wire sp_clr_switched = (!RESET) && (
        (dma_state == ST_SP_RESP && phi0 && ((sp_idx + 5'd1) == sp_resp_len) && (sp_unit != 8'h00) && (sp_code == 8'h00)) ||
        (dma_state == ST_SP_EXEC && (sp_unit != 8'h00) && (sp_unit <= {5'd0, sp_num_devices}) &&
         (sp_cmd_base == 6'd1 || sp_cmd_base == 6'd2 || sp_cmd_base == 6'd3 || sp_cmd_base == 6'd5))
    );

    integer mi, ci;
    reg [2:0]  apm_alloc_idx;
    reg [3:0]  img_mounted_d = 4'b0000;
    wire [3:0] img_mount_stb = img_mounted & ~img_mounted_d;
    always @(posedge CLK_14M) begin
        img_mounted_d <= img_mounted;
        if (sp_clr_switched)
            hdd_switched[sp_u] <= 1'b0;

        if (apm_done_stb)
            apm_scan_pend[apm_unit] <= 1'b0;

        if (apm_iso_ro_stb)
            hdd_protect[apm_unit] <= 1'b1;

        if (apm_commit_stb && (apm_ncand != 3'd0) && hdd_mounted[apm_unit]) begin
            hdd_protect[apm_unit]  <= 1'b1;
            hdd_lba_base[apm_unit] <= apm_cand_start[0];
            hdd_blocks[apm_unit]   <= apm_cand_cnt[0];
            apm_alloc_idx = 3'd1;
            for (ci = 0; ci < 4; ci = ci + 1) begin
                if ((ci[1:0] != apm_unit) && !hdd_mounted[ci] && (apm_alloc_idx < apm_ncand)) begin
                    hdd_mounted[ci]      <= 1'b1;
                    hdd_protect[ci]      <= 1'b1;
                    hdd_is_child[ci]     <= 1'b1;
                    hdd_phys_sd[ci]      <= apm_unit;
                    hdd_lba_base[ci]     <= apm_cand_start[apm_alloc_idx[1:0]];
                    hdd_blocks[ci]       <= apm_cand_cnt[apm_alloc_idx[1:0]];
                    if (hdd_ever_mounted[ci])
                        hdd_switched[ci] <= 1'b1;
                    hdd_ever_mounted[ci] <= 1'b1;
                    apm_alloc_idx = apm_alloc_idx + 3'd1;
                end
            end
        end

        for (mi = 0; mi < 4; mi = mi + 1) begin
            if (img_mount_stb[mi]) begin
                for (ci = 0; ci < 4; ci = ci + 1) begin
                    if ((ci != mi) && hdd_is_child[ci] && (hdd_phys_sd[ci] == mi[1:0])) begin
                        hdd_mounted[ci]  <= 1'b0;
                        hdd_protect[ci]  <= 1'b0;
                        hdd_is_child[ci] <= 1'b0;
                        hdd_phys_sd[ci]  <= ci[1:0];
                        hdd_lba_base[ci] <= 32'd0;
                        hdd_blocks[ci]   <= 32'd0;
                        if (hdd_ever_mounted[ci])
                            hdd_switched[ci] <= 1'b1;
                    end
                end
                hdd_mounted[mi]      <= (img_size[63:9] != 55'd0);
                hdd_protect[mi]      <= img_readonly;
                hdd_is_child[mi]     <= 1'b0;
                hdd_phys_sd[mi]      <= mi[1:0];
                hdd_lba_base[mi]     <= 32'd0;
                hdd_blocks[mi]       <= (|img_size[63:41]) ? 32'hFFFF_FFFF : img_size[40:9];
                apm_scan_pend[mi]    <= (img_size[63:10] != 54'd0);
                if (hdd_ever_mounted[mi])
                    hdd_switched[mi] <= 1'b1;
                hdd_ever_mounted[mi] <= 1'b1;
            end
        end
    end

    // Direct/ProDOS unit selection:
    // - Standard ProDOS unit byte ($70 / $F0 / $00 / $80): bit 2 is 0 -> bit 7 selects unit 0..1
    // - Explicit 4-unit direct mode: bit 2 = 1 ($04..$07) -> bits [1:0] select unit 0..3
    wire [1:0] prodos_unit = reg_unit[2] ? reg_unit[1:0] : {1'b0, reg_unit[7]};
    wire       current_unit_mounted = hdd_mounted[prodos_unit];
    wire       current_unit_protect = hdd_protect[prodos_unit];
    wire       any_unit_mounted     = |hdd_mounted;
    wire [31:0] active_u_blocks;
    wire        active_blk_ok;

    wire [15:0] prodos_blocks = !current_unit_mounted ? 16'h0000 :
                                (|active_u_blocks[31:16]) ? 16'hFFFF :
                                active_u_blocks[15:0];

    wire prodos_blk_ok = active_blk_ok;

    reg [7:0] prodos_exec_err;
    always @(*) begin
        case (reg_command)
            PRODOS_COMMAND_STATUS:
                prodos_exec_err = current_unit_mounted ? ERR_OK : PRODOS_STATUS_NO_DEVICE;
            PRODOS_COMMAND_READ:
                prodos_exec_err = !current_unit_mounted ? PRODOS_STATUS_NO_DEVICE :
                                  !prodos_blk_ok        ? PRODOS_STATUS_IO_ERR    : ERR_OK;
            PRODOS_COMMAND_WRITE:
                prodos_exec_err = !current_unit_mounted ? PRODOS_STATUS_NO_DEVICE :
                                  current_unit_protect  ? PRODOS_STATUS_PROTECT   :
                                  !prodos_blk_ok        ? PRODOS_STATUS_IO_ERR    : ERR_OK;
            PRODOS_COMMAND_FORMAT:
                prodos_exec_err = !current_unit_mounted ? PRODOS_STATUS_NO_DEVICE :
                                  current_unit_protect  ? PRODOS_STATUS_PROTECT   : ERR_OK;
            default:
                prodos_exec_err = PRODOS_STATUS_IO_ERR;
        endcase
    end

    // Highest mounted SmartPort unit (1..4, or 0 if none). Allows sparse mounts
    // (e.g. Unit 2 mounted while Unit 1 is offline) to enumerate cleanly in GS/OS.
    wire [2:0] sp_num_devices = hdd_mounted[3] ? 3'd4 :
                                hdd_mounted[2] ? 3'd3 :
                                hdd_mounted[1] ? 3'd2 :
                                hdd_mounted[0] ? 3'd1 : 3'd0;

    // DMA & Hardware SmartPort state machine
    // Note: ST_IDLE=0 and ST_RD_ACK=1 match sim_main.cpp HDD_READLOG probes.
    localparam [3:0]
        ST_IDLE        = 4'd0,
        ST_RD_ACK      = 4'd1,
        ST_RD_HPS      = 4'd2,
        ST_RD_A2       = 4'd3,
        ST_WR_PRE      = 4'd4,
        ST_WR_A2       = 4'd5,
        ST_WR_ACK      = 4'd6,
        ST_WR_HPS      = 4'd7,
        ST_SP_HDR_PRE  = 4'd8,
        ST_SP_HDR      = 4'd9,
        ST_SP_PARM_PRE = 4'd10,
        ST_SP_PARM     = 4'd11,
        ST_SP_EXEC     = 4'd12,
        ST_SP_RESP     = 4'd13,
        ST_APM_ACK     = 4'd14,
        ST_APM_EVAL    = 4'd15;

    reg [3:0]  dma_state;
    reg [1:0]  dma_unit;
    reg [8:0]  a2_ram_addr;

    // SmartPort engine registers
    reg        sp_mode_active;
    reg [7:0]  sp_dma_bank;
    reg [15:0] sp_dma_addr;
    reg [4:0]  sp_idx;
    reg [4:0]  sp_resp_len;
    reg [7:0]  sp_cmd;
    reg [15:0] sp_parm_ptr;
    reg [7:0]  sp_parm_bank;
    reg [7:0]  sp_unit;
    reg [15:0] sp_buf_ptr;
    reg [7:0]  sp_buf_bank;
    reg [7:0]  sp_code;
    reg [7:0]  sp_ret_l;
    reg [7:0]  sp_ret_h;
    reg [15:0] sp_cnt;
    reg [7:0]  sp_err;

    wire       sp_ext      = sp_cmd[6];
    wire [5:0] sp_cmd_base = sp_cmd[5:0];
    wire [1:0] sp_u        = sp_unit[1:0] - 2'd1;

    wire [7:0] sp_expected_pcount = (sp_cmd_base == 6'd3 || sp_cmd_base == 6'd5) ? 8'h01 : 8'h03;
    wire [4:0] sp_parm_last = (sp_cmd_base == 6'd3 || sp_cmd_base == 6'd5) ? 5'd1 :
                              (sp_cmd_base == 6'd0 || sp_cmd_base == 6'd4) ? (sp_ext ? 5'd6 : 5'd4) :
                              (sp_ext ? 5'd9 : 5'd6);

    // Shared 4:1x32b unit block-count mux across APM scan, SmartPort, and ProDOS
    wire [1:0]  active_query_u  = apm_active ? apm_unit : (sp_mode_active ? sp_u : prodos_unit);
    assign      active_u_blocks = hdd_blocks[active_query_u];
    assign      active_blk_ok   = (req_sector < active_u_blocks);

    // SmartPort STATUS / DIB response byte generator
    wire        sp_u_mounted  = hdd_mounted[sp_u];
    wire        sp_u_protect  = hdd_protect[sp_u];
    wire [31:0] sp_u_blocks   = sp_u_mounted ? active_u_blocks : 32'd0;
    wire [23:0] sp_u_blk24    = (|sp_u_blocks[31:24]) ? 24'hFF_FFFF : sp_u_blocks[23:0];
    // General status: b7=block, b6=write, b5=read, b4=online, b3=fmt, b2=write_protected, b0=disk_switched
    wire [7:0]  sp_u_gen_stat = {3'b111, sp_u_mounted, 1'b1, (sp_u_mounted & sp_u_protect), 1'b0, hdd_switched[sp_u]};
    wire [4:0]  sp_dib_off    = sp_idx - (sp_ext ? 5'd5 : 5'd4);

    reg [7:0] sp_dib_tail_byte;
    always @(*) begin
        case (sp_dib_off)
            5'd0:  sp_dib_tail_byte = 8'h08; // ID string length = 8 ("HARDDISK")
            5'd1:  sp_dib_tail_byte = "H";
            5'd2:  sp_dib_tail_byte = "A";
            5'd3:  sp_dib_tail_byte = "R";
            5'd4:  sp_dib_tail_byte = "D";
            5'd5:  sp_dib_tail_byte = "D";
            5'd6:  sp_dib_tail_byte = "I";
            5'd7:  sp_dib_tail_byte = "S";
            5'd8:  sp_dib_tail_byte = "K";
            5'd9, 5'd10, 5'd11, 5'd12,
            5'd13, 5'd14, 5'd15, 5'd16: sp_dib_tail_byte = " ";
            5'd17: sp_dib_tail_byte = 8'h02; // Device Type: Hard Disk ($02)
            5'd18: sp_dib_tail_byte = 8'h20; // Subtype: Fixed Hard Disk, Extended SmartPort ($20)
            5'd19: sp_dib_tail_byte = 8'h00; // Version $0100 low
            5'd20: sp_dib_tail_byte = 8'h01; // Version $0100 high
            default: sp_dib_tail_byte = 8'h00;
        endcase
    end

    reg [7:0] sp_resp_byte;
    always @(*) begin
        if (sp_unit == 8'h00) begin
            sp_resp_byte = (sp_idx == 5'd0) ? {5'd0, sp_num_devices} : 8'h00;
        end else if (!sp_ext) begin
            case (sp_idx)
                5'd0: sp_resp_byte = sp_u_gen_stat;
                5'd1: sp_resp_byte = sp_u_blk24[7:0];
                5'd2: sp_resp_byte = sp_u_blk24[15:8];
                5'd3: sp_resp_byte = sp_u_blk24[23:16];
                default: sp_resp_byte = sp_dib_tail_byte;
            endcase
        end else begin
            case (sp_idx)
                5'd0: sp_resp_byte = sp_u_gen_stat;
                5'd1: sp_resp_byte = sp_u_blocks[7:0];
                5'd2: sp_resp_byte = sp_u_blocks[15:8];
                5'd3: sp_resp_byte = sp_u_blocks[23:16];
                5'd4: sp_resp_byte = sp_u_blocks[31:24];
                default: sp_resp_byte = sp_dib_tail_byte;
            endcase
        end
    end

    // DMA address generation
    wire [23:0] sp_linear_buf = {sp_dma_bank, sp_dma_addr} + {15'd0, a2_ram_addr};
    wire [15:0] std_wrap_buf  = (sp_mode_active ? sp_dma_addr : {reg_mem_h, reg_mem_l}) + {7'd0, a2_ram_addr};

    always @(*) begin
        if (dma_state == ST_SP_HDR_PRE || dma_state == ST_SP_HDR) begin
            // Inline call header right after JSR $C70D always lives in caller PBR (sp_dma_bank)
            DMA_BANK    = sp_dma_bank;
            DMA_ADDR    = sp_dma_addr;
            DMA_BANK_EN = 1'b1;
        end else if (dma_state >= ST_SP_PARM_PRE) begin
            // Extended SmartPort uses explicit 24-bit pointers; Standard 16-bit SmartPort honors DMAREG ($C037)
            DMA_BANK    = sp_dma_bank;
            DMA_ADDR    = sp_dma_addr;
            DMA_BANK_EN = sp_ext;
        end else if (sp_mode_active) begin
            DMA_BANK    = sp_ext ? sp_linear_buf[23:16] : 8'h00;
            DMA_ADDR    = sp_ext ? sp_linear_buf[15:0]  : std_wrap_buf;
            DMA_BANK_EN = sp_ext;
        end else begin
            DMA_BANK    = 8'h00;
            DMA_ADDR    = std_wrap_buf;
            DMA_BANK_EN = 1'b0;
        end
    end

    // Combinational data output path
    always @(*) begin
        if (DMA && DMA_WE) begin
            D_OUT = (dma_state == ST_SP_RESP) ? sp_resp_byte : sector_dout;
        end else if (DEVICE_SELECT && RD) begin
            case (A[3:0])
                4'h0: D_OUT = prodos_exec_err;
                4'h1: D_OUT = reg_status;
                4'h2: D_OUT = reg_command;
                4'h3: D_OUT = reg_unit;
                4'h4: D_OUT = reg_mem_l;
                4'h5: D_OUT = reg_mem_h;
                4'h6: D_OUT = reg_block_l;
                4'h7: D_OUT = reg_block_h;
                4'h9: D_OUT = prodos_blocks[7:0];
                4'hA: D_OUT = prodos_blocks[15:8];
                4'hB: D_OUT = sp_ret_l;
                4'hC: D_OUT = sp_ret_h;
                4'hD: D_OUT = sp_cnt[7:0];
                4'hE: D_OUT = sp_cnt[15:8];
                4'hF: D_OUT = sp_err;
                default: D_OUT = 8'hFF;
            endcase
        end else if (IO_SELECT && RD) begin
            D_OUT = any_unit_mounted ? rom_dout : 8'hFF;
        end else begin
            D_OUT = 8'hFF;
        end
    end

    wire a2_ram_we = (dma_state == ST_WR_A2);
    wire [1:0] dma_phys_sd = hdd_phys_sd[dma_unit];

    // In-flight APM / ISO-9660 sector byte snooper (zero extra BRAM)
    reg [7:0]  snoop_b0, snoop_b1, snoop_b2, snoop_b3;
    reg [31:0] snoop_map_cnt;
    reg [31:0] snoop_pstart;
    reg [31:0] snoop_pcnt;
    reg        snoop_prodos_ok;
    reg        snoop_hfs_ok;
    reg        snoop_cd001_ok;

    wire [7:0] ram_di_up = (ram_di >= "a" && ram_di <= "z") ? (ram_di & 8'hDF) : ram_di;
    wire [3:0] ptype_off = hps_ram_addr[3:0]; // valid for hps_ram_addr 48..60 (9'h030..9'h03C)
    reg  [7:0] exp_prodos_ch;
    reg  [7:0] exp_hfs_ch;
    always @(*) begin
        case (ptype_off)
            4'd0:  begin exp_prodos_ch = "A"; exp_hfs_ch = "A"; end
            4'd1:  begin exp_prodos_ch = "P"; exp_hfs_ch = "P"; end
            4'd2:  begin exp_prodos_ch = "P"; exp_hfs_ch = "P"; end
            4'd3:  begin exp_prodos_ch = "L"; exp_hfs_ch = "L"; end
            4'd4:  begin exp_prodos_ch = "E"; exp_hfs_ch = "E"; end
            4'd5:  begin exp_prodos_ch = "_"; exp_hfs_ch = "_"; end
            4'd6:  begin exp_prodos_ch = "P"; exp_hfs_ch = "H"; end
            4'd7:  begin exp_prodos_ch = "R"; exp_hfs_ch = "F"; end
            4'd8:  begin exp_prodos_ch = "O"; exp_hfs_ch = "S"; end
            4'd9:  begin exp_prodos_ch = "D"; exp_hfs_ch = 8'h00; end
            4'd10: begin exp_prodos_ch = "O"; exp_hfs_ch = 8'h00; end
            4'd11: begin exp_prodos_ch = "S"; exp_hfs_ch = 8'h00; end
            default: begin exp_prodos_ch = 8'h00; exp_hfs_ch = 8'h00; end
        endcase
    end

    wire [1:0] apm_pick_u = apm_scan_pend[0] ? 2'd0 :
                            apm_scan_pend[1] ? 2'd1 :
                            apm_scan_pend[2] ? 2'd2 : 2'd3;
    wire [1:0] er_scale_sh = ({snoop_b0, snoop_b1} != 16'h4552) ? 2'd0 :
                             ({snoop_b2, snoop_b3} == 16'h0800) ? 2'd2 :
                             ({snoop_b2, snoop_b3} == 16'h0400) ? 2'd1 : 2'd0;
    wire [33:0] apm_scaled_start = (apm_scale_sh == 2'd2) ? {snoop_pstart, 2'b00} :
                                   (apm_scale_sh == 2'd1) ? {1'b0, snoop_pstart, 1'b0} :
                                                            {2'b00, snoop_pstart};
    wire [33:0] apm_scaled_cnt   = (apm_scale_sh == 2'd2) ? {snoop_pcnt, 2'b00} :
                                   (apm_scale_sh == 2'd1) ? {1'b0, snoop_pcnt, 1'b0} :
                                                            {2'b00, snoop_pcnt};
    wire [32:0] apm_raw_end      = {1'b0, snoop_pstart} + {1'b0, snoop_pcnt};
    wire [34:0] apm_scaled_end   = (apm_scale_sh == 2'd2) ? {apm_raw_end, 2'b00} :
                                   (apm_scale_sh == 2'd1) ? {1'b0, apm_raw_end, 1'b0} :
                                                            {2'b00, apm_raw_end};
    wire        apm_part_fit     = (snoop_pcnt != 32'd0) &&
                                   (apm_scaled_start[33:32] == 2'b00) &&
                                   (apm_scaled_cnt[33:32] == 2'b00) &&
                                   (apm_scaled_end <= {3'b000, active_u_blocks});
    wire        apm_entry_valid  = ({snoop_b0, snoop_b1} == 16'h504D) &&
                                   (snoop_prodos_ok || snoop_hfs_ok) && apm_part_fit;
    wire [6:0]  apm_idx_p1       = apm_idx + 7'd1;
    wire [31:0] apm_next_lba     = (apm_scale_sh == 2'd2) ? {23'd0, apm_idx_p1, 2'b00} :
                                   (apm_scale_sh == 2'd1) ? {24'd0, apm_idx_p1, 1'b0} :
                                                            {25'd0, apm_idx_p1};

    // Unified synchronous control & DMA engine
    always @(posedge CLK_14M) begin
        apm_commit_stb <= 1'b0;
        apm_iso_ro_stb <= 1'b0;
        apm_done_stb   <= 1'b0;

        if (apm_active && ram_we) begin
            case (hps_ram_addr)
                9'd0: begin
                    snoop_b0        <= ram_di;
                    snoop_prodos_ok <= 1'b1;
                    snoop_hfs_ok    <= 1'b1;
                    snoop_cd001_ok  <= (ram_di == 8'h01);
                end
                9'd1:  begin snoop_b1 <= ram_di; if (ram_di != "C") snoop_cd001_ok <= 1'b0; end
                9'd2:  begin snoop_b2 <= ram_di; if (ram_di != "D") snoop_cd001_ok <= 1'b0; end
                9'd3:  begin snoop_b3 <= ram_di; if (ram_di != "0") snoop_cd001_ok <= 1'b0; end
                9'd4:  begin snoop_map_cnt[31:24] <= ram_di; if (ram_di != "0") snoop_cd001_ok <= 1'b0; end
                9'd5:  begin snoop_map_cnt[23:16] <= ram_di; if (ram_di != "1") snoop_cd001_ok <= 1'b0; end
                9'd6:  snoop_map_cnt[15:8]  <= ram_di;
                9'd7:  snoop_map_cnt[7:0]   <= ram_di;
                9'd8:  snoop_pstart[31:24]  <= ram_di;
                9'd9:  snoop_pstart[23:16]  <= ram_di;
                9'd10: snoop_pstart[15:8]   <= ram_di;
                9'd11: snoop_pstart[7:0]    <= ram_di;
                9'd12: snoop_pcnt[31:24]    <= ram_di;
                9'd13: snoop_pcnt[23:16]    <= ram_di;
                9'd14: snoop_pcnt[15:8]     <= ram_di;
                9'd15: snoop_pcnt[7:0]      <= ram_di;
                default: begin
                    if (hps_ram_addr >= 9'd48 && hps_ram_addr <= 9'd59) begin
                        if (ram_di_up != exp_prodos_ch) snoop_prodos_ok <= 1'b0;
                    end else if (hps_ram_addr == 9'd60) begin
                        if (ram_di != 8'h00 && ram_di != 8'h20) snoop_prodos_ok <= 1'b0;
                    end
                    if (hps_ram_addr >= 9'd48 && hps_ram_addr <= 9'd56) begin
                        if (ram_di_up != exp_hfs_ch) snoop_hfs_ok <= 1'b0;
                    end else if (hps_ram_addr == 9'd57) begin
                        if (ram_di != 8'h00 && ram_di != 8'h20) snoop_hfs_ok <= 1'b0;
                    end
                end
            endcase
        end

        if (RESET) begin
            dma_state      <= ST_IDLE;
            dma_unit       <= 2'd0;
            a2_ram_addr    <= 9'd0;
            sd_rd          <= 4'b0000;
            sd_wr          <= 4'b0000;
            DMA            <= 1'b0;
            DMA_WE         <= 1'b0;
            apm_active     <= 1'b0;
            apm_saw_ack    <= 1'b0;
            sp_mode_active <= 1'b0;
            sp_dma_bank    <= 8'h00;
            sp_dma_addr    <= 16'h0000;
            sp_idx         <= 5'd0;
            sp_resp_len    <= 5'd0;
            sp_cmd         <= 8'h00;
            sp_parm_ptr    <= 16'h0000;
            sp_parm_bank   <= 8'h00;
            sp_unit        <= 8'h00;
            sp_buf_ptr     <= 16'h0000;
            sp_buf_bank    <= 8'h00;
            sp_code        <= 8'h00;
            sp_ret_l       <= 8'h00;
            sp_ret_h       <= 8'h00;
            sp_cnt         <= 16'h0000;
            sp_err         <= 8'h00;
            reg_status     <= 8'h00;
            reg_command    <= 8'h00;
            reg_unit       <= 8'h00;
            reg_mem_l      <= 8'h00;
            reg_mem_h      <= 8'h00;
            reg_block_l    <= 8'h00;
            reg_block_h    <= 8'h00;
            reg_block_2    <= 8'h00;
            reg_block_3    <= 8'h00;
        end else begin
            case (dma_state)
                ST_IDLE: begin
                    if (apm_done_stb) begin
                        DMA <= 1'b0;
                    end else if ((apm_scan_pend != 4'b0000) && (sd_ack == 4'b0000)) begin
                        if (!hdd_mounted[apm_pick_u]) begin
                            apm_unit     <= apm_pick_u;
                            apm_done_stb <= 1'b1;
                        end else begin
                            apm_unit        <= apm_pick_u;
                            apm_active      <= 1'b1;
                            apm_phase       <= 2'd0;
                            apm_lba         <= 32'd0;
                            apm_scale_sh    <= 2'd0;
                            apm_tried_512   <= 1'b0;
                            apm_saw_ack     <= 1'b0;
                            apm_idx         <= 7'd1;
                            apm_max_idx     <= 7'd1;
                            apm_ncand       <= 3'd0;
                            apm_nprodos     <= 3'd0;
                            snoop_b0        <= 8'h00;
                            snoop_b1        <= 8'h00;
                            snoop_prodos_ok <= 1'b0;
                            snoop_hfs_ok    <= 1'b0;
                            snoop_cd001_ok  <= 1'b0;
                            DMA             <= (IO_SELECT || DEVICE_SELECT);
                            DMA_WE          <= 1'b0;
                            sd_rd[apm_pick_u] <= 1'b1;
                            dma_state       <= ST_APM_ACK;
                        end
                    end else if (phi0 && DEVICE_SELECT) begin
                        if (RD) begin
                            if (A[3:0] == 4'h0) begin
                                if (prodos_exec_err == ERR_OK) begin
                                    if (reg_command == PRODOS_COMMAND_READ) begin
                                        dma_unit       <= prodos_unit;
                                        sp_mode_active <= 1'b0;
                                        a2_ram_addr    <= 9'd0;
                                        DMA            <= 1'b1;
                                        DMA_WE         <= 1'b0;
                                        sd_rd[hdd_phys_sd[prodos_unit]] <= 1'b1;
                                        reg_status     <= 8'h80;
                                        dma_state      <= ST_RD_ACK;
                                    end else if (reg_command == PRODOS_COMMAND_WRITE) begin
                                        dma_unit       <= prodos_unit;
                                        sp_mode_active <= 1'b0;
                                        a2_ram_addr    <= 9'd0;
                                        DMA            <= 1'b1;
                                        DMA_WE         <= 1'b0;
                                        reg_status     <= 8'h80;
                                        dma_state      <= ST_WR_PRE;
                                    end else begin
                                        reg_status     <= 8'h00;
                                    end
                                end else begin
                                    reg_status <= 8'h01;
                                end
                            end
                        end else begin
                            // CPU write to $C0F0-$C0FF
                            case (A[3:0])
                                4'h1: ; // status is read-only (ignore RMW writes)
                                4'h2: begin
                                    reg_command <= D_IN;
                                    reg_block_2 <= 8'h00;
                                    reg_block_3 <= 8'h00;
                                    reg_status  <= (D_IN == PRODOS_COMMAND_READ || D_IN == PRODOS_COMMAND_WRITE) ? 8'h80 : 8'h00;
                                end
                                4'h3: reg_unit    <= D_IN;
                                4'h4: reg_mem_l   <= D_IN;
                                4'h5: reg_mem_h   <= D_IN;
                                4'h6: reg_block_l <= D_IN;
                                4'h7: reg_block_h <= D_IN;
                                4'hB: reg_block_2 <= D_IN;
                                4'hC: reg_block_3 <= D_IN;
                                4'hF: begin
                                    // Trigger Hardware SmartPort DMA Engine
                                    sp_mode_active <= 1'b1;
                                    sp_dma_bank    <= reg_unit;
                                    sp_dma_addr    <= {reg_mem_h, reg_mem_l} + 16'd1;
                                    sp_idx         <= 5'd0;
                                    sp_cnt         <= 16'h0000;
                                    sp_err         <= ERR_OK;
                                    reg_status     <= 8'h80;
                                    DMA            <= 1'b1;
                                    DMA_WE         <= 1'b0;
                                    dma_state      <= ST_SP_HDR_PRE;
                                end
                                default: ;
                            endcase
                        end
                    end
                end

                // --- Sector Read: HPS -> sector_ram -> Apple IIgs RAM ---
                ST_RD_ACK: begin
                    if (sd_ack[dma_phys_sd]) begin
                        sd_rd[dma_phys_sd] <= 1'b0;
                        a2_ram_addr        <= 9'd0;
                        dma_state          <= ST_RD_HPS;
                    end
                end
                ST_RD_HPS: begin
                    if (!sd_ack[dma_phys_sd] && phi0) begin
                        a2_ram_addr <= 9'd0;
                        DMA_WE      <= 1'b1;
                        dma_state   <= ST_RD_A2;
                    end
                end
                ST_RD_A2: begin
                    if (phi0) begin
                        a2_ram_addr <= a2_ram_addr + 9'd1;
                        if (a2_ram_addr == 9'd511) begin
                            DMA            <= 1'b0;
                            DMA_WE         <= 1'b0;
                            sp_mode_active <= 1'b0;
                            reg_status     <= 8'h00;
                            dma_state      <= ST_IDLE;
                        end
                    end
                end

                // --- Sector Write: Apple IIgs RAM -> sector_ram -> HPS ---
                ST_WR_PRE: begin
                    if (phi0) begin
                        a2_ram_addr <= 9'd0;
                        dma_state   <= ST_WR_A2;
                    end
                end
                ST_WR_A2: begin
                    if (phi0) begin
                        a2_ram_addr <= a2_ram_addr + 9'd1;
                        if (a2_ram_addr == 9'd511) begin
                            sd_wr[dma_phys_sd] <= 1'b1;
                            dma_state          <= ST_WR_ACK;
                        end
                    end
                end
                ST_WR_ACK: begin
                    if (sd_ack[dma_phys_sd]) begin
                        sd_wr[dma_phys_sd] <= 1'b0;
                        dma_state          <= ST_WR_HPS;
                    end
                end
                ST_WR_HPS: begin
                    if (!sd_ack[dma_phys_sd] && phi0) begin
                        DMA            <= 1'b0;
                        sp_mode_active <= 1'b0;
                        reg_status     <= 8'h00;
                        dma_state      <= ST_IDLE;
                    end
                end

                // --- SmartPort Inline Header Fetch (3 bytes Std, 5 bytes Ext) ---
                ST_SP_HDR_PRE: begin
                    if (phi0) dma_state <= ST_SP_HDR;
                end
                ST_SP_HDR: begin
                    if (phi0) begin
                        sp_dma_addr <= sp_dma_addr + 16'd1;
                        sp_idx      <= sp_idx + 5'd1;
                        case (sp_idx)
                            5'd0: begin
                                sp_cmd <= D_IN;
                                {sp_ret_h, sp_ret_l} <= {reg_mem_h, reg_mem_l} + (D_IN[6] ? 16'd5 : 16'd3);
                            end
                            5'd1: sp_parm_ptr[7:0] <= D_IN;
                            5'd2: begin
                                sp_parm_ptr[15:8] <= D_IN;
                                if (!sp_ext) begin
                                    if (sp_cmd[7] || (sp_cmd_base > 6'd5)) begin
                                        sp_err         <= ERR_BADCMD;
                                        reg_status     <= 8'h01;
                                        DMA            <= 1'b0;
                                        sp_mode_active <= 1'b0;
                                        dma_state      <= ST_IDLE;
                                    end else begin
                                        sp_parm_bank <= 8'h00;
                                        sp_dma_bank  <= 8'h00;
                                        sp_dma_addr  <= {D_IN, sp_parm_ptr[7:0]};
                                        sp_idx       <= 5'd0;
                                        dma_state    <= ST_SP_PARM_PRE;
                                    end
                                end
                            end
                            5'd3: sp_parm_bank <= D_IN;
                            5'd4: begin
                                if (sp_cmd[7] || (sp_cmd_base > 6'd5)) begin
                                    sp_err         <= ERR_BADCMD;
                                    reg_status     <= 8'h01;
                                    DMA            <= 1'b0;
                                    sp_mode_active <= 1'b0;
                                    dma_state      <= ST_IDLE;
                                end else begin
                                    sp_dma_bank <= sp_parm_bank;
                                    sp_dma_addr <= sp_parm_ptr;
                                    sp_idx      <= 5'd0;
                                    dma_state   <= ST_SP_PARM_PRE;
                                end
                            end
                            default: ;
                        endcase
                    end
                end

                // --- SmartPort Parameter List Fetch ---
                ST_SP_PARM_PRE: begin
                    if (phi0) dma_state <= ST_SP_PARM;
                end
                ST_SP_PARM: begin
                    if (phi0) begin
                        if (sp_ext)
                            {sp_dma_bank, sp_dma_addr} <= {sp_dma_bank, sp_dma_addr} + 24'd1;
                        else
                            sp_dma_addr <= sp_dma_addr + 16'd1;

                        if (sp_idx == 5'd0 && D_IN != sp_expected_pcount) begin
                            sp_err         <= ERR_BADPCNT;
                            reg_status     <= 8'h01;
                            DMA            <= 1'b0;
                            sp_mode_active <= 1'b0;
                            dma_state      <= ST_IDLE;
                        end else begin
                            if (!sp_ext) begin
                                case (sp_idx)
                                    5'd1: sp_unit         <= D_IN;
                                    5'd2: begin sp_buf_ptr[7:0] <= D_IN; sp_buf_bank <= 8'h00; end
                                    5'd3: sp_buf_ptr[15:8]<= D_IN;
                                    5'd4: begin sp_code <= D_IN; reg_block_l <= D_IN; reg_block_3 <= 8'h00; end
                                    5'd5: reg_block_h     <= D_IN;
                                    5'd6: reg_block_2     <= D_IN;
                                    default: ;
                                endcase
                            end else begin
                                case (sp_idx)
                                    5'd1: sp_unit         <= D_IN;
                                    5'd2: sp_buf_ptr[7:0] <= D_IN;
                                    5'd3: sp_buf_ptr[15:8]<= D_IN;
                                    5'd4: sp_buf_bank    <= D_IN;
                                    5'd6: begin sp_code <= D_IN; reg_block_l <= D_IN; end
                                    5'd7: reg_block_h     <= D_IN;
                                    5'd8: reg_block_2     <= D_IN;
                                    5'd9: reg_block_3     <= D_IN;
                                    default: ;
                                endcase
                            end

                            if (sp_idx == sp_parm_last) begin
                                dma_state <= ST_SP_EXEC;
                            end else begin
                                sp_idx <= sp_idx + 5'd1;
                            end
                        end
                    end
                end

                // --- SmartPort Validate & Dispatch ---
                ST_SP_EXEC: begin
                    if (sp_unit == 8'h00) begin
                        case (sp_cmd_base)
                            6'd0: begin // STATUS on controller (unit 0)
                                if (sp_code == 8'h00) begin
                                    sp_dma_bank <= sp_buf_bank;
                                    sp_dma_addr <= sp_buf_ptr;
                                    sp_idx      <= 5'd0;
                                    sp_resp_len <= 5'd8;
                                    sp_cnt      <= 16'd8;
                                    DMA_WE      <= 1'b1;
                                    dma_state   <= ST_SP_RESP;
                                end else begin
                                    sp_err <= ERR_BADCTL; reg_status <= 8'h01;
                                    DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                                end
                            end
                            6'd4: begin // CONTROL on unit 0
                                if (sp_code == 8'h00) begin
                                    sp_err <= ERR_OK; reg_status <= 8'h00;
                                end else begin
                                    sp_err <= ERR_BADCTL; reg_status <= 8'h01;
                                end
                                DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                            end
                            6'd5: begin // INIT on unit 0
                                sp_err <= ERR_OK; reg_status <= 8'h00;
                                DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                            end
                            default: begin // READ/WRITE/FORMAT invalid on unit 0
                                sp_err <= ERR_BADUNIT; reg_status <= 8'h01;
                                DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                            end
                        endcase
                    end else if (sp_unit > {5'd0, sp_num_devices}) begin
                        sp_err <= PRODOS_STATUS_NO_DEVICE; reg_status <= 8'h01;
                        DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                    end else begin
                        case (sp_cmd_base)
                            6'd0: begin // STATUS on unit 1..N
                                if (sp_code == 8'h00) begin
                                    sp_dma_bank <= sp_buf_bank;
                                    sp_dma_addr <= sp_buf_ptr;
                                    sp_idx      <= 5'd0;
                                    sp_resp_len <= sp_ext ? 5'd5 : 5'd4;
                                    sp_cnt      <= sp_ext ? 16'd5 : 16'd4;
                                    DMA_WE      <= 1'b1;
                                    dma_state   <= ST_SP_RESP;
                                end else if (sp_code == 8'h03) begin
                                    sp_dma_bank <= sp_buf_bank;
                                    sp_dma_addr <= sp_buf_ptr;
                                    sp_idx      <= 5'd0;
                                    sp_resp_len <= sp_ext ? 5'd26 : 5'd25;
                                    sp_cnt      <= sp_ext ? 16'd26 : 16'd25;
                                    DMA_WE      <= 1'b1;
                                    dma_state   <= ST_SP_RESP;
                                end else begin
                                    sp_err <= ERR_BADCTL; reg_status <= 8'h01;
                                    DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                                end
                            end
                            6'd1: begin // READ_BLOCK
                                if (!sp_u_mounted) begin
                                    sp_err <= ERR_OFFLINE; reg_status <= 8'h01;
                                    DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                                end else if (!active_blk_ok) begin
                                    sp_err <= ERR_BADBLOCK; reg_status <= 8'h01;
                                    DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                                end else begin
                                    dma_unit       <= sp_u;
                                    sp_dma_bank    <= sp_buf_bank;
                                    sp_dma_addr    <= sp_buf_ptr;
                                    a2_ram_addr    <= 9'd0;
                                    sp_cnt         <= 16'h0200;
                                    sd_rd[hdd_phys_sd[sp_u]] <= 1'b1;
                                    dma_state      <= ST_RD_ACK;
                                end
                            end
                            6'd2: begin // WRITE_BLOCK
                                if (!sp_u_mounted) begin
                                    sp_err <= ERR_OFFLINE; reg_status <= 8'h01;
                                    DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                                end else if (sp_u_protect) begin
                                    sp_err <= PRODOS_STATUS_PROTECT; reg_status <= 8'h01;
                                    DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                                end else if (!active_blk_ok) begin
                                    sp_err <= ERR_BADBLOCK; reg_status <= 8'h01;
                                    DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                                end else begin
                                    dma_unit       <= sp_u;
                                    sp_dma_bank    <= sp_buf_bank;
                                    sp_dma_addr    <= sp_buf_ptr;
                                    a2_ram_addr    <= 9'd0;
                                    sp_cnt         <= 16'h0200;
                                    dma_state      <= ST_WR_PRE;
                                end
                            end
                            6'd3: begin // FORMAT
                                if (!sp_u_mounted) begin
                                    sp_err <= ERR_OFFLINE; reg_status <= 8'h01;
                                end else if (sp_u_protect) begin
                                    sp_err <= PRODOS_STATUS_PROTECT; reg_status <= 8'h01;
                                end else begin
                                    sp_err <= ERR_OK; reg_status <= 8'h00;
                                end
                                DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                            end
                            6'd4: begin // CONTROL
                                if (sp_code == 8'h00) begin
                                    sp_err <= ERR_OK; reg_status <= 8'h00;
                                end else begin
                                    sp_err <= ERR_BADCTL; reg_status <= 8'h01;
                                end
                                DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                            end
                            6'd5: begin // INIT
                                sp_err <= ERR_OK; reg_status <= 8'h00;
                                DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                            end
                            default: begin
                                sp_err <= ERR_BADCMD; reg_status <= 8'h01;
                                DMA <= 1'b0; sp_mode_active <= 1'b0; dma_state <= ST_IDLE;
                            end
                        endcase
                    end
                end

                // --- SmartPort STATUS / DIB DMA Write ---
                ST_SP_RESP: begin
                    if (phi0) begin
                        if ((sp_idx + 5'd1) == sp_resp_len) begin
                            DMA            <= 1'b0;
                            DMA_WE         <= 1'b0;
                            sp_mode_active <= 1'b0;
                            reg_status     <= 8'h00;
                            dma_state      <= ST_IDLE;
                        end else begin
                            sp_idx <= sp_idx + 5'd1;
                            if (sp_ext)
                                {sp_dma_bank, sp_dma_addr} <= {sp_dma_bank, sp_dma_addr} + 24'd1;
                            else
                                sp_dma_addr <= sp_dma_addr + 16'd1;
                        end
                    end
                end

                // --- Mount-Time Apple Partition Map (APM) & ISO-9660 Probe ---
                ST_APM_ACK: begin
                    if (IO_SELECT || DEVICE_SELECT)
                        DMA <= 1'b1;
                    if (sd_ack[apm_unit]) begin
                        sd_rd[apm_unit] <= 1'b0;
                        apm_saw_ack     <= 1'b1;
                    end else if (apm_saw_ack) begin
                        apm_saw_ack <= 1'b0;
                        dma_state   <= ST_APM_EVAL;
                    end
                end

                ST_APM_EVAL: begin
                    if (IO_SELECT || DEVICE_SELECT)
                        DMA <= 1'b1;
                    if (img_mount_stb[apm_unit]) begin
                        // Aborted by an immediate remount/unmount on the same slot
                        apm_active <= 1'b0;
                        DMA        <= 1'b0;
                        dma_state  <= ST_IDLE;
                    end else if (apm_phase == 2'd0) begin
                        // LBA 0 ("ER" optional Driver Descriptor Map)
                        reg [31:0] er_lba1;
                        er_lba1 = (er_scale_sh == 2'd2) ? 32'd4 : (er_scale_sh == 2'd1) ? 32'd2 : 32'd1;
                        apm_scale_sh <= er_scale_sh;
                        if (er_lba1 < active_u_blocks) begin
                            apm_lba         <= er_lba1;
                            apm_phase       <= 2'd2;
                            sd_rd[apm_unit] <= 1'b1;
                            dma_state       <= ST_APM_ACK;
                        end else begin
                            apm_done_stb <= 1'b1;
                            apm_active   <= 1'b0;
                            dma_state    <= ST_IDLE;
                        end
                    end else if (apm_phase == 2'd1) begin
                        // LBA 64 ISO-9660 Primary Volume Descriptor ("\x01CD001")
                        if (snoop_cd001_ok)
                            apm_iso_ro_stb <= 1'b1;
                        apm_done_stb <= 1'b1;
                        apm_active   <= 1'b0;
                        dma_state    <= ST_IDLE;
                    end else if (apm_phase == 2'd2 &&
                                 !(({snoop_b0, snoop_b1} == 16'h504D) &&
                                   (snoop_map_cnt != 32'd0) && (snoop_map_cnt <= 32'd4096))) begin
                        // Entry 1 did not match "PM": retry at 512B LBA 1 if ER block size > 512,
                        // otherwise check ISO-9660 PVD at LBA 64.
                        if ((apm_scale_sh != 2'd0) && !apm_tried_512) begin
                            apm_scale_sh    <= 2'd0;
                            apm_tried_512   <= 1'b1;
                            apm_lba         <= 32'd1;
                            sd_rd[apm_unit] <= 1'b1;
                            dma_state       <= ST_APM_ACK;
                        end else if (active_u_blocks > 32'd64) begin
                            apm_phase       <= 2'd1;
                            apm_lba         <= 32'd64;
                            sd_rd[apm_unit] <= 1'b1;
                            dma_state       <= ST_APM_ACK;
                        end else begin
                            apm_done_stb <= 1'b1;
                            apm_active   <= 1'b0;
                            dma_state    <= ST_IDLE;
                        end
                    end else begin
                        // Valid APM entry 1 (apm_phase == 2'd2) or entry 2..N (apm_phase == 2'd3)
                        if (apm_phase == 2'd2)
                            apm_max_idx <= (snoop_map_cnt > 32'd64) ? 7'd64 : snoop_map_cnt[6:0];

                        if (apm_entry_valid) begin
                            if (snoop_prodos_ok && (apm_nprodos < 3'd4)) begin
                                if (apm_nprodos <= 3'd2) begin
                                    apm_cand_start[3] <= apm_cand_start[2];
                                    apm_cand_cnt[3]   <= apm_cand_cnt[2];
                                end
                                if (apm_nprodos <= 3'd1) begin
                                    apm_cand_start[2] <= apm_cand_start[1];
                                    apm_cand_cnt[2]   <= apm_cand_cnt[1];
                                end
                                if (apm_nprodos == 3'd0) begin
                                    apm_cand_start[1] <= apm_cand_start[0];
                                    apm_cand_cnt[1]   <= apm_cand_cnt[0];
                                end
                                apm_cand_start[apm_nprodos[1:0]] <= apm_scaled_start[31:0];
                                apm_cand_cnt[apm_nprodos[1:0]]   <= apm_scaled_cnt[31:0];
                                apm_nprodos <= apm_nprodos + 3'd1;
                                if (apm_ncand < 3'd4)
                                    apm_ncand <= apm_ncand + 3'd1;
                            end else if (snoop_hfs_ok && (apm_ncand < 3'd4)) begin
                                apm_cand_start[apm_ncand[1:0]] <= apm_scaled_start[31:0];
                                apm_cand_cnt[apm_ncand[1:0]]   <= apm_scaled_cnt[31:0];
                                apm_ncand <= apm_ncand + 3'd1;
                            end
                        end

                        if (({snoop_b0, snoop_b1} != 16'h504D) ||
                            (apm_idx >= ((apm_phase == 2'd2) ? ((snoop_map_cnt > 32'd64) ? 7'd64 : snoop_map_cnt[6:0]) : apm_max_idx)) ||
                            (apm_next_lba >= active_u_blocks)) begin
                            apm_commit_stb <= 1'b1;
                            apm_done_stb   <= 1'b1;
                            apm_active     <= 1'b0;
                            dma_state      <= ST_IDLE;
                        end else begin
                            apm_idx         <= apm_idx_p1;
                            apm_phase       <= 2'd3;
                            apm_lba         <= apm_next_lba;
                            sd_rd[apm_unit] <= 1'b1;
                            dma_state       <= ST_APM_ACK;
                        end
                    end
                end

                default: begin
                    dma_state      <= ST_IDLE;
                    DMA            <= 1'b0;
                    DMA_WE         <= 1'b0;
                    sp_mode_active <= 1'b0;
                end
            endcase
        end
    end

/* verilator lint_off PINMISSING */
`ifdef VERILATOR
    dpram #(.widthad_a(9),.prefix("hdd"),.p(" a")) sector_ram
`else
    bram #(.widthad_a(9)) sector_ram
`endif
    (
        .clock_a(CLK_14M),
        .wren_a(ram_we),
        .address_a(hps_ram_addr),
        .data_a(ram_di),
        .q_a(sector_dma_q),
        .clock_b(CLK_14M),
        .wren_b(a2_ram_we & phi0),
        .address_b(a2_ram_addr),
        .data_b(D_IN),
        .q_b(sector_dout),
`ifdef VERILATOR
        .byteena_a(1'b1),
        .byteena_b(1'b1),
        .ce_a(1'b1),
        .enable_b(1'b1)
`else
        .enable_a(1'b1),
        .enable_b(1'b1)
`endif
    );
/* verilator lint_on PINMISSING */

    always @(posedge CLK_14M) begin
        ram_do <= sector_dma_q;
    end

    rom #(8,8,"rtl/roms/hdd.hex") hddrom (
        .clock(CLK_14M),
        .ce(1'b1),
        .address(A[7:0]),
        .q(rom_dout)
    );
endmodule
