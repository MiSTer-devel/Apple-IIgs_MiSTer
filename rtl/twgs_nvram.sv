// ============================================================================
// twgs_nvram.sv — Xicor X2444 serial NVRAM model for the TransWarp GS
//
// The card's settings NVRAM (U37, X2444P): 16 words x 16 bits, accessed
// bit-serially through two card registers:
//   $BC4001  TWGS_Serial_Control : bit7 = chip-select (CE), bit0 = read dir
//   $BC4000  TWGS_Serial_Data    : one serial bit clocked per CPU access,
//                                   MSB-first. DI = write-data bit7 (on a
//                                   store), DO = read-data bit7 (on a load).
//
// Protocol reverse-engineered from the ROM's own primitives
// (TransWarpGS-ROM src/twgs_1.8s/twgs.s:255-344):
//
//   NVRAM_Send_Byte : CE=1, then 8 stores to $BC4000 shift a byte in, MSB1st.
//   command byte    = [1][addr3:0][op2:0]  (start bit + 4-bit addr + 3-bit op)
//        op 011 = WRITE-RAM (then 16 data bits: low byte, then high byte)
//        op 110 = READ-RAM  (then master reads 16 bits: low byte, then high)
//        op 100 = WREN,  000 = WRDI,  001 = STORE,  101 = RECALL
//   NVRAM_Read_Word uses NVRAM_Send_Cmd_and_Read, which sends the top 7 command
//   bits in write mode then FORCES the 8th (lsb) bit to 1 while switching to
//   read mode (twgs.s:269-283). So a READ command lands here as op 111, not
//   110 — we decode 111 as READ. (Writes use a clean 8-bit send -> op 011.)
//
// STORE/RECALL are no-ops: this model's array IS the persistent store (there is
// no separate RAM/EEPROM shadow). Pre-seeded at power-on with a VALID config so
// the TWGS ROM's boot path short-circuits (word6=$AE => skip all diagnostics /
// intro, twgs.s:638 NVRAM_Active_Check) and the jump-table speed queries
// (GetMaxSpeed etc.) return a sane value WITHOUT the boot ROM ever running.
//
// Clock-enable friendly. data_stb / ctrl_wr_stb must be ONE pulse per CPU
// access to $BC4000 / $BC4001 respectively (gate with phi2 in the caller).
// ============================================================================

module twgs_nvram (
    input  wire       clk,            // CLK_14M
    input  wire       reset,

    // $BC4001 write (control): captures CE (bit7) and direction (bit0)
    input  wire       ctrl_wr_stb,
    input  wire [7:0] ctrl_wr_data,

    // $BC4000 access: one serial-bit clock. data_we=1 for a store (DI valid on
    // data_wr_data[7]), data_we=0 for a load (returns DO on data_dout[7]).
    input  wire       data_stb,
    input  wire       data_we,
    input  wire [7:0] data_wr_data,

    output wire [7:0] data_dout,       // $BC4000 read value ({DO,7'b0})

    // NVRAM backup port (MiSTer SD save/load): byte view of the 16x16-bit
    // store, little-endian per word (byte 2i = word i low byte, 2i+1 = high).
    input  wire [4:0] bk_addr,
    input  wire       bk_wr,
    input  wire [7:0] bk_data,
    output wire [7:0] bk_q,

    // Host (OSD) views of the TWGS_Config_Byte startup bits (NVRAM word 2:
    // bit2 = Startup Graphics, bit3 = Startup Sound -- twgs.3.s:580 checks
    // #$0004; default config $0D has both set). Edge-applied like every other
    // shared setting; the firmware/CDA writing NVRAM mirrors back via the
    // gfx_en/snd_en outputs.
    input  wire       host_gfx_en,
    input  wire       host_snd_en,
    output wire       gfx_en,
    output wire       snd_en,
    output wire       dirty_stb
);

  // ---- 64 x 8-bit M10K-backed store (0..31 = SRAM, 32..63 = EEPROM) ---------
  (* ramstyle = "M10K, no_rw_check" *) reg [7:0] mem [0:63];
  reg [7:0] ram_q;
  reg [7:0] bk_q_reg;
  reg [7:0] word2_lo;
  integer i;
  initial begin
    for (i = 0; i < 64; i = i + 1) mem[i] = 8'h00;
    ram_q    = 8'h00;
    bk_q_reg = 8'h00;
    word2_lo = 8'h0C; // Default word 2 bits [3:2]=11 (Startup Sound & Graphics On)
    mem[4]   = 8'h0C;
    mem[36]  = 8'h0C;
  end

  localparam [1:0] S_IDLE = 2'd0, S_CMD = 2'd1, S_WR = 2'd2, S_RD = 2'd3;

  reg [1:0]  state;
  reg        ce;              // chip select (control bit7)
  reg        rd_dir;          // control bit0 (1 = FPGA readback direction)
  reg        we_en;           // write-enable latch (WREN/WRDI)
  reg [7:0]  cmd;             // command shift-in
  reg [3:0]  bitcnt;          // command bit counter (0..8)
  reg [3:0]  addr;            // selected word
  reg [15:0] wbuf;            // write data shift-in (low byte first, MSB1st)
  reg [4:0]  datacnt;         // data bit counter (0..16)
  reg [7:0]  shiftout;        // read data shift-out (current byte, MSB1st)
  reg        gfx_prev, snd_prev;
  reg        rd_load_pend;
  reg        wr_hi_pend;
  reg [3:0]  wr_hi_addr;
  reg [7:0]  wr_hi_data;
  reg        host_upd_pend;
  reg        nv_copy_act;     // 1 = 32-byte STORE (SRAM->EEPROM) or RECALL (EEPROM->SRAM)
  reg        nv_copy_rcl;     // 0 = STORE, 1 = RECALL
  reg        nv_copy_ph;      // 0 = read source byte, 1 = write dest byte
  reg [4:0]  nv_copy_idx;

  assign data_dout = (state == S_RD && ce) ? {shiftout[7], 7'h00} :
                     (!ce && rd_dir)       ? 8'h80 : 8'h00;

  wire [7:0] cmd_final = {cmd[6:0], data_wr_data[7]};
  wire       ce_eff    = ctrl_wr_stb ? ctrl_wr_data[7] : ce;

  wire       ser_rd_lo = (!reset) && data_stb && ce_eff && (state == S_CMD) && (bitcnt == 4'd7) && (cmd_final[2:0] == 3'b111);
  wire       ser_rd_hi = (!reset) && data_stb && ce_eff && (state == S_RD)  && (datacnt == 5'd7);
  wire       ser_wr_lo = (!reset) && data_stb && ce_eff && (state == S_WR)  && (datacnt == 5'd15) && we_en;
  wire       ser_busy  = ser_rd_lo | ser_rd_hi | ser_wr_lo;

  wire       gfx_chg   = (!reset) && (host_gfx_en != gfx_prev);
  wire       snd_chg   = (!reset) && (host_snd_en != snd_prev);
  wire       do_host_w = (gfx_chg | snd_chg | host_upd_pend) && !bk_wr && !ser_busy && !wr_hi_pend && !nv_copy_act;
  wire [7:0] next_w2   = {word2_lo[7:4],
                          snd_chg ? host_snd_en : (host_upd_pend ? host_snd_en : word2_lo[3]),
                          gfx_chg ? host_gfx_en : (host_upd_pend ? host_gfx_en : word2_lo[2]),
                          word2_lo[1:0]};

  reg        ram_we;
  reg [5:0]  ram_a_addr;
  reg [7:0]  ram_wdata;
  reg        ee_mirror_pend;
  reg [4:0]  ee_mirror_addr;
  reg [7:0]  ee_mirror_data;
  assign     dirty_stb = ram_we & ~bk_wr & ~ram_a_addr[5];

  always @(*) begin
    ram_we     = 1'b0;
    ram_a_addr = {1'b0, addr, 1'b1};
    ram_wdata  = 8'h00;
    if (bk_wr) begin
      ram_we     = 1'b1;
      ram_a_addr = {1'b0, bk_addr};
      ram_wdata  = bk_data;
    end else if (ser_wr_lo) begin
      ram_we     = 1'b1;
      ram_a_addr = {1'b0, addr, 1'b0};
      ram_wdata  = wbuf[14:7];
    end else if (wr_hi_pend && !ser_rd_lo && !ser_rd_hi) begin
      ram_we     = 1'b1;
      ram_a_addr = {1'b0, wr_hi_addr, 1'b1};
      ram_wdata  = wr_hi_data;
    end else if (ser_rd_lo) begin
      ram_a_addr = {1'b0, cmd_final[6:3], 1'b0};
    end else if (ser_rd_hi) begin
      ram_a_addr = {1'b0, addr, 1'b1};
    end else if (ee_mirror_pend) begin
      ram_we     = 1'b1;
      ram_a_addr = {1'b1, ee_mirror_addr};
      ram_wdata  = ee_mirror_data;
    end else if (nv_copy_act) begin
      if (!nv_copy_ph) begin
        ram_a_addr = {nv_copy_rcl, nv_copy_idx};
      end else begin
        ram_we     = 1'b1;
        ram_a_addr = {~nv_copy_rcl, nv_copy_idx};
        ram_wdata  = ram_q;
      end
    end else if (do_host_w) begin
      ram_we     = 1'b1;
      ram_a_addr = 6'd4;
      ram_wdata  = next_w2;
    end
  end

  always @(posedge clk) begin
    if (ram_we)
      mem[ram_a_addr] <= ram_wdata;
    ram_q    <= mem[ram_a_addr];
    bk_q_reg <= mem[{1'b0, bk_addr}];
  end

  always @(posedge clk) begin
    if (bk_wr && (bk_addr == 5'd4))
      word2_lo <= bk_data;
    else if (ser_wr_lo && (addr == 4'd2))
      word2_lo <= wbuf[14:7];
    else if (nv_copy_act && nv_copy_ph && nv_copy_rcl && (nv_copy_idx == 5'd4))
      word2_lo <= ram_q;
    else if (do_host_w)
      word2_lo <= next_w2;

    if (bk_wr) begin
      ee_mirror_pend <= 1'b1;
      ee_mirror_addr <= bk_addr;
      ee_mirror_data <= bk_data;
    end else if (do_host_w) begin
      ee_mirror_pend <= 1'b1;
      ee_mirror_addr <= 5'd4;
      ee_mirror_data <= next_w2;
    end else if (ee_mirror_pend && !ser_busy && !(wr_hi_pend && !ser_rd_lo && !ser_rd_hi)) begin
      ee_mirror_pend <= 1'b0;
    end

    if (reset) begin
      state <= S_IDLE; ce <= 1'b0; we_en <= 1'b0; rd_dir <= 1'b0;
      gfx_prev <= 1'b1; snd_prev <= 1'b1;
      cmd <= 8'h00; bitcnt <= 4'd0; addr <= 4'd0;
      wbuf <= 16'h0000; datacnt <= 5'd0; shiftout <= 8'h00;
      rd_load_pend <= 1'b0; wr_hi_pend <= 1'b0;
      wr_hi_addr <= 4'd0; wr_hi_data <= 8'h00;
      host_upd_pend <= 1'b0;
      nv_copy_act <= 1'b0; nv_copy_rcl <= 1'b0; nv_copy_ph <= 1'b0; nv_copy_idx <= 5'd0;
      ee_mirror_pend <= 1'b0; ee_mirror_addr <= 5'd0; ee_mirror_data <= 8'h00;
    end else begin
      if (rd_load_pend) begin
        shiftout     <= ram_q;
        rd_load_pend <= 1'b0;
      end

      if (nv_copy_act && !bk_wr && !ser_busy && !wr_hi_pend && !ee_mirror_pend) begin
        if (!nv_copy_ph) begin
          nv_copy_ph <= 1'b1;
        end else begin
          nv_copy_ph <= 1'b0;
          if (nv_copy_idx == 5'd31)
            nv_copy_act <= 1'b0;
          else
            nv_copy_idx <= nv_copy_idx + 5'd1;
        end
      end

      if (wr_hi_pend && !bk_wr && !ser_wr_lo && !ser_rd_lo && !ser_rd_hi)
        wr_hi_pend <= 1'b0;

      gfx_prev <= host_gfx_en;
      snd_prev <= host_snd_en;
      if (gfx_chg | snd_chg) begin
        if (!do_host_w) host_upd_pend <= 1'b1;
      end else if (do_host_w) begin
        host_upd_pend <= 1'b0;
      end

      if (ctrl_wr_stb) begin
        if (ctrl_wr_data[7] && !ce) begin
          state <= S_CMD; bitcnt <= 4'd0; cmd <= 8'h00;
        end else if (!ctrl_wr_data[7]) begin
          state <= S_IDLE;
        end
        ce     <= ctrl_wr_data[7];
        rd_dir <= ctrl_wr_data[0];
      end

      if (data_stb && ce_eff) begin
        case (state)
          S_CMD: begin
            cmd    <= {cmd[6:0], data_wr_data[7]};
            bitcnt <= bitcnt + 4'd1;
            if (bitcnt == 4'd7) begin
              addr <= cmd_final[6:3];
              case (cmd_final[2:0])
                3'b011: begin state <= S_WR; datacnt <= 5'd0; end
                3'b111: begin state <= S_RD; datacnt <= 5'd0; rd_load_pend <= 1'b1; end
                3'b100: begin we_en <= 1'b1; state <= S_IDLE; end
                3'b000: begin we_en <= 1'b0; state <= S_IDLE; end
                3'b001: begin // STORE (SRAM -> EEPROM) when write-enabled
                  if (we_en) begin nv_copy_act <= 1'b1; nv_copy_rcl <= 1'b0; nv_copy_ph <= 1'b0; nv_copy_idx <= 5'd0; end
                  state <= S_IDLE;
                end
                3'b101: begin // RECALL (EEPROM -> SRAM)
                  nv_copy_act <= 1'b1; nv_copy_rcl <= 1'b1; nv_copy_ph <= 1'b0; nv_copy_idx <= 5'd0;
                  state <= S_IDLE;
                end
                default:      state <= S_IDLE;
              endcase
            end
          end
          S_WR: begin
            wbuf    <= {wbuf[14:0], data_wr_data[7]};
            datacnt <= datacnt + 5'd1;
            if (datacnt == 5'd15) begin
              if (we_en) begin
                wr_hi_pend <= 1'b1;
                wr_hi_addr <= addr;
                wr_hi_data <= {wbuf[6:0], data_wr_data[7]};
              end
              state <= S_IDLE;
            end
          end
          S_RD: begin
            if (datacnt == 5'd7) begin
              rd_load_pend <= 1'b1;
              datacnt      <= 5'd8;
            end else begin
              shiftout <= {shiftout[6:0], 1'b0};
              datacnt  <= datacnt + 5'd1;
            end
          end
          default: ;
        endcase
      end
    end
  end

  assign bk_q   = bk_q_reg;
  assign gfx_en = word2_lo[2];
  assign snd_en = word2_lo[3];

  wire _unused = &{1'b0, data_we, ctrl_wr_data[6:0], data_wr_data[6:0], cmd[7]};

`ifdef DEBUG_VERBOSE
  always @(posedge clk) begin
    if (!reset && data_stb && state == S_CMD && bitcnt == 4'd7)
      $display("TWGS-NVRAM: cmd=%02x op=%b addr=%0d",
               cmd_final, cmd_final[2:0], cmd_final[6:3]);
    if (!reset && data_stb && state == S_WR && datacnt == 5'd15)
      $display("TWGS-NVRAM: WRITE addr=%0d val=%04x we_en=%0d",
               addr, {wbuf[6:0], data_wr_data[7], wbuf[14:7]}, we_en);
  end
`endif

endmodule
