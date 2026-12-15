// Uncomment to enable detailed PRTC protocol tracing
// `define DEBUG_PRTC

module prtc(
  input        CLK_14M,
  input        cen,
  input        reset,
  input        addr,          // 0 = $C033 (CLOCKDATA), 1 = $C034 (CLOCKCTL)
  input [32:0] timestamp,
  input  [7:0] din,
  output reg [7:0] dout,
  output reg   onesecond_irq,
  output reg   qtrsecond_irq,
  input        rw,            // 1 = CPU read, 0 = CPU write
  input        strobe,

  // NVRAM backup port (MiSTer SD save/load).
  // bk_wr strobes land while the SD block streams in; folded into the same
  // always block as the protocol writes (single writer, FPGA-safe).
  input  [7:0] bk_addr,
  input        bk_wr,
  input  [7:0] bk_data,
  output [7:0] bk_q
);

reg [7:0]  pram [255:0];
reg [31:0] clock_data;
reg [7:0]  c033;
reg [7:0]  c034;

`ifdef DEBUG_PRTC
reg [15:0] prtc_txn_count = 16'd0;
`endif

initial begin
  // Initialize PRAM from hex file - MAME ROM3 nvram/apple2gs/rtc values
  // Bytes 0x00-0x59: ROM defaults, 0x5A-0xFB: 0xFF, 0xFC-0xFF: checksum
  // USERSLTST ($E8) = 0x00 (Scan mode: boot from slot 7 down)
  // Checksum 0xAE1F, Complement 0x04B5 (verified: 0xAE1F XOR 0xAAAA = 0x04B5)
  $readmemh("rtl/roms/pram_init.hex", pram);
  c033 = 8'h00;
  c034 = 8'h00;
end

parameter [2:0]
  IDLE     = 3'd0,
  WAIT     = 3'd1,
  PRAM     = 3'd2,
  CLOCK    = 3'd3,
  INTERNAL = 3'd4;

reg [24:0] clock_counter;
reg [24:0] clock_counter2;

reg [2:0]  state;
reg        cmd_rw;          // Latched c033[7] of command byte (1=read, 0=write)
reg        internal_is_wp;  // 1 = $34-$37 Write-Protect reg, 0 = $30-$33 Test reg
reg        write_protect;   // Apple 343-0042-B Write-Protect latch (bit 7 of reg $35)
reg [1:0]  checksum_state;
reg [1:0]  checksum_writes;
reg [31:0] checksum;
reg [7:0]  counter;
reg [7:0]  clk_reg1;

assign bk_q = pram[bk_addr];

always @(*) begin
  if (rw) begin
    if (addr == 1'b0)
      dout = c033;
    else
      dout = c034;
  end else begin
    dout = 8'h00;
  end
end

reg [31:0] timestamp_prev;
reg        clock_initialized;

always @(posedge CLK_14M) begin
  if (reset) begin
    clock_data        <= 32'd0;
    clock_initialized <= 1'b0;
    c033              <= 8'd0;
    c034              <= 8'd0;
    state             <= IDLE;
    cmd_rw            <= 1'b0;
    internal_is_wp    <= 1'b0;
    write_protect     <= 1'b0;
    checksum_state    <= 2'd0;
    checksum_writes   <= 2'd0;
    checksum          <= 32'd0;
    counter           <= 8'd0;
    clk_reg1          <= 8'd0;
    clock_counter     <= 25'd0;
    clock_counter2    <= 25'd0;
    timestamp_prev    <= 32'd0;
    onesecond_irq     <= 1'b0;
    qtrsecond_irq     <= 1'b0;
  end else begin
    onesecond_irq <= 1'b0;
    qtrsecond_irq <= 1'b0;

    if (!clock_initialized) begin
      clock_data        <= timestamp[31:0] + 32'd2082844800;
      timestamp_prev    <= timestamp[31:0];
      clock_initialized <= 1'b1;
    end else if (timestamp_prev != timestamp[31:0]) begin
      clock_data     <= timestamp[31:0] + 32'd2082844800;
      timestamp_prev <= timestamp[31:0];
    end

    clock_counter  <= clock_counter + 25'd1;
    clock_counter2 <= clock_counter2 + 25'd1;
    if (clock_counter == 25'd14318181) begin
      clock_counter <= 25'd0;
      onesecond_irq <= 1'b1;
      clock_data    <= clock_data + 32'd1;
    end
    if (clock_counter2 == 25'd3818186) begin
      clock_counter2 <= 25'd0;
      qtrsecond_irq  <= 1'b1;
    end

    case (checksum_state)
      2'd1: begin
        checksum_state  <= 2'd2;
        checksum        <= 32'd0;
        counter         <= 8'd250;
        checksum_writes <= 2'd0;
      end
      2'd2: begin
        checksum <= {16'd0, checksum[31:16]} + {16'd0, checksum[14:0], 1'b0} + {16'd0, pram[counter+1], pram[counter]};
        if (counter == 8'd0) begin
          checksum       <= {checksum[15:0] ^ 16'haaaa, checksum[15:0]};
          checksum_state <= 2'd3;
        end else begin
          counter <= counter - 8'd1;
        end
      end
      2'd3: begin
        pram[8'd252 + {6'd0, checksum_writes}] <= checksum[({3'd0, checksum_writes}*8)-1+:8];
        checksum_writes <= checksum_writes + 2'd1;
        if (checksum_writes == 2'd3) checksum_state <= 2'd0;
      end
      default: ;
    endcase

    if (strobe && cen) begin
`ifdef DEBUG_PRTC
      prtc_txn_count <= prtc_txn_count + 16'd1;
`endif
      if (addr == 1'b0) begin
        // $C033 (CLOCKDATA)
        if (!rw) begin
          c033 <= din;
        end
      end else begin
        // $C034 (CLOCKCTL / BORDERCOL): bit 7 auto-clears after serial shift, bit 4 reserved 0
        if (!rw) begin
          c034 <= din & 8'h6F;

          if (din[7]) begin
            case (state)
              IDLE: begin
                if (!din[6]) begin
                  cmd_rw <= c033[7];
                  casez (c033)
                    8'b?00?????: begin
                      // Seconds register 0..3 ($0x/$8x and $1x/$9x alias; bit 4 is don't-care)
                      clk_reg1 <= {6'd0, c033[3:2]};
                      state    <= din[5] ? CLOCK : IDLE;
                    end
                    8'b?010????: begin
                      // Standard BRAM $10-$13
                      clk_reg1 <= {6'b000100, c033[3:2]};
                      state    <= din[5] ? PRAM : IDLE;
                    end
                    8'b?0110???: begin
                      // Internal registers: $30-$33 Test (bit2=0), $34-$37 Write-Protect (bit2=1)
                      internal_is_wp <= c033[2];
                      state          <= din[5] ? INTERNAL : IDLE;
                    end
                    8'b?0111???: begin
                      // Extended BRAM ($38-$3F write, $B8-$BF read): sector bits [7:5]
                      clk_reg1[7:5] <= c033[2:0];
                      state         <= din[5] ? WAIT : IDLE;
                    end
                    8'b?1??????: begin
                      // Standard BRAM $00-$0F
                      clk_reg1 <= {4'b0000, c033[5:2]};
                      state    <= din[5] ? PRAM : IDLE;
                    end
                    default: state <= IDLE;
                  endcase
                end else begin
                  // Invalid read shift in IDLE (no command sent): RTC bus idles low
                  c033  <= 8'h00;
                  state <= IDLE;
                end
              end

              WAIT: begin
                // Extended BRAM phase 2: offset bits [4:0] in c033[6:2]
                if (!din[6]) begin
                  clk_reg1 <= {clk_reg1[7:5], c033[6:2]};
                  state    <= din[5] ? PRAM : IDLE;
                end else begin
                  c033  <= 8'h00;
                  state <= IDLE;
                end
              end

              PRAM: begin
                state <= IDLE;
                if (din[6]) begin
                  if (cmd_rw)
                    c033 <= pram[clk_reg1];
                  else
                    c033 <= 8'h00;
                end else if (!cmd_rw && !write_protect) begin
                  pram[clk_reg1] <= c033;
                end
              end

              CLOCK: begin
                state <= IDLE;
                if (din[6]) begin
                  if (cmd_rw)
                    c033 <= clock_data[clk_reg1[1:0]*8 +: 8];
                  else
                    c033 <= 8'h00;
                end else if (!cmd_rw && !write_protect) begin
                  clock_data[clk_reg1[1:0]*8 +: 8] <= c033;
                end
              end

              INTERNAL: begin
                state <= IDLE;
                if (din[6]) begin
                  // Internal registers are write-only; read commands return 0x00 (MAME macrtc.cpp:283)
                  c033 <= 8'h00;
                end else if (!cmd_rw && internal_is_wp) begin
                  // Write-protect register ($35 / 0_0110_1xx): bit 7 = 1 locks all writes except $35 itself
                  write_protect <= c033[7];
                end
              end

              default: state <= IDLE;
            endcase
          end else if (!din[5]) begin
            // Deasserting bit 5 (~CE) aborts/ends any in-progress RTC transaction (MAME apple2gs.cpp:2126)
            state <= IDLE;
          end
        end
      end
    end
  end

  // NVRAM backup load (SD -> pram). Last assignment in the block so it wins.
  if (bk_wr) pram[bk_addr] <= bk_data;
end

endmodule
