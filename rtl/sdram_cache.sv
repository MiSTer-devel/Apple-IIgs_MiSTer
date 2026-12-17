//
// sdram_cache.sv  --  production line buffer for the accelerator read path
//
// Small direct-mapped line buffer that sits in the clk_sys (28.6 MHz) domain in front of
// channel 1 (CPU reads) of rtl/sdram.sv, after that controller is given a burst-8 read that
// returns a 128-bit aligned line. See vsim/sdram_accel/01_burst_linebuffer_design.md.
//
// Purpose: serve sequential CPU fetches from local registers (a "hit") with no SDRAM
// transaction and no req/ack clock-domain round trip, so the 65C816 can run at 7-14 MHz.
// A "miss" issues ONE burst fill (8 words) and stalls the CPU via RDY_IN until it lands.
//
// Coherency: SDRAM fast RAM (banks 00-7F) is written only by the CPU (ch0 write-through) and
// the ROM uploader (ch2, load-time). Video scans out of BRAM (E0/E1), NOT SDRAM, so a local
// snoop of CPU writes is sufficient -- there is no video/DMA coherency case to handle here.
//
// FPGA-friendly: pure synchronous logic on clk_sys, registered line storage, clock-enable
// style. No gated clocks. Toggle req/ack to the controller (crosses to 114.5 MHz safely).
//

module sdram_cache #(
    parameter LINES      = 4,    // number of cached lines (start small; power of two)
    parameter LINE_WORDS = 8,    // words per line == controller burst length
    parameter ADDR_W     = 24    // word address width into SDRAM (addr[24:1])
) (
    input                       clk,        // clk_sys (28.6 MHz)
    input                       reset,
    input                       cache_off,  // 1 = ZipGS cache-disable: every read fetches (no stale hit)
    input                       cpu_commit, // 1 = CPU bus cycle committed on this clk edge (phi2 & ~mem_stall)

    // ---- CPU read port ----
    input      [ADDR_W:1]       cpu_addr,   // word address of the requested read
    input                       cpu_rd,     // 1-cycle strobe: a fast-RAM/ROM read is starting
    output reg [15:0]           cpu_data,   // returned word (valid when cpu_ready=1)
    output reg                  cpu_ready,  // 1 = cpu_data valid this cycle (hit, or fill done)
    output                      cpu_stall,  // 1 = miss in progress; drive CPU RDY_IN low with this

    // Combinational read port: data for the CURRENT cpu_addr, valid whenever
    // hit_now=1. This is the CPU-facing path that meets the data deadline at
    // every clock-enable step (the registered cpu_data/cpu_ready pair above
    // lands 1-2 clk after the strobe, which is too late below 5-tick cycles
    // and is kept only for compatibility/debug). After a miss's fill lands,
    // hit_now rises and the same port serves the fill data — so the stall
    // rule at the top level is simply: reading && !hit_now.
    output                      hit_now,
    output     [15:0]           cpu_data_now,

    // ---- CPU write snoop (ch0 write-through happens elsewhere; we only watch it) ----
    input      [ADDR_W:1]       wr_addr,
    input      [15:0]           wr_data,
    input      [1:0]            wr_be,      // byte enables {hi,lo}
    input                       wr_stb,     // 1-cycle strobe when a fast-RAM write commits

    // ---- to controller channel 1 (burst read), toggle req/ack ----
    output reg [ADDR_W:1]       mem_addr,   // line base address (low log2(LINE_WORDS) = 0)
    output reg                  mem_req,    // toggle to request a burst fill
    input                       mem_ack,    // toggles to match mem_req when mem_line valid
    input      [16*LINE_WORDS-1:0] mem_line // 128-bit aligned line from controller
);
    localparam LW    = $clog2(LINE_WORDS);      // 3  (word-offset bits within a line)
    localparam IDXW  = $clog2(LINES);           // 2  (index bits)
    localparam TAGW  = ADDR_W - LW - IDXW;       // remaining high bits

    // address decode (cpu_addr is [ADDR_W:1]; treat bit 1 as word LSB)
    wire [LW-1:0]   c_word = cpu_addr[LW:1];
    wire [IDXW-1:0] c_idx  = cpu_addr[LW+IDXW:LW+1];
    wire [TAGW-1:0] c_tag  = cpu_addr[ADDR_W:LW+IDXW+1];

    wire [LW-1:0]   wr_word = wr_addr[LW:1];
    wire [IDXW-1:0] wr_idx  = wr_addr[LW+IDXW:LW+1];
    wire [TAGW-1:0] wr_tag  = wr_addr[ADDR_W:LW+IDXW+1];

    // line metadata
    reg [TAGW-1:0]          tag  [LINES-1:0];
    reg                     valid[LINES-1:0];

    // Uncached single-request bypass (ZipGS $C059 bit 7 "cache disable"):
    // When cache_off=1, normal line hits are suppressed and every CPU read
    // triggers an SDRAM fetch without allocating valid[]. The fetched word is
    // held in uncached_word until cpu_commit (phi2 & ~mem_stall) retires that
    // single CPU read cycle, while phi2_d remains free-running on phi2 (avoiding
    // any reset-while-accelerated stall deadlock).
    reg                     uncached_valid;
    reg [ADDR_W:1]          uncached_addr;
    reg [15:0]              uncached_word;
    reg                     fill_uncached;

    // miss FSM
    localparam S_IDLE = 1'b0, S_FILL = 1'b1;
    reg        fsm;
    reg [IDXW-1:0]   fill_idx;
    reg [TAGW-1:0]   fill_tag;
    reg [LW-1:0]     fill_word;

    // mem_ack toggles in the controller's clk_mem (114.5 MHz) domain; bring it
    // into clk_sys through a 2-FF synchronizer before edge-detecting it.
    reg mem_ack_s1, mem_ack_s2, mem_ack_d;

    wire snoop_hit  = !reset && wr_stb && !cache_off && valid[wr_idx] && (tag[wr_idx] == wr_tag);
    wire fill_done  = !reset && (fsm == S_FILL) && !wr_stb && (mem_ack_d != mem_ack_s2);
    wire fill_write = fill_done && !(fill_uncached || cache_off);

    // Per-word byte-lane Cyclone V MLAB storage (16 x 8x8 MLABs for LINES=8, LINE_WORDS=8):
    // 0-cycle combinational read port + single conflict-free synchronous write port per lane.
    wire [15:0] lane_rd [0:LINE_WORDS-1];
    genvar gw;
    generate
        for (gw = 0; gw < LINE_WORDS; gw = gw + 1) begin : gen_lanes
            (* ramstyle = "MLAB, no_rw_check" *) reg [7:0] lane_lo [0:LINES-1];
            (* ramstyle = "MLAB, no_rw_check" *) reg [7:0] lane_hi [0:LINES-1];

            wire            we_lo = fill_write || (snoop_hit && (wr_word == gw[LW-1:0]) && wr_be[0]);
            wire            we_hi = fill_write || (snoop_hit && (wr_word == gw[LW-1:0]) && wr_be[1]);
            wire [IDXW-1:0] wa    = fill_write ? fill_idx : wr_idx;
            wire [7:0]      wd_lo = fill_write ? mem_line[gw*16     +: 8] : wr_data[7:0];
            wire [7:0]      wd_hi = fill_write ? mem_line[gw*16 + 8 +: 8] : wr_data[15:8];

            always @(posedge clk) begin
                if (we_lo) lane_lo[wa] <= wd_lo;
                if (we_hi) lane_hi[wa] <= wd_hi;
            end

            assign lane_rd[gw] = {lane_hi[c_idx], lane_lo[c_idx]};
        end
    endgenerate

    wire [15:0] cached_word  = lane_rd[c_word];
    wire        hit          = !cache_off && valid[c_idx] && (tag[c_idx] == c_tag);
    wire        uncached_hit = cache_off && uncached_valid && (cpu_addr == uncached_addr);
    assign      hit_now      = hit | uncached_hit;

    wire        fwd_hit   = wr_stb && (wr_addr == cpu_addr);
    wire [15:0] base_word = uncached_hit ? uncached_word : cached_word;
    assign cpu_data_now = { (fwd_hit && wr_be[1]) ? wr_data[15:8] : base_word[15:8],
                            (fwd_hit && wr_be[0]) ? wr_data[7:0]  : base_word[7:0] };

    assign cpu_stall = (fsm == S_FILL);

    integer i;
    always @(posedge clk) begin
        cpu_ready <= 1'b0;
        mem_ack_s1 <= mem_ack;
        mem_ack_s2 <= mem_ack_s1;
        if (!(fsm == S_FILL && wr_stb))
            mem_ack_d <= mem_ack_s2;

        if (reset) begin
            for (i = 0; i < LINES; i = i + 1) valid[i] <= 1'b0;
            fsm            <= S_IDLE;
            mem_req        <= 1'b0;
            mem_ack_s1     <= 1'b0;
            mem_ack_s2     <= 1'b0;
            mem_ack_d      <= 1'b0;
            uncached_valid <= 1'b0;
            uncached_addr  <= {(ADDR_W){1'b0}};
            uncached_word  <= 16'h0000;
            fill_uncached  <= 1'b0;
        end else begin
            if (!cache_off || cpu_commit) uncached_valid <= 1'b0;
            if (cache_off) begin
                for (i = 0; i < LINES; i = i + 1) valid[i] <= 1'b0;
            end
            // ---- write snoop: uncached bypass word update (cached lines snoop via gen_lanes MLABs) ----
            if (wr_stb) begin
                if (uncached_valid && !cpu_commit && (wr_addr == uncached_addr)) begin
                    if (wr_be[0]) uncached_word[7:0]  <= wr_data[7:0];
                    if (wr_be[1]) uncached_word[15:8] <= wr_data[15:8];
                end
            end

            case (fsm)
            S_IDLE: begin
                if (cpu_rd) begin
                    if (hit) begin
                        cpu_data  <= cached_word;
                        cpu_ready <= 1'b1;             // fast path: no SDRAM, no CDC
                    end else if (!uncached_hit) begin
                        uncached_valid <= 1'b0;
                        // launch burst fill for the aligned line
                        fill_idx      <= c_idx;
                        fill_tag      <= c_tag;
                        fill_word     <= c_word;
                        fill_uncached <= cache_off;
                        mem_addr      <= {c_tag, c_idx, {LW{1'b0}}}; // line base
                        mem_req       <= ~mem_req;        // toggle -> controller
                        fsm           <= S_FILL;
                    end
                end
            end
            S_FILL: begin
                if (!wr_stb && (mem_ack_d != mem_ack_s2)) begin // synchronized ack edge: line delivered
                    if (fill_uncached || cache_off) begin
                        uncached_valid <= 1'b1;
                        uncached_addr  <= {fill_tag, fill_idx, fill_word};
                        uncached_word  <= mem_line[{fill_word,4'b0} +: 16];
                    end else begin
                        tag  [fill_idx] <= fill_tag;
                        valid[fill_idx] <= 1'b1;
                    end
                    cpu_data  <= mem_line[{fill_word,4'b0} +: 16];
                    cpu_ready <= 1'b1;
                    fsm       <= S_IDLE;
                end
            end
            endcase
        end
    end
endmodule
