module soundglu
  (input             CLK_14M,
   input             clk_7M_en,
   input             ph0_en,
   input             reset,
   input             select,
   input             wr,
   input [1:0]       host_addr,
   input [7:0]       host_data_in,
   input [7:0]       sound_data_in,
   input             osc_en,
   output reg        ram_access,
   output reg        exec_ram,
   output reg [7:0]  host_data_out,
   output reg [15:0] sound_addr,
   output reg [15:0] exec_addr,
   output reg [7:0]  sound_data_out,
   output reg [3:0]  volume,
   output reg        ram_wr,
   output reg        doc_wr,
   output reg        doc_host_en,
   output wire       busy
   );

   localparam [1:0] ST_IDLE      = 2'd0;
   localparam [1:0] ST_PENDING   = 2'd1;
   localparam [1:0] ST_EXEC      = 2'd2;
   localparam [1:0] ST_FINISHING = 2'd3;

   reg       auto_increment;
   reg [1:0] sound_cycle_state;
   reg       exec_wr;
   reg [7:0] read_data_reg;
   // 1-deep request queue so 14-tick 1MHz back-to-back $C03D accesses (e.g. E=1 RMW
   // INC $C03D or consecutive stores across a 16-tick osc_en slot) never clobber or drop.
   reg        q_valid;
   reg        q_ram;
   reg        q_wr;
   reg [15:0] q_addr;
   reg [7:0]  q_wdata;
   assign busy = (sound_cycle_state != ST_IDLE) | q_valid;

   initial begin
      volume = 4'd0;
   end

   wire [7:0] data_read_mux = ((sound_cycle_state == ST_FINISHING) && !exec_wr)
                              ? sound_data_in : read_data_reg;

   always @(*) begin
      case (host_addr)
         2'd0: host_data_out = {sound_cycle_state != ST_IDLE, ram_access, auto_increment, 5'h1F};
         2'd1: host_data_out = data_read_mux;
         2'd2: host_data_out = sound_addr[7:0];
         2'd3: host_data_out = sound_addr[15:8];
      endcase
   end

   always @(posedge CLK_14M) begin
      doc_wr      <= 1'b0;
      ram_wr      <= 1'b0;
      doc_host_en <= 1'b0;

      case (sound_cycle_state)
         ST_PENDING: begin
            if (osc_en) begin
               if (exec_ram && exec_wr)
                  ram_wr <= 1'b1;
               sound_cycle_state <= ST_EXEC;
            end
         end

         ST_EXEC: begin
            if (!exec_ram) begin
               doc_host_en <= 1'b1;
               doc_wr      <= exec_wr;
            end
            sound_cycle_state <= ST_FINISHING;
         end

         ST_FINISHING: begin
            if (!exec_wr)
               read_data_reg <= sound_data_in;
            if (q_valid) begin
               sound_cycle_state <= ST_PENDING;
               exec_ram          <= q_ram;
               exec_wr           <= q_wr;
               exec_addr         <= q_addr;
               if (q_wr)
                  sound_data_out <= q_wdata;
               q_valid           <= 1'b0;
            end else begin
               sound_cycle_state <= ST_IDLE;
            end
         end

         default: ;
      endcase

      if (select && ph0_en) begin
         if (wr) begin
            case (host_addr)
               2'd0: begin
                  ram_access     <= host_data_in[6];
                  auto_increment <= host_data_in[5];
                  volume         <= host_data_in[3:0];
               end
               2'd1: begin
                  if (sound_cycle_state == ST_IDLE || (sound_cycle_state == ST_FINISHING && !q_valid)) begin
                     sound_cycle_state <= ST_PENDING;
                     exec_ram          <= ram_access;
                     exec_wr           <= 1'b1;
                     exec_addr         <= sound_addr;
                     sound_data_out    <= host_data_in;
                  end else begin
                     q_valid <= 1'b1;
                     q_ram   <= ram_access;
                     q_wr    <= 1'b1;
                     q_addr  <= sound_addr;
                     q_wdata <= host_data_in;
                  end
                  if (auto_increment)
                     sound_addr <= sound_addr + 16'd1;
               end
               2'd2: sound_addr[7:0]  <= host_data_in;
               2'd3: sound_addr[15:8] <= host_data_in;
            endcase
         end else if (host_addr == 2'd1) begin
            if ((sound_cycle_state == ST_IDLE || sound_cycle_state == ST_FINISHING) && !q_valid) begin
               sound_cycle_state <= ST_PENDING;
               exec_ram          <= ram_access;
               exec_wr           <= 1'b0;
               exec_addr         <= sound_addr;
               if (auto_increment)
                  sound_addr <= sound_addr + 16'd1;
            end
         end
      end

      if (reset) begin
         sound_cycle_state <= ST_IDLE;
         q_valid           <= 1'b0;
         q_ram             <= 1'b0;
         q_wr              <= 1'b0;
         q_addr            <= 16'd0;
         q_wdata           <= 8'd0;
         exec_ram          <= 1'b0;
         exec_wr           <= 1'b0;
         exec_addr         <= 16'd0;
         ram_access        <= 1'b0;
         auto_increment    <= 1'b0;
         volume            <= 4'd0;
         sound_addr        <= 16'd0;
         sound_data_out    <= 8'd0;
         read_data_reg     <= 8'd0;
         doc_host_en       <= 1'b0;
         doc_wr            <= 1'b0;
         ram_wr            <= 1'b0;
      end
   end
endmodule
