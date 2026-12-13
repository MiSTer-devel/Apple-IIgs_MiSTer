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
   output reg [7:0]  host_data_out,
   output reg [15:0] sound_addr,
   output reg [7:0]  sound_data_out,
   output reg [3:0]  volume,
   output reg        ram_wr,
   output reg        doc_wr,
   output reg        doc_host_en,
   output wire       busy
   );

   localparam [1:0] ST_IDLE      = 2'd0;
   localparam [1:0] ST_PENDING   = 2'd1;
   localparam [1:0] ST_DOC_EXEC  = 2'd2;
   localparam [1:0] ST_FINISHING = 2'd3;

   reg       auto_increment;
   reg [1:0] sound_cycle_state;
   reg       sound_write_pending;
   reg       exec_ram;
   reg       exec_wr;
   reg [7:0] read_data_reg;
   assign busy = (sound_cycle_state != ST_IDLE);

   initial begin
      volume = 4'd12;
   end

   always @(*) begin
      case (host_addr)
         2'd0: host_data_out = {sound_cycle_state != ST_IDLE, ram_access, auto_increment, 1'b1, volume};
         2'd1: host_data_out = read_data_reg;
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
               exec_ram <= ram_access;
               exec_wr  <= sound_write_pending;
               if (ram_access) begin
                  if (!sound_write_pending)
                     read_data_reg <= sound_data_in;
                  else
                     ram_wr <= 1'b1;
                  sound_cycle_state <= ST_FINISHING;
               end else begin
                  sound_cycle_state <= ST_DOC_EXEC;
               end
            end
         end

         ST_DOC_EXEC: begin
            doc_host_en       <= 1'b1;
            doc_wr            <= exec_wr;
            sound_cycle_state <= ST_FINISHING;
         end

         ST_FINISHING: begin
            if (!exec_ram && !exec_wr)
               read_data_reg <= sound_data_in;
            sound_write_pending <= 1'b0;
            sound_cycle_state   <= ST_IDLE;
            if (auto_increment)
               sound_addr <= sound_addr + 16'd1;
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
                  sound_cycle_state   <= ST_PENDING;
                  sound_write_pending <= 1'b1;
                  sound_data_out      <= host_data_in;
               end
               2'd2: sound_addr[7:0]  <= host_data_in;
               2'd3: sound_addr[15:8] <= host_data_in;
            endcase
         end else if (host_addr == 2'd1) begin
            if (sound_cycle_state == ST_IDLE || sound_cycle_state == ST_FINISHING) begin
               sound_cycle_state   <= ST_PENDING;
               sound_write_pending <= 1'b0;
            end
         end
      end

      if (reset) begin
         sound_cycle_state   <= ST_IDLE;
         sound_write_pending <= 1'b0;
         exec_ram            <= 1'b0;
         exec_wr             <= 1'b0;
         ram_access          <= 1'b0;
         auto_increment      <= 1'b0;
         sound_addr          <= 16'd0;
         doc_host_en         <= 1'b0;
         doc_wr              <= 1'b0;
         ram_wr              <= 1'b0;
      end
   end
endmodule
