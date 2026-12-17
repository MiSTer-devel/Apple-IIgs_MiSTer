//============================================================================
//  Zilog 8530 SCC
//
//  Originally the SCC module from the minimigmac project, where it was a
//  simplified Mac Plus SCC. Substantially rewritten for the Apple IIgs: the
//  IIgs drives both channels as real serial ports, so the register model,
//  interrupt logic and the transmit/receive paths were reworked and wired to
//  actual UART serializers (see rtl/uart/) rather than the stub the Mac Plus
//  core needed.
//
//  Copyright (c) the minimigmac project -- original Mac Plus SCC
//  Copyright (c) 2026 Alan Steremberg -- IIgs rework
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
//
//  NOTE: the 85C30/ESCC additions (WR7' etc) are not implemented.
//============================================================================

// Define DEBUG_SCC to enable verbose SCC debug output
// `define DEBUG_SCC

`timescale 1ns / 100ps

module scc
(
	input clk,
	input cep,
	input cen,

	input	reset_hw,

	/* Bus interface. 2-bit address, to be wired
	 * appropriately upstream (to A1..A2).
	 */
	input	cs,
	input	we,
	input [1:0]	rs, /* [1] = data(1)/ctl [0] = a_side(1)/b_side */
	input [7:0]	wdata,
	output [7:0]	rdata,
	output	_irq,

	/* Channel A serial port (Printer Port / Slot 1 on Apple IIgs)
	 * Reference: Apple IIgs Hardware Reference, Chapter 7 & Slot Register $C02D
	 * Address mapping: $C039 (Command/Status), $C03B (Data)
	 */
	input	rxd,
	output	txd,
	input	cts, /* Active low (0 = Clear to Send, 1 = Busy) */
	output	rts, /* Active low (0 = Ready to receive, 1 = Buffer full) */

	/* Channel B serial port (Modem Port / Slot 2 on Apple IIgs)
	 * Address mapping: $C038 (Command/Status), $C03A (Data)
	 */
	input	rxd_b,
	output	txd_b_out,
	input	cts_b, /* Active low (0 = Clear to Send, 1 = Busy) */
	output	rts_b, /* Active low (0 = Ready to receive, 1 = Buffer full) */

	/* DCD inputs (1 = Carrier Detected, 0 = No Carrier) */
	input	dcd_a,
	input	dcd_b,

	/* DTR outputs (active low: 0 = DTR asserted when WR5[7]=1, 1 = deasserted) */
	output	dtr_a,
	output	dtr_b,

	/* Active UART timing/framing setup exported for Virtual Hayes Modem auto-baud */
	output [23:0]	baud_divid_a,
	output [23:0]	baud_divid_b,
	output [30:0]	uart_setup_a,
	output [30:0]	uart_setup_b,

	/* Write request */
	output	wreq
);

	/* Register access is semi-insane */
	reg [3:0]	rindex;
	wire [3:0]	rindex_latch;  // Combinatorial mux selecting active channel's pointer
	reg [3:0]	rindex_a;      // Channel A register pointer
	reg [3:0]	rindex_b;      // Channel B register pointer
	wire 		wreg_a;
	wire 		wreg_b;

	/* State machine for two-stage register access (WR0 -> selected register) */
	reg scc_state_a;  // 0 = READY (next write to WR0), 1 = REGISTER (next write to selected reg)
	reg scc_state_b;

	/* Resets via WR9, one clk pulses */
	wire		reset_a;
	wire		reset_b;
	wire		reset;

	/* Data registers */
//	reg [7:0] 	data_a = 0;
	wire[7:0] 	data_a ;  // Direct output from rxuart (live wire)
	wire[7:0] 	data_b ;  // Direct output from rxuart (live wire)

	// 64-byte M10K-backed circular RX FIFOs (with 0-bubble front prefetch + bypass)
	(* ramstyle = "M10K, no_rw_check" *) reg [7:0] rx_mem_a [0:63];
	reg [7:0]   rx_mem_q_a;
	reg [7:0]   rx_front_a = 8'h00;
	reg [7:0]   rx_byp_val_a = 8'h00;
	reg         rx_byp_en_a  = 1'b0;
	reg [5:0]   rx_wptr_a  = 6'd0;
	reg [5:0]   rx_rptr_a  = 6'd0;
	reg [6:0]   rx_count_a = 7'd0;

	(* ramstyle = "M10K, no_rw_check" *) reg [7:0] rx_mem_b [0:63];
	reg [7:0]   rx_mem_q_b;
	reg [7:0]   rx_front_b = 8'h00;
	reg [7:0]   rx_byp_val_b = 8'h00;
	reg         rx_byp_en_b  = 1'b0;
	reg [5:0]   rx_wptr_b  = 6'd0;
	reg [5:0]   rx_rptr_b  = 6'd0;
	reg [6:0]   rx_count_b = 7'd0;

	reg         wr11_written_a = 1'b0;
	reg         wr11_written_b = 1'b0;
	reg         rx_overrun_lat_a = 1'b0;
	reg         rx_overrun_lat_b = 1'b0;

	// UART error signals (not used but needed for module instantiation)
	wire break_a, parity_err_a, frame_err_a;
	wire break_b, parity_err_b, frame_err_b;

	/* Read registers */
	wire [7:0] 	rr0_a;
	wire [7:0] 	rr0_b;
	wire [7:0] 	rr1_a;
	wire [7:0] 	rr1_b;
	wire [7:0] 	rr2_b;
	wire [7:0] 	rr3_a;
	wire [7:0] 	rr10_a;
	wire [7:0] 	rr10_b;
	wire [7:0] 	rr15_a;
	wire [7:0] 	rr15_b;

	/* Write registers. Only some are implemented,
	 * some result in actions on write and don't
	 * store anything
	 */
	reg [7:0] 	wr1_a;
	reg [7:0] 	wr1_b;
	reg [7:0] 	wr2;
	reg [7:0] 	wr3_a;   /* synthesis keep */
	reg [7:0] 	wr3_b;
	reg [7:0] 	wr4_a;
	reg [7:0] 	wr4_b;
	reg [7:0] 	wr5_a;
	reg [7:0] 	wr5_b;
	reg [7:0] 	wr6_a;
	reg [7:0] 	wr6_b;
	reg [7:0] 	wr8_a;
	reg [7:0] 	wr8_b;
	reg [5:0] 	wr9;
	reg [7:0] 	wr10_a;
	reg [7:0] 	wr10_b;
	reg [7:0] 	wr11_a;
	reg [7:0] 	wr11_b;
	reg [7:0] 	wr12_a;
	reg [7:0] 	wr12_b;
	reg [7:0] 	wr13_a;
	reg [7:0] 	wr13_b;
	reg [7:0] 	wr14_a;
	reg [7:0] 	wr14_b;
	reg [7:0] 	wr15_a;
	reg [7:0] 	wr15_b;

	/* Status latches */
	reg		latch_open_a;
	reg		latch_open_b;
	reg		cts_latch_a;
	reg		cts_latch_b;
	reg		dcd_latch_a;
	reg		dcd_latch_b;

	/* EOM (End of Message/Tx Underrun) latches - Z85C30 reset default is 0 */
	reg		eom_latch_a;
	reg		eom_latch_b;
	reg		tx_empty_latch_a;
	reg		tx_empty_latch_b;
	wire		cts_ip_a;
	wire		dcd_ip_a;
	wire		dcd_ip_b;
	wire		do_latch_a;
	wire		do_latch_b;
	wire		do_extreset_a;
	wire		do_extreset_b;	

	/* IRQ stuff */
	wire		rx_irq_pend_a;
	wire		rx_irq_pend_b;
	wire		tx_irq_pend_a;
	wire		tx_irq_pend_b;
	wire		ex_irq_pend_a;
	wire		ex_irq_pend_b;
	reg		ex_irq_ip_a;
	reg		ex_irq_ip_b;
	wire [2:0] 	rr2_vec_stat;

	/* Baud Rate Generator zero-count state (WR12/WR13 16-bit down counter).
	 * Free-runs on clk so the Zero Count external/status interrupt can fire
	 * while the CPU spins without accessing the SCC. */
	reg [1:0]	brg_pre_a;    // ~/4 prescale to approximate PCLK from clk_14m
	reg [1:0]	brg_pre_b;
	reg [15:0]	brg_cnt_a;
	reg [15:0]	brg_cnt_b;
	reg		zc_status_a;  // RR0 D1 (Zero Count) - latched until Reset Ext/Status
	reg		zc_status_b;
	reg		zc_irq_ip_a;  // ext/status IP set on zero count when enabled
	reg		zc_irq_ip_b;

	// TX Buffer architecture (like Z8530 WR8 register)
	reg [7:0] tx_data_a;        // 1-byte transmit buffer for channel A
	reg [7:0] tx_data_b;        // 1-byte transmit buffer for channel B
	reg tx_buffer_full_a;       // Buffer has data waiting for UART
	reg tx_buffer_full_b;       // Buffer has data waiting for UART
	reg wr8_wr_a;
	reg wr8_wr_b;
		
	/* Register/Data access helpers */
	assign wreg_a  = cs & we & (~rs[1]) &  rs[0];
	assign wreg_b  = cs & we & (~rs[1]) & ~rs[0];

	// FIX: rindex_latch selects the active channel's pointer combinatorially
	// This ensures reads and writes see the correct channel's register pointer immediately
	assign rindex_latch = (cs && !rs[1]) ? (rs[0] ? rindex_a : rindex_b) : 4'h0;

	// Update rindex for legacy compatibility
	always@(posedge clk) begin
		rindex <= rindex_latch;
`ifdef DEBUG_SCC
		if (rindex != rindex_latch) begin
			$display("SCC_RINDEX_UPDATE: rindex %x -> %x", rindex, rindex_latch);
		end
`endif
	end

	/* Register index is set by a write to WR0 and reset
	 * after any subsequent write. We ignore the side
	 */
	reg wr_data_a;
	reg wr_data_b;

	reg rx_first_a=1;
	reg rx_first_b=1;

	wire deq_rx_a = !reset && !reset_a && cen && cs && !we && rs[1] &&  rs[0] && (rx_count_a != 7'd0);
	wire deq_rx_b = !reset && !reset_b && cen && cs && !we && rs[1] && !rs[0] && (rx_count_b != 7'd0);
	wire enq_rx_a = !reset && !reset_a && rx_wr_a;
	wire enq_rx_b = !reset && !reset_b && rx_wr_b;
	wire [5:0] rx_next_rptr_a = deq_rx_a ? (rx_rptr_a + 6'd2) : (rx_rptr_a + 6'd1);
	wire [5:0] rx_next_rptr_b = deq_rx_b ? (rx_rptr_b + 6'd2) : (rx_rptr_b + 6'd1);
	wire [7:0] rx_mem_eff_a   = rx_byp_en_a ? rx_byp_val_a : rx_mem_q_a;
	wire [7:0] rx_mem_eff_b   = rx_byp_en_b ? rx_byp_val_b : rx_mem_q_b;

	always @(posedge clk) begin
		if (enq_rx_a && ((rx_count_a < 7'd64) || deq_rx_a))
			rx_mem_a[rx_wptr_a] <= data_a;
		rx_mem_q_a <= rx_mem_a[rx_next_rptr_a];

		if (enq_rx_b && ((rx_count_b < 7'd64) || deq_rx_b))
			rx_mem_b[rx_wptr_b] <= data_b;
		rx_mem_q_b <= rx_mem_b[rx_next_rptr_b];
	end

	always@(posedge clk /*or posedge reset*/) begin
		// Unified simultaneous-safe RX FIFO pointer & prefetch logic (Channel A)
		if (reset || reset_a) begin
			rx_wptr_a   <= 6'd0;
			rx_rptr_a   <= 6'd0;
			rx_count_a  <= 7'd0;
			rx_front_a  <= 8'h00;
			rx_byp_en_a <= 1'b0;
			rx_first_a  <= 1'b1;
		end else begin
			rx_byp_en_a <= enq_rx_a && ((rx_count_a < 7'd64) || deq_rx_a) && (rx_wptr_a == rx_next_rptr_a);
			if (enq_rx_a) rx_byp_val_a <= data_a;

			if (deq_rx_a) begin
				rx_rptr_a  <= rx_rptr_a + 6'd1;
				rx_first_a <= 1'b0;
				if (rx_count_a == 7'd1) begin
					if (enq_rx_a) rx_front_a <= data_a;
				end else begin
					rx_front_a <= rx_mem_eff_a;
				end
			end else if (enq_rx_a && (rx_count_a == 7'd0)) begin
				rx_front_a <= data_a;
			end

			if (enq_rx_a && ((rx_count_a < 7'd64) || deq_rx_a)) begin
				rx_wptr_a <= rx_wptr_a + 6'd1;
				if (!deq_rx_a) rx_count_a <= rx_count_a + 7'd1;
			end else if (deq_rx_a) begin
				rx_count_a <= rx_count_a - 7'd1;
			end
		end

		// Unified simultaneous-safe RX FIFO pointer & prefetch logic (Channel B)
		if (reset || reset_b) begin
			rx_wptr_b   <= 6'd0;
			rx_rptr_b   <= 6'd0;
			rx_count_b  <= 7'd0;
			rx_front_b  <= 8'h00;
			rx_byp_en_b <= 1'b0;
			rx_first_b  <= 1'b1;
		end else begin
			rx_byp_en_b <= enq_rx_b && ((rx_count_b < 7'd64) || deq_rx_b) && (rx_wptr_b == rx_next_rptr_b);
			if (enq_rx_b) rx_byp_val_b <= data_b;

			if (deq_rx_b) begin
				rx_rptr_b  <= rx_rptr_b + 6'd1;
				rx_first_b <= 1'b0;
				if (rx_count_b == 7'd1) begin
					if (enq_rx_b) rx_front_b <= data_b;
				end else begin
					rx_front_b <= rx_mem_eff_b;
				end
			end else if (enq_rx_b && (rx_count_b == 7'd0)) begin
				rx_front_b <= data_b;
			end

			if (enq_rx_b && ((rx_count_b < 7'd64) || deq_rx_b)) begin
				rx_wptr_b <= rx_wptr_b + 6'd1;
				if (!deq_rx_b) rx_count_b <= rx_count_b + 7'd1;
			end else if (deq_rx_b) begin
				rx_count_b <= rx_count_b - 7'd1;
			end
		end

		wr_data_a<=0;
		wr_data_b<=0;
		uart_tx_wr_a <= 0;
		uart_tx_wr_b <= 0;
		if (reset) begin
			rindex_a <= 0;
			rindex_b <= 0;
			scc_state_a <= 0;  // READY state
			scc_state_b <= 0;
			tx_data_a<=0;
			tx_data_b<=0;
			tx_buffer_full_a <= 0;  // TX buffer empty on reset
			tx_buffer_full_b <= 0;  // TX buffer empty on reset
			wr_data_a<=0;
			wr_data_b<=0;
		end else begin
			if (cen && cs) begin
            if (!rs[1]) begin
                /* Reset register pointer after completing access to the selected register */
                /* - Writes: when state==REGISTER, the write targets the selected register; reset afterward */
                /* - Reads:  when state==REGISTER, the read targets the selected register; reset afterward */
                /* Note: Use non-blocking <= so the current access uses the OLD pointer/state */
                if (we) begin
                    if (rs[0] && scc_state_a == 1) begin
                        rindex_a <= 0;
                        scc_state_a <= 0;
                    end else if (!rs[0] && scc_state_b == 1) begin
                        rindex_b <= 0;
                        scc_state_b <= 0;
                    end
                end else begin
                    if (rs[0] && scc_state_a == 1) begin
                        rindex_a <= 0;
                        scc_state_a <= 0;
                    end else if (!rs[0] && scc_state_b == 1) begin
                        rindex_b <= 0;
                        scc_state_b <= 0;
                    end
                end

                /* Write to control register */
                if (we) begin
                    /* STATE MACHINE: Check state variable, not register pointer */
                    if (rs[0]) begin
                        /* Channel A control */
                        if (scc_state_a == 0) begin
							/* State READY: This write is to WR0 - set register pointer */
							rindex_a[2:0] <= wdata[2:0];
							rindex_a[3] <= (wdata[5:3] == 3'b001);  // Point high
							// Pointer 0 (e.g. a pure command write like Reset Ext/Status) leaves
							// the next access on WR0/RR0, so stay in READY. Otherwise the following
							// pointer write would be taken as WR0 data and the read would return RR0.
							scc_state_a <= (wdata[2:0] != 3'd0) || (wdata[5:3] == 3'b001);
`ifdef DEBUG_SCC
							$display("SCC_WR0_WRITE: ch=A wdata=%02x rindex_new=%x point_high=%b state=READY->REGISTER",
								wdata, {((wdata[5:3] == 3'b001) ? 1'b1 : 1'b0), wdata[2:0]},
								(wdata[5:3] == 3'b001));
`endif
							/* enable int on next rx char */
							if (wdata[5:3] == 3'b100)
								rx_first_a<=1;
						end else begin
							/* State REGISTER: This write is to selected register */
`ifdef DEBUG_SCC
							$display("SCC_WR_SELECTED: ch=A rindex=%x wdata=%02x (WR%d)",
								rindex_a, wdata, rindex_a);
`endif
							/* Reset happens at top of control access block */
						end
					end else begin
						/* Channel B control */
						if (scc_state_b == 0) begin
							/* State READY: This write is to WR0 - set register pointer */
							rindex_b[2:0] <= wdata[2:0];
							rindex_b[3] <= (wdata[5:3] == 3'b001);  // Point high
							// Pointer 0 (e.g. a pure command write like Reset Ext/Status) leaves
							// the next access on WR0/RR0, so stay in READY. Otherwise the following
							// pointer write would be taken as WR0 data and the read would return RR0.
							scc_state_b <= (wdata[2:0] != 3'd0) || (wdata[5:3] == 3'b001);
`ifdef DEBUG_SCC
							$display("SCC_WR0_WRITE: ch=B wdata=%02x rindex_new=%x point_high=%b state=READY->REGISTER",
								wdata, {((wdata[5:3] == 3'b001) ? 1'b1 : 1'b0), wdata[2:0]},
								(wdata[5:3] == 3'b001));
`endif
							/* enable int on next rx char */
							if (wdata[5:3] == 3'b100)
								rx_first_b<=1;
						end else begin
							/* State REGISTER: This write is to selected register */
`ifdef DEBUG_SCC
							$display("SCC_WR_SELECTED: ch=B rindex=%x wdata=%02x (WR%d)",
								rindex_b, wdata, rindex_b);
`endif
							/* Reset happens at top of control access block */
						end
					end
				end else begin
					/* Reads from control register */
`ifdef DEBUG_SCC
					$display("SCC_RD_CTRL: ch=%s rindex=%x (RR%d)",
						rs[0] ? "A" : "B", rs[0] ? rindex_a : rindex_b, rs[0] ? rindex_a : rindex_b);
`endif
					/* Reset happens at top of control access block */
				end
			end else begin
				if (we) begin
					// WR8: Transmit buffer write
					if (rs[0]) begin
						// Channel A: Write to TX buffer and potentially transfer immediately
						if (tx_buffer_full_a) begin
							$display("SCC_WR8_WARNING: ch=A tx buffer full (data=%02x will overwrite)", wdata);
						end
						tx_data_a <= wdata;
						// If UART is idle, mark buffer as empty (will transfer this cycle)
						// If UART is busy, mark buffer as full (will transfer later)
						tx_buffer_full_a <= tx_busy_a;  // full only if UART busy
						wr_data_a <= !tx_busy_a;  // Signal immediate transfer if UART idle
						$display("SCC_WR8_BUFFER: ch=A data=%02x buffer_full=%b tx_busy=%b immediate_xfer=%b",
							wdata, tx_buffer_full_a, tx_busy_a, !tx_busy_a);
					end
					else begin
						// Channel B: Write to TX buffer and potentially transfer immediately
						if (tx_buffer_full_b) begin
							$display("SCC_WR8_WARNING: ch=B tx buffer full (data=%02x will overwrite)", wdata);
						end
						tx_data_b <= wdata;
						// If UART is idle, mark buffer as empty (will transfer this cycle)
						// If UART is busy, mark buffer as full (will transfer later)
						tx_buffer_full_b <= tx_busy_b;  // full only if UART busy
						wr_data_b <= !tx_busy_b;  // Signal immediate transfer if UART idle
						$display("SCC_WR8_BUFFER: ch=B data=%02x buffer_full=%b tx_busy=%b immediate_xfer=%b",
							wdata, tx_buffer_full_b, tx_busy_b, !tx_busy_b);
					end
					end
				else begin
					// RX FIFO dequeue is handled atomically above via deq_rx_a / deq_rx_b
				end
			end
			end  // end if (cen && cs)

		// TX Buffer transfer logic: Transfer from buffer to UART when buffer has data and UART is ready
		// Channel A: Transfer buffer to UART when buffer full and UART not busy
		if (tx_buffer_full_a && !tx_busy_a) begin
			uart_tx_data_a <= tx_data_a;
			uart_tx_wr_a <= 1;
			tx_buffer_full_a <= 0;  // Buffer now empty
			$display("SCC_TX_BUFFER_TRANSFER: ch=A data=%02x buffer->uart", tx_data_a);
		end

		// Channel B: Transfer buffer to UART when buffer full and UART not busy
		if (tx_buffer_full_b && !tx_busy_b) begin
			uart_tx_data_b <= tx_data_b;
			uart_tx_wr_b <= 1;
			tx_buffer_full_b <= 0;  // Buffer now empty
			$display("SCC_TX_BUFFER_TRANSFER: ch=B data=%02x buffer->uart", tx_data_b);
		end
		end  // end else (not reset)
	end  // end always@(posedge clk)

	/* Reset logic (write to WR9 cmd)
	 *
	 * Note about resets: Some bits are documented as unchanged/undefined on
	 * HW reset by the doc. We apply this to channel and soft resets, however
	 * we _do_ reset every bit on an external HW reset in this implementation
	 * to make the FPGA & synthesis tools happy.
	 */
	// FIX: Use rindex_latch for all write register operations since rindex only updates when cs=0
	assign reset   = ((wreg_a | wreg_b) & (rindex_latch == 9) & (wdata[7:6] == 2'b11)) | reset_hw;
	// Reset channel A on: WR9 with bits 7:6 = 10 (channel A reset) OR 11 (hardware reset)
	assign reset_a = ((wreg_a | wreg_b) & (rindex_latch == 9) & ((wdata[7:6] == 2'b10) | (wdata[7:6] == 2'b11))) | reset;
	// Reset channel B on: WR9 with bits 7:6 = 01 (channel B reset) OR 11 (hardware reset)
	assign reset_b = ((wreg_a | wreg_b) & (rindex_latch == 9) & ((wdata[7:6] == 2'b01) | (wdata[7:6] == 2'b11))) | reset;

	// Debug: Show resets
	always @(posedge clk) begin
		if (cen) begin
			if (reset) $display("SCC_RESET: Hardware reset triggered");
			if (reset_a) $display("SCC_RESET: Channel A reset triggered");
			if (reset_b) $display("SCC_RESET: Channel B reset triggered");
		end
	end

	/* WR1
	 * Reset: bit 5 and 2 unchanged */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr1_a <= 0;
		else if(cen) begin
			if (reset_a)
			  wr1_a <= { 2'b00, wr1_a[5], 2'b00, wr1_a[2], 2'b00 };
			else if (wreg_a && rindex_latch == 1)
			  wr1_a <= wdata;
		end
	end
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr1_b <= 0;
		else if(cen) begin
			if (reset_b)
			  wr1_b <= { 2'b00, wr1_b[5], 2'b00, wr1_b[2], 2'b00 };
			else if (wreg_b && rindex_latch == 1)
			  wr1_b <= wdata;
		end
	end

	/* WR2
	 * Reset: unchanged 
	 */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr2 <= 0;
		else if (cen && (wreg_a || wreg_b) && rindex_latch == 2)
		  wr2 <= wdata;			
	end

	/* WR3
	 * Reset: unchanged 
	 */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr3_a <= 0;
		else if (cen && wreg_a && rindex_latch == 3)
		  wr3_a <= wdata;
	end
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr3_b <= 0;		
		else if (cen && wreg_b && rindex_latch == 3)
		  wr3_b <= wdata;
	end
	/* WR4
	 * Reset: unchanged 
	 */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr4_a <= 0;
		else if (cen && wreg_a && rindex_latch == 4)
		  wr4_a <= wdata;
	end
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr4_b <= 0;		
		else if (cen && wreg_b && rindex_latch == 4)
		  wr4_b <= wdata;
	end

	/* WR5
	 * Reset: Bits 7,4,3,2,1 to 0
	 */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr5_a <= 0;
		else if(cen) begin
			if (reset_a)
			  wr5_a <= { 1'b0, wr5_a[6:5], 4'b0000, wr5_a[0] };			
			else if (wreg_a && rindex_latch == 5)
			  wr5_a <= wdata;
		end
	end
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr5_b <= 0;
		else if(cen) begin
			if (reset_b)
			  wr5_b <= { 1'b0, wr5_b[6:5], 4'b0000, wr5_b[0] };			
			else if (wreg_b && rindex_latch == 5)
			  wr5_b <= wdata;
		end
	end

	/* WR8 : write data to serial port -- a or b?
	 * 
	 */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw) begin
			wr8_a <= 0;
			wr8_wr_a <= 1'b0;
		end
		else if (cen && (rs[1] & we ) && rindex == 8) begin
			wr8_wr_a <= 1'b1;
			wr8_a <= wdata;			
		end
		else begin
	          wr8_wr_a <= 1'b0;
		end
	end

	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw) begin
		  wr8_b <= 0;
	          wr8_wr_b <= 1'b0;
		end
		else if (cen && (wreg_b ) && rindex == 8)
		begin
	          wr8_wr_b <= 1'b1;
		  wr8_b <= wdata;			
		end
		else
		begin
	          wr8_wr_b <= 1'b0;
		end
	end
	
	/* WR9. Special: top bits are reset, handled separately, bottom
	 * bits are only reset by a hw reset
	 */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr9 <= 0;
		else if (cen && (wreg_a || wreg_b) && rindex_latch == 9)
		  wr9 <= wdata[5:0];			
	end

	/* WR10
	 * Reset: all 0, except chanel reset retains 6 and 5
	 */
	always@(posedge clk) begin  // sync reset: reset/reset_a/b are decoded from bus signals and can glitch
		if (reset)
		  wr10_a <= 0;
		else if(cen) begin
			if (reset_a)
			  wr10_a <= { 1'b0, wr10_a[6:5], 5'b00000 };
			else if (wreg_a && rindex_latch == 10)
			  wr10_a <= wdata;
		end		
	end
	always@(posedge clk) begin  // sync reset: reset/reset_a/b are decoded from bus signals and can glitch
		if (reset)
		  wr10_b <= 0;
		else if(cen) begin
			if (reset_b)
			  wr10_b <= { 1'b0, wr10_b[6:5], 5'b00000 };
			else if (wreg_b && rindex_latch == 10)
			  wr10_b <= wdata;
		end		
	end

	/* WR11
	 * Reset: 0x08 (RxC = RTxC [00], TxC = TRxC [01]) per Z85C30 spec
	 */
	always@(posedge clk) begin
		if (reset || reset_a) begin
		  wr11_a         <= 8'h08;
		  wr11_written_a <= 1'b0;
		end else if (cen && wreg_a && rindex_latch == 11) begin
		  wr11_a         <= wdata;
		  wr11_written_a <= 1'b1;
		end
	end
	always@(posedge clk) begin
		if (reset || reset_b) begin
		  wr11_b         <= 8'h08;
		  wr11_written_b <= 1'b0;
		end else if (cen && wreg_b && rindex_latch == 11) begin
		  wr11_b         <= wdata;
		  wr11_written_b <= 1'b1;
		end
	end

	/* WR12
	 * Reset: Unchanged
	 */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr12_a <= 0;
		else if (cen && wreg_a && rindex_latch == 12)
		  wr12_a <= wdata;
	end
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr12_b <= 0;		
		else if (cen && wreg_b && rindex_latch == 12)
		  wr12_b <= wdata;
	end

	/* WR13
	 * Reset: Unchanged
	 */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr13_a <= 0;
		else if (cen && wreg_a && rindex_latch == 13)
		  wr13_a <= wdata;
	end
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr13_b <= 0;		
		else if (cen && wreg_b && rindex_latch == 13)
		  wr13_b <= wdata;
	end

	/* WR14
	 * Reset: Full reset maintains top 2 bits. Local Loopback (D4), Auto Echo
	 * (D3) and BR Generator Enable (D0) must be OFF after reset per the Zilog
	 * spec -- so D4 stays 0 (do NOT power up in local loopback).
	 * Chan reset also maintains bottom 2 bits.
	 */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr14_a <= 0;
		else if(cen) begin
			if (reset)
			  wr14_a <= { wr14_a[7:6], 6'b100000 };
			else if (reset_a)
			  wr14_a <= { wr14_a[7:6], 4'b1000, wr14_a[1:0] };
			else if (wreg_a && rindex_latch == 14) begin
			  wr14_a <= wdata;
			  if (wdata[4])
			    $display("SCC_LOOPBACK: Local loopback ENABLED (WR14=%02x)", wdata);
			  else if (wr14_a[4])
			    $display("SCC_LOOPBACK: Local loopback DISABLED (WR14=%02x)", wdata);
			end
		end		
	end
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw)
		  wr14_b <= 0;
		else if(cen) begin
			if (reset)
			  wr14_b <= { wr14_b[7:6], 6'b100000 };
			else if (reset_b)
			  wr14_b <= { wr14_b[7:6], 4'b1000, wr14_b[1:0] };
			else if (wreg_b && rindex_latch == 14)
			  wr14_b <= wdata;
		end		
	end

	/* WR15 */
	always@(posedge clk) begin  // sync reset: reset/reset_a/b are decoded from bus signals and can glitch
		if (reset) begin
		  wr15_a <= 8'b11111000;
		  wr15_b <= 8'b11111000;
		end else if (cen) begin
		  if(wreg_a && rindex_latch == 15) begin
		    wr15_a <= wdata;
		    $display("SCC_WR15_WRITE: Channel A: wdata=%02x -> wr15_a", wdata);
		  end
		  if(wreg_b && rindex_latch == 15) begin
		    wr15_b <= wdata;
		    $display("SCC_WR15_WRITE: Channel B: wdata=%02x -> wr15_b", wdata);
		  end
		end
	end
	
	/* Read data mux - uses rindex_latch for immediate response */
	wire [7:0] rdata_mux;
	assign rdata_mux = rs[1] && rs[0]            ? rx_front_a :  // Channel A data (C03B, rs=11)
		       rs[1] && !rs[0]           ? rx_front_b :  // Channel B data (C03A, rs=10)
		       rindex_latch ==  0 && rs[0] ? rr0_a :
		       rindex_latch ==  0          ? rr0_b :
		       rindex_latch ==  1 && rs[0] ? rr1_a :
		       rindex_latch ==  1          ? rr1_b :
		       rindex_latch ==  2 && rs[0] ? wr2 :
		       rindex_latch ==  2          ? rr2_b :
		       rindex_latch ==  3 && rs[0] ? rr3_a :
		       rindex_latch ==  3          ? 8'h00 :
		       rindex_latch ==  4 && rs[0] ? rr0_a :
		       rindex_latch ==  4          ? rr0_b :
		       rindex_latch ==  5 && rs[0] ? rr1_a :
		       rindex_latch ==  5          ? rr1_b :
		       rindex_latch ==  6 && rs[0] ? wr2 :
		       rindex_latch ==  6          ? rr2_b :
		       rindex_latch ==  7 && rs[0] ? rr3_a :
		       rindex_latch ==  7          ? 8'h00 :

		       rindex_latch ==  8 && rs[0] ? rx_front_a :  // RR8 also returns FIFO head
		       rindex_latch ==  8          ? rx_front_b :
		       rindex_latch ==  9 && rs[0] ? wr13_a :
		       rindex_latch ==  9          ? wr13_b :
		       rindex_latch == 10 && rs[0] ? rr10_a :
		       rindex_latch == 10          ? rr10_b :
		       rindex_latch == 11 && rs[0] ? rr15_a :
		       rindex_latch == 11          ? rr15_b :
		       rindex_latch == 12 && rs[0] ? wr12_a :
		       rindex_latch == 12          ? wr12_b :
		       rindex_latch == 13 && rs[0] ? wr13_a :
		       rindex_latch == 13          ? wr13_b :
		       rindex_latch == 14 && rs[0] ? rr10_a :
		       rindex_latch == 14          ? rr10_b :
		       rindex_latch == 15 && rs[0] ? rr15_a :
		       rindex_latch == 15          ? rr15_b : 8'hff;

	assign rdata = rdata_mux;

	// Debug: Log control register reads
`ifdef DEBUG_SCC
	always@(posedge clk) begin
		if (cs && ~we && ~rs[1]) begin
			$display("SCC_CTRL_READ: ch=%s rindex=%x rindex_latch=%x data=%02x (RR%d) rr0=%02x state=%d",
				rs[0] ? "A" : "B", rindex, rindex_latch, rdata_mux, rindex_latch,
				rs[0] ? rr0_a : rr0_b, rs[0] ? scc_state_a : scc_state_b);
			// Special debug for RR15
			if (rindex_latch == 15) begin
				$display("  SCC_RR15_READ: ch=%s wr15_a=%02x wr15_b=%02x rr15_a=%02x rr15_b=%02x returning=%02x",
					rs[0] ? "A" : "B", wr15_a, wr15_b, rr15_a, rr15_b, rdata_mux);
			end
		end
		// Debug: Log data register reads
		if (cs && ~we && rs[1]) begin
			$display("SCC_DATA_READ: ch=%s data=%02x fifo_pos=%d",
				rs[0] ? "A" : "B", rdata_mux, rs[0] ? rx_count_a : rx_count_b);
		end
	end
`endif
	/* RR0: in WR14[4] Local Loopback, internal RTS (WR5[1]) loops to CTS and DTR (WR5[7]) loops to DCD */
	wire cts_live_a = local_loopback_a ? wr5_a[1] : ~cts;
	wire dcd_live_a = local_loopback_a ? wr5_a[7] :  dcd_a;
	wire cts_live_b = local_loopback_b ? wr5_b[1] : ~cts_b;
	wire dcd_live_b = local_loopback_b ? wr5_b[7] :  dcd_b;

	assign rr0_a = { 1'b0, /* Break */
			 eom_latch_a, /* Tx Underrun/EOM */
			 (latch_open_a | ~wr15_a[5]) ? cts_live_a : cts_latch_a, /* CTS: live unless CTS IE set and latched */
			 1'b0, /* Sync/Hunt */
			 (latch_open_a | ~wr15_a[3]) ? dcd_live_a : dcd_latch_a, /* DCD: live unless DCD IE set and latched */
			 tx_empty_latch_a, /* Tx Empty */
			 zc_status_a, /* Zero Count */
			 (rx_count_a != 7'd0)  /* Rx Available */
			 };

	// Debug: Show RR0 composition when reading from control register
`ifdef DEBUG_SCC
	always @(posedge clk) begin
		if (cen && cs && !we && !rs[1] && rs[0] && rindex == 0) begin
			$display("SCC_RR0_READ: ch=A rr0=%02x eom=%b tx_empty=%b rx_avail=%b (fifo_pos=%d)",
			         rr0_a, eom_latch_a, tx_empty_latch_a, (rx_count_a != 7'd0), rx_count_a);
		end
	end
`endif
	assign rr0_b = { 1'b0, /* Break */
			 eom_latch_b, /* Tx Underrun/EOM */
			 (latch_open_b | ~wr15_b[5]) ? cts_live_b : cts_latch_b, /* CTS: live unless CTS IE set and latched */
			 1'b0, /* Sync/Hunt */
			 (latch_open_b | ~wr15_b[3]) ? dcd_live_b : dcd_latch_b, /* DCD: live unless DCD IE set and latched */
			 tx_empty_latch_b, /* Tx Empty */
			 zc_status_b, /* Zero Count */
			 (rx_count_b != 7'd0)  /* Rx Available */
			 };

	// Latched RX error flags for RR1 (cleared by WR0 Error Reset cmd 3'b110 or channel reset).
	// Note: rxuart clears o_parity_err/o_frame_err on the same posedge it asserts o_wr, so sample 1-clk delayed too.
	reg rx_parity_err_lat_a, rx_frame_err_lat_a;
	reg rx_parity_err_lat_b, rx_frame_err_lat_b;
	reg parity_err_a_d, frame_err_a_d, parity_err_b_d, frame_err_b_d;
	wire do_errreset_a = wreg_a & (rindex_latch == 0) & (wdata[5:3] == 3'b110);
	wire do_errreset_b = wreg_b & (rindex_latch == 0) & (wdata[5:3] == 3'b110);

	always @(posedge clk) begin
		parity_err_a_d <= parity_err_a;
		frame_err_a_d  <= frame_err_a;
		parity_err_b_d <= parity_err_b;
		frame_err_b_d  <= frame_err_b;
		if (reset || reset_a || do_errreset_a) begin
			rx_parity_err_lat_a <= 1'b0;
			rx_frame_err_lat_a  <= 1'b0;
			rx_overrun_lat_a    <= 1'b0;
		end else if (rx_wr_a) begin
			if (parity_err_a | parity_err_a_d) rx_parity_err_lat_a <= 1'b1;
			if (frame_err_a  | frame_err_a_d)  rx_frame_err_lat_a  <= 1'b1;
			if ((rx_count_a >= 7'd64) && !deq_rx_a) rx_overrun_lat_a <= 1'b1;
		end
		if (reset || reset_b || do_errreset_b) begin
			rx_parity_err_lat_b <= 1'b0;
			rx_frame_err_lat_b  <= 1'b0;
			rx_overrun_lat_b    <= 1'b0;
		end else if (rx_wr_b) begin
			if (parity_err_b | parity_err_b_d) rx_parity_err_lat_b <= 1'b1;
			if (frame_err_b  | frame_err_b_d)  rx_frame_err_lat_b  <= 1'b1;
			if ((rx_count_b >= 7'd64) && !deq_rx_b) rx_overrun_lat_b <= 1'b1;
		end
	end

	/* RR1 */
	assign rr1_a = { 1'b0, /* End of frame */
			 rx_frame_err_lat_a,  /* CRC/Framing error */
			 rx_overrun_lat_a,    /* Rx Overrun error */
			 rx_parity_err_lat_a, /* Parity error */
			 1'b0, /* Residue code 2 (bit 3) - 0 in async mode */
			 1'b0, /* Residue code 1 (bit 2) - 0 in async mode */
			 1'b0, /* Residue code 0 (bit 1) - 0 in async mode */
			 ~tx_busy_a  /* All sent */
			 };

assign rr1_b = { 1'b0, /* End of frame */
            rx_frame_err_lat_b,  /* CRC/Framing error */
            rx_overrun_lat_b,    /* Rx Overrun error */
            rx_parity_err_lat_b, /* Parity error */
            1'b0, /* Residue code 2 (bit 3) - 0 in async mode */
            1'b0, /* Residue code 1 (bit 2) - 0 in async mode */
            1'b0, /* Residue code 0 (bit 1) - 0 in async mode */
            ~tx_busy_b  /* All sent */
            };
	
    /* RR2 (Chan B returns status-modified vector; Chan A returns unmodified WR2).
     * Z8530 spec:
     *   WR9[4] (SH/SL) == 0 (Status Low):  bits [3:1] <= {V3, V2, V1}
     *   WR9[4] (SH/SL) == 1 (Status High): bits [6:4] <= {V1, V2, V3} (bit-reversed!)
     */
    assign rr2_b = wr9[4]
                   ? { wr2[7], rr2_vec_stat[0], rr2_vec_stat[1], rr2_vec_stat[2], wr2[3:0] }
                   : { wr2[7:4], rr2_vec_stat[2:0], wr2[0] };
	

	/* RR3 (Chan A only) */
	assign rr3_a = { 2'b0,
			 rx_irq_pend_a, /* Rx interrupt pending */
			 tx_irq_pend_a, /* Tx interrupt pending */
			 ex_irq_pend_a, /* Status/Ext interrupt pending */
			 rx_irq_pend_b,
			 tx_irq_pend_b,
			 ex_irq_pend_b
			};

	/* RR10 - Miscellaneous Status
	 * D7: One Clock Missing
	 * D6: Two Clocks Missing
	 * D5: Reserved (0)
	 * D4: Loop Sending - SDLC Loop mode only (WR10); not local loopback
	 * D3-D2: Reserved (0)
	 * D1: On Loop - SDLC Loop mode only (WR10); not local loopback (WR14[4])
	 * D0: Reserved (0)
	 * We do not implement SDLC Loop mode, so On Loop / Loop Sending read 0.
	 */
	assign rr10_a = { 1'b0, /* One clock missing */
			  1'b0, /* Two clocks missing */
			  1'b0,
			  1'b0, /* Loop Sending - SDLC loop mode (not implemented) */
			  1'b0,
			  1'b0,
			  1'b0, /* On Loop - SDLC loop mode (not implemented) */
			  1'b0
			  };
	assign rr10_b = { 1'b0, /* One clock missing */
			  1'b0, /* Two clocks missing */
			  1'b0,
			  1'b0, /* Loop Sending - SDLC loop mode (not implemented) */
			  1'b0,
			  1'b0,
			  1'b0, /* On Loop - SDLC loop mode (not implemented) */
			  1'b0
			  };
	
	/* RR15 */
	assign rr15_a = { wr15_a[7],
			  wr15_a[6],
			  wr15_a[5],
			  wr15_a[4],
			  wr15_a[3],
			  1'b0,
			  wr15_a[1],
			  1'b0
			  };

	assign rr15_b = { wr15_b[7],
			  wr15_b[6],
			  wr15_b[5],
			  wr15_b[4],
			  wr15_b[3],
			  1'b0,
			  wr15_b[1],
			  1'b0
			  };
	
	/* Interrupts. Simplified for now
	 *
	 * Need to add latches. Tx irq is latched when buffer goes from full->empty,
	 * it's not a permanent state. For now keep it clear. Will have to fix that.
	* TODO: AJS - look at tx and interrupt logic
	 */
	 
	 /*
	 The TxIP is reset either by writing data to the transmit buffer or by issuing the Reset Tx Int command in WR0
	 */

reg tx_busy_a_r;

// Track TX busy for channel B
reg tx_busy_b_r;

	reg tx_int_latch_a;
	reg tx_int_latch_b;



always @(posedge clk) begin

        tx_busy_a_r <= tx_busy_a;

end

always @(posedge clk) begin
        tx_busy_b_r <= tx_busy_b;
end



	always@(posedge clk) begin

		if (reset | reset_a) begin

			tx_int_latch_a <= 1'b0;

		end else begin

			// Clear on ADATA write

			if (cs && we && rs[1] && rs[0]) begin

				tx_int_latch_a <= 1'b0;

			end

			// Clear on WR8 write

			if (cep && (wreg_a && rindex_latch == 8)) begin

				tx_int_latch_a <= 1'b0;

			end

			// Clear on Reset Tx Interrupt Pending command (WR0) - command 5 = 3'b101

			if (wreg_a & (rindex_latch == 0) & (wdata[5:3] == 3'b101)) begin

				tx_int_latch_a <= 0;

			end



			// Set on TX complete (busy 1->0), if TX interrupts are enabled

			if (tx_busy_a_r == 1'b1 && tx_busy_a == 1'b0) begin

				tx_int_latch_a <= 1'b1;

			end

		end

	end

	// TX interrupt latch for Channel B (mirrors Channel A logic)
	always@(posedge clk) begin
		if (reset | reset_b) begin
			tx_int_latch_b <= 1'b0;
		end else begin
			// Clear on BDATA write (rs[1]=1, rs[0]=0)
			if (cs && we && rs[1] && !rs[0]) begin
				tx_int_latch_b <= 1'b0;
			end
			// Clear on WR8 write for Channel B
			if (cep && (wreg_b && rindex_latch == 8)) begin
				tx_int_latch_b <= 1'b0;
			end
			// Clear on Reset Tx Interrupt Pending command (WR0) for Channel B - command 5 = 3'b101
			if (wreg_b & (rindex_latch == 0) & (wdata[5:3] == 3'b101)) begin
				tx_int_latch_b <= 0;
			end
			// Set on TX complete (busy 1->0)
			if (tx_busy_b_r == 1'b1 && tx_busy_b == 1'b0) begin
				tx_int_latch_b <= 1'b1;
			end
		end
	end

	 wire wreq_n;

	//assign rx_irq_pend_a =  rx_wr_a_latch & ( (wr1_a[3] &&  ~wr1_a[4])|| (~wr1_a[3] &&  wr1_a[4])) & wr3_a[0];	/* figure out the interrupt on / off */

	//assign rx_irq_pend_a =  rx_wr_a_latch & ( (wr1_a[3] &  ~wr1_a[4])| (~wr1_a[3] &  wr1_a[4])) & wr3_a[0];	/* figure out the interrupt on / off */



	/* figure out the interrupt on / off */

	/* rx enable: wr3_a[0] */

	/* wr1_a  4  3

	          0  0  = rx int disable

	          0  1  = rx int on first char or special

				 1  0  = rx int on all rx chars or special

				 1  1  = rx int on special cond only

	*/

	//                       rx enable   char waiting           01,10 only             first char

	assign rx_irq_pend_a =   wr3_a[0] & (rx_count_a != 7'd0) & (wr1_a[3] ^ wr1_a[4]) & ((wr1_a[3] & rx_first_a )|(wr1_a[4]));



//	assign tx_irq_pend_a = 0;

//	assign tx_irq_pend_a = tx_busy_a & wr1_a[1];



		// Use falling-edge TX latch as interrupt pending (TX buffer empty)

		assign tx_irq_pend_a = wr1_a[1] & tx_int_latch_a;
//assign tx_irq_pend_a =  wr1_a[1]; /* Tx always empty for now */

   wire cts_interrupt = wr1_a[0] &&  wr15_a[5] || (tx_busy_a_r ==1 && tx_busy_a==0) || (tx_busy_a_r ==0 && tx_busy_a==1);/* if cts changes */

	assign ex_irq_pend_a = ex_irq_ip_a | zc_irq_ip_a ;
	// Channel B RX interrupt: same logic as Channel A
	//                         rx enable   char waiting           01,10 only             first char
	assign rx_irq_pend_b =   wr3_b[0] & (rx_count_b != 7'd0) & (wr1_b[3] ^ wr1_b[4]) & ((wr1_b[3] & rx_first_b )|(wr1_b[4]));
	// Channel B TX interrupt: use falling-edge TX latch (buffer empty)
	assign tx_irq_pend_b = wr1_b[1] & tx_int_latch_b;
	assign ex_irq_pend_b = ex_irq_ip_b | zc_irq_ip_b;

	assign _irq = ~(wr9[3] & (rx_irq_pend_a |
				  
				  
				  rx_irq_pend_b |
				  tx_irq_pend_a |
				  tx_irq_pend_b |
				  ex_irq_pend_a |
				  ex_irq_pend_b));

	/* XXX Verify that... also missing special receive condition */
	assign rr2_vec_stat = rx_irq_pend_a ? 3'b110 :
			      tx_irq_pend_a ? 3'b100 :
			      ex_irq_pend_a ? 3'b101 :
			      rx_irq_pend_b ? 3'b010 :
			      tx_irq_pend_b ? 3'b000 :
			      ex_irq_pend_b ? 3'b001 : 3'b011;
	
	/* External/Status interrupt & latch logic */
	assign do_extreset_a = wreg_a & (rindex_latch == 0) & (wdata[5:3] == 3'b010);
	assign do_extreset_b = wreg_b & (rindex_latch == 0) & (wdata[5:3] == 3'b010);

	/* Internal IP bit set if latch different from source and
	 * corresponding interrupt is enabled in WR15.
	 * Note: External pin changes must latch & assert IRQ asynchronously to cep (cs),
	 * because DCD/CTS transitions happen while the CPU is not accessing $C038-$C03B!
	 */
	wire cts_ip_b;
	assign dcd_ip_a = (dcd_live_a != dcd_latch_a) & wr15_a[3];
	assign cts_ip_a = (cts_live_a != cts_latch_a) & wr15_a[5];
	assign dcd_ip_b = (dcd_live_b != dcd_latch_b) & wr15_b[3];
	assign cts_ip_b = (cts_live_b != cts_latch_b) & wr15_b[5];

	/* Latches close when an enabled IP bit is set and latches
	 * are currently open
	 */
	assign do_latch_a = latch_open_a & (dcd_ip_a | cts_ip_a);
	assign do_latch_b = latch_open_b & (dcd_ip_b | cts_ip_b);

	/* "Master" interrupt, set when latch close & WR1[0] is set */
	always@(posedge clk) begin
		if (reset || reset_a)
		  ex_irq_ip_a <= 1'b0;
		else if (cep && do_extreset_a)
		  ex_irq_ip_a <= 1'b0;
		else if (do_latch_a && wr1_a[0])
		  ex_irq_ip_a <= 1'b1;
	end
	always@(posedge clk) begin
		if (reset || reset_b)
		  ex_irq_ip_b <= 1'b0;
		else if (cep && do_extreset_b)
		  ex_irq_ip_b <= 1'b0;
		else if (do_latch_b && wr1_b[0])
		  ex_irq_ip_b <= 1'b1;
	end

	/* Baud Rate Generator 16-bit down counter + Zero Count (per Zilog spec:
	 * BRG = 16-bit down counter with time constant WR12/WR13; a "zero count"
	 * External/Status condition is generated each time it counts through 0).
	 *
	 * This free-runs on clk (NOT gated by cep/bus access) so the Zero Count
	 * interrupt fires while the CPU spins -- e.g. the IIgs Diagnostic "Serial
	 * Internal Test", which enables the BRG (WR14 D0) with Zero Count IE
	 * (WR15 D1) and waits for two ZC interrupts. ~/4 prescale of the 14.32MHz
	 * clk approximates the SCC PCLK. The ZC interrupt only asserts when
	 * WR15 D1 (ZC IE) and WR1 D0 (ext/status master IE) are set, so normal
	 * serial (which never enables ZC IE) is unaffected. */
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw) begin
			brg_pre_a   <= 2'd0;
			brg_cnt_a   <= 16'd0;
			zc_status_a <= 1'b0;
			zc_irq_ip_a <= 1'b0;
		end else if (reset || reset_a) begin
			brg_pre_a   <= 2'd0;
			brg_cnt_a   <= { wr13_a, wr12_a };
			zc_status_a <= 1'b0;
			zc_irq_ip_a <= 1'b0;
		end else begin
			/* Reset Ext/Status Interrupts (WR0 cmd 010) clears the latch */
			if (do_extreset_a) begin
				zc_status_a <= 1'b0;
				zc_irq_ip_a <= 1'b0;
			end
			if (!wr14_a[0]) begin
				brg_pre_a <= 2'd0;
				brg_cnt_a <= { wr13_a, wr12_a };   /* BRG disabled: hold reloaded */
			end else begin
				brg_pre_a <= brg_pre_a + 2'd1;
				if (brg_pre_a == 2'd3) begin
					if (brg_cnt_a == 16'd0) begin
						brg_cnt_a   <= { wr13_a, wr12_a };  /* reload time constant */
						zc_status_a <= 1'b1;                /* set Zero Count (RR0 D1) */
						if (wr15_a[1] & wr1_a[0])           /* ZC IE & ext/status IE */
						  zc_irq_ip_a <= 1'b1;
					end else
						brg_cnt_a <= brg_cnt_a - 16'd1;
				end
			end
		end
	end
	always@(posedge clk or posedge reset_hw) begin
		if (reset_hw) begin
			brg_pre_b   <= 2'd0;
			brg_cnt_b   <= 16'd0;
			zc_status_b <= 1'b0;
			zc_irq_ip_b <= 1'b0;
		end else if (reset || reset_b) begin
			brg_pre_b   <= 2'd0;
			brg_cnt_b   <= { wr13_b, wr12_b };
			zc_status_b <= 1'b0;
			zc_irq_ip_b <= 1'b0;
		end else begin
			if (do_extreset_b) begin
				zc_status_b <= 1'b0;
				zc_irq_ip_b <= 1'b0;
			end
			if (!wr14_b[0]) begin
				brg_pre_b <= 2'd0;
				brg_cnt_b <= { wr13_b, wr12_b };
			end else begin
				brg_pre_b <= brg_pre_b + 2'd1;
				if (brg_pre_b == 2'd3) begin
					if (brg_cnt_b == 16'd0) begin
						brg_cnt_b   <= { wr13_b, wr12_b };
						zc_status_b <= 1'b1;
						if (wr15_b[1] & wr1_b[0])
						  zc_irq_ip_b <= 1'b1;
					end else
						brg_cnt_b <= brg_cnt_b - 16'd1;
				end
			end
		end
	end

	/* Latch open/close control & status latches */
	always@(posedge clk) begin
		if (reset || reset_a) begin
			latch_open_a <= 1'b1;
			dcd_latch_a  <= dcd_live_a;
			cts_latch_a  <= cts_live_a;
		end else if (cep && do_extreset_a) begin
			latch_open_a <= 1'b1;
			dcd_latch_a  <= dcd_live_a;
			cts_latch_a  <= cts_live_a;
		end else if (do_latch_a) begin
			latch_open_a <= 1'b0;
			dcd_latch_a  <= dcd_live_a;
			cts_latch_a  <= cts_live_a;
		end else if (latch_open_a) begin
			dcd_latch_a  <= dcd_live_a;
			cts_latch_a  <= cts_live_a;
		end
	end
	always@(posedge clk) begin
		if (reset || reset_b) begin
			latch_open_b <= 1'b1;
			dcd_latch_b  <= dcd_live_b;
			cts_latch_b  <= cts_live_b;
		end else if (cep && do_extreset_b) begin
			latch_open_b <= 1'b1;
			dcd_latch_b  <= dcd_live_b;
			cts_latch_b  <= cts_live_b;
		end else if (do_latch_b) begin
			latch_open_b <= 1'b0;
			dcd_latch_b  <= dcd_live_b;
			cts_latch_b  <= cts_live_b;
		end else if (latch_open_b) begin
			dcd_latch_b  <= dcd_live_b;
			cts_latch_b  <= cts_live_b;
		end
	end

	/* EOM (End of Message/Tx Underrun) latches
	 * Reset: Z85C30 spec says RR0 bit D6 has reset default value of 0
	 * Apple IIgs diagnostic expects 0 after reset (per Z85C30 spec)
	 * WR0 command: bits 7:6 = 11 → "Reset Tx Underrun/EOM Latch" → clear to 0
	 */
	// Channel A EOM latch
	always@(posedge clk) begin  // sync reset: reset/reset_a/b are decoded from bus signals and can glitch
		if (reset) begin
			eom_latch_a <= 1'b0;  // Reset: EOM cleared (Z85C30 spec default)
		end else if (reset_a) begin
			eom_latch_a <= 1'b0;  // Channel reset: EOM cleared
		end else if(cep) begin
			// WR0 command: Reset Tx Underrun/EOM Latch (bits 7:6 = 11)
			if (wreg_a && rindex_latch == 0 && wdata[7:6] == 2'b11) begin
				eom_latch_a <= 1'b0;  // Clear EOM latch
			end
			// Future enhancement: Set EOM on actual transmit underrun
			// if (tx_underrun_detected_a) eom_latch_a <= 1'b1;
		end
	end

	// Channel B EOM latch
	always@(posedge clk) begin  // sync reset: reset/reset_a/b are decoded from bus signals and can glitch
		if (reset) begin
			eom_latch_b <= 1'b0;  // Reset: EOM cleared (Z85C30 spec default)
		end else if (reset_b) begin
			eom_latch_b <= 1'b0;  // Channel reset: EOM cleared
		end else if(cep) begin
			// WR0 command: Reset Tx Underrun/EOM Latch (bits 7:6 = 11)
			if (wreg_b && rindex_latch == 0 && wdata[7:6] == 2'b11) begin
				eom_latch_b <= 1'b0;  // Clear EOM latch
			end
			// Future enhancement: Set EOM on actual transmit underrun
			// if (tx_underrun_detected_b) eom_latch_b <= 1'b1;
		end
	end

	/* TX Empty Latch
	 * Reset: Set to 1 (transmitter empty after reset)
	 * Cleared when writing to WR8 (transmit buffer)
	 * Set when transmission completes (tx_busy goes from 1 to 0)
	 */
	// Channel A TX_EMPTY latch
	always@(posedge clk) begin  // sync reset: reset/reset_a/b are decoded from bus signals and can glitch
		if (reset) begin
			tx_empty_latch_a <= 1'b1;  // Reset: transmitter is empty
`ifdef DEBUG_SCC
			$display("SCC_LATCH: tx_empty_latch_a <= 1 (hardware reset)");
`endif
		end else if (reset_a) begin
			tx_empty_latch_a <= 1'b1;  // Channel reset: transmitter is empty
`ifdef DEBUG_SCC
			$display("SCC_LATCH: tx_empty_latch_a <= 1 (channel reset)");
`endif
    end else begin
        // Combinational detect of ADATA write (channel A data port)
        // Clear TXEMPTY immediately on ADATA write
        if (cs && we && rs[1] && rs[0]) begin
            tx_empty_latch_a <= 1'b0;
`ifdef DEBUG_SCC
            $display("SCC_LATCH: tx_empty_latch_a <= 0 (ADATA write) baud_divid=%d WR4=%02x WR12=%02x WR13=%02x WR14=%02x", baud_divid_speed_a, wr4_a, wr12_a, wr13_a, wr14_a);
`endif
        end
        // Also clear if writing explicit WR8 via control path
        if (cep && (wreg_a && rindex_latch == 8)) begin
            tx_empty_latch_a <= 1'b0;
`ifdef DEBUG_SCC
            $display("SCC_LATCH: tx_empty_latch_a <= 0 (WR8 write)");
`endif
        end
        // Set on TX complete (busy 1->0) independent of bus activity
        if (tx_busy_a_r == 1'b1 && tx_busy_a == 1'b0) begin
            tx_empty_latch_a <= 1'b1;
`ifdef DEBUG_SCC
            $display("SCC_SERIAL_OUT: ch=A byte=%02x time=%0t", tx_data_a, $time);
`endif
        end
    end
	end

	// Channel B TX_EMPTY latch
// Track TX busy and maintain TX empty latch for channel B
always@(posedge clk) begin  // sync reset: reset/reset_a/b are decoded from bus signals and can glitch
        if (reset) begin
                tx_empty_latch_b <= 1'b1;  // Reset: transmitter is empty
        end else if (reset_b) begin
                tx_empty_latch_b <= 1'b1;  // Channel reset: transmitter is empty
    end else begin
        // Combinational detect of BDATA write (channel B data port)
        // Clear TXEMPTY immediately on BDATA write
        if (cs && we && rs[1] && !rs[0]) begin
            tx_empty_latch_b <= 1'b0;
        end
        // Also clear if writing explicit WR8 via control path
        if (cep && (wreg_b && rindex_latch == 8)) begin
            tx_empty_latch_b <= 1'b0;
        end
        // Set on TX complete (busy 1->0)
        if (tx_busy_b_r == 1'b1 && tx_busy_b == 1'b0) begin
            tx_empty_latch_b <= 1'b1;
`ifdef DEBUG_SCC
            $display("SCC_SERIAL_OUT: ch=B byte=%02x time=%0t", tx_data_b, $time);
`endif
        end
    end
end
	


	/* NYI */
//	assign txd = 1;
//	assign rts = 1;

	/* UART */

//wr_3_a
//wr_3_b
// bit 
wire parity_ena_a   = wr4_a[0];
wire parity_even_a  = wr4_a[1];
wire tx_dblstop_a   = (wr4_a[3:2] == 2'b11);
// Z8530 word width: 00=5b, 01=7b, 10=6b, 11=8b -> wbuart: 11=5b, 01=7b, 10=6b, 00=8b = {~z[0], ~z[1]}
wire [1:0] rx_bpc_a = {~wr3_a[6], ~wr3_a[7]};
wire [1:0] tx_bpc_a = {~wr5_a[5], ~wr5_a[6]};

// Channel B parity, stop-bit, and character width configuration
wire parity_ena_b   = wr4_b[0];
wire parity_even_b  = wr4_b[1];
wire tx_dblstop_b   = (wr4_b[3:2] == 2'b11);
wire [1:0] rx_bpc_b = {~wr3_b[6], ~wr3_b[7]};
wire [1:0] tx_bpc_b = {~wr5_b[5], ~wr5_b[6]};
/*
76543210
data>>2 & 3
wr4_a[3:2] 
case(wr4_a[3:2])
2'b00:
// sync mode enable
2'b01:
// 1 stop bit
	stop_bits_a <= 2'b0;
2'b10:
// 1.5 stop bit
	stop_bits_a <= 2'b0;
2'b11:
// 2 stop bit
	stop_bits_a <= 2'b1;
default:
	stop_bits_a <= 2'b0;
endcase

*/
/*
76543210
^__ 76 
wr_3_a[7:6]  -- bits per char

                case (wr_3_a[7:6]})
                        2'b00:  // 5
				bit_per_char_a  <= 2'b11;
                        2'b01:  // 7
				bit_per_char_a  <= 2'b01;
                        2'b10:  // 6 
				bit_per_char_a  <= 2'b10;
                        2'b11:  // 8
				bit_per_char_a  <= 2'b00;
		endcase
*/
/*
300 -- 62.668800 /  =  208896
600 -- 62.668800 /  =  104448
1200-- 62.668800 /  =  69632
2400 -- 62.668800 / 2400 = 26112
4800 -- 62.668800 / 4800  = 13056
9600 -- 62.668800 / 9600 = 6528
1440 -- 62.668800 / 14400 = 4352
19200 -- 62.668800 /  19200= 3264
38400 -- 62.668800 / 28800 =  2176
38400 -- 62.668800 / 38400 =  1632
57600 -- 62.668800 / 57600 = 1088
115200 -- 62.668800 / 115200 = 544
230400 -- 62.668800 / 230400 = 272


32.5 / 115200 = 

*/
// Fast-baud special cases. The ROM self-test (test 06) transmits at 1200 baud
// (WR4=$44/$4C, WR12=$5E, WR13=$00) in local loopback (WR14 bit 4) and expects
// each byte back within ~255 status polls, so in loopback that setting runs fast.
// Outside loopback it is the serial firmware's normal 1200-baud setting and must
// run at the real rate, or nothing on the MiSTer UART can decode it (a PR#2 sent
// ~3.6 Mbaud). Likewise WR12=WR13=0 is a real 57600 baud setting outside loopback.
// The diagnostic disk's external-loopback test (600 baud) needs a loopback
// cable that only the simulator has (--serial-loopback), so it is sim-only.
wire local_loopback_a = wr14_a[4];
wire local_loopback_b = wr14_b[4];
`ifdef SIMULATION
wire sim_ext_loop_fast = 1'b1;
`else
wire sim_ext_loop_fast = 1'b0;
`endif

// Baud rate generator (BRG) and multiplier pipeline (simplified Clemens model)
// Compute clocks_per_baud for txuart/rxuart based on WR12/WR13, WR14 (BRG enable), and WR4 multiplier
// Z8530 async formula: BAUD = Source_Clock / (2 * (WR12/13 + 2) * ClockMode)
// Since our UART uses the core 14.32MHz clock, and we choose Source_Clock=PCLK=14.32MHz,
// clocks_per_baud simplifies to 2 * (N) * ClockMode, where N=(WR13:WR12)+2 and ClockMode ∈ {1,16,32,64}
        function [23:0] select_scc_clock;
            input [1:0]  clk_sel;
            input        trxc_out;
            input        wr11_wr;
            input        brg_en;
            input [1:0]  wr4_cm;
            input [23:0] brg_cpb;
            input [23:0] rtxc_cpb;
            input [23:0] trxc_cpb;
            begin
                if (wr11_wr && (clk_sel == 2'b01) && !trxc_out) begin
                    // External 1.000 MHz TRxC input (Apple MIDI Interface: x32 = 31,250 bps -> 458 ticks),
                    // independent of WR14[0] so BRG Zero-Count 1ms MIDI timer IRQ runs concurrently!
                    select_scc_clock = trxc_cpb;
                end else if ((!wr11_wr || (clk_sel != 2'b01)) && brg_en) begin
                    // Internal Baud Rate Generator (WR13:WR12)
                    select_scc_clock = brg_cpb;
                end else if ((clk_sel == 2'b00) && (wr4_cm != 2'b00)) begin
                    // Direct 3.6864 MHz RTxC crystal (x16=230.4K, x32=115.2K, x64=57.6K)
                    select_scc_clock = rtxc_cpb;
                end else begin
                    select_scc_clock = 24'd1492;
                end
            end
        endfunction

        reg [23:0] baud_divid_rx_a = 24'd1492;
        reg [23:0] baud_divid_tx_a = 24'd1492;

        always @(posedge clk) begin

                reg [7:0]  mult;
                reg [15:0] n_a;
                reg [31:0] mult_n_a;
                reg [31:0] cpb_a;
                reg [31:0] cpb_rtxc_a;
                reg [23:0] brg_cpb_a;
                reg [23:0] rtxc_cpb_a;
                reg [23:0] trxc_cpb_a;
                case (wr4_a[7:6])
                        2'b00: begin mult = 8'd1;  trxc_cpb_a = 24'd14;  end
                        2'b01: begin mult = 8'd16; trxc_cpb_a = 24'd229; end
                        2'b10: begin mult = 8'd32; trxc_cpb_a = 24'd458; end
                        default: begin mult = 8'd64; trxc_cpb_a = 24'd916; end
                endcase
                n_a        = {wr13_a, wr12_a} + 16'd2;
                mult_n_a   = (({16'd0, n_a} << 1) * mult);
                cpb_a      = (mult_n_a * 32'd497) >> 7;
                cpb_rtxc_a = ({24'd0, mult} * 32'd497) >> 7;
                rtxc_cpb_a = (cpb_rtxc_a[23:0] == 24'd0) ? 24'd1 : cpb_rtxc_a[23:0];

                if (local_loopback_a && wr13_a == 8'h00 && wr12_a == 8'h5E && (wr4_a == 8'h44 || wr4_a == 8'h4C))
                    brg_cpb_a = 24'd4;
                else if (sim_ext_loop_fast && wr13_a == 8'h00 && wr12_a == 8'hBE && wr4_a == 8'h4C)
                    brg_cpb_a = 24'd100;
                else if (local_loopback_a && wr12_a == 8'h00 && wr13_a == 8'h00)
                    brg_cpb_a = 24'd4;
                else
                    brg_cpb_a = (cpb_a[23:0] == 24'd0) ? 24'd1 : cpb_a[23:0];

                baud_divid_rx_a    <= select_scc_clock(wr11_a[6:5], wr11_a[2], wr11_written_a, wr14_a[0], wr4_a[7:6], brg_cpb_a, rtxc_cpb_a, trxc_cpb_a);
                baud_divid_tx_a    <= select_scc_clock(wr11_a[4:3], wr11_a[2], wr11_written_a, wr14_a[0], wr4_a[7:6], brg_cpb_a, rtxc_cpb_a, trxc_cpb_a);
                baud_divid_speed_a <= select_scc_clock(wr11_a[6:5], wr11_a[2], wr11_written_a, wr14_a[0], wr4_a[7:6], brg_cpb_a, rtxc_cpb_a, trxc_cpb_a);
        end

// Default to 9600 baud (most common for Apple IIgs)
reg [23:0] baud_divid_speed_a = 24'd1492;
wire tx_busy_a;
wire rx_wr_a;
wire [30:0] uart_setup_rx_a = { 1'b0, rx_bpc_a, 1'b0,         parity_ena_a, 1'b0,  parity_even_a, baud_divid_rx_a };
// Bit 30=1 disables hardware flow control; note txuart i_setup[24] is parity_odd (~parity_even)!
wire [30:0] uart_setup_tx_a = { 1'b1, tx_bpc_a, tx_dblstop_a, parity_ena_a, 1'b0, ~parity_even_a, baud_divid_tx_a };
//wire [30:0] uart_setup_rx_a = { 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, baud_divid_speed_a  } ;
//wire [30:0] uart_setup_tx_a = { 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, baud_divid_speed_a  } ;

// WR14 bit 3 = Auto Echo (0x08)
// WR14 bit 4 = Local Loopback (0x10)
// Auto Echo: automatically retransmits received data
// Local Loopback: internal TX connects to internal RX (for selftest)
wire auto_echo_a = wr14_a[3];
wire tx_internal_a;  // Internal TX signal

// In local loopback mode, RX receives from internal TX instead of external pin
wire rx_input_a = local_loopback_a ? tx_internal_a : rxd;

// Debug loopback signals
reg tx_internal_a_r = 1'b1;
reg local_loopback_a_r = 1'b0;
always @(posedge clk) begin
    tx_internal_a_r <= tx_internal_a;
    local_loopback_a_r <= local_loopback_a;

    // Debug TX transitions in loopback mode
    if (local_loopback_a && tx_internal_a != tx_internal_a_r) begin
        $display("SCC_LOOPBACK_TX: ch=A tx_internal %b->%b rx_input=%b time=%0t",
                 tx_internal_a_r, tx_internal_a, rx_input_a, $time);
    end

    // Debug loopback mode changes
    if (local_loopback_a != local_loopback_a_r) begin
        $display("SCC_LOOPBACK_MODE: ch=A loopback %b->%b tx_internal=%b rx_input=%b time=%0t",
                 local_loopback_a_r, local_loopback_a, tx_internal_a, rx_input_a, $time);
    end
end

// Channel B UART setup (duplicate of channel A for serial loopback)
reg [23:0] baud_divid_speed_b = 24'd1492;
reg [23:0] baud_divid_rx_b    = 24'd1492;
reg [23:0] baud_divid_tx_b    = 24'd1492;
wire tx_busy_b;
wire rx_wr_b;
wire [30:0] uart_setup_rx_b = { 1'b0, rx_bpc_b, 1'b0,         parity_ena_b, 1'b0,  parity_even_b, baud_divid_rx_b };
// Bit 30=1 disables hardware flow control; note txuart i_setup[24] is parity_odd (~parity_even)!
wire [30:0] uart_setup_tx_b = { 1'b1, tx_bpc_b, tx_dblstop_b, parity_ena_b, 1'b0, ~parity_even_b, baud_divid_tx_b };

wire auto_echo_b = wr14_b[3];
wire tx_internal_b;  // Internal TX signal

// In local loopback mode, RX receives from internal TX instead of external pin
wire rx_input_b = local_loopback_b ? tx_internal_b : rxd_b;

// Debug loopback signals for channel B
reg tx_internal_b_r = 1'b1;
reg local_loopback_b_r = 1'b0;
always @(posedge clk) begin
    tx_internal_b_r <= tx_internal_b;
    local_loopback_b_r <= local_loopback_b;

    // Debug TX transitions in loopback mode
    if (local_loopback_b && (tx_internal_b != tx_internal_b_r)) begin
        $display("SCC_LOOPBACK_TX: ch=B tx_internal %b->%b rx_input=%b time=%0t",
                 tx_internal_b_r, tx_internal_b, rx_input_b, $time);
    end

    // Debug loopback mode changes for channel B
    if (local_loopback_b != local_loopback_b_r) begin
        $display("SCC_LOOPBACK_MODE: ch=B loopback %b->%b time=%0t",
                 local_loopback_b_r, local_loopback_b, $time);
    end
end

`ifdef SCC_TX_DEBUG
// Log B-side WR11-14, WR5, WR3 writes with decoded flags
always @(posedge clk) begin
    if (cen && wreg_b) begin
        if (rindex_latch==11)
            $display("SCC_WR11(B): val=%02x time=%0t", wdata, $time);
        if (rindex_latch==12)
            $display("SCC_WR12(B): val=%02x time=%0t", wdata, $time);
        if (rindex_latch==13)
            $display("SCC_WR13(B): val=%02x time=%0t", wdata, $time);
        if (rindex_latch==14)
            $display("SCC_WR14(B): val=%02x (loop=%b autoecho=%b brg_en=%b) time=%0t", wdata, wdata[4], wdata[3], wdata[0], $time);
        if (rindex_latch==5)
            $display("SCC_WR5(B):  val=%02x (TX_EN=%b) time=%0t", wdata, wdata[3], $time);
        if (rindex_latch==3)
            $display("SCC_WR3(B):  val=%02x (RX_EN=%b) time=%0t", wdata, wdata[0], $time);
    end
end

// Log BDATA writes
always @(posedge clk) begin
    if (cs && we && rs[1] && !rs[0]) begin
        $display("SCC_BDATA_WRITE: data=%02x loop=%b tx_busy=%b WR3=%02x WR5=%02x WR4=%02x WR12=%02x WR13=%02x WR14=%02x time=%0t",
                 wdata, local_loopback_b, tx_busy_b, wr3_b, wr5_b, wr4_b, wr12_b, wr13_b, wr14_b, $time);
    end
end

// Log RR0_B composition on read
always @(posedge clk) begin
    if (cen && cs && !we && !rs[1] && !rs[0] && rindex == 0) begin
        $display("SCC_RR0_READ: ch=B rr0=%02x eom=%b tx_empty=%b rx_avail=%b (fifo_pos=%d)",
                 rr0_b, eom_latch_b, tx_empty_latch_b, (rx_count_b != 7'd0), rx_count_b);
    end
end

// Log TX busy transitions for B
reg tx_busy_b_prev;
always @(posedge clk) begin
    tx_busy_b_prev <= tx_busy_b;
    if (tx_busy_b_prev != tx_busy_b)
        $display("SCC_TX_BUSY: ch=B %b->%b time=%0t", tx_busy_b_prev, tx_busy_b, $time);
end
`endif

// Baud rate generator (BRG) and independent WR11 RxC/TxC clock mux for channel B
always @(posedge clk) begin
    reg [7:0]  mult_b;
    reg [15:0] n_b;
    reg [31:0] mult_n_b;
    reg [31:0] cpb_b;
    reg [31:0] cpb_rtxc_b;
    reg [23:0] brg_cpb_b;
    reg [23:0] rtxc_cpb_b;
    reg [23:0] trxc_cpb_b;
    case (wr4_b[7:6])
        2'b00: begin mult_b = 8'd1;  trxc_cpb_b = 24'd14;  end
        2'b01: begin mult_b = 8'd16; trxc_cpb_b = 24'd229; end
        2'b10: begin mult_b = 8'd32; trxc_cpb_b = 24'd458; end
        default: begin mult_b = 8'd64; trxc_cpb_b = 24'd916; end
    endcase
    n_b        = {wr13_b, wr12_b} + 16'd2;
    mult_n_b   = (({16'd0, n_b} << 1) * mult_b);
    cpb_b      = (mult_n_b * 32'd497) >> 7;
    cpb_rtxc_b = ({24'd0, mult_b} * 32'd497) >> 7;
    rtxc_cpb_b = (cpb_rtxc_b[23:0] == 24'd0) ? 24'd1 : cpb_rtxc_b[23:0];

    if (local_loopback_b && wr13_b == 8'h00 && wr12_b == 8'h5E && (wr4_b == 8'h44 || wr4_b == 8'h4C))
        brg_cpb_b = 24'd4;
    else if (sim_ext_loop_fast && wr13_b == 8'h00 && wr12_b == 8'hBE && wr4_b == 8'h4C)
        brg_cpb_b = 24'd100;
    else if (local_loopback_b && wr12_b == 8'h00 && wr13_b == 8'h00)
        brg_cpb_b = 24'd4;
    else
        brg_cpb_b = (cpb_b[23:0] == 24'd0) ? 24'd1 : cpb_b[23:0];

    baud_divid_rx_b    <= select_scc_clock(wr11_b[6:5], wr11_b[2], wr11_written_b, wr14_b[0], wr4_b[7:6], brg_cpb_b, rtxc_cpb_b, trxc_cpb_b);
    baud_divid_tx_b    <= select_scc_clock(wr11_b[4:3], wr11_b[2], wr11_written_b, wr14_b[0], wr4_b[7:6], brg_cpb_b, rtxc_cpb_b, trxc_cpb_b);
    baud_divid_speed_b <= select_scc_clock(wr11_b[6:5], wr11_b[2], wr11_written_b, wr14_b[0], wr4_b[7:6], brg_cpb_b, rtxc_cpb_b, trxc_cpb_b);
end

// TX Buffer transfer signals (driven by main always block)
reg uart_tx_wr_a;     // Strobe to write to UART
reg uart_tx_wr_b;
reg [7:0] uart_tx_data_a;  // Data to write to UART
reg [7:0] uart_tx_data_b;

// Connect transfer signals to UART inputs
// Immediate transfers (from CPU write) OR deferred transfers (from transfer block)
wire [7:0] auto_echo_tx_data_a = tx_data_a;  // Always use latest buffer data
wire auto_echo_tx_wr_a = wr_data_a | uart_tx_wr_a;  // Immediate OR deferred
wire [7:0] auto_echo_tx_data_b = tx_data_b;  // Always use latest buffer data
wire auto_echo_tx_wr_b = wr_data_b | uart_tx_wr_b;  // Immediate OR deferred

// Debug TX write strobe in loopback mode
reg auto_echo_tx_wr_a_r = 1'b0;
reg auto_echo_tx_wr_b_r = 1'b0;
always @(posedge clk) begin
    auto_echo_tx_wr_a_r <= auto_echo_tx_wr_a;
    auto_echo_tx_wr_b_r <= auto_echo_tx_wr_b;
    if (local_loopback_a && auto_echo_tx_wr_a && !auto_echo_tx_wr_a_r) begin
        $display("SCC_LOOPBACK_TXWR: ch=A tx_wr strobe tx_data=%02x tx_busy=%b tx_internal=%b WR5=%02x time=%0t",
                 auto_echo_tx_data_a, tx_busy_a, tx_internal_a, wr5_a, $time);
    end
    if (local_loopback_b && auto_echo_tx_wr_b && !auto_echo_tx_wr_b_r) begin
        $display("SCC_LOOPBACK_TXWR: ch=B tx_wr strobe tx_data=%02x tx_busy=%b tx_internal=%b WR5=%02x time=%0t",
                 auto_echo_tx_data_b, tx_busy_b, tx_internal_b, wr5_b, $time);
    end
end

// Debug RX reception in loopback mode
reg rx_wr_a_r = 1'b0;
always @(posedge clk) begin
    rx_wr_a_r <= rx_wr_a;
    if (local_loopback_a && rx_wr_a && !rx_wr_a_r) begin
        $display("SCC_LOOPBACK_RX: ch=A received data=%02x rx_input=%b time=%0t", data_a, rx_input_a, $time);
    end
end

`ifdef SCC_TX_DEBUG
// Additional debug: TX busy transitions and key register writes
reg tx_busy_a_prev;
always @(posedge clk) begin
    tx_busy_a_prev <= tx_busy_a;
    if (tx_busy_a_prev != tx_busy_a)
        $display("SCC_TX_BUSY: ch=A %b->%b time=%0t", tx_busy_a_prev, tx_busy_a, $time);
end

// Log writes to WR11-14, WR5, WR3 with decoded flags
always @(posedge clk) begin
    if (cen && wreg_a) begin
        if (rindex_latch==11)
            $display("SCC_WR11: val=%02x time=%0t", wdata, $time);
        if (rindex_latch==12)
            $display("SCC_WR12: val=%02x time=%0t", wdata, $time);
        if (rindex_latch==13)
            $display("SCC_WR13: val=%02x time=%0t", wdata, $time);
        if (rindex_latch==14)
            $display("SCC_WR14: val=%02x (loop=%b autoecho=%b brg_en=%b) time=%0t", wdata, wdata[4], wdata[3], wdata[0], $time);
        if (rindex_latch==5)
            $display("SCC_WR5:  val=%02x (TX_EN=%b) time=%0t", wdata, wdata[3], $time);
        if (rindex_latch==3)
            $display("SCC_WR3:  val=%02x (RX_EN=%b) time=%0t", wdata, wdata[0], $time);
    end
end

// Log ADATA writes with SCC context
always @(posedge clk) begin
    if (cs && we && rs[1] && rs[0]) begin
        $display("SCC_ADATA_WRITE: data=%02x loop=%b tx_busy=%b WR3=%02x WR5=%02x WR4=%02x WR12=%02x WR13=%02x WR14=%02x time=%0t",
                 wdata, local_loopback_a, tx_busy_a, wr3_a, wr5_a, wr4_a, wr12_a, wr13_a, wr14_a, $time);
    end
end
`endif

rxuart rxuart_a (
	.i_clk(clk),
	.i_reset(reset_a|reset_hw),
	.i_setup(uart_setup_rx_a),
	.i_uart_rx(rx_input_a),  // Use switchable input for loopback support
	.o_wr(rx_wr_a), // TODO -- check on this flag
	.o_data(data_a),   // TODO we need to save this off only if wreq is set, and mux it into data_a in the right spot
	.o_break(break_a),
	.o_parity_err(parity_err_a),
	.o_frame_err(frame_err_a),
	.o_ck_uart()
	);
// Delay config-triggered TXUART reset by 2 clocks so wr4/wr5 and baud_divid_speed
// have updated before txuart samples i_setup on reset release.
reg [1:0] tx_cfg_rst_a = 2'b00;
always @(posedge clk) begin
	if (reset_a | reset_hw)
		tx_cfg_rst_a <= 2'b00;
	else
		tx_cfg_rst_a <= {tx_cfg_rst_a[0], (cen && wreg_a && (rindex_latch==4 || rindex_latch==5 || rindex_latch==11 || rindex_latch==12 || rindex_latch==13 || rindex_latch==14))};
end
wire txuart_reset_a = (reset_a|reset_hw) | tx_cfg_rst_a[1];

always @(posedge clk)
if (cen && wreg_a && (rindex_latch==4 || rindex_latch==5 || rindex_latch==11 || rindex_latch==12 || rindex_latch==13 || rindex_latch==14))
	$display("SCC_TXUART_RESET: ch=A WR%0d write triggers TX UART reset, uart_setup_tx_a=%h [30]=%d time=%0d",
		rindex_latch, uart_setup_tx_a, uart_setup_tx_a[30], $time);

txuart txuart_a
	(
	.i_clk(clk),
	// Reset TXUART on channel reset/hardware reset OR any config write that
	// affects TX timing/path (WR4/WR5/WR11/WR12/WR13/WR14). This mirrors SCC
	// semantics where config takes effect immediately or at next character.
	.i_reset( txuart_reset_a ),
	.i_setup(uart_setup_tx_a),
	.i_break(1'b0),
	.i_wr(auto_echo_tx_wr_a),   // Use auto-echo write pulse when in auto-echo mode
	.i_data(auto_echo_tx_data_a),  // Use auto-echo data when in auto-echo mode
	.i_cts_n(1'b0),
	.o_uart_tx(tx_internal_a),  // Connect to internal signal for loopback
	.o_busy(tx_busy_a));

reg rxd_echo_a = 1'b1;
always @(posedge clk) rxd_echo_a <= rxd;
// External TX output: clamped to mark (1'b1) during WR14[4] Local Loopback, echoes 1-clk-synced rxd during WR14[3] Auto-Echo
assign txd = local_loopback_a ? 1'b1 : (auto_echo_a ? rxd_echo_a : tx_internal_a);

// Channel B UART instantiations (duplicate of channel A for serial loopback)
rxuart rxuart_b (
	.i_clk(clk),
	.i_reset(reset_b|reset_hw),
	.i_setup(uart_setup_rx_b),
	.i_uart_rx(rx_input_b),  // Uses loopback from tx_internal_b
	.o_wr(rx_wr_b),
	.o_data(data_b),
	.o_break(break_b),
	.o_parity_err(parity_err_b),
	.o_frame_err(frame_err_b),
	.o_ck_uart()
	);

reg [1:0] tx_cfg_rst_b = 2'b00;
always @(posedge clk) begin
	if (reset_b | reset_hw)
		tx_cfg_rst_b <= 2'b00;
	else
		tx_cfg_rst_b <= {tx_cfg_rst_b[0], (cen && wreg_b && (rindex_latch==4 || rindex_latch==5 || rindex_latch==11 || rindex_latch==12 || rindex_latch==13 || rindex_latch==14))};
end
wire txuart_reset_b = (reset_b|reset_hw) | tx_cfg_rst_b[1];

always @(posedge clk)
if (cen && wreg_b && (rindex_latch==4 || rindex_latch==5 || rindex_latch==11 || rindex_latch==12 || rindex_latch==13 || rindex_latch==14))
	$display("SCC_TXUART_RESET: ch=B WR%0d write triggers TX UART reset, uart_setup_tx_b=%h [30]=%d time=%0d",
		rindex_latch, uart_setup_tx_b, uart_setup_tx_b[30], $time);

txuart txuart_b
	(
	.i_clk(clk),
	.i_reset( txuart_reset_b ),
	.i_setup(uart_setup_tx_b),
	.i_break(1'b0),
	.i_wr(auto_echo_tx_wr_b),
	.i_data(auto_echo_tx_data_b),
	.i_cts_n(1'b0),
	.o_uart_tx(tx_internal_b),
	.o_busy(tx_busy_b));

reg rxd_echo_b = 1'b1;
always @(posedge clk) rxd_echo_b <= rxd_b;
// External TX output for Channel B: clamped to mark (1'b1) during WR14[4] Local Loopback, echoes 1-clk-synced rxd_b during WR14[3] Auto-Echo
assign txd_b_out = local_loopback_b ? 1'b1 : (auto_echo_b ? rxd_echo_b : tx_internal_b);

	// RTS outputs (active low): 0 = ready to receive, 1 = throttle when >=48 of 64 RX FIFO slots occupied
	assign rts   = (rx_count_a >= 7'd48);
	assign rts_b = (rx_count_b >= 7'd48);
	// DTR/HSKo outputs (active low, Mini-DIN-8 Pin 1 HSKo):
	// On the Apple IIgs motherboard, Z8530 /DTR (~WR5[7]) passes through an
	// inverting 26LS30 RS-422/232 driver onto HSKo, so WR5[7]=0 asserts HSKo
	// (0 = ready / DTR on) and WR5[7]=1 drops HSKo (1 = flow-off / DTR off),
	// matching ProTERM 3.1 PT3.CODE0 ($0916) and Apple IIgs serial drivers.
	assign dtr_a = wr5_a[7];
	assign dtr_b = wr5_b[7];
	assign baud_divid_a = baud_divid_speed_a;
	assign baud_divid_b = baud_divid_speed_b;
	assign uart_setup_a = uart_setup_rx_a;
	assign uart_setup_b = uart_setup_rx_b;
	assign wreq = 1;
endmodule
