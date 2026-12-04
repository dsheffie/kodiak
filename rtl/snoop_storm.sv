`include "machine.vh"
// -----------------------------------------------------------------------------
// snoop_storm.sv -- debug IP: a DMA-snoop traffic generator in front of the L2's
// snoop port, the silicon twin of ooo_core's --snoop-storm.  It hammers chosen
// lines (a lock, its L1D-set aliases, a stack, a DMA buffer) with snoops while
// the guest runs, to put the core's snoop corner cases -- an L1D writeback in
// transit when the snoop's probe arrives (INCLUSIVE_L2_PROTOCOL.md D3), a
// parked fill, a held window load -- on silicon at rates real DMA never reaches.
//
// It also arbitrates the port: arm_snoop's request (the ARM's coherent reads)
// always goes first and passes through untouched; a storm snoop starts only when
// the port is idle and its gap has run out.  One snoop at a time, with the L2's
// handshake (valid held until ack, then done).
//
// Registers (S00_AXI): ctrl (write 0x35) = {gap mask[31:16], 14'd0, wbinv, enable};
// base (write 0x36) = pa[35:4] of the region's first line; mask (write 0x37) =
// the line-index mask (region = mask + 1 lines, a power of two).  Each storm
// snoop goes to base + (rand & mask) lines, and the next waits sleep + (rand &
// gap mask) cycles after it completes: sleep (write 0x38) is a fixed floor to
// shmoo the rate with, the gap mask random jitter on top (0: exactly sleep).
// wbinv = 1: WBINV (dirty data written back, as for a DMA read); 0: DROP (dirty
// data discarded, as before a DMA write of the whole line).  count (read 0x35)
// = storm snoops completed.
// -----------------------------------------------------------------------------
module snoop_storm(clk, reset, ctrl, base, mask, sleep, count,
		   arm_req_valid, arm_req_addr, arm_req_wbinv, arm_req_ack, arm_done,
		   snoop_req_valid, snoop_req_addr, snoop_req_wbinv, snoop_req_ack, snoop_done);
   input logic clk;
   input logic reset;
   input logic [31:0] ctrl;
   input logic [31:0] base;
   input logic [31:0] mask;
   input logic [31:0] sleep;
   output logic [31:0] count;
   // arm_snoop's side
   input logic arm_req_valid;
   input logic [`PA_WIDTH-1:0] arm_req_addr;
   input logic arm_req_wbinv;
   output logic arm_req_ack;
   output logic arm_done;
   // the L2's snoop port
   output logic snoop_req_valid;
   output logic [`PA_WIDTH-1:0] snoop_req_addr;
   output logic snoop_req_wbinv;
   input logic snoop_req_ack;
   input logic snoop_done;

   typedef enum logic [2:0] {S_IDLE = 3'd0, S_ARM_REQ = 3'd1, S_ARM_WAIT = 3'd2,
			     S_ST_REQ = 3'd3, S_ST_WAIT = 3'd4} state_t;

   state_t r_state;
   state_t n_state;
   logic [31:0] r_rng;
   logic [31:0] n_rng;
   logic [31:0] r_gap;
   logic [31:0] n_gap;
   logic [31:0] r_line;
   logic [31:0] n_line;
   logic 	r_wbinv;
   logic 	n_wbinv;
   logic [31:0] r_count;
   logic [31:0] n_count;
   logic [31:0] t_rng;

   wire 	w_enable = ctrl[0];

   always_comb
     begin
	n_state = r_state;
	n_line = r_line;
	n_wbinv = r_wbinv;
	n_count = r_count;
	n_gap = (r_gap != 32'd0) ? (r_gap - 32'd1) : 32'd0;
	/* xorshift32, stepped every cycle */
	t_rng = r_rng ^ (r_rng << 13);
	t_rng = t_rng ^ (t_rng >> 17);
	t_rng = t_rng ^ (t_rng << 5);
	n_rng = t_rng;
	case(r_state)
	  S_IDLE:
	    begin
	       if(arm_req_valid)
		 begin
		    n_state = S_ARM_REQ;
		 end
	       else if(w_enable && (r_gap == 32'd0))
		 begin
		    n_line = base + (r_rng & mask);
		    n_wbinv = ctrl[1];
		    n_state = S_ST_REQ;
		 end
	    end
	  S_ARM_REQ:
	    begin
	       if(snoop_req_ack)
		 begin
		    n_state = S_ARM_WAIT;
		 end
	    end
	  S_ARM_WAIT:
	    begin
	       if(snoop_done)
		 begin
		    n_state = S_IDLE;
		 end
	    end
	  S_ST_REQ:
	    begin
	       if(snoop_req_ack)
		 begin
		    n_state = S_ST_WAIT;
		 end
	    end
	  S_ST_WAIT:
	    begin
	       if(snoop_done)
		 begin
		    n_count = r_count + 32'd1;
		    n_gap = sleep + {16'd0, r_rng[15:0] & ctrl[31:16]};
		    n_state = S_IDLE;
		 end
	    end
	  default:
	    begin
	       n_state = S_IDLE;
	    end
	endcase // case (r_state)
     end // always_comb

   always_ff @(posedge clk)
     begin
	if(reset)
	  begin
	     r_state <= S_IDLE;
	     r_rng <= 32'h9e3779b9;
	     r_gap <= 32'd0;
	     r_line <= 32'd0;
	     r_wbinv <= 1'b1;
	     r_count <= 32'd0;
	  end
	else
	  begin
	     r_state <= n_state;
	     r_rng <= n_rng;
	     r_gap <= n_gap;
	     r_line <= n_line;
	     r_wbinv <= n_wbinv;
	     r_count <= n_count;
	  end
     end // always_ff

   assign count = r_count;
   assign snoop_req_valid = (r_state == S_ARM_REQ) ? arm_req_valid : (r_state == S_ST_REQ);
   assign snoop_req_addr = (r_state == S_ARM_REQ) ? arm_req_addr : {r_line, 4'd0};
   assign snoop_req_wbinv = (r_state == S_ARM_REQ) ? arm_req_wbinv : r_wbinv;
   assign arm_req_ack = (r_state == S_ARM_REQ) && snoop_req_ack;
   assign arm_done = (r_state == S_ARM_WAIT) && snoop_done;

endmodule // snoop_storm
