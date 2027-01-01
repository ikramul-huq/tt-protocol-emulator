/*
 * Copyright (c) 2026 Ikramul Huq
 * SPDX-License-Identifier: Apache-2.0
 *
 * pe_fifo: small synchronous FIFO, DEPTH (2 or 4) entries x 32 bits.
 * Push when full and pop when empty are ignored (never corrupt state).
 */

`default_nettype none

module pe_fifo #(
    parameter DEPTH = 2              // 2 or 4 entries
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,
    input  wire        push,
    input  wire [31:0] wdata,
    input  wire        pop,
    output wire [31:0] rdata,
    output wire        empty,
    output wire        full,
    output wire [2:0]  level
);

  reg [31:0] mem0, mem1, mem2, mem3;
  reg [2:0]  wptr, rptr;

  assign level = wptr - rptr;
  assign empty = (level == 3'd0);
  assign full  = (level == DEPTH);

  wire do_push = push && !full;
  wire do_pop  = pop && !empty;

  wire [1:0] ri = (DEPTH == 2) ? {1'b0, rptr[0]} : rptr[1:0];
  wire [1:0] wi = (DEPTH == 2) ? {1'b0, wptr[0]} : wptr[1:0];
  assign rdata = (ri == 2'd0) ? mem0 :
                 (ri == 2'd1) ? mem1 :
                 (ri == 2'd2) ? mem2 : mem3;

  always @(posedge clk or posedge rst) begin
    if (rst) begin
      wptr <= 3'd0;
      rptr <= 3'd0;
    end else if (clear) begin
      wptr <= 3'd0;
      rptr <= 3'd0;
    end else begin
      if (do_push) wptr <= wptr + 3'd1;
      if (do_pop)  rptr <= rptr + 3'd1;
    end
  end

  // storage is reset too: every flop then uses the reset pin of the IHP
  // flip-flop instead of a tie cell, which eases placement
  always @(posedge clk or posedge rst) begin
    if (rst) begin
      mem0 <= 32'd0;
      mem1 <= 32'd0;
      mem2 <= 32'd0;
      mem3 <= 32'd0;
    end else if (do_push) begin
      case (wi)
        2'd0: mem0 <= wdata;
        2'd1: mem1 <= wdata;
        2'd2: mem2 <= wdata;
        default: mem3 <= wdata;
      endcase
    end
  end

`ifdef FORMAL
  // Properties checked with SymbiYosys (see formal/fifo.sby)
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) if (!f_past_valid) assume (rst);
  always @(*) if (f_past_valid) assert (level <= DEPTH);
  // never pop past the write pointer / overwrite unread data
  always @(*) if (f_past_valid) assert (!(do_pop && empty) && !(do_push && full));
  always @(posedge clk) begin
    if (f_past_valid && !$past(rst) && !$past(clear) && !rst) begin
      // level tracks pushes and pops exactly
      assert (level == $past(level) + ($past(do_push) ? 3'd1 : 3'd0)
                                    - ($past(do_pop)  ? 3'd1 : 3'd0));
    end
  end
`endif

endmodule

`default_nettype wire
