/*
 * Copyright (c) 2026 Ikramul Huq
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_ikramul_huq_protoemu (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  // Registered adder: the sum is captured on the rising clock edge
  reg [7:0] sum_q;

  always @(posedge clk) begin
    if (!rst_n) sum_q <= 8'd0;              // synchronous reset
    else        sum_q <= ui_in + uio_in;    // register the sum
  end

  assign uo_out  = sum_q;
  assign uio_out = 8'd0;
  assign uio_oe  = 8'd0;

  // clk and rst_n are now used, so only ena is left unused
  wire _unused = &{ena, 1'b0};

endmodule
