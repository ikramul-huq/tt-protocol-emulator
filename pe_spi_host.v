/*
 * Copyright (c) 2026 Ikramul Huq
 * SPDX-License-Identifier: Apache-2.0
 *
 * pe_spi_host: SPI target (mode 0, MSB first) that gives the host
 * (e.g. the RP2350 on the Tiny Tapeout demo board) access to the
 * register bus. SCK/CS/MOSI are oversampled by the system clock, so
 * SCK must be <= clk/8.
 *
 * Transaction:  CS low, 1 command byte {RW, ADDR[6:0]}, then N x 32-bit
 * data words (MSB first). RW=1 write, RW=0 read. The address increments
 * after every word unless it is a FIFO port (no_inc). A read word is only
 * popped from an RX FIFO once the host clocks its first bit, so the
 * look-ahead fetch at the end of a burst never loses data.
 */

`default_nettype none

module pe_spi_host (
    input  wire        clk,
    input  wire        rst,
    input  wire        sck_in,
    input  wire        csn_in,
    input  wire        mosi_in,
    output wire        miso,

    // register bus
    output reg         wr_en,
    output reg  [6:0]  wr_addr,
    output reg  [31:0] wr_data,
    output wire [6:0]  rd_addr,
    output reg         rd_en,      // pop strobe: the captured word was consumed
    input  wire [31:0] rd_data,
    input  wire        rd_pop_ok,  // captured word comes from a non-empty FIFO
    input  wire        no_inc      // current address must not auto-increment
);

  // 2-flop synchronisers + edge detect
  reg [2:0] sck_s;
  reg [1:0] csn_s;
  reg [1:0] mosi_s;
  always @(posedge clk or posedge rst) begin
    if (rst) begin
      sck_s  <= 3'b000;
      csn_s  <= 2'b11;
      mosi_s <= 2'b00;
    end else begin
      sck_s  <= {sck_s[1:0], sck_in};
      csn_s  <= {csn_s[0], csn_in};
      mosi_s <= {mosi_s[0], mosi_in};
    end
  end
  wire csn   = csn_s[1];
  wire sck_r = (sck_s[2:1] == 2'b01);
  wire sck_f = (sck_s[2:1] == 2'b10);

  reg        in_cmd;      // still receiving the command byte
  reg        rw;
  reg [6:0]  addr;
  reg [4:0]  bitcnt;
  reg [31:0] sh_in;
  reg [31:0] sh_out;
  reg        skip_fall;
  reg        load_rd;     // capture rd_data on the next cycle
  reg        pop_pend;    // captured word must be popped once the host clocks it

  assign rd_addr = addr;
  assign miso    = sh_out[31];

  wire [31:0] sh_in_n = {sh_in[30:0], mosi_s[1]};

  always @(posedge clk or posedge rst) begin
    if (rst) begin
      wr_en     <= 1'b0;
      rd_en     <= 1'b0;
      wr_addr   <= 7'd0;
      wr_data   <= 32'd0;
      in_cmd    <= 1'b1;
      rw        <= 1'b0;
      addr      <= 7'd0;
      bitcnt    <= 5'd0;
      sh_in     <= 32'd0;
      sh_out    <= 32'd0;
      skip_fall <= 1'b0;
      load_rd   <= 1'b0;
      pop_pend  <= 1'b0;
    end else begin
    wr_en <= 1'b0;
    rd_en <= 1'b0;
    if (csn) begin
      in_cmd    <= 1'b1;
      rw        <= 1'b0;
      addr      <= 7'd0;
      bitcnt    <= 5'd0;
      sh_in     <= 32'd0;
      sh_out    <= 32'd0;
      skip_fall <= 1'b0;
      load_rd   <= 1'b0;
      pop_pend  <= 1'b0;
    end else begin
      load_rd <= 1'b0;
      if (load_rd) begin
        sh_out    <= rd_data;
        pop_pend  <= rd_pop_ok;
        skip_fall <= 1'b1;
      end

      if (sck_r) begin
        // the first data bit of a word was clocked: the word is consumed
        if (pop_pend && !in_cmd) begin
          rd_en    <= 1'b1;
          pop_pend <= 1'b0;
        end
        sh_in  <= sh_in_n;
        bitcnt <= bitcnt + 5'd1;
        if (in_cmd) begin
          if (bitcnt == 5'd7) begin
            in_cmd <= 1'b0;
            bitcnt <= 5'd0;
            rw     <= sh_in_n[7];
            addr   <= sh_in_n[6:0];
            if (!sh_in_n[7]) load_rd <= 1'b1;
          end
        end else if (bitcnt == 5'd31) begin
          if (rw) begin
            wr_en   <= 1'b1;
            wr_addr <= addr;
            wr_data <= sh_in_n;
          end
          if (!no_inc) addr <= addr + 7'd1;
          if (!rw) load_rd <= 1'b1;
        end
      end else if (sck_f) begin
        if (skip_fall) skip_fall <= 1'b0;
        else           sh_out    <= {sh_out[30:0], 1'b0};
      end
    end
    end
  end

endmodule

`default_nettype wire
