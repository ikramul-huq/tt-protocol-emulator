/*
 * Copyright (c) 2026 Ikramul Huq
 * SPDX-License-Identifier: Apache-2.0
 *
 * BitWeaver: a reprogrammable protocol emulator for Tiny Tapeout (IHP CMOS5L).
 *
 *  - 3 lanes (pe_lane), each a tiny bit-banging processor (NLANES)
 *  - 48 x 16-bit instruction memory (3 banks of 16), written by the host
 *  - per-lane 2-deep TX and RX FIFOs
 *  - 8 shared IRQ flags for lane <-> lane and lane <-> host sync
 *  - SPI host port (mode 0) for configuration and data
 *
 * PADCTL (0x10) can invert pin values and uio output enables, e.g. for
 * open-drain buses (I2C) driven through PINDIRS.
 *
 * Pin map (lane pin index -> package pin):
 *   GPIO 0..7   in/out  : uio[0..7]      (output enable = PINDIRS)
 *   GPIO 8..13  out     : uo_out[0..5]
 *   GPIO 8..12  in      : ui_in[0..4]
 *   ui_in[5] = host SCK, ui_in[6] = host CS_N, ui_in[7] = host MOSI
 *   uo_out[6] = host IRQ (active high), uo_out[7] = host MISO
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

  // ------------------------------------------------------------------
  // Reset (synchronised release)
  // ------------------------------------------------------------------
  reg [1:0] rst_sync;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) rst_sync <= 2'b11;
    else        rst_sync <= {rst_sync[0], 1'b0};
  end
  wire rst = rst_sync[1];

  // ------------------------------------------------------------------
  // GPIO input synchronisers
  // ------------------------------------------------------------------
  reg [15:0] pins_s1, pins_s2;
  always @(posedge clk or posedge rst) begin
    if (rst) begin
      pins_s1 <= 16'h0;
      pins_s2 <= 16'h0;
    end else begin
      pins_s1 <= {3'b000, ui_in[4:0], uio_in};
      pins_s2 <= pins_s1;
    end
  end
  wire [15:0] pins_in = pins_s2;

  // ------------------------------------------------------------------
  // Host port
  // ------------------------------------------------------------------
  wire        wr_en;
  wire [6:0]  wr_addr;
  wire [31:0] wr_data;
  wire [6:0]  rd_addr;
  wire        rd_en;
  reg  [31:0] rd_data;
  wire        miso;
  wire        no_inc = (rd_addr[6:3] == 4'b0001);  // 0x08..0x0F FIFO ports
  wire [3:0]  rx_empty;
  wire        rd_pop_ok = (rd_addr[6:2] == 5'b00011) && !rx_empty[rd_addr[1:0]];

  pe_spi_host u_host (
      .clk    (clk),
      .rst    (rst),
      .sck_in (ui_in[5]),
      .csn_in (ui_in[6]),
      .mosi_in(ui_in[7]),
      .miso   (miso),
      .wr_en  (wr_en),
      .wr_addr(wr_addr),
      .wr_data(wr_data),
      .rd_addr(rd_addr),
      .rd_en  (rd_en),
      .rd_data(rd_data),
      .rd_pop_ok(rd_pop_ok),
      .no_inc (no_inc)
  );

  // ------------------------------------------------------------------
  // Global registers
  // ------------------------------------------------------------------
  // Number of lanes actually built (1..4). Register map and pins are the
  // same for any value; absent lanes read as idle.
  localparam integer NLANES = 3;

  reg  [3:0]  lane_en;
  reg  [7:0]  irq_flags;
  reg  [11:0] hostirq_en;
  reg  [31:0] timer;
  reg  [15:0] pin_out;
  reg  [15:0] pin_oe;
  reg  [13:0] out_inv;     // PADCTL[13:0]  : invert pin output value
  reg  [7:0]  oe_inv;      // PADCTL[23:16] : invert uio output enable

  reg  [31:0] cfg_clkdiv [0:3];
  reg  [31:0] cfg_exec   [0:3];
  reg  [31:0] cfg_shift  [0:3];
  reg  [31:0] cfg_pins   [0:3];
  reg  [31:0] cfg_poly   [0:3];
  reg  [4:0]  cfg_base   [0:3];

  reg  [1023:0] imem;     // 16-bit words, word i = imem[16*i +: 16]; banks >= NLANES unused
  wire [15:0]   imem_w [0:63];
  genvar gi;
  generate
    for (gi = 0; gi < 64; gi = gi + 1) begin : g_imem
      assign imem_w[gi] = imem[16 * gi +: 16];
    end
  endgenerate

  wire wr_ctrl   = wr_en && (wr_addr == 7'h00);
  wire wr_irq    = wr_en && (wr_addr == 7'h02);
  wire wr_irqf   = wr_en && (wr_addr == 7'h03);
  wire [3:0] restart_p  = wr_ctrl ? wr_data[7:4]   : 4'h0;
  wire [3:0] divrst_p   = wr_ctrl ? wr_data[11:8]  : 4'h0;
  wire [3:0] fifoclr_p  = wr_ctrl ? wr_data[15:12] : 4'h0;

  // ------------------------------------------------------------------
  // FIFOs and lanes
  // ------------------------------------------------------------------
  wire [31:0] tx_rdata [0:3];
  wire [3:0]  tx_empty, tx_full;
  wire [2:0]  tx_level [0:3];
  wire [31:0] rx_rdata [0:3];
  wire [3:0]  rx_full;
  wire [2:0]  rx_level [0:3];

  wire [3:0]  l_tx_pop, l_rx_push;
  wire [31:0] l_rx_wdata [0:3];
  wire [4:0]  l_pc [0:3];
  wire [15:0] l_pin_we [0:3];
  wire [15:0] l_pin_val[0:3];
  wire [15:0] l_dir_we [0:3];
  wire [15:0] l_dir_val[0:3];
  wire [7:0]  l_irq_set[0:3];
  wire [7:0]  l_irq_clr[0:3];
  wire [15:0] l_instr  [0:3];
  wire [3:0]  l_stalled;

  genvar g;
  generate
    for (g = 0; g < 4; g = g + 1) begin : g_lane
     if (g < NLANES) begin : g_real
      wire host_tx_push = wr_en && (wr_addr == (7'h08 + g));
      wire host_rx_pop  = rd_en && (rd_addr == (7'h0C + g));
      wire host_exec    = wr_en && (wr_addr == (7'h24 + 8 * g));
      // Banked fetch: IMEM = NLANES banks x 16 words. Lane g sees a 32-word
      // window made of its own bank g and the next bank (g+1) mod NLANES,
      // starting at offset BASE. Each bank is read by only two lanes, which
      // keeps the wiring local (a shared crossbar was unroutable on the
      // three signal layers, Metal2-Metal4).
      localparam integer BLO_I = g;
      localparam integer BHI_I = (g + 1) % NLANES;
      localparam [1:0] BLO = BLO_I[1:0];
      localparam [1:0] BHI = BHI_I[1:0];
      wire [4:0]  win_addr = cfg_base[g] + l_pc[g];
      wire [15:0] bank_lo  = imem_w[{BLO, win_addr[3:0]}];
      wire [15:0] bank_hi  = imem_w[{BHI, win_addr[3:0]}];
      wire [15:0] fetch_w  = win_addr[4] ? bank_hi : bank_lo;

      pe_fifo u_tx (
          .clk  (clk),
          .rst  (rst),
          .clear(fifoclr_p[g]),
          .push (host_tx_push),
          .wdata(wr_data),
          .pop  (l_tx_pop[g]),
          .rdata(tx_rdata[g]),
          .empty(tx_empty[g]),
          .full (tx_full[g]),
          .level(tx_level[g])
      );

      pe_fifo u_rx (
          .clk  (clk),
          .rst  (rst),
          .clear(fifoclr_p[g]),
          .push (l_rx_push[g]),
          .wdata(l_rx_wdata[g]),
          .pop  (host_rx_pop),
          .rdata(rx_rdata[g]),
          .empty(rx_empty[g]),
          .full (rx_full[g]),
          .level(rx_level[g])
      );

      pe_lane #(.LANE_ID(g)) u_lane (
          .clk            (clk),
          .rst            (rst),
          .en             (lane_en[g]),
          .restart        (restart_p[g]),
          .div_restart    (divrst_p[g]),
          .cfg_clkdiv     (cfg_clkdiv[g]),
          .cfg_exec       (cfg_exec[g]),
          .cfg_shift      (cfg_shift[g]),
          .cfg_pins       (cfg_pins[g]),
          .cfg_crcpoly    (cfg_poly[g]),
          .host_exec_wr   (host_exec),
          .host_exec_instr(wr_data[15:0]),
          .pc_o           (l_pc[g]),
          .imem_rdata     (fetch_w),
          .pins_in        (pins_in),
          .pin_we         (l_pin_we[g]),
          .pin_val        (l_pin_val[g]),
          .dir_we         (l_dir_we[g]),
          .dir_val        (l_dir_val[g]),
          .irq_flags      (irq_flags),
          .irq_set_o      (l_irq_set[g]),
          .irq_clr_o      (l_irq_clr[g]),
          .tx_data        (tx_rdata[g]),
          .tx_empty       (tx_empty[g]),
          .tx_level       (tx_level[g]),
          .tx_pop_o       (l_tx_pop[g]),
          .rx_full        (rx_full[g]),
          .rx_level       (rx_level[g]),
          .rx_push_o      (l_rx_push[g]),
          .rx_wdata_o     (l_rx_wdata[g]),
          .timer          (timer),
          .cur_instr      (l_instr[g]),
          .stalled        (l_stalled[g])
      );

      // per-lane config registers
      always @(posedge clk or posedge rst) begin
        if (rst) begin
          cfg_clkdiv[g] <= 32'h0001_0000;              // divide by 1
          cfg_exec[g]   <= {22'd0, 5'd31, 5'd0};       // wrap 0..31
          cfg_shift[g]  <= 32'h0000_000C;              // shift right in/out
          cfg_pins[g]   <= 32'h0;
          cfg_poly[g]   <= 32'h0;
          cfg_base[g]   <= 5'd0;
        end else if (wr_en && wr_addr[6:5] == 2'b01 && wr_addr[4:3] == g) begin
          case (wr_addr[2:0])
            3'd0: cfg_clkdiv[g] <= {wr_data[31:8], 8'h0};
            3'd1: cfg_exec[g]   <= {9'd0, wr_data[22:0]};
            3'd2: cfg_shift[g]  <= {16'd0, wr_data[15:0]};
            3'd3: cfg_pins[g]   <= {8'd0, wr_data[23:0]};
            3'd5: cfg_base[g]   <= wr_data[4:0];
            3'd7: cfg_poly[g]   <= wr_data;
            default: ;
          endcase
        end
      end
     end else begin : g_absent
      // lane slot not implemented: FIFOs read as empty, no pin/IRQ activity
      assign tx_rdata[g]   = 32'h0;
      assign tx_empty[g]   = 1'b1;
      assign tx_full[g]    = 1'b0;
      assign tx_level[g]   = 3'd0;
      assign rx_rdata[g]   = 32'h0;
      assign rx_empty[g]   = 1'b1;
      assign rx_full[g]    = 1'b0;
      assign rx_level[g]   = 3'd0;
      assign l_tx_pop[g]   = 1'b0;
      assign l_rx_push[g]  = 1'b0;
      assign l_rx_wdata[g] = 32'h0;
      assign l_pc[g]       = 5'd0;
      assign l_pin_we[g]   = 16'h0;
      assign l_pin_val[g]  = 16'h0;
      assign l_dir_we[g]   = 16'h0;
      assign l_dir_val[g]  = 16'h0;
      assign l_irq_set[g]  = 8'h0;
      assign l_irq_clr[g]  = 8'h0;
      assign l_instr[g]    = 16'h0;
      assign l_stalled[g]  = 1'b0;
      always @(posedge clk or posedge rst) begin
        if (rst) begin
          cfg_clkdiv[g] <= 32'h0;
          cfg_exec[g]   <= 32'h0;
          cfg_shift[g]  <= 32'h0;
          cfg_pins[g]   <= 32'h0;
          cfg_poly[g]   <= 32'h0;
          cfg_base[g]   <= 5'd0;
        end
      end
     end
    end
  endgenerate

  // ------------------------------------------------------------------
  // Global state
  // ------------------------------------------------------------------
  wire [7:0] all_irq_set = l_irq_set[0] | l_irq_set[1] | l_irq_set[2] | l_irq_set[3] |
                           (wr_irqf ? wr_data[7:0] : 8'h0);
  wire [7:0] all_irq_clr = l_irq_clr[0] | l_irq_clr[1] | l_irq_clr[2] | l_irq_clr[3] |
                           (wr_irq ? wr_data[7:0] : 8'h0);

  // pin writes: higher-numbered lane wins on conflict
  reg [15:0] n_pin_out, n_pin_oe;
  integer k;
  always @* begin
    n_pin_out = pin_out;
    n_pin_oe  = pin_oe;
    for (k = 0; k < 4; k = k + 1) begin
      n_pin_out = (n_pin_out & ~l_pin_we[k]) | (l_pin_val[k] & l_pin_we[k]);
      n_pin_oe  = (n_pin_oe  & ~l_dir_we[k]) | (l_dir_val[k] & l_dir_we[k]);
    end
  end

  always @(posedge clk or posedge rst) begin
    if (rst) begin
      lane_en    <= 4'h0;
      irq_flags  <= 8'h0;
      hostirq_en <= 12'h0;
      timer      <= 32'h0;
      pin_out    <= 16'h0;
      pin_oe     <= 16'h0;
      out_inv    <= 14'h0;
      oe_inv     <= 8'h0;
    end else begin
      timer     <= timer + 32'd1;
      irq_flags <= (irq_flags & ~all_irq_clr) | all_irq_set;
      pin_out   <= n_pin_out;
      pin_oe    <= n_pin_oe;
      if (wr_ctrl) lane_en <= wr_data[3:0];
      if (wr_en && wr_addr == 7'h04) hostirq_en <= wr_data[11:0];
      if (wr_en && wr_addr == 7'h10) begin
        out_inv <= wr_data[13:0];
        oe_inv  <= wr_data[23:16];
      end
    end
  end

  // instruction memory (reset to 0 so every flop uses its reset pin, not a tie cell)
  always @(posedge clk or posedge rst) begin
    if (rst)                      imem <= 1024'd0;
    else if (wr_en && wr_addr[6] && {30'd0, wr_addr[5:4]} < NLANES)
                                  imem[{wr_addr[5:0], 4'b0000} +: 16] <= wr_data[15:0];
  end

  // ------------------------------------------------------------------
  // Register read mux
  // ------------------------------------------------------------------
  wire [1:0] rl = rd_addr[4:3];
  always @* begin
    rd_data = 32'h0;
    if (rd_addr[6]) begin
      rd_data = 32'h0;              // IMEM is write-only (saves a 64-way read port)
    end else if (rd_addr[6:5] == 2'b01) begin
      case (rd_addr[2:0])
        3'd0: rd_data = cfg_clkdiv[rl];
        3'd1: rd_data = cfg_exec[rl];
        3'd2: rd_data = cfg_shift[rl];
        3'd3: rd_data = cfg_pins[rl];
        3'd4: rd_data = {16'h0, l_instr[rl]};
        3'd5: rd_data = {27'h0, cfg_base[rl]};
        3'd6: rd_data = {27'h0, l_pc[rl]};
        default: rd_data = cfg_poly[rl];
      endcase
    end else begin
      case (rd_addr[4:0])
        5'h00: rd_data = {28'h0, lane_en};
        5'h01: rd_data = {16'h0, tx_full, tx_empty, rx_full, rx_empty};
        5'h02: rd_data = {24'h0, irq_flags};
        5'h04: rd_data = {20'h0, hostirq_en};
        5'h05: rd_data = 32'h5045_4D31;   // "PEM1"
        5'h06: rd_data = timer;
        5'h07: rd_data = {12'h0, l_stalled, pins_in};
        5'h0C: rd_data = rx_empty[0] ? 32'h0 : rx_rdata[0];
        5'h0D: rd_data = rx_empty[1] ? 32'h0 : rx_rdata[1];
        5'h0E: rd_data = rx_empty[2] ? 32'h0 : rx_rdata[2];
        5'h0F: rd_data = rx_empty[3] ? 32'h0 : rx_rdata[3];
        5'h10: rd_data = {8'h0, oe_inv, 2'b00, out_inv};
        default: rd_data = 32'h0;
      endcase
    end
  end

  // ------------------------------------------------------------------
  // Outputs
  // ------------------------------------------------------------------
  wire host_irq = |(irq_flags & hostirq_en[7:0]) | |(~rx_empty & hostirq_en[11:8]);

  assign uo_out  = {miso, host_irq, pin_out[13:8] ^ out_inv[13:8]};
  assign uio_out = pin_out[7:0] ^ out_inv[7:0];
  assign uio_oe  = pin_oe[7:0] ^ oe_inv;

  wire _unused = &{ena, pin_out[15:14], pin_oe[15:8], tx_full, 1'b0};

endmodule

`default_nettype wire
