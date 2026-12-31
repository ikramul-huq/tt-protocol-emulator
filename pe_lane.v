/*
 * Copyright (c) 2026 Ikramul Huq
 * SPDX-License-Identifier: Apache-2.0
 *
 * pe_lane: one programmable "lane" (state machine) of the protocol emulator.
 *
 * A lane executes 16-bit instructions from a 32-word window of the shared
 * 64-word instruction memory (window start = BASE register, so programs are
 * position independent). The ISA is PIO-inspired (JMP/WAIT/IN/OUT/PUSH/PULL/
 * MOV/IRQ/SET with side-set + delay) and adds:
 *   - a per-lane bit-serial CRC unit (any width 1..32, any polynomial),
 *   - a free-running TIMER source for edge timestamping / auto-baud,
 *   - relocatable programs (BASE register) and WAIT on JMP_PIN.
 * See docs/architecture.md for the full specification.
 */

`default_nettype none

module pe_lane #(
    parameter [1:0] LANE_ID = 2'd0
) (
    input  wire        clk,
    input  wire        rst,             // synchronous, active high

    // control
    input  wire        en,              // lane enabled
    input  wire        restart,         // pulse: clear internal state
    input  wire        div_restart,     // pulse: clear clock divider phase

    // configuration
    input  wire [31:0] cfg_clkdiv,      // [31:16] int, [15:8] frac
    input  wire [31:0] cfg_exec,        // EXECCTRL
    input  wire [31:0] cfg_shift,       // SHIFTCTRL
    input  wire [31:0] cfg_pins,        // PINCTRL
    input  wire [31:0] cfg_crcpoly,     // reflected CRC polynomial

    // host forced instruction
    input  wire        host_exec_wr,    // pulse
    input  wire [15:0] host_exec_instr,

    // instruction fetch (address relative to BASE is added outside)
    output wire [4:0]  pc_o,
    input  wire [15:0] imem_rdata,      // instruction at BASE+pc

    // pins
    input  wire [15:0] pins_in,
    output wire [15:0] pin_we,
    output wire [15:0] pin_val,
    output wire [15:0] dir_we,
    output wire [15:0] dir_val,

    // IRQ flags (shared)
    input  wire [7:0]  irq_flags,
    output wire [7:0]  irq_set_o,
    output wire [7:0]  irq_clr_o,

    // TX FIFO (host -> lane)
    input  wire [31:0] tx_data,
    input  wire        tx_empty,
    input  wire [2:0]  tx_level,
    output wire        tx_pop_o,

    // RX FIFO (lane -> host)
    input  wire        rx_full,
    input  wire [2:0]  rx_level,
    output wire        rx_push_o,
    output wire [31:0] rx_wdata_o,

    // misc
    input  wire [31:0] timer,
    output wire [15:0] cur_instr,
    output wire        stalled
);

  // ------------------------------------------------------------------
  // Configuration fields
  // ------------------------------------------------------------------
  wire [15:0] div_int     = cfg_clkdiv[31:16];
  wire [7:0]  div_frac    = cfg_clkdiv[15:8];

  wire [4:0]  wrap_bottom = cfg_exec[4:0];
  wire [4:0]  wrap_top    = cfg_exec[9:5];
  wire [3:0]  jmp_pin     = cfg_exec[13:10];
  wire [2:0]  side_count  = cfg_exec[16:14];  // total bits incl. enable bit
  wire        side_en     = cfg_exec[17];
  wire        side_pindir = cfg_exec[18];
  wire        status_sel  = cfg_exec[19];
  wire [2:0]  status_n    = cfg_exec[22:20];

  wire        autopush    = cfg_shift[0];
  wire        autopull    = cfg_shift[1];
  wire        in_right    = cfg_shift[2];
  wire        out_right   = cfg_shift[3];
  wire [5:0]  push_th     = (cfg_shift[8:4]  == 5'd0) ? 6'd32 : {1'b0, cfg_shift[8:4]};
  wire [5:0]  pull_th     = (cfg_shift[13:9] == 5'd0) ? 6'd32 : {1'b0, cfg_shift[13:9]};
  wire [1:0]  crc_mode    = cfg_shift[15:14];

  wire [3:0]  out_base    = cfg_pins[3:0];
  wire [4:0]  out_count   = cfg_pins[8:4];
  wire [3:0]  set_base    = cfg_pins[12:9];
  wire [2:0]  set_count   = cfg_pins[15:13];
  wire [3:0]  side_base   = cfg_pins[19:16];
  wire [3:0]  in_base     = cfg_pins[23:20];

  // ------------------------------------------------------------------
  // Helpers
  // ------------------------------------------------------------------
  function [15:0] rotl16;
    input [15:0] v;
    input [3:0] s;
    reg [31:0] t;
    begin
      t = {v, v} << s;
      rotl16 = t[31:16];
    end
  endfunction

  function [15:0] rotr16;
    input [15:0] v;
    input [3:0] s;
    reg [31:0] t;
    begin
      t = {v, v} >> s;
      rotr16 = t[15:0];
    end
  endfunction

  function [15:0] lowmask16;  // n in 0..16 -> n ones
    input [4:0] n;
    begin
      lowmask16 = (n >= 5'd16) ? 16'hFFFF : ((16'd1 << n[3:0]) - 16'd1);
    end
  endfunction

  function [31:0] lowmask32;  // n in 0..32
    input [5:0] n;
    begin
      lowmask32 = (n >= 6'd32) ? 32'hFFFF_FFFF : ((32'd1 << n[4:0]) - 32'd1);
    end
  endfunction

  function [31:0] bitrev32;
    input [31:0] v;
    integer i;
    begin
      for (i = 0; i < 32; i = i + 1) bitrev32[i] = v[31-i];
    end
  endfunction

  function [5:0] satadd;  // min(a+b, 32)
    input [5:0] a;
    input [5:0] b;
    reg [6:0] s;
    begin
      s = {1'b0, a} + {1'b0, b};
      satadd = (s > 7'd32) ? 6'd32 : s[5:0];
    end
  endfunction

  // ------------------------------------------------------------------
  // Architectural state
  // ------------------------------------------------------------------
  reg [4:0]  pc;
  reg [31:0] x, y, isr, osr, crc;
  reg [5:0]  isr_cnt, osr_cnt;
  reg [4:0]  delay_cnt;
  reg        exec_pend;     // instruction latched by OUT EXEC / MOV EXEC
  reg [15:0] exec_instr;
  reg        host_pend;     // instruction forced by host
  reg [15:0] host_instr;
  reg        irq_waiting;   // IRQ ... WAIT: flag set, waiting for clear

  // clock divider
  reg [15:0] div_cnt;
  reg [7:0]  frac_acc;
  wire       tick = en && (div_cnt == 16'd0);
  wire [8:0] frac_sum = {1'b0, frac_acc} + {1'b0, div_frac};

  // ------------------------------------------------------------------
  // Instruction selection and decode
  // ------------------------------------------------------------------
  wire        from_imem = !host_pend && !exec_pend;
  wire [15:0] instr     = host_pend ? host_instr : (exec_pend ? exec_instr : imem_rdata);

  // a step happens when the lane issues the current instruction
  wire active = host_pend ? (en ? tick : 1'b1) : (tick && (delay_cnt == 5'd0));

  wire [2:0] op    = instr[15:13];
  wire [4:0] dsfld = instr[12:8];
  wire [2:0] f_hi  = instr[7:5];
  wire [4:0] f_lo  = instr[4:0];
  wire [5:0] bitcnt = (f_lo == 5'd0) ? 6'd32 : {1'b0, f_lo};

  // side-set / delay split
  wire [2:0] side_vbits = (side_count == 3'd0) ? 3'd0 : (side_count - {2'b0, side_en});
  wire [4:0] delay_mask = (5'h1F >> side_count);
  wire [4:0] delay_val  = dsfld & delay_mask;
  wire [4:0] side_raw   = dsfld >> (3'd5 - side_count);   // top side_count bits
  wire       side_do    = (side_count != 3'd0) &&
                          (!side_en || side_raw[side_vbits]);
  wire [4:0] side_bits  = side_raw & ((5'd1 << side_vbits) - 5'd1);

  // pins as seen from in_base, replicated to 32 bits
  wire [15:0] pins_rot = rotr16(pins_in, in_base);
  wire [31:0] pins32   = {pins_rot, pins_rot};

  wire jmp_pin_val = pins_in[jmp_pin];

  // IRQ index decode (bit4 = relative to lane id)
  wire [2:0] irq_num = f_lo[4] ? {f_lo[2], f_lo[1:0] + LANE_ID} : f_lo[2:0];

  // STATUS
  wire [31:0] status_val = (status_sel ? ({1'b0, rx_level} < {1'b0, status_n})
                                       : ({1'b0, tx_level} < {1'b0, status_n}))
                           ? 32'hFFFF_FFFF : 32'h0;

  // ------------------------------------------------------------------
  // Combinational execution
  // ------------------------------------------------------------------
  reg        stall;
  reg        do_jump;
  reg [4:0]  jump_to;
  reg [31:0] n_x, n_y, n_isr, n_osr, n_crc;
  reg [5:0]  n_isr_cnt, n_osr_cnt;
  reg        n_exec_pend;
  reg [15:0] n_exec_instr;
  reg        n_irq_waiting;
  reg [15:0] i_pin_we, i_pin_val, i_dir_we, i_dir_val;
  reg        crc_feed;
  reg [7:0]  irq_set, irq_clr;
  reg        tx_pop, rx_push;
  reg [31:0] rx_wdata;
  reg        crc_bit;

  // scratch
  reg [31:0] src_osr;
  reg [5:0]  src_osr_cnt;
  reg [31:0] out_data;
  reg [31:0] in_data;
  reg [31:0] mov_src;
  reg [31:0] mov_val;
  reg        cond;
  reg        wait_val;

  always @* begin
    stall         = 1'b0;
    do_jump       = 1'b0;
    jump_to       = f_lo;
    n_x           = x;
    n_y           = y;
    n_isr         = isr;
    n_osr         = osr;
    n_crc         = crc;
    n_isr_cnt     = isr_cnt;
    n_osr_cnt     = osr_cnt;
    n_exec_pend   = exec_pend;
    n_exec_instr  = exec_instr;
    n_irq_waiting = irq_waiting;
    i_pin_we      = 16'h0;
    i_pin_val     = 16'h0;
    i_dir_we      = 16'h0;
    i_dir_val     = 16'h0;
    irq_set       = 8'h0;
    irq_clr       = 8'h0;
    tx_pop        = 1'b0;
    rx_push       = 1'b0;
    rx_wdata      = isr;
    crc_feed      = 1'b0;
    crc_bit       = 1'b0;
    src_osr       = osr;
    src_osr_cnt   = osr_cnt;
    out_data      = 32'h0;
    in_data       = 32'h0;
    mov_src       = 32'h0;
    mov_val       = 32'h0;
    cond          = 1'b0;
    wait_val      = 1'b0;

    // the instruction being consumed from the exec latch frees it
    if (!host_pend && exec_pend) n_exec_pend = 1'b0;

    case (op)
      // ---------------------------------------------------------- JMP
      3'b000: begin
        case (f_hi)
          3'd0: cond = 1'b1;
          3'd1: cond = (x == 32'd0);
          3'd2: begin cond = (x != 32'd0); n_x = x - 32'd1; end
          3'd3: cond = (y == 32'd0);
          3'd4: begin cond = (y != 32'd0); n_y = y - 32'd1; end
          3'd5: cond = (x != y);
          3'd6: cond = jmp_pin_val;
          default: cond = (osr_cnt < pull_th);  // !OSRE
        endcase
        do_jump = cond;
        jump_to = f_lo;
      end

      // ---------------------------------------------------------- WAIT
      3'b001: begin
        case (f_hi[1:0])
          2'd0: wait_val = pins_in[f_lo[3:0]];
          2'd1: wait_val = pins_rot[f_lo[3:0]];
          2'd2: wait_val = irq_flags[irq_num];
          default: wait_val = jmp_pin_val;
        endcase
        if (wait_val != f_hi[2]) stall = 1'b1;
        else if (f_hi[1:0] == 2'd2 && f_hi[2]) irq_clr[irq_num] = 1'b1;
      end

      // ---------------------------------------------------------- IN
      3'b010: begin
        case (f_hi)
          3'd0: in_data = pins32;
          3'd1: in_data = x;
          3'd2: in_data = y;
          3'd3: in_data = 32'h0;
          3'd4: in_data = crc;
          3'd5: in_data = timer;
          3'd6: in_data = isr;
          default: in_data = osr;
        endcase
        in_data = in_data & lowmask32(bitcnt);
        if (in_right) n_isr = (isr >> bitcnt) | (in_data << (6'd32 - bitcnt));
        else          n_isr = (isr << bitcnt) | in_data;
        n_isr_cnt = satadd(isr_cnt, bitcnt);
        if (crc_mode == 2'd2 && bitcnt == 6'd1) begin
          crc_feed = 1'b1;
          crc_bit  = in_data[0];
        end
        if (autopush && n_isr_cnt >= push_th) begin
          if (rx_full) begin
            stall    = 1'b1;
            crc_feed = 1'b0;
          end else begin
            rx_push   = 1'b1;
            rx_wdata  = n_isr;
            n_isr     = 32'h0;
            n_isr_cnt = 6'd0;
          end
        end
      end

      // ---------------------------------------------------------- OUT
      3'b011: begin
        if (autopull && osr_cnt >= pull_th) begin
          if (tx_empty) begin
            stall = 1'b1;
          end else begin
            tx_pop      = 1'b1;
            src_osr     = tx_data;
            src_osr_cnt = 6'd0;
          end
        end
        if (out_right) begin
          out_data = src_osr & lowmask32(bitcnt);
          n_osr    = src_osr >> bitcnt;
        end else begin
          out_data = src_osr >> (6'd32 - bitcnt);
          n_osr    = src_osr << bitcnt;
        end
        n_osr_cnt = satadd(src_osr_cnt, bitcnt);
        if (crc_mode == 2'd1 && bitcnt == 6'd1) begin
          crc_feed = 1'b1;
          crc_bit  = out_data[0];
        end
        case (f_hi)
          3'd0: begin
            i_pin_we  = rotl16(lowmask16(out_count), out_base);
            i_pin_val = rotl16(out_data[15:0], out_base);
          end
          3'd1: n_x = out_data;
          3'd2: n_y = out_data;
          3'd3: ;  // NULL
          3'd4: begin
            i_dir_we  = rotl16(lowmask16(out_count), out_base);
            i_dir_val = rotl16(out_data[15:0], out_base);
          end
          3'd5: begin do_jump = 1'b1; jump_to = out_data[4:0]; end
          3'd6: begin n_isr = out_data; n_isr_cnt = bitcnt; end
          default: begin n_exec_pend = 1'b1; n_exec_instr = out_data[15:0]; end
        endcase
        if (stall) begin
          // nothing committed while stalled
          tx_pop   = 1'b0;
          crc_feed = 1'b0;
        end
      end

      // ---------------------------------------------------------- PUSH / PULL
      3'b100: begin
        if (!f_hi[2]) begin
          // PUSH [iffull] [block]
          if (f_hi[1] && isr_cnt < push_th) begin
            // not full yet: no-op
          end else if (rx_full) begin
            if (f_hi[0]) stall = 1'b1;
            else begin n_isr = 32'h0; n_isr_cnt = 6'd0; end  // dropped
          end else begin
            rx_push   = 1'b1;
            rx_wdata  = isr;
            n_isr     = 32'h0;
            n_isr_cnt = 6'd0;
          end
        end else begin
          // PULL [ifempty] [block]
          if (f_hi[1] && osr_cnt < pull_th) begin
            // not empty yet: no-op
          end else if (tx_empty) begin
            if (f_hi[0]) stall = 1'b1;
            else begin n_osr = x; n_osr_cnt = 6'd0; end
          end else begin
            tx_pop    = 1'b1;
            n_osr     = tx_data;
            n_osr_cnt = 6'd0;
          end
        end
      end

      // ---------------------------------------------------------- MOV
      3'b101: begin
        case (f_lo[2:0])
          3'd0: mov_src = pins32;
          3'd1: mov_src = x;
          3'd2: mov_src = y;
          3'd3: mov_src = 32'h0;
          3'd4: mov_src = crc;
          3'd5: mov_src = status_val;
          3'd6: mov_src = isr;
          default: mov_src = osr;
        endcase
        case (f_lo[4:3])
          2'd1:    mov_val = ~mov_src;
          2'd2:    mov_val = bitrev32(mov_src);
          default: mov_val = mov_src;
        endcase
        case (f_hi)
          3'd0: begin
            i_pin_we  = rotl16(lowmask16(out_count), out_base);
            i_pin_val = rotl16(mov_val[15:0], out_base);
          end
          3'd1: n_x = mov_val;
          3'd2: n_y = mov_val;
          3'd3: n_crc = mov_val;
          3'd4: begin n_exec_pend = 1'b1; n_exec_instr = mov_val[15:0]; end
          3'd5: begin do_jump = 1'b1; jump_to = mov_val[4:0]; end
          3'd6: begin n_isr = mov_val; n_isr_cnt = 6'd0; end
          default: begin n_osr = mov_val; n_osr_cnt = 6'd0; end
        endcase
      end

      // ---------------------------------------------------------- IRQ
      3'b110: begin
        if (f_hi[1]) begin
          irq_clr[irq_num] = 1'b1;
        end else if (!irq_waiting) begin
          irq_set[irq_num] = 1'b1;
          if (f_hi[0]) begin
            n_irq_waiting = 1'b1;
            stall         = 1'b1;
          end
        end else begin
          if (irq_flags[irq_num]) stall = 1'b1;
          else n_irq_waiting = 1'b0;
        end
      end

      // ---------------------------------------------------------- SET
      default: begin
        case (f_hi)
          3'd0: begin
            i_pin_we  = rotl16(lowmask16({2'b0, set_count}), set_base);
            i_pin_val = rotl16({11'h0, f_lo}, set_base);
          end
          3'd1: n_x = {27'h0, f_lo};
          3'd2: n_y = {27'h0, f_lo};
          3'd4: begin
            i_dir_we  = rotl16(lowmask16({2'b0, set_count}), set_base);
            i_dir_val = rotl16({11'h0, f_lo}, set_base);
          end
          default: ;
        endcase
      end
    endcase

    // CRC update (bit-serial, reflected / LSB-first Galois form)
    if (crc_feed)
      n_crc = (crc >> 1) ^ (((crc[0] ^ crc_bit)) ? cfg_crcpoly : 32'h0);

    // a stalled instruction keeps the exec latch and commits nothing
    if (stall) begin
      n_exec_pend  = exec_pend;
      n_exec_instr = exec_instr;
    end
  end

  // ------------------------------------------------------------------
  // Outputs (gated by 'active'; instruction effects also by !stall)
  // ------------------------------------------------------------------
  wire        commit  = active && !stall;
  wire [15:0] side_we = (active && side_do)
                        ? rotl16(lowmask16({2'b0, side_vbits}), side_base) : 16'h0;
  wire [15:0] side_v  = rotl16({11'h0, side_bits}, side_base);

  wire [15:0] ip_we = commit ? i_pin_we : 16'h0;
  wire [15:0] id_we = commit ? i_dir_we : 16'h0;
  wire [15:0] sp_we = side_pindir ? 16'h0 : side_we;
  wire [15:0] sd_we = side_pindir ? side_we : 16'h0;

  // side-set has priority over the instruction's own pin/pindir write
  assign pin_we  = ip_we | sp_we;
  assign pin_val = (sp_we & side_v) | (~sp_we & i_pin_val);
  assign dir_we  = id_we | sd_we;
  assign dir_val = (sd_we & side_v) | (~sd_we & i_dir_val);

  assign pc_o      = pc;
  assign cur_instr = instr;
  assign stalled   = active && stall;

  // FIFO strobes only on a committed step. IRQ set may happen on the first
  // (stalling) step of IRQ ... WAIT, so IRQ strobes are qualified by 'active'.
  assign tx_pop_o   = commit && tx_pop;
  assign rx_push_o  = commit && rx_push;
  assign rx_wdata_o = rx_wdata;
  assign irq_set_o  = active ? irq_set : 8'h0;
  assign irq_clr_o  = active ? irq_clr : 8'h0;

  // ------------------------------------------------------------------
  // Sequential
  // ------------------------------------------------------------------
  always @(posedge clk or posedge rst) begin
    if (rst) begin
      pc          <= 5'd0;
      x           <= 32'd0;
      y           <= 32'd0;
      isr         <= 32'd0;
      osr         <= 32'd0;
      crc         <= 32'd0;
      isr_cnt     <= 6'd0;
      osr_cnt     <= 6'd32;
      delay_cnt   <= 5'd0;
      exec_pend   <= 1'b0;
      exec_instr  <= 16'd0;
      host_pend   <= 1'b0;
      host_instr  <= 16'd0;
      irq_waiting <= 1'b0;
      div_cnt     <= 16'd0;
      frac_acc    <= 8'd0;
    end else begin
      // clock divider
      if (div_restart) begin
        div_cnt  <= 16'd0;
        frac_acc <= 8'd0;
      end else if (en) begin
        if (div_cnt == 16'd0) begin
          frac_acc <= frac_sum[7:0];
          div_cnt  <= div_int - 16'd1 + {15'd0, frac_sum[8]};
        end else begin
          div_cnt <= div_cnt - 16'd1;
        end
      end

      // delay countdown
      if (tick && delay_cnt != 5'd0 && !host_pend)
        delay_cnt <= delay_cnt - 5'd1;

      if (restart) begin
        pc          <= wrap_bottom;
        isr         <= 32'd0;
        osr         <= 32'd0;
        isr_cnt     <= 6'd0;
        osr_cnt     <= 6'd32;
        delay_cnt   <= 5'd0;
        exec_pend   <= 1'b0;
        irq_waiting <= 1'b0;
      end else begin
        if (active) begin
          // IRQ wait state changes even on a stalled step (first IRQ WAIT step)
          irq_waiting <= n_irq_waiting;
        end
        if (commit) begin
          x          <= n_x;
          y          <= n_y;
          isr        <= n_isr;
          osr        <= n_osr;
          crc        <= n_crc;
          isr_cnt    <= n_isr_cnt;
          osr_cnt    <= n_osr_cnt;
          exec_pend  <= n_exec_pend;
          exec_instr <= n_exec_instr;
          if (do_jump)        pc <= jump_to;
          else if (from_imem) pc <= (pc == wrap_top) ? wrap_bottom : pc + 5'd1;
          if (!host_pend)     delay_cnt <= delay_val;
        end
      end

      // host forced instruction
      if (host_exec_wr) begin
        host_pend  <= 1'b1;
        host_instr <= host_exec_instr;
      end else if (commit && host_pend) begin
        host_pend <= 1'b0;
      end
    end
  end


`ifdef FORMAL
  // ------------------------------------------------------------------
  // Formal properties (formal/lane.sby). All inputs are unconstrained,
  // except that the FIFO status inputs are consistent with each other.
  // ------------------------------------------------------------------
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) if (!f_past_valid) assume (rst);
  always @(*) begin
    assume (tx_empty == (tx_level == 3'd0));
    assume (rx_full  == (rx_level == 3'd4));
    assume (tx_level <= 3'd4 && rx_level <= 3'd4);
  end

  always @(*) begin
    if (f_past_valid && !rst) begin
      // shift counters never exceed 32
      assert (isr_cnt <= 6'd32);
      assert (osr_cnt <= 6'd32);
      // never pop an empty TX FIFO or push into a full RX FIFO
      assert (!(tx_pop_o && tx_empty));
      assert (!(rx_push_o && rx_full));
      // FIFO strobes only on committed steps
      assert (!tx_pop_o  || commit);
      assert (!rx_push_o || commit);
      // a stalled step writes no pins through the instruction itself
      if (stalled) assert ((pin_we & ~side_we) == 16'h0 && (dir_we & ~side_we) == 16'h0);
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && !$past(rst) && !rst && !$past(restart)) begin
      // a step that did not commit leaves the architectural state alone
      if (!$past(commit)) begin
        assert (x == $past(x));
        assert (y == $past(y));
        assert (isr == $past(isr));
        assert (osr == $past(osr));
        assert (crc == $past(crc));
        assert (pc == $past(pc));
      end
      // a disabled lane does nothing unless the host forces an instruction
      if (!$past(en) && !$past(host_pend))
        assert (pc == $past(pc) && x == $past(x) && y == $past(y));
      // the delay counter only counts down while idle
      if ($past(delay_cnt) != 5'd0 && !$past(commit))
        assert (delay_cnt == $past(delay_cnt) || delay_cnt == $past(delay_cnt) - 5'd1);
    end
  end
`endif

  wire _unused = &{1'b0, delay_mask[4], 1'b0};

endmodule

`default_nettype wire
