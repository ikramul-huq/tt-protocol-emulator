# BitWeaver architecture and ISA reference

BitWeaver is a reprogrammable protocol emulator: three small bit-banging
processors ("lanes") share an instruction memory, a set of GPIO pins and a
set of IRQ flags. A host (the RP2350 on the Tiny Tapeout demo board) loads
programs and exchanges data over an SPI port. New protocols are added after
fabrication by writing a new program. No protocol is hard-wired.

```
              host SPI (ui_in[7:5], uo_out[7])
                        |
                 +--------------+
                 |  SPI target  |--- register bus ---+-----------------+
                 +--------------+                    |                 |
                                              +-------------+   +-------------+
                                              | IMEM 64x16  |   | config regs |
                                              +-------------+   +-------------+
                                                 |  |  |  |
   +---------+   +---------+   +---------+   +---------+
   | lane 0  |   | lane 1  |   | lane 2  |   | lane 3  |    each lane:
   | TX FIFO |   | TX FIFO |   | TX FIFO |   | TX FIFO |    PC, X, Y, ISR, OSR,
   | RX FIFO |   | RX FIFO |   | RX FIFO |   | RX FIFO |    CRC, clock divider,
   +---------+   +---------+   +---------+   +---------+    side-set, delay
        \            |              |            /
         +---- 16 GPIO (pins, pindirs) + 8 IRQ flags + TIMER ----+
```

## Design choices (and what is different from RP2040 PIO)

The ISA deliberately keeps PIO's encoding for the nine instructions, so the
large body of existing PIO programs and knowledge transfers (the UART and
I2C programs here assemble to the same 16-bit words as `pioasm`). The
additions target things that PIO users usually work around in software:

| Feature | Why |
|---|---|
| **Per-lane CRC unit** (`IN CRC`, `MOV CRC, src`, `MOV dst, CRC`, `crc_mode`) | USB (CRC5/CRC16), Ethernet (CRC32), CAN (CRC15), SD, 1-Wire (CRC8) all need a CRC on the bit stream. The unit taps the bits as they are shifted out (`OUT`) or in (`IN`), so it costs no extra instructions. It works for any width 1..32 and any polynomial (reflected Galois form). |
| **TIMER source** (`IN TIMER, n`) | A free-running 32-bit cycle counter, so edges can be timestamped: logic-analyser capture, pulse-width measurement, auto-baud detection, protocol sniffing. |
| **Relocatable programs in a banked memory** (`BASE` register) | The 48-word memory is 3 banks of 16 words. Lane *n* sees a 32-word window made of bank *n* and bank (*n*+1) mod 3, starting at offset `BASE`. Jump targets are relative, so a program loads anywhere in the window without relocation, and a program longer than 16 words simply spills into the neighbour's bank. Each bank is wired to only two lanes, which keeps the layout routable. |
| **`WAIT JMPPIN`** | Wait on the lane's JMP pin (as on RP2350). |
| **PADCTL output/OE inversion** | Open-drain buses (I2C, 1-Wire, SMBus) driven through PINDIRS, as the RP2040 does with GPIO overrides. |
| **Host-forced instructions** | The host can execute any instruction on any lane (set up X/Y/pins, read CRC, jump), even while the lane is disabled. |
| **Glitch-safe host reads** | An RX FIFO word is only popped once the host has clocked its first bit, so a look-ahead read at the end of an SPI burst never drops data. |

## Pins

| Lane GPIO | Direction | Package pin |
|---|---|---|
| 0..7 | in/out | `uio[0..7]` (output enable = PINDIRS) |
| 8..13 | out | `uo_out[0..5]` |
| 8..12 | in | `ui_in[0..4]` |
| 13..15 | in | read as 0 |
| — | in | `ui_in[5]` host SCK, `ui_in[6]` host CS_N, `ui_in[7]` host MOSI |
| — | out | `uo_out[6]` host IRQ, `uo_out[7]` host MISO |

GPIO 8..12 are separate input and output pins that share an index. This
gives full-duplex dedicated pins (UART TX on GPIO 8 = `uo_out[0]`, RX on
GPIO 8 = `ui_in[0]`). All inputs pass through 2-flop synchronisers, so a lane
sees a pin change 2 clocks late.

When several lanes write the same pin in the same cycle, the highest-numbered
lane wins. Within a lane, side-set wins over the instruction's own write.

## Host interface

SPI mode 0, MSB first, SCK <= f_clk / 8 (use f_clk / 10 for margin).

```
CS low | CMD = {RW, ADDR[6:0]} | DATA word 0 (32 bit) | DATA word 1 | ... | CS high
```

* RW = 1: write. Each complete 32-bit word is written to ADDR.
* RW = 0: read. MISO returns the word at ADDR, starting with the first data bit.
* ADDR increments after each word, except for the FIFO ports 0x08..0x0F, so a
  burst to `TXFn` pushes several words and a burst to `IMEM` loads a whole program.

## Register map

| Addr | Name | Access | Description |
|---|---|---|---|
| 0x00 | CTRL | RW | [3:0] lane enable. Write-only pulses: [7:4] restart lane (PC=wrap_bottom, clear ISR/OSR/delay/exec), [11:8] clock-divider phase reset, [15:12] clear the lane's TX and RX FIFOs |
| 0x01 | FSTAT | R | [3:0] RX empty, [7:4] RX full, [11:8] TX empty, [15:12] TX full |
| 0x02 | IRQ | R/W1C | 8 IRQ flags; writing 1 clears |
| 0x03 | IRQ_FORCE | W | writing 1 sets flags |
| 0x04 | HOSTIRQ_EN | RW | [7:0] flags that assert the host IRQ pin, [11:8] RX-not-empty per lane |
| 0x05 | ID | R | 0x50454D31 ("PEM1") |
| 0x06 | TIMER | R | free-running cycle counter |
| 0x07 | DBG | R | [15:0] synchronised GPIO inputs, [19:16] lane stalled this cycle |
| 0x08+n | TXFn | W | push to lane n TX FIFO (2 deep; dropped if full) |
| 0x0C+n | RXFn | R | pop from lane n RX FIFO (0 if empty) |
| 0x10 | PADCTL | RW | [13:0] invert GPIO output value, [23:16] invert `uio` output enable |
| 0x20+8n+0 | CLKDIV | RW | [31:16] integer, [15:8] fraction (1/256). Lane steps every int+frac/256 clocks. int 0 = 65536 |
| 0x20+8n+1 | EXECCTRL | RW | [4:0] wrap_bottom, [9:5] wrap_top, [13:10] jmp_pin, [16:14] side-set field width (incl. enable bit), [17] side-set enable bit present (`opt`), [18] side-set drives pindirs, [19] status source (0 TX, 1 RX), [22:20] status level N |
| 0x20+8n+2 | SHIFTCTRL | RW | [0] autopush, [1] autopull, [2] IN shifts right, [3] OUT shifts right, [8:4] push threshold, [13:9] pull threshold (0 = 32), [15:14] CRC mode (0 off, 1 OUT bits, 2 IN bits) |
| 0x20+8n+3 | PINCTRL | RW | [3:0] out_base, [8:4] out_count (0..16), [12:9] set_base, [15:13] set_count (0..5), [19:16] side_base, [23:20] in_base |
| 0x20+8n+4 | INSTR | W/R | write: force-execute instruction; read: current instruction |
| 0x20+8n+5 | BASE | RW | program offset in the lane's 32-word window (0..31) |
| 0x20+8n+6 | ADDR | R | program counter (relative to BASE) |
| 0x20+8n+7 | CRCPOLY | RW | reflected polynomial (e.g. 0xEDB88320 CRC-32, 0xA001 CRC-16, 0x14 CRC-5) |
| 0x40..0x6F | IMEM | W | instruction memory, 48 x 16 bit, 3 banks of 16 (write-only; 0x70..0x7F unused) |

## Execution model

Every system clock, a lane's clock divider decides whether the lane takes a
*step*. On a step with no pending delay, the lane issues its current instruction:

1. The side-set value, if any, is applied. This happens even if the instruction stalls.
2. The instruction executes. If its condition is not met (WAIT false, FIFO
   full/empty with blocking, autopush/autopull blocked, IRQ WAIT), it
   **stalls**: nothing is committed and it is retried on the next step.
3. On completion: PC advances (`wrap_top` -> `wrap_bottom`) or jumps, and
   the delay field loads the delay counter. Delay steps are idle.

Instruction source priority: host-forced instruction, then instruction latched
by `OUT EXEC` / `MOV EXEC`, then IMEM[16n + ((BASE + PC) mod 32)] for lane n. Forced/latched instructions
do not advance the PC unless they jump.

### Instruction encoding

```
 15 13 12      8 7    5 4      0
+-----+---------+------+--------+
| op  | side/dly| f_hi |  f_lo  |
+-----+---------+------+--------+
```

The 5-bit side/delay field holds the side-set bits (top, width from EXECCTRL)
and the delay (remaining low bits).

| op | Instruction | f_hi | f_lo |
|---|---|---|---|
| 000 | `JMP cond, addr` | cond: always, !X, X--, !Y, Y--, X!=Y, PIN, !OSRE | target (0..31, relative to BASE) |
| 001 | `WAIT pol src idx` | [7] polarity, [6:5] GPIO (absolute), PIN (in_base+idx), IRQ, JMPPIN | index (IRQ: bit4 = relative to lane) |
| 010 | `IN src, n` | PINS, X, Y, NULL, **CRC**, **TIMER**, ISR, OSR | bit count (0 = 32) |
| 011 | `OUT dst, n` | PINS, X, Y, NULL, PINDIRS, PC, ISR, EXEC | bit count (0 = 32) |
| 100 | `PUSH/PULL` | [7] 0 push / 1 pull, [6] iffull/ifempty, [5] block | 0 |
| 101 | `MOV dst, op src` | PINS, X, Y, **CRC**, EXEC, PC, ISR, OSR | [4:3] op: none, invert, bit-reverse; [2:0] src: PINS, X, Y, NULL, **CRC**, STATUS, ISR, OSR |
| 110 | `IRQ [clear] [wait] idx` | [6] clear, [5] wait | index (bit4 = relative: lower 2 bits + lane id mod 4) |
| 111 | `SET dst, value` | PINS, X, Y, -, PINDIRS | 5-bit value |

### Shift registers and FIFOs

* ISR/OSR are 32 bit with a shift counter (0..32). `!OSRE` is true while the
  OSR count < pull threshold.
* **Autopull:** an `OUT` that finds OSR count >= threshold refills OSR from the
  TX FIFO in the same step (it stalls if the FIFO is empty). After reset or
  restart the OSR counts as empty.
* **Autopush:** an `IN` that brings the ISR count to >= threshold pushes the
  new ISR value in the same step (it stalls if the RX FIFO is full).
* Non-blocking `PULL` on an empty FIFO copies X into OSR. Non-blocking `PUSH` on a
  full FIFO discards ISR.

### CRC unit

`crc <- (crc >> 1) ^ (poly if (crc[0] ^ bit) else 0)` for every bit that goes
through `OUT`/`IN` with a bit count of 1, when `crc_mode` selects that
direction. Feed bits in wire order. The register must be seeded with a value
that fits the CRC width (e.g. `mov osr, !null` / `out x, 16` / `mov crc, x`
for 0xFFFF). MSB-first protocols (CAN) use the bit-reversed polynomial and read
the result bit-reversed (`mov isr, ::crc`).

## Physical design notes (what the layout taught us)

The first layouts failed, and each failure changed the design:

| Attempt | Failure | Change |
|---|---|---|
| 1 | Cell overlap after clock-tree synthesis (DPL-0033) near ~1,600 tie cells | All flip-flops use the asynchronous reset pin, so the IHP flops need no tie cells |
| 2 | Cells filled 95% of the die: the default speed-optimised synthesis (DELAY 4) doubled the logic | `SYNTH_STRATEGY` = `AREA 2`: 0.47 mm² instead of 0.97 mm² of cells |
| 3 | Detailed routing did not converge in 6 hours (53,169 violations). Global routing showed why: only Metal2-Metal4 carry signals, at 92% / 103% / 63% usage | IMEM changed from one shared memory read by 5 ports (a 64-way crossbar) to banks read by 2 lanes each; IMEM made write-only; FIFOs reduced to 2 entries; lanes reduced from 4 to 3 |

Pre-layout estimate after these changes (Yosys, `AREA 2` script, sg13cmos5l cells):
about 0.31 mm² of cells in a 1.21 mm² core (~26%), down from 0.48 mm².
The register map keeps room for a fourth lane (`NLANES` in `src/project.v`). Clock: 50 MHz. The `gds`
workflow reports the real utilisation and timing.
