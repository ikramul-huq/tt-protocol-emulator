## How it works

BitWeaver is a reprogrammable protocol emulator. Three small bit-banging
processors ("lanes") run programs from a 48 x 16-bit instruction memory (3 banks).
Each lane has a clock divider (16.8 fractional), X/Y scratch registers, 32-bit
input/output shift registers with auto-push/pull, a 2-word TX and RX FIFO to
the host, side-set and delay fields for cycle-exact pin timing, and a
**bit-serial CRC unit** (any width, any polynomial) that taps the shifted bits.
A 32-bit TIMER can be sampled to timestamp edges.

The instruction set follows the RP2040 PIO encoding (JMP, WAIT, IN, OUT,
PUSH/PULL, MOV, IRQ, SET), so existing PIO programs carry over. BitWeaver adds
CRC and TIMER operands, relocatable programs (each lane has a BASE register),
WAIT on the JMP pin, and pad inversion for open-drain buses.

A host (the RP2350 on the demo board) loads programs and moves data over an SPI
port (mode 0, SCK <= clk/10): one command byte `{RW, ADDR[6:0]}` followed by
32-bit big-endian words.

Supported and tested in simulation (RTL and gate level): UART TX/RX (8N1, any
baud, framing-error IRQ), SPI controller (mode 0), I2C controller (start,
repeated start, stop, ACK/NAK, clock stretching), CRC-32/CRC-16/CRC-5, edge
timestamping, and all of them running concurrently on different lanes.

Full specification: [architecture.md](architecture.md).

## How to test

1. Clock 50 MHz. Hold `rst_n` low, then release.
2. Connect the host SPI: `ui_in[5]` SCK, `ui_in[6]` CS_N, `ui_in[7]` MOSI,
   `uo_out[7]` MISO. Read register 0x05: it must return 0x50454D31.
3. Assemble a program (`python -m bitweaver.asm sw/programs/uart_tx.bw`) and
   load it with the driver in `sw/bitweaver/driver.py` (pure Python, runs in
   MicroPython on the demo board):

```python
bw = BitWeaver(spi_xfer)
bw.setup_lane(0, assemble(open("uart_tx.bw").read()), clkdiv=50e6 / (8 * 115200),
              pins=pinctrl_value(out_base=8, out_count=1, side_base=8))
bw.exec(0, assemble("mov pins, !null").words[0])  # idle high
bw.enable(1)
bw.put(0, list(b"hello\n"))                         # TX appears on uo_out[0]
```

Example programs are in `sw/programs/`: `uart_tx`, `uart_rx`, `spi_mode0`,
`i2c` (+ `i2c_seq`), `crc_stream`, `edge_timer`.

## External hardware

None required. For I2C, add pull-up resistors (e.g. 4.7 kOhm to 3.3 V) on the
two `uio` pins used for SDA/SCL. A UART-to-USB adapter or a logic analyser on
`uo_out[0..5]` makes the demos visible.
