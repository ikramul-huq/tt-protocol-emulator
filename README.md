![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/formal/badge.svg)

# BitWeaver: a reprogrammable protocol emulator ASIC

Entry for the [Jane Street protocol emulator ASIC competition](https://blog.janestreet.com/protocol-emulator-asic-competition/),
built on Tiny Tapeout (IHP 130 nm CMOS5L, 8x4 tiles).

BitWeaver has three bit-banging processors ("lanes") with a PIO-compatible
instruction set plus additions for real protocol work:

- **Hardware CRC on the bit stream**, any width and any polynomial (USB CRC5/16, Ethernet CRC32, CAN CRC15, ...)
- **Edge timestamping** with a 32-bit TIMER operand (sniffing, pulse width, auto-baud)
- **Relocatable programs**: each lane runs a 32-word window (its own bank + its neighbour's) of a 48-word memory
- **Open-drain pads** through PINDIRS + PADCTL inversion (I2C, 1-Wire, SMBus)
- **Host-forced instructions**, 8 shared IRQ flags, fractional clock dividers, 2-deep FIFOs per lane

Protocols are programs. UART, SPI and I2C ship as examples, and new protocols
can be added after fabrication without changing the silicon.

| Document | |
|---|---|
| [docs/architecture.md](docs/architecture.md) | Architecture, ISA, register map, pin map |
| [docs/verification.md](docs/verification.md) | Verification approach and results |
| [docs/info.md](docs/info.md) | Tiny Tapeout datasheet page |

## Repository layout

```
src/            RTL (Verilog-2005)
  project.v       top level: register bus, IMEM, pins, IRQs
  pe_lane.v       one lane (the processor)
  pe_fifo.v       4 x 32 FIFO
  pe_spi_host.v   SPI host port
sw/bitweaver/   software
  asm.py          assembler (pioasm-like syntax)
  driver.py       host driver (CPython and MicroPython)
  model.py        cycle-accurate reference model / emulator
sw/programs/    protocol programs (.bw)
test/           cocotb tests: directed (test.py) + random lockstep (test_random.py)
formal/         SymbiYosys proofs
```

## Quick start

```sh
pip install -r test/requirements.txt
cd test && make                        # directed + random lockstep tests (Icarus)
cd ../formal && sby -f fifo.sby && sby -f lane.sby
PYTHONPATH=sw python -m bitweaver.asm sw/programs/i2c.bw
```

## Use of AI tools

The competition asks entrants to describe their AI use. The first version of
the architecture, RTL, assembler, reference model, tests, proofs and
documentation was written with Claude (Anthropic) in a guided session. All
results claimed here come from the tests and proofs in this repository, which
anyone can re-run.

## What is Tiny Tapeout?

Tiny Tapeout is an educational project that makes it easier and cheaper than
ever to get digital and analog designs manufactured on a real chip. See
https://tinytapeout.com.
