<!---
This file is used to generate your project datasheet.
-->

## How it works

This project will become a **reprogrammable protocol emulator**: small programmable
engines that drive and sample pins with cycle-accurate timing, so that protocols such
as UART, SPI and I2C run as small programs instead of fixed hardware, and new protocols
can be added after fabrication.

**Current status (placeholder design):** an 8-bit registered adder. On every rising edge
of `clk`, the sum `ui_in + uio_in` is captured in a register and shown on `uo_out`.
`rst_n` (active low) clears the register to 0. All bidirectional pins are inputs
(`uio_oe = 0`).

## How to test

1. Hold `rst_n` low for a few clock cycles, then release it (set it high).
2. Set `ui_in` and `uio_in` to two numbers, for example 20 and 30.
3. After the next rising clock edge, `uo_out` shows their sum (50), modulo 256.

The automated cocotb test in `test/test.py` performs exactly these steps.

## External hardware

None for the current placeholder design.
