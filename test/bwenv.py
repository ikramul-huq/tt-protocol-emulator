# SPDX-FileCopyrightText: © 2026 Ikramul Huq
# SPDX-License-Identifier: Apache-2.0
"""
Shared cocotb test environment for BitWeaver.

- Env owns the chip's input pins. Every falling clock edge it asks each
  attached bus model (UART, SPI target, I2C target, ...) for the levels it
  drives, and writes ui_in / uio_in.
- AsyncBitWeaver is the async twin of sw/bitweaver/driver.py: it talks to
  the chip through the real SPI host port (bit-banged on ui_in[7:5]).
"""

import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sw"))

from bitweaver import driver as drv  # noqa: E402
from bitweaver.asm import assemble  # noqa: E402

PROG_DIR = os.path.join(os.path.dirname(__file__), "..", "sw", "programs")
CLK_NS = 20  # 50 MHz
SPI_HALF = 5  # host SCK half period in clocks (SCK = clk/10)
GL = os.environ.get("GATES", "no") == "yes"


def load_prog(name):
    with open(os.path.join(PROG_DIR, name + ".bw")) as f:
        return assemble(f.read(), name)


def _int(sig):
    try:
        return int(sig.value)
    except ValueError:
        return 0  # X/Z -> 0


class Env:
    def __init__(self, dut):
        self.dut = dut
        self.sck = 0
        self.csn = 1
        self.mosi = 0
        self.gpio_in = 0       # ui_in[4:0]
        self.uio_ext = 0xFF    # external level on uio pins when not driven
        self.models = []       # objects with .drive(env) called each cycle
        self.cycle = 0

    # pad views -------------------------------------------------------
    @property
    def uo(self):
        return _int(self.dut.uo_out)

    @property
    def uio_out(self):
        return _int(self.dut.uio_out)

    @property
    def uio_oe(self):
        return _int(self.dut.uio_oe)

    def gpio_out(self, idx):
        """Level of lane GPIO idx as seen on the pad (8..13 -> uo_out)."""
        if idx < 8:
            oe = (self.uio_oe >> idx) & 1
            return (self.uio_out >> idx) & 1 if oe else (self.uio_ext >> idx) & 1
        return (self.uo >> (idx - 8)) & 1

    async def start(self):
        cocotb.start_soon(Clock(self.dut.clk, CLK_NS, unit="ns").start())
        cocotb.start_soon(self._drive_loop())
        await self.reset()

    async def reset(self):
        self.dut.ena.value = 1
        self.dut.rst_n.value = 0
        self._apply()
        await ClockCycles(self.dut.clk, 5)
        self.dut.rst_n.value = 1
        await ClockCycles(self.dut.clk, 5)

    def _apply(self):
        ui = (self.mosi << 7) | (self.csn << 6) | (self.sck << 5) | (self.gpio_in & 0x1F)
        self.dut.ui_in.value = ui
        # a pad reads back its own driven value; otherwise the external level
        oe, out = self.uio_oe, self.uio_out
        self.dut.uio_in.value = ((oe & out) | (~oe & self.uio_ext)) & 0xFF

    async def _drive_loop(self):
        while True:
            await FallingEdge(self.dut.clk)
            self.cycle += 1
            for m in self.models:
                m.drive(self)
            self._apply()

    # host SPI ------------------------------------------------------------
    async def spi_xfer(self, data):
        clk = self.dut.clk
        rx = bytearray()
        self.csn = 0
        await ClockCycles(clk, SPI_HALF)
        for byte in data:
            r = 0
            for bit in range(7, -1, -1):
                self.mosi = (byte >> bit) & 1
                await ClockCycles(clk, SPI_HALF)
                self.sck = 1
                await FallingEdge(clk)
                await ReadOnly()
                r = (r << 1) | ((self.uo >> 7) & 1)
                await ClockCycles(clk, SPI_HALF)
                self.sck = 0
            rx.append(r)
        await ClockCycles(clk, SPI_HALF)
        self.csn = 1
        await ClockCycles(clk, 4)
        return bytes(rx)


class AsyncBitWeaver:
    """Async version of bitweaver.driver.BitWeaver for cocotb."""

    def __init__(self, env):
        self.env = env
        self.lane_en = 0

    async def write(self, addr, words):
        if isinstance(words, int):
            words = [words]
        await self.env.spi_xfer(drv.encode_write(addr, words))

    async def read(self, addr, n=1):
        rx = await self.env.spi_xfer(drv.encode_read(addr, n))
        return drv.decode_read(rx, n)

    async def read1(self, addr):
        return (await self.read(addr, 1))[0]

    async def setup_lane(self, lane, prog, **kw):
        for addr, words in drv.lane_setup_writes(lane, prog, **kw):
            await self.write(addr, words)

    async def exec(self, lane, instr):
        await self.write(drv.lane_reg(lane, drv.INSTR), instr)

    async def enable(self, mask, restart=True):
        self.lane_en |= mask
        r = (mask << 4) | (mask << 8) if restart else 0
        await self.write(drv.CTRL, self.lane_en | r)

    async def put(self, lane, words, timeout=60):
        if isinstance(words, int):
            words = [words]
        for w in words:
            for _ in range(timeout):
                if not (await self.read1(drv.FSTAT)) & (1 << (12 + lane)):
                    break
            else:
                raise TimeoutError(f"TX FIFO {lane} stayed full")
            await self.write(drv.TXF + lane, w)

    async def stream(self, lane, words, n_rx, timeout=400):
        """Push words to TX while draining RX, until n_rx words are received.
        Avoids the deadlock of a full RX FIFO stalling a lane while the host
        waits on a full TX FIFO."""
        words = list(words)
        rx = []
        for _ in range(timeout):
            if len(rx) >= n_rx and not words:
                return rx
            st = await self.read1(drv.FSTAT)
            if not st & (1 << lane):
                rx.append(await self.read1(drv.RXF + lane))
            elif words and not st & (1 << (12 + lane)):
                await self.write(drv.TXF + lane, words.pop(0))
        raise TimeoutError(f"lane {lane}: stream got {len(rx)}/{n_rx}, {len(words)} unsent")

    async def get(self, lane, timeout=60):
        for _ in range(timeout):
            if not (await self.read1(drv.FSTAT)) & (1 << lane):
                return await self.read1(drv.RXF + lane)
        raise TimeoutError(f"RX FIFO {lane} stayed empty")

    async def get_n(self, lane, n, timeout=60):
        out = []
        for _ in range(n):
            out.append(await self.get(lane, timeout))
        return out


def instr(text, side_set=""):
    """Assemble one instruction (optionally with a .side_set line)."""
    src = (side_set + "\n" if side_set else "") + text
    return assemble(src).words[0]
