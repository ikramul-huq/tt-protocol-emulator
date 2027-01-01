# SPDX-FileCopyrightText: © 2026 Ikramul Huq
# SPDX-License-Identifier: Apache-2.0
"""
Constrained-random lockstep verification.

Every iteration loads random programs and random configuration into all 64
instruction words and 4 lanes, then lets the chip run while the host keeps
poking it (FIFO pushes/pops, IRQ set/clear, forced instructions, restarts,
config changes) and the GPIO inputs toggle randomly.

A monitor runs bitweaver.model.Chip (the Python reference model) in lockstep:
it observes the same register-bus strobes and pin inputs as the RTL and
compares pads AND architectural state of every lane on every clock cycle.

RTL only (needs internal signals). Seed with RANDOM_SEED / ITERATIONS env vars.
"""

import os
import random

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly

from bwenv import GL, AsyncBitWeaver, Env, drv

from bitweaver.model import Chip

SEED = int(os.environ.get("RANDOM_SEED", "1"))
ITER = int(os.environ.get("ITERATIONS", "6"))
RUN_CYCLES = int(os.environ.get("RUN_CYCLES", "6000"))


def v(sig):
    try:
        return int(sig.value)
    except ValueError:
        raise ValueError(f"{sig._path} = {sig.value}")


class Lockstep:
    def __init__(self, env):
        self.env = env
        self.top = env.dut.user_project
        self.model = Chip()
        self.started = False
        self.cycles = 0
        self.errors = []
        self.stats = {"ops": [0] * 8}
        self._last_instr = [0] * 4

    def _sample(self):
        t = self.top
        wr = (v(t.wr_addr), v(t.wr_data)) if v(t.wr_en) else None
        rd = v(t.rd_addr) if v(t.rd_en) else None
        return v(self.env.dut.ui_in), v(self.env.dut.uio_in), wr, rd

    def _compare(self):
        m, t, dut = self.model, self.top, self.env.dut
        uo, uio, oe = m.outputs()
        exp = {"uo[5:0]": uo, "uio_out": uio, "uio_oe": oe,
               "host_irq": m.host_irq(), "irq": m.irq}
        got = {"uo[5:0]": v(dut.uo_out) & 0x3F, "uio_out": v(dut.uio_out),
               "uio_oe": v(dut.uio_oe), "host_irq": (v(dut.uo_out) >> 6) & 1,
               "irq": v(t.irq_flags)}
        for i, ln in enumerate(m.lanes):
            L = t.g_lane[i].g_real.u_lane
            for name, mv in (("pc", ln.pc), ("x", ln.x), ("y", ln.y), ("isr", ln.isr),
                             ("osr", ln.osr), ("isr_cnt", ln.isr_cnt),
                             ("osr_cnt", ln.osr_cnt), ("crc", ln.crc),
                             ("delay_cnt", ln.delay), ("exec_pend", int(ln.exec_pend)),
                             ("host_pend", int(ln.host_pend)),
                             ("irq_waiting", int(ln.irq_waiting))):
                exp[f"L{i}.{name}"] = mv
                got[f"L{i}.{name}"] = v(getattr(L, name))
            exp[f"L{i}.tx_level"] = m.tx[i].level
            got[f"L{i}.tx_level"] = v(t.g_lane[i].g_real.u_tx.level)
            exp[f"L{i}.rx_level"] = m.rx[i].level
            got[f"L{i}.rx_level"] = v(t.g_lane[i].g_real.u_rx.level)
            if m.rx[i].level:
                exp[f"L{i}.rx_head"] = m.rx[i].head()
                got[f"L{i}.rx_head"] = v(t.rx_rdata[i]) if False else v(t.g_lane[i].g_real.u_rx.rdata)
        bad = {k: (hex(exp[k]), hex(got[k])) for k in exp if exp[k] != got[k]}
        if bad:
            self.errors.append((self.cycles, bad))

    async def run(self):
        while True:
            await FallingEdge(self.env.dut.clk)
            await ReadOnly()
            # reset is asynchronous: once asserted the RTL is already cleared
            if self.started and not self.errors and not v(self.top.rst):
                self._compare()
                for L in range(self.model.nl):
                    lane = self.top.g_lane[L].g_real.u_lane
                    if v(lane.commit):
                        self.stats["ops"][v(lane.instr) >> 13] += 1
            ui, uio, wr, rd = self._sample()
            if v(self.top.rst):
                self.model = Chip()          # pin synchronisers are reset too
                self.model.s1 = self.model.s2 = 0
                self.started = False
            else:
                self.model.step(ui, uio, wr, rd)
                self.started = True
            self.cycles += 1


def rand_instr(rng):
    """Random instruction, biased so that lanes keep making progress."""
    op = rng.choices(range(8), weights=[14, 8, 14, 14, 10, 16, 8, 16])[0]
    w = (op << 13) | rng.getrandbits(13)
    if op == 1 and rng.random() < 0.7:
        # mostly wait on pins (they toggle), not on IRQs that nobody sets
        w &= ~(3 << 5)
        w |= rng.choice([0, 1, 3]) << 5
    if op == 4 and rng.random() < 0.6:
        w &= ~(1 << 5)          # non-blocking push/pull
    if op == 6 and rng.random() < 0.8:
        w &= ~(1 << 5)          # IRQ without WAIT
    return w


async def host_activity(bw, rng, cycles_ref, stop_at):
    lanes = [0, 1, 2, 3]
    while cycles_ref() < stop_at:
        k = rng.random()
        L = rng.choice(lanes)
        if k < 0.30:
            await bw.write(drv.TXF + L, rng.getrandbits(32))
        elif k < 0.50:
            await bw.read(drv.RXF + L, rng.randint(1, 3))
        elif k < 0.60:
            await bw.write(drv.IRQ, rng.getrandbits(8))
        elif k < 0.65:
            await bw.write(drv.IRQ_FORCE, rng.getrandbits(8))
        elif k < 0.75:
            await bw.exec(L, rand_instr(rng))
        elif k < 0.82:
            en = rng.getrandbits(4) | 1
            await bw.write(drv.CTRL, en | (rng.getrandbits(4) << 4) | (rng.getrandbits(4) << 8)
                           | ((rng.getrandbits(4) if rng.random() < 0.2 else 0) << 12))
        elif k < 0.90:
            await bw.write(drv.lane_reg(L, rng.choice([0, 1, 2, 3, 5, 7])), rng.getrandbits(32))
        elif k < 0.95:
            await bw.write(drv.IMEM + rng.randrange(64), rand_instr(rng))
        else:
            await bw.write(drv.HOSTIRQ_EN, rng.getrandbits(12))
        await ClockCycles(bw.env.dut.clk, rng.randint(0, 200))


async def toggle_inputs(env, rng, stop):
    while not stop():
        await ClockCycles(env.dut.clk, rng.randint(1, 60))
        env.gpio_in = rng.getrandbits(5)
        env.uio_ext = rng.getrandbits(8)


@cocotb.test(skip=GL)
async def test_random_lockstep(dut):
    env = Env(dut)
    await env.start()
    ls = Lockstep(env)
    cocotb.start_soon(ls.run())
    bw = AsyncBitWeaver(env)
    total_checked = 0
    for it in range(ITER):
        rng = random.Random(SEED * 1000 + it)
        await env.reset()
        # random image for the whole instruction memory + random config
        await bw.write(drv.IMEM, [rand_instr(rng) for _ in range(64)])
        for L in range(4):
            div = (rng.choice([1, 1, 1, 2, 3]) << 16) | (rng.getrandbits(8) << 8 if rng.random() < 0.4 else 0)
            exe = rng.getrandbits(23)
            side = rng.randint(0, 5)
            exe = (exe & ~(7 << 14)) | (side << 14)
            if side == 0:
                exe &= ~(1 << 17)
            shift = rng.getrandbits(16)
            if rng.random() < 0.5:
                shift &= ~3             # half the lanes without autopush/autopull
            await bw.write(drv.lane_reg(L, 0), [div, exe, shift, rng.getrandbits(24)])
            await bw.write(drv.lane_reg(L, drv.BASE), rng.randrange(64))
            await bw.write(drv.lane_reg(L, drv.CRCPOLY), rng.getrandbits(32))
            for _ in range(rng.randint(0, 4)):
                await bw.write(drv.TXF + L, rng.getrandbits(32))
        await bw.write(drv.HOSTIRQ_EN, rng.getrandbits(12))
        await bw.write(drv.PADCTL, rng.getrandbits(14) | (rng.getrandbits(8) << 16))
        done = [False]
        cocotb.start_soon(toggle_inputs(env, rng, lambda: done[0]))
        await bw.write(drv.CTRL, 0xF | 0xF0 | 0xF00)
        start = ls.cycles
        await host_activity(bw, rng, lambda: ls.cycles if not ls.errors else 1 << 60,
                            start + RUN_CYCLES)
        done[0] = True
        await ClockCycles(dut.clk, 70)
        assert not ls.errors, f"iteration {it}: first mismatch at cycle {ls.errors[0][0]}: {ls.errors[0][1]}"
        total_checked += ls.cycles - start
        dut._log.info(f"iteration {it}: OK ({ls.cycles - start} cycles in lockstep)")
    names = ["jmp", "wait", "in", "out", "push/pull", "mov", "irq", "set"]
    dut._log.info("committed instructions by type: " +
                  ", ".join(f"{n}={c}" for n, c in zip(names, ls.stats["ops"])))
    dut._log.info(f"total lockstep cycles: {ls.cycles}")
