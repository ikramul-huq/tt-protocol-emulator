# SPDX-FileCopyrightText: © 2026 Ikramul Huq
# SPDX-License-Identifier: Apache-2.0
"""
Directed system tests for BitWeaver. Everything goes through the package
pins only (SPI host port + GPIO), so these tests also run on the gate-level
netlist (make GATES=yes).
"""

import binascii

import cocotb
from cocotb.triggers import ClockCycles

from bwenv import AsyncBitWeaver, Env, drv, instr, load_prog
from models import I2cTarget, Loopback, SpiTarget, UartDriver, UartMonitor


async def setup(dut):
    env = Env(dut)
    await env.start()
    return env, AsyncBitWeaver(env)


async def wait_until(env, cond, max_cycles, step=16):
    for _ in range(max_cycles // step):
        if cond():
            return
        await ClockCycles(env.dut.clk, step)
    assert cond(), "timeout"


# --------------------------------------------------------------------------
@cocotb.test()
async def test_registers(dut):
    """ID, write-only IMEM, config registers, PADCTL, FIFO status after reset."""
    env, bw = await setup(dut)
    assert await bw.read1(drv.ID) == drv.CHIP_ID
    assert await bw.read1(drv.FSTAT) == 0x0F0F     # all FIFOs empty
    words = [(0x1234 * i + 7) & 0xFFFF for i in range(64)]
    await bw.write(drv.IMEM, words)                  # burst, auto-increment
    assert await bw.read(drv.IMEM, 4) == [0, 0, 0, 0]   # IMEM is write-only
    await bw.write(drv.lane_reg(2, drv.CLKDIV), 0x0003_8000)
    await bw.write(drv.lane_reg(2, drv.PINCTRL), 0x00AB_CDEF)
    await bw.write(drv.lane_reg(2, drv.CRCPOLY), 0xEDB8_8320)
    assert await bw.read1(drv.lane_reg(2, drv.CLKDIV)) == 0x0003_8000
    assert await bw.read1(drv.lane_reg(2, drv.PINCTRL)) == 0x00AB_CDEF
    assert await bw.read1(drv.lane_reg(2, drv.CRCPOLY)) == 0xEDB8_8320
    await bw.write(drv.PADCTL, 0x00FF_3FFF)
    assert await bw.read1(drv.PADCTL) == 0x00FF_3FFF
    assert env.uio_oe == 0xFF and (env.uo & 0x3F) == 0x3F   # inverted idle pads
    await bw.write(drv.PADCTL, 0)
    # TX FIFO: push 3 words into a 2-deep FIFO, the 3rd is dropped
    await bw.write(drv.TXF + 1, [1, 2, 3])           # FIFO port: no increment
    assert (await bw.read1(drv.FSTAT)) >> 12 & 0xF == 0b0010


@cocotb.test()
async def test_forced_exec_and_pins(dut):
    """Host-forced SET/MOV instructions drive pins and registers."""
    env, bw = await setup(dut)
    await bw.write(drv.lane_reg(0, drv.PINCTRL),
                   drv.pinctrl_value(out_base=0, out_count=8, set_base=8, set_count=5))
    await bw.exec(0, instr("set pins, 21"))          # GPIO 8..12 = 10101
    await ClockCycles(dut.clk, 4)
    assert env.uo & 0x1F == 21
    await bw.exec(0, instr("set x, 0x1f"))
    await bw.exec(0, instr("mov pins, !x"))          # ~0x1f -> low byte 0xe0
    await ClockCycles(dut.clk, 4)
    assert env.uio_out == 0xE0
    await bw.exec(0, instr("mov osr, ::x"))          # 0xf8000000
    await bw.exec(0, instr("out null, 24"))
    await bw.exec(0, instr("out pins, 8"))           # shift right: 0xf8
    await ClockCycles(dut.clk, 4)
    assert env.uio_out == 0xF8
    await bw.exec(0, instr("set y, 0x15"))
    await bw.exec(0, instr("mov pins, y"))
    await bw.exec(0, instr("set pindirs, 0"))
    await bw.exec(0, instr("mov osr, !null"))
    await bw.exec(0, instr("out pindirs, 8"))
    await ClockCycles(dut.clk, 4)
    assert env.uio_out == 0x15 and env.uio_oe == 0xFF


@cocotb.test()
async def test_uart_tx(dut):
    env, bw = await setup(dut)
    div = 2
    mon = UartMonitor(pin=8, bit_cycles=8 * div)
    env.models.append(mon)
    prog = load_prog("uart_tx")
    await bw.setup_lane(0, prog, clkdiv=div,
                        pins=drv.pinctrl_value(out_base=8, out_count=1, side_base=8))
    await bw.enable(1)
    msg = b"Hi BitWeaver!\n"
    await bw.put(0, list(msg))
    await wait_until(env, lambda: len(mon.bytes) >= len(msg), 40000)
    assert bytes(mon.bytes) == msg and mon.framing_errors == 0


@cocotb.test()
async def test_uart_loopback(dut):
    """Lane 0 transmits, lane 1 receives through an external wire, fractional divider."""
    env, bw = await setup(dut)
    div = 2.5
    env.models.append(Loopback(out_pin=8, in_bit=0))
    await bw.setup_lane(0, load_prog("uart_tx"), base=0, clkdiv=div,
                        pins=drv.pinctrl_value(out_base=8, out_count=1, side_base=8))
    await bw.setup_lane(1, load_prog("uart_rx"), base=8, clkdiv=div,
                        pins=drv.pinctrl_value(in_base=8), jmp_pin=8)
    await bw.exec(0, instr("mov pins, !null"))        # idle-high TX before start
    await bw.enable(0b11)
    data = bytes(range(0x41, 0x49)) + b"\x00\xff\x55"
    rx = []
    for chunk in [data[i:i + 2] for i in range(0, len(data), 2)]:   # RX FIFO is 2 deep
        await bw.put(0, list(chunk))
        rx += [w >> 24 for w in await bw.get_n(1, len(chunk))]
    assert bytes(rx) == data


@cocotb.test()
async def test_uart_rx_framing_error(dut):
    """A missing stop bit raises IRQ 4+lane and the host IRQ pin."""
    env, bw = await setup(dut)
    drvr = UartDriver(gpio_bit=2, bit_cycles=16)
    env.models.append(drvr)
    await bw.setup_lane(2, load_prog("uart_rx"), base=20, clkdiv=2,
                        pins=drv.pinctrl_value(in_base=10), jmp_pin=10)
    await bw.write(drv.HOSTIRQ_EN, 0xFF)
    await bw.enable(1 << 2)
    drvr.send(b"\xa5")
    drvr.send(b"\x3c", stop_bit=0)
    drvr.send(b"\x7e")
    await wait_until(env, lambda: not drvr.busy, 5000)
    await ClockCycles(dut.clk, 50)
    got = [w >> 24 for w in await bw.get_n(2, 2)]
    assert got == [0xA5, 0x7E]
    irq = await bw.read1(drv.IRQ)
    assert irq == 1 << ((4 & 4) | ((4 + 2) & 3)), hex(irq)   # irq 4 rel on lane 2 -> 6
    assert (env.uo >> 6) & 1 == 1
    await bw.write(drv.IRQ, irq)                            # W1C
    assert await bw.read1(drv.IRQ) == 0 and (env.uo >> 6) & 1 == 0


async def spi_setup(bw, lane, base, div):
    await bw.setup_lane(lane, load_prog("spi_mode0"), base=base, clkdiv=div,
                        shift=drv.shiftctrl_value(autopush=True, autopull=True,
                                                  in_right=False, out_right=False,
                                                  push_thresh=8, pull_thresh=8),
                        pins=drv.pinctrl_value(out_base=10, out_count=1, in_base=9,
                                               side_base=9, set_base=11, set_count=1))
    await bw.exec(lane, instr("set pins, 1 side 0", ".side_set 1"))      # CS high
    await bw.enable(1 << lane)


@cocotb.test()
async def test_spi_controller(dut):
    env, bw = await setup(dut)
    reply = bytes([0x9F, 0x01, 0x80, 0x7E, 0xC3])
    tgt = SpiTarget(sck=9, mosi=10, cs=11, miso_bit=1, reply=reply)
    env.models.append(tgt)
    await spi_setup(bw, 0, 0, 2)
    tx = bytes([0x9F, 0x00, 0xAA, 0x55, 0xFF])
    await bw.exec(0, instr("set pins, 0 side 0", ".side_set 1"))         # CS low
    got = []
    for b in tx:
        await bw.put(0, b << 24)
        got.append((await bw.get(0)) & 0xFF)
    await bw.exec(0, instr("set pins, 1 side 0", ".side_set 1"))         # CS high
    await ClockCycles(dut.clk, 10)
    assert bytes(tgt.received) == tx
    assert bytes(got) == reply
    assert tgt.frames == [tx]


async def i2c_setup(bw, env, lane, base, sda, div):
    prog = load_prog("i2c")
    await bw.setup_lane(lane, prog, base=base, clkdiv=div,
                        shift=drv.shiftctrl_value(autopush=True, autopull=True,
                                                  in_right=False, out_right=False,
                                                  push_thresh=8, pull_thresh=16),
                        pins=drv.pinctrl_value(out_base=sda, out_count=1, set_base=sda,
                                               set_count=2, side_base=sda + 1, in_base=sda),
                        jmp_pin=sda)
    # release both lines first, then make the pads open-drain
    await bw.exec(lane, instr("set pindirs, 3", ".side_set 1 opt pindirs"))
    await bw.write(drv.PADCTL, drv.i2c_padctl(sda))
    # start at entry_point
    await bw.exec(lane, instr(f"jmp {prog.labels['entry_point']}"))
    await bw.enable(1 << lane, restart=False)
    return prog


async def i2c_xfer(bw, lane, addr, write=b"", read=0):
    words = drv.i2c_transaction(addr, write, read)
    n = drv.i2c_rx_count(addr, write, read)
    rx = [w & 0xFF for w in await bw.stream(lane, words, n)]
    return bytes(rx[-read:]) if read else b""


@cocotb.test()
async def test_i2c_controller(dut):
    env, bw = await setup(dut)
    tgt = I2cTarget(sda_pin=0, scl_pin=1, addr=0x50, stretch=12)
    env.models.append(tgt)
    await i2c_setup(bw, env, 0, 0, sda=0, div=2)
    await i2c_xfer(bw, 0, 0x50, write=bytes([0x10, 0xAB, 0xCD, 0xEF]))
    assert tgt.mem[0x10:0x13] == bytes([0xAB, 0xCD, 0xEF])
    tgt.mem[0x20:0x24] = bytes([0x11, 0x22, 0x33, 0x44])
    got = await i2c_xfer(bw, 0, 0x50, write=bytes([0x20]), read=4)
    assert got == bytes([0x11, 0x22, 0x33, 0x44]), got.hex()
    await ClockCycles(dut.clk, 300)
    assert tgt.log[-1] == "P" and tgt.state == "idle"
    # unexpected NAK (no device at 0x23): lane raises IRQ 0 (rel) and halts
    await bw.put(0, drv.i2c_start() + drv.i2c_write_byte(0x23 << 1))
    await ClockCycles(dut.clk, 1500)
    assert (await bw.read1(drv.IRQ)) & 1


@cocotb.test()
async def test_crc_unit(dut):
    """Bit-serial CRC: CRC-32 (Ethernet), CRC-16/USB, CRC-5/USB."""
    env, bw = await setup(dut)
    prog = load_prog("crc_stream")
    shift = drv.shiftctrl_value(autopull=True, out_right=True, pull_thresh=8, crc_mode=1)
    data = b"123456789"

    async def run(poly, seed_all_ones, final_invert, nbits):
        await bw.setup_lane(0, prog, shift=shift, crc_poly=poly)
        # seed must fit the CRC width (bits above it would shift into the result)
        await bw.exec(0, instr("mov osr, !null" if seed_all_ones else "mov osr, null"))
        await bw.exec(0, instr(f"out x, {nbits}"))
        await bw.exec(0, instr("mov crc, x"))
        await bw.enable(1)
        await bw.put(0, list(data))
        await ClockCycles(dut.clk, 8 * 10)
        await bw.write(drv.CTRL, 0)                     # stop the lane
        await bw.exec(0, instr("mov isr, !crc" if final_invert else "mov isr, crc"))  # masked below
        await bw.exec(0, instr("push"))
        v = await bw.get(0)
        bw.lane_en = 0
        return v & ((1 << nbits) - 1)

    assert await run(0xEDB88320, True, True, 32) == binascii.crc32(data)   # 0xCBF43926
    assert await run(0xA001, True, True, 16) == 0xB4C8                     # CRC-16/USB
    # CRC-5/USB polynomial over the same bytes, against a bit-serial reference
    v = await run(0x14, True, True, 5)
    ref = 0x1F
    for byte in data:
        for i in range(8):
            b = (byte >> i) & 1
            ref = (ref >> 1) ^ (0x14 if (ref ^ b) & 1 else 0)
    assert v == (ref ^ 0x1F)


@cocotb.test()
async def test_edge_timer(dut):
    """TIMER timestamps measure pulse widths exactly (auto-baud building block)."""
    env, bw = await setup(dut)
    await bw.setup_lane(2, load_prog("edge_timer"), base=0,
                        shift=drv.shiftctrl_value(autopush=True),
                        pins=drv.pinctrl_value(in_base=12))
    await bw.enable(1 << 2)
    widths = [37, 101, 64, 13]
    highs = []
    for w in widths:                   # RX FIFO is 2 deep: read 2 stamps per pulse
        env.gpio_in |= 1 << 4
        await ClockCycles(dut.clk, w)
        env.gpio_in &= ~(1 << 4)
        await ClockCycles(dut.clk, 20)
        t_rise, t_fall = await bw.get_n(2, 2)
        highs.append(t_fall - t_rise)
    assert highs == widths, highs


@cocotb.test()
async def test_concurrent_protocols(dut):
    """UART TX, SPI controller and I2C controller running at the same time."""
    env, bw = await setup(dut)
    mon = UartMonitor(pin=13, bit_cycles=24)
    spi = SpiTarget(sck=9, mosi=10, cs=11, miso_bit=1, reply=b"\x5a\xa5\x0f")
    i2c = I2cTarget(sda_pin=4, scl_pin=5, addr=0x3C)
    env.models += [mon, spi, i2c]
    i2c.mem[0:3] = b"\xde\xad\x01"
    await bw.setup_lane(1, load_prog("uart_tx"), base=8, clkdiv=3,
                        pins=drv.pinctrl_value(out_base=13, out_count=1, side_base=13))
    await bw.enable(1 << 1)
    await spi_setup(bw, 2, 0, 3)
    await i2c_setup(bw, env, 0, 0, sda=4, div=2)
    msg = b"OK"
    await bw.put(1, list(msg))
    await bw.exec(2, instr("set pins, 0 side 0", ".side_set 1"))
    await bw.put(2, [0x01 << 24, 0x02 << 24, 0x03 << 24])
    spi_rx = [w & 0xFF for w in await bw.get_n(2, 3)]
    i2c_rx = [w & 0xFF for w in await bw.stream(0, drv.i2c_transaction(0x3C, write=b"\x00", read=3),
                                                 drv.i2c_rx_count(0x3C, b"\x00", 3))]
    await wait_until(env, lambda: len(mon.bytes) >= 2, 20000)
    assert bytes(mon.bytes) == msg
    assert bytes(spi.received) == b"\x01\x02\x03" and bytes(spi_rx) == b"\x5a\xa5\x0f"
    assert bytes(i2c_rx[-3:]) == b"\xde\xad\x01"


@cocotb.test()
async def test_irq_handshake(dut):
    """Lane 0 waits on IRQ 1, lane 1 sets it; host sees lane 0 progress."""
    env, bw = await setup(dut)
    from bitweaver.asm import assemble
    p0 = assemble("""
        wait 1 irq 1
        set pins, 1
        irq wait 2
        set pins, 0
    loop:
        jmp loop
    """)
    p1 = assemble("""
        irq set 1
    stop:
        jmp stop
    """)
    await bw.setup_lane(0, p0, base=0, pins=drv.pinctrl_value(set_base=8, set_count=1))
    await bw.setup_lane(1, p1, base=10)
    await bw.enable(1)
    await ClockCycles(dut.clk, 20)
    assert env.uo & 1 == 0                       # still waiting
    await bw.enable(2)
    await ClockCycles(dut.clk, 20)
    assert env.uo & 1 == 1                       # released; now waiting on irq 2
    assert (await bw.read1(drv.IRQ)) == 0b100    # irq 1 consumed, irq 2 set
    await bw.write(drv.IRQ, 0b100)               # host acknowledges
    await ClockCycles(dut.clk, 20)
    assert env.uo & 1 == 0


@cocotb.test()
async def test_clock_divider_fractional(dut):
    """A 1-instruction square wave: period follows the fractional divider."""
    env, bw = await setup(dut)
    from bitweaver.asm import assemble
    p = assemble(".side_set 1\n nop side 1\n nop side 0")
    await bw.setup_lane(2, p, base=0, clkdiv=2.25,
                        pins=drv.pinctrl_value(side_base=8))
    await bw.enable(1 << 2)
    await ClockCycles(dut.clk, 30)
    edges, prev = 0, env.uo & 1
    for _ in range(900):
        await ClockCycles(dut.clk, 1)
        v = env.uo & 1
        if v and not prev:
            edges += 1
        prev = v
    # period = 2 * 2.25 = 4.5 clocks -> 200 rising edges in 900 clocks
    assert abs(edges - 200) <= 1, edges
