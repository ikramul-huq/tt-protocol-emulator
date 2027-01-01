"""
Cycle-accurate Python reference model of the BitWeaver chip.

Used two ways:
  1. As the golden model for constrained-random lockstep verification of the
     RTL (test/test_random.py compares every clock cycle).
  2. As a software emulator: run protocol programs and look at pin traces
     before touching silicon.

The model mirrors the register-transfer behaviour of src/*.v. It was written
from docs/architecture.md, not by translating the Verilog line by line, so a
mismatch points at a bug in either the spec, the RTL or the model.
"""

M32 = 0xFFFF_FFFF


def _rotl16(v, s):
    v &= 0xFFFF
    s &= 15
    return ((v << s) | (v >> (16 - s))) & 0xFFFF


def _rotr16(v, s):
    v &= 0xFFFF
    s &= 15
    return ((v >> s) | (v << (16 - s))) & 0xFFFF


def _lowmask(n):
    return (1 << n) - 1


def _bitrev32(v):
    return int(f"{v & M32:032b}"[::-1], 2)


class Fifo:
    DEPTH = 2

    def __init__(self):
        self.q = []

    @property
    def level(self):
        return len(self.q)

    @property
    def empty(self):
        return not self.q

    @property
    def full(self):
        return len(self.q) >= self.DEPTH

    def head(self):
        return self.q[0] if self.q else 0


class Lane:
    def __init__(self, lane_id):
        self.id = lane_id
        # configuration (reset values)
        self.clkdiv = 0x0001_0000
        self.execctrl = 31 << 5
        self.shiftctrl = 0x0C
        self.pinctrl = 0
        self.crcpoly = 0
        self.base = 0
        self.reset_state()
        self.x = self.y = self.crc = 0
        self.div_cnt = 0
        self.frac_acc = 0
        self.host_pend = False
        self.host_instr = 0

    def reset_state(self):
        self.pc = 0
        self.isr = self.osr = 0
        self.isr_cnt = 0
        self.osr_cnt = 32
        self.delay = 0
        self.exec_pend = False
        self.exec_instr = 0
        self.irq_waiting = False

    # --- config field accessors ---------------------------------------
    def f(self, reg, lo, width):
        return (reg >> lo) & _lowmask(width)


class Chip:
    """Whole-chip model. Call step() once per system clock."""

    ID = 0x5045_4D31

    NLANES = 3   # lanes built in silicon (register map has room for 4)

    def __init__(self, nlanes=None):
        self.nl = nlanes or self.NLANES
        self.lanes = [Lane(i) for i in range(self.nl)]
        self.tx = [Fifo() for _ in range(4)]
        self.rx = [Fifo() for _ in range(4)]
        self.imem = [0] * 64
        self.lane_en = 0
        self.irq = 0
        self.hostirq_en = 0
        self.timer = 0
        self.pin_out = 0
        self.pin_oe = 0
        self.out_inv = 0
        self.oe_inv = 0
        self.s1 = 0
        self.s2 = 0
        self.cycles = 0

    # ------------------------------------------------------------------
    # host register access (applied at a clock edge, like the RTL bus)
    # ------------------------------------------------------------------
    def read_reg(self, addr):
        """Value the RTL read mux returns for addr (no side effects)."""
        if addr & 0x40:
            return 0                      # IMEM is write-only
        if (addr & 0x60) == 0x20:
            if (addr >> 3) & 3 >= self.nl:
                return 0                  # absent lane
            ln = self.lanes[(addr >> 3) & 3]
            k = addr & 7
            return [ln.clkdiv, ln.execctrl, ln.shiftctrl, ln.pinctrl,
                    self._cur_instr(ln), ln.base, ln.pc, ln.crcpoly][k]
        a = addr & 0x1F
        if a == 0x00:
            return self.lane_en
        if a == 0x01:
            v = 0
            for i in range(4):
                v |= int(self.rx[i].empty) << i
                v |= int(self.rx[i].full) << (4 + i)
                v |= int(self.tx[i].empty) << (8 + i)
                v |= int(self.tx[i].full) << (12 + i)
            return v
        if a == 0x02:
            return self.irq
        if a == 0x04:
            return self.hostirq_en
        if a == 0x05:
            return self.ID
        if a == 0x06:
            return self.timer
        if a == 0x07:
            return self.s2  # stall bits not modelled here
        if 0x0C <= a <= 0x0F:
            return self.rx[a - 0x0C].head()
        if a == 0x10:
            return (self.oe_inv << 16) | self.out_inv
        return 0

    def _cur_instr(self, ln):
        if ln.host_pend:
            return ln.host_instr
        if ln.exec_pend:
            return ln.exec_instr
        # banked window: lane i sees bank i, then bank (i+1) mod NLANES
        off = (ln.base + ln.pc) & 31
        return self.imem[16 * ((ln.id + (off >> 4)) % self.nl) + (off & 15)]

    # ------------------------------------------------------------------
    def step(self, ui_in=0, uio_in=0, wr=None, rd=None):
        """Advance one clock.

        wr: (addr, data) if the host bus writes this cycle
        rd: addr if the host bus captures a read this cycle (pops RX FIFOs)
        Returns (uo_out[5:0] pins, uio_out, uio_oe) after the edge.
        """
        pins_in = self.s2
        restart = divrst = fifoclr = 0
        if wr is not None and wr[0] == 0x00:
            restart = (wr[1] >> 4) & 15
            divrst = (wr[1] >> 8) & 15
            fifoclr = (wr[1] >> 12) & 15

        irq_set = 0
        irq_clr = 0
        pin_we = []
        tx_pops = [False] * 4
        rx_push = [None] * 4
        updates = []

        for i, ln in enumerate(self.lanes):
            en = bool((self.lane_en >> i) & 1)
            r = self._lane_eval(ln, en, pins_in)
            irq_set |= r["irq_set"]
            irq_clr |= r["irq_clr"]
            pin_we.append(r["pins"])
            tx_pops[i] = r["tx_pop"]
            rx_push[i] = r["rx_push"]
            updates.append(r)

        # host bus effects on flags
        if wr is not None:
            a, d = wr
            if a == 0x02:
                irq_clr |= d & 0xFF
            if a == 0x03:
                irq_set |= d & 0xFF

        # ---- sequential update -------------------------------------
        for i, ln in enumerate(self.lanes):
            self._lane_commit(ln, updates[i], restart >> i & 1, divrst >> i & 1,
                              bool((self.lane_en >> i) & 1))

        for (we, val, dwe, dval) in pin_we:
            self.pin_out = (self.pin_out & ~we) | (val & we)
            self.pin_oe = (self.pin_oe & ~dwe) | (dval & dwe)

        self.irq = ((self.irq & ~irq_clr) | irq_set) & 0xFF
        self.timer = (self.timer + 1) & M32

        # FIFOs (lane side); full/empty flags are sampled before the edge
        tx_full_before = [f.full for f in self.tx]
        for i in range(4):
            if tx_pops[i] and not self.tx[i].empty:
                self.tx[i].q.pop(0)
        rx_full_before = [f.full for f in self.rx]
        rx_empty_before = [f.empty for f in self.rx]
        for i in range(4):
            if rx_push[i] is not None and not rx_full_before[i]:
                self.rx[i].q.append(rx_push[i])

        # host side
        if rd is not None and 0x0C <= rd <= 0x0F:
            i = rd - 0x0C
            if not rx_empty_before[i]:
                self.rx[i].q.pop(0)
        if wr is not None:
            self._host_write(*wr, tx_full_before=tx_full_before)
        for i in range(4):
            if (fifoclr >> i) & 1:
                self.tx[i].q.clear()
                self.rx[i].q.clear()

        self.s2 = self.s1
        self.s1 = ((ui_in & 0x1F) << 8) | (uio_in & 0xFF)
        self.cycles += 1
        return self.outputs()

    def host_irq(self):
        rxne = sum((0 if self.rx[i].empty else 1) << i for i in range(4))
        return int(bool((self.irq & self.hostirq_en & 0xFF) |
                        (rxne & (self.hostirq_en >> 8) & 0xF)))

    def outputs(self):
        """(uo_out[5:0], uio_out, uio_oe) as seen on the pads."""
        po = self.pin_out ^ self.out_inv
        return ((po >> 8) & 0x3F, po & 0xFF, (self.pin_oe ^ self.oe_inv) & 0xFF)

    def _host_write(self, a, d, tx_full_before=None):
        d &= M32
        if a & 0x40:
            if ((a >> 4) & 3) < self.nl:  # banks >= NLANES are not built
                self.imem[a & 63] = d & 0xFFFF
        elif (a & 0x60) == 0x20:
            if (a >> 3) & 3 >= self.nl:
                return
            ln = self.lanes[(a >> 3) & 3]
            k = a & 7
            if k == 0:
                ln.clkdiv = d & 0xFFFF_FF00
            elif k == 1:
                ln.execctrl = d & 0x7F_FFFF
            elif k == 2:
                ln.shiftctrl = d & 0xFFFF
            elif k == 3:
                ln.pinctrl = d & 0xFF_FFFF
            elif k == 4:
                ln.host_pend = True
                ln.host_instr = d & 0xFFFF
            elif k == 5:
                ln.base = d & 31
            elif k == 7:
                ln.crcpoly = d
        elif a == 0x00:
            self.lane_en = d & 15
        elif a == 0x04:
            self.hostirq_en = d & 0xFFF
        elif a == 0x10:
            self.out_inv = d & 0x3FFF
            self.oe_inv = (d >> 16) & 0xFF
        elif 0x08 <= a <= 0x0B and a - 8 < self.nl:
            f = self.tx[a - 8]
            full = tx_full_before[a - 8] if tx_full_before else f.full
            if not full:
                f.q.append(d)

    # ------------------------------------------------------------------
    # lane combinational evaluation
    # ------------------------------------------------------------------
    def _lane_eval(self, ln, en, pins_in):
        i = ln.id
        tx = self.tx[i]
        rx = self.rx[i]
        tick = en and ln.div_cnt == 0
        ex = ln.execctrl
        sh = ln.shiftctrl
        pc_ = ln.pinctrl
        wrap_bottom = ex & 31
        wrap_top = (ex >> 5) & 31
        jmp_pin = (ex >> 10) & 15
        side_count = (ex >> 14) & 7
        side_en = (ex >> 17) & 1
        side_pindir = (ex >> 18) & 1
        status_sel = (ex >> 19) & 1
        status_n = (ex >> 20) & 7
        autopush = sh & 1
        autopull = (sh >> 1) & 1
        in_right = (sh >> 2) & 1
        out_right = (sh >> 3) & 1
        push_th = ((sh >> 4) & 31) or 32
        pull_th = ((sh >> 9) & 31) or 32
        crc_mode = (sh >> 14) & 3
        out_base = pc_ & 15
        out_count = (pc_ >> 4) & 31
        set_base = (pc_ >> 9) & 15
        set_count = (pc_ >> 13) & 7
        side_base = (pc_ >> 16) & 15
        in_base = (pc_ >> 20) & 15

        from_imem = not ln.host_pend and not ln.exec_pend
        instr = self._cur_instr(ln)
        if ln.host_pend:
            active = tick if en else True
        else:
            active = tick and ln.delay == 0

        op = instr >> 13
        dsfld = (instr >> 8) & 31
        f_hi = (instr >> 5) & 7
        f_lo = instr & 31
        n = f_lo or 32

        side_vbits = 0 if side_count == 0 else side_count - side_en
        delay_val = dsfld & (0x1F >> side_count)
        side_raw = dsfld >> (5 - side_count) if side_count <= 5 else 0
        side_do = side_count != 0 and (not side_en or ((side_raw >> side_vbits) & 1))
        side_bits = side_raw & _lowmask(side_vbits)

        pins_rot = _rotr16(pins_in, in_base)
        pins32 = (pins_rot << 16) | pins_rot
        jpv = (pins_in >> jmp_pin) & 1
        if f_lo & 0x10:
            irq_num = (f_lo & 4) | (((f_lo & 3) + i) & 3)
        else:
            irq_num = f_lo & 7
        lvl = rx.level if status_sel else tx.level
        status_val = M32 if lvl < status_n else 0

        r = dict(stall=False, jump=None, x=ln.x, y=ln.y, isr=ln.isr, osr=ln.osr,
                 crc=ln.crc, isr_cnt=ln.isr_cnt, osr_cnt=ln.osr_cnt,
                 exec_pend=ln.exec_pend, exec_instr=ln.exec_instr,
                 irq_waiting=ln.irq_waiting, irq_set=0, irq_clr=0,
                 tx_pop=False, rx_push=None, ipins=(0, 0, 0, 0),
                 active=active, from_imem=from_imem, delay_val=delay_val)
        if not ln.host_pend and ln.exec_pend:
            r["exec_pend"] = False
        crc_feed = None

        def satadd(a, b):
            return min(a + b, 32)

        if op == 0:  # JMP
            c = f_hi
            if c == 0:
                cond = True
            elif c == 1:
                cond = ln.x == 0
            elif c == 2:
                cond = ln.x != 0
                r["x"] = (ln.x - 1) & M32
            elif c == 3:
                cond = ln.y == 0
            elif c == 4:
                cond = ln.y != 0
                r["y"] = (ln.y - 1) & M32
            elif c == 5:
                cond = ln.x != ln.y
            elif c == 6:
                cond = bool(jpv)
            else:
                cond = ln.osr_cnt < pull_th
            if cond:
                r["jump"] = f_lo
        elif op == 1:  # WAIT
            s = f_hi & 3
            if s == 0:
                v = (pins_in >> (f_lo & 15)) & 1
            elif s == 1:
                v = (pins_rot >> (f_lo & 15)) & 1
            elif s == 2:
                v = (self.irq >> irq_num) & 1
            else:
                v = jpv
            if v != (f_hi >> 2):
                r["stall"] = True
            elif s == 2 and (f_hi >> 2):
                r["irq_clr"] = 1 << irq_num
        elif op == 2:  # IN
            src = [pins32, ln.x, ln.y, 0, ln.crc, self.timer, ln.isr, ln.osr][f_hi]
            d = src & _lowmask(n)
            if in_right:
                nisr = ((ln.isr >> n) | (d << (32 - n))) & M32
            else:
                nisr = ((ln.isr << n) | d) & M32
            r["isr"] = nisr
            r["isr_cnt"] = satadd(ln.isr_cnt, n)
            if crc_mode == 2 and n == 1:
                crc_feed = d & 1
            if autopush and r["isr_cnt"] >= push_th:
                if rx.full:
                    r["stall"] = True
                    crc_feed = None
                else:
                    r["rx_push"] = nisr
                    r["isr"] = 0
                    r["isr_cnt"] = 0
        elif op == 3:  # OUT
            sosr, scnt = ln.osr, ln.osr_cnt
            if autopull and ln.osr_cnt >= pull_th:
                if tx.empty:
                    r["stall"] = True
                else:
                    r["tx_pop"] = True
                    sosr, scnt = tx.head(), 0
            if out_right:
                d = sosr & _lowmask(n)
                r["osr"] = (sosr >> n) & M32 if n < 32 else 0
            else:
                d = sosr >> (32 - n)
                r["osr"] = (sosr << n) & M32 if n < 32 else 0
            r["osr_cnt"] = satadd(scnt, n)
            if crc_mode == 1 and n == 1:
                crc_feed = d & 1
            dst = f_hi
            if dst == 0:
                r["ipins"] = (_rotl16(_lowmask(min(out_count, 16)), out_base),
                              _rotl16(d & 0xFFFF, out_base), 0, 0)
            elif dst == 1:
                r["x"] = d
            elif dst == 2:
                r["y"] = d
            elif dst == 4:
                r["ipins"] = (0, 0, _rotl16(_lowmask(min(out_count, 16)), out_base),
                              _rotl16(d & 0xFFFF, out_base))
            elif dst == 5:
                r["jump"] = d & 31
            elif dst == 6:
                r["isr"] = d
                r["isr_cnt"] = n
            elif dst == 7:
                r["exec_pend"] = True
                r["exec_instr"] = d & 0xFFFF
            if r["stall"]:
                r["tx_pop"] = False
                crc_feed = None
        elif op == 4:  # PUSH / PULL
            if not (f_hi & 4):
                if (f_hi & 2) and ln.isr_cnt < push_th:
                    pass
                elif rx.full:
                    if f_hi & 1:
                        r["stall"] = True
                    else:
                        r["isr"], r["isr_cnt"] = 0, 0
                else:
                    r["rx_push"] = ln.isr
                    r["isr"], r["isr_cnt"] = 0, 0
            else:
                if (f_hi & 2) and ln.osr_cnt < pull_th:
                    pass
                elif tx.empty:
                    if f_hi & 1:
                        r["stall"] = True
                    else:
                        r["osr"], r["osr_cnt"] = ln.x, 0
                else:
                    r["tx_pop"] = True
                    r["osr"], r["osr_cnt"] = tx.head(), 0
        elif op == 5:  # MOV
            src = [pins32, ln.x, ln.y, 0, ln.crc, status_val, ln.isr, ln.osr][f_lo & 7]
            o = (f_lo >> 3) & 3
            v = (~src & M32) if o == 1 else _bitrev32(src) if o == 2 else src
            dst = f_hi
            if dst == 0:
                r["ipins"] = (_rotl16(_lowmask(min(out_count, 16)), out_base),
                              _rotl16(v & 0xFFFF, out_base), 0, 0)
            elif dst == 1:
                r["x"] = v
            elif dst == 2:
                r["y"] = v
            elif dst == 3:
                r["crc"] = v
            elif dst == 4:
                r["exec_pend"] = True
                r["exec_instr"] = v & 0xFFFF
            elif dst == 5:
                r["jump"] = v & 31
            elif dst == 6:
                r["isr"], r["isr_cnt"] = v, 0
            else:
                r["osr"], r["osr_cnt"] = v, 0
        elif op == 6:  # IRQ
            if f_hi & 2:
                r["irq_clr"] = 1 << irq_num
            elif not ln.irq_waiting:
                r["irq_set"] = 1 << irq_num
                if f_hi & 1:
                    r["irq_waiting"] = True
                    r["stall"] = True
            else:
                if (self.irq >> irq_num) & 1:
                    r["stall"] = True
                else:
                    r["irq_waiting"] = False
        else:  # SET
            dst = f_hi
            m = _rotl16(_lowmask(min(set_count, 16)), set_base)
            v = _rotl16(f_lo, set_base)
            if dst == 0:
                r["ipins"] = (m, v, 0, 0)
            elif dst == 1:
                r["x"] = f_lo
            elif dst == 2:
                r["y"] = f_lo
            elif dst == 4:
                r["ipins"] = (0, 0, m, v)

        if crc_feed is not None:
            c = ln.crc
            r["crc"] = (c >> 1) ^ (ln.crcpoly if ((c ^ crc_feed) & 1) else 0)

        if r["stall"]:
            r["exec_pend"] = ln.exec_pend
            r["exec_instr"] = ln.exec_instr

        commit = active and not r["stall"]
        # gate strobes
        if not commit:
            r["tx_pop"] = False
            r["rx_push"] = None
        if not active:
            r["irq_set"] = 0
            r["irq_clr"] = 0
        # pins: side-set has priority
        swe = _rotl16(_lowmask(side_vbits), side_base) if (active and side_do) else 0
        sv = _rotl16(side_bits, side_base)
        iwe, ival, idwe, idval = r["ipins"] if commit else (0, 0, 0, 0)
        if not commit:
            ival = idval = 0
        else:
            ival, idval = r["ipins"][1], r["ipins"][3]
        spwe = 0 if side_pindir else swe
        sdwe = swe if side_pindir else 0
        pwe = iwe | spwe
        pval = (spwe & sv) | (~spwe & ival)
        dwe = idwe | sdwe
        dval = (sdwe & sv) | (~sdwe & idval)
        r["pins"] = (pwe & 0xFFFF, pval & 0xFFFF, dwe & 0xFFFF, dval & 0xFFFF)
        r["commit"] = commit
        r["tick"] = tick
        r["wrap"] = (wrap_bottom, wrap_top)
        return r

    def _lane_commit(self, ln, r, restart, divrst, en):
        tick = r["tick"]
        # clock divider
        if divrst:
            ln.div_cnt = 0
            ln.frac_acc = 0
        elif en:
            if ln.div_cnt == 0:
                s = ln.frac_acc + ((ln.clkdiv >> 8) & 0xFF)
                ln.frac_acc = s & 0xFF
                ln.div_cnt = (((ln.clkdiv >> 16) & 0xFFFF) - 1 + (s >> 8)) & 0xFFFF
            else:
                ln.div_cnt -= 1
        host_pend_before = ln.host_pend
        if tick and ln.delay != 0 and not ln.host_pend:
            ln.delay -= 1
        wrap_bottom, wrap_top = r["wrap"]
        if restart:
            ln.pc = wrap_bottom
            ln.isr = ln.osr = 0
            ln.isr_cnt = 0
            ln.osr_cnt = 32
            ln.delay = 0
            ln.exec_pend = False
            ln.irq_waiting = False
        else:
            if r["active"]:
                ln.irq_waiting = r["irq_waiting"]
            if r["commit"]:
                ln.x, ln.y = r["x"] & M32, r["y"] & M32
                ln.isr, ln.osr, ln.crc = r["isr"] & M32, r["osr"] & M32, r["crc"] & M32
                ln.isr_cnt, ln.osr_cnt = r["isr_cnt"], r["osr_cnt"]
                ln.exec_pend, ln.exec_instr = r["exec_pend"], r["exec_instr"]
                if r["jump"] is not None:
                    ln.pc = r["jump"]
                elif r["from_imem"]:
                    ln.pc = wrap_bottom if ln.pc == wrap_top else (ln.pc + 1) & 31
                if not host_pend_before:
                    ln.delay = r["delay_val"]
        if r["commit"] and host_pend_before:
            ln.host_pend = False
        # (host exec writes are applied by _host_write after this)
