"""
BitWeaver assembler.

Syntax is close to the RP2040 'pioasm' language, so existing PIO knowledge
transfers. Extensions for BitWeaver are marked [ext].

    .program name
    .side_set <n> [opt] [pindirs]
    .define NAME value
    .wrap_target / .wrap
    label:
    jmp   [cond,] target          cond: !x x-- !y y-- x!=y pin !osre
    wait  <0|1> gpio|pin|irq|jmppin <idx> [rel]       (jmppin: [ext idx ignored])
    in    pins|x|y|null|crc|timer|isr|osr, <n>        (crc, timer: [ext])
    out   pins|x|y|null|pindirs|pc|isr|exec, <n>
    push  [iffull] [block|noblock]
    pull  [ifempty] [block|noblock]
    mov   pins|x|y|crc|exec|pc|isr|osr, [!|~|::]pins|x|y|null|crc|status|isr|osr
    irq   [set|nowait|wait|clear] <idx> [rel]
    set   pins|x|y|pindirs, <0..31>
    nop
  every instruction may end with:  side <v>   and/or  [<delay>]

Usage:
    prog = assemble(source_text)
    prog.words      -> list of 16-bit instruction words
    prog.wrap_target, prog.wrap, prog.side_count, prog.side_en, prog.side_pindir
    prog.labels     -> dict
CLI:
    python -m bitweaver.asm file.bw    (prints hex words)
"""

import re

OPS = {"jmp": 0, "wait": 1, "in": 2, "out": 3, "push": 4, "pull": 4,
       "mov": 5, "irq": 6, "set": 7, "nop": 5}

JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5,
            "pin": 6, "!osre": 7}
WAIT_SRC = {"gpio": 0, "pin": 1, "irq": 2, "jmppin": 3}
IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "crc": 4, "timer": 5,
          "isr": 6, "osr": 7}
OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5,
           "isr": 6, "exec": 7}
MOV_DST = {"pins": 0, "x": 1, "y": 2, "crc": 3, "exec": 4, "pc": 5,
           "isr": 6, "osr": 7}
MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "crc": 4, "status": 5,
           "isr": 6, "osr": 7}
SET_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 4}


class AsmError(Exception):
    pass


class Program:
    def __init__(self, name="prog"):
        self.name = name
        self.words = []
        self.labels = {}
        self.defines = {}
        self.wrap_target = 0
        self.wrap = None
        self.side_count = 0      # value bits (not including enable bit)
        self.side_en = False
        self.side_pindir = False

    @property
    def side_field_bits(self):
        return self.side_count + (1 if self.side_en else 0)

    def exec_ctrl(self, jmp_pin=0, status_sel=0, status_n=0, base=0):
        """EXECCTRL register value for this program (wrap relative to BASE)."""
        wrap = self.wrap if self.wrap is not None else len(self.words) - 1
        return (self.wrap_target & 31) | ((wrap & 31) << 5) | \
               ((jmp_pin & 15) << 10) | ((self.side_field_bits & 7) << 14) | \
               (int(self.side_en) << 17) | (int(self.side_pindir) << 18) | \
               ((status_sel & 1) << 19) | ((status_n & 7) << 20)

    def __len__(self):
        return len(self.words)


def _num(tok, prog, lineno):
    tok = tok.strip()
    if tok in prog.defines:
        return prog.defines[tok]
    try:
        return int(tok, 0)
    except ValueError:
        raise AsmError(f"line {lineno}: bad number '{tok}'")


def _split_args(s):
    return [a.strip() for a in s.split(",")] if s.strip() else []


def assemble(src, name="prog"):
    prog = Program(name)
    lines = []
    # pass 1: directives and labels
    pc = 0
    for lineno, raw in enumerate(src.splitlines(), 1):
        line = re.split(r";|//", raw, maxsplit=1)[0].strip()
        if not line:
            continue
        while True:
            m = re.match(r"^(public\s+)?([A-Za-z_][\w]*)\s*:\s*(.*)$", line)
            if not m:
                break
            if m.group(2) in prog.labels:
                raise AsmError(f"line {lineno}: duplicate label {m.group(2)}")
            prog.labels[m.group(2)] = pc
            line = m.group(3).strip()
        if not line:
            continue
        if line.startswith("."):
            parts = line.split()
            d = parts[0].lower()
            if d == ".program":
                prog.name = parts[1] if len(parts) > 1 else name
            elif d == ".side_set":
                prog.side_count = int(parts[1], 0)
                prog.side_en = "opt" in parts[2:]
                prog.side_pindir = "pindirs" in parts[2:]
                if prog.side_field_bits > 5:
                    raise AsmError(f"line {lineno}: side_set too wide")
            elif d == ".define":
                v = parts[-1]
                prog.defines[parts[-2]] = int(v, 0)
            elif d == ".wrap_target":
                prog.wrap_target = pc
            elif d == ".wrap":
                prog.wrap = pc - 1
            elif d in (".origin", ".lang_opt", ".word"):
                if d == ".word":
                    lines.append((lineno, ".word " + " ".join(parts[1:])))
                    pc += 1
            else:
                raise AsmError(f"line {lineno}: unknown directive {d}")
            continue
        lines.append((lineno, line))
        pc += 1
    if pc > 32:
        raise AsmError(f"program too long ({pc} > 32 instructions)")

    # pass 2: encode
    for lineno, line in lines:
        prog.words.append(_encode(line, prog, lineno))
    return prog


def _encode(line, prog, lineno):
    if line.startswith(".word"):
        return _num(line.split()[1], prog, lineno) & 0xFFFF

    # strip delay and side-set
    delay = 0
    m = re.search(r"\[\s*([^\]]+)\s*\]\s*$", line)
    if m:
        delay = _num(m.group(1), prog, lineno)
        line = line[:m.start()].strip()
    side = None
    m = re.search(r"\bside\s+(\S+)\s*$", line)
    if m:
        side = _num(m.group(1), prog, lineno)
        line = line[:m.start()].strip()
    m = re.search(r"\[\s*([^\]]+)\s*\]\s*$", line)   # delay may precede side
    if m:
        delay = _num(m.group(1), prog, lineno)
        line = line[:m.start()].strip()

    parts = line.split(None, 1)
    mnem = parts[0].lower()
    rest = parts[1] if len(parts) > 1 else ""
    if mnem not in OPS:
        raise AsmError(f"line {lineno}: unknown instruction '{mnem}'")
    op = OPS[mnem]

    def target(tok):
        if tok in prog.labels:
            return prog.labels[tok]
        return _num(tok, prog, lineno)

    args = _split_args(rest)
    if mnem == "jmp":
        t = rest.replace(",", " ").split()
        if len(t) == 1:
            cond, tgt = "", t[0]
        elif len(t) == 2:
            cond, tgt = t[0].lower(), t[1]
        else:
            raise AsmError(f"line {lineno}: bad jmp syntax")
        if cond not in JMP_COND:
            raise AsmError(f"line {lineno}: bad jmp condition '{cond}'")
        arg = (JMP_COND[cond] << 5) | (target(tgt) & 31)
    elif mnem == "wait":
        t = rest.replace(",", " ").split()
        pol = _num(t[0], prog, lineno)
        src = t[1].lower()
        if src not in WAIT_SRC:
            raise AsmError(f"line {lineno}: bad wait source '{src}'")
        idx = 0
        if len(t) > 2 and t[2].lower() != "rel":
            idx = _num(t[2], prog, lineno)
        rel = "rel" in [x.lower() for x in t[2:]]
        if src == "irq":
            idx = (idx & 7) | (0x10 if rel else 0)
        arg = ((pol & 1) << 7) | (WAIT_SRC[src] << 5) | (idx & 31)
    elif mnem in ("in", "out"):
        table = IN_SRC if mnem == "in" else OUT_DST
        s = args[0].lower()
        if s not in table:
            raise AsmError(f"line {lineno}: bad {mnem} operand '{s}'")
        n = _num(args[1], prog, lineno)
        if not 1 <= n <= 32:
            raise AsmError(f"line {lineno}: bit count must be 1..32")
        arg = (table[s] << 5) | (n & 31)
    elif mnem in ("push", "pull"):
        t = [x.lower() for x in rest.split()]
        cond = ("iffull" in t) if mnem == "push" else ("ifempty" in t)
        block = "noblock" not in t
        arg = ((1 if mnem == "pull" else 0) << 7) | (int(cond) << 6) | (int(block) << 5)
    elif mnem in ("mov", "nop"):
        if mnem == "nop":
            d, s, o = "y", "y", 0
        else:
            d = args[0].lower()
            s = args[1].replace(" ", "").lower()
            o = 0
            if s.startswith("!") or s.startswith("~"):
                o, s = 1, s[1:]
            elif s.startswith("::"):
                o, s = 2, s[2:]
        if d not in MOV_DST or s not in MOV_SRC:
            raise AsmError(f"line {lineno}: bad mov operands")
        arg = (MOV_DST[d] << 5) | (o << 3) | MOV_SRC[s]
    elif mnem == "irq":
        t = [x.lower() for x in rest.replace(",", " ").split()]
        mode = "set"
        if t and t[0] in ("set", "nowait", "wait", "clear"):
            mode = t.pop(0)
        idx = _num(t[0], prog, lineno) & 7
        rel = "rel" in t
        clr = mode == "clear"
        wt = mode == "wait"
        arg = (int(clr) << 6) | (int(wt) << 5) | (0x10 if rel else 0) | idx
    else:  # set
        d = args[0].lower()
        if d not in SET_DST:
            raise AsmError(f"line {lineno}: bad set destination '{d}'")
        v = _num(args[1], prog, lineno)
        if not 0 <= v <= 31:
            raise AsmError(f"line {lineno}: set value must be 0..31")
        arg = (SET_DST[d] << 5) | v

    # delay / side-set field
    fb = prog.side_field_bits
    dbits = 5 - fb
    if delay < 0 or delay >= (1 << dbits):
        raise AsmError(f"line {lineno}: delay {delay} too large (max {(1 << dbits) - 1})")
    field = delay
    if side is not None:
        if prog.side_count == 0:
            raise AsmError(f"line {lineno}: 'side' used without .side_set")
        if side >= (1 << prog.side_count):
            raise AsmError(f"line {lineno}: side value too large")
        sv = side | ((1 << prog.side_count) if prog.side_en else 0)
        field |= sv << dbits
    elif fb and not prog.side_en:
        raise AsmError(f"line {lineno}: side-set is mandatory (use 'opt')")
    return (op << 13) | ((field & 31) << 8) | (arg & 0xFF)


def main():
    import sys
    src = open(sys.argv[1]).read()
    p = assemble(src)
    print(f"; program {p.name}: {len(p)} words, wrap {p.wrap_target}..{p.wrap}")
    for i, w in enumerate(p.words):
        print(f"{i:2d}: {w:04x}")


if __name__ == "__main__":
    main()
