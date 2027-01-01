# Verification

Three independent methods are used, each catching a different class of bug:

| Method | What it checks | Where |
|---|---|---|
| Directed system tests | Real protocols end to end, through the package pins only | `test/test.py` |
| Constrained-random lockstep vs. reference model | Every architectural register of every lane on every cycle | `test/test_random.py`, `sw/bitweaver/model.py` |
| Formal (SymbiYosys) | Safety invariants for all inputs, by k-induction | `formal/*.sby`, `ifdef FORMAL` blocks in `src/` |

All of them run in GitHub Actions on every push (`test` and `formal` workflows).
The `gds` workflow also runs the directed tests on the post-layout gate-level netlist.

## 1. Directed system tests (cocotb + Icarus)

The tests talk to the chip the way the demo board will: through the SPI host
port (bit-banged on `ui_in[7:5]`) and the GPIO pins. Cycle-based bus models
(`test/models.py`) sit on the pins: a UART monitor and driver, a mode-0 SPI
target, and an I2C target with a register file and optional clock stretching
(open-drain wired-AND is modelled). Because the tests never look inside the
design, the same tests run unchanged on the gate-level netlist (`make GATES=yes`).

| Test | Checks |
|---|---|
| `test_registers` | ID, 64-word IMEM burst write (write-only), config registers, PADCTL, FIFO full behaviour |
| `test_forced_exec_and_pins` | host-forced SET/MOV/OUT, invert and bit-reverse, PINDIRS |
| `test_uart_tx` | 14-byte message decoded by the UART monitor, no framing errors |
| `test_uart_loopback` | lane 0 TX -> wire -> lane 1 RX, **fractional divider 2.5**, 11 bytes incl. 0x00/0xFF |
| `test_uart_rx_framing_error` | bad stop bit raises relative IRQ 7 + host IRQ pin; W1C clear; RX resynchronises |
| `test_spi_controller` | mode 0 full duplex, 5 bytes both directions, CS framing |
| `test_i2c_controller` | write 3 bytes, write+repeated-START+read 4 bytes with final NAK, STOP, **clock stretching**; NAK from an absent device halts the lane and raises IRQ |
| `test_crc_unit` | CRC-32 (= `zlib.crc32`), CRC-16/USB (check value 0xB4C8), CRC-5/USB polynomial vs. bit-serial reference |
| `test_edge_timer` | TIMER timestamps measure 37/101/64/13-cycle pulses exactly |
| `test_concurrent_protocols` | UART TX + SPI + I2C on three lanes at once; the 18-word I2C program spills into lane 1's bank, and lanes 1 and 2 use BASE offsets around it |
| `test_irq_handshake` | lane-to-lane IRQ wait/set, IRQ WAIT acknowledged by the host |
| `test_clock_divider_fractional` | divider 2.25 gives exactly 200 periods in 900 clocks |

## 2. Constrained-random lockstep against a reference model

`sw/bitweaver/model.py` is a cycle-accurate Python model of the whole chip
(4 lanes, FIFOs, IRQs, pins, pad inversion, host bus). It was written from
the specification ([architecture.md](architecture.md)). The model also
serves as a software emulator for developing new protocol programs.

`test_random.py`, for each iteration:

1. loads all 64 IMEM words with random instructions (biased so that lanes keep
   making progress: mostly non-blocking PUSH/PULL, few IRQ WAITs, WAITs mostly
   on pins), and random CLKDIV/EXECCTRL/SHIFTCTRL/PINCTRL/BASE/CRCPOLY for
   all four lanes, PADCTL and HOSTIRQ_EN;
2. enables all lanes and, while they run, keeps the host busy with random
   operations over SPI: TX pushes, RX burst reads, IRQ clear/force, forced
   instructions, restarts, divider resets, FIFO clears, live config and IMEM
   rewrites;
3. toggles GPIO inputs randomly.

A monitor observes the same register-bus strobes and pin inputs as the RTL,
steps the model, and **every clock** compares the pads, the host IRQ, the IRQ
flags, FIFO levels and heads, and for every lane: PC, X, Y, ISR, OSR, both
shift counts, CRC, delay counter and pending-exec/IRQ-wait state.

**Result (seed 11, 10 iterations x 8000 cycles):** 428,575 cycles compared with
no mismatch; 38,180 committed instructions across all types (jmp 11148, wait 543,
in 4751, out 3653, push/pull 2022, mov 6200, irq 3247, set 6616), plus the
instructions the host forced in. CI runs 6 iterations with seed 1.

**Sensitivity check (mutation):** reversing the side-set vs. OUT priority on
pins (a one-line change) is caught within 3 iterations. The formal properties
catch a removed RX-full stall at step 1.

Bugs this flow found during development:
- a read of an empty RX FIFO returned the uninitialised FIFO storage (X in
  simulation, random data in silicon); it now returns 0;
- (found by the directed tests) the SPI look-ahead fetch at the end of a read
  popped an extra RX FIFO word that the host never received. Pops are now
  deferred until the host clocks the first bit of the word.

Run: `make COCOTB_TEST_MODULES=test_random ITERATIONS=20 RUN_CYCLES=10000 RANDOM_SEED=5`

## 3. Formal verification (SymbiYosys, z3)

`formal/fifo.sby`: proved by k-induction:
- level <= 4, never pop an empty / push a full FIFO,
- level tracks pushes and pops exactly.

`formal/lane.sby`: proved by k-induction, plus 24-cycle BMC, with **all lane inputs
unconstrained** (any instruction, any configuration, any FIFO/pin/IRQ behaviour):
- ISR/OSR shift counts never exceed 32,
- the lane never pops an empty TX FIFO or pushes into a full RX FIFO,
- FIFO strobes only on committed steps,
- a stalled instruction writes no pins (only its side-set),
- a step that does not commit leaves X, Y, ISR, OSR, CRC and PC unchanged,
- a disabled lane does nothing unless the host forces an instruction,
- the delay counter only counts down.

## Lint

`verilator --lint-only -Wall` is clean apart from unused configuration bits.
The Tiny Tapeout flow runs the Verilator linter as well.
