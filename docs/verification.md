# Verification

This file describes how the protocol engine (spec: [isa.md](isa.md), v0.2) was verified,
what each test layer covers, and how to run it. All tests are open source and live in
this repository.

## 1. Strategy

The design is checked at four levels, each against an independent reference:

| Level | What is checked | Reference | Where |
| --- | --- | --- | --- |
| Software model | every instruction, config field and corner case of the spec | the spec itself, plus textbook CRCs | `sw/tests/` |
| RTL unit tests | each feature of the chip through the real host SPI port | expected values computed in the test | `test/test.py` |
| RTL vs model | random programs, compared every engine tick | `sw/pemodel.py` | `test/test_rtl_vs_model.py` |
| Protocols end to end | real UART, SPI, I2C and NRZI traffic on the pins | bus models in `test/pe_tb_lib.py` | `test/test_protocols.py` |

The same RTL tests are also run on the gate-level netlist, and the testbench's own bus
models are checked separately (section 6), so a bug in a model cannot hide a bug in the chip.

## 2. Reference model and assembler (`sw/`)

`sw/pemodel.py` is a cycle-level Python model of one engine (engine tick granularity),
written from the spec independently of the RTL. `sw/peasm.py` is the assembler and
disassembler used by every test and example program.

`cd sw && python -m pytest` runs 260 tests:

- **Assembler (207 tests):** every instruction form, operand, `.config` field and error
  message, plus assemble/disassemble round trips for every encoding.
- **Model (47 tests):** shifts, auto push and pull, stalls, wrap, side-set, the clock
  divider, NRZI with bit stuffing, the timeout timer, flags, open drain and pin priority.
  CRC results are compared with an independent textbook implementation, including the
  published check values for CRC-16/USB (0xB4C8) and CRC-5/USB (0x19). UART TX to RX and
  NRZI encode to decode are run as loopbacks.
- **Host protocol (6 tests):** the host SPI command set against four model engines.

Spec ambiguities and how the model resolves them are listed in `sw/README.md`.

## 3. RTL unit tests (`test/test.py`, run in CI)

Fourteen cocotb tests drive the top module only through its Tiny Tapeout pins: the host
SPI port on `ui_in[2:0]`, GPIO on `uio`, `ui_in[7:4]` and `uo_out[7:4]`.

| Test | Covers |
| --- | --- |
| `test_program_memory` | write all 32 program words and read them back |
| `test_status_reset` | STATUS after reset, TX full, flags, enable bits, GPIO read |
| `test_toggle` | SET PINDIRS and SET PINS loop; period follows divider and delays |
| `test_fifo_paths` | TX FIFO to OUT PINS with autopull; IN PINS to RX FIFO with autopush |
| `test_jmp_xdec_and_mov` | JMP X-- loop count, MOV ISR from X, PUSH |
| `test_wait_gpio_and_timeout` | WAIT on a GPIO; WAIT timeout |
| `test_flags` | FLAG wait and clear by the host; FLAG set by another engine; HOST_IRQ |
| `test_open_drain_and_priority` | open drain; highest engine wins a pin; split GPIO 8..11 |
| `test_crc16` | CRC-16/CCITT over OSR bits, checked through the CRC_OK condition |
| `test_crc_engine0_only` | engines 1..3 have no CRC: CRC reads 0, CRC_OK is false |
| `test_crc5_in` | CRC-5/USB style over IN PINS bits |
| `test_enc_nrzi_stuff_sideset` | NRZI encode with bit stuffing and a side-set strobe |
| `test_dec_nrzi_stuff` | NRZI decode with destuffing |
| `test_misc_ops` | PULL noblock, OUT X / OUT PC, SET COND_SEL, JMP COND, MOV PC, PUSH iffull |

The `test` workflow runs these on every push.

## 4. Randomised RTL vs model (`test/test_rtl_vs_model.py`)

Random 32-word programs with random configuration are loaded into engine 0 and run
side by side with `pemodel`. After every engine tick the test compares PC, X, Y, ISR and
OSR with their counts, pins and pin directions, CRC, stuff run, timeout, delay, stall,
COND_SEL, NRZI state, flags and FIFO levels. The default run is 40 programs of 250 ticks
each (seed 1); `DIFF_ITERS`, `DIFF_TICKS` and `DIFF_SEED` change it. Any mismatch stops the
test and prints the instruction and the differing fields.

## 5. Protocols end to end (`test/test_protocols.py`)

The example programs in `sw/programs/` are assembled and run against bus models:

- **Four engines at once:** UART TX (E0), UART RX (E1), SPI master mode 0 (E2) and an
  NRZI line coder with bit stuffing (E3) share program memory (26 of 32 words) and run
  together. The host keeps the 2-word FIFOs fed and drained during the run, and every
  byte on every bus is checked, with no pin contention.
- **I2C master:** open drain, one byte per transaction; the target ACKs its own address
  and NACKs a wrong one.
- **Toggle period:** at CLKDIV 1, one instruction per clock gives an exact period.

## 6. Testbench self-check (`test/selfcheck/`)

The bus models are tested against a stand-in device before they are trusted: host SPI
framing and commands, pin resolution with pulls and open-drain wired-AND, contention
detection, UART source and sink, SPI slave in all four modes, I2C target with clock
stretching, the pulse-width recorder and the NRZI decoder (9 tests).

## 7. Gate level and physical checks

- **Gate level:** the smoke and protocol suites (17 tests) pass on the synthesised netlist
  and on the routed netlist from a local OpenROAD run, using the IHP cell models.
- **Lint:** Verilator `-Wall` is clean.
- **Layout:** a full local run of the Tiny Tapeout flow (LibreLane 3.1.0rc1, the version
  the GitHub action uses) completes with DRC, LVS and antenna checks passing and no setup
  or hold violations in any corner. Setup is signed off at 33 MHz in the slow corner
  (1.08 V, 125 °C) with 5.4 ns of slack; the typical corner has 14.6 ns of slack at that
  clock, so the slowest path is about 15 ns at room temperature.
  On GitHub (commit 9e45a49, Dec 27, 2026) the Tiny Tapeout gds build passes, all 10
  precheck checks pass (including KLayout SG13CMOS5L DRC), and the gate-level test job
  passes its 14 tests.

## 8. How to run

```sh
cd sw && python -m pytest                                   # model and assembler
cd test && make -B                                          # RTL unit tests
cd test && make -B COCOTB_TEST_MODULES=test_protocols       # protocols end to end
cd test && make -B COCOTB_TEST_MODULES=test_rtl_vs_model    # random programs vs model
cd test/selfcheck && make -B                                # testbench self-check
cd test && make -B GATES=yes                                # gate level (needs the netlist)
```

## 9. Known limits

- The model is checked against engine 0 only in the random test; engines 1..3 share the
  same RTL module and differ only in the CRC parameter, which `test_crc_engine0_only` covers.
- Host SPI timing is checked at SCK = clk/8 and clk/4, not across process corners.
- The FPGA and silicon bring-up flows are not part of these results.
