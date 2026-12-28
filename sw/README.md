# Protocol engine software

Software for the protocol engine described in [`../docs/isa.md`](../docs/isa.md) (v0.2).
Pure Python 3, standard library only.

| File | Purpose |
|---|---|
| `peasm.py` | Assembler and disassembler (module and CLI) |
| `pe_host.py` | Host SPI frame builders and decoders, plus the `Host` driver class |
| `pemodel.py` | Reference model of one engine at engine-tick granularity, for differential testing |
| `programs/*.pe` | Example programs |
| `tests/` | pytest suite: `cd .. && python3 -m pytest -q sw/tests` |

## Assembler CLI

```
python3 sw/peasm.py prog.pe -o out.hex [--format hex|py|json] [-l]
```

- `hex`: one 4-digit word per line. `//` comments give the program summary and the
  config register values. There is an `@addr` line if `.origin` is not 0. The file can
  be read with `$readmemh`.
- `json` / `py`: words, origin, start, wrap, side count, labels, explicit config fields,
  and `config` (register index -> 32-bit value).
- `-l` prints a listing to stderr. Errors print as `file:line: error: message`, and the
  exit status is 1.
- If you leave out `--format`, it is taken from the `-o` extension, and is `hex` otherwise.

## Assembler module

```python
import peasm
p = peasm.assemble(src, filename="x.pe")   # -> peasm.Program, raises peasm.AsmError
p.words, p.origin, p.start, p.wrap_bottom, p.wrap_top, p.side_count
p.config        # {0: CLKDIV, 1: PINCTRL, ..., 9: TIMER[, 10: X, 11: Y]}
p.relocate(10)  # copy loaded at address 10 (not allowed if the source used .origin)
peasm.encode("jmp x--, 3", side_count=0)   # one line -> word
peasm.disasm(0x0043, side_count=0)         # -> "jmp x--, 3"
```

`encode(disasm(w, s), s) == w` holds for every 16-bit word. Encodings that the
assembler never makes (reserved or don't-care bits set) disassemble as `.word 0xNNNN`.

## Syntax

There is one instruction per line. Comments start with `;` or `//`. A label is
`name:` and can share a line with an instruction. Numbers can be decimal, `0x`
hex, `0b` binary or `0o` octal, and may contain `_`. Expressions can use
`+ - * // % << >> & | ^ ~` and parentheses, plus `.define` symbols and labels.
Mnemonics and keywords are case-insensitive.

Any instruction can end with `side V` and/or `[D]`, in either order.

- With `.side_set s` set to more than 0, `side V` is **required** on every instruction
  (0 <= V < 2^s). The encoding has no "optional" bit.
- The delay D must be between 0 and 2^(5-s) - 1.

| Form | Encoding (op, operand) |
|---|---|
| `jmp T` / `jmp !x, T` / `jmp x--, T` / `jmp !y, T` / `jmp y--, T` / `jmp x!=y, T` / `jmp cond, T` / `jmp !osre, T` | 000, cond 0..7, addr |
| `wait 0\|1 gpio N` (N 0..15) / `wait 0\|1 pin N` (IN_BASE+N) / `wait 0\|1 flag N` (0..7) / `wait 0\|1 cond` | 001 |
| `in pins\|x\|y\|null\|isr\|osr\|crc, N` (N 1..32) / `in dec` | 010 |
| `out pins\|x\|y\|null\|pindirs\|pc\|isr, N` (N 1..32) / `out enc` | 011 |
| `push [iffull] [block\|noblock] [crcclr]` (block is the default) | 100, pull = 0 |
| `pull [ifempty] [block\|noblock] [crcclr]` | 100, pull = 1 |
| `mov DST, [~\|!\|::]SRC`. DST: pins x y isr osr pc crc pindirs. SRC: pins x y null isr osr crc status. `~` and `!` invert, `::` bit-reverses | 101 |
| `nop` (= `mov y, y`) | 101 |
| `flag set\|clear\|wait N` (N 0..7) | 110, mode 0 |
| `sync phase\|line\|timeout\|crc ...` (join with `\|`, spaces or commas) | 110, mode 1 |
| `set pins\|x\|y\|pindirs, V` (V 0..31) / `set cond, C` | 111 |

`C` (for `set cond` and `.config cond_sel`) is 0..7 or one of the names
`jmp_pin`, `stuff`, `crc_ok`, `timeout`, `tx_not_empty`, `rx_not_full`, `osr_bit`, `x0`.

### Directives

| Directive | Meaning |
|---|---|
| `.program NAME` | Program name |
| `.side_set N` | SIDE_COUNT (0..3). It controls how ds is split and fills PINCTRL[17:16] |
| `.origin N` | Load address (absolute addresses). Without it, the program loads at 0 and can be relocated |
| `.start LABEL` | START_ADDR (default: the first instruction) |
| `.wrap_target` / `.wrap` | WRAP_BOTTOM is the next instruction, WRAP_TOP is the previous one. The defaults are the first and last instruction |
| `.define NAME value` | Symbol |
| `.word V` | Raw 16-bit word |
| `.config FIELD value[, FIELD value ...]` | Engine config hint (see below) |

### `.config` fields

These fields cover spec section 4.

- **CLKDIV**: `clkdiv`. Give the divider as a float, which is rounded to 16.8 fixed point. For example, `65.104` becomes 0x411B.
- **PINCTRL**: `out_base`, `set_base`, `set_count` (0..5), `side_base`, `side_count` (the same as `.side_set`), `in_base`, `jmp_pin`.
- **EXECCTRL**: `open_drain`, `cond_sel`. `wrap_bottom`, `wrap_top` and `start_addr` override the directives.
- **SHIFTCTRL**: `in_right`, `out_right`, `autopush`, `autopull`, `push_thresh` and `pull_thresh` (1..32, where 32 is stored as 0).
- **LINECTRL**: `nrzi`, `stuff_en`, `stuff_len`.
- **CRC**: `crc_poly`, `crc_init`, `crc_check`, `crc_width` (1..32, stored as w-1), `crc_src` (`in` or `out`, or 0 or 1), `crc_enable`. Only engine 0 has a CRC unit, so load CRC programs on engine 0 (the model ignores CRC config on engines 1..3, like the chip).
- **TIMER**: `timer`.
- **X and Y**: `x`, `y`. These are only written by `load_program` when they are given.

## Host

```python
import peasm
from pe_host import Host
host = Host(transfer)             # transfer(bytes) -> bytes of the same length, one CS frame
host.load_program(0, peasm.assemble_file("sw/programs/uart_tx.pe"))  # disables E0, writes words + config
host.start(0b0001)                # restart and enable
host.push(0, 0x55); host.pop(0); host.status()  # status() -> dict of masks + per-engine list
```

The frame builders are `write_prog`, `read_prog`, `write_cfg`, `push_tx`, `pop_rx`,
`read_status`, `read_gpio`, `control(enable_mask, restart_mask)` and `write_flags`. Each one
returns a list of bytes, and read frames are padded with zeros. The decoders are
`decode_word`, `decode_prog`, `decode_gpio` and `decode_status`.

`load_program(engine, prog, base=None)` loads at the program's origin by default. Pass `base`
to relocate a program that has no `.origin`.

## Model

```python
from pemodel import Engine, Shared
sh = Shared(gpio_in=lambda: levels)   # int or callable giving the 16 input levels
e = Engine(sh); e.load(prog); e.start(); e.push_tx(0x41)
e.tick()          # one engine tick; e.pin_out, e.pin_dir, e.stalled, e.rx ...
e.clock()         # one system clock through the fractional divider
```

## Example programs (60 MHz clock)

| File | Words | Notes |
|---|---|---|
| `uart_tx.pe` | 8 | 115200 8N1, CLKDIV 65.104, 8 ticks/bit, GPIO 0 |
| `uart_rx.pe` | 6 | 115200 8N1, samples at the centre of each bit, byte in RX [7:0], GPIO 0 |
| `spi_master_mode0.pe` | 9 | SCK side-set GPIO 0, MOSI 1, MISO 2, CS_N 3. Push `b << 24`. 2 MHz |
| `i2c_master.pe` | 13 | Open drain, SDA 0, SCL 1 (side-set). START + byte + ACK into RX + STOP. 100 kHz |
| `usb_ls_tx_nrzi.pe` | 3 | `out enc`, NRZI + stuff after 6 ones, 1.5 Mbit/s, GPIO 0 |

All five together are 39 words, more than the 32-word memory, so load only the ones
you need (and relocate them).

## How spec ambiguities were resolved

These are the readings that the assembler and model use. They are marked `AMBIGUITY:` in `pemodel.py`.

1. **PUSH_THRESH 0.** "0 means 32" is applied to PUSH_THRESH as well as PULL_THRESH.
2. **Side-set and an instruction writing the same pin.** Side-set is applied after the
   instruction's own pin effect, so side-set wins when both write the same `pin_out` bit in one tick.
3. **Side-set value.** There is no optional side-set bit, so with SIDE_COUNT > 0 every
   instruction must give `side V`. Leaving it out is an assembler error.
4. **WAIT timeout.** On the first stalled attempt the timer loads TIMER. Each later
   stalled attempt decrements it, and the attempt where it reaches 0 executes and sets the
   timeout flag. So with TIMER = T, the WAIT stalls for T ticks and executes on the next
   one. The timer state is cleared when the WAIT executes and on restart. `flag wait`
   has no timeout.
5. **CRC bit order for IN.** Data bit 0 goes first for every IN source, not only PINS.
6. **`crcclr`.** It reloads CRC_INIT whenever the PUSH or PULL executes. That includes the
   `iffull`/`ifempty` no-op case and the `noblock` drop case.
7. **CRC register width.** `mov crc, v`, CRC_INIT loads and `sync crc` store the full 32-bit
   value. Only updates and the COND compare mask to the width (so after one update the
   register is masked).
8. **OUT/IN PINS with n > 16.** The pin index wraps modulo 16. For OUT, later bits overwrite
   earlier ones. For IN, the pins read repeat.
9. **Stuff run counter.** It saturates at 7. That value can only be reached by changing
   STUFF_LEN mid-stream. With STUFF_EN = 0 it stays 0.
10. **Reset.** "Clears everything" is read literally, so OSR count = 0 after reset. Always
    restart before enabling. Restart does not touch the DEC NRZI `last` level (only
    `sync line` and reset do).
11. **`in dec` / `out enc` count field.** It is encoded as 1. Other counts are legal but
    disassemble as `.word`.
12. **Reserved encodings.** FLAG action 3, SET dst 3/6/7 and SYNC bits 6:4 execute as no-ops,
    and MOV op 3 acts as no op. Unused high bits of the WAIT index are ignored. The assembler
    never produces any of these.
13. **GPIO 12..15.** In the model they read as 0. The engine pin registers still hold 16 bits.
14. **Flags.** The single-engine model applies `flag set`/`clear` at once. The
    "set wins in the same clock" rule between engines is not modelled.
15. **Clock divider.** On a ticking clock, `acc` is updated before the instruction runs, so a
    `sync phase` in that tick leaves `acc = 0`.
16. **Open drain.** An open-drain engine with `pin_out = 1` releases the pin (OE = 0). Ownership
    does not fall through to a lower-numbered engine.
17. **Program defaults.** WRAP_BOTTOM is the first instruction, WRAP_TOP is the last
    instruction (not the reset value 31), and START_ADDR is the origin.
