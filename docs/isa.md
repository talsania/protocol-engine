# Protocol engine: architecture and instruction set (v0.2)

This file is the normative spec. RTL, assembler, reference model and tests all follow it.
When something here changes, bump the version and update every user.

## 1. Overview

- 4 engines (E0..E3), each a small sequencer that runs programs from one shared
  program memory of 32 words x 16 bits.
- Only E0 has a CRC unit (section 9). Each engine has 2-word TX and RX FIFOs
  (section 10). v0.2 made both cuts to fit the 8x4 tile area.
- 16-bit GPIO space, numbered 0..15:
  - GPIO 0..7  = `uio[7:0]` (bidirectional, output enable per pin)
  - GPIO 8..11 = input `ui_in[7:4]`, output `uo_out[7:4]` (split pins)
  - GPIO 12..15 = unconnected: read as 0, writes ignored
- A host (the demo board RP2350) loads programs and configuration and moves FIFO
  data through an SPI target port.
- 8 flags shared by all engines (and visible to the host).
- All pin ranges wrap modulo 16 (base + i) & 15.

Clock: signed off at 33 MHz in the slow corner (1.08 V, 125 C). At typical conditions
(1.2 V, 25 C) the slowest path is about 15 ns, so it runs at 60 MHz at room temperature,
and the example programs assume 60 MHz.
All GPIO inputs and the host inputs pass a 2-flop
synchroniser, so an engine sees a pin change 2-3 clocks late.

## 2. Pins of the top module

| Pin | Use |
|---|---|
| ui_in[0] | HOST_SCK |
| ui_in[1] | HOST_CS_N |
| ui_in[2] | HOST_MOSI |
| ui_in[3] | unused (spare) |
| ui_in[7:4] | GPIO 8..11 input |
| uo_out[0] | HOST_MISO |
| uo_out[1] | HOST_IRQ |
| uo_out[2] | E0 enabled and running (not stalled) |
| uo_out[3] | any enabled engine stalled |
| uo_out[7:4] | GPIO 8..11 output (0 when that pin's output enable is 0) |
| uio[7:0] | GPIO 0..7 |

HOST_IRQ = any RX FIFO not empty OR any of flags[7:4] set.

## 3. Host SPI protocol

SPI mode 0 (CPOL=0, CPHA=0): MOSI sampled on SCK rising edge, MISO changes after the
SCK falling edge. MSB first. Multi-byte values are big-endian. Every frame starts
with CS_N falling and one command byte. SCK must be at most clk/8 (7.5 MHz at 60 MHz).
Bytes after the ones a command uses are ignored. Raising CS_N ends a frame; an
incomplete write is discarded.

| Command | Bytes after | Action |
|---|---|---|
| 0x00 + a (a = 0..31) | 2 in | write program word a |
| 0x20 + a (a = 0..31) | 2 out | read program word a |
| 0x40 + (e << 4) + r | 4 in | write engine e (0..3) config register r (0..15) |
| 0x80 + e (e = 0..3) | 4 in | push word into engine e's TX FIFO (dropped if full) |
| 0xC0 + e (e = 0..3) | 4 out | pop word from engine e's RX FIFO (0 if empty) |
| 0xE0 | 4 out | read STATUS |
| 0xE1 | 2 out | read synchronised GPIO input levels [15:0] |
| 0xF0 | 1 in | CONTROL: [3:0] engine enable, [7:4] restart engine e (one-shot) |
| 0xF1 | 1 in | write host flag bits: [7:0] -> flags (1 = set, 0 = clear) |

Out data: the first MISO bit after the command byte is the MSB of the first out byte.
The read value is captured when the command byte completes (FIFO pop happens then).

STATUS word:

| Bits | Meaning |
|---|---|
| [3:0] | engine enabled |
| [7:4] | RX FIFO not empty, per engine |
| [11:8] | TX FIFO full, per engine |
| [15:12] | engine stalled, per engine |
| [23:16] | flags[7:0] |
| [27:24] | timeout flag, per engine |
| [31:28] | 0 |

Restart (CONTROL bit 4+e) sets, for engine e: PC = START_ADDR, delay = 0,
ISR = OSR = 0, ISR count = 0, OSR count = 32 (empty), divider phase = 0, stuff
run = 0, timeout flag = 0, both FIFOs emptied, CRC = CRC_INIT, pin_out = pin_dir = 0.
X and Y are not touched. Reset (rst_n low, asserted at once and released two
clocks after rst_n goes high) clears everything, including program
memory and config (all config = 0 except WRAP_TOP = 31 and CLKDIV = 0x000100).

## 4. Engine configuration registers

| r | Name | Fields |
|---|---|---|
| 0 | CLKDIV | [23:8] integer, [7:0] fraction. One engine tick per DIV/256 clocks on average. Values below 0x000100 act as 0x000100 (a tick every clock). |
| 1 | PINCTRL | [3:0] OUT_BASE, [7:4] SET_BASE, [10:8] SET_COUNT (0..5), [15:12] SIDE_BASE, [17:16] SIDE_COUNT (0..3), [23:20] IN_BASE, [27:24] JMP_PIN |
| 2 | EXECCTRL | [4:0] WRAP_BOTTOM, [12:8] WRAP_TOP, [20:16] START_ADDR, [24] OPEN_DRAIN, [27:25] COND_SEL (reset value of the condition select) |
| 3 | SHIFTCTRL | [0] IN_RIGHT, [1] OUT_RIGHT, [2] AUTOPUSH, [3] AUTOPULL, [12:8] PUSH_THRESH, [20:16] PULL_THRESH (0 means 32) |
| 4 | LINECTRL | [0] NRZI, [1] STUFF_EN, [6:4] STUFF_LEN |
| 5 | CRC_POLY | polynomial, normal (MSB-first) form, without the top x^w term |
| 6 | CRC_INIT | value loaded into CRC on restart, on PUSH/PULL with crc-clear, or SYNC bit 3 |
| 7 | CRC_CHECK | COND source 2 is true when CRC == CRC_CHECK (masked to the width) |
| 8 | CRC_CTRL | [4:0] width-1, [8] SRC (0 = bits entering ISR, 1 = bits leaving OSR), [9] ENABLE |
| 9 | TIMER | [15:0] timeout in ticks for WAIT; 0 disables timeouts |
| 10 | X | writing loads X immediately |
| 11 | Y | writing loads Y immediately |

Config writes take effect at once; change them while the engine is disabled.

## 5. Execution model

Each engine has a fractional clock divider. On a tick the engine either counts down
a pending delay, or attempts the instruction at PC.

- An instruction **executes** (has its effect and advances PC) or **stalls** (no
  effect, PC unchanged, retried on the next tick).
- After an instruction executes, its delay value d makes the engine idle for d more
  ticks.
- Next PC: a taken jump (JMP, OUT PC, MOV PC) sets PC. Otherwise, if PC == WRAP_TOP
  then PC = WRAP_BOTTOM, else PC = PC + 1 (5 bits, wraps at 32).
- Side-set (if SIDE_COUNT > 0) is applied on every tick the instruction is
  attempted, including stalled ticks: pin_out[SIDE_BASE + i] = side[i].
- Pin registers are per engine: pin_out[15:0], pin_dir[15:0].

### Pin fabric

For each GPIO p, the driving engine is the highest-numbered engine e with
pin_dir_e[p] = 1. If engine e has OPEN_DRAIN = 1: OE = pin_out_e[p] == 0, value = 0.
Otherwise OE = 1, value = pin_out_e[p]. No engine with pin_dir = 1: OE = 0, value = 0.
Disabled engines still drive their pins (pin registers keep their values).

### Clock divider

acc is 24 bits. Every clock: if acc + 256 >= DIV (DIV at least 256) then tick and
acc = acc + 256 - DIV, else acc = acc + 256. SYNC bit 0 sets acc = 0. A disabled
engine does not tick and does not advance acc.

## 6. Instruction encoding

```
15 13 | 12   8 | 7      0
 op   | ds     | operand
```

ds = delay/side-set field. With SIDE_COUNT = s, side = ds[4:5-s] (bit 4 is the
highest side-set bit, side[s-1] = ds[4]) and delay = ds[4-s:0] (0..2^(5-s)-1).

### 000 JMP  operand = cond[7:5] addr[4:0]

| cond | Taken when |
|---|---|
| 0 | always |
| 1 | X == 0 |
| 2 | X != 0, and X decrements (always, after the test) |
| 3 | Y == 0 |
| 4 | Y != 0, and Y decrements (always, after the test) |
| 5 | X != Y |
| 6 | COND is true (see COND sources) |
| 7 | OSR not empty (OSR count < PULL_THRESH) |

### 001 WAIT  operand = pol[7] src[6:5] idx[4:0]

Stalls until the selected value equals pol.

| src | Value |
|---|---|
| 0 | GPIO idx[3:0] (absolute) |
| 1 | GPIO (IN_BASE + idx[3:0]) |
| 2 | flag idx[2:0] |
| 3 | COND |

Timeout: if TIMER != 0, a timer loads TIMER when the WAIT first stalls and counts
down once per stalled tick. When it reaches 0 the WAIT executes anyway and the
engine's timeout flag is set. The timeout flag stays set until SYNC bit 2 or restart.

### 010 IN  operand = src[7:5] count[4:0]  (count 0 means 32)

| src | Data shifted in (n = count bits) |
|---|---|
| 0 | PINS: GPIO (IN_BASE + i) for i = 0..n-1, bit i of the data |
| 1 | X[n-1:0] |
| 2 | Y[n-1:0] |
| 3 | zeros |
| 4 | DEC: one decoded bit (count ignored, n = 1), see line coding |
| 5 | ISR[n-1:0] |
| 6 | OSR[n-1:0] |
| 7 | CRC[n-1:0] |

Shift: IN_RIGHT = 1: ISR = (ISR >> n) | (data << (32 - n)) (new bits at the top).
IN_RIGHT = 0: ISR = (ISR << n) | data. ISR count = min(32, count + n).

Autopush: if AUTOPUSH and ISR count after the shift >= PUSH_THRESH, the ISR is
pushed in the same instruction (ISR = 0, count = 0). If the RX FIFO is full the IN
stalls instead (nothing shifts).

### 011 OUT  operand = dst[7:5] count[4:0]  (count 0 means 32)

Data: OUT_RIGHT = 1: data = OSR[n-1:0], OSR >>= n. OUT_RIGHT = 0:
data = OSR[31:32-n] (as an n-bit value, OSR[31] is the data MSB), OSR <<= n.
OSR count = min(32, count + n).

| dst | Effect |
|---|---|
| 0 | PINS: pin_out[OUT_BASE + i] = data[i], i = 0..n-1 |
| 1 | X = data |
| 2 | Y = data |
| 3 | discard |
| 4 | PINDIRS: pin_dir[OUT_BASE + i] = data[i] |
| 5 | PC = data[4:0] (jump) |
| 6 | ISR = data, ISR count = n |
| 7 | ENC: one bit through the line encoder to GPIO OUT_BASE (n = 1), see line coding |

Autopull: if AUTOPULL and OSR count >= PULL_THRESH when the OUT is attempted, the
OSR is first refilled from the TX FIFO (OSR count = 0) in the same instruction. If
the TX FIFO is empty the OUT stalls.

### 100 PUSH / PULL  operand = pull[7] ifcond[6] block[5] crcclr[4] 0000

PUSH (pull = 0): if ifcond and ISR count < PUSH_THRESH: do nothing (executes).
Else if RX FIFO full: block = 1 stalls; block = 0 executes and drops the data
(ISR still cleared). Else push ISR, ISR = 0, count = 0.

PULL (pull = 1): if ifcond and OSR count < PULL_THRESH: do nothing. Else if TX FIFO
empty: block = 1 stalls; block = 0 executes with OSR = X, count = 0. Else OSR = FIFO
word, count = 0.

crcclr = 1: CRC = CRC_INIT when the instruction executes.

### 101 MOV  operand = dst[7:5] op[4:3] src[2:0]

Sources: 0 PINS (16 bits from IN_BASE, rotated so GPIO IN_BASE is bit 0),
1 X, 2 Y, 3 zero, 4 ISR, 5 OSR, 6 CRC, 7 STATUS (engine view, see below).

op: 0 none, 1 bitwise invert, 2 bit-reverse 32 bits, 3 reserved (as none).

Destinations: 0 PINS (pin_out[OUT_BASE + i] = v[i] for i = 0..15), 1 X, 2 Y,
3 ISR (count = 0), 4 OSR (count = 0), 5 PC (= v[4:0]), 6 CRC (= v), 7 PINDIRS
(pin_dir[OUT_BASE + i] = v[i], i = 0..15).

Engine STATUS: [0] TX FIFO empty, [1] RX FIFO full, [4:2] TX level, [7:5] RX level,
[15:8] flags, [16] timeout, [21:17] stuff run, [31:22] 0.

### 110 FLAG / SYNC  operand = mode[7] ...

mode 0, FLAG: [6:5] action, [2:0] flag index.
- action 0: set flag. 1: clear flag. 2: wait until the flag is set, then clear it
  (stalls while clear). 3: reserved (no effect).
- If several engines (or the host) change one flag in the same clock, set wins.

mode 1, SYNC: bit 0 restart divider phase (acc = 0); bit 1 reset line state
(stuff run = 0, NRZI last input = current GPIO IN_BASE level); bit 2 clear timeout
flag; bit 3 CRC = CRC_INIT. Bits 6:4 must be 0.

### 111 SET  operand = dst[7:5] data[4:0]

| dst | Effect |
|---|---|
| 0 | PINS: pin_out[SET_BASE + i] = data[i], i < SET_COUNT |
| 1 | X = data (zero-extended) |
| 2 | Y = data (zero-extended) |
| 4 | PINDIRS: pin_dir[SET_BASE + i] = data[i], i < SET_COUNT |
| 5 | COND_SEL = data[2:0] |
| 3, 6, 7 | reserved (no effect) |

## 7. COND sources (COND_SEL)

| COND_SEL | True when |
|---|---|
| 0 | GPIO JMP_PIN is 1 |
| 1 | stuff pending: STUFF_EN and stuff run == STUFF_LEN |
| 2 | CRC == CRC_CHECK (both masked to width) |
| 3 | timeout flag set |
| 4 | TX FIFO not empty |
| 5 | RX FIFO not full |
| 6 | OSR bit to be shifted next is 1 (OSR[0] if OUT_RIGHT, else OSR[31]) |
| 7 | X[0] is 1 |

COND_SEL resets to EXECCTRL[27:25] on restart and changes with SET COND_SEL.

## 8. Line coding (ENC / DEC)

Stuff run counts consecutive 1 data bits (0..7).

ENC (OUT dst 7), one bit per instruction:
- If STUFF_EN and run == STUFF_LEN: emit a stuffed 0, run = 0, the OSR is **not**
  shifted (no autopull), the instruction still executes.
- Else take one data bit b from the OSR as for OUT with n = 1; run = b ? run + 1 : 0
  (only when STUFF_EN, else run stays 0).
- Emit a bit v: NRZI = 0: pin_out[OUT_BASE] = v. NRZI = 1: if v == 0 toggle
  pin_out[OUT_BASE], else leave it.

DEC (IN src 4), one bit per instruction:
- Sample g = GPIO IN_BASE. NRZI = 1: v = (g == last) ? 1 : 0 and last = g.
  NRZI = 0: v = g.
- If STUFF_EN and run == STUFF_LEN: v is a stuff bit: run = 0, nothing shifts (no
  autopush). Else shift v into the ISR as IN with n = 1, and run = v ? run + 1 : 0
  (when STUFF_EN).

ENC and DEC share one stuff run counter per engine.

## 9. CRC

Only engine 0 has a CRC unit. On engines 1..3, writes to CRC_POLY, CRC_INIT,
CRC_CHECK and CRC_CTRL are ignored, CRC always reads 0 (MOV CRC, v and crc-clear
have no effect), and COND source 2 is always false.

When ENABLE, the CRC is updated by the bits of every executed IN (SRC = 0) or OUT
(SRC = 1) whose bit count n is at most 8, including DEC and ENC data bits (not
stuffed bits). Bits are fed in wire order: for OUT, the order they leave the OSR;
for IN, the order they arrive (data bit 0 first for PINS with n > 1). For each bit b,
with width w and mask m = 2^w - 1:

```
fb  = CRC[w-1] ^ b
CRC = (CRC << 1) & m
if fb: CRC ^= CRC_POLY & m
```

Instructions with n > 8 do not update the CRC.

## 10. FIFOs

Each engine has a TX FIFO (host to engine) and an RX FIFO (engine to host), 2 words
of 32 bits each. A host that queues more than two words checks TX FIFO full in
STATUS (or the program's own handshake) before each push.
