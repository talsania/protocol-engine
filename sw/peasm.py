#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""peasm - assembler and disassembler for the protocol engine (docs/isa.md v0.1).

Usable as a module::

    import peasm
    prog = peasm.assemble(open("uart_tx.pe").read(), filename="uart_tx.pe")
    prog.words        # list of 16-bit instruction words (loaded at prog.origin)
    prog.config       # {register index: 32-bit value} for the engine config registers
    peasm.disasm(prog.words[0], prog.side_count)

and as a command line tool::

    python3 sw/peasm.py prog.pe -o out.hex [--format hex|py|json]

Source syntax (one instruction per line, see sw/README.md for the full list)::

    ; comment            // comment too
    .program uart_tx
    .side_set 1                    ; SIDE_COUNT (0..3)
    .define BITS 8
    .config out_base 0, out_right 1, clkdiv 65.104
    label:  out pins, 1  side 0 [3]
            jmp x--, label

Standard library only.
"""

import argparse
import ast
import json
import operator
import re
import sys
from dataclasses import dataclass, field

PROG_SIZE = 32
M32 = 0xFFFFFFFF

# ---------------------------------------------------------------- opcodes ---
OP_JMP, OP_WAIT, OP_IN, OP_OUT, OP_PUSHPULL, OP_MOV, OP_FLAG, OP_SET = range(8)

JMP_CONDS = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5, "cond": 6, "!osre": 7}
JMP_COND_NAMES = {v: k for k, v in JMP_CONDS.items()}
WAIT_SRCS = {"gpio": 0, "pin": 1, "flag": 2, "cond": 3}
WAIT_SRC_NAMES = {v: k for k, v in WAIT_SRCS.items()}
IN_SRCS = {"pins": 0, "x": 1, "y": 2, "null": 3, "dec": 4, "isr": 5, "osr": 6, "crc": 7}
IN_SRC_NAMES = {v: k for k, v in IN_SRCS.items()}
OUT_DSTS = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5, "isr": 6, "enc": 7}
OUT_DST_NAMES = {v: k for k, v in OUT_DSTS.items()}
MOV_DSTS = {"pins": 0, "x": 1, "y": 2, "isr": 3, "osr": 4, "pc": 5, "crc": 6, "pindirs": 7}
MOV_DST_NAMES = {v: k for k, v in MOV_DSTS.items()}
MOV_SRCS = {"pins": 0, "x": 1, "y": 2, "null": 3, "isr": 4, "osr": 5, "crc": 6, "status": 7}
MOV_SRC_NAMES = {v: k for k, v in MOV_SRCS.items()}
FLAG_ACTIONS = {"set": 0, "clear": 1, "wait": 2}
FLAG_ACTION_NAMES = {v: k for k, v in FLAG_ACTIONS.items()}
SYNC_BITS = {"phase": 1, "line": 2, "timeout": 4, "crc": 8}
SET_DSTS = {"pins": 0, "x": 1, "y": 2, "pindirs": 4, "cond": 5}
SET_DST_NAMES = {v: k for k, v in SET_DSTS.items()}

# COND_SEL values (spec section 7). Canonical name first.
COND_SEL_NAMES = ["jmp_pin", "stuff", "crc_ok", "timeout", "tx_not_empty",
                  "rx_not_full", "osr_bit", "x0"]
COND_SEL = {n: i for i, n in enumerate(COND_SEL_NAMES)}
COND_SEL.update({"pin": 0, "stuff_pending": 1, "crc_match": 2, "tx_nonempty": 4,
                 "rx_nonfull": 5, "x_lsb": 7})

# ---------------------------------------------------- config registers ------
REG_CLKDIV, REG_PINCTRL, REG_EXECCTRL, REG_SHIFTCTRL, REG_LINECTRL = 0, 1, 2, 3, 4
REG_CRC_POLY, REG_CRC_INIT, REG_CRC_CHECK, REG_CRC_CTRL, REG_TIMER = 5, 6, 7, 8, 9
REG_X, REG_Y = 10, 11
REG_NAMES = {0: "CLKDIV", 1: "PINCTRL", 2: "EXECCTRL", 3: "SHIFTCTRL", 4: "LINECTRL",
             5: "CRC_POLY", 6: "CRC_INIT", 7: "CRC_CHECK", 8: "CRC_CTRL", 9: "TIMER",
             10: "X", 11: "Y"}

# field name -> (register, lsb, width, kind). kind: None = plain unsigned range check,
# 'bool', 'clkdiv', 'thresh' (1..32, 32 encodes 0), 'width' (1..32 stored as w-1),
# 'cond' (COND_SEL name or number), 'crcsrc' (in/out or 0/1), 'u32' (any 32-bit, negative ok),
# 'range0_5' (SET_COUNT).
CONFIG_FIELDS = {
    "clkdiv":      (REG_CLKDIV, 0, 24, "clkdiv"),
    "out_base":    (REG_PINCTRL, 0, 4, None),
    "set_base":    (REG_PINCTRL, 4, 4, None),
    "set_count":   (REG_PINCTRL, 8, 3, "range0_5"),
    "side_base":   (REG_PINCTRL, 12, 4, None),
    "side_count":  (REG_PINCTRL, 16, 2, None),
    "in_base":     (REG_PINCTRL, 20, 4, None),
    "jmp_pin":     (REG_PINCTRL, 24, 4, None),
    "wrap_bottom": (REG_EXECCTRL, 0, 5, None),
    "wrap_top":    (REG_EXECCTRL, 8, 5, None),
    "start_addr":  (REG_EXECCTRL, 16, 5, None),
    "open_drain":  (REG_EXECCTRL, 24, 1, "bool"),
    "cond_sel":    (REG_EXECCTRL, 25, 3, "cond"),
    "in_right":    (REG_SHIFTCTRL, 0, 1, "bool"),
    "out_right":   (REG_SHIFTCTRL, 1, 1, "bool"),
    "autopush":    (REG_SHIFTCTRL, 2, 1, "bool"),
    "autopull":    (REG_SHIFTCTRL, 3, 1, "bool"),
    "push_thresh": (REG_SHIFTCTRL, 8, 5, "thresh"),
    "pull_thresh": (REG_SHIFTCTRL, 16, 5, "thresh"),
    "nrzi":        (REG_LINECTRL, 0, 1, "bool"),
    "stuff_en":    (REG_LINECTRL, 1, 1, "bool"),
    "stuff_len":   (REG_LINECTRL, 4, 3, None),
    "crc_poly":    (REG_CRC_POLY, 0, 32, "u32"),
    "crc_init":    (REG_CRC_INIT, 0, 32, "u32"),
    "crc_check":   (REG_CRC_CHECK, 0, 32, "u32"),
    "crc_width":   (REG_CRC_CTRL, 0, 5, "width"),
    "crc_src":     (REG_CRC_CTRL, 8, 1, "crcsrc"),
    "crc_enable":  (REG_CRC_CTRL, 9, 1, "bool"),
    "timer":       (REG_TIMER, 0, 16, None),
    "x":           (REG_X, 0, 32, "u32"),
    "y":           (REG_Y, 0, 32, "u32"),
}
CONFIG_ALIASES = {"crc_en": "crc_enable", "start": "start_addr", "push_threshold": "push_thresh",
                  "pull_threshold": "pull_thresh", "stuff_enable": "stuff_en"}


class AsmError(Exception):
    """Assembly error. str() gives 'file:line: error: message'."""

    def __init__(self, msg, line=None, filename=None):
        self.msg = msg
        self.line = line
        self.filename = filename or "<input>"
        loc = f"{self.filename}:{line}: " if line else f"{self.filename}: "
        super().__init__(f"{loc}error: {msg}")


# ------------------------------------------------------------ expressions ---
_BINOPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
           ast.FloorDiv: operator.floordiv, ast.Mod: operator.mod, ast.LShift: operator.lshift,
           ast.RShift: operator.rshift, ast.BitOr: operator.or_, ast.BitAnd: operator.and_,
           ast.BitXor: operator.xor, ast.Div: operator.truediv}
_UNOPS = {ast.USub: operator.neg, ast.UAdd: operator.pos, ast.Invert: operator.invert}


def eval_expr(text, symbols=None, allow_float=False):
    """Evaluate a numeric expression: dec/0x/0b/0o literals (with _), symbols,
    + - * // % << >> | & ^ ~ and parentheses. Floats only if allow_float."""
    symbols = symbols or {}
    text = text.strip()
    if not text:
        raise ValueError("missing value")
    try:
        tree = ast.parse(text, mode="eval")
    except SyntaxError:
        raise ValueError(f"bad number or expression '{text}'") from None

    def ev(node):
        if isinstance(node, ast.Expression):
            return ev(node.body)
        if isinstance(node, ast.Constant) and type(node.value) is int:
            return node.value
        if isinstance(node, ast.Constant) and type(node.value) is float and allow_float:
            return node.value
        if isinstance(node, ast.Name):
            if node.id in symbols:
                return symbols[node.id]
            raise ValueError(f"undefined symbol '{node.id}'")
        if isinstance(node, ast.BinOp) and type(node.op) in _BINOPS:
            if isinstance(node.op, ast.Div) and not allow_float:
                raise ValueError(f"'/' not allowed in '{text}' (use //)")
            return _BINOPS[type(node.op)](ev(node.left), ev(node.right))
        if isinstance(node, ast.UnaryOp) and type(node.op) in _UNOPS:
            return _UNOPS[type(node.op)](ev(node.operand))
        raise ValueError(f"unsupported expression '{text}'")

    return ev(tree)


def _num(text, symbols, lo, hi, what):
    v = eval_expr(text, symbols)
    if not lo <= v <= hi:
        raise ValueError(f"{what} {v} out of range {lo}..{hi}")
    return v


# ----------------------------------------------------- instruction encode ---
def _strip_comment(line):
    for marker in (";", "//"):
        i = line.find(marker)
        if i >= 0:
            line = line[:i]
    return line


def _split_suffixes(text):
    """Split 'body side V [D]' (either order) -> (body, side_text, delay_text)."""
    delay = None
    m = re.search(r"\[([^\]]*)\]", text)
    if m:
        delay = m.group(1)
        text = text[:m.start()] + " " + text[m.end():]
        if "[" in text or "]" in text:
            raise ValueError("more than one delay '[...]'")
    side = None
    m = re.search(r"(?:^|[\s,])side\s+(\S.*)$", text)
    if m:
        side = m.group(1)
        text = text[:m.start()]
    return text.strip(), side, delay


def _commas(ops, n_min, n_max, mnem):
    parts = [p.strip() for p in ops.split(",")] if ops.strip() else []
    if not n_min <= len(parts) <= n_max or any(p == "" for p in parts):
        want = str(n_min) if n_min == n_max else f"{n_min}..{n_max}"
        raise ValueError(f"'{mnem}' takes {want} comma-separated operand(s), got '{ops.strip()}'")
    return parts


def _lookup(table, name, what):
    key = name.strip().lower()
    if key not in table:
        raise ValueError(f"unknown {what} '{name.strip()}' (expected one of: {', '.join(sorted(table))})")
    return table[key]


def _count(text, symbols):
    v = _num(text, symbols, 1, 32, "bit count")
    return v & 31  # 32 encodes as 0


def _encode_body(mnem, ops, symbols):
    """Return (op, operand) for one instruction (no side/delay)."""
    if mnem == "nop":
        if ops.strip():
            raise ValueError("'nop' takes no operands")
        return OP_MOV, (MOV_DSTS["y"] << 5) | MOV_SRCS["y"]

    if mnem == "jmp":
        parts = _commas(ops, 1, 2, mnem)
        cond = 0
        if len(parts) == 2:
            cond = _lookup(JMP_CONDS, re.sub(r"\s+", "", parts[0]), "jmp condition")
        addr = _num(parts[-1], symbols, 0, PROG_SIZE - 1, "jump target")
        return OP_JMP, (cond << 5) | addr

    if mnem == "wait":
        toks = ops.replace(",", " ").split()
        if len(toks) < 2:
            raise ValueError("'wait' needs: wait 0|1 gpio|pin|flag N  or  wait 0|1 cond")
        pol = _num(toks[0], symbols, 0, 1, "wait polarity")
        src = _lookup(WAIT_SRCS, toks[1], "wait source")
        rest = " ".join(toks[2:])
        if src == 3:
            if rest:
                raise ValueError("'wait N cond' takes no index")
            idx = 0
        elif src == 2:
            idx = _num(rest, symbols, 0, 7, "flag index")
        else:
            idx = _num(rest, symbols, 0, 15, "pin index")
        return OP_WAIT, (pol << 7) | (src << 5) | idx

    if mnem == "in":
        parts = _commas(ops, 1, 2, mnem)
        src = _lookup(IN_SRCS, parts[0], "in source")
        if src == IN_SRCS["dec"]:
            if len(parts) == 2 and eval_expr(parts[1], symbols) != 1:
                raise ValueError("'in dec' always shifts 1 bit")
            return OP_IN, (src << 5) | 1
        if len(parts) != 2:
            raise ValueError("'in' needs a bit count: in SRC, N")
        return OP_IN, (src << 5) | _count(parts[1], symbols)

    if mnem == "out":
        parts = _commas(ops, 1, 2, mnem)
        dst = _lookup(OUT_DSTS, parts[0], "out destination")
        if dst == OUT_DSTS["enc"]:
            if len(parts) == 2 and eval_expr(parts[1], symbols) != 1:
                raise ValueError("'out enc' always shifts 1 bit")
            return OP_OUT, (dst << 5) | 1
        if len(parts) != 2:
            raise ValueError("'out' needs a bit count: out DST, N")
        return OP_OUT, (dst << 5) | _count(parts[1], symbols)

    if mnem in ("push", "pull"):
        is_pull = mnem == "pull"
        ifword = "ifempty" if is_pull else "iffull"
        ifc, block, crc = 0, 1, 0
        seen = set()
        for t in ops.replace(",", " ").split():
            t = t.lower()
            if t in seen:
                raise ValueError(f"'{t}' given twice")
            seen.add(t)
            if t == ifword:
                ifc = 1
            elif t == "block":
                block = 1
            elif t == "noblock":
                block = 0
            elif t == "crcclr":
                crc = 1
            else:
                raise ValueError(f"unknown {mnem} option '{t}' (expected {ifword}, block, noblock, crcclr)")
        if "block" in seen and "noblock" in seen:
            raise ValueError("both 'block' and 'noblock' given")
        return OP_PUSHPULL, (is_pull << 7) | (ifc << 6) | (block << 5) | (crc << 4)

    if mnem == "mov":
        parts = _commas(ops, 2, 2, mnem)
        dst = _lookup(MOV_DSTS, parts[0], "mov destination")
        src_t = parts[1].strip()
        op = 0
        if src_t.startswith("::"):
            op, src_t = 2, src_t[2:]
        elif src_t[:1] in ("~", "!"):
            op, src_t = 1, src_t[1:]
        src = _lookup(MOV_SRCS, src_t, "mov source")
        return OP_MOV, (dst << 5) | (op << 3) | src

    if mnem == "flag":
        toks = ops.replace(",", " ").split()
        if len(toks) < 2:
            raise ValueError("'flag' needs: flag set|clear|wait N")
        action = _lookup(FLAG_ACTIONS, toks[0], "flag action")
        idx = _num(" ".join(toks[1:]), symbols, 0, 7, "flag index")
        return OP_FLAG, (action << 5) | idx

    if mnem == "sync":
        toks = [t for t in re.split(r"[|,\s]+", ops) if t]
        if not toks:
            raise ValueError("'sync' needs at least one of phase, line, timeout, crc")
        bits = 0
        for t in toks:
            b = _lookup(SYNC_BITS, t, "sync item")
            if bits & b:
                raise ValueError(f"sync item '{t}' given twice")
            bits |= b
        return OP_FLAG, 0x80 | bits

    if mnem == "set":
        parts = _commas(ops, 2, 2, mnem)
        dst = _lookup(SET_DSTS, parts[0], "set destination")
        if dst == SET_DSTS["cond"]:
            key = parts[1].strip().lower()
            val = COND_SEL[key] if key in COND_SEL else _num(parts[1], symbols, 0, 7, "COND_SEL value")
        else:
            val = _num(parts[1], symbols, 0, 31, "set value")
        return OP_SET, (dst << 5) | val

    raise ValueError(f"unknown instruction '{mnem}'")


def encode(text, side_count=0, symbols=None):
    """Encode one instruction line (no label/comment) to a 16-bit word.
    Raises ValueError with a message on error."""
    if not 0 <= side_count <= 3:
        raise ValueError("side count must be 0..3")
    text = text.strip()
    if text.lower().startswith(".word"):
        return _num(text[5:], symbols, 0, 0xFFFF, ".word value")
    body, side_t, delay_t = _split_suffixes(text)
    if not body:
        raise ValueError("missing instruction")
    mnem, _, ops = body.partition(" ")
    mnem = mnem.lower()
    op, operand = _encode_body(mnem, ops, symbols or {})
    dbits = 5 - side_count
    dmax = (1 << dbits) - 1
    delay = 0
    if delay_t is not None:
        delay = eval_expr(delay_t, symbols)
        if not 0 <= delay <= dmax:
            raise ValueError(f"delay {delay} out of range 0..{dmax} (side_set {side_count})")
    side = 0
    if side_count == 0:
        if side_t is not None:
            raise ValueError("'side' used but .side_set is 0")
    else:
        if side_t is None:
            raise ValueError(f"side-set value required (.side_set {side_count}): add 'side V'")
        side = eval_expr(side_t, symbols)
        if not 0 <= side < (1 << side_count):
            raise ValueError(f"side value {side} out of range 0..{(1 << side_count) - 1}")
    ds = (side << dbits) | delay
    return (op << 13) | (ds << 8) | operand


# ------------------------------------------------------------ disassemble ---
def _disasm_body(op, x):
    """Canonical text for (op, operand) or None if the encoding is not one the
    assembler produces (reserved / don't-care bits set)."""
    if op == OP_JMP:
        cond, addr = x >> 5, x & 31
        return f"jmp {addr}" if cond == 0 else f"jmp {JMP_COND_NAMES[cond]}, {addr}"
    if op == OP_WAIT:
        pol, src, idx = x >> 7, (x >> 5) & 3, x & 31
        if src == 3:
            return f"wait {pol} cond" if idx == 0 else None
        if src == 2 and idx > 7 or idx > 15:
            return None
        return f"wait {pol} {WAIT_SRC_NAMES[src]} {idx}"
    if op in (OP_IN, OP_OUT):
        sel, cnt = x >> 5, x & 31
        names = IN_SRC_NAMES if op == OP_IN else OUT_DST_NAMES
        m = "in" if op == OP_IN else "out"
        if sel == 4 and op == OP_IN or sel == 7 and op == OP_OUT:
            return f"{m} {names[sel]}" if cnt == 1 else None
        return f"{m} {names[sel]}, {cnt or 32}"
    if op == OP_PUSHPULL:
        if x & 0xF:
            return None
        pull, ifc, block, crc = x >> 7, (x >> 6) & 1, (x >> 5) & 1, (x >> 4) & 1
        t = ["pull" if pull else "push"]
        if ifc:
            t.append("ifempty" if pull else "iffull")
        if not block:
            t.append("noblock")
        if crc:
            t.append("crcclr")
        return " ".join(t)
    if op == OP_MOV:
        dst, mop, src = x >> 5, (x >> 3) & 3, x & 7
        if mop == 3:
            return None
        if dst == 2 and mop == 0 and src == 2:
            return "nop"
        return f"mov {MOV_DST_NAMES[dst]}, {['', '~', '::'][mop]}{MOV_SRC_NAMES[src]}"
    if op == OP_FLAG:
        if x & 0x80:
            bits = x & 0x7F
            if bits & 0x70 or not bits:
                return None
            return "sync " + " | ".join(n for n, b in SYNC_BITS.items() if bits & b)
        action, idx = (x >> 5) & 3, x & 31
        if action == 3 or idx > 7:
            return None
        return f"flag {FLAG_ACTION_NAMES[action]} {idx}"
    if op == OP_SET:
        dst, data = x >> 5, x & 31
        if dst not in SET_DST_NAMES:
            return None
        if dst == SET_DSTS["cond"]:
            return f"set cond, {COND_SEL_NAMES[data]}" if data < 8 else None
        return f"set {SET_DST_NAMES[dst]}, {data}"
    return None


def disasm(word, side_count=0):
    """Disassemble one 16-bit word. Non-canonical encodings (reserved or
    don't-care bits set) come out as '.word 0xNNNN', which the assembler
    accepts, so encode(disasm(w, s), s) == w for every w."""
    word &= 0xFFFF
    op, ds, x = word >> 13, (word >> 8) & 31, word & 0xFF
    body = _disasm_body(op, x)
    if body is None:
        return f".word 0x{word:04x}"
    dbits = 5 - side_count
    delay = ds & ((1 << dbits) - 1)
    if side_count:
        body += f" side {ds >> dbits}"
    if delay:
        body += f" [{delay}]"
    return body


# ---------------------------------------------------------------- program ---
@dataclass
class Program:
    """Result of assembling one .pe file."""
    name: str = ""
    words: list = field(default_factory=list)
    origin: int = 0               # load address of words[0]
    origin_fixed: bool = False    # True if the source used .origin
    start: int = 0                # START_ADDR (absolute)
    wrap_bottom: int = 0          # absolute
    wrap_top: int = 0             # absolute
    side_count: int = 0
    fields: dict = field(default_factory=dict)   # explicit .config fields (encoded values)
    labels: dict = field(default_factory=dict)   # absolute addresses
    source_lines: list = field(default_factory=list)  # source line number per word

    def __len__(self):
        return len(self.words)

    def field_values(self):
        """All config fields (encoded) after applying wrap/start/side defaults."""
        f = dict(self.fields)
        f.setdefault("wrap_bottom", self.wrap_bottom)
        f.setdefault("wrap_top", self.wrap_top)
        f.setdefault("start_addr", self.start)
        f["side_count"] = self.side_count
        f.setdefault("clkdiv", 0x000100)
        return f

    @property
    def config(self):
        """{register index: 32-bit value}. Registers 0..9 always; X (10) and Y (11)
        only if set with .config x / .config y."""
        regs = {r: 0 for r in range(10)}
        for name, val in self.field_values().items():
            reg, lsb, width, _ = CONFIG_FIELDS[name]
            if reg in (REG_X, REG_Y):
                regs[reg] = val & M32
                continue
            regs[reg] |= (val & ((1 << width) - 1)) << lsb
        return regs

    def relocate(self, base):
        """Return a copy loaded at `base`: JMP targets, labels, wrap and start
        shifted by base - origin. A program with .origin cannot move."""
        if base == self.origin:
            return self
        if self.origin_fixed:
            raise AsmError(f"program '{self.name}' has a fixed .origin {self.origin}, cannot load at {base}")
        if not 0 <= base or base + len(self.words) > PROG_SIZE:
            raise AsmError(f"program '{self.name}' ({len(self.words)} words) does not fit at {base}")
        d = base - self.origin
        words = []
        for w in self.words:
            if w >> 13 == OP_JMP:
                w = (w & ~31) | ((w + d) & 31)
            words.append(w)
        fields = dict(self.fields)
        for k in ("wrap_bottom", "wrap_top", "start_addr"):
            if k in fields:
                fields[k] = (fields[k] + d) & 31
        return Program(self.name, words, base, False, (self.start + d) & 31,
                       (self.wrap_bottom + d) & 31, (self.wrap_top + d) & 31, self.side_count,
                       fields, {k: (v + d) & 31 for k, v in self.labels.items()},
                       list(self.source_lines))

    def to_dict(self):
        cfg = self.config
        return {
            "name": self.name, "origin": self.origin, "origin_fixed": self.origin_fixed,
            "length": len(self.words), "words": list(self.words),
            "start": self.start, "wrap_bottom": self.wrap_bottom, "wrap_top": self.wrap_top,
            "side_count": self.side_count, "fields": dict(self.fields),
            "labels": dict(self.labels),
            "config": {str(r): v for r, v in cfg.items()},
            "config_names": {REG_NAMES[r]: v for r, v in cfg.items()},
        }

    @classmethod
    def from_dict(cls, d):
        return cls(d.get("name", ""), list(d["words"]), d.get("origin", 0),
                   d.get("origin_fixed", False), d.get("start", d.get("origin", 0)),
                   d.get("wrap_bottom", d.get("origin", 0)),
                   d.get("wrap_top", d.get("origin", 0) + len(d["words"]) - 1),
                   d.get("side_count", 0), dict(d.get("fields", {})), dict(d.get("labels", {})))

    def listing(self):
        out = []
        for i, w in enumerate(self.words):
            a = self.origin + i
            labs = [k for k, v in self.labels.items() if v == a]
            mark = ("W>" if a == self.wrap_top else "  ") + ("<B" if a == self.wrap_bottom else "  ")
            for lab in labs:
                out.append(f"{lab}:")
            out.append(f"  {a:2d}: {w:04x} {mark}  {disasm(w, self.side_count)}")
        return "\n".join(out)

    def to_hex(self):
        lines = [f"// program {self.name or '?'}: origin {self.origin}, {len(self.words)} words, "
                 f"start {self.start}, wrap {self.wrap_bottom}..{self.wrap_top}, side_set {self.side_count}"]
        for r, v in self.config.items():
            lines.append(f"// cfg {r:2d} {REG_NAMES[r]:<9} = 0x{v:08x}")
        if self.origin:
            lines.append(f"@{self.origin:02x}")
        lines += [f"{w:04x}" for w in self.words]
        return "\n".join(lines) + "\n"

    def to_json(self):
        return json.dumps(self.to_dict(), indent=2) + "\n"

    def to_py(self):
        return ("# generated by peasm.py\nPROGRAM = " + repr(self.to_dict()) + "\n")


def _parse_config_value(name, text, symbols):
    reg, lsb, width, kind = CONFIG_FIELDS[name]
    t = text.strip()
    if kind == "clkdiv":
        v = eval_expr(t, symbols, allow_float=True)
        raw = int(round(v * 256))
        if not 0x100 <= raw <= 0xFFFFFF:
            raise ValueError(f"clkdiv {v} out of range 1.0..65535.996")
        return raw
    if kind == "cond" and t.lower() in COND_SEL:
        return COND_SEL[t.lower()]
    if kind == "crcsrc" and t.lower() in ("in", "out", "isr", "osr"):
        return 0 if t.lower() in ("in", "isr") else 1
    if kind == "bool" and t.lower() in ("true", "false", "on", "off", "yes", "no"):
        return 1 if t.lower() in ("true", "on", "yes") else 0
    v = eval_expr(t, symbols)
    if kind == "u32":
        if not -(1 << 31) <= v <= M32:
            raise ValueError(f"{name} {v} does not fit 32 bits")
        return v & M32
    if kind == "thresh":
        if not 1 <= v <= 32:
            raise ValueError(f"{name} {v} out of range 1..32")
        return v & 31
    if kind == "width":
        if not 1 <= v <= 32:
            raise ValueError(f"{name} {v} out of range 1..32")
        return v - 1
    hi = 5 if kind == "range0_5" else (1 << width) - 1
    if not 0 <= v <= hi:
        raise ValueError(f"{name} {v} out of range 0..{hi}")
    return v


_LABEL_RE = re.compile(r"^([A-Za-z_]\w*)\s*:(?!:)(.*)$")
_NAME_RE = re.compile(r"^[A-Za-z_]\w*$")


def assemble(source, filename=None):
    """Assemble source text into a Program. Raises AsmError."""
    lines = source.splitlines()
    name = ""
    origin, origin_fixed = 0, False
    side_count = None
    defines, labels = {}, {}
    insns = []               # (lineno, text)
    wrap_target = wrap = None
    start_expr = None
    configs = []             # (lineno, field, text)

    def err(msg, ln):
        return AsmError(msg, ln, filename)

    for ln, raw in enumerate(lines, 1):
        line = _strip_comment(raw).strip()
        while True:
            m = _LABEL_RE.match(line)
            if not m:
                break
            lab = m.group(1)
            if lab in labels or lab in defines:
                raise err(f"duplicate symbol '{lab}'", ln)
            labels[lab] = origin + len(insns)
            line = m.group(2).strip()
        if not line:
            continue
        if line.startswith("."):
            d, _, arg = line.partition(" ")
            d, arg = d.lower(), arg.strip()
            try:
                if d == ".program":
                    if not _NAME_RE.match(arg):
                        raise ValueError(".program needs a name")
                    if name:
                        raise ValueError("only one .program per file")
                    name = arg
                elif d == ".side_set":
                    v = _num(arg, defines, 0, 3, ".side_set count")
                    if side_count is not None and side_count != v:
                        raise ValueError("side-set count given twice with different values")
                    side_count = v
                elif d == ".origin":
                    if insns:
                        raise ValueError(".origin must come before the first instruction")
                    origin = _num(arg, defines, 0, PROG_SIZE - 1, ".origin")
                    origin_fixed = True
                    for k in labels:
                        labels[k] = origin
                elif d == ".wrap_target":
                    if arg:
                        raise ValueError(".wrap_target takes no operand")
                    if wrap_target is not None:
                        raise ValueError("duplicate .wrap_target")
                    wrap_target = origin + len(insns)
                elif d == ".wrap":
                    if arg:
                        raise ValueError(".wrap takes no operand")
                    if wrap is not None:
                        raise ValueError("duplicate .wrap")
                    if not insns:
                        raise ValueError(".wrap must follow an instruction")
                    wrap = origin + len(insns) - 1
                elif d == ".start":
                    start_expr = (ln, arg)
                elif d == ".define":
                    parts = arg.split(None, 1)
                    if len(parts) != 2 or not _NAME_RE.match(parts[0]):
                        raise ValueError(".define needs: .define NAME value")
                    if parts[0] in defines or parts[0] in labels:
                        raise ValueError(f"duplicate symbol '{parts[0]}'")
                    defines[parts[0]] = eval_expr(parts[1], defines)
                elif d == ".config":
                    if not arg:
                        raise ValueError(".config needs: .config FIELD value[, FIELD value ...]")
                    for item in arg.split(","):
                        fp = item.split(None, 1)
                        if len(fp) != 2:
                            raise ValueError(f"bad .config item '{item.strip()}' (expected FIELD value)")
                        fname = fp[0].lower()
                        fname = CONFIG_ALIASES.get(fname, fname)
                        if fname not in CONFIG_FIELDS:
                            raise ValueError(f"unknown config field '{fp[0]}' (known: {', '.join(sorted(CONFIG_FIELDS))})")
                        if fname == "side_count":
                            v = _num(fp[1], defines, 0, 3, "side_count")
                            if side_count is not None and side_count != v:
                                raise ValueError("side-set count given twice with different values")
                            side_count = v
                        else:
                            configs.append((ln, fname, fp[1]))
                elif d == ".word":
                    insns.append((ln, line))
                else:
                    raise ValueError(f"unknown directive '{d}'")
            except ValueError as e:
                raise err(str(e), ln) from None
            continue
        insns.append((ln, line))

    if origin + len(insns) > PROG_SIZE:
        raise err(f"program is {len(insns)} words at origin {origin}; does not fit "
                  f"{PROG_SIZE}-word program memory", insns[-1][0] if insns else None)

    side_count = side_count or 0
    symbols = dict(defines)
    symbols.update(labels)
    words = []
    for ln, text in insns:
        try:
            words.append(encode(text, side_count, symbols))
        except ValueError as e:
            raise err(str(e), ln) from None

    fields = {}
    for ln, fname, text in configs:
        try:
            fields[fname] = _parse_config_value(fname, text, symbols)
        except ValueError as e:
            raise err(str(e), ln) from None

    start = origin
    if start_expr is not None:
        try:
            start = _num(start_expr[1], symbols, 0, PROG_SIZE - 1, ".start address")
        except ValueError as e:
            raise err(str(e), start_expr[0]) from None
    last = origin + max(len(insns), 1) - 1
    prog = Program(name=name, words=words, origin=origin, origin_fixed=origin_fixed,
                   start=fields.get("start_addr", start),
                   wrap_bottom=fields.get("wrap_bottom", wrap_target if wrap_target is not None else origin),
                   wrap_top=fields.get("wrap_top", wrap if wrap is not None else last),
                   side_count=side_count, fields=fields, labels=labels,
                   source_lines=[ln for ln, _ in insns])
    return prog


def assemble_file(path):
    with open(path) as f:
        return assemble(f.read(), filename=path)


# -------------------------------------------------------------------- CLI ---
def main(argv=None):
    ap = argparse.ArgumentParser(description="Protocol engine assembler (docs/isa.md)")
    ap.add_argument("source", help="input .pe file")
    ap.add_argument("-o", "--output", help="output file (default: stdout)")
    ap.add_argument("--format", choices=["hex", "py", "json"],
                    help="output format (default: from -o extension, else hex)")
    ap.add_argument("-l", "--list", action="store_true", help="print a listing to stderr")
    a = ap.parse_args(argv)
    fmt = a.format
    if fmt is None:
        ext = (a.output or "").rsplit(".", 1)[-1].lower()
        fmt = {"json": "json", "py": "py"}.get(ext, "hex")
    try:
        prog = assemble_file(a.source)
    except AsmError as e:
        print(e, file=sys.stderr)
        return 1
    except OSError as e:
        print(f"peasm: {e}", file=sys.stderr)
        return 1
    text = {"hex": prog.to_hex, "py": prog.to_py, "json": prog.to_json}[fmt]()
    if a.list:
        print(prog.listing(), file=sys.stderr)
    if a.output:
        with open(a.output, "w") as f:
            f.write(text)
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
