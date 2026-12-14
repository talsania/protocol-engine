# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""pe_host - host-side helpers for the protocol engine SPI target port
(docs/isa.md section 3). Transport independent.

Frame builders return lists of byte values (command byte first, then data,
big-endian; read frames are padded with zeros so the caller clocks enough
bytes). Decoders take the bytes clocked in during that same frame.

    from pe_host import Host
    host = Host(transfer)            # transfer(bytes_out) -> bytes_in, same length
    host.load_program(0, peasm.assemble_file("sw/programs/uart_tx.pe"))
    host.start(0b0001)
    host.push(0, 0x55)
"""

try:
    from . import peasm  # type: ignore
except ImportError:  # pragma: no cover - used as a plain module from sw/
    import peasm

# ----------------------------------------------------------- commands -------
CMD_WRITE_PROG = 0x00
CMD_READ_PROG = 0x20
CMD_WRITE_CFG = 0x40
CMD_PUSH_TX = 0x80
CMD_POP_RX = 0xC0
CMD_READ_STATUS = 0xE0
CMD_READ_GPIO = 0xE1
CMD_CONTROL = 0xF0
CMD_WRITE_FLAGS = 0xF1

N_ENGINES = 4


def _check(name, v, lo, hi):
    if not isinstance(v, int) or not lo <= v <= hi:
        raise ValueError(f"{name} {v!r} out of range {lo}..{hi}")


def _be(value, n):
    return [(value >> (8 * (n - 1 - i))) & 0xFF for i in range(n)]


def write_prog(addr, word):
    _check("address", addr, 0, 31)
    _check("word", word, 0, 0xFFFF)
    return [CMD_WRITE_PROG + addr] + _be(word, 2)


def read_prog(addr):
    _check("address", addr, 0, 31)
    return [CMD_READ_PROG + addr, 0, 0]


def write_cfg(engine, reg, value):
    _check("engine", engine, 0, N_ENGINES - 1)
    _check("register", reg, 0, 15)
    return [CMD_WRITE_CFG + (engine << 4) + reg] + _be(value & 0xFFFFFFFF, 4)


def push_tx(engine, value):
    _check("engine", engine, 0, N_ENGINES - 1)
    return [CMD_PUSH_TX + engine] + _be(value & 0xFFFFFFFF, 4)


def pop_rx(engine):
    _check("engine", engine, 0, N_ENGINES - 1)
    return [CMD_POP_RX + engine, 0, 0, 0, 0]


def read_status():
    return [CMD_READ_STATUS, 0, 0, 0, 0]


def read_gpio():
    return [CMD_READ_GPIO, 0, 0]


def control(enable_mask, restart_mask=0):
    _check("enable mask", enable_mask, 0, 15)
    _check("restart mask", restart_mask, 0, 15)
    return [CMD_CONTROL, (restart_mask << 4) | enable_mask]


def write_flags(bits):
    _check("flags", bits, 0, 0xFF)
    return [CMD_WRITE_FLAGS, bits]


# ----------------------------------------------------------- decoders -------
def decode_value(resp, nbytes=None):
    """Big-endian value from the bytes after the command byte."""
    data = list(resp)[1:]
    if nbytes is not None:
        data = data[:nbytes]
    v = 0
    for b in data:
        v = (v << 8) | (b & 0xFF)
    return v


def decode_prog(resp):
    return decode_value(resp, 2)


def decode_word(resp):
    return decode_value(resp, 4)


def decode_gpio(resp):
    return decode_value(resp, 2)


def decode_status(resp_or_word):
    """STATUS word (int) or a read_status() response -> dict of masks and
    per-engine lists."""
    w = resp_or_word if isinstance(resp_or_word, int) else decode_word(resp_or_word)
    d = {
        "raw": w,
        "enabled": w & 0xF,
        "rx_not_empty": (w >> 4) & 0xF,
        "tx_full": (w >> 8) & 0xF,
        "stalled": (w >> 12) & 0xF,
        "flags": (w >> 16) & 0xFF,
        "timeout": (w >> 24) & 0xF,
    }
    d["engines"] = [{k: (d[k] >> e) & 1 for k in
                     ("enabled", "rx_not_empty", "tx_full", "stalled", "timeout")}
                    for e in range(N_ENGINES)]
    return d


def encode_status(enabled=0, rx_not_empty=0, tx_full=0, stalled=0, flags=0, timeout=0):
    """Inverse of decode_status (useful for fakes/tests)."""
    return ((enabled & 0xF) | (rx_not_empty & 0xF) << 4 | (tx_full & 0xF) << 8
            | (stalled & 0xF) << 12 | (flags & 0xFF) << 16 | (timeout & 0xF) << 24)


# ----------------------------------------------------------- Host -----------
def _as_program(p):
    if isinstance(p, peasm.Program):
        return p
    if isinstance(p, dict):
        return peasm.Program.from_dict(p)
    if isinstance(p, str):
        return peasm.assemble(p)
    raise TypeError("expected a peasm.Program, its to_dict() form, or source text")


class Host:
    """High-level host driver over a full-duplex transfer(bytes) -> bytes callable."""

    def __init__(self, transfer):
        self._transfer = transfer
        self.enable_mask = 0

    def xfer(self, frame):
        out = bytes(frame)
        inp = self._transfer(out)
        inp = bytes(inp) if inp is not None else bytes(len(out))
        if len(inp) != len(out):
            raise IOError(f"transfer returned {len(inp)} bytes for a {len(out)}-byte frame")
        return inp

    # raw commands
    def write_prog(self, addr, word):
        self.xfer(write_prog(addr, word))

    def read_prog(self, addr):
        return decode_prog(self.xfer(read_prog(addr)))

    def write_cfg(self, engine, reg, value):
        self.xfer(write_cfg(engine, reg, value))

    def push(self, engine, value):
        self.xfer(push_tx(engine, value))

    def pop(self, engine):
        return decode_word(self.xfer(pop_rx(engine)))

    def status(self):
        return decode_status(self.xfer(read_status()))

    def gpio(self):
        return decode_gpio(self.xfer(read_gpio()))

    def control(self, enable_mask, restart_mask=0):
        self.xfer(control(enable_mask, restart_mask))
        self.enable_mask = enable_mask

    def write_flags(self, bits):
        self.xfer(write_flags(bits))

    # high level
    def load_program(self, engine, assembled, base=None):
        """Disable `engine`, write the program words and the engine's config
        registers (CLKDIV..TIMER, plus X/Y if the program sets them).
        base: load address; default (None) is the program's origin (0 unless
        .origin). A program without .origin is relocated to `base`.
        The engine is left disabled: call start()."""
        _check("engine", engine, 0, N_ENGINES - 1)
        prog = _as_program(assembled)
        if base is not None:
            prog = prog.relocate(base)
        if self.enable_mask & (1 << engine):
            self.control(self.enable_mask & ~(1 << engine))
        for i, w in enumerate(prog.words):
            self.write_prog(prog.origin + i, w)
        for reg, val in sorted(prog.config.items()):
            self.write_cfg(engine, int(reg), val)
        return prog

    def start(self, mask):
        """Restart and enable the engines in mask (others keep their state)."""
        self.control(self.enable_mask | mask, mask)

    def stop(self, mask):
        self.control(self.enable_mask & ~mask)

    def restart(self, mask):
        self.control(self.enable_mask, mask)
