# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""Reusable cocotb test library for the tt_um_talsania_protocol_engine ASIC.

This module knows only the pin map of docs/isa.md (sections 2 and 3); it has no
dependency on the RTL internals, so it works against the real design and against
any stand-in that uses the same Tiny Tapeout port names.

Timing model
------------
A single resolver coroutine (started by :meth:`Board.start`) runs on every
*falling* edge of ``clk``. Each run:

1. snapshots the DUT outputs (``uo_out``, ``uio_out``, ``uio_oe``);
2. resolves every bidirectional line (DUT driver, external drivers, pulls)
   and the GPIO 8..11 input bits, then writes ``uio_in`` / ``ui_in``;
3. runs monitors (e.g. :class:`PinRecorder`) and wakes waiting models.

All input changes requested by models (:meth:`Board.drive`,
:meth:`Board.set_host_bits`) are therefore *pending* until the next falling
clock edge. Inputs change half a clock away from the DUT's sampling edge, so
there are no races, and every model sees the same, consistent line levels.
Models react within the time step they are woken, so a model's response appears
on the pins exactly one clock after the change it reacts to. Protocols driven
by the DUT should therefore keep every phase at least 2 clocks long.

GPIO numbering (docs/isa.md section 1)
--------------------------------------
* GPIO 0..7   = ``uio[7:0]`` (bidirectional)
* GPIO 8..11  = input ``ui_in[7:4]``, output ``uo_out[7:4]`` (split pins).
  :meth:`Board.level` returns the DUT *output* (``uo_out``), which is what an
  external device listening to the pin sees; :meth:`Board.input_level` returns
  the resolved ``ui_in`` bit; :meth:`Board.drive` drives the ``ui_in`` bit.
* GPIO 12..15 = unconnected: read as 0, drives are ignored.

Typical use::

    board = Board(dut)
    board.start()                 # starts the 60 MHz clock and the resolver
    await board.reset()
    host = HostSPI(board)
    await host.write_prog(0, [0xE081, 0x0000])
    sink = UartSink(board, gpio=8, baud=1_000_000)
"""

from __future__ import annotations

import collections
from dataclasses import dataclass, field
from typing import Callable, Iterable, Sequence

import cocotb
from cocotb.clock import Clock
from cocotb.queue import Queue
from cocotb.triggers import Event, FallingEdge, Timer, with_timeout
from cocotb.utils import get_sim_time

__all__ = [
    "CLK_PERIOD_NS",
    "CFG",
    "Board",
    "HostSPI",
    "decode_status",
    "UartSink",
    "UartSource",
    "SpiSlave",
    "I2cTarget",
    "PinRecorder",
    "UsbLsNrziDecoder",
    "NrziPacket",
    "nrzi_encode",
    "bytes_to_bits_lsb",
    "bits_to_bytes_lsb",
]

#: Nominal clock period of the design (60 MHz).
CLK_PERIOD_NS = 1000.0 / 60.0

#: Engine configuration register numbers (docs/isa.md section 4).
CFG = {
    "CLKDIV": 0,
    "PINCTRL": 1,
    "EXECCTRL": 2,
    "SHIFTCTRL": 3,
    "LINECTRL": 4,
    "CRC_POLY": 5,
    "CRC_INIT": 6,
    "CRC_CHECK": 7,
    "CRC_CTRL": 8,
    "TIMER": 9,
    "X": 10,
    "Y": 11,
}

PULL_UP = "up"
PULL_DOWN = "down"
PULL_FLOAT = "float"
_PULLS = (PULL_UP, PULL_DOWN, PULL_FLOAT)

N_GPIO = 16
_N_PHYS = 12  # GPIO 0..11 exist on pins


def _now_ns() -> float:
    return get_sim_time("ns")


async def _sleep_until(t_ns: float) -> None:
    """Wait until absolute simulation time ``t_ns`` (no-op if already past)."""
    dt = t_ns - _now_ns()
    if dt > 0:
        await Timer(dt, "ns", round_mode="round")


def _read_bits(value) -> tuple[int, int]:
    """Convert a cocotb LogicArray to (int value with X/Z as 0, mask of X/Z bits)."""
    try:
        if value.is_resolvable:
            return int(value.to_unsigned()), 0
    except AttributeError:  # plain int or older types
        try:
            return int(value), 0
        except (TypeError, ValueError):
            pass
    s = str(value)
    v = 0
    x = 0
    for ch in s:
        v <<= 1
        x <<= 1
        if ch == "1":
            v |= 1
        elif ch != "0":
            x |= 1
    return v, x


def _bit(v) -> int | None:
    if v is None:
        return None
    return 1 if v else 0


class _Waiter:
    __slots__ = ("pred", "event", "deadline", "result")

    def __init__(self, pred, deadline):
        self.pred = pred
        self.event = Event()
        self.deadline = deadline
        self.result = False


# ---------------------------------------------------------------------------
# Board
# ---------------------------------------------------------------------------


class Board:
    """Owns every DUT input and resolves the bidirectional GPIO lines.

    Args:
        dut: the cocotb handle of the ``tb`` module (clk, rst_n, ena, ui_in,
            uio_in, uo_out, uio_out, uio_oe).
        clk_period_ns: clock period used by :meth:`start` (default 60 MHz).
        pulls: optional ``{gpio: "up" | "down" | "float"}`` overrides for
            GPIO 0..11. Floating lines read as 0.
        default_pull_uio: pull for GPIO 0..7 when not overridden (default
            ``"up"``, like an open-drain bus with pull-ups).
        default_pull_in: pull for the GPIO 8..11 inputs when nothing drives
            them (default ``"down"``, so ``ui_in[7:4]`` idles at 0).
        strict: if True, a contention raises AssertionError in the resolver
            (which fails the test); otherwise it is logged and counted in
            :attr:`contention_errors` (check with :meth:`assert_no_contention`).

    Line resolution, per GPIO 0..7 and every clock:
        participants are the DUT (when ``uio_oe[i] = 1``, value ``uio_out[i]``)
        and every external driver registered with :meth:`drive`. If anyone
        drives 0 the line is 0 (wired-AND); else if anyone drives 1 push-pull
        the line is 1; else the pull decides. Driving 1 with
        ``open_drain=True`` means "released". A push-pull 1 (DUT or external)
        together with any 0 is a *contention* error. GPIO 8..11 inputs are
        resolved the same way among external drivers only.
    """

    def __init__(
        self,
        dut,
        clk_period_ns: float = CLK_PERIOD_NS,
        pulls: dict[int, str] | None = None,
        default_pull_uio: str = PULL_UP,
        default_pull_in: str = PULL_DOWN,
        strict: bool = False,
    ):
        self.dut = dut
        self.log = dut._log
        self.clk_period_ns = clk_period_ns
        self.strict = strict
        self.pulls = [default_pull_uio] * 8 + [default_pull_in] * 4
        for g, p in (pulls or {}).items():
            self.set_pull(g, p)
        # owner -> (value, open_drain) per physical GPIO 0..11
        self._drivers: list[dict] = [dict() for _ in range(_N_PHYS)]
        # host SPI bits ui_in[3:0], pending until next resolve: SCK=0, CS_N=1, MOSI=0
        self._host_bits = 0b0010
        self._levels = [0] * N_GPIO  # what an external device sees
        self._in_levels = [0] * N_GPIO  # resolved inputs (GPIO 8..11: ui_in bits)
        #: DUT output snapshots from the last resolve.
        self.uo_out = 0
        self.uio_out = 0
        self.uio_oe = 0
        #: Last values written to the DUT inputs.
        self.ui_in = None
        self.uio_in = None
        #: Number of resolves (falling clock edges) since start().
        self.cycle = 0
        self._waiters: list[_Waiter] = []
        self._monitors: list[Callable[["Board"], None]] = []
        self._wires: list[tuple[int, int, bool, object]] = []
        self._contending: set[int] = set()
        #: Number of contention onsets seen.
        self.contention_errors = 0
        #: ``(time_ns, gpio, push-pull-high drivers, low drivers)`` per onset.
        self.contention_log: list[tuple] = []
        self._task = None
        self._clock = None
        # Make every input defined right away (no X before the first clock).
        dut.ena.value = 1
        dut.rst_n.value = 0
        self._apply_inputs(*self._compute_inputs(0, 0, 0, 0))

    # -- configuration -----------------------------------------------------

    def set_pull(self, gpio: int, pull: str) -> None:
        """Set the pull of GPIO ``gpio`` (0..11) to "up", "down" or "float"."""
        if pull not in _PULLS:
            raise ValueError(f"pull must be one of {_PULLS}")
        if not 0 <= gpio < _N_PHYS:
            raise ValueError("pulls exist only for GPIO 0..11")
        self.pulls[gpio] = pull

    # -- start / reset -----------------------------------------------------

    def start(self, clock: bool = True) -> None:
        """Start the resolver coroutine (and the clock unless ``clock=False``)."""
        if clock and self._clock is None:
            ps = int(round(self.clk_period_ns * 1000))
            self._clock = Clock(self.dut.clk, ps, unit="ps", period_high=ps // 2)
            self._clock.start()
        if self._task is None:
            self._task = cocotb.start_soon(self._run())

    def stop(self) -> None:
        """Stop the resolver (and the clock, if started by :meth:`start`)."""
        if self._task is not None:
            self._task.cancel()
            self._task = None
        if self._clock is not None:
            self._clock.stop()
            self._clock = None

    async def reset(self, cycles: int = 10) -> None:
        """Hold ``rst_n`` low for ``cycles`` clocks (ena = 1), then release it.

        Returns one clock after the release. Drivers and pulls are kept.
        """
        self.dut.ena.value = 1
        self.dut.rst_n.value = 0
        await self.cycles(cycles)
        self.dut.rst_n.value = 1
        await self.cycles(1)

    # -- driving -----------------------------------------------------------

    def drive(self, gpio: int, value, owner: object = "ext", open_drain: bool = False) -> None:
        """Drive GPIO ``gpio`` from an external model (applied at the next clock).

        ``value`` is 0, 1 or None (release). With ``open_drain=True`` a 1 is the
        same as releasing the line (only 0 pulls). Each ``owner`` has its own
        driver, so several models may share a line. GPIO 8..11 drive the
        ``ui_in[7:4]`` input bits. GPIO 12..15 are ignored.
        """
        if not 0 <= gpio < N_GPIO:
            raise ValueError(f"bad gpio {gpio}")
        if gpio >= _N_PHYS:
            return
        v = _bit(value)
        if v is None or (open_drain and v == 1):
            self._drivers[gpio].pop(owner, None)
        else:
            self._drivers[gpio][owner] = (v, open_drain)

    def release(self, gpio: int, owner: object = "ext") -> None:
        """Remove ``owner``'s driver from ``gpio``."""
        self.drive(gpio, None, owner)

    def release_all(self, owner: object) -> None:
        """Remove every driver that belongs to ``owner``."""
        for d in self._drivers:
            d.pop(owner, None)

    def connect(self, src_gpio: int, dst_gpio: int, invert: bool = False) -> None:
        """Wire the level of ``src_gpio`` into ``dst_gpio`` (one clock later).

        Example: ``connect(8, 8)`` loops GPIO 8's output (uo_out[4]) back to its
        input (ui_in[4]). The wire is a push-pull external driver.
        """
        self._wires.append((src_gpio, dst_gpio, invert, ("wire", src_gpio, dst_gpio)))

    def disconnect_all(self) -> None:
        """Remove every wire created with :meth:`connect`."""
        for _s, d, _i, owner in self._wires:
            self.release(d, owner)
        self._wires.clear()

    def set_host_bits(self, sck: int | None = None, cs_n: int | None = None,
                      mosi: int | None = None, spare: int | None = None) -> None:
        """Set host SPI input bits ui_in[3:0] (applied at the next clock).

        Kept in a shadow independent of the GPIO 8..11 inputs, so HostSPI and
        the GPIO models never clobber each other.
        """
        for bit, v in ((0, sck), (1, cs_n), (2, mosi), (3, spare)):
            if v is not None:
                self._host_bits = (self._host_bits & ~(1 << bit)) | ((1 if v else 0) << bit)

    # -- reading -----------------------------------------------------------

    def level(self, gpio: int) -> int:
        """Line level of GPIO ``gpio`` as of the last clock (see module docs)."""
        return self._levels[gpio]

    def input_level(self, gpio: int) -> int:
        """Resolved input level fed to the DUT (GPIO 8..11: ui_in[gpio-4])."""
        return self._in_levels[gpio]

    def levels(self) -> int:
        """All 16 GPIO levels (as :meth:`level`) packed into an int, bit g = GPIO g."""
        v = 0
        for g in range(N_GPIO):
            v |= self._levels[g] << g
        return v

    def uo_bit(self, bit: int) -> int:
        """Bit ``bit`` of the last uo_out snapshot."""
        return (self.uo_out >> bit) & 1

    @property
    def miso(self) -> int:
        """HOST_MISO (uo_out[0])."""
        return self.uo_out & 1

    @property
    def host_irq(self) -> int:
        """HOST_IRQ (uo_out[1])."""
        return (self.uo_out >> 1) & 1

    @property
    def e0_running(self) -> int:
        """uo_out[2]: E0 enabled and running (not stalled)."""
        return (self.uo_out >> 2) & 1

    @property
    def any_stalled(self) -> int:
        """uo_out[3]: any enabled engine stalled."""
        return (self.uo_out >> 3) & 1

    def assert_no_contention(self) -> None:
        """Raise AssertionError if any contention was seen since start."""
        assert self.contention_errors == 0, f"bus contention: {self.contention_log[:10]}"

    def now_ns(self) -> float:
        """Current simulation time in ns."""
        return _now_ns()

    # -- waiting -----------------------------------------------------------

    async def wait_until(self, pred: Callable[[], bool], timeout_cycles: int | None = None) -> bool:
        """Wait until ``pred()`` is true, evaluated once after every clock resolve.

        ``pred`` is also checked immediately. Returns True when it became true,
        False on timeout. ``pred`` may keep state (it is called exactly once per
        clock while waiting).
        """
        if pred():
            return True
        deadline = None if timeout_cycles is None else self.cycle + timeout_cycles
        w = _Waiter(pred, deadline)
        self._waiters.append(w)
        await w.event.wait()
        return w.result

    async def cycles(self, n: int = 1) -> None:
        """Wait ``n`` clock resolves (falling edges). ``n <= 0`` returns at once."""
        if n <= 0:
            return
        target = self.cycle + n
        await self.wait_until(lambda: self.cycle >= target)

    async def wait_level(self, gpio: int, value: int, timeout_cycles: int | None = None) -> bool:
        """Wait until GPIO ``gpio`` (as :meth:`level`) equals ``value``."""
        value = 1 if value else 0
        return await self.wait_until(lambda: self._levels[gpio] == value, timeout_cycles)

    async def wait_edge(self, gpio: int, rising: bool = True, timeout_cycles: int | None = None) -> bool:
        """Wait for a transition of ``gpio`` to 1 (``rising``) or to 0."""
        target = 1 if rising else 0
        state = [self._levels[gpio]]

        def pred():
            cur = self._levels[gpio]
            hit = state[0] != target and cur == target
            state[0] = cur
            return hit

        return await self.wait_until(pred, timeout_cycles)

    async def wait_change(self, gpios: Sequence[int], timeout_cycles: int | None = None) -> bool:
        """Wait until any GPIO in ``gpios`` differs from its level at call time."""
        snap = [self._levels[g] for g in gpios]
        return await self.wait_until(
            lambda: any(self._levels[g] != s for g, s in zip(gpios, snap)), timeout_cycles
        )

    def add_monitor(self, fn: Callable[["Board"], None]) -> None:
        """Call ``fn(board)`` after every resolve (before waiters are woken)."""
        self._monitors.append(fn)

    def remove_monitor(self, fn) -> None:
        """Remove a monitor added with :meth:`add_monitor`."""
        if fn in self._monitors:
            self._monitors.remove(fn)

    # -- resolver ----------------------------------------------------------

    def _line(self, gpio: int, dut_drv: int | None) -> int:
        lows = []
        highs = []
        if dut_drv is not None:
            (lows if dut_drv == 0 else highs).append("DUT")
        for owner, (v, od) in self._drivers[gpio].items():
            if v == 0:
                lows.append(owner)
            elif not od:
                highs.append(owner)
        if lows and highs:
            if gpio not in self._contending:
                self._contending.add(gpio)
                self.contention_errors += 1
                entry = (_now_ns(), gpio, tuple(map(str, highs)), tuple(map(str, lows)))
                self.contention_log.append(entry)
                msg = f"contention on GPIO {gpio} at {entry[0]:.1f} ns: high={entry[2]} low={entry[3]}"
                self.log.error(msg)
                if self.strict:
                    raise AssertionError(msg)
        else:
            self._contending.discard(gpio)
        if lows:
            return 0
        if highs:
            return 1
        return 1 if self.pulls[gpio] == PULL_UP else 0

    def _compute_inputs(self, oe, oe_x, out, out_x):
        uio_in = 0
        for g in range(8):
            m = 1 << g
            dut_drv = None
            if not ((oe_x | out_x) & m) and (oe & m):
                dut_drv = 1 if out & m else 0
            lvl = self._line(g, dut_drv)
            self._levels[g] = lvl
            self._in_levels[g] = lvl
            uio_in |= lvl << g
        ui_hi = 0
        for g in range(8, 12):
            lvl = self._line(g, None)
            self._in_levels[g] = lvl
            ui_hi |= lvl << (g - 4)
        return uio_in, ui_hi | (self._host_bits & 0xF)

    def _apply_inputs(self, uio_in, ui_in):
        if uio_in != self.uio_in:
            self.dut.uio_in.value = uio_in
            self.uio_in = uio_in
        if ui_in != self.ui_in:
            self.dut.ui_in.value = ui_in
            self.ui_in = ui_in

    def _resolve(self) -> None:
        dut = self.dut
        oe, oe_x = _read_bits(dut.uio_oe.value)
        out, out_x = _read_bits(dut.uio_out.value)
        uo, _ = _read_bits(dut.uo_out.value)
        self.uio_oe, self.uio_out, self.uo_out = oe, out, uo
        self.cycle += 1
        self._apply_inputs(*self._compute_inputs(oe, oe_x, out, out_x))
        for g in range(8, 12):
            self._levels[g] = (uo >> (g - 4)) & 1
        for src, dst, inv, owner in self._wires:
            self.drive(dst, self._levels[src] ^ (1 if inv else 0), owner)
        for fn in list(self._monitors):
            fn(self)
        if self._waiters:
            keep = []
            for w in self._waiters:
                if w.pred():
                    w.result = True
                    w.event.set()
                elif w.deadline is not None and self.cycle >= w.deadline:
                    w.result = False
                    w.event.set()
                else:
                    keep.append(w)
            self._waiters = keep

    async def _run(self) -> None:
        clk = self.dut.clk
        while True:
            await FallingEdge(clk)
            self._resolve()


# ---------------------------------------------------------------------------
# Host SPI master
# ---------------------------------------------------------------------------


def decode_status(word: int) -> dict:
    """Decode the 32-bit STATUS word (docs/isa.md section 3) into a dict of masks."""
    return {
        "raw": word,
        "enabled": word & 0xF,
        "rx_not_empty": (word >> 4) & 0xF,
        "tx_full": (word >> 8) & 0xF,
        "stalled": (word >> 12) & 0xF,
        "flags": (word >> 16) & 0xFF,
        "timeout": (word >> 24) & 0xF,
        "reserved": (word >> 28) & 0xF,
    }


class HostSPI:
    """Bit-banged SPI mode 0 master on the host port (docs/isa.md section 3).

    Pins: ui_in[0] = SCK, ui_in[1] = CS_N, ui_in[2] = MOSI, uo_out[0] = MISO.

    Args:
        board: the :class:`Board`.
        half_period: SCK half period in clk cycles (default 4: SCK = clk/8,
            the fastest the spec allows).
        cs_setup: clocks between CS_N falling and the first SCK edge
            (default ``half_period``).
        cs_gap: clocks CS_N stays high after a frame (default ``2*half_period``).

    MOSI changes together with SCK falling; MISO is sampled at the moment SCK
    rises on the pin (from the uo_out snapshot taken at that same clock edge,
    i.e. before the DUT has seen the rising edge), like a real mode 0 master.
    """

    def __init__(self, board: Board, half_period: int = 4, cs_setup: int | None = None,
                 cs_gap: int | None = None):
        if half_period < 1:
            raise ValueError("half_period must be >= 1")
        self.board = board
        self.half_period = half_period
        self.cs_setup = half_period if cs_setup is None else cs_setup
        self.cs_gap = 2 * half_period if cs_gap is None else cs_gap
        self.frames = 0
        board.set_host_bits(sck=0, cs_n=1, mosi=0)

    async def transfer(self, data: bytes | Sequence[int]) -> bytes:
        """One CS frame, full duplex: send ``data``, return the bytes read."""
        b = self.board
        h = self.half_period
        out = bytearray()
        b.set_host_bits(cs_n=0, sck=0, mosi=0)
        await b.cycles(self.cs_setup)
        for byte in bytes(data):
            rx = 0
            for i in range(7, -1, -1):
                b.set_host_bits(sck=0, mosi=(byte >> i) & 1)
                await b.cycles(h)
                b.set_host_bits(sck=1)
                await b.cycles(1)  # SCK rises on the pin at this resolve
                rx = (rx << 1) | b.miso  # snapshot taken at that same edge
                await b.cycles(h - 1)
            out.append(rx)
        b.set_host_bits(sck=0)
        await b.cycles(h)
        b.set_host_bits(cs_n=1, mosi=0)
        await b.cycles(self.cs_gap)
        self.frames += 1
        return bytes(out)

    # -- commands ----------------------------------------------------------

    async def write_prog(self, addr: int, words: int | Iterable[int]) -> None:
        """Write program word(s) starting at ``addr`` (one 0x00+a frame per word)."""
        if isinstance(words, int):
            words = [words]
        for i, w in enumerate(words):
            a = (addr + i) & 31
            await self.transfer([0x00 | a, (w >> 8) & 0xFF, w & 0xFF])

    async def read_prog(self, addr: int) -> int:
        """Read program word ``addr`` (0x20+a)."""
        r = await self.transfer([0x20 | (addr & 31), 0, 0])
        return (r[1] << 8) | r[2]

    async def read_prog_block(self, addr: int = 0, count: int = 32) -> list[int]:
        """Read ``count`` consecutive program words."""
        return [await self.read_prog((addr + i) & 31) for i in range(count)]

    async def write_cfg(self, engine: int, reg: int | str, value: int) -> None:
        """Write engine ``engine`` config register ``reg`` (number or CFG name)."""
        if isinstance(reg, str):
            reg = CFG[reg.upper()]
        cmd = 0x40 | ((engine & 3) << 4) | (reg & 15)
        await self.transfer([cmd] + list((value & 0xFFFFFFFF).to_bytes(4, "big")))

    async def push_tx(self, engine: int, word: int) -> None:
        """Push a 32-bit word into engine ``engine``'s TX FIFO (0x80+e)."""
        await self.transfer([0x80 | (engine & 3)] + list((word & 0xFFFFFFFF).to_bytes(4, "big")))

    async def push_tx_wait(self, engine: int, word: int, poll_cycles: int = 200,
                           max_polls: int = 10000) -> None:
        """Wait until engine ``engine``'s TX FIFO has room (STATUS tx_full), then push.

        The FIFOs are only 2 words deep, so anything that queues more than two
        words has to use this (or poll STATUS itself)."""
        for _ in range(max_polls):
            if not (await self.read_status())["tx_full"] >> (engine & 3) & 1:
                await self.push_tx(engine, word)
                return
            await self.board.cycles(poll_cycles)
        raise AssertionError(f"TX FIFO {engine} stayed full")

    async def pop_rx(self, engine: int) -> int:
        """Pop a word from engine ``engine``'s RX FIFO (0xC0+e); 0 if empty."""
        r = await self.transfer([0xC0 | (engine & 3), 0, 0, 0, 0])
        return int.from_bytes(r[1:5], "big")

    async def read_status_word(self) -> int:
        """Read the raw 32-bit STATUS word (0xE0)."""
        r = await self.transfer([0xE0, 0, 0, 0, 0])
        return int.from_bytes(r[1:5], "big")

    async def read_status(self) -> dict:
        """Read STATUS and decode it (see :func:`decode_status`)."""
        return decode_status(await self.read_status_word())

    async def read_gpio(self) -> int:
        """Read the synchronised GPIO input levels [15:0] (0xE1)."""
        r = await self.transfer([0xE1, 0, 0])
        return (r[1] << 8) | r[2]

    async def control(self, enable_mask: int, restart_mask: int = 0) -> None:
        """CONTROL (0xF0): [3:0] engine enable, [7:4] one-shot restart."""
        await self.transfer([0xF0, (enable_mask & 0xF) | ((restart_mask & 0xF) << 4)])

    async def write_flags(self, flags: int) -> None:
        """Write the 8 host flag bits (0xF1): 1 = set, 0 = clear."""
        await self.transfer([0xF1, flags & 0xFF])

    async def load(self, program: Sequence[int], configs: dict | None = None,
                   base: int = 0, enable_mask: int | None = None) -> None:
        """Load a program and configs, then optionally restart + enable engines.

        ``configs`` is ``{engine: {reg: value}}`` (reg as number or CFG name).
        Engines are disabled first. If ``enable_mask`` is given, every engine in
        it is restarted and enabled with one CONTROL write.
        """
        await self.control(0, 0)
        await self.write_prog(base, program)
        for e, regs in (configs or {}).items():
            for r, v in regs.items():
                await self.write_cfg(e, r, v)
        if enable_mask is not None:
            await self.control(enable_mask, enable_mask)


# ---------------------------------------------------------------------------
# Protocol models
# ---------------------------------------------------------------------------


class _Model:
    """Base class: starts ``_run()`` as a cocotb task on construction."""

    def __init__(self, board: Board, name: str | None = None):
        self.board = board
        self.name = name or f"{type(self).__name__}@{id(self):x}"
        self._task = cocotb.start_soon(self._run())

    async def _run(self):  # pragma: no cover - overridden
        raise NotImplementedError

    def stop(self) -> None:
        """Stop the model and release every line it drives."""
        if self._task is not None:
            self._task.cancel()
            self._task = None
        self.board.release_all(self)

    def __str__(self):
        return self.name


class UartSink(_Model):
    """8N1 UART receiver on GPIO ``gpio`` (watches :meth:`Board.level`).

    Detects the start bit's falling edge, samples every bit at its middle and
    checks the stop bit. Received bytes go to :attr:`data` (bytearray) and to
    :attr:`queue`; bad stop bits increment :attr:`framing_errors` and are
    listed in :attr:`errors` as ``(time_ns, byte)`` (the byte is still stored
    in :attr:`data`). A start bit that is gone at mid-bit is ignored as a glitch.
    """

    def __init__(self, board: Board, gpio: int, baud: float, invert: bool = False,
                 name: str | None = None):
        self.gpio = gpio
        self.baud = baud
        self.invert = invert
        self.data = bytearray()
        self.times: list[float] = []
        self.queue: Queue = Queue()
        self.framing_errors = 0
        self.errors: list[tuple[float, int]] = []
        self.glitches = 0
        super().__init__(board, name)

    @property
    def bit_ns(self) -> float:
        return 1e9 / self.baud

    async def _run(self):
        b = self.board
        g = self.gpio
        inv = 1 if self.invert else 0
        while True:
            await b.wait_level(g, 1 ^ inv)  # idle
            await b.wait_level(g, 0 ^ inv)  # start edge
            t0 = _now_ns()
            bit = self.bit_ns
            await _sleep_until(t0 + bit / 2)
            if b.level(g) ^ inv != 0:
                self.glitches += 1
                continue
            v = 0
            for i in range(8):
                await _sleep_until(t0 + bit * (1.5 + i))
                v |= ((b.level(g) ^ inv) & 1) << i
            await _sleep_until(t0 + bit * 9.5)
            if (b.level(g) ^ inv) != 1:
                self.framing_errors += 1
                self.errors.append((t0, v))
                b.log.warning(f"{self.name}: framing error, byte 0x{v:02x} at {t0:.0f} ns")
            self.data.append(v)
            self.times.append(t0)
            self.queue.put_nowait(v)

    async def recv(self, n: int = 1, timeout_ns: float | None = None) -> bytes:
        """Return the next ``n`` received bytes (raises SimTimeoutError on timeout)."""
        out = bytearray()
        for _ in range(n):
            if timeout_ns is None:
                out.append(await self.queue.get())
            else:
                out.append(await with_timeout(self.queue.get(), timeout_ns, "ns", round_mode="round"))
        return bytes(out)

    def clear(self) -> None:
        """Forget received bytes and errors."""
        self.data.clear()
        self.times.clear()
        self.errors.clear()
        self.framing_errors = 0
        while not self.queue.empty():
            self.queue.get_nowait()


class UartSource(_Model):
    """8N1 UART transmitter driving GPIO ``gpio`` (push-pull, idle high).

    The line idles high for two bit times after construction before the first
    byte goes out. Use :meth:`send` (waits until sent) or :meth:`send_nowait`. Bit edges are
    applied at the next clock after their ideal time (1 clock quantisation,
    no accumulated drift). ``stop_bits`` may be fractional/greater than 1;
    ``gap_bits`` adds idle time between bytes.
    """

    def __init__(self, board: Board, gpio: int, baud: float, invert: bool = False,
                 stop_bits: float = 1, gap_bits: float = 0, name: str | None = None):
        self.gpio = gpio
        self.baud = baud
        self.invert = invert
        self.stop_bits = stop_bits
        self.gap_bits = gap_bits
        self.sent = bytearray()
        self._q: Queue = Queue()
        self._pending = 0
        self._idle = Event()
        self._idle.set()
        super().__init__(board, name)
        self._set(1)

    def _set(self, v: int) -> None:
        self.board.drive(self.gpio, v ^ (1 if self.invert else 0), self)

    async def _run(self):
        # idle high for two bit times first, so a receiver sees a clean start edge
        # even when the line was low (e.g. a pulled-down GPIO 8..11 input)
        await _sleep_until(_now_ns() + 2e9 / self.baud)
        while True:
            item = await self._q.get()
            byte, bad_stop = item
            await self._tx(byte, bad_stop)
            self.sent.append(byte)
            self._pending -= 1
            if self._pending == 0:
                self._idle.set()

    async def _tx(self, byte: int, bad_stop: bool) -> None:
        bit = 1e9 / self.baud
        t0 = _now_ns()
        self._set(0)
        for i in range(8):
            await _sleep_until(t0 + bit * (1 + i))
            self._set((byte >> i) & 1)
        await _sleep_until(t0 + bit * 9)
        self._set(0 if bad_stop else 1)
        await _sleep_until(t0 + bit * (9 + self.stop_bits))
        self._set(1)
        gap = self.gap_bits + (1 if bad_stop else 0)  # let a receiver resynchronise
        if gap:
            await _sleep_until(t0 + bit * (9 + self.stop_bits + gap))

    def send_nowait(self, data: bytes | Sequence[int] | int, bad_stop: bool = False) -> None:
        """Queue bytes for transmission.

        ``bad_stop`` sends a 0 stop bit (framing error) followed by one idle bit.
        """
        if isinstance(data, int):
            data = [data]
        for byte in bytes(data):
            self._pending += 1
            self._idle.clear()
            self._q.put_nowait((byte, bad_stop))

    async def send(self, data: bytes | Sequence[int] | int, bad_stop: bool = False) -> None:
        """Queue bytes and wait until all queued bytes have been sent."""
        self.send_nowait(data, bad_stop)
        await self.wait_idle()

    async def wait_idle(self) -> None:
        """Wait until the transmit queue is empty and the last stop bit is done."""
        if self._pending:
            await self._idle.wait()


class SpiSlave(_Model):
    """SPI target model on four GPIOs, any mode 0..3.

    Args:
        sck, mosi, miso, cs: GPIO numbers. ``miso`` is driven push-pull while
            CS is active and released otherwise (pass ``miso=None`` for no MISO).
        mode: SPI mode (CPOL = mode >> 1, CPHA = mode & 1).
        bits: word size.
        msb_first: bit order for both directions.
        cs_active_low: CS polarity.
        fill: word sent when the response queue is empty.

    Every CS frame appends a list of received words to :attr:`frames` and to
    :attr:`frame_queue`; :attr:`words` is the flat list. Responses are taken
    from :attr:`responses` (see :meth:`queue_response`); a word whose first bit
    was never clocked is put back at the end of the frame.
    """

    def __init__(self, board: Board, sck: int, mosi: int, miso: int | None, cs: int,
                 mode: int = 0, bits: int = 8, msb_first: bool = True,
                 cs_active_low: bool = True, fill: int = 0xFF, name: str | None = None):
        self.sck, self.mosi, self.miso, self.cs = sck, mosi, miso, cs
        self.cpol = (mode >> 1) & 1
        self.cpha = mode & 1
        self.bits = bits
        self.msb_first = msb_first
        self.cs_active = 0 if cs_active_low else 1
        self.fill = fill
        self.responses: collections.deque[int] = collections.deque()
        self.frames: list[list[int]] = []
        self.words: list[int] = []
        self.frame_queue: Queue = Queue()
        super().__init__(board, name)

    def queue_response(self, data: bytes | Sequence[int] | int) -> None:
        """Append words (or bytes when bits == 8) to the MISO response queue."""
        if isinstance(data, int):
            data = [data]
        self.responses.extend(int(x) for x in data)

    async def wait_frame(self, timeout_ns: float | None = None) -> list[int]:
        """Return the next completed frame (list of words)."""
        if timeout_ns is None:
            return await self.frame_queue.get()
        return await with_timeout(self.frame_queue.get(), timeout_ns, "ns", round_mode="round")

    def frame_bytes(self, i: int = -1) -> bytes:
        """Frame ``i`` as bytes (bits must be 8)."""
        return bytes(self.frames[i])

    def _txbit(self, word: int, pos: int) -> int:
        if self.msb_first:
            return (word >> (self.bits - 1 - pos)) & 1
        return (word >> pos) & 1

    async def _run(self):
        b = self.board
        while True:
            await b.wait_level(self.cs, self.cs_active)
            frame: list[int] = []
            rx = 0
            nrx = 0
            cur = None  # (word, from_queue)
            cur_sampled = False
            ntx = 0

            def shift_out():
                nonlocal cur, ntx, cur_sampled
                if self.miso is None:
                    return
                if cur is None or ntx >= self.bits:
                    if self.responses:
                        cur = (self.responses.popleft(), True)
                    else:
                        cur = (self.fill, False)
                    ntx = 0
                    cur_sampled = False
                b.drive(self.miso, self._txbit(cur[0], ntx), self)
                ntx += 1

            if self.cpha == 0:
                shift_out()
            prev = b.level(self.sck)
            while True:
                await b.wait_change([self.sck, self.cs])
                if b.level(self.cs) != self.cs_active:
                    break
                now = b.level(self.sck)
                if now == prev:
                    continue
                leading = prev == self.cpol
                prev = now
                sample = leading if self.cpha == 0 else not leading
                if sample:
                    cur_sampled = True
                    bit = b.level(self.mosi)
                    if self.msb_first:
                        rx = (rx << 1) | bit
                    else:
                        rx |= bit << nrx
                    nrx += 1
                    if nrx == self.bits:
                        frame.append(rx)
                        self.words.append(rx)
                        rx = 0
                        nrx = 0
                else:
                    shift_out()
            # frame end: give back a queued response word none of whose bits was sampled
            if cur is not None and cur[1] and not cur_sampled:
                self.responses.appendleft(cur[0])
            if self.miso is not None:
                b.release(self.miso, self)
            self.frames.append(frame)
            self.frame_queue.put_nowait(frame)


class I2cTarget(_Model):
    """Open-drain I2C target with a 7-bit address.

    Detects START / repeated START / STOP, matches ``addr7``, ACKs by pulling
    SDA low during the ACK clock, records written bytes, and returns bytes from
    :attr:`read_data` (``fill`` when empty) for reads, stopping on the
    controller's NACK. With ``stretch_cycles > 0`` it holds SCL low for that
    many clocks after the falling edge that ends each ACK/NACK slot of a
    transaction addressed to it.

    :attr:`transactions` holds dicts ``{"addr", "read", "data", "acked"}``;
    :attr:`writes` gives the data of the write transactions.
    Set :attr:`ack_address` False to simulate an absent device (address NACK).
    Requires SCL low and high phases of at least 2 clocks.
    """

    def __init__(self, board: Board, scl: int, sda: int, addr7: int,
                 stretch_cycles: int = 0, fill: int = 0xFF, name: str | None = None):
        self.scl, self.sda, self.addr7 = scl, sda, addr7 & 0x7F
        self.stretch_cycles = stretch_cycles
        self.fill = fill
        self.ack_address = True
        self.read_data: collections.deque[int] = collections.deque()
        self.transactions: list[dict] = []
        self.starts = 0
        self.stops = 0
        super().__init__(board, name)

    def queue_read(self, data: bytes | Sequence[int] | int) -> None:
        """Append bytes returned to the controller on reads."""
        if isinstance(data, int):
            data = [data]
        self.read_data.extend(int(x) & 0xFF for x in data)

    @property
    def writes(self) -> list[bytes]:
        """Data of every write transaction addressed to this target."""
        return [bytes(t["data"]) for t in self.transactions if not t["read"]]

    def _sda(self, v: int | None) -> None:
        self.board.drive(self.sda, v, self, open_drain=True)

    async def _run(self):
        b = self.board
        IDLE, ADDR, WRITE, READ, IGNORE = range(5)
        state = IDLE
        cnt = 0  # bits clocked in this byte (9 = in ACK slot)
        shift = 0
        rw = 0
        txbyte = 0
        master_ack = False
        txn = None
        scl_p, sda_p = b.level(self.scl), b.level(self.sda)
        while True:
            await b.wait_change([self.scl, self.sda])
            scl, sda = b.level(self.scl), b.level(self.sda)
            if scl_p == 1 and scl == 1 and sda != sda_p:
                self._sda(None)
                if sda == 0:  # START / repeated START
                    self.starts += 1
                    state, cnt, shift, txn = ADDR, 0, 0, None
                else:  # STOP
                    self.stops += 1
                    state, txn = IDLE, None
                scl_p, sda_p = scl, sda
                continue
            rose = scl_p == 0 and scl == 1
            fell = scl_p == 1 and scl == 0
            scl_p, sda_p = scl, sda
            if state in (IDLE, IGNORE):
                continue
            if rose:
                if state in (ADDR, WRITE) and cnt < 8:
                    shift = ((shift << 1) | sda) & 0xFF
                    cnt += 1
                elif state == READ:
                    if cnt < 8:
                        cnt += 1
                    elif cnt == 8:
                        master_ack = sda == 0
                        cnt = 9
                continue
            if not fell:
                continue
            stretch = False
            if state in (ADDR, WRITE):
                if cnt == 8:
                    if state == ADDR:
                        rw = shift & 1
                        if (shift >> 1) == self.addr7 and self.ack_address:
                            txn = {"addr": shift >> 1, "read": bool(rw), "data": bytearray(),
                                   "acked": True}
                            self.transactions.append(txn)
                            self._sda(0)
                        else:
                            state = IGNORE
                            continue
                    else:
                        txn["data"].append(shift)
                        self._sda(0)
                    cnt = 9
                elif cnt == 9:  # end of ACK slot
                    self._sda(None)
                    stretch = True
                    if state == ADDR and rw:
                        state = READ
                        txbyte = self.read_data.popleft() if self.read_data else self.fill
                        txn["data"].append(txbyte)
                        cnt = 0
                        self._sda((txbyte >> 7) & 1)
                    else:
                        state = WRITE
                        cnt = 0
                        shift = 0
            elif state == READ:
                if cnt < 8:
                    self._sda((txbyte >> (7 - cnt)) & 1)
                elif cnt == 8:
                    self._sda(None)  # controller's ACK slot
                elif cnt == 9:
                    stretch = True
                    if master_ack:
                        txbyte = self.read_data.popleft() if self.read_data else self.fill
                        txn["data"].append(txbyte)
                        cnt = 0
                        self._sda((txbyte >> 7) & 1)
                    else:
                        self._sda(None)
                        state = IGNORE
            if stretch and self.stretch_cycles > 0:
                b.drive(self.scl, 0, self, open_drain=True)
                await b.cycles(self.stretch_cycles)
                b.drive(self.scl, None, self, open_drain=True)
                scl_p, sda_p = b.level(self.scl), b.level(self.sda)


class PinRecorder:
    """Records ``(time_ns, levels)`` every time one of ``gpios`` changes.

    ``levels`` is a tuple in the order of ``gpios``. The initial state is
    recorded on construction. Times have one clock resolution (the resolver).
    Uses :meth:`Board.level` (GPIO 8..11: the DUT outputs).
    """

    def __init__(self, board: Board, gpios: Sequence[int]):
        self.board = board
        self.gpios = list(gpios)
        self._idx = {g: i for i, g in enumerate(self.gpios)}
        self.events: list[tuple[float, tuple]] = []
        self._last = None
        self._record()
        board.add_monitor(self._mon)

    def _record(self):
        cur = tuple(self.board.level(g) for g in self.gpios)
        if cur != self._last:
            self.events.append((_now_ns(), cur))
            self._last = cur

    def _mon(self, _board):
        self._record()

    def stop(self) -> None:
        """Stop recording."""
        self.board.remove_monitor(self._mon)

    def clear(self) -> None:
        """Forget all events (the current state is recorded again)."""
        self.events.clear()
        self._last = None
        self._record()

    def changes(self, gpio: int) -> list[tuple[float, int]]:
        """``(time_ns, level)`` for the initial state and each change of ``gpio``."""
        i = self._idx[gpio]
        out = []
        for t, lv in self.events:
            if not out or out[-1][1] != lv[i]:
                out.append((t, lv[i]))
        return out

    def edges(self, gpio: int, rising: bool = True) -> list[float]:
        """Times of rising (or falling) edges of ``gpio``."""
        ch = self.changes(gpio)
        want = 1 if rising else 0
        return [t for t, v in ch[1:] if v == want]

    def pulse_widths(self, gpio: int, level: int = 1, cycles: bool = False) -> list[float]:
        """Widths of complete pulses at ``level`` (ns, or clocks if ``cycles``)."""
        ch = self.changes(gpio)
        out = []
        for (t0, v0), (t1, _v1) in zip(ch[1:], ch[2:]):
            if v0 == level:
                out.append(t1 - t0)
        if cycles:
            out = [round(w / self.board.clk_period_ns) for w in out]
        return out

    def periods(self, gpio: int, rising: bool = True, cycles: bool = False) -> list[float]:
        """Time between consecutive rising (or falling) edges."""
        e = self.edges(gpio, rising)
        out = [b - a for a, b in zip(e, e[1:])]
        if cycles:
            out = [round(w / self.board.clk_period_ns) for w in out]
        return out

    def level_at(self, gpio: int, t_ns: float) -> int:
        """Recorded level of ``gpio`` at time ``t_ns``."""
        i = self._idx[gpio]
        v = self.events[0][1][i] if self.events else 0
        for t, lv in self.events:
            if t > t_ns:
                break
            v = lv[i]
        return v


# ---------------------------------------------------------------------------
# NRZI / USB low-speed decoding
# ---------------------------------------------------------------------------


def bytes_to_bits_lsb(data: bytes | Sequence[int]) -> list[int]:
    """Bytes to a bit list, LSB of each byte first (USB order)."""
    return [(byte >> i) & 1 for byte in bytes(data) for i in range(8)]


def bits_to_bytes_lsb(bits: Sequence[int]) -> bytes:
    """Bit list (LSB first per byte) to bytes; trailing partial bits are dropped."""
    out = bytearray()
    for k in range(len(bits) // 8):
        v = 0
        for i in range(8):
            v |= (bits[8 * k + i] & 1) << i
        out.append(v)
    return bytes(out)


def nrzi_encode(bits: Sequence[int], stuff_len: int | None = 6, initial: int = 1) -> list[int]:
    """Reference NRZI encoder with bit stuffing (docs/isa.md section 8 semantics).

    Returns the line level for each emitted bit cell. A 0 toggles the line, a
    1 keeps it. After ``stuff_len`` consecutive 1 data bits a 0 is inserted
    (``None`` disables stuffing). ``initial`` is the line level before the
    first cell.
    """
    out = []
    lvl = initial
    run = 0
    for b in bits:
        if stuff_len and run == stuff_len:
            lvl ^= 1
            out.append(lvl)
            run = 0
        if b:
            run += 1
        else:
            lvl ^= 1
            run = 0
        out.append(lvl)
    return out


@dataclass
class NrziPacket:
    """One packet decoded by :class:`UsbLsNrziDecoder`."""

    start_ns: float
    bits: list[int] = field(default_factory=list)  # unstuffed data bits
    raw_bits: list[int] = field(default_factory=list)  # NRZI-decoded, still stuffed
    stuff_errors: int = 0
    eop: bool = False  # ended by SE0 (dm given) rather than idle timeout
    sync: bool = False  # bits started with the USB SYNC pattern 00000001

    @property
    def bytes(self) -> bytes:
        """All data bits as bytes, LSB first."""
        return bits_to_bytes_lsb(self.bits)

    @property
    def payload(self) -> bytes:
        """Bytes after the SYNC byte (all bytes if there was no SYNC)."""
        return bits_to_bytes_lsb(self.bits[8:] if self.sync else self.bits)


class UsbLsNrziDecoder(_Model):
    """NRZI + bit-unstuffing decoder on one pin (optionally D+/D- for USB LS).

    Args:
        dp: data GPIO. ``dm``: optional D- GPIO; SE0 (both low) ends a packet.
        bit_ns / bit_cycles: bit cell time (default USB LS, 1.5 Mbit/s).
            ``bit_cycles`` is in clocks and wins if both are given.
        stuff_len: number of 1s after which a stuffed 0 is expected
            (USB: 6; None disables unstuffing).
        idle_level: line level between packets (default: level at start).
        idle_bits: without ``dm``, a packet ends after this many bit cells
            without a transition (default stuff_len + 1, or 16).
        packet_bits: optional fixed packet length in data bits (ends early).

    A packet starts at the first transition away from the idle level; the
    decoder samples mid-cell and re-aligns on every transition. Without ``dm``
    and ``packet_bits`` the bits after the last transition (all 1s) cannot be
    told apart from idle and are dropped, so a packet should end with a 0 bit
    or a known trailer. Packets go to :attr:`packets` and :attr:`queue`.
    """

    def __init__(self, board: Board, dp: int, dm: int | None = None, bit_ns: float | None = None,
                 bit_cycles: float | None = None, stuff_len: int | None = 6,
                 idle_level: int | None = None, idle_bits: int | None = None,
                 packet_bits: int | None = None, name: str | None = None):
        self.dp, self.dm = dp, dm
        if bit_cycles is None:
            bit_cycles = (bit_ns if bit_ns is not None else 1e9 / 1.5e6) / board.clk_period_ns
        self.bit_cycles = float(bit_cycles)
        self.stuff_len = stuff_len
        self.idle_level = idle_level
        self.idle_bits = idle_bits if idle_bits is not None else (stuff_len + 1 if stuff_len else 16)
        self.packet_bits = packet_bits
        self.packets: list[NrziPacket] = []
        self.queue: Queue = Queue()
        super().__init__(board, name)

    async def wait_packet(self, timeout_ns: float | None = None) -> NrziPacket:
        """Return the next decoded packet."""
        if timeout_ns is None:
            return await self.queue.get()
        return await with_timeout(self.queue.get(), timeout_ns, "ns", round_mode="round")

    async def _run(self):
        b = self.board
        bc = self.bit_cycles
        idle = self.idle_level if self.idle_level is not None else b.level(self.dp)
        while True:
            await b.wait_level(self.dp, 1 - idle)
            pkt = NrziPacket(start_ns=_now_ns())
            c0 = b.cycle
            edge = c0  # cycle of the last transition
            next_sample = edge + bc / 2
            seen = b.level(self.dp)
            prev_cell = idle
            ones = 0
            since_edge = 0  # samples since last transition
            while True:
                await b.cycles(1)
                c = b.cycle
                lv = b.level(self.dp)
                if self.dm is not None and lv == 0 and b.level(self.dm) == 0:
                    pkt.eop = True
                    break
                if c >= next_sample:
                    raw = 1 if lv == prev_cell else 0
                    prev_cell = lv
                    next_sample += bc
                    pkt.raw_bits.append(raw)
                    since_edge = since_edge + 1 if raw else 0
                    if self.stuff_len and ones == self.stuff_len:
                        if raw != 0:
                            pkt.stuff_errors += 1
                        ones = 0
                    else:
                        pkt.bits.append(raw)
                        ones = ones + 1 if raw else 0
                    if self.packet_bits is not None and len(pkt.bits) >= self.packet_bits:
                        break
                    if self.dm is None and since_edge >= self.idle_bits:
                        self._trim_idle(pkt, since_edge)
                        break
                if lv != seen:
                    seen = lv
                    next_sample = c + bc / 2
            if self.packet_bits is not None:
                del pkt.bits[self.packet_bits:]
            pkt.sync = pkt.bits[:8] == [0, 0, 0, 0, 0, 0, 0, 1]
            self.packets.append(pkt)
            self.queue.put_nowait(pkt)
            # wait for the line to return to idle (J) before the next packet
            await b.wait_level(self.dp, idle)
            if self.dm is not None:
                await b.wait_until(lambda: b.level(self.dm) != 0 or b.level(self.dp) != 0)

    def _trim_idle(self, pkt: NrziPacket, n: int) -> None:
        """Remove the ``n`` trailing raw 1s (idle) and recompute the unstuffed bits."""
        del pkt.raw_bits[len(pkt.raw_bits) - n:]
        bits = []
        ones = 0
        errs = 0
        for raw in pkt.raw_bits:
            if self.stuff_len and ones == self.stuff_len:
                if raw:
                    errs += 1
                ones = 0
                continue
            bits.append(raw)
            ones = ones + 1 if raw else 0
        pkt.bits = bits
        pkt.stuff_errors = errs
