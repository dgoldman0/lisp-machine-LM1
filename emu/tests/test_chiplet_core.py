# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""The chiplet module's core model against the RTL, seeded streams, and its C interface.

Three batches test the C++ model in chiplet/ through its ctypes binding
(lm1.chiplet):

- chiplet_rtl runs the RTL testbench's programs (tb/tests/*.hex) from the
  RTL's reset state on chiplet.Emulator and checks the registers each
  program's .expected file gives; the cluster bench's message programs
  (tb/cluster/tests) on chiplet.Cluster; and its memory-model programs
  (tb/cluster/shared), with the shared memory the bench's tiles reach
  above their own (spec/05-memory-gc.md section 6).
- chiplet_streams runs seeded random instruction streams (including
  Revision 0.2 control-register, conversion, anti-forgery, and raw-stack
  instructions) across single threads, multi-thread round-robin, and
  multi-tile clusters, checking step-budget invariance and periodic
  Module.save()/restore() round-trip determinism.
- chiplet_interface tests the model's C interface: default layout,
  configuration parsing, optional host callbacks, error handling, and
  thread state save/restore.
"""

from __future__ import annotations

import io
import random
from pathlib import Path

from lm1 import chiplet
from lm1.decode import (
    Op, encode_b, encode_i, encode_r, encode_s, encode_x,
    CTL_CARD_BASE, CTL_CARD_SHIFT, CTL_GEN_BOUNDARY, CTL_PRIV_MODE,
    CTL_QUEUE_BASE, CTL_RAW_MASK, CTL_RSP, CTL_RSP_BASE, CTL_RSP_LIMIT,
    CTL_TEMPLATE, CTL_THREAD_ARG, CTL_THREAD_CTRL,
)
from lm1.testing.harness import test
from lm1.traps import LM1Trap
from lm1.word import (
    HDR_CLOSURE, HDR_CONS, HDR_VECTOR, NIL, T, WORD_MASK,
    make_header, make_ref, tag_fixnum,
)

TESTS_DIR = Path(__file__).resolve().parent
REPO = TESTS_DIR.parents[1]


# ---------------------------------------------------------------------------
# State inspection and structural comparison
# ---------------------------------------------------------------------------

def _outcome(exc: BaseException | None):
    """How a run ended: None, a trap's code, or an exception's type."""
    if exc is None:
        return None
    if isinstance(exc, LM1Trap):
        return ("trap", exc.code)
    return (type(exc).__name__,)


def _thread_state(t) -> dict:
    return {
        "regs": list(t.regs),
        "pc": t.pc & WORD_MASK,
        "instret": t.instret & WORD_MASK,
        "halted": bool(t.halted),
        "stalled": bool(t.stalled),
        "stall_queue": t.stall_queue,
        "trap_table_base": t.trap_table_base & WORD_MASK,
        "trap_cause": t.trap_cause,
        "trap_pc": t.trap_pc & WORD_MASK,
        "in_trap": bool(t.in_trap),
        "tile_id": t.tile_id,
        "thread_id": t.thread_id,
        "priv_mode": t.priv_mode,
        "saved_priv_mode": t.saved_priv_mode,
        "raw_mask": t.raw_mask,
        "rsp": t.rsp & WORD_MASK,
        "rsp_base": t.rsp_base & WORD_MASK,
        "rsp_limit": t.rsp_limit & WORD_MASK,
    }


_TILE_FIELDS = ("nursery_base", "nursery_size", "nursery_chunk", "nursery_free", "oldgen_base",
                "oldgen_size", "oldgen_ptr", "card_shift", "card_table_base", "gen_boundary",
                "card_table_size", "gc_count", "instruction_count", "cycles", "tile_id",
                "_current_thread_idx")


def tile_state(emu: chiplet.Emulator, *, full: bool = True) -> dict:
    """What a tile holds.  Without FULL, only its threads and its fields."""
    state = {
        "threads": [_thread_state(t) for t in emu.threads],
        "fields": {name: getattr(emu, name) for name in _TILE_FIELDS},
        "perf": list(emu.perf),
        "slices": list(emu.nursery_slices),
    }
    if full:
        state["memory"] = emu.mem.tobytes()
        state["cards"] = bytes(emu.card_table)
        state["templates"] = list(emu.thread.header_templates)
        state["ic"] = sorted(emu.ic_table.items())
        state["queues"] = [list(q) for q in emu.queues]
    return state


def _first_difference(path: str, a, b) -> str | None:
    if isinstance(a, dict) and isinstance(b, dict):
        for key in a:
            if key not in b:
                return "%s.%s: only on left" % (path, key)
            found = _first_difference("%s.%s" % (path, key), a[key], b[key])
            if found:
                return found
        for key in b:
            if key not in a:
                return "%s.%s: only on right" % (path, key)
        return None
    if isinstance(a, bytes) and isinstance(b, bytes):
        if a == b:
            return None
        if len(a) != len(b):
            return "%s: %d bytes against %d" % (path, len(a), len(b))
        at = next(i for i in range(len(a)) if a[i] != b[i])
        word = at & ~7
        return "%s: first difference at byte %#x, word %#x against %#x" % (
            path, at, int.from_bytes(a[word:word + 8], "little"),
            int.from_bytes(b[word:word + 8], "little"))
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return "%s: %d items against %d" % (path, len(a), len(b))
        for i, (x, y) in enumerate(zip(a, b)):
            found = _first_difference("%s[%d]" % (path, i), x, y)
            if found:
                return found
        return None
    if a != b:
        show = lambda v: "%#x" % v if isinstance(v, int) and not isinstance(v, bool) else repr(v)
        return "%s: left %s, right %s" % (path, show(a), show(b))
    return None


def assert_same(left_state, right_state, what: str) -> None:
    found = _first_difference(what, left_state, right_state)
    assert found is None, found


# ---------------------------------------------------------------------------
# Batch chiplet_rtl: the RTL testbench's programs
# ---------------------------------------------------------------------------

TB_TESTS = REPO / "tb" / "tests"
RTL_MAX_INSTRUCTIONS = 100_000   # the bench gives each program 100,000 cycles

# Programs whose bench expectations rest on an RTL deviation from the spec,
# with the entry of docs/test_gap_ideas.md that records it.  None is set aside now.
RTL_DEVIATIONS: dict[str, str] = {}


def _rtl_reset(emu: chiplet.Emulator, words: list[int]) -> None:
    """The bench's state when reset ends: the image at address 0, every
    register and Revision 0.2 control state 0, the template table empty,
    the barrier off until a program sets the generation boundary, and
    thread 0 alone running, as the RTL's core leaves reset; START_THREAD
    or CTL_THREAD_START starts the others (spec/02-isa.md section 11.6)."""
    emu.mem.load_words(0, words)
    for i, t in enumerate(emu.threads):
        for r in range(32):
            t.regs[r] = 0
        t.pc = 0
        t.halted = i != 0
        t.priv_mode = 0
        t.saved_priv_mode = 0
        t.raw_mask = 0
        t.rsp = 0
        t.rsp_base = 0
        t.rsp_limit = 0
    for i in range(256):
        emu.thread.header_templates[i] = 0
    emu.gen_boundary = 0


def _rtl_program(hex_path: Path):
    def run():
        words = [int(line, 16) for line in hex_path.read_text().split()]
        expected = {}
        expected_stop_trap = None
        expected_trap_cause = None
        expected_trap_pc = None
        for line in hex_path.with_suffix(".expected").read_text().split():
            key, value = line.split("=")
            if key == "stop_trap":
                expected_stop_trap = int(value, 16)
            elif key == "trap_cause":
                expected_trap_cause = int(value, 16)
            elif key == "trap_pc":
                expected_trap_pc = int(value, 16)
            else:
                expected[int(key[1:])] = int(value, 16)
        # The RTL's core has four hardware threads
        emu = chiplet.Emulator(mem_size=len(words) * 8, stdout=io.StringIO(), num_threads=4)
        _rtl_reset(emu, words)
        try:
            emu.run_round_robin(max_instructions=RTL_MAX_INSTRUCTIONS)
            outcome = None
        except (LM1Trap, IndexError, RuntimeError) as exc:
            outcome = _outcome(exc)
        if hex_path.stem in RTL_DEVIATIONS:
            return
        thread = emu.threads[0]
        if expected_stop_trap is not None:
            assert outcome == ("trap", expected_stop_trap), \
                "expected stop_trap %#x, got %r" % (expected_stop_trap, outcome)
        else:
            assert outcome is None, "the program ended with %r" % (outcome,)
            assert thread.halted, "the program did not halt"
        if expected_trap_cause is not None:
            assert thread.trap_cause == expected_trap_cause, \
                "trap_cause = %#x, the bench expects %#x" % (thread.trap_cause, expected_trap_cause)
        if expected_trap_pc is not None:
            assert thread.trap_pc == expected_trap_pc, \
                "trap_pc = %#x, the bench expects %#x" % (thread.trap_pc, expected_trap_pc)
        regs = list(thread.regs)
        for reg, value in sorted(expected.items()):
            assert regs[reg] == value, \
                "r%d = %#x, the bench expects %#x" % (reg, regs[reg], value)
    run.__doc__ = "RTL bench program %s on the chiplet model." % hex_path.stem
    return run


for _hex in sorted(TB_TESTS.glob("*.hex")):
    test("rtl.%s" % _hex.stem, batch="chiplet_rtl", timeout=120.0)(_rtl_program(_hex))


TB_CLUSTER_TESTS = REPO / "tb" / "cluster" / "tests"
CLUSTER_MAX_INSTRUCTIONS = 200_000   # over both tiles; the bench gives 200,000 cycles


def _cluster_program(expected_path: Path):
    name = expected_path.name[:-len(".expected")]

    def run():
        images = [[int(line, 16) for line in
                   (TB_CLUSTER_TESTS / f"{name}.t{tile}.hex").read_text().split()]
                  for tile in (0, 1)]
        expected = {}
        for line in expected_path.read_text().split():
            key, value = line.split("=")
            tile, what = key.split(".")
            if what[0] == "r" and what[1:].isdigit():   # the bench alone counts collisions
                expected[(int(tile[1:]), int(what[1:]))] = int(value, 16)
        cluster = chiplet.Cluster(n_tiles=2, mem_size=len(images[0]) * 8)
        for tile, words in zip(cluster.tiles, images):
            _rtl_reset(tile, words)
        try:
            cluster.run(max_instructions=CLUSTER_MAX_INSTRUCTIONS)
            outcome = None
        except (LM1Trap, IndexError, RuntimeError) as exc:
            outcome = _outcome(exc)
        assert outcome is None, "the program ended with %r" % (outcome,)
        for (tile, reg), value in sorted(expected.items()):
            thread = cluster.tiles[tile].threads[0]
            assert thread.halted, "tile %d did not halt" % tile
            got = thread.regs[reg]
            assert got == value, \
                "tile %d r%d = %#x, the bench expects %#x" % (tile, reg, got, value)
    run.__doc__ = "Cluster bench program %s on the chiplet cluster." % name
    return run


for _expected in sorted(TB_CLUSTER_TESTS.glob("*.expected")):
    test("rtl.cluster.%s" % _expected.name[:-len(".expected")], batch="chiplet_rtl",
         timeout=120.0)(_cluster_program(_expected))


TB_SHARED_TESTS = REPO / "tb" / "cluster" / "shared"
SHARED_TILE_MEM = 0x8000         # the bench's TILE_MEM_LOG2 12: 4096 words of a tile's own
SHARED_MEM = 0x10000             # and its CLUSTER_MEM_LOG2 12 shared words above them
SHARED_MAX_INSTRUCTIONS = 3_000_000   # over every thread of every tile


def _shared_program(expected_path: Path):
    """A memory-model program of the cluster bench on the chiplet cluster:
    every tile reaches the shared memory from 0x8000, each tile has four
    threads with thread 0 alone running, and the registers the bench checks
    must come out the same."""
    name = expected_path.name[:-len(".expected")]

    def run():
        lines = expected_path.read_text().split()
        builds = lines[0].split("=")[1].split(",")
        tiles = int(builds[0].split("x")[0])
        images = []
        for tile in range(tiles):
            own = TB_SHARED_TESTS / f"{name}.t{tile}.hex"
            every = TB_SHARED_TESTS / f"{name}.hex"
            path = own if own.exists() else every if every.exists() else None
            images.append([int(w, 16) for w in path.read_text().split()] if path
                          else [0xFC000000_FC000000])          # the bench's HALT
        expected = {}
        for line in lines[1:]:
            key, value = line.split("=")
            parts = key.split(".")
            if parts[-1][0] != "r" or not parts[-1][1:].isdigit():
                continue
            thread = int(parts[1][1:]) if len(parts) == 3 else 0
            expected[(int(parts[0][1:]), thread, int(parts[-1][1:]))] = int(value, 16)
        cluster = chiplet.Cluster(n_tiles=tiles, mem_size=SHARED_MEM, tile_mem=SHARED_TILE_MEM,
                                  num_threads_per_tile=4)
        for tile, words in zip(cluster.tiles, images):
            _rtl_reset(tile, words)
        try:
            cluster.run(max_instructions=SHARED_MAX_INSTRUCTIONS)
            outcome = None
        except (LM1Trap, IndexError, RuntimeError) as exc:
            outcome = _outcome(exc)
        assert outcome is None, "the program ended with %r" % (outcome,)
        for tile in range(tiles):
            assert all(t.halted for t in cluster.tiles[tile].threads), \
                "tile %d did not halt" % tile
        for (tile, thread, reg), value in sorted(expected.items()):
            got = cluster.tiles[tile].threads[thread].regs[reg]
            assert got == value, "tile %d thread %d r%d = %#x, the bench expects %#x" % (
                tile, thread, reg, got, value)
    run.__doc__ = "Shared-memory bench program %s on the chiplet cluster." % name
    return run


for _expected in sorted(TB_SHARED_TESTS.glob("*.expected")):
    test("rtl.shared.%s" % _expected.name[:-len(".expected")], batch="chiplet_rtl",
         timeout=600.0)(_shared_program(_expected))


@test("rtl.deviations_still_differ", batch="chiplet_rtl")
def test_rtl_deviations_still_differ():
    """Each program set aside in RTL_DEVIATIONS still misses its bench
    registers on the model, so the list shrinks when a deviation is settled."""
    for name in RTL_DEVIATIONS:
        hex_path = TB_TESTS / (name + ".hex")
        words = [int(line, 16) for line in hex_path.read_text().split()]
        emu = chiplet.Emulator(mem_size=len(words) * 8, stdout=io.StringIO())
        _rtl_reset(emu, words)
        try:
            emu.run(max_instructions=RTL_MAX_INSTRUCTIONS)
        except LM1Trap:
            continue
        expected = dict(line.split("=") for line in
                        hex_path.with_suffix(".expected").read_text().split())
        regs = emu.thread.regs
        if all(regs[int(r[1:])] == int(v, 16) for r, v in expected.items()):
            raise AssertionError("%s now meets its bench registers" % name)


# ---------------------------------------------------------------------------
# Batch chiplet_streams: seeded random instruction streams (self-consistency)
# ---------------------------------------------------------------------------

# The streams' memory, 64 KiB: code, data, raw stacks, stack, trap table,
# card table, nursery and old-gen.  The stack scan of a collection runs from
# SP up to the nursery, over the trap and card tables too.
S_MEM = 0x10000
S_DATA = 0x1000          # data the base registers point into, to 0x5000
S_RSTACK_BASE = 0x5000   # per-thread untraced raw stacks (0x200 each)
S_STACK = 0x6000         # the stack grows down from here
S_TRAP_TABLE = 0x6000    # 256 entries
S_CARDS = 0x6800         # one byte per 64-byte card
S_HANDLER = 0x0F00       # the trap handler's code
S_NURSERY = 0x8000
S_OLDGEN, S_OLDGEN_SIZE = 0xA000, 0x6000
S_CODE_WORDS = 0x0F00 // 4

# Register roles, so that operations mostly meet operands they accept:
# base pointers into the data, objects, fixnums, code addresses, a queue
# descriptor, and anything at all.
R_BASE = (1, 2, 3, 4)
R_OBJ = tuple(range(5, 13))
R_FIX = tuple(range(13, 21))
R_CODE = (21, 22)
R_QUEUE = 23
R_ANY = (24, 31)

# TRAP codes: the emulator's host bridge, configuration traps other than
# trap-table relocation, reserved system codes, and codes below 0x80.
_SAFE_TRAPS = (0x80, 0x81, 0x82, 0x83, 0x84, 0x91, 0x92, 0x93, 0x94, 0x95, 0x97,
               0xA0, 0xFF, 0x42, 0x10, 0x03, 0x70, 0x7F)
_SAFE_CTL_RD = (CTL_TEMPLATE, CTL_CARD_BASE, CTL_CARD_SHIFT, CTL_GEN_BOUNDARY,
                CTL_QUEUE_BASE, CTL_THREAD_ARG, CTL_THREAD_CTRL, CTL_PRIV_MODE,
                CTL_RAW_MASK, CTL_RSP, CTL_RSP_BASE, CTL_RSP_LIMIT, 0x0E, 0x0F, 0xFF)
_SAFE_CTL_WR = (CTL_TEMPLATE, CTL_CARD_BASE, CTL_CARD_SHIFT, CTL_GEN_BOUNDARY,
                CTL_QUEUE_BASE, CTL_THREAD_ARG, CTL_PRIV_MODE, CTL_RAW_MASK, 0x0E, 0x0F)
_OPS = [  # (opcode, weight)
    (Op.TST, 3), (Op.TST_SHAPE, 2), (Op.ARITH_FIX, 6), (Op.ADD_FIX_IMM, 4),
    (Op.CMP_TAGGED, 3), (Op.LDW, 2), (Op.STW, 2), (Op.FIX_CONV, 3),
    (Op.ALLOC, 4), (Op.ALLOC_CONS, 8), (Op.ALLOCV, 3), (Op.ALLOC_CLOSURE, 2),
    (Op.CTL_RD, 2), (Op.CTL_WR, 1.5), (Op.LDR_RAW, 2), (Op.STR_RAW, 2),
    (Op.LD, 4), (Op.LD_CAR_CDR, 4), (Op.ST, 3), (Op.ST_WB, 5), (Op.ST_CAR_CDR, 5),
    (Op.CAP, 2.5), (Op.ADJ_RSP, 2), (Op.CALL_IC, 1), (Op.IC_INSTALL, 1),
    (Op.CALL_DIRECT, 1), (Op.CALL_CLOSURE, 1), (Op.RET, 1), (Op.TAILCALL_IC, 1),
    (Op.TAILCALL_DIR, 1), (Op.JR, 1), (Op.CALL_REG, 1), (Op.PREFETCH_REF, 1),
    (Op.SEND, 2), (Op.RECV, 2),
    (Op.CAS_TAGGED, 2), (Op.FAA_FENCE, 2), (Op.LDB, 2), (Op.STB, 2), (Op.LDH, 2),
    (Op.STH, 2), (Op.ARITH_RAW, 5), (Op.BITWISE, 5), (Op.LDR, 4), (Op.STR, 4),
    (Op.BR, 2), (Op.BR_COND, 4), (Op.PUSH_POP, 4), (Op.LI, 5), (Op.LUI, 1),
    (Op.PUSH_MULTI, 1), (Op.POP_MULTI, 1), (Op.LI32, 1), (Op.TRAP, 3), (Op.ERET, 0.3),
    (Op.SYS_INFO, 2), (Op.HALT_NOP, 1), (40, 0.15),
]
_OP_CHOICES = [op for op, _ in _OPS]
_OP_WEIGHTS = [w for _, w in _OPS]
# The collector's mix: allocation, barriered stores into old and young
# objects, and the loads that follow the refs, so that collections come
# often and find old-to-young refs in dirty cards.
_COLLECTOR_WEIGHTS = [w * {Op.ALLOC_CONS: 4, Op.ALLOC: 2, Op.ALLOCV: 2, Op.ST_WB: 4,
                           Op.ST_CAR_CDR: 4, Op.CAS_TAGGED: 2, Op.LD: 2,
                           Op.LD_CAR_CDR: 2}.get(op, 1) for op, w in _OPS]

_SKIP_HANDLER = [encode_i(Op.SYS_INFO, 24, 4, 0),             # r24 = trap_pc
                 encode_r(Op.ERET, 0, 0, 0, 1)]                # ERET.NEXT clears in_trap
_NEXT_HANDLER = [encode_i(Op.LI, 24, 0, 0x55), encode_r(Op.ERET, 0, 0, 0, 1)]
_RETRY_HANDLER = [encode_i(Op.LI, 24, 0, 0x77), encode_x(Op.ERET, 0)]
_HANDLERS = {"skip": _SKIP_HANDLER, "next": _NEXT_HANDLER, "retry": _RETRY_HANDLER}
_HANDLED = (0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x10, 0x11, 0x20, 0x30,
            0x32, 0x42, 0x60, 0x62, 0x70, 0x71, 0x7E, 0x7F)


class _Stream:
    """One seeded program and the state both chiplet instances start from."""

    def __init__(self, seed: int, *, threads: int = 1, tiles: int = 1,
                 collector: bool = False):
        rng = self.rng = random.Random(seed)
        self.threads, self.tiles = threads, tiles
        self.collector = collector
        self.weights = _COLLECTOR_WEIGHTS if collector else _OP_WEIGHTS
        # Small nurseries, so that allocation overflows them and collects.
        self.nursery_size = rng.choice((0x180, 0x300, 0x600)) * threads
        self.code = [self.instruction() for _ in range(rng.randrange(16, S_CODE_WORDS))]
        self.handler = "skip" if collector else rng.choices(
            ("skip", "next", "retry", None), (5, 3, 1, 1))[0]
        # A small old-gen now and then, which promotions fill.
        self.oldgen_size = rng.choice((S_OLDGEN_SIZE, S_OLDGEN_SIZE, S_OLDGEN_SIZE, 0x400))
        self.card_table = collector or rng.random() < 0.5
        self.stdin = "".join(chr(rng.randrange(32, 127)) for _ in range(8))
        self.build_seed = rng.getrandbits(32)

    # -- values and fields --

    def value(self, rng: random.Random, objects: list[int]) -> int:
        kind = rng.randrange(12)
        if kind < 2:
            return tag_fixnum(rng.randrange(-16, 16)) & WORD_MASK
        if kind == 2:
            return tag_fixnum(rng.choice((1, -1)) * ((1 << 62) - rng.randrange(1, 4))) & WORD_MASK
        if kind == 3:
            return rng.choice((NIL, T, 0x35 | (rng.randrange(128) << 8)))
        if kind == 4:
            return S_DATA + 8 * rng.randrange(0x800)
        if kind in (5, 6) and objects:
            return rng.choice(objects)
        if kind == 7:
            return make_ref(S_NURSERY + 8 * rng.randrange(self.nursery_size // 8),
                            cons=rng.random() < 0.5)
        if kind == 8:
            return rng.getrandbits(64)
        if kind == 9:
            return 4 * rng.randrange(S_CODE_WORDS)
        return rng.choice((0, 1, 2, 8, 64, 0xFF))

    def pick(self, role) -> int:
        """A register of ROLE, or now and then any register at all."""
        if self.rng.random() < 0.03:
            return self.rng.randrange(32)
        return self.rng.choice(role)

    def offset(self) -> int:
        rng = self.rng
        return (8 * rng.randrange(-4, 16) if rng.random() < 0.85 else rng.randrange(-64, 64)) & 0xFFFF

    # -- instructions --

    def instruction(self) -> int:
        rng, pick = self.rng, self.pick
        op = rng.choices(_OP_CHOICES, self.weights)[0]
        # The collector's streams store objects more often than anything else.
        value = pick(R_OBJ) if self.collector and rng.random() < 0.7 else pick(R_OBJ + R_FIX + R_ANY)
        if op == Op.ARITH_FIX:
            func = rng.randrange(4) if rng.random() < 0.95 else rng.randrange(32)
            return encode_r(op, pick(R_FIX), pick(R_FIX), pick(R_FIX), func)
        if op == Op.FIX_CONV:
            func = rng.randrange(3) if rng.random() < 0.92 else rng.randrange(3, 8)
            return encode_r(op, pick(R_FIX + R_ANY), pick(R_FIX + R_OBJ + R_ANY), 0, func)
        if op == Op.CTL_RD:
            return encode_i(op, pick(R_ANY), pick(R_FIX + R_ANY), rng.choice(_SAFE_CTL_RD))
        if op == Op.CTL_WR:
            return encode_i(op, pick(R_ANY + R_FIX), pick(R_FIX + R_ANY), rng.choice(_SAFE_CTL_WR))
        if op in (Op.LDR_RAW, Op.STR_RAW):
            return encode_i(op, pick(R_ANY + R_FIX), 0, rng.randrange(-8, 9) & 0xFFFF)
        if op == Op.ADJ_RSP:
            return encode_i(op, 0, 0, rng.randrange(-8, 9) & 0xFFFF)
        if op in (Op.ARITH_RAW, Op.BITWISE):
            func = rng.randrange(7) if rng.random() < 0.95 else rng.randrange(32)
            return encode_r(op, pick(R_FIX + R_ANY), pick(R_FIX + R_ANY), pick(R_FIX + R_ANY), func)
        if op == Op.CMP_TAGGED:
            return encode_r(op, pick(R_ANY), pick(R_FIX + R_OBJ), pick(R_FIX + R_OBJ),
                            rng.randrange(3))
        if op in (Op.LDR, Op.LDB, Op.LDH, Op.LDW):
            return encode_i(op, pick(R_FIX + R_ANY + R_OBJ), pick(R_BASE), self.offset())
        if op in (Op.STR, Op.STB, Op.STH, Op.STW):
            return encode_i(op, pick(R_BASE), value, self.offset())
        if op in (Op.LD, Op.LD_CAR_CDR):
            return encode_i(op, pick(R_OBJ + R_FIX + R_ANY), pick(R_OBJ), rng.randrange(6))
        if op in (Op.TST, Op.TST_SHAPE):
            return encode_i(op, pick(R_ANY), value, rng.choice((0, 1, 2, 3, 4, 5, 6, 7, 42)))
        if op in (Op.ST, Op.ST_WB, Op.ST_CAR_CDR):
            return encode_s(op, pick(R_OBJ), value, rng.randrange(4) if rng.random() < 0.9 else rng.randrange(32))
        if op == Op.CAP:
            func = rng.randrange(5) if rng.random() < 0.92 else rng.randrange(5, 8)
            if func == 0:  # MKCAP
                return encode_r(op, pick(R_OBJ), pick(R_OBJ), pick(R_FIX + R_ANY), 0,
                                (pick(R_FIX + R_ANY) & 0x1F) << 1)
            if func == 1:  # CHKCAP
                return encode_r(op, 0, pick(R_OBJ), rng.randrange(32), 1)
            if func == 2:  # NARROW
                return encode_r(op, pick(R_OBJ), pick(R_OBJ), pick(R_FIX + R_ANY), 2,
                                (rng.randrange(32) & 0x1F) << 1)
            return encode_r(op, pick(R_OBJ), pick(R_OBJ), pick(R_OBJ + R_FIX + R_ANY), func)
        if op == Op.ADD_FIX_IMM:
            return encode_i(op, pick(R_FIX), pick(R_FIX), tag_fixnum(rng.randrange(-100, 100)) & 0xFFFF)
        if op == Op.LI:
            imm = tag_fixnum(rng.randrange(-50, 50)) if rng.random() < 0.6 else rng.getrandbits(16)
            return encode_i(op, pick(R_FIX + R_ANY), 0, imm & 0xFFFF)
        if op == Op.LUI:
            return encode_i(op, pick(R_ANY), 0, rng.getrandbits(16))
        if op == Op.LI32:
            return encode_i(op, pick(R_ANY), 0, 0)   # the next word is its immediate
        if op == Op.ALLOC:
            words = rng.randrange(6) if rng.random() < 0.8 else rng.randrange(32)
            return encode_x(op, (pick(R_OBJ) << 21) | (words << 16) | rng.choice((0, 1, 2, 3, 300)))
        if op == Op.ALLOC_CONS:
            return encode_r(op, pick(R_OBJ), value if rng.random() < 0.7 else 0,
                            pick(R_OBJ + R_FIX) if rng.random() < 0.7 else 0)
        if op == Op.ALLOCV:
            return encode_x(op, (pick(R_OBJ) << 21) | (pick(R_FIX) << 16) | rng.choice((0, 1, 2, 5)))
        if op == Op.ALLOC_CLOSURE:
            return encode_x(op, (pick(R_OBJ) << 21) | (pick(R_CODE) << 16) | (rng.randrange(4) << 11))
        if op in (Op.BR, Op.CALL_DIRECT, Op.TAILCALL_DIR):
            return encode_b(op, 0, 0, rng.randrange(-6, 8) & 0xFFFF)
        if op == Op.BR_COND:
            return encode_b(op, pick(R_FIX + R_ANY), rng.randrange(7), rng.randrange(-6, 8) & 0xFFFF)
        if op == Op.PUSH_POP:
            return encode_r(op, pick(R_OBJ + R_FIX + R_ANY), 0, 0, rng.randrange(5))
        if op in (Op.PUSH_MULTI, Op.POP_MULTI):
            return encode_i(op, rng.choice((0, 0, 0, 1, 1, 1, 2)), 0, rng.getrandbits(16) & 0x1FE0)
        if op == Op.TRAP:
            return encode_x(op, rng.choice(_SAFE_TRAPS))
        if op == Op.SYS_INFO:   # every sub-code, INSTRET's 15 last, or the first reserved
            return encode_i(op, pick(R_ANY + R_FIX), rng.randrange(17), 0)
        if op == Op.HALT_NOP:   # HALT, NOP, or a selector neither names
            return encode_x(op, rng.choices((0, 1, 2, 31), (2, 7, 1, 0.5))[0] << 21)
        if op == Op.ERET:   # ERET, ERET.NEXT, or a func neither names
            return encode_r(op, 0, 0, 0, rng.choice((0, 0, 1, 1, 2, 31)))
        if op == Op.SEND:
            return encode_s(op, pick((R_QUEUE,)), value, 0)
        if op == Op.RECV:
            func = 0 if rng.random() < 0.3 else rng.choice(R_ANY)
            return encode_r(op, pick(R_FIX + R_ANY), pick((R_QUEUE,)), 0, func)
        if op == Op.CAS_TAGGED:
            return encode_r(op, pick(R_ANY), pick(R_BASE + R_OBJ), pick(R_FIX + R_OBJ), value)
        if op == Op.FAA_FENCE:   # FAA, FENCE.GC, or a func neither names
            return encode_r(op, pick(R_FIX), pick(R_BASE + R_OBJ), pick(R_FIX),
                            rng.choices((0, 0x1F, rng.randrange(1, 31)), (8, 1.5, 0.5))[0])
        if op in (Op.CALL_IC, Op.TAILCALL_IC, Op.CALL_CLOSURE):
            return encode_i(op, pick(R_OBJ), 0, 0)
        if op in (Op.JR, Op.CALL_REG):
            return encode_i(op, pick(R_CODE), 0, 0)
        if op == Op.IC_INSTALL:
            return encode_r(op, pick(R_CODE), pick(R_OBJ), pick(R_CODE))
        return encode_r(op, pick(R_ANY), pick(R_ANY), pick(R_ANY), rng.randrange(32))

    # -- the models --

    def config_str(self) -> str:
        return chiplet._config(S_MEM, S_NURSERY, self.nursery_size, S_OLDGEN,
                               self.oldgen_size, tiles=self.tiles, threads=self.threads,
                               tile_id=0)

    def wrap_module(self, mod: chiplet.Module, out: io.StringIO, inp: io.StringIO):
        """Wrap MOD's internal model in an Emulator or Cluster sharing OUT and INP."""
        chiplet._attach_host(mod.model)
        if self.tiles > 1:
            made = chiplet.Cluster(_model=mod.model)
            for t in made.tiles:
                t._stdout, t._stdin = out, inp
        else:
            made = chiplet.Emulator(stdout=out, stdin=inp, _model=mod.model, _tile=0)
        return made

    def build_module(self):
        """A Module-backed Emulator/Cluster in the stream's starting state."""
        cfg = self.config_str()
        mod = chiplet.Module(cfg)
        out, inp = io.StringIO(), io.StringIO(self.stdin)
        made = self.wrap_module(mod, out, inp)
        tiles = made.tiles if self.tiles > 1 else [made]
        for tile in tiles:
            for t in tile.threads:
                t.halted = False
        rng = random.Random(self.build_seed)
        for tile in tiles:
            self._fill(tile, rng)
        return made, mod, out, inp, cfg

    def build_plain(self):
        """A standalone chiplet Emulator/Cluster in the stream's starting state."""
        out, inp = io.StringIO(), io.StringIO(self.stdin)
        layout = dict(mem_size=S_MEM, nursery_base=S_NURSERY, nursery_size=self.nursery_size,
                      oldgen_base=S_OLDGEN, oldgen_size=self.oldgen_size)
        if self.tiles > 1:
            made = chiplet.Cluster(n_tiles=self.tiles, num_threads_per_tile=self.threads, **layout)
            tiles = made.tiles
            for t in tiles:
                t._stdout, t._stdin = out, inp
        else:
            made = chiplet.Emulator(stdout=out, stdin=inp, num_threads=self.threads, **layout)
            tiles = [made]
        rng = random.Random(self.build_seed)
        for tile in tiles:
            self._fill(tile, rng)
        return made, out

    def _fill(self, tile, rng: random.Random) -> None:
        tile.mem.load_instructions(0, self.code)
        if self.handler:
            tile.mem.load_instructions(S_HANDLER, _HANDLERS[self.handler])
        templates = tile.thread.header_templates
        templates[3] = make_header(0, 0, 42)
        objects: list[int] = []

        def place(addr: int, sub: int, size: int, shape: int) -> int:
            tile.mem.store_word(addr, make_header(sub, size, shape))
            for i in range(size):
                tile.mem.store_word(addr + 8 * (i + 1), self.value(rng, objects))
            objects.append(make_ref(addr, cons=sub == 1))
            return addr + 8 * (size + 1)

        addr = tile.oldgen_ptr
        for sub, size, shape in ((1, 2, 0), (2, 3, 7), (1, 2, 0), (0, 1, 42), (2, 5, 7)):
            addr = place(addr, sub, size, shape)
        tile.mem.store_word(addr, make_header(4, 2, 1))   # a closure: code entry, one slot
        tile.mem.store_word(addr + 8, 4 * rng.randrange(len(self.code)))
        tile.mem.store_word(addr + 16, NIL)
        objects.append(make_ref(addr))
        tile.oldgen_ptr = addr + 24
        for t in tile.threads:
            young = t.np
            for sub, size, shape in ((1, 2, 0), (2, 1, 7)):
                young = place(young, sub, size, shape)
            t.np = young
        for i in range(S_DATA, S_DATA + 0x200, 8):
            tile.mem.store_word(i, self.value(rng, objects))
        for _ in range(3):   # inline-cache entries some call sites may hit
            tile.ic_table[(4 * rng.randrange(len(self.code)), rng.choice((0, 7, 42)))] = \
                4 * rng.randrange(len(self.code))
        if self.card_table:
            tile.card_table_base = S_CARDS
        for tid, t in enumerate(tile.threads):
            regs = t.regs
            for r in R_BASE:
                regs[r] = S_DATA + 0x400 * (r - 1)
            for r in R_OBJ:
                regs[r] = rng.choice(objects) if rng.random() < 0.85 else self.value(rng, objects)
            for r in R_FIX:
                regs[r] = (tag_fixnum(rng.randrange(-20, 20)) & WORD_MASK
                           if rng.random() < 0.85 else self.value(rng, objects))
            for r in R_CODE:
                regs[r] = 4 * rng.randrange(len(self.code))
            kind = rng.random()
            if kind < 0.8:
                regs[R_QUEUE] = tag_fixnum((rng.randrange(self.tiles) << 2) | rng.randrange(4))
            elif kind < 0.9:
                far = rng.choice((self.tiles, self.tiles + 3, -1, -7))
                regs[R_QUEUE] = tag_fixnum((far << 2) | rng.randrange(4)) & WORD_MASK
            else:
                regs[R_QUEUE] = self.value(rng, objects)
            for r in R_ANY:
                regs[r] = self.value(rng, objects)
            t.pc = 4 * ((tid * 37) % len(self.code))
            t.sp = S_STACK - 0x200 * tid
            t.rsp_base = S_RSTACK_BASE + 0x200 * tid
            t.rsp_limit = t.rsp_base + 0x200
            t.rsp = t.rsp_base + 0x100
            if not self.collector and rng.random() < 0.2:
                t.priv_mode = 1
            if self.handler:
                t.trap_table_base = S_TRAP_TABLE
        if self.handler:
            for code in _HANDLED:
                if rng.random() < (0.15 if code == 0x10 else 1.0 if self.collector else 0.8):
                    tile.mem.store_word(S_TRAP_TABLE + code * 8, S_HANDLER)


class _GraphStream(_Stream):
    """A straight-line program that builds a graph of objects of known sizes,
    links them through every field, the last ones above all, and allocates
    garbage between the links, so that collections copy objects with young
    refs in all their fields and find old ones in dirty cards."""

    def __init__(self, seed: int):
        rng = self.rng = random.Random(seed)
        self.threads, self.tiles, self.collector = 1, 1, True
        self.nursery_size = rng.choice((0x200, 0x400))
        self.oldgen_size = S_OLDGEN_SIZE
        self.handler = None
        self.card_table = rng.random() < 0.7
        self.stdin = ""
        self.build_seed = rng.getrandbits(32)
        code: list[int] = []
        sizes: dict[int, int] = {}   # register -> payload words of its object
        objects = list(R_OBJ)

        def alloc(r: int) -> None:
            kind = rng.randrange(4)
            if kind == 0:
                code.append(encode_r(Op.ALLOC_CONS, r, 0, 0))
                sizes[r] = 2
            elif kind == 1:
                n = rng.randrange(1, 7)
                code.append(encode_x(Op.ALLOC, (r << 21) | (n << 16) | rng.randrange(4)))
                sizes[r] = n
            elif kind == 2:
                n = rng.randrange(0, 6)
                code.append(encode_i(Op.LI, 20, 0, tag_fixnum(n) & 0xFFFF))
                code.append(encode_x(Op.ALLOCV, (r << 21) | (20 << 16) | 2))
                sizes[r] = n + 1
            else:
                env = rng.randrange(4)
                code.append(encode_x(Op.ALLOC_CLOSURE, (r << 21) | (21 << 16) | (env << 11)))
                sizes[r] = 1 + env

        def link() -> None:
            a, b = rng.choice(objects), rng.choice(objects)
            n = sizes[a]
            field = n - 1 if rng.random() < 0.5 else rng.randrange(n)
            op = rng.choice((Op.ST_WB, Op.ST_WB, Op.ST_WB, Op.ST))
            code.append(encode_s(op, a, b, field))
            if rng.random() < 0.25:
                c = rng.choice(objects)
                code.append(encode_i(Op.LI, 22, 0, (field + 1) * 8))
                code.append(encode_r(Op.ARITH_RAW, 22, a, 22, 0))
                code.append(encode_r(Op.CAS_TAGGED, 23, 22, b, c))

        for r in objects:
            alloc(r)
        for _ in range(12):
            link()
        for _ in range(rng.randrange(150, 250)):
            x = rng.random()
            if x < 0.4:   # garbage
                if rng.random() < 0.5:
                    code.append(encode_r(Op.ALLOC_CONS, 24, 0, 0))
                else:
                    code.append(encode_x(Op.ALLOC, (24 << 21) | (rng.randrange(1, 6) << 16)))
            elif x < 0.55:
                alloc(rng.choice(objects))
            elif x < 0.85:
                link()
            else:
                a = rng.choice(objects)
                code.append(encode_i(Op.LD, 23, a, rng.randrange(sizes[a])))
        code.append(encode_x(Op.HALT_NOP, 0))
        self.code = code


def _call(fn, *args, **kwargs):
    try:
        fn(*args, **kwargs)
        return None
    except (LM1Trap, IndexError, RuntimeError, ValueError) as exc:
        return _outcome(exc)


def _state(made, out, *, full: bool):
    tiles = made.tiles if hasattr(made, "tiles") else [made]
    return {"tiles": [tile_state(t, full=full) for t in tiles], "output": out.getvalue()}


def _roundtrip(stream: _Stream, mod: chiplet.Module, cfg: str,
               out: io.StringIO, inp: io.StringIO):
    """Save MOD's state, restore into a fresh Module, and close the old one."""
    blob = mod.save()
    fresh = chiplet.Module(cfg)
    assert fresh.restore(blob), "Module.restore refused a freshly saved state"
    mod.close()
    return stream.wrap_module(fresh, out, inp), fresh


def _stream_seeds(first: int, count: int, *, threads: int, tiles: int, steps: int,
                  collector: bool = False, graph: bool = False):
    def run():
        for seed in range(first, first + count):
            stream = (_GraphStream(seed) if graph else
                      _Stream(seed, threads=threads, tiles=tiles, collector=collector))
            a, mod_a, a_out, a_inp, cfg = stream.build_module()
            b, b_out = stream.build_plain()
            try:
                calls = random.Random(seed * 7919)
                what = "seed %d" % seed
                assert_same(_state(a, a_out, full=True), _state(b, b_out, full=True),
                            what + " at the start")
                if threads == 1 and tiles == 1:
                    # Single-step on A (with periodic save/restore) vs multi-step on B.
                    done = 0
                    chunk_idx = 0
                    while done < steps:
                        chunk = min(calls.randrange(1, 20), steps - done)
                        outcome_a = None
                        for _ in range(chunk):
                            if a.thread.halted or a.thread.stalled:
                                break
                            outcome_a = _call(a.run, max_instructions=1)
                            if outcome_a is not None:
                                break
                        outcome_b = _call(b.run, max_instructions=chunk)
                        done += chunk
                        chunk_idx += 1
                        where = "%s after %d steps" % (what, done)
                        assert outcome_a == outcome_b, \
                            "%s: single-step ended %r, multi-step %r" % (where, outcome_a, outcome_b)
                        full = chunk_idx % 4 == 0 or outcome_a is not None
                        assert_same(_state(a, a_out, full=full), _state(b, b_out, full=full), where)
                        if outcome_a is not None or a.thread.halted or a.thread.stalled:
                            break
                        if chunk_idx % 5 == 0:
                            a, mod_a = _roundtrip(stream, mod_a, cfg, a_out, a_inp)
                            assert_same(_state(a, a_out, full=True), _state(b, b_out, full=True),
                                        where + " after restore")
                else:
                    # Multi-thread / cluster: identical (budget, quanta) calls with
                    # periodic save/restore round-trips on A.
                    for call in range(steps):
                        budget, quanta = calls.randrange(1, 12), calls.randrange(1, 4)
                        if tiles > 1:
                            outcome_a = _call(a.run, max_instructions=budget, quanta=quanta)
                            outcome_b = _call(b.run, max_instructions=budget, quanta=quanta)
                        else:
                            outcome_a = _call(a.run_round_robin, max_instructions=budget, quanta=quanta)
                            outcome_b = _call(b.run_round_robin, max_instructions=budget, quanta=quanta)
                        full = call % 16 == 15 or outcome_a is not None
                        where = "%s after call %d" % (what, call)
                        assert outcome_a == outcome_b, \
                            "%s: restored ended %r, plain %r" % (where, outcome_a, outcome_b)
                        assert_same(_state(a, a_out, full=full), _state(b, b_out, full=full), where)
                        if outcome_a is not None:
                            break
                        ended = all(t.halted or t.stalled
                                    for tile in (a.tiles if tiles > 1 else [a])
                                    for t in tile.threads)
                        if ended:
                            break
                        if call % 8 == 4:
                            a, mod_a = _roundtrip(stream, mod_a, cfg, a_out, a_inp)
                            assert_same(_state(a, a_out, full=True), _state(b, b_out, full=True),
                                        where + " after restore")
                assert_same(_state(a, a_out, full=True), _state(b, b_out, full=True),
                            what + " at the end")
            finally:
                mod_a.close()
    return run


for _first in range(0, 400, 25):
    test("streams.thread.%03d-%03d" % (_first, _first + 24), batch="chiplet_streams",
         timeout=300.0)(_stream_seeds(_first, 25, threads=1, tiles=1, steps=600))
for _first in range(1000, 1120, 20):
    test("streams.round_robin.%04d-%04d" % (_first, _first + 19), batch="chiplet_streams",
         timeout=300.0)(_stream_seeds(_first, 20, threads=3, tiles=1, steps=60))
for _first in range(2000, 2080, 20):
    test("streams.cluster.%04d-%04d" % (_first, _first + 19), batch="chiplet_streams",
         timeout=300.0)(_stream_seeds(_first, 20, threads=2, tiles=2, steps=60))
for _first in range(3000, 3200, 25):
    test("streams.collector.%04d-%04d" % (_first, _first + 24), batch="chiplet_streams",
         timeout=300.0)(_stream_seeds(_first, 25, threads=1, tiles=1, steps=600,
                                      collector=True))
for _first in range(5000, 5100, 25):
    test("streams.graph.%04d-%04d" % (_first, _first + 24), batch="chiplet_streams",
         timeout=300.0)(_stream_seeds(_first, 25, threads=1, tiles=1, steps=2000, graph=True))
for _first in range(4000, 4060, 20):
    test("streams.collector_threads.%04d-%04d" % (_first, _first + 19), batch="chiplet_streams",
         timeout=300.0)(_stream_seeds(_first, 20, threads=3, tiles=1, steps=80,
                                      collector=True))


@test("streams.library_matches_sources", batch="chiplet_streams")
def test_library_matches_sources():
    """The loaded library carries the digest of the checkout's sources."""
    lib = chiplet.library()
    assert lib.lm1c_source_digest().decode() == chiplet.source_digest()
    assert chiplet.built_digest() == chiplet.source_digest()


# ---------------------------------------------------------------------------
# Batch chiplet_interface: the model's own C interface
# ---------------------------------------------------------------------------

@test("interface.default_layout_and_reset_state", batch="chiplet_interface")
def test_default_layout_and_reset_state():
    """A model made from an empty configuration starts with the standard
    4 MiB layout, zeroed registers, and zeroed Revision 0.2 per-thread state,
    which survives save()/restore()."""
    model = chiplet.Model("")
    mem_size = 4 * 1024 * 1024
    assert model.tiles == 1
    assert model.tile_get(0, chiplet.TILE_THREADS) == 1
    assert model.tile_get(0, chiplet.TILE_MEM_SIZE) == mem_size
    for field, value in ((chiplet.TILE_NURSERY_BASE, chiplet.Emulator.DEFAULT_NURSERY_BASE),
                         (chiplet.TILE_NURSERY_SIZE, chiplet.Emulator.DEFAULT_NURSERY_SIZE),
                         (chiplet.TILE_OLDGEN_BASE, chiplet.Emulator.DEFAULT_OLDGEN_BASE),
                         (chiplet.TILE_OLDGEN_SIZE, chiplet.Emulator.DEFAULT_OLDGEN_SIZE),
                         (chiplet.TILE_OLDGEN_PTR, chiplet.Emulator.DEFAULT_OLDGEN_BASE),
                         (chiplet.TILE_CARD_SHIFT, chiplet.Emulator.DEFAULT_CARD_SHIFT),
                         (chiplet.TILE_GEN_BOUNDARY,
                          chiplet.Emulator.DEFAULT_NURSERY_BASE
                          + chiplet.Emulator.DEFAULT_NURSERY_SIZE),
                         (chiplet.TILE_CARD_TABLE_SIZE,
                          mem_size >> chiplet.Emulator.DEFAULT_CARD_SHIFT)):
        assert model.tile_get(0, field) == value, (field, model.tile_get(0, field), value)
    expected_templates = [0] * 256
    expected_templates[0] = make_header(HDR_CONS, 2, 0)
    expected_templates[1] = make_header(HDR_CLOSURE, 0, 1)
    expected_templates[2] = make_header(HDR_VECTOR, 0, 2)
    assert [model.template(0, i) for i in range(256)] == expected_templates
    expected_regs = [0] * 32
    expected_regs[26] = chiplet.Emulator.DEFAULT_NURSERY_BASE
    expected_regs[25] = (chiplet.Emulator.DEFAULT_NURSERY_BASE
                         + chiplet.Emulator.DEFAULT_NURSERY_CHUNK)
    assert model.regs(0, 0) == expected_regs
    for field in (chiplet.THREAD_PRIV_MODE, chiplet.THREAD_SAVED_PRIV_MODE,
                  chiplet.THREAD_RAW_MASK, chiplet.THREAD_RSP,
                  chiplet.THREAD_RSP_BASE, chiplet.THREAD_RSP_LIMIT):
        assert model.thread_get(0, 0, field) == 0

    # Round-trip all Revision 0.2 thread fields through Module.save() / restore()
    mod1 = chiplet.Module("mem=64K")
    mod2 = chiplet.Module("mem=64K")
    try:
        vals = (
            (chiplet.THREAD_PRIV_MODE, 1),
            (chiplet.THREAD_SAVED_PRIV_MODE, 1),
            (chiplet.THREAD_RAW_MASK, 0xA5A5_5A5A),
            (chiplet.THREAD_RSP, 0x3F80),
            (chiplet.THREAD_RSP_BASE, 0x3000),
            (chiplet.THREAD_RSP_LIMIT, 0x4000),
        )
        for field, val in vals:
            mod1.model.thread_set(0, 0, field, val)
        assert mod2.restore(mod1.save())
        for field, val in vals:
            assert mod2.model.thread_get(0, 0, field) == val
    finally:
        mod1.close()
        mod2.close()


@test("interface.sizes_come_from_the_configuration", batch="chiplet_interface")
def test_sizes_come_from_the_configuration():
    """Tiles, threads, memory, the layout and the queues' depth come from
    the configuration string, with K, M and G for binary units."""
    model = chiplet.Model("tiles=3, threads=4, mem=1M, tile_id=0x10, nursery_base=64K,"
                          "nursery_size=0x800, oldgen_base=0x20000, oldgen_size=128K,"
                          "card_shift=7, queue_depth=2")
    assert model.tiles == 3
    for tile in range(3):
        assert model.tile_get(tile, chiplet.TILE_ID) == 0x10 + tile
        assert model.tile_get(tile, chiplet.TILE_THREADS) == 4
        assert model.tile_get(tile, chiplet.TILE_MEM_SIZE) == 1 << 20
        assert model.tile_get(tile, chiplet.TILE_CARD_TABLE_SIZE) == (1 << 20) >> 7
        assert model.tile_get(tile, chiplet.TILE_GEN_BOUNDARY) == 0x10800
        # Each thread's slice of the nursery, the last to its end.
        slices = [model.thread_get(tile, t, chiplet.THREAD_SLICE_BASE) for t in range(4)]
        assert slices == [0x10000, 0x10200, 0x10400, 0x10600]
        assert model.reg(tile, 3, 25) == 0x10800
    for value in (1, 2, 3):   # a queue of depth 2 drops its oldest on a third push
        model.queue_push(0, 1, value)
    assert model.queue(0, 1) == [2, 3]


@test("interface.configurations_it_refuses", batch="chiplet_interface")
def test_configurations_it_refuses():
    """A configuration the model cannot hold is refused with its reason."""
    for config, reason in (("speed=3", "unknown configuration key"),
                           ("tiles", "not key=value"),
                           ("mem=12x", "takes a number"),
                           ("mem=-8", "takes a number"),
                           ("mem=12", "8-byte words"),
                           ("tiles=0", "at least one tile"),
                           ("threads=0", "at least one thread"),
                           ("card_shift=64", "at most 63"),
                           ("queue_depth=0", "at least one message"),
                           ("nursery_chunk=12", "nursery_chunk is a multiple of 8"),
                           ("runtime=2", "runtime is 0 or 1"),
                           ("queue_entries=0", "queue_entries lies from 1"),
                           ("heap_block=32", "heap_block and region_bytes"),
                           ("region_bytes=100", "heap_block and region_bytes"),
                           ("hold_gap=0", "nanoseconds above zero"),
                           ("nursery_base=0x80000,oldgen_base=0x30000", "old-gen lies below")):
        try:
            chiplet.Model(config)
        except ValueError as exc:
            assert reason in str(exc), (config, str(exc))
        else:
            raise AssertionError("%r was accepted" % config)


@test("interface.host_callbacks_are_optional", batch="chiplet_interface")
def test_host_callbacks_are_optional():
    """Without a console the console traps are unhandled ones and stand, and
    without a block device TRAP 0x82 answers fixnum -1 in r0."""
    model = chiplet.Model("mem=64K")
    code = b"".join(w.to_bytes(4, "little") for w in (
        encode_x(Op.TRAP, 0x82), encode_x(Op.TRAP, 0x80), encode_x(Op.HALT_NOP, 0)))
    model.write(0, 0, code)
    result = model.run(0)
    assert result.stop == chiplet.STOP_TRAP and result.trap == 0x80 and result.executed == 1
    assert model.reg(0, 0, 0) == tag_fixnum(-1) & WORD_MASK
    assert model.thread_get(0, 0, chiplet.THREAD_PC) == 4


@test("interface.bad_indices_are_refused", batch="chiplet_interface")
def test_bad_indices_are_refused():
    """A tile, thread, register, template or memory range the model lacks
    is refused rather than read or written."""
    model = chiplet.Model("tiles=2,threads=2,mem=64K")
    for call in (lambda: model.tile_get(2, chiplet.TILE_ID),
                 lambda: model.thread_get(0, 2, chiplet.THREAD_PC),
                 lambda: model.reg(0, 0, 32),
                 lambda: model.template(0, 256),
                 lambda: model.read(0, 64 * 1024 - 4, 8),
                 lambda: model.tile_set(0, chiplet.TILE_MEM_SIZE, 8),
                 lambda: model.tile_set(0, chiplet.TILE_CARD_SHIFT, 64),
                 lambda: model.run_round_robin(0, 10, 0)):
        try:
            call()
        except ValueError:
            pass
        else:
            raise AssertionError("an index the model lacks was taken")
