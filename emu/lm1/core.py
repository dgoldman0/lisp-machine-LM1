# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""LM-1 thread context and register file.

A ThreadContext holds the full execution state for one hardware thread:
32 GPRs, special registers, and bookkeeping.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from .word import WORD_MASK, NIL


# Register aliases (per spec/02-isa.md § 2.1)
REG_SP = 30
REG_FP = 29
REG_LR = 28
REG_TP = 27
REG_NP = 26   # nursery pointer
REG_NL = 25   # nursery limit

# Entries in a tile's header-template table.  SET_TEMPLATE names an entry
# with eight bits, and an allocation's template index past the table reads
# a zero template.
HEADER_TEMPLATES = 256


@dataclass
class ThreadContext:
    """Execution state for one LM-1 hardware thread."""

    # General-purpose registers r0–r31 (each a 64-bit tagged word)
    regs: list[int] = field(default_factory=lambda: [0] * 32)

    # Program counter
    pc: int = 0

    # INSTRET, the instructions this thread has retired: a fault and a RECV
    # that waits retire nothing (spec/02-isa.md section 11.6).  CYCLE is the
    # core's, the tile's instruction_count.
    instret: int = 0

    # Halted flag
    halted: bool = False

    # Stalled flag (Phase 5: thread stalled on empty RECV queue)
    stalled: bool = False
    # The value of the descriptor of the queue the RECV waits on, tile * 4 +
    # queue, or -1
    stall_queue: int = -1

    # Trap state
    trap_table_base: int = 0
    trap_cause: int = 0
    trap_pc: int = 0          # saved PC on trap entry
    in_trap: bool = False

    # Tile / thread identity
    tile_id: int = 0
    thread_id: int = 0

    # Header-template table (indexed by 16-bit template index).  Each entry
    # is a full 64-bit header word.  The emulator gives every thread of a
    # tile the same list, the tile's one table.
    header_templates: list[int] = field(default_factory=lambda: [0] * HEADER_TEMPLATES)

    # -- Register access helpers --

    def get_reg(self, idx: int) -> int:
        return self.regs[idx & 0x1F]

    def set_reg(self, idx: int, value: int) -> None:
        idx &= 0x1F
        if idx == 0:
            # r0 is always 0 (hardwired zero — common RISC convention)
            # Actually, the LM-1 spec does NOT hardwire r0 to zero.
            # All 32 regs are general-purpose.  So we allow writes to r0.
            pass
        self.regs[idx] = value & WORD_MASK

    # -- Named register shortcuts --

    @property
    def sp(self) -> int:
        return self.regs[REG_SP]

    @sp.setter
    def sp(self, v: int) -> None:
        self.regs[REG_SP] = v & WORD_MASK

    @property
    def fp(self) -> int:
        return self.regs[REG_FP]

    @fp.setter
    def fp(self, v: int) -> None:
        self.regs[REG_FP] = v & WORD_MASK

    @property
    def lr(self) -> int:
        return self.regs[REG_LR]

    @lr.setter
    def lr(self, v: int) -> None:
        self.regs[REG_LR] = v & WORD_MASK

    @property
    def np(self) -> int:
        return self.regs[REG_NP]

    @np.setter
    def np(self, v: int) -> None:
        self.regs[REG_NP] = v & WORD_MASK

    @property
    def nl(self) -> int:
        return self.regs[REG_NL]

    @nl.setter
    def nl(self, v: int) -> None:
        self.regs[REG_NL] = v & WORD_MASK

    def dump_regs(self) -> str:
        """Pretty-print all registers."""
        lines = [f"  PC  = {self.pc:#010x}  instret = {self.instret}"]
        for i in range(0, 32, 4):
            parts = []
            for j in range(4):
                r = i + j
                v = self.regs[r]
                parts.append(f"r{r:<2d}={v:#018x}")
            lines.append("  " + "  ".join(parts))
        return "\n".join(lines)
