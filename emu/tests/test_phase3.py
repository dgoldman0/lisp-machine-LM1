# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""Phase 3 tests — traps, PUSH.MULTI/POP.MULTI, write barrier, nursery GC.

Milestone: allocate until nursery overflows 10×, live objects survive.
"""

import io

from lm1.testing.harness import test
from lm1.chiplet import Emulator, EMU_TRAP_PUTCHAR
from lm1.decode import (
    Op, encode_r, encode_i, encode_s, encode_b, encode_x,
    FUNC_ADD, FUNC_SUB, FUNC_DIV,
    FUNC_ADD_FIX, FUNC_SUB_FIX,
    FUNC_FIX_TAG, FUNC_FIX_UNTAG, FUNC_MOV,
    FUNC_CMP, FUNC_EQ,
    FUNC_MKCAP, FUNC_CHKCAP, FUNC_NARROW, FUNC_SEAL, FUNC_UNSEAL,
    PERM_R, PERM_W, PERM_X, PERM_STORE_REF, PERM_SEAL,
    FUNC_PUSH, FUNC_POP, FUNC_PUSH_RAW, FUNC_POP_RAW,
    FUNC_TRAP_CAUSE, FUNC_TRAP_PC,
    FUNC_ERET_NEXT,
    CTL_TRAP_TABLE, CTL_TEMPLATE, CTL_CARD_BASE, CTL_CARD_SHIFT,
    CTL_GEN_BOUNDARY, CTL_QUEUE_BASE, CTL_THREAD_START, CTL_THREAD_ARG,
    CTL_THREAD_CTRL, CTL_PRIV_MODE, CTL_RAW_MASK, CTL_RSP,
    CTL_RSP_BASE, CTL_RSP_LIMIT,
    BR_T, BR_NIL, BR_FIX_EQ, BR_FIX_GT,
)
from lm1.word import (
    NIL, T, tag_fixnum, untag_fixnum,
    is_cons_ref, is_ref, is_any_ref, ref_address, make_ref,
    make_header, HDR_CONS, HDR_VECTOR, HDR_CLOSURE, HDR_CAP_DESC, HDR_EXTENDED,
    HDR_RECORD, HDR_BYTEVEC,
    CAP_R, CAP_W, CAP_BOUNDED,
    header_shape_id, header_subtype, header_size,
    is_header, WORD_MASK,
)
from lm1.traps import (
    LM1Trap, TRAP_NOT_FIXNUM, TRAP_FIXNUM_OVERFLOW, TRAP_DIVIDE_BY_ZERO,
    TRAP_NOT_REF, TRAP_NOT_CONS, TRAP_NOT_CLOSURE, TRAP_NURSERY_OVERFLOW,
    TRAP_CAPABILITY_VIOLATION, TRAP_PRIVILEGE,
    TRAP_STACK_OVERFLOW, TRAP_STACK_UNDERFLOW,
    TRAP_UNIMPLEMENTED, TRAP_USER,
)


# -------------------------------------------------------------------
# Helpers
# -------------------------------------------------------------------

# Memory layout for Phase 3 tests:
#   0x00000 - 0x07FFF  : code + data (32 KiB)
#   0x08000 - 0x0FFFF  : stack (grows down from 0x10000)
#   0x10000 - 0x1FFFF  : nursery (64 KiB)
#   0x20000 - 0x3FFFF  : old-gen (128 KiB)
#   0x40000 - 0x40FFF  : trap table (4 KiB, enough for 256 entries × 8)
#   0x50000 - 0x51FFF  : card table, where a test configures one in memory
#                        (one byte per 64-byte card of the 512 KiB)
NURSERY_BASE = 0x1_0000
NURSERY_SIZE = 0x1_0000
OLDGEN_BASE  = 0x2_0000
OLDGEN_SIZE  = 0x2_0000
STACK_TOP    = 0x1_0000   # stack grows down from here
TRAP_TABLE   = 0x4_0000
CARD_TABLE   = 0x5_0000
CODE_BASE    = 0x0


def _emu(**kw):
    """Create an Emulator with nursery + old-gen for testing."""
    return Emulator(
        mem_size=512 * 1024,       # 512 KiB
        nursery_base=NURSERY_BASE,
        nursery_size=NURSERY_SIZE,
        oldgen_base=OLDGEN_BASE,
        oldgen_size=OLDGEN_SIZE,
        **kw,
    )


def _load_and_run(emu, program, *, base=CODE_BASE, max_instructions=100_000):
    """Load instructions at `base` and run."""
    for i, insn in enumerate(program):
        emu.mem.store_u32(base + i * 4, insn)
    emu.thread.pc = base
    emu.thread.sp = STACK_TOP
    emu.run(max_instructions=max_instructions)


def _alloc_cons_x(rd):
    """Encode ALLOC.CONS instruction."""
    payload = (rd & 0x1F) << 21
    return encode_x(Op.ALLOC_CONS, payload)


def _alloc_x(rd, n_words, tmpl_idx):
    """Encode ALLOC instruction."""
    payload = ((rd & 0x1F) << 21) | ((n_words & 0x1F) << 16) | (tmpl_idx & 0xFFFF)
    return encode_x(Op.ALLOC, payload)


def _allocv_x(rd, rs_len, tmpl_idx):
    """Encode ALLOCV instruction."""
    payload = ((rd & 0x1F) << 21) | ((rs_len & 0x1F) << 16) | (tmpl_idx & 0xFFFF)
    return encode_x(Op.ALLOCV, payload)


def _run_at(emu, program, *, base=0x200, max_instructions=100):
    """Load a further program at `base`, clear of the first, and run it with
    the registers the first one left."""
    for i, insn in enumerate(program):
        emu.mem.store_u32(base + i * 4, insn)
    emu.thread.pc = base
    emu.thread.halted = False
    emu.run(max_instructions=max_instructions)


def _old_vector(emu, n_fields):
    """Place an n-field vector of nils in old-gen and return its ref.

    The allocator puts new objects in the nursery, and only a collection
    moves them to old-gen.  Writing one at old-gen's bump pointer stands in
    for an object an earlier collection promoted, and moving the pointer
    past it keeps a later collection from copying over it.
    """
    addr = emu.oldgen_ptr
    emu.mem.store_word(addr, make_header(HDR_VECTOR, n_fields, 0))
    for i in range(n_fields):
        emu.mem.store_word(addr + (i + 1) * 8, NIL)
    emu.oldgen_ptr = addr + (n_fields + 1) * 8
    return make_ref(addr)


def _old_cons(emu):
    """Place a cons of two nils in old-gen, as `_old_vector` places a vector."""
    addr = emu.oldgen_ptr
    emu.mem.store_word(addr, emu.thread.header_templates[0])
    emu.mem.store_word(addr + 8, NIL)
    emu.mem.store_word(addr + 16, NIL)
    emu.oldgen_ptr = addr + 24
    return make_ref(addr, cons=True)


# ===================================================================
# Batch: phase3_trap — trap table dispatch and ERET
# ===================================================================

@test("trap_dispatch_basic", batch="phase3_trap")
def test_trap_dispatch_basic():
    """TRAP instruction dispatches through trap table, handler runs, ERET returns."""
    emu = _emu()
    t = emu.thread

    # Install a trap handler for TRAP_DIVIDE_BY_ZERO (code 0x03)
    # Handler at address 0x100: just sets r5 = 42 and ERETes
    handler_addr = 0x100
    emu.mem.store_word(TRAP_TABLE + 0x03 * 8, handler_addr)
    t.trap_table_base = TRAP_TABLE

    # Handler code at 0x100:
    handler = [
        encode_i(Op.LI, 5, 0, tag_fixnum(42) & 0xFFFF),  # r5 = fixnum(42)
        # Advance trap_pc past the faulting instruction (ARITH_RAW DIV)
        # Read trap_pc into r6, add 4, write back... actually ERET returns
        # to trap_pc which is the faulting instruction. We need to skip it.
        # SYS_INFO: rd=r6, sub=TRAP_PC(4)
        encode_i(Op.SYS_INFO, 6, FUNC_TRAP_PC, 0),  # r6 = trap_pc
        encode_r(Op.ARITH_RAW, 6, 6, 7, FUNC_ADD),   # r6 = r6 + r7 (r7=4)
        # Store r6 back as trap_pc... we can't write trap_pc from LM-1.
        # Simpler: just ERET with trap_pc pointing at the NOP after the div.
        encode_x(Op.ERET, 0),
    ]
    for i, insn in enumerate(handler):
        emu.mem.store_u32(handler_addr + i * 4, insn)

    # Main code: try to divide by zero → trap → handler sets r5=42 → ERET
    # ERET returns to the faulting instruction (DIV by zero), which will
    # trap again. To avoid infinite loop, put something the handler can fix.
    #
    # Better approach: the main code does:
    #   r1 = 10, r2 = 0 → DIV (traps)
    #   → handler sets r5 = 42, ERET returns to the DIV instruction
    #   → it traps again... infinite loop.
    #
    # Solution: have the handler skip the faulting instruction.
    # Since we can't write trap_pc, let's do it differently.
    # The handler can modify the divisor so the retry succeeds.
    #
    # Handler: set r2 = 2 (fix the divisor), then ERET (retries the DIV)
    handler2 = [
        encode_i(Op.LI, 5, 0, tag_fixnum(42) & 0xFFFF),  # r5 = marker
        encode_i(Op.LI, 2, 0, 2),                         # r2 = 2 (fix divisor)
        encode_x(Op.ERET, 0),
    ]
    for i, insn in enumerate(handler2):
        emu.mem.store_u32(handler_addr + i * 4, insn)

    # Main code
    main = [
        encode_i(Op.LI, 1, 0, 10),           # r1 = 10
        encode_i(Op.LI, 2, 0, 0),            # r2 = 0
        encode_r(Op.ARITH_RAW, 3, 1, 2, FUNC_DIV),  # r3 = r1 / r2 → trap!
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, main)

    assert t.regs[5] == tag_fixnum(42) & WORD_MASK, f"Handler marker not set: r5={t.regs[5]:#x}"
    assert t.regs[3] == 5, f"DIV 10/2 should give 5, got {t.regs[3]}"


@test("trap_cause_read", batch="phase3_trap")
def test_trap_cause_read():
    """Trap handler can read trap_cause via SYS_INFO."""
    emu = _emu()
    t = emu.thread

    handler_addr = 0x100
    emu.mem.store_word(TRAP_TABLE + 0x03 * 8, handler_addr)
    t.trap_table_base = TRAP_TABLE

    # Handler: read trap cause into r10, fix divisor, ERET
    handler = [
        encode_i(Op.SYS_INFO, 10, FUNC_TRAP_CAUSE, 0),  # r10 = trap_cause
        encode_i(Op.LI, 2, 0, 1),                        # r2 = 1 (fix divisor)
        encode_x(Op.ERET, 0),
    ]
    for i, insn in enumerate(handler):
        emu.mem.store_u32(handler_addr + i * 4, insn)

    main = [
        encode_i(Op.LI, 1, 0, 10),
        encode_i(Op.LI, 2, 0, 0),
        encode_r(Op.ARITH_RAW, 3, 1, 2, FUNC_DIV),  # trap: div by zero
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, main)

    assert t.regs[10] == TRAP_DIVIDE_BY_ZERO, \
        f"trap_cause should be {TRAP_DIVIDE_BY_ZERO:#x}, got {t.regs[10]:#x}"


@test("eret_resumes_correctly", batch="phase3_trap")
def test_eret_resumes_correctly():
    """ERET returns to the faulting instruction and execution continues."""
    emu = _emu()
    t = emu.thread

    handler_addr = 0x100
    emu.mem.store_word(TRAP_TABLE + 0x03 * 8, handler_addr)
    t.trap_table_base = TRAP_TABLE

    # Handler: fix divisor and ERET
    handler = [
        encode_i(Op.LI, 2, 0, 5),   # r2 = 5
        encode_x(Op.ERET, 0),
    ]
    for i, insn in enumerate(handler):
        emu.mem.store_u32(handler_addr + i * 4, insn)

    # Main: div by zero traps, handler fixes, retry succeeds, then set r4
    main = [
        encode_i(Op.LI, 1, 0, 100),          # r1 = 100
        encode_i(Op.LI, 2, 0, 0),            # r2 = 0
        encode_r(Op.ARITH_RAW, 3, 1, 2, FUNC_DIV),  # r3 = 100/0 → trap → 100/5
        encode_i(Op.LI, 4, 0, 0x55),         # r4 = 0x55 (proves we continued)
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, main)

    assert t.regs[3] == 20, f"Expected 100/5=20, got {t.regs[3]}"
    assert t.regs[4] == 0x55, f"Execution didn't continue past trap: r4={t.regs[4]:#x}"


@test("explicit_trap_resumes_after_itself", batch="phase3_trap")
def test_explicit_trap_resumes_after_itself():
    """ERET after an explicit TRAP resumes at the instruction after it, as
    a system call returns, while ERET after a fault retries the faulting
    instruction."""
    emu = _emu()
    t = emu.thread
    handler_addr = 0x100
    emu.mem.store_word(TRAP_TABLE + 0x42 * 8, handler_addr)
    t.trap_table_base = TRAP_TABLE
    for i, insn in enumerate([encode_i(Op.LI, 5, 0, 0x55), encode_x(Op.ERET, 0)]):
        emu.mem.store_u32(handler_addr + i * 4, insn)
    _load_and_run(emu, [
        encode_x(Op.TRAP, 0x42),
        encode_i(Op.LI, 6, 0, 0x66),
        encode_x(Op.HALT_NOP, 0),
    ], max_instructions=100)
    assert t.halted, "ERET returned to the TRAP and ran it again"
    assert t.regs[5] == 0x55 and t.regs[6] == 0x66
    assert t.trap_pc == 4 and t.trap_cause == 0x42
    assert emu.instruction_count == 5   # TRAP, LI, ERET, LI, HALT


@test("nursery_overflow_runs_installed_handler", batch="phase3_trap")
def test_nursery_overflow_runs_installed_handler():
    """A runtime that installed a handler for TRAP_NURSERY_OVERFLOW gets the
    trap, and the emulator's own collection, which stands in for an absent
    runtime, stays out of the way.  The handler here empties the nursery
    and ERET retries the allocation."""
    emu = Emulator(mem_size=512 * 1024, nursery_base=NURSERY_BASE, nursery_size=48,
                   oldgen_base=OLDGEN_BASE, oldgen_size=OLDGEN_SIZE)
    t = emu.thread
    handler_addr = 0x100
    emu.mem.store_word(TRAP_TABLE + TRAP_NURSERY_OVERFLOW * 8, handler_addr)
    t.trap_table_base = TRAP_TABLE
    for i, insn in enumerate([
        encode_i(Op.LI, 20, 0, 0x77),
        encode_i(Op.LUI, 26, 0, NURSERY_BASE >> 16),   # np = nursery base
        encode_x(Op.ERET, 0),
    ]):
        emu.mem.store_u32(handler_addr + i * 4, insn)
    _load_and_run(emu, [
        _alloc_cons_x(1),
        _alloc_cons_x(2),
        _alloc_cons_x(3),          # overflows: the handler runs, the retry fits
        encode_x(Op.HALT_NOP, 0),
    ])
    assert t.halted
    assert emu.gc_count == 0, f"The emulator collected {emu.gc_count} times"
    assert t.regs[20] == 0x77, "The installed handler did not run"
    assert t.trap_cause == TRAP_NURSERY_OVERFLOW and t.trap_pc == 8
    assert ref_address(t.regs[3]) == NURSERY_BASE


@test("eret_next_resumes_after_the_fault", batch="phase3_trap")
def test_eret_next_resumes_after_the_fault():
    """ERET.NEXT resumes at the saved PC + 4, so a handler that carries out
    the faulting instruction itself, as a generic + does, goes on after it
    (spec/03-core.md section 6.3).  The fault still saves its own PC, and
    ERET.NEXT leaves the handler as ERET does."""
    emu = _emu()
    t = emu.thread
    handler_addr = 0x100
    emu.mem.store_word(TRAP_TABLE + 0x01 * 8, handler_addr)   # TRAP_NOT_FIXNUM
    t.trap_table_base = TRAP_TABLE
    for i, insn in enumerate([
        encode_r(Op.ARITH_RAW, 3, 1, 2, FUNC_ADD),             # r3 = r1 + r2, raw
        encode_r(Op.ERET, 0, 0, 0, FUNC_ERET_NEXT),
    ]):
        emu.mem.store_u32(handler_addr + i * 4, insn)
    _load_and_run(emu, [
        encode_i(Op.LI, 1, 0, 7),                               # no fixnum
        encode_i(Op.LI, 2, 0, tag_fixnum(5) & 0xFFFF),
        encode_r(Op.ARITH_FIX, 3, 1, 2, FUNC_ADD_FIX),          # traps at 8
        encode_i(Op.ADD_FIX_IMM, 4, 4, tag_fixnum(1) & 0xFFFF), # runs once
        encode_x(Op.HALT_NOP, 0),
    ], max_instructions=100)
    assert t.halted, "ERET.NEXT went back to the ADD.FIX"
    assert t.regs[3] == 17 and t.regs[4] == tag_fixnum(1)
    assert t.trap_pc == 8 and t.trap_cause == 0x01 and not t.in_trap
    assert emu.instruction_count == 7   # LI, LI, ADD.FIX, ADD, ERET.NEXT, ADD.FIX.IMM, HALT


@test("eret_outside_handler_or_reserved_func_traps", batch="phase3_trap")
def test_eret_outside_handler_or_reserved_func_traps():
    """ERET.NEXT outside a handler traps as ERET does, and an ERET whose
    func names neither ERET nor ERET.NEXT is reserved and traps
    TRAP_UNIMPLEMENTED, leaving the handler's state as it was."""
    emu = _emu()
    try:
        _load_and_run(emu, [encode_r(Op.ERET, 0, 0, 0, FUNC_ERET_NEXT),
                            encode_x(Op.HALT_NOP, 0)], max_instructions=10)
    except LM1Trap as trap:
        assert trap.code == TRAP_UNIMPLEMENTED, f"Wrong trap: {trap.code:#x}"
    else:
        raise AssertionError("ERET.NEXT outside a handler returned")
    emu = _emu()
    t = emu.thread
    t.in_trap, t.trap_pc = True, 0x200
    try:
        _load_and_run(emu, [encode_r(Op.ERET, 0, 0, 0, 2), encode_x(Op.HALT_NOP, 0)],
                      max_instructions=10)
    except LM1Trap as trap:
        assert trap.code == TRAP_UNIMPLEMENTED, f"Wrong trap: {trap.code:#x}"
    else:
        raise AssertionError("ERET with func 2 returned")
    assert t.in_trap and t.pc == 0, "the reserved ERET left the handler"


@test("double_trap_halts_preserving_original_state", batch="phase3_trap")
def test_double_trap_halts_preserving_original_state():
    """A second trap raised while in_trap=True halts fail-closed without
    entering the second handler or overwriting trap_pc/trap_cause/saved_priv_mode."""
    emu = _emu()
    t = emu.thread
    handler1 = 0x100
    handler2 = 0x200
    emu.mem.store_word(TRAP_TABLE + 0x01 * 8, handler1)  # TRAP_NOT_FIXNUM
    emu.mem.store_word(TRAP_TABLE + 0x03 * 8, handler2)  # TRAP_DIVIDE_BY_ZERO
    t.trap_table_base = TRAP_TABLE
    # handler1: mark r2 = 0x2222, then divide by zero -> double trap!
    for i, insn in enumerate([
        encode_i(Op.LI, 2, 0, 0x2222),
        encode_r(Op.ARITH_RAW, 3, 1, 0, FUNC_DIV),
        encode_i(Op.LI, 2, 0, 0x7777),
        encode_x(Op.HALT_NOP, 0),
    ]):
        emu.mem.store_u32(handler1 + i * 4, insn)
    # handler2 must never be entered
    for i, insn in enumerate([
        encode_i(Op.LI, 4, 0, 0x4444),
        encode_x(Op.HALT_NOP, 0),
    ]):
        emu.mem.store_u32(handler2 + i * 4, insn)
    # User mode drops to priv_mode=1, then triggers TRAP_NOT_FIXNUM at PC=16
    try:
        _load_and_run(emu, [
            encode_i(Op.LI, 1, 0, 1),
            encode_i(Op.CTL_WR, 1, 0, CTL_PRIV_MODE),
            encode_i(Op.LI, 1, 0, 7),                             # non-fixnum
            encode_i(Op.LI, 5, 0, tag_fixnum(5) & 0xFFFF),
            encode_r(Op.ARITH_FIX, 6, 1, 5, FUNC_ADD_FIX),        # faults at PC=16
            encode_x(Op.HALT_NOP, 0),
        ], max_instructions=50)
    except LM1Trap as trap:
        assert trap.code == 0x03, f"expected nested DIVIDE_BY_ZERO, got {trap.code:#x}"
    else:
        raise AssertionError("double trap did not halt fail-closed")
    assert t.in_trap, "in_trap cleared on double trap"
    assert t.trap_cause == 0x01, f"original trap_cause clobbered: {t.trap_cause:#x}"
    assert t.trap_pc == 16, f"original trap_pc clobbered: {t.trap_pc:#x}"
    assert t.saved_priv_mode == 1, f"original saved_priv_mode clobbered: {t.saved_priv_mode}"
    assert t.regs[2] == 0x2222 and t.regs[4] == 0


# Encodings whose selecting field names no instruction (spec/07-encoding.md
# section 2), and an opcode and system trap codes none has.
_RESERVED = (
    ("ARITH.FIX func 4", encode_r(Op.ARITH_FIX, 3, 1, 2, 4)),
    ("CMP.TAGGED func 2", encode_r(Op.CMP_TAGGED, 3, 1, 2, 2)),
    ("FIX.CONV func 3", encode_r(Op.FIX_CONV, 3, 1, 0, 3)),
    ("CTL.RD ctl_id 0x0F", encode_i(Op.CTL_RD, 3, 0, 0x0F)),
    ("CTL.WR ctl_id 0xFF", encode_i(Op.CTL_WR, 3, 0, 0xFF)),
    ("LD.CAR/CDR imm 2", encode_i(Op.LD_CAR_CDR, 3, 4, 2)),
    ("ST.CAR/CDR field 2", encode_s(Op.ST_CAR_CDR, 4, 1, 2)),
    ("FAA func 1", encode_r(Op.FAA_FENCE, 3, 5, 1, 1)),
    ("ARITH.RAW func 5", encode_r(Op.ARITH_RAW, 3, 1, 2, 5)),
    ("BITWISE func 7", encode_r(Op.BITWISE, 3, 1, 2, 7)),
    ("BR.COND cond 6", encode_b(Op.BR_COND, 1, 6, 2)),
    ("PUSH/POP func 4", encode_r(Op.PUSH_POP, 3, 0, 0, 4)),
    ("PUSH.MULTI bank 2", encode_i(Op.PUSH_MULTI, 2, 0, 0x0001)),
    ("POP.MULTI bank 31", encode_i(Op.POP_MULTI, 31, 0, 0xFFFF)),
    ("ERET func 2", encode_r(Op.ERET, 0, 0, 0, 2)),
    ("SYS.INFO sub 16", encode_i(Op.SYS_INFO, 3, 16, 0)),
    ("HALT/NOP selector 2", encode_x(Op.HALT_NOP, 2 << 21)),
    ("TRAP 0x97", encode_x(Op.TRAP, 0x97)),
    ("TRAP 0xA0", encode_x(Op.TRAP, 0xA0)),
    ("CAP func 5", encode_r(Op.CAP, 3, 1, 2, 5)),
    ("CAP func 31", encode_r(Op.CAP, 3, 1, 2, 31)),
)


@test("reserved_encodings_trap_unimplemented", batch="phase3_trap")
def test_reserved_encodings_trap_unimplemented():
    """Each reserved encoding traps TRAP_UNIMPLEMENTED, 0x7E, before it does
    anything: its destination, SP, memory and the PC stay as they were, and
    the handler sees the cause and the instruction's own PC."""
    for what, word in _RESERVED:
        emu = _emu()
        t = emu.thread
        handler_addr = 0x100
        emu.mem.store_word(TRAP_TABLE + TRAP_UNIMPLEMENTED * 8, handler_addr)
        t.trap_table_base = TRAP_TABLE
        emu.mem.store_u32(handler_addr, encode_x(Op.HALT_NOP, 0))
        cons = make_ref(0x8000, cons=True)
        emu.mem.store_word(0x8000, make_header(HDR_CONS, 2, 0))
        t.regs[1], t.regs[2], t.regs[3] = tag_fixnum(3), tag_fixnum(4), 0x77
        t.regs[4], t.regs[5] = cons, 0x9000
        emu.mem.store_word(0x9000, tag_fixnum(10))
        # The words a wrongly decoded store, FAA or push would write.
        watched = [0x8000, 0x8008, 0x8010, 0x8018, 0x8020, 0x9000] + \
                  [STACK_TOP - 8 * i for i in range(1, 17)]
        before = [emu.mem.load_word(a) for a in watched]
        _load_and_run(emu, [encode_i(Op.LI, 6, 0, 0x66), word,
                            encode_x(Op.HALT_NOP, 0)], max_instructions=10)
        assert TRAP_UNIMPLEMENTED == 0x7E
        assert t.trap_cause == TRAP_UNIMPLEMENTED, f"{what}: cause {t.trap_cause:#x}"
        assert t.trap_pc == 4, f"{what}: saved PC {t.trap_pc:#x}"
        assert t.regs[3] == 0x77 and t.sp == STACK_TOP, f"{what} changed a register"
        assert t.regs[1:6] == [tag_fixnum(3), tag_fixnum(4), 0x77, cons, 0x9000], what
        assert [emu.mem.load_word(a) for a in watched] == before, f"{what} wrote memory"


@test("system_trap_codes", batch="phase3_trap")
def test_system_trap_codes():
    """A TRAP code below 0x80 vectors through the trap table and resumes
    after the TRAP, TRAP_STACK_OVERFLOW (0x70) and TRAP_USER (0x7F) among
    them; from 0x80 up the core carries the code out itself, so 0x95
    records the queue base that SYS_INFO 8 reads back, and a code no system
    trap has faults with TRAP_UNIMPLEMENTED at the TRAP's own PC."""
    emu = _emu()
    t = emu.thread
    handler_addr = 0x100
    for code in (TRAP_STACK_OVERFLOW, TRAP_USER, TRAP_UNIMPLEMENTED):
        emu.mem.store_word(TRAP_TABLE + code * 8, handler_addr)
    t.trap_table_base = TRAP_TABLE
    for i, insn in enumerate([
        encode_i(Op.SYS_INFO, 20, FUNC_TRAP_CAUSE, 0),
        encode_r(Op.ARITH_RAW, 21, 21, 20, FUNC_ADD),   # r21 += cause
        encode_i(Op.SYS_INFO, 22, FUNC_TRAP_PC, 0),     # the last saved PC
        encode_r(Op.ERET, 0, 0, 0, FUNC_ERET_NEXT),
    ]):
        emu.mem.store_u32(handler_addr + i * 4, insn)
    assert (TRAP_STACK_OVERFLOW, TRAP_USER) == (0x70, 0x7F)
    _load_and_run(emu, [
        encode_x(Op.TRAP, TRAP_STACK_OVERFLOW),   # 0x00: resumes at 0x08
        encode_i(Op.LI, 9, 0, 0x99),               # skipped by ERET.NEXT
        encode_x(Op.TRAP, TRAP_USER),              # 0x08: resumes at 0x10
        encode_i(Op.LI, 9, 0, 0x99),               # skipped
        encode_i(Op.LUI, 1, 0, 0x0001),            # 0x10: r1 = 0x10000
        encode_x(Op.TRAP, 0x95),                   # SET_QUEUE_BASE
        encode_i(Op.SYS_INFO, 7, 8, 0),            # QUEUE_BASE
        encode_x(Op.TRAP, 0xA0),                   # 0x1C: reserved, a fault
        encode_x(Op.HALT_NOP, 0),
    ], max_instructions=100)
    assert t.halted and t.regs[9] == 0, "ERET.NEXT after an explicit TRAP skips one"
    assert t.regs[21] == 0x70 + 0x7F + 0x7E
    assert t.regs[22] == 0x1C, f"the reserved code saved {t.regs[22]:#x}"
    assert t.regs[7] == 0x10000, f"QUEUE_BASE read {t.regs[7]:#x}"


@test("ctl_regs_and_privilege_enforcement", batch="phase3_trap")
def test_ctl_regs_and_privilege_enforcement():
    """CTL.RD/CTL.WR access implemented control registers, enforce User-mode
    privilege (TRAP_PRIVILEGE = 0x62), and save/restore priv_mode across
    trap entry and ERET/ERET.NEXT."""
    emu = _emu(num_threads=2)
    t0, t1 = emu.threads
    t1.halted = True

    handler_addr = 0x200
    t1_entry = 0x300
    emu.mem.store_word(TRAP_TABLE + TRAP_PRIVILEGE * 8, handler_addr)
    emu.mem.store_word(TRAP_TABLE + TRAP_UNIMPLEMENTED * 8, handler_addr)

    # Trap handler: verify supervisor mode inside handler by reading CTL_TRAP_TABLE
    # into r20 and CTL_PRIV_MODE into r21, count traps in r22, record last cause in r23,
    # then return past the faulting instruction via ERET.NEXT (restoring User mode).
    handler = [
        encode_i(Op.CTL_RD, 20, 0, CTL_TRAP_TABLE),
        encode_i(Op.CTL_RD, 21, 0, CTL_PRIV_MODE),
        encode_i(Op.SYS_INFO, 23, FUNC_TRAP_CAUSE, 0),
        encode_i(Op.LI, 24, 0, 1),
        encode_r(Op.ARITH_RAW, 22, 22, 24, FUNC_ADD),
        encode_r(Op.ERET, 0, 0, 0, FUNC_ERET_NEXT),
    ]
    for i, insn in enumerate(handler):
        emu.mem.store_u32(handler_addr + i * 4, insn)

    # Thread 1: read its CTL_THREAD_ARG into r5 and halt.
    t1_prog = [
        encode_i(Op.LI, 1, 0, 1),
        encode_i(Op.CTL_RD, 5, 1, CTL_THREAD_ARG),
        encode_x(Op.HALT_NOP, 0),
    ]
    for i, insn in enumerate(t1_prog):
        emu.mem.store_u32(t1_entry + i * 4, insn)

    tpl = make_header(0, 0, 0x1234)
    # Program on thread 0: write & read all implemented CTL IDs in Supervisor,
    # start thread 1 via CTL_THREAD_START, then drop to User mode and exercise
    # allowed User reads vs. TRAP_PRIVILEGE on privileged operations.
    prog = [
        encode_i(Op.LUI, 1, 0, TRAP_TABLE >> 16),
        encode_i(Op.CTL_WR, 1, 0, CTL_TRAP_TABLE),
        encode_i(Op.LI, 2, 0, 7),                           # template index 7
        encode_i(Op.LUI, 3, 0, (tpl >> 16) & 0xFFFF),
        encode_i(Op.LI, 4, 0, tpl & 0xFFFF),
        encode_r(Op.BITWISE, 3, 3, 4, 1),                   # OR low 16 bits
        encode_i(Op.LI, 4, 0, (tpl >> 32) & 0xFFFF),
        encode_i(Op.LI, 5, 0, 32),
        encode_r(Op.BITWISE, 4, 4, 5, 3),                   # SHL 32
        encode_r(Op.BITWISE, 3, 3, 4, 1),                   # full 64-bit header
        encode_i(Op.CTL_WR, 3, 2, CTL_TEMPLATE),
        encode_i(Op.CTL_RD, 6, 2, CTL_TEMPLATE),            # r6 == tpl
        encode_i(Op.LUI, 7, 0, CARD_TABLE >> 16),
        encode_i(Op.CTL_WR, 7, 0, CTL_CARD_BASE),
        encode_i(Op.LI, 7, 0, 7),
        encode_i(Op.CTL_WR, 7, 0, CTL_CARD_SHIFT),
        encode_i(Op.LUI, 7, 0, OLDGEN_BASE >> 16),
        encode_i(Op.CTL_WR, 7, 0, CTL_GEN_BOUNDARY),
        encode_i(Op.LI, 7, 0, 0x4400),
        encode_i(Op.CTL_WR, 7, 0, CTL_QUEUE_BASE),
        # Write thread 1 arg = 0x5A5A and start thread 1 at t1_entry
        encode_i(Op.LI, 8, 0, 1),                           # thread index 1
        encode_i(Op.LI, 9, 0, 0x5A5A),
        encode_i(Op.CTL_WR, 9, 8, CTL_THREAD_ARG),
        encode_i(Op.LI, 10, 0, t1_entry),
        encode_i(Op.CTL_WR, 10, 8, CTL_THREAD_START),
        encode_i(Op.CTL_RD, 11, 0, CTL_THREAD_CTRL),        # bits 0 and 1 active = 0b11
        # Configure raw stack bounds & pointer
        encode_i(Op.LI, 12, 0, 0x3000),
        encode_i(Op.CTL_WR, 12, 0, CTL_RSP_BASE),
        encode_i(Op.LI, 12, 0, 0x3200),
        encode_i(Op.CTL_WR, 12, 0, CTL_RSP_LIMIT),
        encode_i(Op.LI, 12, 0, 0x3180),
        encode_i(Op.CTL_WR, 12, 0, CTL_RSP),
        # Drop to User mode (priv_mode = 1)
        encode_i(Op.LI, 13, 0, 1),
        encode_i(Op.CTL_WR, 13, 0, CTL_PRIV_MODE),
        # User-readable CTL registers (0x09..0x0D) succeed
        encode_i(Op.CTL_RD, 14, 0, CTL_PRIV_MODE),          # 1
        encode_i(Op.CTL_RD, 15, 0, CTL_RSP),                # 0x3180
        encode_i(Op.CTL_RD, 16, 0, CTL_RSP_BASE),           # 0x3000
        encode_i(Op.CTL_RD, 17, 0, CTL_RSP_LIMIT),          # 0x3200
        encode_i(Op.CTL_RD, 18, 0, CTL_RAW_MASK),           # pre-instruction mask
        # Privileged ops in User mode trap TRAP_PRIVILEGE (each skipped by ERET.NEXT)
        encode_i(Op.CTL_RD, 19, 0, CTL_TRAP_TABLE),         # trap 1: sup-only read
        encode_i(Op.CTL_WR, 0, 0, CTL_PRIV_MODE),           # trap 2: user write CTL
        encode_i(Op.CTL_WR, 12, 0, CTL_RSP),                # trap 3: user write CTL_RSP
        encode_x(Op.TRAP, 0x90),                            # trap 4: deprecated setup trap
        encode_r(Op.IC_INSTALL, 0, 0, 0, 0),                # trap 5: IC.INSTALL
        encode_r(Op.ENQ_SCAN, 0, 0, 0, 0),                  # trap 6: ENQ.SCAN
        # Still in User mode after ERET.NEXT
        encode_i(Op.CTL_RD, 19, 0, CTL_PRIV_MODE),          # must still be 1!
        encode_x(Op.HALT_NOP, 0),
    ]
    for i, insn in enumerate(prog):
        emu.mem.store_u32(i * 4, insn)
    t0.pc = 0
    t0.sp = STACK_TOP
    emu.run_round_robin(max_instructions=2000, quanta=2)

    assert t0.halted and t1.halted
    assert t1.regs[5] == 0x5A5A, f"thread 1 arg={t1.regs[5]:#x}"
    assert t0.regs[6] == tpl
    assert emu.card_table_base == CARD_TABLE and emu.card_shift == 7
    assert emu.gen_boundary == OLDGEN_BASE
    assert t0.regs[11] == 0b11, f"CTL_THREAD_CTRL={t0.regs[11]:#x}"
    assert (t0.regs[14], t0.regs[15], t0.regs[16], t0.regs[17]) == (1, 0x3180, 0x3000, 0x3200)
    # Handler ran 6 times in Supervisor mode (r21 == 0, r20 == TRAP_TABLE)
    assert t0.regs[20] == TRAP_TABLE and t0.regs[21] == 0
    assert t0.regs[22] == 6, f"expected 6 TRAP_PRIVILEGE traps, got {t0.regs[22]}"
    assert t0.regs[23] == TRAP_PRIVILEGE
    # ERET.NEXT restored User mode each time
    assert t0.regs[19] == 1 and t0.priv_mode == 1 and not t0.in_trap


@test("fix_conv_and_raw_mask_antiforgery", batch="phase3_trap")
def test_fix_conv_and_raw_mask_antiforgery():
    """FIX.TAG, FIX.UNTAG, MOV, uniform RAW_MASK tracking, and User-mode
    immediate anti-forgery & consumer traps."""
    # 1. FIX.TAG valid edges & overflow, FIX.UNTAG valid & non-fixnum, MOV with r0 != 0
    emu = _emu()
    t = emu.thread
    t.regs[0] = 0xDEADBEEF
    t.regs[1] = (1 << 62) - 1           # max signed 63-bit
    t.regs[2] = (-(1 << 62)) & WORD_MASK  # min signed 63-bit
    t.raw_mask = (1 << 1) | (1 << 2)
    _load_and_run(emu, [
        encode_r(Op.FIX_CONV, 3, 1, 0, FUNC_FIX_TAG),       # r3 = fixnum(max), raw=0
        encode_r(Op.FIX_CONV, 4, 2, 0, FUNC_FIX_TAG),       # r4 = fixnum(min), raw=0
        encode_r(Op.FIX_CONV, 5, 3, 0, FUNC_FIX_UNTAG),     # r5 = max, raw=1
        encode_r(Op.FIX_CONV, 6, 4, 0, FUNC_FIX_UNTAG),     # r6 = min, raw=1
        encode_r(Op.FIX_CONV, 7, 5, 0, FUNC_MOV),           # copies raw=1
        encode_r(Op.FIX_CONV, 8, 3, 0, FUNC_MOV),           # copies raw=0
        encode_x(Op.HALT_NOP, 0),
    ])
    assert t.regs[3] == (((1 << 62) - 1) << 1)
    assert t.regs[4] == (((-(1 << 62)) << 1) & WORD_MASK)
    assert t.regs[5] == (1 << 62) - 1
    assert t.regs[6] == ((-(1 << 62)) & WORD_MASK)
    assert t.regs[7] == t.regs[5] and t.regs[8] == t.regs[3]
    assert ((t.raw_mask >> 3) & 1) == 0 and ((t.raw_mask >> 4) & 1) == 0
    assert ((t.raw_mask >> 5) & 1) == 1 and ((t.raw_mask >> 6) & 1) == 1
    assert ((t.raw_mask >> 7) & 1) == 1 and ((t.raw_mask >> 8) & 1) == 0

    # FIX.TAG overflow traps TRAP_FIXNUM_OVERFLOW without mutating Rd or raw_mask
    for bad in (1 << 62, (-(1 << 62) - 1) & WORD_MASK):
        emu = _emu()
        t = emu.thread
        t.regs[1] = bad
        t.regs[2] = 0x1234
        try:
            _load_and_run(emu, [encode_r(Op.FIX_CONV, 2, 1, 0, FUNC_FIX_TAG),
                                encode_x(Op.HALT_NOP, 0)])
        except LM1Trap as trap:
            assert trap.code == TRAP_FIXNUM_OVERFLOW
        else:
            raise AssertionError(f"FIX.TAG({bad:#x}) did not overflow")
        assert t.regs[2] == 0x1234

    # 2. User-mode immediate anti-forgery (LI / LUI / LI32)
    emu = _emu()
    t = emu.thread
    t.priv_mode = 1
    _load_and_run(emu, [
        encode_i(Op.LI, 1, 0, tag_fixnum(10)),              # tag ..0 -> raw=0
        encode_i(Op.LI, 2, 0, NIL & 0xFFFF),                # tag 101 -> raw=0
        encode_i(Op.LI, 3, 0, 0x0101),                      # tag 001 (ref) -> raw=1
        encode_i(Op.LI, 4, 0, 0x0103),                      # tag 011 (cons) -> raw=1
        encode_i(Op.LI, 5, 0, 0x0107),                      # tag 111 (hdr) -> raw=1
        encode_i(Op.LI32, 6, 0, 0), 0x0001_0001,            # tag 001 -> raw=1
        encode_i(Op.LI32, 7, 0, 0), 0x0001_0002,            # tag 010 (fixnum) -> raw=0
        encode_i(Op.LUI, 8, 0, 0x0001),                     # tag 000 -> raw=0
        encode_i(Op.TST_SHAPE, 9, 1, 0),                    # tagged non-ref -> NIL (no trap)
        encode_x(Op.HALT_NOP, 0),
    ])
    assert t.regs[9] == NIL
    assert t.raw_mask == ((1 << 3) | (1 << 4) | (1 << 5) | (1 << 6)), f"raw_mask={t.raw_mask:#x}"

    # 3. User-mode consumer enforcement: raw operand triggers exact trap codes
    # Build a valid cons in memory for ref/store/atomic cases
    cons_addr = 0x8000
    cons_ref = make_ref(cons_addr, cons=True)
    cases = [
        # Fixnum consumers -> TRAP_NOT_FIXNUM
        ("ADD.FIX raw", encode_r(Op.ARITH_FIX, 10, 1, 2, FUNC_ADD_FIX), TRAP_NOT_FIXNUM),
        ("ADD.FIX.IMM raw", encode_i(Op.ADD_FIX_IMM, 10, 1, 2), TRAP_NOT_FIXNUM),
        ("FIX.UNTAG raw", encode_r(Op.FIX_CONV, 10, 1, 0, FUNC_FIX_UNTAG), TRAP_NOT_FIXNUM),
        ("ALLOCV raw len", encode_x(Op.ALLOCV, (10 << 21) | (1 << 16)), TRAP_NOT_FIXNUM),
        ("FAA raw delta", encode_r(Op.FAA_FENCE, 10, 3, 1, 0), TRAP_NOT_FIXNUM),
        ("SEND raw queue", encode_s(Op.SEND, 1, 2, 0), TRAP_NOT_FIXNUM),
        ("RECV raw queue", encode_r(Op.RECV, 10, 1, 0, 0), TRAP_NOT_FIXNUM),
        # Tagged/ref consumers -> TRAP_NOT_REF
        ("TST raw", encode_i(Op.TST, 10, 1, 0), TRAP_NOT_REF),
        ("TST.SHAPE raw", encode_i(Op.TST_SHAPE, 10, 4, 0), TRAP_NOT_REF),
        ("CMP raw", encode_r(Op.CMP_TAGGED, 10, 1, 2, FUNC_CMP), TRAP_NOT_REF),
        ("EQ raw", encode_r(Op.CMP_TAGGED, 10, 2, 1, FUNC_EQ), TRAP_NOT_REF),
        ("LD raw base", encode_i(Op.LD, 10, 4, 0), TRAP_NOT_REF),
        ("LD.CAR raw base", encode_i(Op.LD_CAR_CDR, 10, 4, 0), TRAP_NOT_REF),
        ("ST raw base", encode_s(Op.ST, 4, 2, 0), TRAP_NOT_REF),
        ("ST raw value", encode_s(Op.ST, 3, 1, 0), TRAP_NOT_REF),
        ("ST.WB raw value", encode_s(Op.ST_WB, 3, 1, 0), TRAP_NOT_REF),
        ("ST.CAR raw value", encode_s(Op.ST_CAR_CDR, 3, 1, 0), TRAP_NOT_REF),
        ("ALLOC.CONS raw car", encode_r(Op.ALLOC_CONS, 10, 1, 0, 0), TRAP_NOT_REF),
        ("CALL.IC raw recv", encode_i(Op.CALL_IC, 4, 0, 0), TRAP_NOT_REF),
        ("CALL.CLOSURE raw", encode_i(Op.CALL_CLOSURE, 4, 0, 0), TRAP_NOT_REF),
        ("CAS.TAGGED raw base", encode_r(Op.CAS_TAGGED, 10, 4, 2, 2), TRAP_NOT_REF),
        ("CAS.TAGGED raw new", encode_r(Op.CAS_TAGGED, 10, 3, 2, 1), TRAP_NOT_REF),
        ("FAA raw base", encode_r(Op.FAA_FENCE, 10, 4, 2, 0), TRAP_NOT_REF),
        ("PUSH raw", encode_r(Op.PUSH_POP, 1, 0, 0, FUNC_PUSH), TRAP_NOT_REF),
        ("PUSH.MULTI raw", encode_i(Op.PUSH_MULTI, 0, 0, 1 << 1), TRAP_NOT_REF),
        ("SEND raw value", encode_s(Op.SEND, 2, 1, 0), TRAP_NOT_REF),
        # Non-raw non-ref CALL.CLOSURE still traps TRAP_NOT_CLOSURE
        ("CALL.CLOSURE non-ref", encode_i(Op.CALL_CLOSURE, 2, 0, 0), TRAP_NOT_CLOSURE),
    ]
    for label, insn, expected_trap in cases:
        emu = _emu()
        t = emu.thread
        emu.mem.store_word(cons_addr, make_header(HDR_CONS, 2, 0))
        emu.mem.store_word(cons_addr + 8, tag_fixnum(1))
        t.priv_mode = 1
        t.regs[1] = 0              # raw word (even bit 0 == 0!)
        t.regs[2] = tag_fixnum(0)  # valid tagged fixnum (queue 0 / value 0)
        t.regs[3] = cons_ref       # valid tagged cons ref
        t.regs[4] = cons_ref       # forged ref (same bits, raw_mask == 1)
        t.raw_mask = (1 << 1) | (1 << 4)
        try:
            _load_and_run(emu, [insn, encode_x(Op.HALT_NOP, 0)], max_instructions=10)
        except LM1Trap as trap:
            assert trap.code == expected_trap, f"{label}: got {trap.code:#x}, want {expected_trap:#x}"
        else:
            raise AssertionError(f"{label}: did not trap {expected_trap:#x}")


@test("raw_stack_ops_and_bounds", batch="phase3_trap")
def test_raw_stack_ops_and_bounds():
    """PUSH.RAW, POP.RAW, LDR.RAW, STR.RAW, and ADJ.RSP operate on the
    untraced raw stack in both modes, set raw_mask on loads, and enforce
    wrap-safe [rsp_base, rsp_limit] bounds with OVERFLOW/UNDERFLOW traps."""
    emu = _emu()
    t = emu.thread
    t.priv_mode = 1
    t.rsp_base = 0x9000
    t.rsp_limit = 0x9020    # 4 slots (32 bytes)
    t.rsp = 0x9020
    t.regs[1] = 0x1111_2222_3333_4444
    t.regs[2] = 0xAAAA_BBBB_CCCC_DDDD
    t.regs[3] = 0x5555_6666_7777_8888
    _load_and_run(emu, [
        encode_r(Op.PUSH_POP, 1, 0, 0, FUNC_PUSH_RAW),      # rsp=0x9018, [0x9018]=r1
        encode_r(Op.PUSH_POP, 2, 0, 0, FUNC_PUSH_RAW),      # rsp=0x9010, [0x9010]=r2
        encode_i(Op.LDR_RAW, 4, 0, 0),                      # r4 = [0x9010] = r2, raw=1
        encode_i(Op.LDR_RAW, 5, 0, 1),                      # r5 = [0x9018] = r1, raw=1
        encode_i(Op.ADJ_RSP, 0, 0, (-2) & 0xFFFF),          # rsp = 0x9000 == rsp_base (valid)
        encode_i(Op.STR_RAW, 3, 0, 0),                      # [0x9000] = r3
        encode_i(Op.LDR_RAW, 6, 0, 0),                      # r6 = r3, raw=1
        encode_i(Op.ADJ_RSP, 0, 0, 2),                      # rsp = 0x9010
        encode_i(Op.LDR_RAW, 7, 0, (-2) & 0xFFFF),          # r7 = [0x9000] = r3, raw=1
        encode_r(Op.PUSH_POP, 8, 0, 0, FUNC_POP_RAW),       # r8 = r2, rsp=0x9018, raw=1
        encode_r(Op.PUSH_POP, 9, 0, 0, FUNC_POP_RAW),       # r9 = r1, rsp=0x9020, raw=1
        encode_x(Op.HALT_NOP, 0),
    ])
    assert t.rsp == 0x9020
    assert (t.regs[4], t.regs[5], t.regs[6], t.regs[7], t.regs[8], t.regs[9]) == (
        0xAAAA_BBBB_CCCC_DDDD, 0x1111_2222_3333_4444,
        0x5555_6666_7777_8888, 0x5555_6666_7777_8888,
        0xAAAA_BBBB_CCCC_DDDD, 0x1111_2222_3333_4444,
    )
    assert t.raw_mask == ((1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9))

    # Boundary and wrap-around traps
    boundary_cases = [
        ("PUSH.RAW at rsp_base", 0x9000, 0x9020, 0x9000,
         encode_r(Op.PUSH_POP, 1, 0, 0, FUNC_PUSH_RAW), TRAP_STACK_OVERFLOW),
        ("PUSH.RAW rsp < 8 wrap", 0x0, 0x100, 4,
         encode_r(Op.PUSH_POP, 1, 0, 0, FUNC_PUSH_RAW), TRAP_STACK_OVERFLOW),
        ("PUSH.RAW above rsp_limit", 0x9000, 0x9020, 0x9028,
         encode_r(Op.PUSH_POP, 1, 0, 0, FUNC_PUSH_RAW), TRAP_STACK_UNDERFLOW),
        ("POP.RAW at rsp_limit", 0x9000, 0x9020, 0x9020,
         encode_r(Op.PUSH_POP, 4, 0, 0, FUNC_POP_RAW), TRAP_STACK_UNDERFLOW),
        ("POP.RAW below rsp_base", 0x9000, 0x9020, 0x8FF8,
         encode_r(Op.PUSH_POP, 4, 0, 0, FUNC_POP_RAW), TRAP_STACK_OVERFLOW),
        ("POP.RAW near 2^64 wrap", 0x0, WORD_MASK, WORD_MASK - 3,
         encode_r(Op.PUSH_POP, 4, 0, 0, FUNC_POP_RAW), TRAP_STACK_UNDERFLOW),
        ("LDR.RAW negative below base", 0x9000, 0x9020, 0x9008,
         encode_i(Op.LDR_RAW, 4, 0, (-2) & 0xFFFF), TRAP_STACK_OVERFLOW),
        ("LDR.RAW positive at limit", 0x9000, 0x9020, 0x9018,
         encode_i(Op.LDR_RAW, 4, 0, 1), TRAP_STACK_UNDERFLOW),
        ("LDR.RAW wrap underflow", 0x0, 0x100, 0x8,
         encode_i(Op.LDR_RAW, 4, 0, (-2) & 0xFFFF), TRAP_STACK_OVERFLOW),
        ("STR.RAW wrap overflow", 0x0, WORD_MASK, WORD_MASK - 7,
         encode_i(Op.STR_RAW, 1, 0, 1), TRAP_STACK_UNDERFLOW),
        ("ADJ.RSP below base", 0x9000, 0x9020, 0x9008,
         encode_i(Op.ADJ_RSP, 0, 0, (-2) & 0xFFFF), TRAP_STACK_OVERFLOW),
        ("ADJ.RSP above limit", 0x9000, 0x9020, 0x9018,
         encode_i(Op.ADJ_RSP, 0, 0, 2), TRAP_STACK_UNDERFLOW),
        ("ADJ.RSP wrap underflow", 0x0, 0x100, 0x8,
         encode_i(Op.ADJ_RSP, 0, 0, (-2) & 0xFFFF), TRAP_STACK_OVERFLOW),
        ("ADJ.RSP wrap overflow", 0x0, WORD_MASK, WORD_MASK - 7,
         encode_i(Op.ADJ_RSP, 0, 0, 2), TRAP_STACK_UNDERFLOW),
    ]
    for label, base, limit, rsp, insn, expected_trap in boundary_cases:
        emu = _emu()
        t = emu.thread
        t.rsp_base, t.rsp_limit, t.rsp = base, limit, rsp
        try:
            _load_and_run(emu, [insn, encode_x(Op.HALT_NOP, 0)], max_instructions=10)
        except LM1Trap as trap:
            assert trap.code == expected_trap, f"{label}: got {trap.code:#x}, want {expected_trap:#x}"
        else:
            raise AssertionError(f"{label}: did not trap {expected_trap:#x}")
        assert t.rsp == rsp, f"{label}: rsp mutated on trap ({t.rsp:#x} != {rsp:#x})"


# ===================================================================
# Batch: phase3_pushpop — PUSH.MULTI / POP.MULTI
# ===================================================================

@test("push_multi_basic", batch="phase3_pushpop")
def test_push_multi_basic():
    """PUSH.MULTI saves multiple registers to the stack."""
    emu = _emu()
    t = emu.thread
    t.sp = STACK_TOP

    # Set up registers
    t.regs[1] = 0xAA
    t.regs[2] = 0xBB
    t.regs[3] = 0xCC

    mask = 0x000E  # r1, r2, r3
    bank = 0
    # PUSH_MULTI is its own opcode (Format I): rd=bank, rs1=unused, imm16=mask
    program = [
        encode_i(Op.PUSH_MULTI, bank, 0, mask),
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    # Stack should have 3 words pushed (r1, r2, r3 in ascending order)
    # r1 pushed first → at highest address, r3 last → at lowest
    assert t.sp == STACK_TOP - 3 * 8, f"SP wrong: expected {STACK_TOP - 24:#x}, got {t.sp:#x}"
    assert emu.mem.load_word(STACK_TOP - 8) == 0xAA
    assert emu.mem.load_word(STACK_TOP - 16) == 0xBB
    assert emu.mem.load_word(STACK_TOP - 24) == 0xCC


@test("pop_multi_basic", batch="phase3_pushpop")
def test_pop_multi_basic():
    """POP.MULTI restores multiple registers from the stack."""
    emu = _emu()
    t = emu.thread

    # Pre-push values onto stack (simulating a previous PUSH.MULTI r1,r2,r3)
    # Must set stack pointers AFTER _load_and_run since it resets SP.
    sp_init = STACK_TOP - 3 * 8
    emu.mem.store_word(STACK_TOP - 8, 0xAA)   # r1
    emu.mem.store_word(STACK_TOP - 16, 0xBB)  # r2
    emu.mem.store_word(STACK_TOP - 24, 0xCC)  # r3

    mask = 0x000E  # r1, r2, r3
    bank = 0
    program = [
        encode_i(Op.POP_MULTI, bank, 0, mask),
        encode_x(Op.HALT_NOP, 0),
    ]
    for i, insn in enumerate(program):
        emu.mem.store_u32(i * 4, insn)
    t.pc = 0
    t.sp = sp_init  # set SP to the pre-pushed state
    emu.run(max_instructions=10)

    assert t.sp == STACK_TOP, f"SP not restored: expected {STACK_TOP:#x}, got {t.sp:#x}"
    assert t.regs[1] == 0xAA, f"r1 = {t.regs[1]:#x}, expected 0xAA"
    assert t.regs[2] == 0xBB, f"r2 = {t.regs[2]:#x}, expected 0xBB"
    assert t.regs[3] == 0xCC, f"r3 = {t.regs[3]:#x}, expected 0xCC"


@test("push_pop_multi_roundtrip", batch="phase3_pushpop")
def test_push_pop_multi_roundtrip():
    """PUSH.MULTI followed by POP.MULTI preserves register values."""
    emu = _emu()
    t = emu.thread

    # Set registers
    for i in range(1, 8):
        t.regs[i] = tag_fixnum(i * 10)

    mask = 0x00FE  # r1-r7
    bank = 0
    program = [
        encode_i(Op.PUSH_MULTI, bank, 0, mask),  # push r1-r7
        # Clobber registers
        encode_i(Op.LI, 1, 0, 0),
        encode_i(Op.LI, 2, 0, 0),
        encode_i(Op.LI, 3, 0, 0),
        encode_i(Op.LI, 4, 0, 0),
        encode_i(Op.LI, 5, 0, 0),
        encode_i(Op.LI, 6, 0, 0),
        encode_i(Op.LI, 7, 0, 0),
        encode_i(Op.POP_MULTI, bank, 0, mask),    # pop r1-r7
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    for i in range(1, 8):
        expected = tag_fixnum(i * 10)
        assert t.regs[i] == expected, \
            f"r{i}: expected {expected:#x}, got {t.regs[i]:#x}"


@test("push_multi_high_bank", batch="phase3_pushpop")
def test_push_multi_high_bank():
    """PUSH.MULTI with bank=1 saves r16-r31 range."""
    emu = _emu()
    t = emu.thread

    t.regs[16] = 0x1616
    t.regs[17] = 0x1717

    mask = 0x0003  # bit 0 = r16, bit 1 = r17
    bank = 1
    program = [
        encode_i(Op.PUSH_MULTI, bank, 0, mask),
        # Clobber
        encode_i(Op.LI, 16, 0, 0),
        encode_i(Op.LI, 17, 0, 0),
        encode_i(Op.POP_MULTI, bank, 0, mask),
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    assert t.regs[16] == 0x1616, f"r16 = {t.regs[16]:#x}"
    assert t.regs[17] == 0x1717, f"r17 = {t.regs[17]:#x}"


@test("push_pop_multi_bank_past_one_traps", batch="phase3_pushpop")
def test_push_pop_multi_bank_past_one_traps():
    """The 32 registers form two banks of 16, so PUSH.MULTI and POP.MULTI
    with a bank past 1 name no registers: the instruction traps as
    unimplemented and leaves SP as it was."""
    for op in (Op.PUSH_MULTI, Op.POP_MULTI):
        emu = _emu()
        try:
            _load_and_run(emu, [encode_i(op, 2, 0, 0x0001), encode_x(Op.HALT_NOP, 0)])
        except LM1Trap as trap:
            assert trap.code == TRAP_UNIMPLEMENTED, f"Wrong trap: {trap.code:#x}"
        else:
            raise AssertionError(f"{op.name} with bank 2 returned")
        assert emu.thread.sp == STACK_TOP, f"{op.name} moved SP to {emu.thread.sp:#x}"


# ===================================================================
# Batch: phase3_barrier — write barrier and card table
# ===================================================================

@test("write_barrier_marks_card", batch="phase3_barrier")
def test_write_barrier_marks_card():
    """ST.WB marks the card table when storing a nursery ref into old-gen."""
    emu = _emu()
    t = emu.thread

    _load_and_run(emu, [
        _alloc_cons_x(2),         # r2 = nursery cons
        encode_x(Op.HALT_NOP, 0),
    ])
    assert is_cons_ref(t.regs[2])
    vec = _old_vector(emu, 2)

    # ST.WB: Rs(rd)=r3, Rt(rs1)=r2, field(rs2)=0
    t.regs[3] = vec
    _run_at(emu, [
        encode_s(Op.ST_WB, 3, 2, 0),
        encode_x(Op.HALT_NOP, 0),
    ])

    # The card holding field 0 is marked dirty with 0xFF
    card_idx = (ref_address(vec) + 8) >> emu.card_shift
    assert emu.card_table[card_idx] == 0xFF, \
        f"Card at index {card_idx} should be dirty, got {emu.card_table[card_idx]}"


@test("write_barrier_marks_stored_word_card", batch="phase3_barrier")
def test_write_barrier_marks_stored_word_card():
    """ST.WB marks the card holding the field it stored, not the header's.

    Field 12 of a 16-field vector lies 104 bytes past the header, in the
    next 64-byte card, so only that card records the old-to-young ref
    (spec/02-isa.md § 5.4, spec/05-memory-gc.md § 4.2).
    """
    emu = _emu()
    t = emu.thread

    _load_and_run(emu, [_alloc_cons_x(2), encode_x(Op.HALT_NOP, 0)])
    vec = _old_vector(emu, 16)
    t.regs[3] = vec
    _run_at(emu, [encode_s(Op.ST_WB, 3, 2, 12), encode_x(Op.HALT_NOP, 0)])

    header_card = ref_address(vec) >> emu.card_shift
    field_card = (ref_address(vec) + 13 * 8) >> emu.card_shift
    assert field_card != header_card
    assert emu.card_table[field_card] == 0xFF, \
        f"Field 12's card {field_card} should be dirty, got {emu.card_table[field_card]}"
    assert emu.card_table[header_card] == 0, \
        f"The header's card {header_card} holds no new ref, got {emu.card_table[header_card]}"


@test("st_cdr_marks_stored_word_card", batch="phase3_barrier")
def test_st_cdr_marks_stored_word_card():
    """ST.CAR and ST.CDR are barriered stores (spec/02-isa.md § 5.5).

    A five-field vector puts an old cons 48 bytes into old-gen, so its car
    ends the first card and its cdr starts the next.  Storing a nursery
    cons into that cdr marks the cdr's card.
    """
    emu = _emu()
    t = emu.thread

    _load_and_run(emu, [_alloc_cons_x(2), encode_x(Op.HALT_NOP, 0)])
    _old_vector(emu, 5)
    old = _old_cons(emu)
    t.regs[3] = old
    _run_at(emu, [encode_s(Op.ST_CAR_CDR, 3, 2, 1), encode_x(Op.HALT_NOP, 0)])

    car_card = (ref_address(old) + 8) >> emu.card_shift
    cdr_card = (ref_address(old) + 16) >> emu.card_shift
    assert cdr_card == car_card + 1
    assert emu.card_table[cdr_card] == 0xFF, \
        f"The cdr's card {cdr_card} should be dirty, got {emu.card_table[cdr_card]}"
    assert emu.card_table[car_card] == 0, \
        f"The car's card {car_card} holds no new ref, got {emu.card_table[car_card]}"


@test("barrier_boundary_needs_old_gen_above_nursery", batch="phase3_barrier")
def test_barrier_boundary_needs_old_gen_above_nursery():
    """The barrier's one boundary starts at the nursery's end, and a layout
    with old-gen below the nursery, which no single boundary separates, is
    refused when the emulator is made."""
    emu = _emu()
    assert emu.gen_boundary == NURSERY_BASE + NURSERY_SIZE
    try:
        Emulator(mem_size=512 * 1024, nursery_base=OLDGEN_BASE, nursery_size=NURSERY_SIZE,
                 oldgen_base=NURSERY_BASE, oldgen_size=NURSERY_SIZE)
    except ValueError:
        pass
    else:
        raise AssertionError("A layout with old-gen below the nursery was accepted")


@test("write_barrier_intra_nursery_no_mark", batch="phase3_barrier")
def test_write_barrier_intra_nursery_no_mark():
    """ST.WB within nursery does NOT mark the card table."""
    emu = _emu()
    t = emu.thread

    # Allocate two cons cells in nursery
    program = [
        _alloc_cons_x(1),   # r1 = cons A
        _alloc_cons_x(2),   # r2 = cons B
        # ST.WB r1.car = r2 (both in nursery)
        encode_s(Op.ST_WB, 1, 2, 0),  # field 0 = car
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    # No cards should be dirty
    assert all(c == 0 for c in emu.card_table), \
        "No card should be dirty for intra-nursery store"


# ===================================================================
# Batch: phase3_gc — nursery garbage collection
# ===================================================================

@test("gc_basic_survival", batch="phase3_gc")
def test_gc_basic_survival():
    """A single live cons cell survives GC and is accessible."""
    emu = _emu()
    t = emu.thread

    # Allocate a cons, set car to fixnum 99
    program = [
        _alloc_cons_x(1),                                    # r1 = cons
        encode_i(Op.LI, 2, 0, tag_fixnum(99) & 0xFFFF),    # r2 = 99
        encode_s(Op.ST_CAR_CDR, 1, 2, 0),                   # car(r1) = 99
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    # Verify the cons is in the nursery
    ref = t.regs[1]
    assert is_cons_ref(ref)
    addr = ref_address(ref)
    assert emu._is_nursery_addr(addr), "Cons should be in nursery"

    # Manually trigger GC
    emu._gc_collect()

    # r1 should now point to old-gen
    ref2 = t.regs[1]
    assert is_cons_ref(ref2), f"After GC, r1 should still be cons-ref: {ref2:#x}"
    addr2 = ref_address(ref2)
    assert not emu._is_nursery_addr(addr2), \
        f"After GC, cons should be in old-gen, addr={addr2:#x}"
    assert addr2 >= OLDGEN_BASE and addr2 < OLDGEN_BASE + OLDGEN_SIZE

    # car should still be fixnum 99
    car = emu.mem.load_word(addr2 + 8)
    assert car == tag_fixnum(99), f"car should be 99, got {untag_fixnum(car)}"


@test("gc_linked_list_survives", batch="phase3_gc")
def test_gc_linked_list_survives():
    """A linked list of cons cells survives GC with correct structure."""
    emu = _emu()
    t = emu.thread

    # Build a list: (1 2 3) = cons(1, cons(2, cons(3, nil)))
    # We build bottom-up: first cons(3, nil), then cons(2, that), then cons(1, that)
    program = [
        # cons(3, nil) → r3
        _alloc_cons_x(3),
        encode_i(Op.LI, 10, 0, tag_fixnum(3) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 3, 10, 0),  # car = 3
        # cdr stays nil

        # cons(2, r3) → r2
        _alloc_cons_x(2),
        encode_i(Op.LI, 10, 0, tag_fixnum(2) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 2, 10, 0),  # car = 2
        encode_s(Op.ST_CAR_CDR, 2, 3, 1),   # cdr = r3

        # cons(1, r2) → r1
        _alloc_cons_x(1),
        encode_i(Op.LI, 10, 0, tag_fixnum(1) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 1, 10, 0),  # car = 1
        encode_s(Op.ST_CAR_CDR, 1, 2, 1),   # cdr = r2

        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    # Trigger GC
    emu._gc_collect()

    # Walk the list
    def walk_list(ref):
        values = []
        while ref != NIL:
            assert is_cons_ref(ref) or is_any_ref(ref), f"Not a ref: {ref:#x}"
            addr = ref_address(ref)
            car = emu.mem.load_word(addr + 8)
            values.append(untag_fixnum(car))
            ref = emu.mem.load_word(addr + 16)  # cdr
        return values

    result = walk_list(t.regs[1])
    assert result == [1, 2, 3], f"List should be [1,2,3], got {result}"


@test("gc_garbage_reclaimed", batch="phase3_gc")
def test_gc_garbage_reclaimed():
    """Dead objects (no refs from roots) are NOT copied to old-gen."""
    emu = _emu()
    t = emu.thread

    # Allocate 10 cons cells, only keep the last one in r1
    program = []
    for i in range(10):
        program.append(_alloc_cons_x(1))  # each overwrites r1
    program.append(encode_x(Op.HALT_NOP, 0))
    _load_and_run(emu, program)

    # 10 cons cells × 24 bytes = 240 bytes used in nursery
    assert t.np == NURSERY_BASE + 240

    old_ptr_before = emu.oldgen_ptr
    emu._gc_collect()
    old_ptr_after = emu.oldgen_ptr

    # Only 1 cons should survive (24 bytes copied to old-gen)
    copied = old_ptr_after - old_ptr_before
    assert copied == 24, f"Should copy 24 bytes (1 cons), copied {copied}"


@test("gc_nursery_reset", batch="phase3_gc")
def test_gc_nursery_reset():
    """After GC, nursery pointer resets to base."""
    emu = _emu()
    t = emu.thread

    program = [
        _alloc_cons_x(1),
        _alloc_cons_x(2),
        _alloc_cons_x(3),
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    assert t.np > NURSERY_BASE
    emu._gc_collect()
    assert t.np == NURSERY_BASE, f"NP should reset to {NURSERY_BASE:#x}, got {t.np:#x}"


@test("gc_keeps_young_object_held_by_old_field", batch="phase3_gc")
def test_gc_keeps_young_object_held_by_old_field():
    """A young cons reachable only through field 12 of an old vector survives.

    The field lies past the header's card.  After the collection it holds
    the cons's old-gen copy with its car intact, and the field's card is
    clean again in both card tables: the emulator's own and the one the
    runtime configured in memory.
    """
    emu = _emu()
    t = emu.thread
    emu.card_table_base = CARD_TABLE

    _load_and_run(emu, [
        _alloc_cons_x(2),                                   # r2 = young cons
        encode_i(Op.LI, 5, 0, tag_fixnum(7) & 0xFFFF),     # r5 = 7
        encode_s(Op.ST_CAR_CDR, 2, 5, 0),                   # car(r2) = 7
        encode_x(Op.HALT_NOP, 0),
    ])
    vec = _old_vector(emu, 16)
    t.regs[3] = vec
    _run_at(emu, [
        encode_s(Op.ST_WB, 3, 2, 12),                       # vec[12] = r2
        encode_i(Op.LI, 2, 0, 0),                           # drop r2 as a root
        encode_x(Op.HALT_NOP, 0),
    ])
    field_addr = ref_address(vec) + 13 * 8
    card_idx = field_addr >> emu.card_shift
    assert emu.mem.load_byte(CARD_TABLE + card_idx) == 0xFF

    emu._gc_collect()

    moved = emu.mem.load_word(field_addr)
    assert is_cons_ref(moved), f"Field 12 should hold a cons ref, got {moved:#x}"
    assert not emu._is_nursery_addr(ref_address(moved)), \
        f"Field 12 still points into the nursery: {ref_address(moved):#x}"
    assert emu.mem.load_word(ref_address(moved) + 8) == tag_fixnum(7)
    assert emu.card_table[card_idx] == 0
    assert emu.mem.load_byte(CARD_TABLE + card_idx) == 0


@test("gc_keeps_young_car_of_old_cons", batch="phase3_gc")
def test_gc_keeps_young_car_of_old_cons():
    """ST.CAR's barrier lets a collection keep the young car of an old cons."""
    emu = _emu()
    t = emu.thread

    _load_and_run(emu, [
        _alloc_cons_x(2),                                   # r2 = young cons
        encode_i(Op.LI, 5, 0, tag_fixnum(9) & 0xFFFF),     # r5 = 9
        encode_s(Op.ST_CAR_CDR, 2, 5, 0),                   # car(r2) = 9
        encode_x(Op.HALT_NOP, 0),
    ])
    old = _old_cons(emu)
    t.regs[3] = old
    _run_at(emu, [
        encode_s(Op.ST_CAR_CDR, 3, 2, 0),                   # car(old) = r2
        encode_i(Op.LI, 2, 0, 0),                           # drop r2 as a root
        encode_x(Op.HALT_NOP, 0),
    ])

    emu._gc_collect()

    car = emu.mem.load_word(ref_address(old) + 8)
    assert is_cons_ref(car), f"The old cons's car should be a cons ref, got {car:#x}"
    assert not emu._is_nursery_addr(ref_address(car)), \
        f"The old cons's car still points into the nursery: {ref_address(car):#x}"
    assert emu.mem.load_word(ref_address(car) + 8) == tag_fixnum(9)


@test("gc_keeps_every_threads_objects", batch="phase3_gc")
def test_gc_keeps_every_threads_objects():
    """The threads of a tile allocate from their own chunks of its nursery
    with the tile's one template table, and a collection keeps the young
    objects that every thread's registers hold (spec/05-memory-gc.md
    section 5.1), then gives every thread a fresh chunk."""
    emu = _emu(num_threads=2)
    program = [
        _alloc_cons_x(1),                                   # r1 = young cons
        encode_i(Op.SYS_INFO, 3, 1, 0),                     # r3 = thread id
        encode_r(Op.ARITH_RAW, 3, 3, 3, FUNC_ADD),          # r3 = fixnum(id)
        encode_s(Op.ST_CAR_CDR, 1, 3, 0),                   # car(r1) = id
        encode_x(Op.HALT_NOP, 0),
    ]
    for i, insn in enumerate(program):
        emu.mem.store_u32(i * 4, insn)
    slices = (NURSERY_BASE, NURSERY_BASE + emu.nursery_chunk)
    for tid, t in enumerate(emu.threads):
        t.pc = 0
        t.sp = STACK_TOP - tid * 0x1000
        assert t.np == slices[tid], f"Thread {tid} allocates from {t.np:#x}"
    emu.run_round_robin(max_instructions=100)

    for tid, t in enumerate(emu.threads):
        assert t.halted
        assert ref_address(t.regs[1]) == slices[tid]
    emu._gc_collect()

    moved = [ref_address(t.regs[1]) for t in emu.threads]
    assert moved[0] != moved[1]
    for tid, (t, addr) in enumerate(zip(emu.threads, moved)):
        assert is_cons_ref(t.regs[1]) and not emu._is_nursery_addr(addr), \
            f"Thread {tid}'s cons was not promoted: {t.regs[1]:#x}"
        hdr = emu.mem.load_word(addr)
        assert header_subtype(hdr) == HDR_CONS and header_size(hdr) == 2, \
            f"Thread {tid}'s cons has header {hdr:#x}"
        assert emu.mem.load_word(addr + 8) == tag_fixnum(tid)
        assert t.np == slices[tid], f"Thread {tid}'s chunk was not fresh again"


@test("gc_overflow_triggers_gc", batch="phase3_gc")
def test_gc_overflow_triggers_gc():
    """Nursery overflow automatically triggers GC and allocation succeeds."""
    # Use a tiny nursery that can hold exactly 2 cons cells (48 bytes)
    emu = Emulator(
        mem_size=512 * 1024,
        nursery_base=NURSERY_BASE,
        nursery_size=48,          # fits exactly 2 cons cells
        oldgen_base=OLDGEN_BASE,
        oldgen_size=OLDGEN_SIZE,
    )
    t = emu.thread

    # Allocate 3 cons cells — the 3rd should trigger GC
    # We keep all 3 in registers so the first 2 survive GC
    program = [
        _alloc_cons_x(1),         # fits
        _alloc_cons_x(2),         # fits
        _alloc_cons_x(3),         # overflow → GC → retry → fits
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    assert emu.gc_count >= 1, "GC should have been triggered"
    # All 3 refs should be valid
    assert is_cons_ref(t.regs[1]), f"r1 not cons-ref: {t.regs[1]:#x}"
    assert is_cons_ref(t.regs[2]), f"r2 not cons-ref: {t.regs[2]:#x}"
    assert is_cons_ref(t.regs[3]), f"r3 not cons-ref: {t.regs[3]:#x}"


@test("gc_10_overflows", batch="phase3_gc")
def test_gc_10_overflows():
    """Allocate until nursery overflows 10×, verify live objects survive.
    
    This is the Phase 3 milestone test.
    """
    # Small nursery: 1 cons cell = 24 bytes
    # Every 2nd allocation triggers GC (nursery fills after 1 alloc).
    # With 25 iterations, we get ~ 12-13 GC cycles.
    emu = Emulator(
        mem_size=1024 * 1024,     # 1 MiB
        nursery_base=NURSERY_BASE,
        nursery_size=24,           # fits 1 cons cell
        oldgen_base=OLDGEN_BASE,
        oldgen_size=OLDGEN_SIZE,
    )
    t = emu.thread

    # Build a linked list of 50 fixnums.
    # With nursery of 5 cons cells, after every 5 allocs we overflow → GC.
    # 50 allocs → at least 10 GC cycles.
    #
    # Program: r1 = list head (starts as nil), loop 50 times:
    #   alloc cons → r2
    #   st.car r2 = counter
    #   st.cdr r2 = r1
    #   r1 = r2
    #   counter -= 2 (fixnum sub)
    #   if counter != 0 goto loop
    program = [
        # r1 = NIL (list head)
        encode_i(Op.LI, 1, 0, NIL & 0xFFFF),
        # r5 = loop counter = 50 (fixnum)
        encode_i(Op.LI, 5, 0, tag_fixnum(50) & 0xFFFF),
        # r6 = fixnum(1) for car values (will increment)
        encode_i(Op.LI, 6, 0, tag_fixnum(1) & 0xFFFF),
        # r7 = fixnum(2) — step for counter
        encode_i(Op.LI, 7, 0, tag_fixnum(2) & 0xFFFF),
        # r8 = fixnum(1) for increment
        encode_i(Op.LI, 8, 0, tag_fixnum(1) & 0xFFFF),

        # LOOP (offset 5):
        _alloc_cons_x(2),                           # r2 = new cons
        encode_s(Op.ST_CAR_CDR, 2, 6, 0),           # car(r2) = r6 (counter value)
        encode_s(Op.ST_CAR_CDR, 2, 1, 1),           # cdr(r2) = r1 (old head)
        # r1 = r2 (new head) — verbatim tagged copy via MOV (preserves RAW_MASK=0)
        encode_r(Op.FIX_CONV, 1, 2, 0, FUNC_MOV),
        # r6 = r6 + r8 (increment car value)
        encode_r(Op.ARITH_FIX, 6, 6, 8, FUNC_ADD_FIX),
        # r5 = r5 - r7 (counter -= 2)
        encode_r(Op.ARITH_FIX, 5, 5, 7, FUNC_SUB_FIX),
        # branch if r5 > 0 → loop
        # BR_COND: rd=register(r5), rs1=cond(BR_FIX_GT), offset=back to LOOP
        # LOOP is at instruction 5, current is at 11, offset = 5 - 12 = -7
        encode_b(Op.BR_COND, 5, BR_FIX_GT, -7 & 0xFFFF),

        # Done — walk the list, sum all car values
        # r3 = sum = 0
        encode_i(Op.LI, 3, 0, 0),
        # r4 = current = r1
        encode_r(Op.FIX_CONV, 4, 1, 0, FUNC_MOV),

        # WALK (offset 14):
        # if r4 == nil, done
        encode_b(Op.BR_COND, 4, BR_NIL, 5),  # jump to HALT (+5)
        # r9 = car(r4)
        encode_i(Op.LD_CAR_CDR, 9, 4, 0),    # car
        # r3 = r3 + r9
        encode_r(Op.ARITH_FIX, 3, 3, 9, FUNC_ADD_FIX),
        # r4 = cdr(r4)
        encode_i(Op.LD_CAR_CDR, 4, 4, 1),    # cdr
        # goto WALK
        encode_b(Op.BR, 0, 0, -4 & 0xFFFF),

        # HALT (offset 19):
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program, max_instructions=500_000)

    # Verify GC happened at least 10 times
    assert emu.gc_count >= 10, \
        f"Expected >= 10 GC cycles, got {emu.gc_count}"

    # The list has 25 elements (50/2 = 25 iterations) with car values 1..25
    # Wait, counter starts at 50 and decrements by 2 each iteration,
    # checking > 0 after subtraction. So iterations: 50,48,...,2 → 25 iterations.
    # car values: 1,2,3,...,25 (r6 increments by 1 each time)
    # Sum = 25 * 26 / 2 = 325
    expected_sum = tag_fixnum(325)
    actual_sum = t.regs[3]
    assert actual_sum == expected_sum, \
        f"Sum should be {325}, got {untag_fixnum(actual_sum)}"

    # Verify the list head is valid and points to old-gen
    ref = t.regs[1]
    assert is_any_ref(ref), f"r1 should be a ref: {ref:#x}"


@test("gc_stack_refs_updated", batch="phase3_gc")
def test_gc_stack_refs_updated():
    """Refs on the stack are updated during GC."""
    emu = Emulator(
        mem_size=512 * 1024,
        nursery_base=NURSERY_BASE,
        nursery_size=48,          # 2 cons cells
        oldgen_base=OLDGEN_BASE,
        oldgen_size=OLDGEN_SIZE,
    )
    t = emu.thread

    # Allocate a cons, push to stack, then allocate more to trigger GC
    program = [
        _alloc_cons_x(1),                                  # r1 = cons A
        encode_i(Op.LI, 10, 0, tag_fixnum(77) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 1, 10, 0),                # car(A) = 77
        encode_r(Op.PUSH_POP, 1, 0, 0, FUNC_PUSH),        # push r1
        _alloc_cons_x(2),                                  # r2 = cons B (fills nursery)
        _alloc_cons_x(3),                                  # r3 = cons C → GC
        encode_r(Op.PUSH_POP, 1, 0, 0, FUNC_POP),         # pop into r1
        # Verify r1 is still valid by reading car
        encode_i(Op.LD_CAR_CDR, 11, 1, 0),                # r11 = car(r1)
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    assert emu.gc_count >= 1
    car = t.regs[11]
    assert car == tag_fixnum(77), \
        f"car of stack-saved cons should be 77, got {untag_fixnum(car)}"


@test("gc_refills_chunks_before_collecting", batch="phase3_gc")
def test_gc_refills_chunks_before_collecting():
    """A thread whose chunk of the nursery runs out takes another from the
    nursery's free space, its allocation's size at least, and the runtime
    collects only when none is left (spec/04-soc.md section 4.3): a nursery
    of four 64-byte chunks for two threads gives thread 0 its chunk and the
    two free ones before its first collection."""
    emu = Emulator(nursery_base=NURSERY_BASE, nursery_size=256, nursery_chunk=64, num_threads=2)
    assert (emu.nursery_slices, emu.nursery_free) == ([NURSERY_BASE, NURSERY_BASE + 64],
                                                    NURSERY_BASE + 128)
    t = emu.thread
    t.sp = emu.nursery_base
    program = [_alloc_cons_x(1)] * 7 + [encode_x(Op.HALT_NOP, 0)]
    for i, insn in enumerate(program):
        emu.mem.store_u32(i * 4, insn)
    t.pc = 0
    # Two 24-byte conses fit a chunk: the third takes the first free chunk,
    # the fifth the second, and the seventh finds none left and collects.
    for steps, chunk, collections in ((2, NURSERY_BASE, 0), (4, NURSERY_BASE + 128, 0),
                                      (6, NURSERY_BASE + 192, 0), (7, NURSERY_BASE, 1)):
        emu.run(max_instructions=steps - (emu.thread.pc // 4))
        assert emu.nursery_slices[0] == chunk, f"after {steps} conses: chunk {emu.nursery_slices[0]:#x}"
        assert emu.gc_count == collections
    assert emu.nursery_free == NURSERY_BASE + 128
    # A larger allocation than a chunk takes a chunk of its own size.
    emu2 = Emulator(nursery_base=NURSERY_BASE, nursery_size=512, nursery_chunk=64)
    emu2.thread.sp = emu2.nursery_base
    for i, insn in enumerate([_alloc_x(2, 16, 2), encode_x(Op.HALT_NOP, 0)]):
        emu2.mem.store_u32(i * 4, insn)
    emu2.run(max_instructions=10)
    assert (emu2.gc_count, emu2.nursery_slices[0]) == (0, NURSERY_BASE + 64)
    assert emu2.nursery_free == NURSERY_BASE + 64 + 136


@test("gc_cap_desc_survives_with_target_updated", batch="phase3_gc")
def test_gc_cap_desc_survives_with_target_updated():
    """A HDR_CAP_DESC capability descriptor in the nursery survives GC:
    the bounded cap ref preserves its CAP_BOUNDED/CAP_W/CAP_R bits, Word 1
    (target_ref) is traced and updated to old-gen, and raw words 1..3
    (base_offset, length, perms_and_seal_type) are NOT modified even when
    base_offset looks like a nursery ref."""
    emu = _emu()
    t = emu.thread
    # r5 = bounds (len=2 << 32 | base=0), r6 = PERM_R | PERM_W
    # r7 = bounds (len=0 << 32 | base=NURSERY_BASE | 1) — looks like nursery ref!
    t.regs[5] = (2 << 32) | 0
    t.regs[6] = PERM_R | PERM_W
    fake_ref_base = (NURSERY_BASE + 0x100) | 1
    t.regs[7] = (0 << 32) | fake_ref_base
    t.regs[8] = PERM_SEAL
    program = [
        _alloc_cons_x(1),                                            # r1 = young cons
        encode_i(Op.LI, 2, 0, tag_fixnum(123) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 1, 2, 0),                            # car(r1) = 123
        encode_r(Op.CAP, 3, 1, 5, FUNC_MKCAP, 6 << 1),               # r3 = RW cap on r1
        encode_r(Op.CAP, 4, 1, 7, FUNC_MKCAP, 8 << 1),               # r4 = PERM_SEAL cap
        encode_i(Op.LI, 1, 0, 0),                                    # drop direct root to cons!
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    cap_before = t.regs[3]
    assert (cap_before & (CAP_BOUNDED | CAP_W | CAP_R)) == (CAP_BOUNDED | CAP_W | CAP_R)
    assert emu._is_nursery_addr(ref_address(cap_before))

    emu._gc_collect()

    # r3 kept CAP_BOUNDED|CAP_W|CAP_R and moved to old-gen
    cap_after = t.regs[3]
    assert (cap_after & (CAP_BOUNDED | CAP_W | CAP_R)) == (CAP_BOUNDED | CAP_W | CAP_R)
    desc_addr = ref_address(cap_after)
    assert not emu._is_nursery_addr(desc_addr)
    hdr = emu.mem.load_word(desc_addr)
    assert is_header(hdr) and header_subtype(hdr) == HDR_CAP_DESC and header_size(hdr) == 4
    # target_ref inside moved descriptor was traced and moved to old-gen
    moved_target = emu.mem.load_word(desc_addr + 8)
    assert is_cons_ref(moved_target)
    assert not emu._is_nursery_addr(ref_address(moved_target))
    assert emu.mem.load_word(ref_address(moved_target) + 8) == tag_fixnum(123)

    # Raw base_offset in r4 was NOT corrupted even though it looked like a nursery ref
    desc4_addr = ref_address(t.regs[4])
    assert not emu._is_nursery_addr(desc4_addr)
    assert emu.mem.load_word(desc4_addr + 16) == fake_ref_base

    # Dereferencing the survived cap via LD.CAR / ST.CAR still works
    _run_at(emu, [
        encode_i(Op.LD_CAR_CDR, 9, 3, 0),
        encode_i(Op.LI, 10, 0, tag_fixnum(456) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 3, 10, 0),
        encode_i(Op.LD_CAR_CDR, 11, 3, 0),
        encode_x(Op.HALT_NOP, 0),
    ])
    assert t.regs[9] == tag_fixnum(123) and t.regs[11] == tag_fixnum(456)


@test("allocv_extended_header_and_gc_survival", batch="phase3_gc")
def test_allocv_extended_header_and_gc_survival():
    """Large-nursery ALLOCV with len = 65536 emits a 2-word extended header
    (hdr-sub = 11111, size = 0xFFFF; Word 1 actual_sub = HDR_VECTOR,
    extended_size = 65537), shifts LD/ST payload base to +16, supports
    NARROW to element 65536, and survives C++ minor GC with both the
    extended vector and a young cons stored at its last element promoted."""
    big_nursery = 0x10_0000
    big_size = 0x10_0000      # 1 MiB nursery (> 524,312 B for len=65536)
    big_oldgen = 0x20_0000
    emu = Emulator(
        mem_size=4 * 1024 * 1024,
        nursery_base=big_nursery,
        nursery_size=big_size,
        nursery_chunk=big_size,
        oldgen_base=big_oldgen,
        oldgen_size=big_size,
    )
    t = emu.thread
    t.sp = big_nursery        # empty stack
    t.regs[1] = tag_fixnum(65536)
    t.regs[2] = (1 << 32) | 65536   # NARROW to last payload word (slot 65536)
    program = [
        _allocv_x(3, 1, 2),                                          # r3 = ext vector (len=65536)
        _alloc_cons_x(4),                                            # r4 = young cons
        encode_i(Op.LI, 5, 0, tag_fixnum(789) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 4, 5, 0),                            # car(r4) = 789
        encode_r(Op.CAP, 6, 3, 2, FUNC_NARROW, 0),                   # r6 = cap to slot 65536
        encode_s(Op.ST_WB, 6, 4, 0),                                 # vec[65536] = r4
        encode_i(Op.LD, 7, 3, 0),                                    # r7 = vec.length (+16)
        encode_i(Op.LD, 8, 6, 0),                                    # r8 = vec[65536]
        encode_i(Op.LI, 4, 0, 0),                                    # drop direct root to cons!
        encode_i(Op.LI, 6, 0, 0),                                    # drop direct root to cap!
        encode_x(Op.HALT_NOP, 0),
    ]
    for i, insn in enumerate(program):
        emu.mem.store_u32(i * 4, insn)
    t.pc = 0
    emu.run(max_instructions=100)

    vec_ref = t.regs[3]
    vec_addr = ref_address(vec_ref)
    assert vec_addr == big_nursery
    w0 = emu.mem.load_word(vec_addr)
    w1 = emu.mem.load_word(vec_addr + 8)
    assert is_header(w0) and header_subtype(w0) == HDR_EXTENDED and header_size(w0) == 0xFFFF
    assert is_header(w1) and header_subtype(w1) == HDR_VECTOR and (w1 >> 16) == 65537
    assert t.regs[7] == tag_fixnum(65536)
    assert is_cons_ref(t.regs[8])

    # Clear r8 so the ONLY path to the young cons is through extended vector slot 65536
    t.regs[8] = 0
    emu._gc_collect()

    # Source Word 1 left intact while source Word 0 holds forwarding pointer
    assert emu.mem.load_word(vec_addr + 8) == w1
    # Extended vector moved to old-gen with both header words intact
    moved_vec = t.regs[3]
    moved_addr = ref_address(moved_vec)
    assert big_oldgen <= moved_addr < big_oldgen + big_size
    assert emu.mem.load_word(moved_addr) == w0
    assert emu.mem.load_word(moved_addr + 8) == w1
    assert emu.mem.load_word(moved_addr + 16) == tag_fixnum(65536)
    # Last slot (payload word 65536 = offset 16 + 65536*8) holds forwarded cons in old-gen!
    moved_cons = emu.mem.load_word(moved_addr + 16 + 65536 * 8)
    assert is_cons_ref(moved_cons)
    assert big_oldgen <= ref_address(moved_cons) < big_oldgen + big_size
    assert emu.mem.load_word(ref_address(moved_cons) + 8) == tag_fixnum(789)


@test("gc_skips_raw_mask_gpr", batch="phase3_gc")
def test_gc_skips_raw_mask_gpr():
    """GC skips GPRs whose RAW_MASK bit is 1 even when their 64-bit bit
    pattern equals a live nursery object ref (nursery_base | 1), while
    forwarding a real tagged ref in another register."""
    emu = _emu()
    t = emu.thread
    raw_lookalike = NURSERY_BASE | 1
    program = [
        _alloc_cons_x(1),                                   # r1 = live cons at NURSERY_BASE (raw=0)
        encode_i(Op.LI, 2, 0, tag_fixnum(88) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 1, 2, 0),                   # car(r1) = 88
        # Compute raw integer equal to NURSERY_BASE | 1 into r3 via ARITH_RAW (sets RAW_MASK[3] = 1)
        encode_i(Op.LUI, 4, 0, NURSERY_BASE >> 16),
        encode_i(Op.LI, 5, 0, 1),
        encode_r(Op.ARITH_RAW, 3, 4, 5, FUNC_ADD),          # r3 = NURSERY_BASE | 1, raw=1
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    assert ref_address(t.regs[1]) == NURSERY_BASE
    assert t.regs[3] == raw_lookalike
    assert ((t.raw_mask >> 3) & 1) == 1 and ((t.raw_mask >> 1) & 1) == 0

    emu._gc_collect()

    # r1 (tagged ref) was forwarded to old-gen with car intact
    assert is_cons_ref(t.regs[1])
    assert OLDGEN_BASE <= ref_address(t.regs[1]) < OLDGEN_BASE + OLDGEN_SIZE
    assert emu.mem.load_word(ref_address(t.regs[1]) + 8) == tag_fixnum(88)
    # r3 (raw integer with RAW_MASK[3] == 1) survived GC bit-for-bit untouched
    assert t.regs[3] == raw_lookalike, f"raw GPR corrupted by GC: {t.regs[3]:#x}"


@test("gc_skips_untraced_raw_stack", batch="phase3_gc")
def test_gc_skips_untraced_raw_stack():
    """GC excludes [rsp_base, rsp_limit) when scanning the tagged stack from
    SP up to nursery_base, so raw words pushed via PUSH.RAW survive untouched
    even when [rsp_base, rsp_limit) lies strictly between SP and nursery_base."""
    emu = _emu()
    t = emu.thread
    # Place raw stack [0xF800, 0xFC00) between SP (below 0xF800) and NURSERY_BASE (0x10000)
    t.rsp_base = 0xF800
    t.rsp_limit = 0xFC00
    t.rsp = 0xFC00
    raw_lookalike = NURSERY_BASE | 1
    program = [
        _alloc_cons_x(1),                                   # r1 = live cons at NURSERY_BASE
        encode_i(Op.LI, 2, 0, tag_fixnum(91) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 1, 2, 0),                   # car(r1) = 91
        encode_r(Op.PUSH_POP, 1, 0, 0, FUNC_PUSH),          # push real cons ref on tagged stack
        encode_i(Op.LI, 1, 0, 0),                           # drop register root to cons!
        # Build raw lookalike NURSERY_BASE | 1 and push onto untraced raw stack
        encode_i(Op.LUI, 4, 0, NURSERY_BASE >> 16),
        encode_i(Op.LI, 5, 0, 1),
        encode_r(Op.ARITH_RAW, 3, 4, 5, FUNC_ADD),
        encode_r(Op.PUSH_POP, 3, 0, 0, FUNC_PUSH_RAW),      # [0xFBF8] = NURSERY_BASE | 1
        encode_x(Op.HALT_NOP, 0),
    ]
    for i, insn in enumerate(program):
        emu.mem.store_u32(CODE_BASE + i * 4, insn)
    t.pc = CODE_BASE
    t.sp = 0xF000   # strictly below rsp_base=0xF800 < rsp_limit=0xFC00 < NURSERY_BASE=0x10000
    emu.run(max_instructions=100)

    assert t.sp == 0xEFF8
    assert t.rsp == 0xFBF8
    assert emu.mem.load_word(0xFBF8) == raw_lookalike

    emu._gc_collect()

    # Tagged stack slot was forwarded to old-gen with car intact
    promoted = emu.mem.load_word(0xEFF8)
    assert is_cons_ref(promoted)
    assert OLDGEN_BASE <= ref_address(promoted) < OLDGEN_BASE + OLDGEN_SIZE
    assert emu.mem.load_word(ref_address(promoted) + 8) == tag_fixnum(91)
    # Untraced raw stack slot inside [rsp_base, rsp_limit) was NOT touched by GC
    assert emu.mem.load_word(0xFBF8) == raw_lookalike, \
        f"raw stack slot corrupted by GC: {emu.mem.load_word(0xFBF8):#x}"


@test("gc_dirty_card_record_preserves_raw_fields", batch="phase3_gc")
def test_gc_dirty_card_record_preserves_raw_fields():
    """Old-gen HDR_RECORD sitting in a dirty card forwards ONLY its tagged
    fields (1..t) and leaves raw fields untouched — even when a raw field
    equals nursery_base | 1 and even when the header sits in an earlier
    clean card while tagged and raw fields share a later dirty card."""
    emu = _emu()
    t = emu.thread
    emu.card_table_base = CARD_TABLE
    raw_lookalike = NURSERY_BASE | 1
    raw_cons_lookalike = NURSERY_BASE | 3

    # 1. Single-card old-gen HDR_RECORD at OLDGEN_BASE (0x20000):
    #    size=4 payload words: count=1, tagged[0], raw[0], raw[1]
    rec1_addr = emu.oldgen_ptr
    emu.mem.store_word(rec1_addr, make_header(HDR_RECORD, 4, 0x10))
    emu.mem.store_word(rec1_addr + 8, tag_fixnum(1))        # t = 1 tagged field
    emu.mem.store_word(rec1_addr + 16, NIL)                 # field 1 (tagged)
    emu.mem.store_word(rec1_addr + 24, raw_lookalike)       # field 2 (raw!)
    emu.mem.store_word(rec1_addr + 32, raw_cons_lookalike)  # field 3 (raw!)
    emu.oldgen_ptr = rec1_addr + 40
    # Pad up to next 64-byte card boundary (0x20040) with a 3-word filler vector
    pad_addr = emu.oldgen_ptr
    emu.mem.store_word(pad_addr, make_header(HDR_VECTOR, 2, 0))
    emu.oldgen_ptr = pad_addr + 24
    assert emu.oldgen_ptr == OLDGEN_BASE + 0x40

    # 2. Multi-card old-gen HDR_RECORD starting at 0x20040 (card N):
    #    header at +0, count=7 at +8, tagged fields 1..7 at +16..+64 (+64 = 0x20080 in card N+1!),
    #    raw field 0 at +72 (0x20088, ALSO in card N+1!).
    rec2_addr = emu.oldgen_ptr
    emu.mem.store_word(rec2_addr, make_header(HDR_RECORD, 9, 0x11))
    emu.mem.store_word(rec2_addr + 8, tag_fixnum(7))        # t = 7 tagged fields
    for i in range(1, 8):
        emu.mem.store_word(rec2_addr + 8 + i * 8, NIL)
    emu.mem.store_word(rec2_addr + 8 + 8 * 8, raw_lookalike)  # field 8 (raw at 0x20088!)
    emu.oldgen_ptr = rec2_addr + 80

    t.regs[10] = make_ref(rec1_addr)
    t.regs[11] = make_ref(rec2_addr)
    program = [
        _alloc_cons_x(1),                                   # r1 = young cons at NURSERY_BASE
        encode_i(Op.LI, 2, 0, tag_fixnum(42) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 1, 2, 0),                   # car(r1) = 42
        _alloc_cons_x(3),                                   # r3 = second young cons
        encode_i(Op.LI, 2, 0, tag_fixnum(99) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 3, 2, 0),                   # car(r3) = 99
        encode_s(Op.ST_WB, 10, 1, 1),                       # rec1 tagged[0] = r1 (dirties card 0)
        encode_s(Op.ST_WB, 11, 3, 7),                       # rec2 tagged[6] = r3 (dirties ONLY card 2!)
        # Drop register roots to both young conses!
        encode_i(Op.LI, 1, 0, 0),
        encode_i(Op.LI, 3, 0, 0),
        encode_x(Op.HALT_NOP, 0),
    ]
    _load_and_run(emu, program)

    # Verify card 1 (rec2's header card) is CLEAN while card 0 and card 2 are DIRTY
    c0 = rec1_addr >> emu.card_shift
    c1 = rec2_addr >> emu.card_shift
    c2 = (rec2_addr + 64) >> emu.card_shift
    assert emu.card_table[c0] == 0xFF and emu.card_table[c1] == 0 and emu.card_table[c2] == 0xFF

    emu._gc_collect()

    # rec1: tagged field promoted to old-gen, both raw fields untouched
    f1 = emu.mem.load_word(rec1_addr + 16)
    assert is_cons_ref(f1) and OLDGEN_BASE <= ref_address(f1) < OLDGEN_BASE + OLDGEN_SIZE
    assert emu.mem.load_word(ref_address(f1) + 8) == tag_fixnum(42)
    assert emu.mem.load_word(rec1_addr + 24) == raw_lookalike, "rec1 raw[0] corrupted"
    assert emu.mem.load_word(rec1_addr + 32) == raw_cons_lookalike, "rec1 raw[1] corrupted"

    # rec2: tagged field 7 promoted to old-gen, raw field 8 in the same dirty card untouched
    f2 = emu.mem.load_word(rec2_addr + 64)
    assert is_cons_ref(f2) and OLDGEN_BASE <= ref_address(f2) < OLDGEN_BASE + OLDGEN_SIZE
    assert emu.mem.load_word(ref_address(f2) + 8) == tag_fixnum(99)
    assert emu.mem.load_word(rec2_addr + 72) == raw_lookalike, "rec2 raw[0] corrupted"
    assert emu.card_table[c0] == 0 and emu.card_table[c2] == 0


@test("gc_dirty_card_cap_desc_preserves_raw_words", batch="phase3_gc")
def test_gc_dirty_card_cap_desc_preserves_raw_words():
    """Old-gen HDR_CAP_DESC sharing a dirty card updates target_ref (payload
    word 0) while leaving raw words 1..3 (base_offset, length, perms)
    untouched even when base_offset == nursery_base | 1."""
    emu = _emu()
    t = emu.thread
    raw_lookalike = NURSERY_BASE | 1
    raw_len_lookalike = NURSERY_BASE | 3

    # Allocate two young cons cells first (r1 at NURSERY_BASE, r2 at NURSERY_BASE+24)
    _load_and_run(emu, [
        _alloc_cons_x(1),
        encode_i(Op.LI, 5, 0, tag_fixnum(55) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 1, 5, 0),                   # car(r1) = 55
        _alloc_cons_x(2),
        encode_i(Op.LI, 5, 0, tag_fixnum(66) & 0xFFFF),
        encode_s(Op.ST_CAR_CDR, 2, 5, 0),                   # car(r2) = 66
        encode_x(Op.HALT_NOP, 0),
    ])
    young1 = t.regs[1]

    # Place a 1-field old vector (16B) and a HDR_CAP_DESC (40B) in the SAME 64-byte card
    vec_ref = _old_vector(emu, 1)                           # 0x20000..0x20010
    desc_addr = emu.oldgen_ptr                              # 0x20010..0x20038
    assert (ref_address(vec_ref) >> emu.card_shift) == (desc_addr >> emu.card_shift)
    emu.mem.store_word(desc_addr, make_header(HDR_CAP_DESC, 4, 0))
    emu.mem.store_word(desc_addr + 8, young1)               # traced target_ref -> young1
    emu.mem.store_word(desc_addr + 16, raw_lookalike)       # raw base_offset == nursery_base | 1
    emu.mem.store_word(desc_addr + 24, raw_len_lookalike)   # raw length == nursery_base | 3
    emu.mem.store_word(desc_addr + 32, PERM_R | PERM_W)     # raw perms
    emu.oldgen_ptr = desc_addr + 40

    # Dirty the shared card via ST.WB into the sibling old vector, then drop young roots
    t.regs[3] = vec_ref
    _run_at(emu, [
        encode_s(Op.ST_WB, 3, 2, 0),                        # dirties shared card
        encode_i(Op.LI, 1, 0, 0),                           # drop root to young1
        encode_i(Op.LI, 2, 0, 0),                           # drop root to young2
        encode_x(Op.HALT_NOP, 0),
    ])

    emu._gc_collect()

    # Sibling vector field forwarded young2
    moved2 = emu.mem.load_word(ref_address(vec_ref) + 8)
    assert is_cons_ref(moved2) and OLDGEN_BASE <= ref_address(moved2) < OLDGEN_BASE + OLDGEN_SIZE
    assert emu.mem.load_word(ref_address(moved2) + 8) == tag_fixnum(66)

    # HDR_CAP_DESC target_ref forwarded young1, raw words 1..3 untouched
    moved1 = emu.mem.load_word(desc_addr + 8)
    assert is_cons_ref(moved1) and OLDGEN_BASE <= ref_address(moved1) < OLDGEN_BASE + OLDGEN_SIZE
    assert emu.mem.load_word(ref_address(moved1) + 8) == tag_fixnum(55)
    assert emu.mem.load_word(desc_addr + 16) == raw_lookalike, "cap desc base_offset corrupted"
    assert emu.mem.load_word(desc_addr + 24) == raw_len_lookalike, "cap desc length corrupted"
    assert emu.mem.load_word(desc_addr + 32) == (PERM_R | PERM_W)


@test("cap_sealed_call_ic_and_fast_wo_perms", batch="phase3_trap")
def test_cap_sealed_call_ic_and_fast_wo_perms():
    """CALL.IC and TAILCALL.IC hit through a sealed PERM_X capability, trap
    TRAP_CAPABILITY_VIOLATION without PERM_X, and fast-path write-only refs
    (bits[63:61] = 010) allow fixnum stores while rejecting reads, ref stores,
    and calls."""
    from lm1.asm import Assembler

    emu = _emu()
    t = emu.thread
    src = f"""\
    LI  sp, {STACK_TOP}
    LI  fp, {STACK_TOP}
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, cap_handler
    LI  r15, {TRAP_TABLE + 0x60 * 8}
    STR r15, r14, 0
    LI  r1, 3
    LI32 r2, {make_header(0, 0, 0x77)}
    CTL.WR r2, r1, CTL_TEMPLATE
    ALLOC r10, 2, 3                    ; shape 0x77 receiver
    LI  r1, 2
    LI  r2, 32
    SHL r1, r1, r2
    LI  r2, PERM_R | PERM_X
    MKCAP r11, r10, r1, r2
    LI  r2, PERM_R
    MKCAP r12, r10, r1, r2
    LI  r3, 0x99
    SEAL r11, r11, r3                  ; sealed WITH PERM_X
    SEAL r12, r12, r3                  ; sealed WITHOUT PERM_X
    ; Install IC entries for both call_site and tail_site
    LI  r4, call_site
    LI  r5, ic_target
    IC.INSTALL r4, r10, r5
    LI  r4, tail_site
    LI  r5, tail_target
    IC.INSTALL r4, r10, r5
    ; Build fast-path write-only ref (bits[63:61] = 010, CAP_W=1, CAP_R=0)
    LI  r6, 1
    LI  r7, 62
    SHL r6, r6, r7
    OR  r13, r10, r6
    CTL.WR r0, r0, CTL_RAW_MASK        ; mark Supervisor-built WO ref as tagged
    ; Drop to User mode
    LI  r1, 1
    CTL.WR r1, r0, CTL_PRIV_MODE
    ; Fast-path WO: fixnum ST ok, ref ST / LD / TST.SHAPE / CALL.IC trap
    LI  r1, {tag_fixnum(55)}
    ST.FLD r13, r1, 0                  ; ok (PERM_W)
    ST.FLD r13, r10, 1                 ; cap 1: no PERM_STORE_REF
    LD.FLD r2, r13, 0                  ; cap 2: no PERM_R
    TST.SHAPE r2, r13, 0x77            ; cap 3: no PERM_R
    CALL.IC r13                        ; cap 4: no PERM_X
    ; Sealed CALL.IC without PERM_X traps; WITH PERM_X hits!
    CALL.IC r12                        ; cap 5
    TAILCALL.IC r12                    ; cap 6
call_site:
    CALL.IC r11                        ; hits -> ic_target sets r8 = 0x1C01
tail_site:
    TAILCALL.IC r11                    ; hits -> tail_target sets r9 = 0x1C02 & halts

ic_target:
    LI  r8, 0x1C01
    RET

tail_target:
    LI  r9, 0x1C02
    LD.FLD r7, r10, 0                  ; read back fixnum 55 stored via WO ref
    HALT

cap_handler:
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT
"""
    binary = Assembler().assemble(src)
    binary += b"\0" * (-len(binary) % 8)
    emu.mem.load_words(0, [int.from_bytes(binary[i:i + 8], "little")
                           for i in range(0, len(binary), 8)])
    t.pc = 0
    emu.run(max_instructions=5000)
    assert t.halted
    assert t.regs[7] == tag_fixnum(55)
    assert t.regs[8] == 0x1C01
    assert t.regs[9] == 0x1C02
    assert t.regs[20] == 6, f"expected 6 TRAP_CAPABILITY_VIOL, got {t.regs[20]}"


@test("poll_await_engine_and_asm", batch="phase3_trap")
def test_poll_await_engine_and_asm():
    """POLL.ENGINE returns T and clears RAW_MASK[Rd], AWAIT.ENGINE completes
    in both Supervisor and User modes, OP_ENQ_COMPACT imm16 >= 3 is reserved
    (TRAP_UNIMPLEMENTED), ENQ.COMPACT traps TRAP_PRIVILEGE in User mode, and
    the assembler emits all Family 7 mnemonics accurately."""
    from lm1.asm import Assembler
    from lm1.decode import (
        FUNC_AWAIT_ENGINE, FUNC_ENQ_COMPACT, FUNC_POLL_ENGINE,
        decode as dec_word, reserved as is_reserved,
    )

    asm = Assembler()
    words = asm.assemble_to_words("""
        ENQ.SCAN r1, r2
        ENQ.COPY r3, r1, r2
        ENQ.FIXUP r1, r2
        ENQ.COMPACT r1
        POLL.ENGINE r4, r5
        AWAIT.ENGINE r5
    """)
    assert [dec_word(w).opcode for w in words] == [
        Op.ENQ_SCAN, Op.ENQ_COPY, Op.ENQ_FIXUP,
        Op.ENQ_COMPACT, Op.ENQ_COMPACT, Op.ENQ_COMPACT,
    ]
    assert dec_word(words[3]).imm16 == FUNC_ENQ_COMPACT
    assert (dec_word(words[4]).rd, dec_word(words[4]).rs1, dec_word(words[4]).imm16) == (4, 5, FUNC_POLL_ENGINE)
    assert (dec_word(words[5]).rd, dec_word(words[5]).rs1, dec_word(words[5]).imm16) == (0, 5, FUNC_AWAIT_ENGINE)
    assert not is_reserved(dec_word(words[3]))
    assert not is_reserved(dec_word(words[4]))
    assert not is_reserved(dec_word(words[5]))
    assert is_reserved(dec_word(encode_i(Op.ENQ_COMPACT, 1, 0, 3)))

    emu = _emu()
    t = emu.thread
    src = f"""\
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, trap_handler
    LI  r15, {TRAP_TABLE + TRAP_PRIVILEGE * 8}
    STR r15, r14, 0
    LI  r15, {TRAP_TABLE + TRAP_UNIMPLEMENTED * 8}
    STR r15, r14, 0
    ; Mark r1 raw via ADD, then verify POLL.ENGINE clears RAW_MASK[r1]
    LI  r10, 7
    ADD r1, r10, r10
    POLL.ENGINE r1, r0
    CTL.RD r2, r0, CTL_RAW_MASK
    AWAIT.ENGINE r0
    ; Reserved imm16 = 3 traps TRAP_UNIMPLEMENTED (Supervisor)
    .u32 {encode_i(Op.ENQ_COMPACT, 3, 0, 3):#010x}
    ; Drop to User mode
    LI  r10, 1
    CTL.WR r10, r0, CTL_PRIV_MODE
    ADD r4, r10, r10
    POLL.ENGINE r4, r0
    CTL.RD r5, r0, CTL_RAW_MASK
    AWAIT.ENGINE r0
    ; ENQ.COMPACT in User mode traps TRAP_PRIVILEGE
    ENQ.COMPACT r10
    ; Reserved imm16 = 4 in User mode traps TRAP_UNIMPLEMENTED
    .u32 {encode_i(Op.ENQ_COMPACT, 6, 0, 4):#010x}
    HALT

trap_handler:
    TRAP.CAUSE r21
    LI  r22, 8
    SHL r20, r20, r22
    OR  r20, r20, r21
    ERET.NEXT
"""
    binary = Assembler().assemble(src)
    binary += b"\0" * (-len(binary) % 8)
    emu.mem.load_words(0, [int.from_bytes(binary[i:i + 8], "little")
                           for i in range(0, len(binary), 8)])
    t.pc = 0
    emu.run(max_instructions=5000)
    assert t.halted
    assert t.regs[1] == T, f"Supervisor POLL.ENGINE r1={t.regs[1]:#x}"
    assert (t.regs[2] & (1 << 1)) == 0, f"POLL.ENGINE did not clear RAW_MASK[1]: {t.regs[2]:#x}"
    assert t.regs[4] == T, f"User POLL.ENGINE r4={t.regs[4]:#x}"
    assert (t.regs[5] & (1 << 4)) == 0, f"User POLL.ENGINE did not clear RAW_MASK[4]: {t.regs[5]:#x}"
    expected_traps = (TRAP_UNIMPLEMENTED << 16) | (TRAP_PRIVILEGE << 8) | TRAP_UNIMPLEMENTED
    assert t.regs[20] == expected_traps, f"trap log={t.regs[20]:#x}, expected={expected_traps:#x}"

