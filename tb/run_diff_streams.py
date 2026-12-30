#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""Differential Verilator-vs-C++ randomized instruction stream check.

Generates 16 deterministic seeded LM-1 programs covering scalar arithmetic,
bitwise ops, tagged fixnum arithmetic & comparisons, FIX.TAG/FIX.UNTAG/MOV,
CTL.RD/CTL.WR, untraced raw stack ops, tagged stack ops, allocation, field
loads/stores, Family 8 capability ops (MKCAP/CHKCAP/NARROW/SEAL/UNSEAL),
raw memory ops, CALL.REG/JR/CALL.CLOSURE/CALL.IC, atomics (CAS.TAGGED/FAA),
and local messaging (SEND/TRY.RECV) across both Supervisor and User modes.

Each program is executed on BOTH the Verilator RTL simulator (Vlm1_tb) and
the C++ chiplet model (lm1.chiplet.Emulator), asserting exact equality of
all 32 GPRs (r0..r31) and INSTRET.
"""

from __future__ import annotations

import io
import os
import random
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "emu"))

from lm1 import chiplet
from lm1.decode import (
    Op, encode_b, encode_i, encode_r, encode_s, encode_x,
    FUNC_ADD, FUNC_SUB, FUNC_MUL, FUNC_DIV, FUNC_MOD,
    FUNC_AND, FUNC_OR, FUNC_XOR, FUNC_SHL, FUNC_SHR, FUNC_ASR, FUNC_NOT,
    FUNC_ADD_FIX, FUNC_SUB_FIX, FUNC_MUL_FIX, FUNC_DIV_FIX,
    FUNC_CMP, FUNC_EQ,
    FUNC_FIX_TAG, FUNC_FIX_UNTAG, FUNC_MOV,
    FUNC_MKCAP, FUNC_CHKCAP, FUNC_NARROW, FUNC_SEAL, FUNC_UNSEAL,
    FUNC_PUSH, FUNC_POP, FUNC_PUSH_RAW, FUNC_POP_RAW,
    FUNC_ERET_NEXT, FUNC_FENCE_GC,
    PERM_R, PERM_W, PERM_X, PERM_STORE_REF, PERM_SEAL,
    CTL_TRAP_TABLE, CTL_TEMPLATE, CTL_CARD_BASE, CTL_CARD_SHIFT,
    CTL_GEN_BOUNDARY, CTL_QUEUE_BASE, CTL_THREAD_ARG, CTL_THREAD_CTRL,
    CTL_PRIV_MODE, CTL_RAW_MASK, CTL_RSP, CTL_RSP_BASE, CTL_RSP_LIMIT,
)
from lm1.word import (
    HDR_CAP_DESC, HDR_CLOSURE, HDR_CONS, HDR_VECTOR,
    NIL, T, WORD_MASK, make_header, tag_fixnum,
)

MEM_WORDS = 1 << 16  # 512 KiB (matches lm1_tb MEM_DEPTH_LOG2 = 16)
SIM_BIN = ROOT / "tb" / "build" / "obj_dir" / "Vlm1_tb"

# Fixed regions inside the 512 KiB tile SRAM (all < 0x80000)
HANDLER_ADDR = 0x1000
LEAF_ADDR    = 0x1040
DATA_BASE    = 0x2000
RSTACK_BASE  = 0x3000
RSTACK_INIT  = 0x3100
RSTACK_LIMIT = 0x3200
STACK_TOP    = 0x4000
TRAP_TABLE   = 0x5000
CARD_TABLE   = 0x6000
NURSERY_BASE = 0x7000
NURSERY_LIM  = 0xF000
GEN_BOUNDARY = 0x9000

# Register pools (never overwrite r25=nl, r26=np, r28=lr, r29=fp, r30=sp)
R_WORK  = (1, 2, 3, 4, 5, 6, 7, 8, 9)
R_OBJ   = (10, 11, 12, 13, 14, 15)
R_CAP   = (16, 17, 18, 19)
R_BASE  = (20, 21)         # raw scratch bases in [0x2000, 0x2100]
R_CODE  = (22, 23)         # code targets / code caps
R_QUEUE = 24               # queue descriptor (fixnum 0..3)
R_TMP   = 27
R_COUNT = 31               # trap counter updated by handler

_ALL_TRAPS = (
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
    0x10, 0x11, 0x20, 0x30, 0x32,
    0x60, 0x62, 0x70, 0x71, 0x7E, 0x7F,
)

_SAFE_CTL_RD = (
    CTL_CARD_BASE, CTL_CARD_SHIFT, CTL_GEN_BOUNDARY, CTL_QUEUE_BASE,
    CTL_THREAD_ARG, CTL_THREAD_CTRL, CTL_PRIV_MODE, CTL_RAW_MASK,
    CTL_RSP, CTL_RSP_BASE, CTL_RSP_LIMIT, 0x0E, 0x0F,
)
_SAFE_CTL_WR = (
    CTL_CARD_SHIFT, CTL_QUEUE_BASE, CTL_THREAD_ARG, CTL_RAW_MASK, 0x0E, 0x0F,
)


def _li32(rd: int, value: int) -> list[int]:
    return [encode_i(Op.LI32, rd, 0, 0), value & 0xFFFF_FFFF]


def _build_stream_image(seed: int, n_body: int = 120) -> list[int]:
    """Generate a deterministic 512 KiB memory image (65536 u64 words)."""
    rng = random.Random(seed)
    user_mode = (seed % 2) == 1

    # Assemble instruction words into a byte array of 512 KiB
    mem = bytearray(MEM_WORDS * 8)

    def put_insns(addr: int, insns: list[int]) -> int:
        for insn in insns:
            mem[addr:addr + 4] = (insn & 0xFFFF_FFFF).to_bytes(4, "little")
            addr += 4
        return addr

    # Trap handler at HANDLER_ADDR: record cause/count in r31 and skip via ERET.NEXT
    handler_insns = [
        encode_i(Op.SYS_INFO, R_TMP, 3, 0),                   # r27 = trap_cause
        encode_r(Op.ARITH_RAW, R_COUNT, R_COUNT, R_TMP, FUNC_ADD),
        encode_i(Op.LI, R_TMP, 0, 1),
        encode_r(Op.ARITH_RAW, R_COUNT, R_COUNT, R_TMP, FUNC_ADD),
        encode_r(Op.ERET, 0, 0, 0, FUNC_ERET_NEXT),
    ]
    put_insns(HANDLER_ADDR, handler_insns)

    # Leaf callable helper at LEAF_ADDR: tag-safe arithmetic + RET
    leaf_insns = [
        encode_i(Op.ADD_FIX_IMM, 1, 1, tag_fixnum(3) & 0xFFFF),
        encode_x(Op.RET, 0),
    ]
    put_insns(LEAF_ADDR, leaf_insns)

    # Pre-populate trap table with HANDLER_ADDR for every trap code
    for code in _ALL_TRAPS:
        off = TRAP_TABLE + code * 8
        mem[off:off + 8] = HANDLER_ADDR.to_bytes(8, "little")

    # Pre-populate scratch data words in [DATA_BASE, DATA_BASE + 0x200)
    for off in range(DATA_BASE, DATA_BASE + 0x200, 8):
        val = tag_fixnum(rng.randrange(-32, 32)) & WORD_MASK
        mem[off:off + 8] = val.to_bytes(8, "little")

    # Build preamble at PC=0
    code: list[int] = [
        # Stack, frame, nursery, trap table, card table, raw stack bounds
        encode_i(Op.LI, 30, 0, STACK_TOP),
        encode_i(Op.LI, 29, 0, STACK_TOP),
        encode_i(Op.LI, 28, 0, 0),
        encode_i(Op.LI, 26, 0, NURSERY_BASE),
        *_li32(25, NURSERY_LIM),
        encode_i(Op.LI, 1, 0, TRAP_TABLE),
        encode_i(Op.CTL_WR, 1, 0, CTL_TRAP_TABLE),
        encode_i(Op.LI, 1, 0, CARD_TABLE),
        encode_i(Op.CTL_WR, 1, 0, CTL_CARD_BASE),
        encode_i(Op.LI, 1, 0, 6),
        encode_i(Op.CTL_WR, 1, 0, CTL_CARD_SHIFT),
        *_li32(1, GEN_BOUNDARY),
        encode_i(Op.CTL_WR, 1, 0, CTL_GEN_BOUNDARY),
        encode_i(Op.LI, 1, 0, RSTACK_BASE),
        encode_i(Op.CTL_WR, 1, 0, CTL_RSP_BASE),
        encode_i(Op.LI, 1, 0, RSTACK_LIMIT),
        encode_i(Op.CTL_WR, 1, 0, CTL_RSP_LIMIT),
        encode_i(Op.LI, 1, 0, RSTACK_INIT),
        encode_i(Op.CTL_WR, 1, 0, CTL_RSP),
        # Header templates 0..4
        encode_i(Op.LI, 1, 0, 0),
        *_li32(2, make_header(HDR_CONS, 2, 0)),
        encode_i(Op.CTL_WR, 2, 1, CTL_TEMPLATE),
        encode_i(Op.LI, 1, 0, 1),
        *_li32(2, make_header(HDR_CLOSURE, 0, 1)),
        encode_i(Op.CTL_WR, 2, 1, CTL_TEMPLATE),
        encode_i(Op.LI, 1, 0, 2),
        *_li32(2, make_header(HDR_VECTOR, 0, 2)),
        encode_i(Op.CTL_WR, 2, 1, CTL_TEMPLATE),
        encode_i(Op.LI, 1, 0, 3),
        *_li32(2, make_header(0, 0, 0x42)),
        encode_i(Op.CTL_WR, 2, 1, CTL_TEMPLATE),
        encode_i(Op.LI, 1, 0, 4),
        *_li32(2, make_header(HDR_CAP_DESC, 4, 0x55)),
        encode_i(Op.CTL_WR, 2, 1, CTL_TEMPLATE),
        # Seed initial objects in R_OBJ (r10..r15)
        encode_i(Op.LI, 1, 0, tag_fixnum(11) & 0xFFFF),
        encode_i(Op.LI, 2, 0, tag_fixnum(22) & 0xFFFF),
        encode_r(Op.ALLOC_CONS, 10, 1, 2, 0),                      # r10 = cons
        encode_x(Op.ALLOC, (11 << 21) | (6 << 16) | 3),            # r11 = 6-slot obj (shape 0x42)
        encode_i(Op.LI, 3, 0, tag_fixnum(5) & 0xFFFF),
        encode_x(Op.ALLOCV, (12 << 21) | (3 << 16) | 2),           # r12 = 5-elem vector
        encode_i(Op.LI, 4, 0, LEAF_ADDR),
        encode_x(Op.ALLOC_CLOSURE, (13 << 21) | (4 << 16) | (2 << 11)),  # r13 = closure
        encode_x(Op.ALLOC, (14 << 21) | (6 << 16) | 3),            # r14 = raw buffer obj (48B)
        encode_r(Op.ALLOC_CONS, 15, 10, 11, 0),                    # r15 = cons(r10, r11)
        # Seed capabilities in R_CAP (r16..r19)
        # r16: bounded RW+SR cap on r11 [0, 6)
        encode_i(Op.LI, 1, 0, 6),
        encode_i(Op.LI, 2, 0, 32),
        encode_r(Op.BITWISE, 1, 1, 2, FUNC_SHL),
        encode_i(Op.LI, 3, 0, PERM_R | PERM_W | PERM_STORE_REF),
        encode_r(Op.CAP, 16, 11, 1, FUNC_MKCAP, 3 << 1),
        # r17: bounded RO cap on r11 [1, 4)
        encode_i(Op.LI, 1, 0, 4),
        encode_r(Op.BITWISE, 1, 1, 2, FUNC_SHL),
        encode_i(Op.LI, 4, 0, 1),
        encode_r(Op.BITWISE, 1, 1, 4, FUNC_OR),
        encode_i(Op.LI, 3, 0, PERM_R),
        encode_r(Op.CAP, 17, 11, 1, FUNC_MKCAP, 3 << 1),
        # r18: bounded RW raw byte-slice cap on r14 [0, 32B)
        encode_i(Op.LI, 1, 0, 32),
        encode_r(Op.BITWISE, 1, 1, 2, FUNC_SHL),
        encode_i(Op.LI, 3, 0, PERM_R | PERM_W),
        encode_r(Op.CAP, 18, 14, 1, FUNC_MKCAP, 3 << 1),
        # r19: PERM_SEAL authority cap (type 0x33)
        encode_i(Op.LI, 1, 0, 0x33),
        encode_i(Op.LI, 3, 0, PERM_SEAL),
        encode_r(Op.CAP, 19, 11, 1, FUNC_MKCAP, 3 << 1),
        # Base addresses (r20, r21), code caps (r22, r23), queue desc (r24)
        encode_i(Op.LI, 20, 0, DATA_BASE),
        encode_i(Op.LI, 21, 0, DATA_BASE + 0x80),
        encode_i(Op.LI, 22, 0, LEAF_ADDR),
        encode_i(Op.LI, 1, 0, 1),
        encode_r(Op.BITWISE, 3, 22, 1, FUNC_OR),                   # make_ref(LEAF_ADDR)
        encode_i(Op.LI, 1, 0, 16),
        encode_r(Op.BITWISE, 1, 1, 2, FUNC_SHL),                   # len=16, base=0
        encode_i(Op.LI, 4, 0, PERM_X),
        encode_r(Op.CAP, 23, 3, 1, FUNC_MKCAP, 4 << 1),            # bounded PERM_X code cap
        encode_i(Op.LI, R_QUEUE, 0, tag_fixnum(rng.randrange(4)) & 0xFFFF),
        # Initialize work registers r1..r9 with a mix of fixnums, specials, raw ints
        *[encode_i(Op.LI, r, 0, tag_fixnum(rng.randrange(-25, 26)) & 0xFFFF) for r in R_WORK],
        encode_i(Op.LI, R_COUNT, 0, 0),
        # Clean RAW_MASK before entering body (or drop to User mode)
        encode_i(Op.CTL_WR, 0, 0, CTL_RAW_MASK),
    ]
    if user_mode:
        code.extend([
            encode_i(Op.LI, R_TMP, 0, 1),
            encode_i(Op.CTL_WR, R_TMP, 0, CTL_PRIV_MODE),
        ])

    # Randomized instruction body (only forward branches so termination is guaranteed)
    choices = [
        ("arith_raw", 7), ("bitwise", 7), ("arith_fix", 8), ("add_fix_imm", 5),
        ("cmp_eq", 5), ("tst", 4), ("tst_shape", 4), ("fix_conv", 7),
        ("ctl_rd", 5), ("ctl_wr", 3), ("raw_stack", 8), ("tag_stack", 5),
        ("alloc", 5), ("field_ld", 7), ("field_st", 7), ("cap", 9),
        ("raw_mem", 6), ("branch", 4), ("call_leaf", 5), ("atomic", 6),
        ("queue", 4), ("li_lui", 5), ("sys_info", 4),
    ]
    kinds = [k for k, _ in choices]
    weights = [w for _, w in choices]

    def r_work() -> int:
        return rng.choice(R_WORK)

    def r_obj_or_cap() -> int:
        return rng.choice(R_OBJ + R_CAP)

    def r_any() -> int:
        return rng.choice(R_WORK + R_OBJ + R_CAP)

    for _ in range(n_body):
        kind = rng.choices(kinds, weights)[0]
        if kind == "arith_raw":
            func = rng.choice((FUNC_ADD, FUNC_SUB, FUNC_MUL, FUNC_DIV, FUNC_MOD))
            code.append(encode_r(Op.ARITH_RAW, r_work(), r_work(), r_work(), func))
        elif kind == "bitwise":
            func = rng.choice((FUNC_AND, FUNC_OR, FUNC_XOR, FUNC_SHL, FUNC_SHR, FUNC_ASR, FUNC_NOT))
            code.append(encode_r(Op.BITWISE, r_work(), r_work(), r_work(), func))
        elif kind == "arith_fix":
            func = rng.choice((FUNC_ADD_FIX, FUNC_SUB_FIX, FUNC_MUL_FIX, FUNC_DIV_FIX))
            code.append(encode_r(Op.ARITH_FIX, r_work(), r_work(), r_work(), func))
        elif kind == "add_fix_imm":
            imm = tag_fixnum(rng.randrange(-40, 41)) & 0xFFFF
            code.append(encode_i(Op.ADD_FIX_IMM, r_work(), r_work(), imm))
        elif kind == "cmp_eq":
            func = rng.choice((FUNC_CMP, FUNC_EQ))
            code.append(encode_r(Op.CMP_TAGGED, r_work(), r_any(), r_any(), func))
        elif kind == "tst":
            code.append(encode_i(Op.TST, r_work(), r_any(), rng.randrange(8)))
        elif kind == "tst_shape":
            code.append(encode_i(Op.TST_SHAPE, r_work(), r_obj_or_cap(), rng.choice((0, 1, 2, 0x42))))
        elif kind == "fix_conv":
            func = rng.choice((FUNC_FIX_TAG, FUNC_FIX_UNTAG, FUNC_MOV))
            code.append(encode_r(Op.FIX_CONV, r_work(), r_any(), 0, func))
        elif kind == "ctl_rd":
            ctl_id = rng.choice(_SAFE_CTL_RD)
            code.append(encode_i(Op.CTL_RD, r_work(), r_work(), ctl_id))
        elif kind == "ctl_wr":
            ctl_id = rng.choice(_SAFE_CTL_WR)
            code.append(encode_i(Op.CTL_WR, r_work(), r_work(), ctl_id))
        elif kind == "raw_stack":
            sub = rng.randrange(5)
            if sub == 0:
                code.append(encode_r(Op.PUSH_POP, r_any(), 0, 0, FUNC_PUSH_RAW))
            elif sub == 1:
                code.append(encode_r(Op.PUSH_POP, r_work(), 0, 0, FUNC_POP_RAW))
            elif sub == 2:
                code.append(encode_i(Op.LDR_RAW, r_work(), 0, rng.randrange(-3, 4) & 0xFFFF))
            elif sub == 3:
                code.append(encode_i(Op.STR_RAW, r_any(), 0, rng.randrange(-3, 4) & 0xFFFF))
            else:
                code.append(encode_i(Op.ADJ_RSP, 0, 0, rng.randrange(-2, 3) & 0xFFFF))
        elif kind == "tag_stack":
            sub = rng.randrange(3)
            if sub == 0:
                code.append(encode_r(Op.PUSH_POP, r_work(), 0, 0, FUNC_PUSH))
                code.append(encode_r(Op.PUSH_POP, r_work(), 0, 0, FUNC_POP))
            elif sub == 1:
                mask = rng.choice((0x0006, 0x0018, 0x0060))
                code.append(encode_i(Op.PUSH_MULTI, 0, 0, mask))
                code.append(encode_i(Op.POP_MULTI, 0, 0, mask))
            else:
                code.append(encode_r(Op.PUSH_POP, r_work(), 0, 0, FUNC_PUSH))
        elif kind == "alloc":
            sub = rng.randrange(3)
            if sub == 0:
                code.append(encode_x(Op.ALLOC, (rng.choice(R_OBJ) << 21) | (rng.randrange(1, 5) << 16) | 3))
            elif sub == 1:
                code.append(encode_r(Op.ALLOC_CONS, rng.choice(R_OBJ), r_work(), r_work(), 0))
            else:
                code.append(encode_i(Op.LI, R_TMP, 0, tag_fixnum(rng.randrange(0, 4)) & 0xFFFF))
                code.append(encode_x(Op.ALLOCV, (rng.choice(R_OBJ) << 21) | (R_TMP << 16) | 2))
        elif kind == "field_ld":
            if rng.random() < 0.65:
                code.append(encode_i(Op.LD, r_work(), r_obj_or_cap(), rng.randrange(6)))
            else:
                code.append(encode_i(Op.LD_CAR_CDR, r_work(), r_obj_or_cap(), rng.randrange(2)))
        elif kind == "field_st":
            op = rng.choice((Op.ST, Op.ST_WB, Op.ST_CAR_CDR))
            fld = rng.randrange(2) if op == Op.ST_CAR_CDR else rng.randrange(5)
            code.append(encode_s(op, r_obj_or_cap(), r_any(), fld))
        elif kind == "cap":
            sub = rng.randrange(5)
            if sub == 0:  # CHKCAP
                code.append(encode_r(Op.CAP, 0, r_obj_or_cap(), rng.randrange(32), FUNC_CHKCAP))
            elif sub == 1:  # NARROW
                rel_b = rng.randrange(3)
                new_l = rng.randrange(1, 4)
                code.append(encode_i(Op.LI, R_TMP, 0, new_l))
                code.append(encode_i(Op.LI, 9, 0, 32))
                code.append(encode_r(Op.BITWISE, R_TMP, R_TMP, 9, FUNC_SHL))
                code.append(encode_i(Op.LI, 9, 0, rel_b))
                code.append(encode_r(Op.BITWISE, R_TMP, R_TMP, 9, FUNC_OR))
                code.append(encode_r(Op.CAP, rng.choice((16, 17)), r_obj_or_cap(), R_TMP,
                                     FUNC_NARROW, (rng.choice((0, PERM_W, PERM_STORE_REF)) & 0x1F) << 1))
            elif sub == 2:  # SEAL
                code.append(encode_r(Op.CAP, rng.choice((16, 17)), r_obj_or_cap(), 19, FUNC_SEAL))
            elif sub == 3:  # UNSEAL
                code.append(encode_r(Op.CAP, rng.choice((16, 17)), r_obj_or_cap(), 19, FUNC_UNSEAL))
            else:  # MKCAP (traps TRAP_PRIVILEGE in User mode; safe bounds in Supervisor)
                rel_b = rng.randrange(3)
                new_l = rng.randrange(1, 4)
                perms = rng.choice((PERM_R, PERM_R | PERM_W, PERM_R | PERM_W | PERM_STORE_REF, PERM_X))
                code.append(encode_i(Op.LI, R_TMP, 0, new_l))
                code.append(encode_i(Op.LI, 9, 0, 32))
                code.append(encode_r(Op.BITWISE, R_TMP, R_TMP, 9, FUNC_SHL))
                code.append(encode_i(Op.LI, 9, 0, rel_b))
                code.append(encode_r(Op.BITWISE, R_TMP, R_TMP, 9, FUNC_OR))
                code.append(encode_i(Op.LI, 9, 0, perms))
                code.append(encode_r(Op.CAP, 16, r_obj_or_cap(), R_TMP, FUNC_MKCAP, 9 << 1))
        elif kind == "raw_mem":
            if user_mode:
                base = rng.choice((18, 17, 16, 20, 11))
            else:
                base = rng.choice(R_BASE)
            off = rng.choice((0, 4, 8, 16, 24, 32, -4)) & 0xFFFF
            op = rng.choice((Op.LDR, Op.STR, Op.LDB, Op.STB, Op.LDH, Op.STH, Op.LDW, Op.STW))
            if op in (Op.LDR, Op.LDB, Op.LDH, Op.LDW):
                code.append(encode_i(op, r_work(), base, off))
            else:
                code.append(encode_i(op, base, r_work(), off))
        elif kind == "branch":
            # Forward-only branch (+1..+3) so loops are impossible
            off = rng.randrange(1, 4)
            if rng.random() < 0.25:
                code.append(encode_b(Op.BR, 0, 0, off))
            else:
                code.append(encode_b(Op.BR_COND, r_work(), rng.randrange(6), off))
        elif kind == "call_leaf":
            sub = rng.randrange(4)
            if sub == 0:  # CALL.REG (safe targets per mode)
                tgt = rng.choice((23, 17, 22, 1)) if user_mode else 22
                code.append(encode_i(Op.CALL_REG, tgt, 0, 0))
            elif sub == 1:  # CALL.CLOSURE
                code.append(encode_i(Op.CALL_CLOSURE, rng.choice((13, 16, 17)), 0, 0))
            elif sub == 2:  # CALL.IC (misses into ERET.NEXT handler)
                code.append(encode_i(Op.CALL_IC, r_obj_or_cap(), 0, 0))
            else:  # JR on trapping target in User mode, CALL.REG leaf in Supervisor
                if user_mode:
                    code.append(encode_i(Op.JR, rng.choice((17, 1, 22)), 0, 0))
                else:
                    code.append(encode_i(Op.CALL_REG, 22, 0, 0))
        elif kind == "atomic":
            tgt = rng.choice((16, 17, 18, 20, 21, 1)) if user_mode else rng.choice((16, 17, 20, 21))
            sub = rng.randrange(3)
            if sub == 0:
                code.append(encode_r(Op.CAS_TAGGED, r_work(), tgt, r_work(), r_any()))
            elif sub == 1:
                code.append(encode_r(Op.FAA_FENCE, r_work(), tgt, r_work(), 0))
            else:
                code.append(encode_r(Op.FAA_FENCE, 0, 0, 0, FUNC_FENCE_GC))
        elif kind == "queue":
            if rng.random() < 0.5:
                code.append(encode_s(Op.SEND, R_QUEUE, r_work(), 0))
            else:
                code.append(encode_r(Op.RECV, r_work(), R_QUEUE, 0, R_TMP))  # TRY.RECV
        elif kind == "li_lui":
            sub = rng.randrange(3)
            if sub == 0:
                imm = rng.choice((0, 1, 3, 5, 7, tag_fixnum(15), tag_fixnum(-7), rng.getrandbits(16)))
                code.append(encode_i(Op.LI, r_work(), 0, imm & 0xFFFF))
            elif sub == 1:
                code.append(encode_i(Op.LUI, r_work(), 0, rng.randrange(0, 8)))
            else:
                code.extend(_li32(r_work(), rng.choice((0x0001_0001, 0x0002_0002, 0x0000_0005, 0x1234_5678))))
        elif kind == "sys_info":
            # Deterministic SYS_INFO sub-codes only (no CYCLE or counter 8)
            sub = rng.choice((0, 1, 3, 4, 15))
            code.append(encode_i(Op.SYS_INFO, r_work(), sub, 0))

    # HALT landing pad (4 HALTs so any forward branch +3 lands cleanly on HALT)
    code.extend([encode_x(Op.HALT_NOP, 0)] * 4)

    end_addr = put_insns(0, code)
    assert end_addr <= HANDLER_ADDR, f"program ({end_addr:#x}) collided with handler ({HANDLER_ADDR:#x})"

    return [int.from_bytes(mem[i:i + 8], "little") for i in range(0, len(mem), 8)]


def _ensure_sim() -> Path:
    if SIM_BIN.is_file() and os.access(SIM_BIN, os.X_OK):
        return SIM_BIN
    build_dir = ROOT / "tb" / "build"
    build_dir.mkdir(parents=True, exist_ok=True)
    cmd = [
        "verilator", "--binary", "--timing", "-j", "0",
        "-Wno-UNUSEDSIGNAL", "-Wno-UNDRIVEN", "-Wno-UNUSEDPARAM", "-Wno-UNOPTFLAT",
        "-Wno-WIDTHEXPAND", "-Wno-WIDTHTRUNC", "-Wno-CASEINCOMPLETE",
        "-Wno-BLKANDNBLK", "-Wno-INITIALDLY", "-Wno-SYNCASYNCNET",
        "-Wno-PINCONNECTEMPTY",
        "-GMAX_CYCLES=100000",
        "--top-module", "lm1_tb",
        f"-I{ROOT / 'rtl' / 'core'}", f"-I{ROOT / 'rtl' / 'tech'}",
        str(ROOT / "rtl" / "core" / "lm1_pkg.sv"),
        str(ROOT / "rtl" / "core" / "lm1_decoder.sv"),
        str(ROOT / "rtl" / "core" / "lm1_regfile.sv"),
        str(ROOT / "rtl" / "core" / "lm1_alu.sv"),
        str(ROOT / "rtl" / "core" / "lm1_branch.sv"),
        str(ROOT / "rtl" / "core" / "lm1_lsu.sv"),
        str(ROOT / "rtl" / "core" / "lm1_control.sv"),
        str(ROOT / "rtl" / "core" / "lm1_tmpl_table.sv"),
        str(ROOT / "rtl" / "core" / "lm1_ic_table.sv"),
        str(ROOT / "rtl" / "core" / "lm1_msg_queue.sv"),
        str(ROOT / "rtl" / "core" / "lm1_perf_counters.sv"),
        str(ROOT / "rtl" / "core" / "lm1_icache.sv"),
        str(ROOT / "rtl" / "core" / "lm1_cpu.sv"),
        str(ROOT / "rtl" / "tech" / "lm1_sram_sp.sv"),
        str(ROOT / "tb" / "lm1_tb.sv"),
    ]
    subprocess.run(cmd, cwd=build_dir, check=True)
    return SIM_BIN


def _run_verilator(sim: Path, words: list[int], tmpdir: Path) -> tuple[list[int], int]:
    hex_path = tmpdir / "stream.hex"
    with open(hex_path, "w") as f:
        for w in words:
            f.write(f"{w:016x}\n")
    proc = subprocess.run(
        [str(sim), "+verilator+seed+1", "+verilator+rand+reset+0", f"+HEX={hex_path}"],
        cwd=tmpdir,
        capture_output=True,
        text=True,
        check=True,
    )
    out = proc.stdout + proc.stderr
    if "TIMEOUT" in out:
        raise RuntimeError(f"Verilator TIMEOUT:\n{out}")
    m_inst = re.search(r"^INSTRET = (\d+)$", out, re.MULTILINE)
    assert m_inst is not None, f"INSTRET missing in Verilator output:\n{out}"
    instret = int(m_inst.group(1))
    regs = [0] * 32
    found = 0
    for m in re.finditer(r"^REG r(\d+) = ([0-9a-fA-F]+)$", out, re.MULTILINE):
        idx = int(m.group(1))
        regs[idx] = int(m.group(2), 16)
        found += 1
    assert found == 32, f"Expected 32 registers in Verilator output, found {found}"
    return regs, instret


def _run_cpp(words: list[int]) -> tuple[list[int], int]:
    emu = chiplet.Emulator(mem_size=len(words) * 8, stdout=io.StringIO(), num_threads=4)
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
    emu.run_round_robin(max_instructions=100_000)
    t0 = emu.threads[0]
    assert t0.halted, "C++ model did not halt"
    return list(t0.regs), t0.instret


def main() -> int:
    sim = _ensure_sim()
    n_seeds = 16
    passed = 0
    with tempfile.TemporaryDirectory(prefix="lm1-diff-", dir="/dev/shm") as td:
        tmpdir = Path(td)
        for seed in range(n_seeds):
            words = _build_stream_image(seed)
            rtl_regs, rtl_instret = _run_verilator(sim, words, tmpdir)
            cpp_regs, cpp_instret = _run_cpp(words)
            diffs = []
            if rtl_instret != cpp_instret:
                diffs.append(f"INSTRET rtl={rtl_instret} cpp={cpp_instret}")
            for i in range(32):
                if rtl_regs[i] != cpp_regs[i]:
                    diffs.append(f"r{i} rtl={rtl_regs[i]:#018x} cpp={cpp_regs[i]:#018x}")
            mode = "user" if seed % 2 else "sup "
            if diffs:
                print(f"FAIL seed {seed:02d} ({mode}): " + ", ".join(diffs))
                return 1
            print(f"PASS seed {seed:02d} ({mode}): 32/32 GPRs + INSTRET={rtl_instret} exact match")
            passed += 1
    print(f"\nDifferential Verilator-vs-C++ streams: {passed}/{n_seeds} passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
