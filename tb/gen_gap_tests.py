#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""
Generate tests for identified coverage gaps in the LM-1 RTL testbench.

Tests cover:
  30: DIV/MOD (raw unsigned)
  31: DIV.FIX (signed fixnum division)
  32: TST all tag types (0-7)
  33: LI32 / large immediates
  34: Sub-word memory ops (LDB/STB/LDH/STH/LDW/STW)
  35: SEND/RECV: queue descriptors, TRAP_NO_ROUTE and TRAP_NOT_FIXNUM
  36: CAS.TAGGED (compare-and-swap)
  37: FAA (fetch-and-add)
  38: PUSH.MULTI / POP.MULTI
  39: TST.SHAPE (header-based type test)
  40: JR / TAILCALL.DIR
  41: CALL.CLOSURE
  42: Backward branches and BR.T edge cases
  45: MUL.FIX and DIV.FIX trap when the exact result leaves the fixnum range
  46: An ALU fault saves its own PC, so ERET retries it
  47: ALLOCV and ALLOC.CLOSURE zero every payload word; ALLOCV's length is a fixnum
  48: FAA traps on a word or a delta that is not a fixnum
  49: ERET.NEXT resumes after the faulting instruction; ERET retries it
  50: CALL.REG calls the address in a register, with the frame every call makes
  51: reserved encodings trap TRAP_UNIMPLEMENTED; TRAP 0x70 and 0x7F vector
  52: ALLOC.CONS takes car and cdr registers, read before np moves; r0 gives nil
  53: ALLOCV's lengths run from 0 to 65,534; others trap TRAP_BAD_LENGTH
  54: INSTRET counts retired instructions: a fault retires nothing
  55: the performance counters count the same events on the RTL and the models
  56: CAS.TAGGED of a young reference into an old word marks the word's card
  57: START_THREAD starts threads 1 to 3; THREAD.ID and the trap state are each
      thread's own
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'emu'))
from lm1.asm import Assembler
from lm1.decode import Op, encode_r, encode_i, encode_s, encode_b, encode_x
from lm1.word import (
    tag_fixnum, make_header, make_ref, make_cap_ref, make_char, NIL, T,
    HDR_VECTOR, HDR_CLOSURE, HDR_CAP_DESC, HDR_EXTENDED,
    CAP_R, CAP_W, CAP_BOUNDED,
    PERM_R, PERM_W, PERM_X, PERM_STORE_REF, PERM_SEAL,
)

TB_DIR = os.path.join(os.path.dirname(__file__), 'tests')

# Memory layout constants
NURSERY_BASE   = 0x7000
NURSERY_LIMIT  = 0x7FF0
STACK_TOP      = 0x4000
TRAP_TABLE     = 0x5000
CARD_TABLE     = 0x6000
CARD_SHIFT     = 6
GEN_BOUNDARY_V = 0x7800


# A handler that counts the trap in r20, keeps its cause in r22 and goes on
# after the faulting instruction via ERET.NEXT.  It uses r22 and r23.
SKIP_HANDLER = """\
skip_handler:
    TRAP.CAUSE r22
    LI  r23, 1
    ADD r20, r20, r23
    ERET.NEXT
"""

# The nursery's words before a program allocates, so that a word an
# allocation leaves unzeroed shows.  0xBAD5 is odd, so no fixnum.
NURSERY_FILL = 0xBAD5


def nursery_garbage(words: int) -> str:
    return f"    .org {NURSERY_BASE:#x}\n" + f"    .word {NURSERY_FILL:#x}\n" * words


def emit_test(name: str, source: str, expected: dict[str, int]):
    """Assemble source, write .hex and .expected files."""
    asm = Assembler()
    binary = asm.assemble(source)
    while len(binary) % 8:
        binary += b'\x00'
    words = []
    for i in range(0, len(binary), 8):
        chunk = binary[i:i+8].ljust(8, b'\x00')
        words.append(int.from_bytes(chunk, 'little'))
    while len(words) < (1 << 16):
        words.append(0)

    hex_path = os.path.join(TB_DIR, f'{name}.hex')
    exp_path = os.path.join(TB_DIR, f'{name}.expected')

    with open(hex_path, 'w') as f:
        for w in words:
            f.write(f'{w:016x}\n')
    with open(exp_path, 'w') as f:
        for reg, val in sorted(expected.items()):
            f.write(f'{reg}=0x{val:x}\n')
    print(f"  {name}: generated")


# ===========================================================================
# Test 30: DIV / MOD — raw unsigned division
# ===========================================================================
def gen_test_30():
    source = """\
    ; Test 30: Raw DIV and MOD
    ;
    ; r1 = 100 / 10 = 10
    ; r2 = 100 % 10 = 0
    ; r3 = 17 / 5 = 3
    ; r4 = 17 % 5 = 2
    ; r5 = 0 / 7 = 0
    ; r6 = 7 / 1 = 7
    ; r7 = 255 / 255 = 1
    ; r8 = 255 % 255 = 0

    LI r10, 100
    LI r11, 10
    LI r12, 17
    LI r13, 5
    LI r14, 0
    LI r15, 7
    LI r16, 1
    LI r17, 255

    DIV r1, r10, r11    ; 100/10 = 10
    MOD r2, r10, r11    ; 100%10 = 0
    DIV r3, r12, r13    ; 17/5 = 3
    MOD r4, r12, r13    ; 17%5 = 2
    DIV r5, r14, r15    ; 0/7 = 0
    DIV r6, r15, r16    ; 7/1 = 7
    DIV r7, r17, r17    ; 255/255 = 1
    MOD r8, r17, r17    ; 255%255 = 0

    HALT
"""
    emit_test('30_div_mod_raw', source, {
        'r1': 10,
        'r2': 0,
        'r3': 3,
        'r4': 2,
        'r5': 0,
        'r6': 7,
        'r7': 1,
        'r8': 0,
    })


# ===========================================================================
# Test 31: DIV.FIX — signed tagged fixnum division
# ===========================================================================
def gen_test_31():
    # tag_fixnum(x) = (x << 1) & WORD_MASK, which produces unsigned values.
    # For negative fixnums, use raw signed value so LI sign-extends correctly.
    def stf(x):
        """Signed tagged fixnum: x*2 as a signed Python int."""
        return x * 2

    source = f"""\
    ; Test 31: Tagged fixnum division (DIV.FIX)
    ;
    ;  12 /  3 =  4       (positive / positive)
    ; -12 /  3 = -4       (negative / positive)
    ;  12 / -3 = -4       (positive / negative)
    ; -12 / -3 =  4       (negative / negative)
    ;  7  /  2 =  3       (truncate toward zero)
    ; -7  /  2 = -3       (truncate toward zero)

    ; Small tagged values fit in signed 16-bit immediate and LI sign-extends.
    ; tag_fixnum(-12)= -24,  tag_fixnum(-3)= -6,  tag_fixnum(-7)= -14
    LI r10, {stf(12)}        ; tagged 12
    LI r11, {stf(3)}         ; tagged 3
    LI r12, {stf(-12)}       ; tagged -12 (sign-extended by LI)
    LI r13, {stf(-3)}        ; tagged -3
    LI r14, {stf(7)}         ; tagged 7
    LI r15, {stf(2)}         ; tagged 2
    LI r16, {stf(-7)}        ; tagged -7

    DIV.FIX r1, r10, r11  ; 12/3 = 4
    DIV.FIX r2, r12, r11  ; -12/3 = -4
    DIV.FIX r3, r10, r13  ; 12/-3 = -4
    DIV.FIX r4, r12, r13  ; -12/-3 = 4
    DIV.FIX r5, r14, r15  ; 7/2 = 3 (truncate)
    DIV.FIX r6, r16, r15  ; -7/2 = -3 (truncate)

    HALT
"""
    emit_test('31_div_fix_signed', source, {
        'r1': tag_fixnum(4),
        'r2': tag_fixnum(-4),  # unsigned 64-bit
        'r3': tag_fixnum(-4),
        'r4': tag_fixnum(4),
        'r5': tag_fixnum(3),
        'r6': tag_fixnum(-3),
    })


# ===========================================================================
# Test 32: TST all tag types
# ===========================================================================
def gen_test_32():
    # Construct values of each type
    char_A = make_char(65)  # 'A' = (65 << 8) | 0x35 = 0x4135
    # A short-float: low byte = 0x3D
    sfloat_val = 0x12_3D  # arbitrary value with low byte 0x3D
    # A header word
    hdr_val = make_header(0, 3, 42)  # subtype 0, size 3, shape 42
    # A ref
    ref_val = make_ref(0x1000)  # general ref to addr 0x1000
    # A cons ref
    cons_val = make_ref(0x2000, cons=True)

    source = f"""\
    ; Test 32: TST with all tag type constants (0-7)
    ;
    ; Test each tag type returns T for the right value and NIL for wrong

    ; --- Build test values ---
    LI r10, 42           ; tagged fixnum (42<<1 = 84 = 0x54)
    LI r11, 0            ; also fixnum (0)
    ; r12 = a general ref (low bits = 001)
    LI r12, {ref_val & 0xFFFF}
    LUI r18, {(ref_val >> 16) & 0xFFFF}
    OR  r12, r12, r18
    ; r13 = a cons ref (low bits = 011)
    LI r13, {cons_val & 0xFFFF}
    LUI r18, {(cons_val >> 16) & 0xFFFF}
    OR  r13, r13, r18
    ; r14 = NIL (0x05, low bits = 101)
    LI r14, 0x05
    ; r15 = a char (low byte = 0x35)
    LI r15, {char_A & 0xFFFF}
    ; r16 = a short-float (low byte = 0x3D)
    LI r16, {sfloat_val & 0xFFFF}
    ; r17 = a header (low bits = 111)
    LI r17, {hdr_val & 0xFFFF}
    LUI r18, {(hdr_val >> 16) & 0xFFFF}
    OR  r17, r17, r18

    ; --- TST.FIX ---
    TST.FIX r1, r10       ; fixnum 84 -> T (0x0D)

    ; --- TST.REF ---
    TST.REF r2, r12       ; ref -> T

    ; --- TST.CONS ---
    TST.CONS r3, r13      ; cons-ref -> T

    ; --- TST.SPECIAL ---
    TST.SPECIAL r4, r14   ; NIL (0x05) has bits 101 -> T (special tag)

    ; --- TST.NIL ---
    TST.NIL r5, r14       ; NIL -> T
    TST.NIL r6, r10       ; fixnum -> NIL (not NIL)

    ; --- TST.CHAR ---
    TST.CHAR r7, r15      ; char -> T

    ; --- TST.HDR ---
    TST.HDR r8, r17       ; header -> T

    ; --- Cross-checks: wrong types ---
    TST.FIX r9, r12       ; ref is NOT fixnum -> NIL
    ; r19 = TST.REF on fixnum -> should be NIL
    TST.REF r19, r10      ; fixnum is NOT ref -> NIL
    ; r20 = TST.CONS on ref -> should be NIL (001 != 011)
    TST.CONS r20, r12     ; ref is NOT cons -> NIL

    HALT
"""
    emit_test('32_tst_all_tags', source, {
        'r1': T,     # TST.FIX on fixnum -> T
        'r2': T,     # TST.REF on ref -> T
        'r3': T,     # TST.CONS on cons -> T
        'r4': T,     # TST.SPECIAL on NIL -> T
        'r5': T,     # TST.NIL on NIL -> T
        'r6': NIL,   # TST.NIL on fixnum -> NIL
        'r7': T,     # TST.CHAR on char -> T
        'r8': T,     # TST.HDR on header -> T
        'r9': NIL,   # TST.FIX on ref -> NIL
        'r19': NIL,  # TST.REF on fixnum -> NIL
        'r20': NIL,  # TST.CONS on ref -> NIL
    })


# ===========================================================================
# Test 33: LI32 — large immediates
# ===========================================================================
def gen_test_33():
    source = """\
    ; Test 33: LI32 (large immediates, auto-expanded from LI)
    ;
    ; LI auto-expands to LI32 for values outside [-32768, 32767]
    ; LI32 zero-extends from 32 bits

    LI r1, 0x12345       ; > 32767 -> LI32
    LI r2, 100000        ; 0x186A0 -> LI32
    LI r3, 0xDEAD        ; 0xDEAD = 57005 -> LI32
    LI r4, -1000         ; fits in 16-bit signed -> regular LI (sign-extend)
    LI r5, 32767         ; max 16-bit signed -> regular LI
    LI r6, 32768         ; just over -> LI32 (zero-extend from 32)
    LI r7, 0xFFFFFFFF    ; max 32-bit -> LI32
    LI r8, 0             ; zero -> regular LI

    HALT
"""
    emit_test('33_li32', source, {
        'r1': 0x12345,
        'r2': 100000,
        'r3': 0xDEAD,
        'r4': 0xFFFF_FFFF_FFFF_FC18,  # -1000 sign-extended to 64 bits
        'r5': 32767,
        'r6': 32768,      # zero-extended from 32 bits
        'r7': 0xFFFFFFFF,  # zero-extended from 32 bits (NOT sign-extended)
        'r8': 0,
    })


# ===========================================================================
# Test 34: Sub-word memory ops
# ===========================================================================
def gen_test_34():
    source = f"""\
    ; Test 34: Sub-word memory operations (LDB/STB, LDH/STH, LDW/STW)

    ; Use memory at 0x2000 for scratch
    LI r10, 0x2000

    ; --- STR a known 64-bit pattern, then read back sub-words ---
    ; Store 0x0807060504030201 at address 0x2000
    LI r11, 0x0201
    LUI r12, 0x0403
    OR  r11, r11, r12
    LUI r12, 0x0605
    ; Need upper 32 bits: 0x08070605 — but we can only LI32 up to 32 bits
    ; Just use the lower 32 bits for now: 0x04030201
    STR r10, r11, 0      ; store 0x04030201 at 0x2000

    ; --- Byte loads (LDB) ---
    LDB r1, r10, 0       ; byte at offset 0 -> 0x01
    LDB r2, r10, 1       ; byte at offset 1 -> 0x02
    LDB r3, r10, 2       ; byte at offset 2 -> 0x03
    LDB r4, r10, 3       ; byte at offset 3 -> 0x04

    ; --- Halfword loads (LDH) ---
    LDH r5, r10, 0       ; halfword at offset 0 -> 0x0201
    LDH r6, r10, 2       ; halfword at offset 2 -> 0x0403

    ; --- Word loads (LDW) ---
    LDW r7, r10, 0       ; word at offset 0 -> 0x04030201

    ; --- STB: store a single byte, verify others unchanged ---
    LI r13, 0xFF
    STB r10, r13, 1      ; store 0xFF at byte offset 1
    LDB r8, r10, 0       ; byte 0 should still be 0x01
    LDB r9, r10, 1       ; byte 1 should now be 0xFF

    ; --- STH: store halfword ---
    LI r14, 0x2000
    LI r15, 8            ; offset 8 -> address 0x2008
    ADD r14, r14, r15
    LI r15, 0xBEEF
    STH r14, r15, 0      ; store 0xBEEF at 0x2008 offset 0
    LDH r19, r14, 0      ; read back -> 0xBEEF

    ; --- STW: store 32-bit word ---
    LI r14, 0x2000
    LI r15, 16
    ADD r14, r14, r15    ; addr 0x2010
    LI r15, 0x1234
    LUI r16, 0x5678
    OR  r15, r15, r16   ; 0x56781234
    STW r14, r15, 0
    LDW r20, r14, 0     ; read back -> 0x56781234

    HALT
"""
    emit_test('34_subword_mem', source, {
        'r1': 0x01,
        'r2': 0x02,
        'r3': 0x03,
        'r4': 0x04,
        'r5': 0x0201,
        'r6': 0x0403,
        'r7': 0x04030201,
        'r8': 0x01,         # unchanged after STB at offset 1
        'r9': 0xFF,         # overwritten by STB
        'r19': 0xBEEF,      # STH round-trip
        'r20': 0x56781234,  # STW round-trip
    })


# ===========================================================================
# Test 35: SEND / RECV — queue descriptors
# ===========================================================================
def gen_test_35():
    source = f"""\
    ; Test 35: SEND, RECV and TRY.RECV name their queue by a descriptor in a
    ; register (spec/02-isa.md section 8), a fixnum whose value is
    ; tile * 4 + queue.  The bench's core is tile 0 alone: descriptors 0 to
    ; 3 name its own four queues.  One naming another tile names a tile no
    ; route reaches, as does a negative value, and each of the three
    ; instructions traps TRAP_NO_ROUTE on it; a descriptor that is not a
    ; fixnum traps TRAP_NOT_FIXNUM.  Neither writes a register.

    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, skip_handler
    LI  r15, {TRAP_TABLE + 0x32 * 8}   ; slot 0x32 = TRAP_NO_ROUTE
    STR r15, r14, 0
    LI  r15, {TRAP_TABLE + 0x01 * 8}   ; slot 0x01 = TRAP_NOT_FIXNUM
    STR r15, r14, 0
    LI  r20, 0

    LI  r15, {tag_fixnum(0 * 4 + 0)}   ; tile 0, queue 0
    LI  r16, {tag_fixnum(0 * 4 + 2)}   ; tile 0, queue 2
    LI  r17, {tag_fixnum(1 * 4 + 0)}   ; tile 1, queue 0

    ; --- TRY.RECV on an empty queue -> nil, nil ---
    TRY.RECV r1, r2, r15

    ; --- SEND and RECV on queue 0 ---
    LI  r10, 42
    SEND r15, r10
    RECV r3, r15          ; 42

    ; --- FIFO order: A then B comes back A then B ---
    LI  r11, 100
    LI  r12, 200
    SEND r15, r11
    SEND r15, r12
    RECV r4, r15          ; 100
    RECV r5, r15          ; 200

    ; --- TRY.RECV on a queue holding a word -> the word, t ---
    LI  r13, 999
    SEND r15, r13
    TRY.RECV r6, r7, r15
    TRY.RECV r8, r9, r15  ; empty again -> nil, nil

    ; --- the queues are apart: queue 2 keeps its word, queue 0 stays empty ---
    LI  r14, 77
    SEND r16, r14
    TRY.RECV r18, r19, r15
    RECV r21, r16         ; 77

    ; --- another tile, and no tile: each traps TRAP_NO_ROUTE ---
    LI  r14, -4           ; fixnum -2: tile -1, queue 2
    LI  r11, 5
    LI  r10, 0x77
    LI  r16, 0x77
    SEND r17, r11         ; tile 1
    SEND r14, r11         ; tile -1
    TRY.RECV r10, r16, r17
    RECV r10, r14
    MOV r12, r20
    MOV r13, r22

    ; --- a descriptor that is not a fixnum traps TRAP_NOT_FIXNUM ---
    LI  r15, 3
    SEND r15, r11
    TRY.RECV r10, r16, r15
    RECV r10, r15
    MOV r14, r20
    MOV r17, r22
    HALT

{SKIP_HANDLER}"""
    emit_test('35_send_recv', source, {
        'r1': NIL,   # TRY.RECV empty -> value = NIL
        'r2': NIL,   # TRY.RECV empty -> status = NIL
        'r3': 42,    # RECV got 42
        'r4': 100,   # FIFO order: first in
        'r5': 200,   # FIFO order: second in
        'r6': 999,   # TRY.RECV success -> value
        'r7': T,     # TRY.RECV success -> status = T
        'r8': NIL,   # TRY.RECV empty again
        'r9': NIL,
        'r18': NIL,  # queue 0 empty while queue 2 holds 77
        'r19': NIL,
        'r21': 77,   # queue 2's word
        'r10': 0x77, # no trapping TRY.RECV or RECV wrote a register
        'r16': 0x77,
        'r12': 4,    # SEND, SEND, TRY.RECV and RECV trapped on tiles 1 and -1
        'r13': 0x32, # TRAP_NO_ROUTE
        'r14': 7,    # and SEND, TRY.RECV and RECV on a descriptor of 3
        'r17': 0x01, # TRAP_NOT_FIXNUM
    })


# ===========================================================================
# Test 36: CAS.TAGGED — compare-and-swap
# ===========================================================================
def gen_test_36():
    source = f"""\
    ; Test 36: CAS.TAGGED (compare-and-swap)
    ;
    ; CAS.TAGGED rd, rs_addr, rs_expected, rs_new
    ;   Reads mem[addr], compares to expected.
    ;   If match -> store new, rd = T.
    ;   If mismatch -> no store, rd = NIL.

    ; Set up memory at 0x2000 with initial value 0xAAAA
    LI r10, 0x2000
    LI r11, 0x0AAA
    STR r10, r11, 0

    ; --- CAS match: expected=0xAAAA, new=0xBBBB ---
    LI r12, 0x0AAA       ; expected
    LI r13, 0x0BBB       ; new value
    CAS.TAGGED r1, r10, r12, r13
    ; r1 should be T (match -> swap succeeded)

    ; Verify memory was actually updated
    LDR r2, r10, 0        ; should be 0x0BBB

    ; --- CAS mismatch: expected=0xAAAA (stale), actual is now 0xBBBB ---
    LI r14, 0x0AAA       ; expected (wrong now)
    LI r15, 0x0CCC       ; new value (should NOT be written)
    CAS.TAGGED r3, r10, r14, r15
    ; r3 should be NIL (mismatch -> no swap)

    ; Verify memory was NOT changed
    LDR r4, r10, 0        ; should still be 0x0BBB

    ; --- CAS match again with the correct current value ---
    LI r16, 0x0BBB       ; expected (correct)
    LI r17, 0x0DDD       ; new value
    CAS.TAGGED r5, r10, r16, r17
    ; r5 should be T
    LDR r6, r10, 0        ; should be 0x0DDD

    HALT
"""
    emit_test('36_cas_tagged', source, {
        'r1': T,       # first CAS matched
        'r2': 0x0BBB,  # memory updated
        'r3': NIL,     # second CAS mismatched
        'r4': 0x0BBB,  # memory unchanged
        'r5': T,       # third CAS matched
        'r6': 0x0DDD,  # memory updated again
    })


# ===========================================================================
# Test 37: FAA — fetch-and-add
# ===========================================================================
def gen_test_37():
    source = f"""\
    ; Test 37: FAA (fetch-and-add)
    ;
    ; FAA rd, rs_addr, rs_delta
    ;   old = mem[addr]
    ;   mem[addr] = old + delta
    ;   rd = old
    ;
    ; The word in memory and the delta are fixnums, which FAA requires
    ; (spec/02-isa.md section 8.5): fixnum n is the raw word 2n.

    ; Set up memory at 0x2000 with fixnum 10
    LI r10, 0x2000
    LI r11, {tag_fixnum(10)}
    STR r10, r11, 0

    ; FAA: delta=5 -> old=10, new=15
    LI r12, {tag_fixnum(5)}
    FAA r1, r10, r12      ; r1 = 10 (old value)
    LDR r2, r10, 0        ; should be 15

    ; FAA again: delta=3 -> old=15, new=18
    LI r13, {tag_fixnum(3)}
    FAA r3, r10, r13      ; r3 = 15 (old value)
    LDR r4, r10, 0        ; should be 18

    ; FAA with delta=0 -> should return old, no change
    LI r14, {tag_fixnum(0)}
    FAA r5, r10, r14      ; r5 = 18 (old value)
    LDR r6, r10, 0        ; should still be 18

    HALT
"""
    emit_test('37_faa', source, {
        'r1': tag_fixnum(10),   # old value returned
        'r2': tag_fixnum(15),   # memory updated: 10+5
        'r3': tag_fixnum(15),   # old value after first FAA
        'r4': tag_fixnum(18),   # memory: 15+3
        'r5': tag_fixnum(18),   # old value, delta=0
        'r6': tag_fixnum(18),   # memory unchanged
    })


# ===========================================================================
# Test 38: PUSH.MULTI / POP.MULTI
# ===========================================================================
def gen_test_38():
    source = f"""\
    ; Test 38: PUSH.MULTI / POP.MULTI
    ;
    ; Push registers r1,r2,r3 (bank 0, mask = 0b1110 = 0x0E)
    ; Clobber them, then pop back.
    ;
    ; Also test: empty mask (no-op), single register

    ; Init stack
    LI sp, {STACK_TOP}

    ; Set up values
    LI r1, 11
    LI r2, 22
    LI r3, 33

    ; Push r1,r2,r3 (bank 0, mask bits 1,2,3 = 0x000E)
    PUSH.MULTI 0, 0x000E

    ; Clobber
    LI r1, 0
    LI r2, 0
    LI r3, 0

    ; Pop r1,r2,r3 back
    POP.MULTI 0, 0x000E

    ; r1,r2,r3 should be restored
    ; Save to r4,r5,r6 so we can test additional cases
    MOV r4, r1
    MOV r5, r2
    MOV r6, r3

    ; --- Empty mask (no-op) ---
    LI r7, 77
    PUSH.MULTI 0, 0x0000  ; no registers -> no stack change
    POP.MULTI 0, 0x0000   ; no registers -> no stack change
    ; r7 should still be 77

    ; --- Single register (bit 8 -> r8) ---
    LI r8, 88
    PUSH.MULTI 0, 0x0100  ; push r8 only
    LI r8, 0              ; clobber
    POP.MULTI 0, 0x0100   ; pop r8 back
    ; r8 should be 88

    HALT
"""
    emit_test('38_push_pop_multi', source, {
        'r4': 11,   # r1 restored to 11
        'r5': 22,   # r2 restored to 22
        'r6': 33,   # r3 restored to 33
        'r7': 77,   # untouched by empty mask
        'r8': 88,   # single-register push/pop
    })


# ===========================================================================
# Test 39: TST.SHAPE — header-based type testing
# ===========================================================================
def gen_test_39():
    source = f"""\
    ; Test 39: TST.SHAPE (header-based type test)
    ;
    ; SET_TEMPLATE (TRAP 0x91) takes r1=index, r2=full header word.
    ; Allocate objects via templates with known shape IDs, then TST.SHAPE.

    LI sp, {STACK_TOP}
    LI np, {NURSERY_BASE}
    LI nl, {NURSERY_LIMIT}

    ; Configure template 0: shape_id=42 (full header in r2)
    LI r1, 0
    LI32 r2, {make_header(0, 0, 42)}
    TRAP 0x91

    ; Configure template 1: shape_id=99
    LI r1, 1
    LI32 r2, {make_header(0, 0, 99)}
    TRAP 0x91

    ; Allocate object with template 0 (shape 42)
    ALLOC r10, 3, 0

    ; Allocate object with template 1 (shape 99)
    ALLOC r11, 3, 1

    ; TST.SHAPE r10 against shape 42 -> T
    TST.SHAPE r1, r10, 42

    ; TST.SHAPE r10 against shape 99 -> NIL
    TST.SHAPE r2, r10, 99

    ; TST.SHAPE r11 against shape 99 -> T
    TST.SHAPE r3, r11, 99

    ; TST.SHAPE on fixnum -> NIL (fast path)
    LI r12, 84
    TST.SHAPE r4, r12, 42

    ; TST.SHAPE on NIL -> NIL (fast path)
    LI r13, 0x05
    TST.SHAPE r5, r13, 42

    HALT
"""
    emit_test('39_tst_shape', source, {
        'r1': T,     # TST.SHAPE on shape-42 object, query 42 -> T
        'r2': NIL,   # TST.SHAPE on shape-42 object, query 99 -> NIL
        'r3': T,     # TST.SHAPE on shape-99 object, query 99 -> T
        'r4': NIL,   # fixnum -> NIL (fast path)
        'r5': NIL,   # NIL -> NIL (fast path)
    })


# ===========================================================================
# Test 40: JR / TAILCALL.DIR
# ===========================================================================
def gen_test_40():
    source = f"""\
    ; Test 40: JR (jump register) and TAILCALL.DIR
    ;
    ; JR: load target address, jump to it.
    ; TAILCALL.DIR: direct tail call (no frame push, just PC-relative jump)

    LI sp, {STACK_TOP}

    ; --- JR: jump to target1 ---
    LI r10, target1
    JR r10
    LI r1, 0xFF          ; should be skipped
    BR done               ; should be skipped

target1:
    LI r1, 11            ; should execute

    ; --- TAILCALL.DIR: tail-call to target2 ---
    ; Save SP to verify no frame push
    MOV r8, sp
    TAILCALL.DIRECT target2
    LI r2, 0xFF          ; should be skipped

target2:
    LI r2, 22            ; should execute
    MOV r9, sp
    SUB r3, r8, r9       ; r3 = 0 if SP unchanged (no frame pushed)

done:
    HALT
"""
    emit_test('40_jr_tailcall', source, {
        'r1': 11,    # reached via JR
        'r2': 22,    # reached via TAILCALL.DIR
        'r3': 0,     # SP unchanged (no frame push)
    })


# ===========================================================================
# Test 41: CALL.CLOSURE
# ===========================================================================
def gen_test_41():
    source = f"""\
    ; Test 41: CALL.CLOSURE
    ;
    ; Allocate a closure object, install code entry and env slots,
    ; then call it. The closure body accesses its env via LD.FLD.

    LI sp, {STACK_TOP}
    LI fp, {STACK_TOP}
    LI np, {NURSERY_BASE}
    LI nl, {NURSERY_LIMIT}

    ; Initialize closure template (entry 1):
    ; HDR_CLOSURE = subtype 4, size patched by allocator
    LI r1, 1
    LI r2, {make_header(4, 0, 0)}
    TRAP 0x91

    ; Allocate closure with 2 env slots
    LI r10, closure_body
    ALLOC.CLOSURE r11, r10, 2    ; r11 = closure ref, 2 env slots

    ; Store environment values
    LI r12, 100
    ST.FLD r11, r12, 1          ; env slot 0 (field 1, after code entry) = 100
    LI r13, 200
    ST.FLD r11, r13, 2          ; env slot 1 (field 2) = 200

    ; Call the closure
    CALL.CLOSURE r11
    ; After return, r1 should be 300 (100 + 200)
    BR done

closure_body:
    ; r11 still holds the closure ref (preserved across CALL.CLOSURE)
    LD.FLD r20, r11, 1          ; env slot 0 -> 100
    LD.FLD r21, r11, 2          ; env slot 1 -> 200
    ADD r1, r20, r21            ; r1 = 300
    RET

done:
    HALT
"""
    emit_test('41_call_closure', source, {
        'r1': 300,  # 100 + 200 from env slots
    })


# ===========================================================================
# Test 42: Backward branches and BR.T edge cases
# ===========================================================================
def gen_test_42():
    source = f"""\
    ; Test 42: Backward branches and BR.T edge cases
    ;
    ; Count-up loop using backward branch.
    ; BR.T edge cases: val=1 (truthy), val=NIL (not), val=0 (not).

    ; --- Backward branch: count-up loop ---
    ; Avoid counting DOWN because raw 5 == NIL (0x05) would
    ; cause BR.T to exit early. Instead, count UP and compare
    ; against limit: (counter - limit) is 0 when done → falsy.
    LI r1, 0              ; iteration count
    LI r2, 10             ; limit
bloop:
    LI r10, 1
    ADD r1, r1, r10       ; r1++
    SUB r10, r1, r2       ; r10 = r1 - 10  (negative = large u64 → truthy)
    BR.T r10, bloop       ; loop while r1 != 10
    ; r1 = 10 (executed 10 times)

    ; --- BR.T edge cases ---
    ; val = 1: truthy (non-zero, non-NIL)
    LI r10, 1
    BR.T r10, brt_1_taken
    LI r3, 0              ; skipped
    BR brt_1_done
brt_1_taken:
    LI r3, 1              ; taken
brt_1_done:

    ; val = NIL: not truthy
    LI r10, 5             ; NIL = 0x05
    BR.T r10, brt_nil_taken
    LI r4, 0              ; NOT taken (NIL is falsy)
    BR brt_nil_done
brt_nil_taken:
    LI r4, 1              ; should NOT reach here
brt_nil_done:

    ; val = 0: not truthy
    LI r10, 0
    BR.T r10, brt_0_taken
    LI r5, 0              ; NOT taken (zero is falsy)
    BR brt_0_done
brt_0_taken:
    LI r5, 1              ; should NOT reach here
brt_0_done:

    HALT
"""
    emit_test('42_backward_br', source, {
        'r1': 10,   # loop ran 10 times
        'r3': 1,    # BR.T on val=1: taken (truthy)
        'r4': 0,    # BR.T on val=NIL: not taken
        'r5': 0,    # BR.T on val=0: not taken
    })


# ===========================================================================
# Test 45: MUL.FIX and DIV.FIX overflow
# ===========================================================================
def gen_test_45():
    source = f"""\
    ; Test 45: MUL.FIX and DIV.FIX trap TRAP_FIXNUM_OVERFLOW when the exact
    ; result leaves the fixnum range, -2**62 to 2**62 - 1 (spec/02-isa.md
    ; section 3.2).  Fixnum n is the raw word 2n.
    ;
    ; The handler counts the trap in r20, keeps the trap PC in r21 and the
    ; cause in r22, and resumes after the faulting instruction, whose
    ; destination keeps the 0x77 put there first.

    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, ovf_handler
    LI  r15, {TRAP_TABLE + 0x02 * 8}   ; slot 0x02 = TRAP_FIXNUM_OVERFLOW
    STR r15, r14, 0
    LI  r20, 0
    LI  r9, 1

    ; --- 2**40 * 2**40 = 2**80: the low 64 bits are 0, the product overflows ---
    LI  r10, 41
    SHL r10, r9, r10      ; fixnum 2**40
    LI  r1, 0x77
mul_big:
    MUL.FIX r1, r10, r10  ; traps
    LI  r11, mul_big
    SUB r2, r21, r11      ; 0: the trap saved the MUL.FIX's own PC

    ; --- 2**61 * 2 = 2**62, one past the largest fixnum ---
    LI  r10, 62
    SHL r10, r9, r10      ; fixnum 2**61
    LI  r11, 4            ; fixnum 2
    LI  r3, 0x77
    MUL.FIX r3, r10, r11  ; traps

    ; --- -2**61 * 2 = -2**62, the most negative fixnum, fits ---
    LI  r12, 0
    SUB r10, r12, r10     ; fixnum -2**61
    MUL.FIX r4, r10, r11  ; fixnum -2**62

    ; --- -3 * 5 = -15 ---
    LI  r10, -6
    LI  r11, 10
    MUL.FIX r5, r10, r11

    ; --- the most negative fixnum over -1 = 2**62: overflows ---
    LI  r10, 63
    SHL r10, r9, r10      ; fixnum -2**62
    LI  r11, -2           ; fixnum -1
    LI  r6, 0x77
div_min:
    DIV.FIX r6, r10, r11  ; traps
    LI  r12, div_min
    SUB r7, r21, r12      ; 0: the trap saved the DIV.FIX's own PC

    ; --- the most negative fixnum over 1 and over -2 fit ---
    LI  r11, 2            ; fixnum 1
    DIV.FIX r8, r10, r11  ; fixnum -2**62
    LI  r11, -4           ; fixnum -2
    DIV.FIX r13, r10, r11 ; fixnum 2**61
    MOV r16, r22          ; the last trap's cause
    HALT

ovf_handler:
    TRAP.PC r21
    TRAP.CAUSE r22
    LI  r23, 1
    ADD r20, r20, r23
    ERET.NEXT
"""
    emit_test('45_fix_overflow', source, {
        'r1': 0x77,                   # 2**40 * 2**40 trapped, r1 unwritten
        'r2': 0,                      # at the MUL.FIX's own PC
        'r3': 0x77,                   # 2**61 * 2 trapped
        'r4': tag_fixnum(-(1 << 62)),  # -2**61 * 2 fits
        'r5': tag_fixnum(-15),
        'r6': 0x77,                   # -2**62 / -1 trapped
        'r7': 0,                      # at the DIV.FIX's own PC
        'r8': tag_fixnum(-(1 << 62)),  # -2**62 / 1
        'r13': tag_fixnum(1 << 61),   # -2**62 / -2
        'r16': 0x02,                  # TRAP_FIXNUM_OVERFLOW
        'r20': 3,                     # three overflows trapped
    })


# ===========================================================================
# Test 46: ALU faults save their own PC
# ===========================================================================
def gen_test_46():
    source = f"""\
    ; Test 46: a fault saves the faulting instruction's PC, so ERET runs it
    ; again (spec/03-core.md section 6.3), the ALU's faults among them.  The
    ; handler for TRAP_NOT_FIXNUM makes r10 fixnum 3 and returns with ERET,
    ; so each faulting instruction runs again and succeeds.  A DIV.FIX that
    ; faults leaves the divider idle, so the retried DIV.FIX and the raw DIV
    ; after it each get their own quotients.

    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, fix_handler
    LI  r15, {TRAP_TABLE + 0x01 * 8}   ; slot 0x01 = TRAP_NOT_FIXNUM
    STR r15, r14, 0
    LI  r20, 0

    ; --- ADD.FIX on an odd word ---
    LI  r10, 7            ; not a fixnum
    LI  r11, 10           ; fixnum 5
add_site:
    ADD.FIX r1, r10, r11  ; traps, then fixnum 3 + 5
    LI  r12, add_site
    SUB r2, r21, r12      ; 0: the trap saved the ADD.FIX's own PC

    ; --- DIV.FIX on an odd word, then a raw DIV ---
    LI  r10, 0x7FFF       ; not a fixnum
    LI  r11, 6            ; fixnum 3
    DIV.FIX r3, r10, r11  ; traps, then fixnum 3 / 3
    LI  r12, 100
    LI  r13, 7
    DIV r4, r12, r13      ; 100 / 7
    MOV r5, r20
    HALT

fix_handler:
    TRAP.PC r21
    LI  r23, 1
    ADD r20, r20, r23
    LI  r10, 6            ; fixnum 3
    ERET
"""
    emit_test('46_fault_retry', source, {
        'r1': tag_fixnum(8),   # the retried ADD.FIX
        'r2': 0,               # its trap PC
        'r3': tag_fixnum(1),   # the retried DIV.FIX
        'r4': 14,              # the raw DIV's own quotient
        'r5': 2,               # two traps
    })


# ===========================================================================
# Test 47: ALLOCV and ALLOC.CLOSURE zero their payload
# ===========================================================================
def gen_test_47():
    source = f"""\
    ; Test 47: ALLOCV zeroes every word of its vector and traps
    ; TRAP_NOT_FIXNUM on a length that is not a fixnum (spec/02-isa.md
    ; section 4.3), and ALLOC.CLOSURE zeroes all 31 environment slots of a
    ; closure.  The nursery starts full of {NURSERY_FILL:#x} words.

    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, skip_handler
    LI  r15, {TRAP_TABLE + 0x01 * 8}   ; slot 0x01 = TRAP_NOT_FIXNUM
    STR r15, r14, 0
    LI  r20, 0

    ; Template 2 makes vectors, template 1 closures
    LI  r1, 2
    LI32 r2, {make_header(2, 0, 2)}
    TRAP 0x91
    LI  r1, 1
    LI32 r2, {make_header(4, 0, 1)}
    TRAP 0x91

    ; --- a vector of 40 elements: header, length, 40 elements ---
    LI  r11, {tag_fixnum(40)}
    ALLOCV r10, r11, 2
    LI  r12, -8
    AND r13, r10, r12     ; its address
    LDR r4, r13, 0        ; the header
    LDR r5, r13, 8        ; the length
    LI  r12, {tag_fixnum(40)}   ; elements left
    LI  r15, 16
    ADD r13, r13, r15     ; element 0
    LI  r3, 0
vloop:
    LDR r16, r13, 0
    OR  r3, r3, r16       ; every element ORed into r3
    LI  r15, 8
    ADD r13, r13, r15
    ADD.FIX.IMM r12, r12, -2   ; fixnum -1
    BR.FIX.GT r12, vloop

    ; --- a closure of 31 environment slots: header, code, 31 slots ---
    LI  r21, 0x1234       ; its code entry
    ALLOC.CLOSURE r17, r21, 31
    LI  r12, -8
    AND r13, r17, r12
    LDR r7, r13, 0        ; the header
    LDR r8, r13, 8        ; the code entry
    LI  r12, {tag_fixnum(31)}   ; slots left
    LI  r15, 16
    ADD r13, r13, r15     ; slot 0
    LI  r6, 0
cloop:
    LDR r16, r13, 0
    OR  r6, r6, r16       ; every slot ORed into r6
    LI  r15, 8
    ADD r13, r13, r15
    ADD.FIX.IMM r12, r12, -2   ; fixnum -1
    BR.FIX.GT r12, cloop

    ; --- a length that is not a fixnum: traps and allocates nothing ---
    MOV r18, np
    LI  r11, 7
    ALLOCV r19, r11, 2
    SUB r9, np, r18       ; 0: np unchanged
    MOV r1, r20
    MOV r2, r22
    HALT

{SKIP_HANDLER}
{nursery_garbage(96)}"""
    emit_test('47_alloc_zero', source, {
        'r1': 1,                          # one trap
        'r2': 0x01,                       # TRAP_NOT_FIXNUM
        'r3': 0,                          # all 40 elements zero
        'r4': make_header(2, 41, 2),      # size: the length and 40 elements
        'r5': tag_fixnum(40),
        'r6': 0,                          # all 31 slots zero
        'r7': make_header(4, 32, 1),      # size: the code and 31 slots
        'r8': 0x1234,
        'r9': 0,                          # the trapped ALLOCV took no words
    })


# ===========================================================================
# Test 48: FAA's tag check
# ===========================================================================
def gen_test_48():
    source = f"""\
    ; Test 48: FAA traps TRAP_NOT_FIXNUM when the word in memory or the
    ; delta is not a fixnum (spec/02-isa.md section 8.5), and stores and
    ; writes nothing then.

    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, skip_handler
    LI  r15, {TRAP_TABLE + 0x01 * 8}   ; slot 0x01 = TRAP_NOT_FIXNUM
    STR r15, r14, 0
    LI  r20, 0
    LI  r10, 0x2000

    ; --- the word in memory is not a fixnum ---
    LI  r11, 7
    STR r10, r11, 0
    LI  r12, {tag_fixnum(5)}
    LI  r1, 0x77
    FAA r1, r10, r12      ; traps
    LDR r2, r10, 0        ; memory keeps 7

    ; --- the delta is not a fixnum ---
    LI  r11, {tag_fixnum(10)}
    STR r10, r11, 0
    LI  r13, 3
    LI  r3, 0x77
    FAA r3, r10, r13      ; traps
    LDR r4, r10, 0        ; memory keeps fixnum 10

    ; --- both fixnums ---
    LI  r13, -8           ; fixnum -4
    FAA r5, r10, r13      ; fixnum 10, the old word
    LDR r6, r10, 0        ; fixnum 6
    MOV r7, r20
    MOV r8, r22
    HALT

{SKIP_HANDLER}"""
    emit_test('48_faa_tags', source, {
        'r1': 0x77,             # FAA trapped, r1 unwritten
        'r2': 7,                # memory unchanged
        'r3': 0x77,             # FAA trapped, r3 unwritten
        'r4': tag_fixnum(10),   # memory unchanged
        'r5': tag_fixnum(10),
        'r6': tag_fixnum(6),
        'r7': 2,                # two traps
        'r8': 0x01,             # TRAP_NOT_FIXNUM
    })


# ===========================================================================
# Test 49: ERET.NEXT resumes after the faulting instruction
# ===========================================================================
def gen_test_49():
    source = f"""\
    ; Test 49: a handler that carries out the faulting instruction itself,
    ; as a generic + or a bignum promotion does (spec/02-isa.md section
    ; 14.3), returns with ERET.NEXT, which resumes at the saved PC + 4,
    ; after the instruction that faulted (spec/03-core.md section 6.3).
    ; Plain ERET still runs the faulting instruction again, and after an
    ; explicit TRAP, whose saved PC is the next instruction's, ERET.NEXT
    ; skips that one.

    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, add_handler
    LI  r15, {TRAP_TABLE + 0x01 * 8}   ; TRAP_NOT_FIXNUM
    STR r15, r14, 0
    LI  r14, promote_handler
    LI  r15, {TRAP_TABLE + 0x02 * 8}   ; TRAP_FIXNUM_OVERFLOW
    STR r15, r14, 0
    LI  r14, mend_handler
    LI  r15, {TRAP_TABLE + 0x03 * 8}   ; TRAP_DIVIDE_BY_ZERO
    STR r15, r14, 0
    LI  r14, call_handler
    LI  r15, {TRAP_TABLE + 0x42 * 8}   ; the code TRAP 0x42 raises
    STR r15, r14, 0
    LI  r20, 0                         ; handlers run

    ; --- generic +: r1 is no fixnum, so the handler adds the raw words ---
    LI  r1, 7
    LI  r2, {tag_fixnum(5)}
fault1:
    ADD.FIX r3, r1, r2    ; the handler writes r3 = 17
    LI  r4, 0x44          ; runs once, after the handler
    MOV r5, r24           ; the saved PC the handler read

    ; --- overflow: the handler leaves nil where a bignum would go ---
    LI  r6, 1
    LI  r7, 62
    SHL r6, r6, r7        ; fixnum 2**61
    ADD.FIX r8, r6, r6    ; 2**62 leaves the fixnum range
    LI  r9, 0x99

    ; --- plain ERET retries: the handler mends the divisor ---
    LI  r10, {tag_fixnum(42)}
    LI  r11, {tag_fixnum(0)}
    DIV.FIX r12, r10, r11 ; traps, then runs again: fixnum 21

    ; --- after an explicit TRAP, ERET.NEXT skips the next instruction ---
    LI  r13, 0
    TRAP 0x42
    LI  r13, 0x13         ; skipped
    LI  r16, 0x16
    HALT

add_handler:
    TRAP.PC r24
    ADD r3, r1, r2
    LI  r23, 1
    ADD r20, r20, r23
    ERET.NEXT

promote_handler:
    LI  r8, {NIL}
    LI  r23, 1
    ADD r20, r20, r23
    ERET.NEXT

mend_handler:
    LI  r11, {tag_fixnum(2)}
    LI  r23, 1
    ADD r20, r20, r23
    ERET

call_handler:
    LI  r23, 1
    ADD r20, r20, r23
    ERET.NEXT
"""
    asm = Assembler()
    asm.assemble(source)
    emit_test('49_eret_next', source, {
        'r3': 17,                 # the handler's sum, written once
        'r4': 0x44,
        'r5': asm.labels['fault1'],  # a fault saves its own PC
        'r8': NIL,                # the overflow handler's result
        'r9': 0x99,
        'r11': tag_fixnum(2),
        'r12': tag_fixnum(21),    # DIV.FIX ran again after plain ERET
        'r13': 0,                 # skipped after TRAP 0x42
        'r16': 0x16,
        'r20': 4,                 # each handler ran once
    })


# ===========================================================================
# Test 50: CALL.REG calls the address in a register
# ===========================================================================
def gen_test_50():
    source = f"""\
    ; Test 50: CALL.REG Rs calls the address Rs holds with the frame every
    ; call makes (spec/02-isa.md section 6.8): it pushes LR and FP, points
    ; FP at them and sets LR to the next instruction, and RET undoes it.
    ; It reaches a function far beyond CALL.DIRECT's 128 KiB, one whose
    ; address is computed, and, through LR itself, the address LR held
    ; before the call.

    LI  sp, {STACK_TOP}
    LI  fp, 0x3333
    LI  lr, 0x2222

    ; --- a function at 192 KiB ---
    LI32 r1, far_fn
    CALL.REG r1
back:
    MOV r10, sp

    ; --- an address read from a table ---
    LI32 r2, fn_table
    LDR r4, r2, 8         ; the table's second entry, fn_b
    CALL.REG r4

    ; --- LR itself: the target is LR's value before the call ---
    LI32 lr, fn_c
    CALL.REG lr
    HALT

fn_b:
    LI  r11, 0xbb
    RET

fn_c:
    LDR r12, fp, 8        ; the caller's LR the frame saved: fn_c itself
    RET

    .align 8
fn_table:
    .word 0
    .word fn_b

    .org 0x30000
far_fn:
    LI  r5, 0x55
    MOV r6, lr            ; the return address
    MOV r7, fp
    MOV r8, sp
    LDR r9, sp, 8         ; the caller's LR
    LDR r13, sp, 0        ; the caller's FP
    RET
"""
    asm = Assembler()
    asm.assemble(source)
    emit_test('50_call_reg', source, {
        'r5': 0x55,
        'r6': asm.labels['back'],     # LR is the instruction after the call
        'r7': STACK_TOP - 16,         # FP points at the saved FP
        'r8': STACK_TOP - 16,
        'r9': 0x2222,                 # the frame holds the caller's LR
        'r13': 0x3333,                # and its FP
        'r10': STACK_TOP,             # RET took the frame off again
        'r11': 0xbb,
        'r12': asm.labels['fn_c'],
        'r28': asm.labels['fn_c'],    # RET restored the caller's LR
        'r29': 0x3333,                # and FP
        'r30': STACK_TOP,
    })


# ===========================================================================
# Test 51: reserved encodings trap TRAP_UNIMPLEMENTED
# ===========================================================================
def gen_test_51():
    def word(w: int) -> str:
        return f"    .u32 {w:#010x}"
    reserved = [
        ("ARITH.FIX func 4",     encode_r(Op.ARITH_FIX, 3, 1, 2, 4)),
        ("CMP.TAGGED func 2",    encode_r(Op.CMP_TAGGED, 4, 1, 2, 2)),
        ("FIX.CONV func 3",      encode_r(Op.FIX_CONV, 3, 1, 0, 3)),
        ("CTL.RD id 0xFF",       encode_i(Op.CTL_RD, 4, 0, 0xFF)),
        ("CTL.WR id 0xFF",       encode_i(Op.CTL_WR, 4, 0, 0xFF)),
        ("LD.CAR/CDR imm 2",     encode_i(Op.LD_CAR_CDR, 5, 16, 2)),
        ("ST.CAR/CDR field 2",   encode_s(Op.ST_CAR_CDR, 16, 2, 2)),
        ("FAA func 1",           encode_r(Op.FAA_FENCE, 6, 17, 1, 1)),
        ("ARITH.RAW func 5",     encode_r(Op.ARITH_RAW, 7, 1, 2, 5)),
        ("BITWISE func 7",       encode_r(Op.BITWISE, 8, 1, 2, 7)),
        ("BR.COND cond 6",       encode_b(Op.BR_COND, 1, 6, 2)),
        ("PUSH/POP func 4",      encode_r(Op.PUSH_POP, 10, 0, 0, 4)),
        ("PUSH.MULTI bank 2",    encode_i(Op.PUSH_MULTI, 2, 0, 0x0001)),
        ("POP.MULTI bank 3",     encode_i(Op.POP_MULTI, 3, 0, 0x0001)),
        ("ERET func 2",          encode_r(Op.ERET, 0, 0, 0, 2)),
        ("SYS.INFO sub 16",      encode_i(Op.SYS_INFO, 11, 16, 0)),
        ("HALT/NOP selector 2",  encode_x(Op.HALT_NOP, 2 << 21)),
        ("TRAP 0x97",            encode_x(Op.TRAP, 0x97)),
        ("TRAP 0xA0",            encode_x(Op.TRAP, 0xA0)),
        ("CAP func 5",           encode_r(Op.CAP, 0, 1, 2, 5)),
    ]
    lines = []
    for i, (what, w) in enumerate(reserved):
        if i == len(reserved) - 1:
            lines.append("last:")
        lines.append(f"{word(w)}   ; {what}")
        if what.startswith("BR.COND"):
            lines.append("    LI  r9, 0x99          ; skipped only if the branch were taken")
    body = "\n".join(lines)
    source = f"""\
    ; Test 51: a value of a selecting field that names no instruction is
    ; reserved (spec/07-encoding.md section 2), and so are an opcode and a
    ; system trap code no instruction has.  Each traps TRAP_UNIMPLEMENTED,
    ; 0x7E, a fault that saves its own PC and changes nothing else: no
    ; register it names, no word of memory, no SP and no branch.  The
    ; handler counts them and returns past each with ERET.NEXT.  Explicit
    ; TRAPs 0x70 and 0x7F, TRAP_STACK_OVERFLOW and TRAP_USER, vector
    ; through the trap table like every code below 0x80.

    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, unimpl_handler
    LI  r15, {TRAP_TABLE + 0x7E * 8}   ; TRAP_UNIMPLEMENTED
    STR r15, r14, 0
    LI  r14, call_handler
    LI  r15, {TRAP_TABLE + 0x70 * 8}   ; TRAP_STACK_OVERFLOW
    STR r15, r14, 0
    LI  r15, {TRAP_TABLE + 0x7F * 8}   ; TRAP_USER
    STR r15, r14, 0
    LI  sp, {STACK_TOP}
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r19, 0
    LI  r20, 0

    LI  r1, {tag_fixnum(3)}
    LI  r2, {tag_fixnum(4)}
    ALLOC.CONS r16, r1, r2
    LI  r17, 0x2000
    LI  r18, {tag_fixnum(10)}
    STR r17, r18, 0
    LI  r3, 0x77
    LI  r4, 0x77
    LI  r5, 0x77
    LI  r6, 0x77
    LI  r7, 0x77
    LI  r8, 0x77
    LI  r9, 0
    LI  r10, 0x77
    LI  r11, 0x77

{body}

    TRAP 0x70
    TRAP 0x7F
    MOV r12, sp
    LD.CAR r13, r16
    LD.CDR r14, r16
    LI  r23, -8
    AND r15, r16, r23
    LDR r15, r15, 24      ; the word after the cons
    LDR r18, r17, 0
    HALT

unimpl_handler:
    TRAP.CAUSE r22
    TRAP.PC r21
    LI  r23, 1
    ADD r20, r20, r23
    ERET.NEXT

call_handler:
    TRAP.CAUSE r24
    LI  r23, 1
    ADD r19, r19, r23
    ERET
"""
    asm = Assembler()
    asm.assemble(source)
    emit_test('51_reserved', source, {
        'r3': 0x77, 'r4': 0x77, 'r5': 0x77, 'r6': 0x77,   # no destination written
        'r7': 0x77, 'r8': 0x77, 'r10': 0x77, 'r11': 0x77,
        'r9': 0x99,                     # the branch fell through
        'r12': STACK_TOP,               # no push and no pop
        'r13': tag_fixnum(3),           # the cons as ALLOC.CONS made it
        'r14': tag_fixnum(4),
        'r15': 0,                       # nothing stored after it
        'r18': tag_fixnum(10),          # FAA added nothing
        'r20': len(reserved),           # every reserved encoding trapped
        'r21': asm.labels['last'],      # each saved its own PC
        'r22': 0x7E,                    # TRAP_UNIMPLEMENTED
        'r19': 2,                       # TRAP 0x70 and 0x7F reached a handler
        'r24': 0x7F,
    })


# ===========================================================================
# Test 52: ALLOC.CONS takes its car and cdr from registers
# ===========================================================================
def gen_test_52():
    source = f"""\
    ; Test 52: ALLOC.CONS Rd, Rs_car, Rs_cdr makes a cons of two registers'
    ; values, read before the allocation moves np, so np itself names the
    ; address the cons gets (spec/02-isa.md section 4.2); a field of r0
    ; gives nil.

    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {tag_fixnum(7)}
    LI  r2, {tag_fixnum(8)}
    ALLOC.CONS r3, r1, r2
    LD.CAR r4, r3
    LD.CDR r5, r3
    ALLOC.CONS r6, np, np     ; both fields: np before the allocation
    LD.CAR r7, r6
    LD.CDR r8, r6
    ALLOC.CONS r9, r0, r1     ; r0 stands for nil
    LD.CAR r10, r9
    LD.CDR r11, r9
    MOV r12, np
    HALT
"""
    emit_test('52_alloc_cons_operands', source, {
        'r3': make_ref(NURSERY_BASE, cons=True),
        'r4': tag_fixnum(7),
        'r5': tag_fixnum(8),
        'r6': make_ref(NURSERY_BASE + 24, cons=True),
        'r7': NURSERY_BASE + 24,      # np as the cons found it
        'r8': NURSERY_BASE + 24,
        'r10': NIL,
        'r11': tag_fixnum(7),
        'r12': NURSERY_BASE + 72,     # three conses of three words each
    })


# ===========================================================================
# Test 53: ALLOCV's lengths run from 0 to 2^48 - 2 (Rev 0.2)
# ===========================================================================
def gen_test_53():
    source = f"""\
    ; Test 53: Rev 0.2 ALLOCV accepts lengths 0 .. (2^48 - 2) (spec/02-isa.md
    ; section 4.3).  Lengths outside that range (negative, or >= 2^48 - 1)
    ; trap TRAP_BAD_LENGTH and allocate nothing.  Valid lengths whose total
    ; bytes exceed the nursery (including 65,534 for 1-word headers and
    ; 65,535 or 2^48 - 2 for 2-word extended headers) trap
    ; TRAP_NURSERY_OVERFLOW.  The handlers count each trap and skip the
    ; ALLOCV with ERET.NEXT.

    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, length_handler
    LI  r15, {TRAP_TABLE + 0x11 * 8}   ; TRAP_BAD_LENGTH
    STR r15, r14, 0
    LI  r14, overflow_handler
    LI  r15, {TRAP_TABLE + 0x10 * 8}   ; TRAP_NURSERY_OVERFLOW
    STR r15, r14, 0
    LI  r20, 0
    LI  r21, 0
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}

    LI  r2, 0x77
    LI  r1, -2            ; fixnum -1 -> TRAP_BAD_LENGTH
    ALLOCV r2, r1, 2
    ; Build tagged fixnum (2^48 - 1): ((1 << 49) - 2) -> TRAP_BAD_LENGTH
    LI  r1, 1
    LI  r3, 49
    SHL r1, r1, r3        ; 1 << 49
    LI  r3, 2
    SUB r1, r1, r3        ; tag_fixnum(2^48 - 1)
    ALLOCV r2, r1, 2
    MOV r4, np            ; nothing allocated

    ; Build tagged fixnum (2^48 - 2): max valid extended length -> OVERFLOW
    LI  r3, 2
    SUB r1, r1, r3        ; tag_fixnum(2^48 - 2)
    ALLOCV r2, r1, 2      ; overflow 1
    LI32 r1, {tag_fixnum(65535)}
    ALLOCV r2, r1, 2      ; first extended length: overflow 2
    LI32 r1, {tag_fixnum(65534)}
    ALLOCV r2, r1, 2      ; max 1-word header length: overflow 3
    MOV r5, np

    LI  r1, {tag_fixnum(3)}
    ALLOCV r6, r1, 2      ; three elements (fits)
    LDR r7, r6, -1        ; its header: size 4, the length slot and three
    LDR r8, r6, 7         ; the length slot
    MOV r9, np
    HALT

length_handler:
    LI  r23, 1
    ADD r20, r20, r23
    ERET.NEXT

overflow_handler:
    LI  r23, 1
    ADD r21, r21, r23
    ERET.NEXT
"""
    emit_test('53_allocv_length', source, {
        'r2': 0x77,                       # no ALLOCV that trapped wrote Rd
        'r4': NURSERY_BASE,
        'r5': NURSERY_BASE,
        'r6': make_ref(NURSERY_BASE),
        'r7': 4 << 8,                     # template 2 is zero at reset: the size alone
        'r8': tag_fixnum(3),
        'r9': NURSERY_BASE + 5 * 8,
        'r20': 2,                         # 2 lengths out of range (-1, 2^48 - 1)
        'r21': 3,                         # 3 valid lengths overflowed this nursery
    })


# ===========================================================================
# Test 54: INSTRET counts the instructions the thread retired
# ===========================================================================
def gen_test_54():
    reserved_sub = encode_i(Op.SYS_INFO, 9, 16, 0)   # the first reserved sub-code
    source = f"""\
    ; Test 54: INSTRET, SYS_INFO 15, reads the number of instructions the
    ; thread retired before it (spec/02-isa.md section 11.6).  An
    ; instruction retires once it has done its work.  A fault retires
    ; nothing, and the faulting instruction retires when it runs again; a
    ; system trap, an explicit TRAP, a call, a return, ERET and every
    ; instruction of a handler retire.  SYS_INFO 16 is reserved.  Over the
    ; same span the cycle counter advances at least as far as INSTRET.

    INSTRET r16           ; nothing retired before it
    NOP
    NOP
    INSTRET r17           ; INSTRET and two NOPs

    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, mend_handler
    LI  r15, {TRAP_TABLE + 0x03 * 8}   ; TRAP_DIVIDE_BY_ZERO
    STR r15, r14, 0
    LI  r14, call_handler
    LI  r15, {TRAP_TABLE + 0x42 * 8}   ; the code TRAP 0x42 raises
    STR r15, r14, 0
    LI  r14, unimpl_handler
    LI  r15, {TRAP_TABLE + 0x7E * 8}   ; TRAP_UNIMPLEMENTED
    STR r15, r14, 0
    LI  sp, {STACK_TOP}
    LI  r9, 0x99

    ; --- a fault retires nothing; the run that succeeds retires ---
    CYCLE r3
    INSTRET r2
    LI  r10, {tag_fixnum(42)}
    LI  r11, {tag_fixnum(0)}
    DIV.FIX r12, r10, r11 ; faults; the handler mends r11 and DIV.FIX runs again
    INSTRET r4
    CYCLE r5
    SUB r18, r4, r2       ; INSTRET, two LIs, the handler's two, DIV.FIX once
    SUB r6, r5, r3        ; the cycles over the same span
    SUB r7, r6, r18
    LI  r8, 63
    SHR r7, r7, r8        ; 0: no fewer cycles than retired instructions

    ; --- an explicit TRAP retires before its handler runs ---
    INSTRET r2
    TRAP 0x42
    INSTRET r4
    SUB r19, r4, r2       ; INSTRET, TRAP, the handler's two

    ; --- a reserved encoding faults and retires nothing ---
    INSTRET r2
    .u32 {reserved_sub:#010x}   ; SYS_INFO r9, 16
    INSTRET r4
    SUB r20, r4, r2       ; INSTRET and the handler's two

    ; --- a call and its return retire once each ---
    INSTRET r2
    CALL.DIRECT leaf
    INSTRET r4
    SUB r21, r4, r2       ; INSTRET, CALL.DIRECT, RET
    HALT

leaf:
    RET

mend_handler:
    LI  r11, {tag_fixnum(2)}
    ERET

call_handler:
    LI  r13, 0x13
    ERET

unimpl_handler:
    TRAP.CAUSE r22
    ERET.NEXT
"""
    emit_test('54_instret', source, {
        'r16': 0,
        'r17': 3,
        'r18': 6,
        'r7': 0,                  # the cycle counter kept up
        'r12': tag_fixnum(21),    # DIV.FIX ran again after the handler
        'r19': 4,
        'r13': 0x13,
        'r20': 3,
        'r22': 0x7E,              # TRAP_UNIMPLEMENTED
        'r9': 0x99,               # the reserved read wrote nothing
        'r21': 3,
    })


# ===========================================================================
# Test 55: the performance counters count the same events everywhere
# ===========================================================================
def gen_test_55():
    def counter(rd: int, number: int) -> str:
        return f"    .u32 {encode_i(Op.SYS_INFO, rd, 10, number):#010x}   ; r{rd} = counter {number}"
    source = f"""\
    ; Test 55: SYS_INFO 10 reads the performance counter its immediate
    ; names (spec/02-isa.md section 11.6).  The RTL and both models count
    ; the same events: allocations and their bytes, the barrier's marks and
    ; the stores it filters, and inline-cache misses.  Counter 8, the cycles
    ; the core waited on memory, counts each implementation's own waits, so
    ; the program reads it without checking it, and a number past the
    ; counters reads 0.  The RTL's CALL.IC never hits yet, so the program
    ; takes one miss and its handler passes the call with ERET.NEXT.

    LI  sp, {STACK_TOP}
    LI  fp, 0
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {TRAP_TABLE}
    TRAP 0x90
    LI  r14, ic_handler
    LI  r15, {TRAP_TABLE + 0x20 * 8}   ; TRAP_IC_MISS
    STR r15, r14, 0

    ; Templates 0, the cons, and 1, an object of shape 9
    LI  r1, 0
    LI  r2, 7
    TRAP 0x91
    LI  r1, 1
    LI32 r2, {make_header(0, 0, 9)}
    TRAP 0x91
    LI  r1, {CARD_TABLE}
    TRAP 0x92
    LI  r1, {CARD_SHIFT}
    TRAP 0x93
    LI  r1, {GEN_BOUNDARY_V}
    TRAP 0x94

    ; Two allocations of 24 bytes: a young cons and an old object
    LI  r1, {tag_fixnum(1)}
    LI  r2, {NIL}
    ALLOC.CONS r9, r1, r2
    MOV r13, np
    LI  np, {GEN_BOUNDARY_V}
    ALLOC r10, 2, 1
    MOV np, r13

    ; The barrier marks the card of a young ref stored into the old object
    ; and filters the store of a fixnum
    ST.WB r10, r9, 0
    LI  r3, {tag_fixnum(5)}
    ST.WB r10, r3, 1

    ; The CALL.IC misses, and the handler passes it
    CALL.IC r10

{counter(16, 0)}
{counter(17, 1)}
{counter(18, 2)}
{counter(19, 3)}
{counter(22, 4)}
{counter(23, 5)}
{counter(4, 6)}
{counter(5, 7)}
{counter(6, 8)}
{counter(7, 9)}
    HALT

ic_handler:
    LI  r12, 0x12
    ERET.NEXT
"""
    emit_test('55_perf_counters', source, {
        'r16': 2,                 # allocations
        'r17': 48,                # their bytes, headers included
        'r18': 1,                 # barrier marks
        'r19': 1,                 # stores the barrier filtered
        'r22': 0,                 # inline-cache hits
        'r23': 1,                 # inline-cache misses
        'r4': 0,                  # no movement engine ran
        'r5': 0,                  # no nursery overflow
        'r7': 0,                  # no counter 9
        'r12': 0x12,              # the miss's handler ran
    })


# ===========================================================================
# Test 56: CAS.TAGGED runs the write barrier
#
# A CAS.TAGGED that stores a reference runs the barrier of ST.WB
# (spec/02-isa.md § 8.4): a young cons stored into field 12 of an old
# object, at 0x7868, marks card 0x1E1, the card holding that word.  A CAS
# that fails stores nothing and marks nothing, nor does one that stores a
# fixnum.  Counter 2 counts the one mark, and counter 3 counts no filtered
# store, since only a stored reference reaches the barrier.
# ===========================================================================
def gen_test_56():
    def counter(rd: int, number: int) -> str:
        return f"    .u32 {encode_i(Op.SYS_INFO, rd, 10, number):#010x}   ; r{rd} = counter {number}"
    source = f"""\
    LI  sp, {STACK_TOP}
    LI  fp, 0
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}

    ; Templates 0 (cons) and 1 (general object)
    LI  r1, 0
    LI  r2, 7
    TRAP 0x91
    LI  r1, 1
    LI  r2, 7
    TRAP 0x91
    LI  r1, {CARD_TABLE}
    TRAP 0x92
    LI  r1, {CARD_SHIFT}
    TRAP 0x93
    LI  r1, {GEN_BOUNDARY_V}
    TRAP 0x94

    ; A young cons, and a 16-field object in old-gen at the boundary
    LI  r1, 42
    LI  r2, 0
    ALLOC.CONS r9, r1, r2
    MOV r13, np
    LI  np, {GEN_BOUNDARY_V}
    ALLOC r10, 16, 1
    MOV np, r13

    ; Clear the card table word for cards 0x1E0-0x1E7
    LI  r14, 0x61E0
    LI  r15, 0
    STR r14, r15, 0

    LI  r12, 0
    LI  r11, 0x7868       ; field 12, card 0x1E1
    CAS.TAGGED r1, r11, r12, r9     ; stores the young ref: marks card 0x1E1
    LI  r16, 0x7818       ; field 2, card 0x1E0
    LI  r17, 5
    CAS.TAGGED r2, r16, r17, r9     ; fails: stores and marks nothing
    LI  r18, 0x7880       ; field 15, card 0x1E2
    LI  r19, {tag_fixnum(9)}
    CAS.TAGGED r3, r18, r12, r19    ; stores a fixnum: marks nothing
    LDR r4, r14, 0        ; only card 0x1E1's byte is marked
    LDR r5, r11, 0        ; field 12 holds the young ref
    LDR r8, r16, 0        ; field 2 still 0
{counter(6, 2)}
{counter(7, 3)}
    HALT
"""
    emit_test('56_cas_barrier', source, {
        'r1': T,
        'r2': NIL,
        'r3': T,
        'r4': 0xFF00,
        'r5': make_ref(NURSERY_BASE, cons=True),
        'r8': 0,
        'r6': 1,          # one barrier mark
        'r7': 0,          # no filtered store
    })


# ===========================================================================
# Test 57: four threads, each with its own trap state
#
# Thread 0 starts threads 1 to 3 with START_THREAD (spec/02-isa.md § 11.6);
# a START_THREAD naming a thread that runs, thread 1 again or thread 0
# itself, changes nothing, so the poison routine never runs.  Every thread
# stores its THREAD.ID, installs a trap table of its own whose TRAP 0x7F
# entry names a handler of its own, and traps from a site of its own at
# about the same time as the others, the core switching threads between
# instructions.  Each handler records its mark and returns with ERET, and
# each thread records the site it came back to: with the trap table, saved
# PC and in-handler flag each thread's own (spec/03-core.md § 6.1), every
# thread runs its own handler and comes back to its own site.  Thread 0
# waits for the others' done flags and gathers the records into its
# registers.
# ===========================================================================
T57_IDS = 0x2000        # thread k's THREAD.ID at + 8k
T57_MARKS = 0x2100      # the mark its handler stored
T57_SITES = 0x2200      # the site it returned to
T57_DONE = 0x2300       # its done flag
T57_POISON = 0x2400     # 1 if a START_THREAD restarted a running thread
T57_TABLES = 0x3000     # thread k's trap table at + 0x400 k


def gen_test_57():
    sites = "\n".join(f"""\
site{k}:
    TRAP 0x7F
    LI  r14, {0x10 + k:#x}
    BR  sited""" for k in range(4))
    handlers = "\n".join(f"""\
handler{k}:
    LI  r15, {0x20 + k:#x}
    BR  handled""" for k in range(4))
    source = f"""\
    LI  r1, 1
    LI  r2, worker
    TRAP 0x96             ; START_THREAD: thread 1 at worker
    LI  r2, poison
    TRAP 0x96             ; thread 1 runs: nothing happens
    LI  r1, 2
    LI  r2, worker
    TRAP 0x96
    LI  r1, 3
    TRAP 0x96
    LI  r1, 0
    LI  r2, poison
    TRAP 0x96             ; thread 0 runs: nothing happens
worker:
    THREAD.ID r5
    LI  r6, 3
    SHL r7, r5, r6        ; 8t
    LI  r8, {T57_IDS}
    ADD r8, r8, r7
    STR r8, r5, 0
    ; The own trap table, whose TRAP 0x7F entry names the own handler
    LI  r6, 10
    SHL r9, r5, r6
    LI  r1, {T57_TABLES}
    ADD r1, r1, r9
    LI  r11, hlist
    ADD r11, r11, r7
    LDR r12, r11, 0
    LI  r6, {0x7F * 8}
    ADD r13, r1, r6
    STR r13, r12, 0
    TRAP 0x90             ; SET_TRAP_TABLE: the running thread's
    ; The own trap site
    LI  r11, slist
    ADD r11, r11, r7
    LDR r12, r11, 0
    JR  r12
{sites}
sited:
    LI  r8, {T57_SITES}
    ADD r8, r8, r7
    STR r8, r14, 0
    LI  r8, {T57_DONE}
    ADD r8, r8, r7
    LI  r6, 1
    STR r8, r6, 0
    BR.EQ r5, gather      ; thread 0 gathers, the others halt
    HALT
{handlers}
handled:
    THREAD.ID r16
    LI  r6, 3
    SHL r17, r16, r6
    LI  r8, {T57_MARKS}
    ADD r8, r8, r17
    STR r8, r15, 0
    ERET
poison:
    LI  r8, {T57_POISON}
    LI  r6, 1
    STR r8, r6, 0
    HALT
gather:
    LI  r20, 1
wait:
    LI  r6, 3
    SHL r7, r20, r6
    LI  r8, {T57_DONE}
    ADD r8, r8, r7
    LDR r9, r8, 0
    BR.EQ r9, wait
    LI  r6, 1
    ADD r20, r20, r6
    LI  r6, 4
    SUB r6, r20, r6
    BR.EQ r6, gathered
    BR  wait
gathered:
    LI  r8, {T57_IDS}
    LDR r10, r8, 0
    LDR r11, r8, 8
    LDR r12, r8, 16
    LDR r13, r8, 24
    LI  r8, {T57_MARKS}
    LDR r21, r8, 0
    LDR r22, r8, 8
    LDR r23, r8, 16
    LDR r24, r8, 24
    LI  r8, {T57_SITES}
    LDR r1, r8, 0
    LDR r2, r8, 8
    LDR r3, r8, 16
    LDR r4, r8, 24
    LI  r8, {T57_POISON}
    LDR r5, r8, 0
    HALT
    .ALIGN 8
hlist:
    .WORD handler0
    .WORD handler1
    .WORD handler2
    .WORD handler3
slist:
    .WORD site0
    .WORD site1
    .WORD site2
    .WORD site3
"""
    expected = {'r5': 0}
    for k in range(4):
        expected[f'r{10 + k}'] = k              # THREAD.ID
        expected[f'r{21 + k}'] = 0x20 + k       # the own handler's mark
        expected[f'r{1 + k}'] = 0x10 + k        # back at the own site
    emit_test('57_threads', source, expected)


# ===========================================================================
# Test 58: CTL.RD / CTL.WR and Supervisor / User privilege enforcement
# ===========================================================================
def gen_test_58():
    t1_done = 0x2500
    tmpl5 = make_header(0, 0, 0x1234)
    source = f"""\
    ; Test 58: Hardware control registers (CTL.RD/CTL.WR 0x00..0x0D), reserved
    ; ctl_id trapping TRAP_UNIMPLEMENTED, Supervisor -> User drop via
    ; CTL_PRIV_MODE, TRAP_PRIVILEGE enforcement in User mode, and privilege
    ; save/restore across trap entry and ERET / ERET.NEXT.

    ; Install trap handlers via CTL.WR CTL_TRAP_TABLE
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, priv_handler
    LI  r15, {TRAP_TABLE + 0x62 * 8}   ; TRAP_PRIVILEGE
    STR r15, r14, 0
    LI  r14, unimpl_handler
    LI  r15, {TRAP_TABLE + 0x7E * 8}   ; TRAP_UNIMPLEMENTED
    STR r15, r14, 0
    LI  r14, user_handler
    LI  r15, {TRAP_TABLE + 0x7F * 8}   ; TRAP_USER
    STR r15, r14, 0

    ; Read/write all implemented Supervisor CTL registers
    CTL.RD r1, r0, CTL_TRAP_TABLE      ; 0x00 -> TRAP_TABLE
    LI  r10, 5
    LI  r11, 0x12
    LI  r12, 32
    SHL r11, r11, r12
    LI32 r12, {tmpl5 & 0xFFFF_FFFF}
    OR  r11, r11, r12                  ; full 64-bit tmpl5 = 0x0000001234000007
    CTL.WR r11, r10, CTL_TEMPLATE      ; 0x01
    CTL.RD r2, r10, CTL_TEMPLATE       ; -> tmpl5
    LI  r10, {CARD_TABLE}
    CTL.WR r10, r0, CTL_CARD_BASE      ; 0x02
    CTL.RD r3, r0, CTL_CARD_BASE       ; -> CARD_TABLE
    LI  r10, 7
    CTL.WR r10, r0, CTL_CARD_SHIFT     ; 0x03
    CTL.RD r4, r0, CTL_CARD_SHIFT      ; -> 7
    LI  r10, 6
    CTL.WR r10, r0, CTL_CARD_SHIFT     ; restore 6
    LI  r10, {GEN_BOUNDARY_V}
    CTL.WR r10, r0, CTL_GEN_BOUNDARY   ; 0x04
    CTL.RD r5, r0, CTL_GEN_BOUNDARY    ; -> GEN_BOUNDARY_V
    LI  r10, 0x9000
    CTL.WR r10, r0, CTL_QUEUE_BASE     ; 0x05
    CTL.RD r6, r0, CTL_QUEUE_BASE      ; -> 0x9000
    LI  r10, 2
    LI  r11, 0x55AA
    CTL.WR r11, r10, CTL_THREAD_ARG    ; 0x07
    CTL.RD r7, r10, CTL_THREAD_ARG     ; -> 0x55AA
    CTL.RD r8, r0, CTL_THREAD_CTRL     ; 0x08 -> 1 (only thread 0 active)
    CTL.RD r9, r0, CTL_THREAD_START    ; 0x06 -> reads 0

    ; Start thread 1 via CTL_THREAD_START and wait for its sentinel
    LI  r10, 1
    LI  r11, t1_worker
    CTL.WR r11, r10, CTL_THREAD_START
wait_t1:
    LI  r12, {t1_done}
    LDR r10, r12, 0
    BR.EQ r10, wait_t1

    ; Reserved ctl_id traps TRAP_UNIMPLEMENTED in Supervisor mode
    CTL.RD r11, r0, 0xFF               ; unimpl 1
    CTL.WR r11, r0, 0x0F               ; unimpl 2 (0x0F is reserved in spec/02-isa.md § 11.6)

    ; Configure raw stack bounds & read back
    LI  r11, 0x3000
    CTL.WR r11, r0, CTL_RSP_BASE
    LI  r11, 0x3100
    CTL.WR r11, r0, CTL_RSP_LIMIT
    CTL.WR r11, r0, CTL_RSP

    ; Drop to User mode via CTL_PRIV_MODE
    LI  r11, 1
    CTL.WR r11, r0, CTL_PRIV_MODE
    CTL.RD r11, r0, CTL_PRIV_MODE      ; User R -> 1
    CTL.RD r12, r0, CTL_RSP            ; User R -> 0x3100
    CTL.RD r13, r0, CTL_RSP_BASE       ; User R -> 0x3000

    ; Supervisor-only ops in User mode trap TRAP_PRIVILEGE
    CTL.RD r14, r0, CTL_TRAP_TABLE     ; priv 1
    CTL.WR r0, r0, CTL_PRIV_MODE       ; priv 2 (cannot escalate)
    CTL.WR r0, r0, CTL_RAW_MASK        ; priv 3
    CTL.WR r0, r0, CTL_RSP             ; priv 4
    TRAP 0x90                          ; priv 5
    IC.INSTALL r1, r2, r3              ; priv 6

    ; Explicit user trap enters Supervisor (handler reads priv_mode == 0)
    ; and ERET restores User mode
    TRAP 0x7F
    CTL.RD r16, r0, CTL_PRIV_MODE      ; still 1 after ERET
    HALT

t1_worker:
    LI  r1, {t1_done}
    LI  r2, 0x1234
    STR r1, r2, 0
    HALT

priv_handler:
    CTL.RD r23, r0, CTL_PRIV_MODE      ; 0 inside handler
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT

unimpl_handler:
    LI  r24, 1
    ADD r21, r21, r24
    ERET.NEXT

user_handler:
    CTL.RD r23, r0, CTL_PRIV_MODE      ; 0 inside handler
    LI  r24, 1
    ADD r22, r22, r24
    ERET
"""
    emit_test('58_ctl_priv', source, {
        'r1': TRAP_TABLE,
        'r2': tmpl5,
        'r3': CARD_TABLE,
        'r4': 7,
        'r5': GEN_BOUNDARY_V,
        'r6': 0x9000,
        'r7': 0x55AA,
        'r8': 1,
        'r9': 0,
        'r10': 0x1234,      # thread 1 started via CTL_THREAD_START
        'r11': 1,           # CTL_PRIV_MODE in User mode
        'r12': 0x3100,      # CTL_RSP read in User mode
        'r13': 0x3000,      # CTL_RSP_BASE read in User mode
        'r16': 1,           # User mode restored across ERET/ERET.NEXT
        'r20': 6,           # 6 privilege traps
        'r21': 2,           # 2 unimplemented ctl_id traps
        'r22': 1,           # 1 TRAP_USER
        'r23': 0,           # handler executed in Supervisor mode
    })


# ===========================================================================
# Test 59: FIX.TAG / FIX.UNTAG / MOV and uniform RAW_MASK anti-forgery
# ===========================================================================
def gen_test_59():
    shape_hdr = make_header(0, 0, 0x42)
    source = f"""\
    ; Test 59: FIX.TAG (valid + overflow), FIX.UNTAG (valid + non-fixnum +
    ; user RAW_MASK trap), MOV (verbatim value + RAW_MASK with r0 != 0),
    ; uniform RAW_MASK tracking, and user-mode immediate anti-forgery.

    LI  sp, {STACK_TOP}
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, not_fix_handler
    LI  r15, {TRAP_TABLE + 0x01 * 8}   ; TRAP_NOT_FIXNUM
    STR r15, r14, 0
    LI  r14, ovf_handler
    LI  r15, {TRAP_TABLE + 0x02 * 8}   ; TRAP_FIXNUM_OVERFLOW
    STR r15, r14, 0
    LI  r14, not_ref_handler
    LI  r15, {TRAP_TABLE + 0x05 * 8}   ; TRAP_NOT_REF
    STR r15, r14, 0

    ; Install template 3 with shape 0x42 and allocate test objects
    LI  r1, 3
    LI32 r2, {shape_hdr}
    CTL.WR r2, r1, CTL_TEMPLATE
    ALLOC r14, 2, 3
    LI  r1, {tag_fixnum(7)}
    ALLOC.CONS r15, r1, r0

    ; Non-zero r0 proves MOV is opcode 000111 func 2, not ADD r0
    LI  r0, 0x1234

    ; FIX.TAG valid cases (-17, 2^62 - 1, -2^62) and overflow (2^62, -2^62-1)
    LI  r1, -17
    FIX.TAG r2, r1                     ; r2 = tag_fixnum(-17), raw=0
    FIX.UNTAG r3, r2                   ; r3 = -17, raw=1
    MOV r4, r3                         ; r4 = -17, raw=1 (r0 ignored)
    MOV r5, r2                         ; r5 = tag_fixnum(-17), raw=0
    MOV r18, r4                        ; preserve -17 for expected check
    MOV r19, r5                        ; preserve tag_fixnum(-17) for expected check

    LI  r10, 1
    LI  r11, 62
    SHL r10, r10, r11                  ; r10 = 2^62 (overflows FIX.TAG)
    LI  r6, 0x77
    FIX.TAG r6, r10                    ; ovf 1 (r6 untouched)
    LI  r11, 1
    SUB r12, r10, r11                  ; r12 = 2^62 - 1 (fits)
    FIX.TAG r7, r12                    ; r7 = 0x7FFF_FFFF_FFFF_FFFE
    LI  r11, 0
    SUB r12, r11, r10                  ; r12 = -2^62 (fits)
    FIX.TAG r8, r12                    ; r8 = 0x8000_0000_0000_0000
    LI  r11, 1
    SUB r12, r12, r11                  ; r12 = -2^62 - 1 (overflows)
    FIX.TAG r6, r12                    ; ovf 2

    ; FIX.UNTAG on non-fixnum (NIL = 5)
    LI  r11, {NIL}
    FIX.UNTAG r6, r11                  ; not_fix 1

    ; Read pre-instruction RAW_MASK: r3=1, r4=1, r2=0, r5=0, r7=0, r8=0
    CTL.RD r9, r0, CTL_RAW_MASK

    ; Drop to User mode
    LI  r11, 1
    CTL.WR r11, r0, CTL_PRIV_MODE

    ; Immediate anti-forgery in User mode
    LI  r1, 0x2001                     ; tag 001 -> raw=1
    LI  r2, 0x2003                     ; tag 011 -> raw=1
    LI  r3, 0x2007                     ; tag 111 -> raw=1
    LI  r4, {NIL}                      ; tag 101 -> raw=0
    LI  r5, {tag_fixnum(10)}           ; fixnum  -> raw=0
    LI32 r10, 0x00020001               ; tag 001 -> raw=1
    FIX.UNTAG r11, r5                  ; r11 = 10 (even!), raw=1

    ; Snapshot RAW_MASK for bits 1..5, 10, 11
    CTL.RD r12, r0, CTL_RAW_MASK

    ; User-mode consumer traps on raw registers
    LD.CAR r6, r2                      ; not_ref 1
    TST.FIX r6, r1                     ; not_ref 2
    TST.SHAPE r6, r1, 0x42             ; not_ref 3
    TST.SHAPE r13, r4, 0x42            ; tagged NIL -> returns NIL (no trap)
    TST.SHAPE r16, r14, 0x42           ; valid object -> returns T
    ADD.FIX r6, r11, r5                ; even raw r11 -> not_fix 2
    FIX.UNTAG r6, r11                  ; even raw r11 -> not_fix 3
    PUSH r11                           ; raw push -> not_ref 4
    ST.CAR r15, r11                    ; raw store -> not_ref 5
    ALLOC.CONS r6, r11, r0             ; raw car -> not_ref 6

    ; Legitimate tagged arithmetic in User mode succeeds
    ADD.FIX r17, r5, r5                ; tag_fixnum(20)
    HALT

not_fix_handler:
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT

ovf_handler:
    LI  r24, 1
    ADD r21, r21, r24
    ERET.NEXT

not_ref_handler:
    LI  r24, 1
    ADD r22, r22, r24
    ERET.NEXT
"""
    # Check selected bits of r12: bits 1,2,3,10,11 must be 1; bits 4,5 must be 0
    # Compute exact r9 and r12 in Python? Better: mask in test or verify exact!
    # Wait: let's mask r9 and r12 in assembly? Or check exact bit values?
    # Let's check what bits are set in r9 and r12!
    # Actually masking with known bitmask in assembly makes expected self-documenting and resilient!
    source = source.replace(
        "CTL.RD r9, r0, CTL_RAW_MASK",
        "CTL.RD r9, r0, CTL_RAW_MASK\n    LI  r23, 0x01FC\n    AND r9, r9, r23",
    ).replace(
        "CTL.RD r12, r0, CTL_RAW_MASK",
        "CTL.RD r12, r0, CTL_RAW_MASK\n    LI  r23, 0x0C3E\n    AND r12, r12, r23",
    )
    emit_test('59_raw_mask_conv', source, {
        'r6': 0x77,                             # trapped destinations unchanged
        'r7': 0x7FFF_FFFF_FFFF_FFFE,            # FIX.TAG(2^62 - 1)
        'r8': 0x8000_0000_0000_0000,            # FIX.TAG(-2^62)
        'r9': (1 << 3) | (1 << 4),              # r3,r4 raw=1; r2,r5,r6,r7,r8 raw=0
        'r12': (1 << 1) | (1 << 2) | (1 << 3) | (1 << 10) | (1 << 11),
        'r13': NIL,                             # TST.SHAPE on tagged NIL
        'r16': T,                               # TST.SHAPE on shape 0x42 ref
        'r17': tag_fixnum(20),                  # ADD.FIX in User mode
        'r18': (-17) & 0xFFFF_FFFF_FFFF_FFFF,   # MOV preserved raw -17 (r0 != 0)
        'r19': tag_fixnum(-17) & 0xFFFF_FFFF_FFFF_FFFF,
        'r20': 3,                               # 3 TRAP_NOT_FIXNUM
        'r21': 2,                               # 2 TRAP_FIXNUM_OVERFLOW
        'r22': 6,                               # 6 TRAP_NOT_REF
    })


# ===========================================================================
# Test 60: Untraced raw stack (PUSH.RAW, POP.RAW, LDR.RAW, STR.RAW, ADJ.RSP)
# ===========================================================================
def gen_test_60():
    source = f"""\
    ; Test 60: Untraced raw stack ops PUSH.RAW, POP.RAW, LDR.RAW, STR.RAW,
    ; and ADJ.RSP in User mode, checking hardware bounds [rsp_base, rsp_limit),
    ; negative/positive slot offsets, RAW_MASK setting, and overflow/underflow
    ; traps.

    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, ovf_handler
    LI  r15, {TRAP_TABLE + 0x70 * 8}   ; TRAP_STACK_OVERFLOW
    STR r15, r14, 0
    LI  r14, udf_handler
    LI  r15, {TRAP_TABLE + 0x71 * 8}   ; TRAP_STACK_UNDERFLOW
    STR r15, r14, 0

    ; 4-slot raw stack: [0x3000, 0x3020), empty rsp = 0x3020
    LI  r1, 0x3000
    CTL.WR r1, r0, CTL_RSP_BASE
    LI  r1, 0x3020
    CTL.WR r1, r0, CTL_RSP_LIMIT
    CTL.WR r1, r0, CTL_RSP

    ; Drop to User mode
    LI  r1, 1
    CTL.WR r1, r0, CTL_PRIV_MODE

    ; Empty-stack underflow traps
    LI  r1, 0x55
    POP.RAW r1                         ; udf 1 (r1 unchanged)
    LDR.RAW r1, 0                      ; udf 2
    ADJ.RSP 1                          ; udf 3

    ; Fill all 4 slots (even values so RAW_MASK=1 comes from POP.RAW/LDR.RAW)
    LI  r2, 0x1110
    LI  r3, 0x2220
    LI  r4, 0x3330
    LI  r5, 0x4440
    PUSH.RAW r2                        ; [0x3018] = 0x1110
    PUSH.RAW r3                        ; [0x3010] = 0x2220
    PUSH.RAW r4                        ; [0x3008] = 0x3330
    PUSH.RAW r5                        ; [0x3000] = 0x4440, rsp = 0x3000

    ; Full-stack overflow & limit underflow traps
    PUSH.RAW r2                        ; ovf 1
    ADJ.RSP -1                         ; ovf 2
    LDR.RAW r1, -1                     ; ovf 3
    STR.RAW r2, 4                      ; udf 4 (slot 4 = 0x3020 == rsp_limit)

    ; Indexed LDR.RAW / STR.RAW with positive & negative offsets
    LDR.RAW r6, 0                      ; 0x4440, raw=1
    LDR.RAW r7, 3                      ; 0x1110, raw=1
    ADJ.RSP 2                          ; rsp = 0x3010
    LDR.RAW r8, -2                     ; [0x3000] = 0x4440, raw=1
    LDR.RAW r9, -1                     ; [0x3008] = 0x3330, raw=1
    LI  r10, 0x7770
    STR.RAW r10, -1                    ; [0x3008] = 0x7770
    ADJ.RSP -2                         ; rsp = 0x3000

    ; Pop all 4 slots back
    POP.RAW r11                        ; 0x4440, raw=1
    POP.RAW r12                        ; 0x7770, raw=1
    POP.RAW r13                        ; 0x2220, raw=1
    POP.RAW r14                        ; 0x1110, raw=1

    ; Check RAW_MASK bits 6,7,8,9,11,12,13,14 are all 1
    CTL.RD r15, r0, CTL_RAW_MASK
    LI  r23, 0x7BC0
    AND r15, r15, r23
    CTL.RD r16, r0, CTL_RSP            ; 0x3020
    POP.RAW r1                         ; udf 5
    HALT

ovf_handler:
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT

udf_handler:
    LI  r24, 1
    ADD r21, r21, r24
    ERET.NEXT
"""
    emit_test('60_raw_stack', source, {
        'r1': 0x55,
        'r6': 0x4440,
        'r7': 0x1110,
        'r8': 0x4440,
        'r9': 0x3330,
        'r11': 0x4440,
        'r12': 0x7770,
        'r13': 0x2220,
        'r14': 0x1110,
        'r15': 0x7BC0,      # bits 6,7,8,9,11,12,13,14 all 1
        'r16': 0x3020,      # rsp restored to rsp_limit
        'r20': 3,           # 3 TRAP_STACK_OVERFLOW
        'r21': 5,           # 5 TRAP_STACK_UNDERFLOW
    })


# ===========================================================================
# Test 61: Family 8 Capabilities (MKCAP, CHKCAP, NARROW, SEAL, UNSEAL,
#          and HDR_CAP_DESC write-immutability)
# ===========================================================================
def gen_test_61():
    cap_tmpl = make_header(HDR_CAP_DESC, 4, 0x55)
    obj_tmpl = make_header(0, 0, 0x33)
    # Allocation layout starting at NURSERY_BASE (0x7000):
    #   obj (6 fields = 56B):            0x7000..0x7037
    #   r11 MKCAP desc (40B):            0x7038..0x705F
    #   r18 MKCAP unwrap desc (40B):     0x7060..0x7087
    #   r12 seal_type=0x1234 cap (40B):  0x7088..0x70AF
    #   r13 seal_type=0x5678 cap (40B):  0x70B0..0x70D7
    #   r14 NARROW(r11) desc (40B):      0x70D8..0x70FF
    #   r19 NARROW(r10) desc (40B):      0x7100..0x7127
    #   r15 SEAL(r11, r12) desc (40B):   0x7128..0x714F
    #   r16 UNSEAL(r15, r12) desc (40B): 0x7150..0x7177
    obj_addr = NURSERY_BASE
    r11_desc = obj_addr + 56
    r18_desc = r11_desc + 40
    source = f"""\
    ; Test 61: Family 8 required capabilities — MKCAP (Supervisor only +
    ; 1-level unwrap + tmpl[4]), CHKCAP pass/fail, NARROW bounds shrink +
    ; #perm_clear + monotonic violation + unbounded header-size read,
    ; SEAL/UNSEAL with PERM_SEAL authority + opacity + wrong-type/unsealed
    ; traps, and HDR_CAP_DESC write-immutability.

    LI  sp, {STACK_TOP}
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, cap_handler
    LI  r15, {TRAP_TABLE + 0x60 * 8}   ; TRAP_CAPABILITY_VIOL
    STR r15, r14, 0
    LI  r14, priv_handler
    LI  r15, {TRAP_TABLE + 0x62 * 8}   ; TRAP_PRIVILEGE
    STR r15, r14, 0

    ; Install template 3 (shape 0x33) and template 4 (HDR_CAP_DESC shape 0x55)
    LI  r1, 3
    LI32 r2, {obj_tmpl}
    CTL.WR r2, r1, CTL_TEMPLATE
    LI  r1, 4
    LI32 r2, {cap_tmpl}
    CTL.WR r2, r1, CTL_TEMPLATE

    ; Allocate 6-field object r10 at 0x7000 and initialize fields 0..5 = 10..60
    ALLOC r10, 6, 3
    LI  r1, {tag_fixnum(10)}
    ST.FLD r10, r1, 0
    LI  r1, {tag_fixnum(20)}
    ST.FLD r10, r1, 1
    LI  r1, {tag_fixnum(30)}
    ST.FLD r10, r1, 2
    LI  r1, {tag_fixnum(40)}
    ST.FLD r10, r1, 3
    LI  r1, {tag_fixnum(50)}
    ST.FLD r10, r1, 4
    LI  r1, {tag_fixnum(60)}
    ST.FLD r10, r1, 5

    ; MKCAP r11 = slice [base=1, len=3], perms = PERM_R | PERM_W | PERM_STORE_REF
    LI  r1, 3
    LI  r2, 32
    SHL r1, r1, r2
    LI  r2, 1
    OR  r1, r1, r2                     ; bounds = (3 << 32) | 1
    LI  r2, PERM_R | PERM_W | PERM_STORE_REF
    MKCAP r11, r10, r1, r2

    ; Inspect r11 descriptor header (Word 0) and unwrapped target in nested MKCAP r18
    LI  r2, {r11_desc}
    LDR r1, r2, 0                      ; r1 = HDR_CAP_DESC(size=4, shape=0x55)
    LI  r3, 2
    LI  r4, 32
    SHL r3, r3, r4                     ; bounds = (2 << 32) | 0
    LI  r4, PERM_R
    MKCAP r18, r11, r3, r4             ; must unwrap r11 -> target_ref == r10
    LI  r2, {r18_desc}
    LDR r2, r2, 8                      ; r2 = unwrapped target_ref (== r10)

    ; Build unbounded ref to r11's descriptor (r17) to test HDR_CAP_DESC immutability
    LI  r17, {make_ref(r11_desc)}

    ; Build PERM_SEAL authority caps: r12 (type=0x1234), r13 (type=0x5678)
    LI  r3, 0x1234                     ; base=0x1234, len=0
    LI  r4, PERM_SEAL
    MKCAP r12, r10, r3, r4
    LI  r3, 0x5678
    MKCAP r13, r10, r3, r4

    ; Drop to User mode
    LI  r3, 1
    CTL.WR r3, r0, CTL_PRIV_MODE

    ; 1. User-mode MKCAP traps TRAP_PRIVILEGE
    MKCAP r3, r10, r3, r4              ; priv 1

    ; 2. Bounded LD via r11 (fields 1..3 of r10) + out-of-bounds trap
    LD.FLD r3, r11, 0                  ; field 1 -> 20
    LD.FLD r4, r11, 2                  ; field 3 -> 40
    LD.FLD r5, r11, 3                  ; cap 1: OOB (3 >= 3)

    ; 3. CHKCAP pass and fail
    CHKCAP r11, PERM_R | PERM_W | PERM_STORE_REF
    CHKCAP r11, PERM_X                 ; cap 2: missing PERM_X

    ; 4. NARROW r14 from r11: rel_base=1, new_len=2, perm_clear=PERM_W
    LI  r5, 2
    LI  r6, 32
    SHL r5, r5, r6
    LI  r6, 1
    OR  r5, r5, r6                     ; (2 << 32) | 1
    NARROW r14, r11, r5, PERM_W
    LD.FLD r5, r14, 0                  ; field 2 -> 30
    LD.FLD r6, r14, 1                  ; field 3 -> 40
    LD.FLD r7, r14, 2                  ; cap 3: OOB (2 >= 2)
    CHKCAP r14, PERM_R                 ; pass
    CHKCAP r14, PERM_W                 ; cap 4: PERM_W cleared
    LI  r7, {tag_fixnum(99)}
    ST.FLD r14, r7, 0                  ; cap 5: no PERM_W
    ; Monotonicity violation: rel_base=1, new_len=2 on len=2 -> 1+2 > 2
    LI  r7, 2
    LI  r8, 32
    SHL r7, r7, r8
    LI  r8, 1
    OR  r7, r7, r8
    NARROW r8, r14, r7                 ; cap 6: monotonic expand

    ; NARROW on unbounded ref r10 (size=6): [2, 6) succeeds, [3, 7) traps
    LI  r7, 4
    LI  r8, 32
    SHL r7, r7, r8
    LI  r8, 2
    OR  r7, r7, r8                     ; rel_base=2, new_len=4 (2+4 <= 6)
    NARROW r19, r10, r7
    LD.FLD r7, r19, 3                  ; field 5 -> 60
    LI  r8, 4
    LI  r9, 32
    SHL r8, r8, r9
    LI  r9, 3
    OR  r8, r8, r9                     ; rel_base=3, new_len=4 (3+4 > 6)
    NARROW r9, r10, r8                 ; cap 7: past header_size

    ; 5. SEAL / UNSEAL with PERM_SEAL authority
    SEAL r15, r11, r12                 ; seal r11 with type 0x1234
    SEAL r8, r11, r11                  ; cap 8: r11 lacks PERM_SEAL
    LI  r8, 0x1234
    SEAL r9, r11, r8                   ; cap 9: User cannot pass raw type
    ; Sealed r15 is opaque to LD, ST, TST.SHAPE, CHKCAP, NARROW, double-SEAL
    LD.FLD r8, r15, 0                  ; cap 10
    LI  r8, {tag_fixnum(77)}
    ST.FLD r15, r8, 0                  ; cap 11
    TST.SHAPE r8, r15, 0x33            ; cap 12
    CHKCAP r15, PERM_R                 ; cap 13
    LI  r8, 1
    LI  r9, 32
    SHL r8, r8, r9
    NARROW r9, r15, r8                 ; cap 14
    SEAL r9, r15, r12                  ; cap 15: already sealed
    ; UNSEAL traps: unsealed cap, wrong seal type
    UNSEAL r9, r11, r12                ; cap 16: not sealed
    UNSEAL r9, r15, r13                ; cap 17: type mismatch (0x5678 != 0x1234)
    ; Matching UNSEAL restores bounds & perms
    UNSEAL r16, r15, r12
    CHKCAP r16, PERM_R | PERM_W | PERM_STORE_REF
    LI  r8, {tag_fixnum(25)}
    ST.FLD r16, r8, 0                  ; writes field 1 of r10 = 25
    LD.FLD r8, r16, 0                  ; reads back 25
    TST.SHAPE r9, r16, 0x33            ; bounded TST.SHAPE -> T

    ; 6. HDR_CAP_DESC write-immutability (even through unbounded ref r17!)
    LI  r22, {tag_fixnum(0)}
    ST.FLD r17, r22, 0                 ; cap 18: ST into HDR_CAP_DESC
    ST.WB  r17, r22, 3                 ; cap 19: ST.WB into HDR_CAP_DESC

    ; Snapshot alloc count (counter 0) and alloc bytes (counter 1)
    .u32 {encode_i(Op.SYS_INFO, 22, 10, 0):#010x}
    .u32 {encode_i(Op.SYS_INFO, 23, 10, 1):#010x}
    HALT

cap_handler:
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT

priv_handler:
    LI  r24, 1
    ADD r21, r21, r24
    ERET.NEXT
"""
    emit_test('61_capabilities', source, {
        'r1': cap_tmpl,                 # HDR_CAP_DESC using tmpl[4] shape 0x55
        'r2': make_ref(obj_addr),       # MKCAP unwrapped nested bounded cap -> r10
        'r3': tag_fixnum(20),           # r11[0] == r10[1]
        'r4': tag_fixnum(40),           # r11[2] == r10[3]
        'r5': tag_fixnum(30),           # r14[0] == r10[2]
        'r6': tag_fixnum(40),           # r14[1] == r10[3]
        'r7': tag_fixnum(60),           # r19[3] == r10[5]
        'r8': tag_fixnum(25),           # UNSEAL restored write + read
        'r9': T,                        # bounded TST.SHAPE matched 0x33
        'r20': 19,                      # 19 TRAP_CAPABILITY_VIOL
        'r21': 1,                       # 1 TRAP_PRIVILEGE (User MKCAP)
        'r22': 9,                       # 1 ALLOC + 8 cap descs (4 MKCAP, 2 NARROW, 1 SEAL, 1 UNSEAL)
        'r23': 56 + 8 * 40,             # 56 + 320 = 376 bytes
    })


# ===========================================================================
# Test 62: Read-only propagation, PERM_STORE_REF, NARROW > 31, sealed PERM_X
#          CALL.CLOSURE entry transition, and User-mode bounded raw mem ops
# ===========================================================================
def gen_test_62():
    clos_tmpl = make_header(HDR_CLOSURE, 0, 1)
    vec_tmpl = make_header(HDR_VECTOR, 0, 2)
    source = f"""\
    ; Test 62: Transitive read-only propagation through LD / LD.CAR / LD.CDR
    ; (both fast-path unbounded and bounded caps with zero alloc),
    ; PERM_STORE_REF enforcement, NARROW + LD #0 indexing past field 31,
    ; sealed PERM_X CALL.CLOSURE entry transition, and User-mode bounded
    ; raw loads/stores (LDR/STR/LDW/STW/LDH/STH/LDB/STB).

    LI  sp, {STACK_TOP}
    LI  fp, {STACK_TOP}
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, cap_handler
    LI  r15, {TRAP_TABLE + 0x60 * 8}   ; TRAP_CAPABILITY_VIOL
    STR r15, r14, 0
    LI  r14, cons_handler
    LI  r15, {TRAP_TABLE + 0x06 * 8}   ; TRAP_NOT_CONS
    STR r15, r14, 0
    LI  r14, ic_handler
    LI  r15, {TRAP_TABLE + 0x20 * 8}   ; TRAP_IC_MISS
    STR r15, r14, 0

    ; Install closure (1) and vector (2) templates
    LI  r1, 1
    LI32 r2, {clos_tmpl}
    CTL.WR r2, r1, CTL_TEMPLATE
    LI  r1, 2
    LI32 r2, {vec_tmpl}
    CTL.WR r2, r1, CTL_TEMPLATE

    ; Build object graph:
    ;   C2 = cons(fixnum(7), nil)
    ;   C1 = 2-field obj, C1[0] = C2
    ;   C3 = 2-field obj, C3[0] = fixnum(33)
    ;   C3_cap = bounded RW+SR cap to C3 [0, 2)
    ;   P  = 2-field obj, P[0] = C1 (unbounded), P[1] = C3_cap (bounded)
    ;   L  = cons(C1, C3_cap)
    LI  r1, {tag_fixnum(7)}
    ALLOC.CONS r2, r1, r0              ; r2 = C2
    ALLOC r3, 2, 0                     ; r3 = C1
    ST.FLD r3, r2, 0                   ; C1[0] = C2
    ALLOC r4, 2, 0                     ; r4 = C3
    LI  r1, {tag_fixnum(33)}
    ST.FLD r4, r1, 0                   ; C3[0] = 33
    LI  r5, 2
    LI  r6, 32
    SHL r5, r5, r6                     ; bounds = (2 << 32) | 0
    LI  r6, PERM_R | PERM_W | PERM_STORE_REF
    MKCAP r7, r4, r5, r6               ; r7 = C3_cap (RW+SR)

    ALLOC r8, 2, 0                     ; r8 = P
    ST.FLD r8, r3, 0                   ; P[0] = C1
    ST.FLD r8, r7, 1                   ; P[1] = C3_cap
    ALLOC.CONS r9, r3, r7              ; r9 = L = cons(C1, C3_cap)

    ; Read-only bounded caps: r10 = RO_P, r11 = RO_L
    LI  r6, PERM_R
    MKCAP r10, r8, r5, r6              ; r10 = RO_P
    MKCAP r11, r9, r5, r6              ; r11 = RO_L

    ; NO_SR cap (r12): PERM_R | PERM_W (no PERM_STORE_REF) on C3
    LI  r6, PERM_R | PERM_W
    MKCAP r12, r4, r5, r6              ; r12 = NO_SR

    ; 40-element vector (r13): slot 0 = length, slots 1..40 = elems
    LI  r1, {tag_fixnum(40)}
    ALLOCV r13, r1, 2

    ; Closure for sealed PERM_X entry transition
    LI  r1, sealed_callee
    ALLOC.CLOSURE r14, r1, 0           ; r14 = closure
    LI  r5, 1
    LI  r6, 32
    SHL r5, r5, r6                     ; len = 1
    LI  r6, PERM_R | PERM_X
    MKCAP r15, r14, r5, r6             ; r15 = exec cap
    LI  r6, PERM_R
    MKCAP r16, r14, r5, r6             ; r16 = non-exec cap
    LI  r1, 0x42
    SEAL r15, r15, r1                  ; r15 = sealed WITH PERM_X
    SEAL r16, r16, r1                  ; r16 = sealed WITHOUT PERM_X

    ; Raw byte-slice cap (r17): 4-word raw buffer object, slice [base=8B, len=16B]
    ALLOC r18, 4, 0                    ; 32 bytes payload
    LI  r5, 16
    LI  r6, 32
    SHL r5, r5, r6
    LI  r6, 8
    OR  r5, r5, r6                     ; base=8, len=16
    LI  r6, PERM_R | PERM_W
    MKCAP r17, r18, r5, r6             ; r17 = bounded RW raw slice [8..24)
    LI  r6, PERM_R
    MKCAP r19, r18, r5, r6             ; r19 = bounded RO raw slice

    ; Drop to User mode!
    LI  r1, 1
    CTL.WR r1, r0, CTL_PRIV_MODE

    ; --- 1. Read-only propagation (unbounded + transitive + bounded) ---
    MOV r22, np                        ; snapshot np to prove ZERO alloc on RO LD
    LD.FLD r1, r10, 0                  ; r1 = C1' (fast-path RO: bits[63:61] = 001)
    LD.FLD r2, r1, 0                   ; r2 = C2' (transitive RO cons!)
    LD.CAR r3, r2                      ; r3 = fixnum(7) (read succeeds)
    ; Writes & CHKCAP PERM_W on C1' and C2' must trap
    LI  r4, {tag_fixnum(1)}
    ST.FLD r1, r4, 0                   ; cap 1
    ST.WB  r1, r4, 0                   ; cap 2
    CHKCAP r1, PERM_W                  ; cap 3
    ST.CAR r2, r4                      ; cap 4
    ; Bounded child C3' loaded from RO_P[1] has bit 62 cleared (zero alloc!)
    LD.FLD r4, r10, 1                  ; r4 = C3' (bounded, CAP_W=0)
    SUB r22, np, r22                   ; r22 == 0 (zero nursery bytes allocated!)
    LD.FLD r5, r4, 0                   ; r5 = fixnum(33) (read succeeds)
    LI  r6, {tag_fixnum(1)}
    ST.FLD r4, r6, 0                   ; cap 5 (bounded RO blocks ST)
    ST.WB  r4, r6, 0                   ; cap 6 (bounded RO blocks ST.WB)
    CHKCAP r4, PERM_W                  ; cap 7
    CHKCAP r4, PERM_STORE_REF          ; cap 8
    ; NARROW on RO-propagated bounded C3' must NOT resurrect PERM_W
    LI  r6, 1
    LI  r7, 32
    SHL r6, r6, r7
    NARROW r6, r4, r6
    LI  r7, {tag_fixnum(1)}
    ST.FLD r6, r7, 0                   ; cap 9
    ; LD.CAR / LD.CDR through RO_L propagate RO too
    LD.CAR r6, r11                     ; C1'' (fast-path RO)
    ST.FLD r6, r7, 0                   ; cap 10
    LD.CDR r6, r11                     ; C3'' (bounded RO)
    ST.FLD r6, r7, 0                   ; cap 11
    ; LD.CAR on bounded cap to non-cons (RO_P) -> TRAP_NOT_CONS (0x06)
    LD.CAR r6, r10                     ; cons 1

    ; --- 2. PERM_STORE_REF enforcement ---
    LI  r6, {tag_fixnum(44)}
    ST.FLD r12, r6, 1                  ; fixnum store allowed without PERM_STORE_REF
    LD.FLD r6, r12, 1                  ; r6 == tag_fixnum(44)
    ST.FLD r12, r10, 1                 ; cap 12: ref store blocked
    ST.WB  r12, r10, 1                 ; cap 13: ref store blocked

    ; --- 3. NARROW + LD #0 indexing past field 31 ---
    LI  r7, 4
    LI  r8, 32
    SHL r7, r7, r8
    LI  r8, 36
    OR  r7, r7, r8                     ; rel_base=36, new_len=4
    NARROW r8, r13, r7                 ; slice [36..40) of 41-slot vector
    LI  r7, {tag_fixnum(360)}
    ST.FLD r8, r7, 0                   ; writes slot 36
    LD.FLD r7, r8, 0                   ; r7 == tag_fixnum(360)

    ; --- 4. Sealed PERM_X CALL.CLOSURE & CALL.IC / TAILCALL.IC entry transition ---
    LI  r8, 0
    LD.FLD r9, r15, 0                  ; cap 14: sealed closure is opaque to LD
    CALL.CLOSURE r15                   ; succeeds -> sealed_callee sets r8 = 0x5EA1
    CALL.CLOSURE r16                   ; cap 15: sealed without PERM_X traps
    CALL.IC r15                        ; sealed WITH PERM_X passes cap check -> TRAP_IC_MISS (ic 1)
    CALL.IC r16                        ; cap 16: sealed without PERM_X traps CAP_VIOL
    TAILCALL.IC r16                    ; cap 17: sealed without PERM_X traps CAP_VIOL

    ; --- 5. User-mode bounded raw loads/stores ---
    LI  r9, 0x1234
    STR r17, r9, 0                     ; store 8B at offset 0 (in [0, 16))
    LDR r9, r17, 0                     ; r9 == 0x1234
    LI  r2, 0x5A
    STB r17, r2, 15                    ; byte 15 (15+1 <= 16)
    LDB r10, r17, 15                   ; r10 == 0x5A
    LI  r2, 0xBEEF
    STH r17, r2, 12                    ; halfword 12..13 (12+2 <= 16)
    LDH r11, r17, 12                   ; r11 == 0xBEEF
    LI32 r2, 0xCAFEBABE
    STW r17, r2, 8                     ; word 8..11 (8+4 <= 16)
    LDW r12, r17, 8                    ; r12 == 0xCAFEBABE
    ; Trap cases for User raw ops:
    LDB r2, r17, 16                    ; cap 18: OOB (16+1 > 16)
    LDH r2, r17, 15                    ; cap 19: OOB (15+2 > 16)
    LDR r2, r17, 12                    ; cap 20: OOB (12+8 > 16)
    LDB r2, r17, -1                    ; cap 21: negative offset
    LI  r2, 0x2000
    LDR r2, r2, 0                      ; cap 22: raw pointer in User mode
    LDR r2, r18, 0                     ; cap 23: unbounded ref in User mode
    STB r19, r2, 0                     ; cap 24: RO bounded cap blocks STB
    HALT

sealed_callee:
    LI  r8, 0x5EA1
    RET

cap_handler:
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT

cons_handler:
    LI  r24, 1
    ADD r21, r21, r24
    ERET.NEXT

ic_handler:
    LI  r24, 1
    ADD r23, r23, r24
    ERET.NEXT
"""
    emit_test('62_cap_ro_and_raw', source, {
        'r3': tag_fixnum(7),            # transitive RO LD.CAR succeeded
        'r5': tag_fixnum(33),           # bounded RO LD succeeded
        'r6': tag_fixnum(44),           # fixnum ST allowed without PERM_STORE_REF
        'r7': tag_fixnum(360),          # NARROW + LD #0 past field 31
        'r8': 0x5EA1,                   # sealed PERM_X CALL.CLOSURE executed
        'r9': 0x1234,                   # User bounded STR/LDR
        'r10': 0x5A,                    # User bounded STB/LDB
        'r11': 0xBEEF,                  # User bounded STH/LDH
        'r12': 0xCAFEBABE,              # User bounded STW/LDW
        'r20': 24,                      # 24 TRAP_CAPABILITY_VIOL
        'r21': 1,                       # 1 TRAP_NOT_CONS
        'r22': 0,                       # ZERO nursery bytes allocated on RO propagation!
        'r23': 1,                       # 1 TRAP_IC_MISS (sealed PERM_X passed cap check)
    })


# ===========================================================================
# Test 63: 2-Word Extended Object Header (hdr-sub = 11111, size = 0xFFFF)
# ===========================================================================
def gen_test_63():
    ext_addr = 0x7800  # at GEN_BOUNDARY_V (old-gen) so ST.WB card-marking is also tested!
    ext_w0 = make_header(HDR_EXTENDED, 0xFFFF, 0x777)
    ext_w1 = (70000 << 16) | (HDR_VECTOR << 3) | 7
    source = f"""\
    ; Test 63: 2-word extended object headers (hdr-sub = 11111, size = 0xFFFF,
    ; Word 1 actual_hdr_sub = HDR_VECTOR, extended_size = 70000).
    ; Verifies:
    ;   - TST.SHAPE checks Word 0 shape_id (0x777)
    ;   - LD / ST / ST.WB shift payload base from +8 to +16 without touching Word 1
    ;   - ST.WB marks card of the shifted payload word address
    ;   - NARROW reads 48-bit extended_size (70000) from Word 1
    ;   - User-mode bounded LDR / STR also shift payload base to +16

    LI  sp, {STACK_TOP}
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, cap_handler
    LI  r15, {TRAP_TABLE + 0x60 * 8}   ; TRAP_CAPABILITY_VIOL
    STR r15, r14, 0
    LI  r1, {CARD_TABLE}
    CTL.WR r1, r0, CTL_CARD_BASE
    LI  r1, {CARD_SHIFT}
    CTL.WR r1, r0, CTL_CARD_SHIFT
    LI  r1, {GEN_BOUNDARY_V}
    CTL.WR r1, r0, CTL_GEN_BOUNDARY

    ; Construct 2-word extended object at {ext_addr:#x} (old-gen)
    LI  r10, {ext_addr}
    LI32 r1, {ext_w0 & 0xFFFF_FFFF}
    LI32 r2, {(ext_w0 >> 32) & 0xFFFF_FFFF}
    LI  r3, 32
    SHL r2, r2, r3
    OR  r1, r1, r2
    STR r10, r1, 0                     ; Word 0: HDR_EXTENDED, size=0xFFFF, shape=0x777

    LI32 r1, {ext_w1 & 0xFFFF_FFFF}
    LI32 r2, {(ext_w1 >> 32) & 0xFFFF_FFFF}
    SHL r2, r2, r3
    OR  r1, r1, r2
    STR r10, r1, 8                     ; Word 1: actual=HDR_VECTOR, ext_size=70000

    LI32 r1, {tag_fixnum(69999)}
    STR r10, r1, 16                    ; payload[0] (+16) = length fixnum 69999
    LI  r1, {tag_fixnum(111)}
    STR r10, r1, 24                    ; payload[1] (+24) = 111
    LI  r1, {tag_fixnum(222)}
    STR r10, r1, 32                    ; payload[2] (+32) = 222

    ; Make general ref r11 to extended object
    LI  r11, {make_ref(ext_addr)}

    ; 1. TST.SHAPE matches Word 0 shape_id = 0x777
    TST.SHAPE r1, r11, 0x777           ; T

    ; 2. LD shifts payload base to +16
    LD.FLD r2, r11, 0                  ; [0x7810] = tag_fixnum(69999)
    LD.FLD r3, r11, 1                  ; [0x7818] = tag_fixnum(111)

    ; 3. ST shifts payload base to +16 and leaves Word 1 intact
    LI  r4, {tag_fixnum(333)}
    ST.FLD r11, r4, 2                  ; writes [0x7820]
    LDR r4, r10, 32                    ; verify raw mem[0x7820] == tag_fixnum(333)
    LDR r5, r10, 8                     ; verify Word 1 at [0x7808] untouched!

    ; 4. ST.WB stores young cons into payload[3] ([0x7828]) and fires card mark
    ALLOC.CONS r12, r0, r0
    ST.WB r11, r12, 3                  ; [0x7828] = r12, marks card (0x7828 >> 6 = 0x1E0)
    LDR r6, r10, 40                    ; verify [0x7828] == r12
    LI  r13, {CARD_TABLE + (ext_addr >> CARD_SHIFT)}
    LDB r7, r13, 0                     ; card dirty == 0xFF

    ; 5. NARROW on unbounded extended ref reads 48-bit extended_size = 70000
    LI  r13, 10
    LI  r14, 32
    SHL r13, r13, r14
    LI32 r14, 69990
    OR  r13, r13, r14                  ; rel_base=69990, new_len=10 (sum=70000 <= 70000)
    NARROW r15, r11, r13               ; succeeds!
    LI  r13, 11
    LI  r14, 32
    SHL r13, r13, r14
    LI32 r14, 69990
    OR  r13, r13, r14                  ; rel_base=69990, new_len=11 (sum=70001 > 70000)
    NARROW r16, r11, r13               ; cap 1: past 48-bit extended_size!

    ; Bounded LD through narrowed cap on extended object
    LI  r13, 2
    LI  r14, 32
    SHL r13, r13, r14
    LI  r14, 1
    OR  r13, r13, r14                  ; rel_base=1, new_len=2
    NARROW r16, r11, r13
    LD.FLD r8, r16, 0                  ; payload[1] (+24) = tag_fixnum(111)

    ; 6. User-mode bounded LDR/STR on extended object shifts payload base to +16
    LI  r13, 24
    LI  r14, 32
    SHL r13, r13, r14                  ; base=0, len=24 bytes
    LI  r14, PERM_R | PERM_W
    MKCAP r17, r11, r13, r14
    LI  r14, 1
    CTL.WR r14, r0, CTL_PRIV_MODE      ; drop to User mode
    LDR r9, r17, 0                     ; [0x7810] == tag_fixnum(69999)
    LI  r14, 0x4444
    STR r17, r14, 16                   ; writes [0x7820]
    LDR r18, r17, 16                   ; reads back 0x4444
    HALT

cap_handler:
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT
"""
    emit_test('63_extended_header', source, {
        'r1': T,                        # TST.SHAPE matched 0x777
        'r2': tag_fixnum(69999),        # LD #0 read payload[0] at +16
        'r3': tag_fixnum(111),          # LD #1 read payload[1] at +24
        'r4': tag_fixnum(333),          # ST #2 wrote payload[2] at +32
        'r5': ext_w1,                   # Word 1 at +8 untouched
        'r6': make_ref(NURSERY_BASE, cons=True),  # ST.WB wrote payload[3] at +40
        'r7': 0xFF,                     # card marked dirty
        'r8': tag_fixnum(111),          # bounded LD on extended object shifted +16
        'r9': tag_fixnum(69999),        # User-mode bounded LDR shifted +16
        'r18': 0x4444,                  # User-mode bounded STR/LDR at +16+16
        'r20': 1,                       # 1 TRAP_CAPABILITY_VIOL (NARROW 69990+11 > 70000)
    })


# ===========================================================================
# Test 64: Capability enforcement on CALL.REG, JR, CAS.TAGGED, and FAA
# ===========================================================================
def gen_test_64():
    ext_addr = 0x7800  # at GEN_BOUNDARY_V (old-gen)
    ext_w0 = make_header(HDR_EXTENDED, 0xFFFF, 0x777)
    ext_w1 = (70000 << 16) | (HDR_VECTOR << 3) | 7
    obj_tmpl = make_header(0, 0, 0x33)
    cap_tmpl = make_header(HDR_CAP_DESC, 4, 0x55)
    # Allocation layout starting at NURSERY_BASE (0x7000):
    #   obj (4 fields = 40B):            0x7000..0x7027
    #   young_cons (3 words = 24B):      0x7028..0x703F
    #   cap_rw_sr (40B):                 0x7040..0x7067  <-- known HDR_CAP_DESC address!
    obj_addr = NURSERY_BASE
    cons_addr = obj_addr + 40
    cap_desc_addr = cons_addr + 24
    source = f"""\
    ; Test 64: Capability enforcement on CALL.REG, JR, CAS.TAGGED, and FAA
    ; (lockstep RTL and C++):
    ;   - Supervisor raw-address CAS.TAGGED / FAA cannot mutate HDR_CAP_DESC
    ;   - User-mode CALL.REG / JR: raw PC -> TRAP_NOT_REF; non-ref, WO ref,
    ;     bounded without PERM_X, bounded len < 4, and sealed PERM_X ->
    ;     TRAP_CAPABILITY_VIOL (leaving sp/fp/lr untouched); valid PERM_X
    ;     bounded cap -> jumps to ref_address(target_ref) + base_offset
    ;   - User-mode CAS.TAGGED / FAA: raw/non-ref address, RO unbounded ref,
    ;     RO bounded cap, sealed RW cap, len=0 cap, CAS ref store without
    ;     PERM_STORE_REF, and HDR_CAP_DESC target -> TRAP_CAPABILITY_VIOL;
    ;     valid R+W(+STORE_REF) bounded caps succeed on normal and 2-word
    ;     extended-header objects (firing write barrier on old-gen ext ref).

    LI  sp, {STACK_TOP}
    LI  fp, {STACK_TOP}
    LI  lr, 0x1111
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, not_ref_handler
    LI  r15, {TRAP_TABLE + 0x05 * 8}   ; TRAP_NOT_REF
    STR r15, r14, 0
    LI  r14, cap_handler
    LI  r15, {TRAP_TABLE + 0x60 * 8}   ; TRAP_CAPABILITY_VIOL
    STR r15, r14, 0
    LI  r1, {CARD_TABLE}
    CTL.WR r1, r0, CTL_CARD_BASE
    LI  r1, {CARD_SHIFT}
    CTL.WR r1, r0, CTL_CARD_SHIFT
    LI  r1, {GEN_BOUNDARY_V}
    CTL.WR r1, r0, CTL_GEN_BOUNDARY

    ; Install templates 0 (cons), 3 (obj shape 0x33), 4 (HDR_CAP_DESC shape 0x55)
    LI  r1, 0
    LI  r2, 7
    CTL.WR r2, r1, CTL_TEMPLATE
    LI  r1, 3
    LI32 r2, {obj_tmpl}
    CTL.WR r2, r1, CTL_TEMPLATE
    LI  r1, 4
    LI32 r2, {cap_tmpl}
    CTL.WR r2, r1, CTL_TEMPLATE

    ; Allocate normal 4-field obj (0x7000) and young cons (0x7028)
    ALLOC r10, 4, 3
    LI  r1, {tag_fixnum(10)}
    ST.FLD r10, r1, 1                  ; obj[1] = fixnum(10)
    LI  r1, {tag_fixnum(20)}
    ST.FLD r10, r1, 2                  ; obj[2] = fixnum(20)
    ALLOC.CONS r11, r1, r0             ; r11 = young cons at 0x7028

    ; Allocate cap_rw_sr at {cap_desc_addr:#x}: obj[1..3), R|W|STORE_REF
    LI  r1, 2
    LI  r2, 32
    SHL r1, r1, r2
    LI  r2, 1
    OR  r1, r1, r2                     ; bounds = (2 << 32) | 1
    LI  r2, PERM_R | PERM_W | PERM_STORE_REF
    MKCAP r12, r10, r1, r2             ; r12 = cap_rw_sr (at {cap_desc_addr:#x})

    ; Supervisor raw-address CAS.TAGGED & FAA against HDR_CAP_DESC header must trap!
    LI  r1, {cap_desc_addr}
    LDR r2, r1, 0                      ; actual HDR_CAP_DESC header word
    LI  r3, {tag_fixnum(0)}
    CAS.TAGGED r4, r1, r2, r3          ; cap 1: raw CAS on HDR_CAP_DESC header
    LI  r3, {tag_fixnum(2)}
    FAA r4, r1, r3                     ; cap 2: raw FAA on HDR_CAP_DESC header
    LDR r4, r1, 0                      ; verify header intact (== cap_tmpl)

    ; Build extended-header old-gen object at {ext_addr:#x}
    LI  r1, {ext_addr}
    LI32 r2, {ext_w0 & 0xFFFF_FFFF}
    LI32 r3, {(ext_w0 >> 32) & 0xFFFF_FFFF}
    LI  r5, 32
    SHL r3, r3, r5
    OR  r2, r2, r3
    STR r1, r2, 0                      ; Word 0: HDR_EXTENDED
    LI32 r2, {ext_w1 & 0xFFFF_FFFF}
    LI32 r3, {(ext_w1 >> 32) & 0xFFFF_FFFF}
    SHL r3, r3, r5
    OR  r2, r2, r3
    STR r1, r2, 8                      ; Word 1: HDR_VECTOR, ext_size=70000
    LI  r2, {tag_fixnum(100)}
    STR r1, r2, 16                     ; payload[0] (+16) = 100
    LI  r2, {tag_fixnum(200)}
    STR r1, r2, 24                     ; payload[1] (+24) = 200
    ; Clear card byte for {ext_addr:#x}
    LI  r1, {CARD_TABLE + (ext_addr >> CARD_SHIFT)}
    LI  r2, 0
    STB r1, r2, 0

    ; Build atomic caps in a 8-slot holder object r13 so User mode can LD them!
    ;   holder[0] = cap_rw_nosr (obj[2], R|W without STORE_REF)
    ;   holder[1] = cap_ro_bnd  (obj[1], R only)
    ;   holder[2] = cap_sealed  (sealed R|W|SR)
    ;   holder[3] = cap_len0    (obj[1], len=0, R|W|SR)
    ;   holder[4] = cap_ext     (ext_obj[1], R|W|SR)
    ;   holder[5] = cap_desc_unbnd (unbounded ref to cap_desc_addr)
    ;   holder[6] = cap_to_capdesc (bounded R|W cap targeting cap_desc_unbnd)
    ;   holder[7] = ro_unbnd    (fast-path RO unbounded ref to obj)
    ALLOC r13, 8, 3
    ; holder[0]: cap_rw_nosr
    LI  r1, 1
    SHL r1, r1, r5
    LI  r2, 2
    OR  r1, r1, r2                     ; (1 << 32) | 2
    LI  r2, PERM_R | PERM_W
    MKCAP r3, r10, r1, r2
    ST.FLD r13, r3, 0
    ; holder[1]: cap_ro_bnd
    LI  r2, PERM_R
    MKCAP r3, r10, r1, r2
    ST.FLD r13, r3, 1
    ; holder[2]: cap_sealed
    LI  r2, 0x42
    SEAL r3, r12, r2
    ST.FLD r13, r3, 2
    ; holder[3]: cap_len0
    LI  r1, 1                          ; base=1, len=0
    LI  r2, PERM_R | PERM_W | PERM_STORE_REF
    MKCAP r3, r10, r1, r2
    ST.FLD r13, r3, 3
    ; holder[4]: cap_ext
    LI  r1, {make_ref(ext_addr)}
    LI  r2, 1
    SHL r2, r2, r5
    LI  r3, 1
    OR  r2, r2, r3                     ; base=1, len=1
    LI  r3, PERM_R | PERM_W | PERM_STORE_REF
    MKCAP r3, r1, r2, r3
    ST.FLD r13, r3, 4
    ; holder[5]: cap_desc_unbnd
    LI  r1, {make_ref(cap_desc_addr)}
    ST.FLD r13, r1, 5
    ; holder[6]: cap_to_capdesc
    LI  r2, 2
    SHL r2, r2, r5                     ; base=0, len=2
    LI  r3, PERM_R | PERM_W
    MKCAP r3, r1, r2, r3
    ST.FLD r13, r3, 6
    ; holder[7]: fast-path RO unbounded ref (CAP_R=1, CAP_W=0)
    LI  r1, 1
    LI  r2, 61
    SHL r1, r1, r2
    OR  r1, r10, r1
    ST.FLD r13, r1, 7

    ; Build code caps in a 6-slot holder object r14:
    ;   code_holder[0] = code_call_cap (PERM_X, base=0, len=32 -> call_target)
    ;   code_holder[1] = code_jr_cap   (PERM_X, base=jr_target-code_base, len=32)
    ;   code_holder[2] = code_no_x     (PERM_R, base=0, len=32)
    ;   code_holder[3] = code_short    (PERM_X, base=0, len=2)
    ;   code_holder[4] = code_sealed   (sealed PERM_X)
    ;   code_holder[5] = code_wo_unbnd (fast-path WO unbounded ref, no PERM_X)
    ALLOC r14, 6, 3
    LI  r6, code_base
    LI  r7, 1
    OR  r6, r6, r7                     ; r6 = make_ref(code_base)
    ; code_holder[0]: code_call_cap
    LI  r1, 32
    SHL r1, r1, r5                     ; (32 << 32) | 0
    LI  r2, PERM_X
    MKCAP r3, r6, r1, r2
    ST.FLD r14, r3, 0
    ; code_holder[1]: code_jr_cap
    LI  r2, jr_target
    LI  r3, code_base
    SUB r2, r2, r3                     ; base_offset = jr_target - code_base
    OR  r2, r1, r2                     ; (32 << 32) | base_offset
    LI  r3, PERM_X
    MKCAP r3, r6, r2, r3
    ST.FLD r14, r3, 1
    ; code_holder[2]: code_no_x
    LI  r2, PERM_R
    MKCAP r3, r6, r1, r2
    ST.FLD r14, r3, 2
    ; code_holder[3]: code_short (len=2 < 4)
    LI  r2, 2
    SHL r2, r2, r5
    LI  r3, PERM_X
    MKCAP r3, r6, r2, r3
    ST.FLD r14, r3, 3
    ; code_holder[4]: code_sealed (sealed PERM_X)
    LD.FLD r3, r14, 0
    LI  r2, 0x77
    SEAL r3, r3, r2
    ST.FLD r14, r3, 4
    ; code_holder[5]: code_wo_unbnd (CAP_W=1, CAP_R=0 -> WO, no PERM_X)
    LI  r1, 1
    LI  r2, 62
    SHL r1, r1, r2
    OR  r1, r6, r1
    ST.FLD r14, r1, 5

    ; Clear RAW_MASK on Supervisor-built holder/code regs and drop to User mode!
    CTL.WR r0, r0, CTL_RAW_MASK
    LI  r1, 1
    CTL.WR r1, r0, CTL_PRIV_MODE

    ; ===== Part A: User-mode CALL.REG and JR =====
    ; 1. Raw PC (RAW_MASK == 1) -> TRAP_NOT_REF
    LI  r15, 0x0101                    ; forged ref -> raw_mask[15] = 1
    CALL.REG r15                       ; not_ref 1
    JR r15                             ; not_ref 2
    ; 2. Tagged non-ref (fixnum) -> TRAP_CAPABILITY_VIOL
    LI  r15, {tag_fixnum(64)}
    CALL.REG r15                       ; cap 3
    JR r15                             ; cap 4
    ; 3. Fast-path WO unbounded ref (no PERM_X) -> TRAP_CAPABILITY_VIOL
    LD.FLD r15, r14, 5
    CALL.REG r15                       ; cap 5
    JR r15                             ; cap 6
    ; 4. Bounded cap without PERM_X -> TRAP_CAPABILITY_VIOL
    LD.FLD r15, r14, 2
    CALL.REG r15                       ; cap 7
    JR r15                             ; cap 8
    ; 5. Bounded cap with len < 4 -> TRAP_CAPABILITY_VIOL
    LD.FLD r15, r14, 3
    CALL.REG r15                       ; cap 9
    JR r15                             ; cap 10
    ; 6. Sealed PERM_X cap (opaque to CALL.REG / JR!) -> TRAP_CAPABILITY_VIOL
    LD.FLD r15, r14, 4
    CALL.REG r15                       ; cap 11
    JR r15                             ; cap 12

    ; Verify trapping CALL.REGs left sp, fp, lr completely untouched!
    MOV r16, sp
    MOV r17, fp
    MOV r18, lr

    ; 7. Valid bounded PERM_X CALL.REG succeeds and returns!
    LD.FLD r15, r14, 0
    CALL.REG r15                       ; sets r1 = 0xCA11 and RETs

    ; 8. Valid bounded PERM_X JR succeeds!
    LD.FLD r15, r14, 1
    JR r15                             ; jumps to jr_target -> sets r2 = 0x1234 -> after_jr
    LI  r2, 0xDEAD                     ; skipped

after_jr:
    ; ===== Part B: User-mode CAS.TAGGED and FAA =====
    LI  r5, {tag_fixnum(10)}
    LI  r6, {tag_fixnum(20)}
    LI  r7, {tag_fixnum(25)}
    LI  r8, {tag_fixnum(5)}
    ; 1. Tagged non-ref address -> TRAP_CAPABILITY_VIOL
    LI  r15, {tag_fixnum(0x1000)}
    CAS.TAGGED r3, r15, r5, r6         ; cap 13
    FAA r3, r15, r8                    ; cap 14
    ; 2. Fast-path RO unbounded ref -> TRAP_CAPABILITY_VIOL
    LD.FLD r15, r13, 7
    CAS.TAGGED r3, r15, r5, r6         ; cap 15
    FAA r3, r15, r8                    ; cap 16
    ; 3. RO bounded cap -> TRAP_CAPABILITY_VIOL
    LD.FLD r15, r13, 1
    CAS.TAGGED r3, r15, r5, r6         ; cap 17
    FAA r3, r15, r8                    ; cap 18
    ; 4. Sealed RW bounded cap -> TRAP_CAPABILITY_VIOL
    LD.FLD r15, r13, 2
    CAS.TAGGED r3, r15, r5, r6         ; cap 19
    FAA r3, r15, r8                    ; cap 20
    ; 5. len == 0 bounded cap -> TRAP_CAPABILITY_VIOL
    LD.FLD r15, r13, 3
    CAS.TAGGED r3, r15, r5, r6         ; cap 21
    FAA r3, r15, r8                    ; cap 22
    ; 6. CAS ref store without PERM_STORE_REF traps; fixnum store succeeds!
    LD.FLD r15, r13, 0                 ; cap_rw_nosr -> obj[2] (holds 20)
    CAS.TAGGED r3, r15, r6, r11        ; cap 23: ref store without STORE_REF
    CAS.TAGGED r3, r15, r6, r7         ; ok: fixnum 20 -> 25 (r3 = T)
    LD.FLD r9, r15, 0                  ; r9 = fixnum(25)
    ; 7. HDR_CAP_DESC target (unbounded & bounded) -> TRAP_CAPABILITY_VIOL
    LD.FLD r15, r13, 5                 ; cap_desc_unbnd
    CAS.TAGGED r19, r15, r5, r6        ; cap 24
    FAA r19, r15, r8                   ; cap 25
    LD.FLD r15, r13, 6                 ; cap_to_capdesc
    CAS.TAGGED r19, r15, r5, r6        ; cap 26
    FAA r19, r15, r8                   ; cap 27

    ; 8. Valid R+W+STORE_REF bounded cap on normal obj[1] (r12):
    FAA r5, r12, r8                    ; r5 = old fixnum(10), obj[1] becomes 15
    LI  r6, {tag_fixnum(15)}
    CAS.TAGGED r6, r12, r6, r11        ; r6 = T, obj[1] = young cons r11
    LD.FLD r7, r12, 0                  ; r7 = r11

    ; 9. Valid R+W+STORE_REF bounded cap on extended-header old-gen object:
    LD.FLD r15, r13, 4                 ; cap_ext -> ext_obj payload[1] at 0x7818
    LI  r8, {tag_fixnum(7)}
    FAA r8, r15, r8                    ; r8 = old fixnum(200), ext_obj[1] = 207
    LI  r19, {tag_fixnum(207)}
    CAS.TAGGED r19, r15, r19, r11      ; r19 = T, ext_obj[1] = r11 + fires card mark!
    LD.FLD r22, r15, 0                 ; r22 = r11
    ; Read CTR_BARRIER_FIRES (counter 2) to verify write barrier fired on ext_obj CAS
    .u32 {encode_i(Op.SYS_INFO, 23, 10, 2):#010x}
    HALT

    .align 8
code_base:
call_target:
    LI  r1, 0xCA11
    RET
    .align 8
jr_target:
    LI  r2, 0x1234
    BR  after_jr

cap_handler:
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT

not_ref_handler:
    LI  r24, 1
    ADD r21, r21, r24
    ERET.NEXT
"""
    emit_test('64_cap_calls_atomics', source, {
        'r1': 0xCA11,                             # valid bounded PERM_X CALL.REG
        'r2': 0x1234,                             # valid bounded PERM_X JR
        'r3': T,                                  # fixnum CAS without STORE_REF succeeded
        'r4': cap_tmpl,                           # HDR_CAP_DESC header untouched by raw CAS/FAA
        'r5': tag_fixnum(10),                     # bounded FAA old value on normal obj[1]
        'r6': T,                                  # bounded CAS ref store on normal obj[1]
        'r7': make_ref(cons_addr, cons=True),     # normal obj[1] holds young cons
        'r8': tag_fixnum(200),                    # bounded FAA old value on ext_obj[1]
        'r9': tag_fixnum(25),                     # obj[2] updated to 25
        'r16': STACK_TOP,                         # sp untouched by trapping CALL.REG
        'r17': STACK_TOP,                         # fp untouched by trapping CALL.REG
        'r18': 0x1111,                            # lr untouched by trapping CALL.REG
        'r19': T,                                 # bounded CAS ref store on ext_obj[1]
        'r20': 27,                                # 27 TRAP_CAPABILITY_VIOL
        'r21': 2,                                 # 2 TRAP_NOT_REF
        'r22': make_ref(cons_addr, cons=True),    # ext_obj[1] holds young cons
        'r23': 1,                                 # 1 barrier fire on old-gen ext_obj CAS
    })


def gen_test_65():
    """Shared signed 64x64->128 multiplier (MUL + MUL.FIX) and 64-entry
    2-way set-associative SRAM IC table (CALL.IC hit/miss, same-set 2-way
    occupancy, in-place target update, TAILCALL.IC hit, IC perf counters).
    Matches both Verilator RTL and the C++ chiplet model bit-for-bit."""
    def counter(rd, cid):
        return f"    .u32 {encode_i(Op.SYS_INFO, rd, 10, cid):#010x}"

    # 0x4000_0000 = 2^30 (tagged = 0x8000_0000)
    # 0x1_0000_0000 = 2^32 (tagged = 0x2_0000_0000)
    # (2^30) * (2^30) = 2^60 -> fits fixnum (tagged 0x2000_0000_0000_0000)
    # (2^30) * (2^32) = 2^62 -> overflows signed 63-bit fixnum!
    # (-2^30) * (2^32) = -2^62 = MIN_FIXNUM -> fits fixnum (0x8000_0000_0000_0000)
    # (-2^30) * (-2^32) = +2^62 -> overflows signed 63-bit fixnum!
    source = f"""
    LI  sp, {STACK_TOP}
    LI  fp, 0
    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {TRAP_TABLE}
    TRAP 0x90

    ; Install trap handlers: TRAP_FIXNUM_OVERFLOW (0x02), TRAP_IC_MISS (0x20)
    LI  r14, ovf_handler
    LI  r15, {TRAP_TABLE + 0x02 * 8}
    STR r15, r14, 0
    LI  r14, ic_miss_handler
    LI  r15, {TRAP_TABLE + 0x20 * 8}
    STR r15, r14, 0

    ; Counters: r21 = ovf traps, r22 = ic miss traps, r20 = dispatch accumulator
    LI  r20, 0
    LI  r21, 0
    LI  r22, 0

    ; Templates: 1 -> shape 1, 2 -> shape 33 (same 5-bit set index as shape 1)
    LI  r1, 1
    LI32 r2, {make_header(0, 0, 1)}
    TRAP 0x91
    LI  r1, 2
    LI32 r2, {make_header(0, 0, 33)}
    TRAP 0x91

    ALLOC r10, 1, 1             ; obj_s1  (shape 1)
    ALLOC r11, 1, 2             ; obj_s33 (shape 33 -> same set as shape 1)

    ; --- Part 1: Shared 64x64->128 signed multiplier (raw MUL) ---
    ; r1 = (-1) * (-1) = 1
    LI  r8, -1
    MUL r1, r8, r8

    ; r2 = 0x8000_0000_0000_0000 * 3 = 0x8000_0000_0000_0000
    LI  r8, 1
    LI  r9, 63
    SHL r8, r8, r9
    LI  r9, 3
    MUL r2, r8, r9

    ; r3 = 0x0000_0001_0000_0003 * 0x0000_0002_0000_0005 = 0x0000_000B_0000_000F
    LI  r8, 1
    LI  r9, 32
    SHL r8, r8, r9
    LI  r9, 3
    OR  r8, r8, r9
    LI  r9, 2
    LI  r12, 32
    SHL r9, r9, r12
    LI  r12, 5
    OR  r9, r9, r12
    MUL r3, r8, r9

    ; --- Part 2: Shared 64x64->128 signed multiplier (tagged MUL.FIX) ---
    ; r4 = tag(-7) * tag(9) = tag(-63)
    LI  r8, -14
    LI  r9, 18
    MUL.FIX r4, r8, r9

    ; r5 = tag(2^30) * tag(2^30) = tag(2^60) (no overflow)
    LI  r8, 1
    LI  r9, 31
    SHL r8, r8, r9              ; tag(2^30) = 2^31
    MUL.FIX r5, r8, r8

    ; r6 = tag(-2^30) * tag(2^32) = tag(-2^62) = 0x8000_0000_0000_0000 (MIN_FIXNUM, no overflow)
    LI  r9, 0
    SUB r12, r9, r8             ; tag(-2^30) = -2^31
    LI  r14, 1
    LI  r15, 33
    SHL r14, r14, r15           ; tag(2^32) = 2^33
    MUL.FIX r6, r12, r14

    ; Overflow 1: tag(2^30) * tag(2^32) = +2^62 -> TRAP_FIXNUM_OVERFLOW
    MUL.FIX r7, r8, r14

    ; Overflow 2: tag(-2^30) * tag(-2^32) = +2^62 -> TRAP_FIXNUM_OVERFLOW
    SUB r15, r9, r14            ; tag(-2^32) = -2^33
    MUL.FIX r7, r12, r15

    ; --- Part 3: 2-way SRAM IC table (CALL.IC, IC.INSTALL, TAILCALL.IC) ---
    ; First CALL.IC on shape 1 misses (miss #1 -> handler ERET.NEXT)
    MOV r13, r10
    CALL.DIRECT call_helper

    ; Install BOTH shape 1 and shape 33 at call_site_b (same 2-way set)
    LI  r14, call_site_b
    LI  r15, target_s1
    IC.INSTALL r14, r10, r15
    LI  r15, target_s33
    IC.INSTALL r14, r11, r15

    ; Both ways hit without evicting each other
    MOV r13, r10
    CALL.DIRECT call_helper     ; hit #1 -> r20 += 10
    MOV r13, r11
    CALL.DIRECT call_helper     ; hit #2 -> r20 += 33
    MOV r13, r10
    CALL.DIRECT call_helper     ; hit #3 -> r20 += 10

    ; In-place update of (call_site_b, shape 1) -> target_s1_v2 (+100)
    LI  r14, call_site_b
    LI  r15, target_s1_v2
    IC.INSTALL r14, r10, r15

    ; Updated way hits new target; peer way (shape 33) stays resident
    MOV r13, r10
    CALL.DIRECT call_helper     ; hit #4 -> r20 += 100
    MOV r13, r11
    CALL.DIRECT call_helper     ; hit #5 -> r20 += 33

    ; TAILCALL.IC hit test: install (tail_site, shape 1) -> target_tail (+500)
    LI  r14, tail_site
    LI  r15, target_tail
    IC.INSTALL r14, r10, r15
    MOV r13, r10
    CALL.DIRECT tail_helper     ; hit #6 -> r20 += 500

    ; Read IC perf counters: r23 = CTR_IC_HITS (4), r24 = CTR_IC_MISSES (5)
{counter(23, 4)}
{counter(24, 5)}
    HALT

call_helper:
call_site_b:
    CALL.IC r13
    RET

tail_helper:
tail_site:
    TAILCALL.IC r13

target_s1:
    LI  r7, 10
    ADD r20, r20, r7
    RET

target_s33:
    LI  r7, 33
    ADD r20, r20, r7
    RET

target_s1_v2:
    LI  r7, 100
    ADD r20, r20, r7
    RET

target_tail:
    LI  r7, 500
    ADD r20, r20, r7
    RET

ovf_handler:
    LI  r7, 1
    ADD r21, r21, r7
    ERET.NEXT

ic_miss_handler:
    LI  r7, 1
    ADD r22, r22, r7
    ERET.NEXT
"""
    emit_test('65_ic_sram_and_mul', source, {
        'r1': 1,                                  # (-1) * (-1) == 1
        'r2': 0x8000000000000000,                 # (1<<63) * 3 == 1<<63
        'r3': 0x0000000B0000000F,                 # 64-bit cross-word raw MUL
        'r4': tag_fixnum(-63) & 0xFFFFFFFFFFFFFFFF,  # tag(-7) * tag(9) == tag(-63)
        'r5': tag_fixnum(1 << 60),                # tag(2^30) * tag(2^30) == tag(2^60)
        'r6': 0x8000000000000000,                 # MIN_FIXNUM exact (no overflow)
        'r20': 10 + 33 + 10 + 100 + 33 + 500,     # 686 from all 6 IC hits
        'r21': 2,                                 # 2 MUL.FIX overflow traps
        'r22': 1,                                 # 1 CALL.IC miss trap
        'r23': 6,                                 # 6 CTR_IC_HITS
        'r24': 1,                                 # 1 CTR_IC_MISSES
    })


# ===========================================================================
# Test 66: Message queue full (512 entries) -> 513th SEND traps TRAP_QUEUE_FULL
# (docs/test_gap_ideas.md P1-2)
# ===========================================================================
def gen_test_66():
    # Sum of tag_fixnum(1..512) = sum(2*k for k=1..512) = 512 * 513 = 262656
    expected_sum = 512 * 513
    source = f"""\
    ; Test 66: Fill local queue 0 with 512 words, verify 513th SEND traps
    ; TRAP_QUEUE_FULL (0x30), then drain all 512 words in FIFO order.

    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, qfull_handler
    LI  r15, {TRAP_TABLE + 0x30 * 8}   ; TRAP_QUEUE_FULL
    STR r15, r14, 0

    LI  r1, 0                          ; qdesc: tile 0, queue 0 (fixnum 0)
    LI  r2, 1                          ; counter 1..512
    LI  r3, 513                        ; loop limit
    LI  r10, 2                         ; fixnum(1) step
    LI  r11, 2                         ; current value = tag_fixnum(1)

fill_loop:
    SEND r1, r11
    ADD r11, r11, r10
    LI  r12, 1
    ADD r2, r2, r12
    SUB r13, r3, r2
    BR.EQ r13, fill_done
    BR  fill_loop

fill_done:
    ; 513th SEND must trap TRAP_QUEUE_FULL (0x30)
    LI  r4, 0x998
    SEND r1, r4

    ; Drain all 512 words in exact FIFO order
    LI  r2, 1
    LI  r11, 2                         ; expected value = tag_fixnum(1)
    LI  r6, 0                          ; sum
    LI  r22, 0                         ; mismatch counter

drain_loop:
    RECV r5, r1
    ADD r6, r6, r5
    SUB r13, r5, r11
    BR.EQ r13, order_ok
    LI  r12, 1
    ADD r22, r22, r12
order_ok:
    ADD r11, r11, r10
    LI  r12, 1
    ADD r2, r2, r12
    SUB r13, r3, r2
    BR.EQ r13, drain_done
    BR  drain_loop

drain_done:
    ; Queue must now be empty -> TRY.RECV returns NIL, NIL
    TRY.RECV r7, r8, r1
    HALT

qfull_handler:
    TRAP.CAUSE r21
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT
"""
    emit_test('66_queue_full', source, {
        'r6': expected_sum,
        'r7': NIL,
        'r8': NIL,
        'r20': 1,        # 513th SEND trapped once
        'r21': 0x30,     # TRAP_QUEUE_FULL
        'r22': 0,        # zero FIFO ordering mismatches across 512 words
    })


# ===========================================================================
# Test 67: ERET and ERET.NEXT outside a trap handler trap TRAP_UNIMPLEMENTED
# (docs/test_gap_ideas.md P2-5)
# ===========================================================================
def gen_test_67():
    source = f"""\
    ; Test 67: Executing ERET or ERET.NEXT when in_trap == 0 traps
    ; TRAP_UNIMPLEMENTED (0x7E) with TRAP.PC equal to the faulting ERET's PC.

    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, unimpl_handler
    LI  r15, {TRAP_TABLE + 0x7E * 8}   ; TRAP_UNIMPLEMENTED
    STR r15, r14, 0

    LI  r20, 0
    LI  r1, 0
    LI  r2, 0

eret_fault:
    ERET                               ; trap #1 at PC = eret_fault
eret_next_fault:
    ERET.NEXT                          ; trap #2 at PC = eret_next_fault

    ; Verify captured TRAP.PC values match the exact instruction labels
    LI  r3, eret_fault
    LI  r4, eret_next_fault
    SUB r5, r1, r3                     ; 0 if trap #1 PC matched eret_fault
    SUB r6, r2, r4                     ; 0 if trap #2 PC matched eret_next_fault
    HALT

unimpl_handler:
    TRAP.CAUSE r22
    TRAP.PC r23
    BR.EQ r20, save_first
    MOV r2, r23
    BR  bump_cnt
save_first:
    MOV r1, r23
bump_cnt:
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT
"""
    emit_test('67_eret_outside_trap', source, {
        'r5': 0,
        'r6': 0,
        'r20': 2,
        'r22': 0x7E,
    })


# ===========================================================================
# Test 68: Zero trap vector entry halts cleanly with trap cause/PC standing
# (docs/test_gap_ideas.md P2-6)
# ===========================================================================
def gen_test_68():
    source = f"""\
    ; Test 68: Trapping through a trap table whose selected vector entry is 0
    ; halts cleanly without running post-trap instructions.

    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE      ; entry 0x03 left 0
    LI  r1, 0x1111
    LI  r2, 0
    BR  do_fault

    .org 0x40
do_fault:
    DIV r2, r1, r0                     ; TRAP_DIVIDE_BY_ZERO at PC = 0x40
    LI  r1, 0x7777                     ; must never execute
    HALT
"""
    emit_test('68_zero_trap_halt', source, {
        'r1': 0x1111,
        'r2': 0,
        'stop_trap': 0x03,
        'trap_cause': 0x03,
        'trap_pc': 0x40,
    })


# ===========================================================================
# Test 69: CMP.TAGGED identity comparison and tag mismatch trapping
# (docs/test_gap_ideas.md P2-12)
# ===========================================================================
def gen_test_69():
    cons_hdr = make_header(1, 0, 0)    # HDR_CONS = 1
    vec_hdr  = make_header(3, 0, 0)    # HDR_VECTOR = 3
    source = f"""\
    ; Test 69: CMP.TAGGED on same-tag specials/refs (equal -> 0, unequal -> +2)
    ; and incompatible primary tags (cons-ref vs general-ref, fixnum vs special,
    ; general-ref vs fixnum -> TRAP_TYPE_MISMATCH 0x04).

    LI  np, {NURSERY_BASE}
    LI  nl, {NURSERY_LIMIT}
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, type_handler
    LI  r15, {TRAP_TABLE + 0x04 * 8}   ; TRAP_TYPE_MISMATCH
    STR r15, r14, 0

    LI  r1, 0
    LI32 r2, {cons_hdr}
    CTL.WR r2, r1, CTL_TEMPLATE
    LI  r1, 1
    LI32 r2, {vec_hdr}
    CTL.WR r2, r1, CTL_TEMPLATE

    ALLOC r10, 2, 1                    ; general ref #1 (tag 001)
    ALLOC r11, 2, 1                    ; general ref #2 (tag 001)
    ALLOC.CONS r12, r0, r0             ; cons ref (tag 011)
    LI  r13, {NIL}                     ; special NIL (tag 101)
    LI  r14, {T}                       ; special T   (tag 101)
    LI  r15, {tag_fixnum(7)}           ; fixnum 7    (tag 0)

    ; Same-tag identity comparisons
    CMP r1, r13, r13                   ; NIL vs NIL -> 0
    CMP r2, r13, r14                   ; NIL vs T   -> tag_fixnum(1) = 2
    CMP r3, r10, r10                   ; ref1 vs ref1 -> 0
    CMP r4, r10, r11                   ; ref1 vs ref2 -> tag_fixnum(1) = 2
    CMP r5, r12, r12                   ; cons vs cons -> 0

    ; Mismatched primary tags trap TRAP_TYPE_MISMATCH (0x04), r6 untouched
    LI  r6, 0x55
    CMP r6, r12, r10                   ; cons (011) vs general ref (001) -> trap 1
    CMP r6, r10, r12                   ; general ref (001) vs cons (011) -> trap 2
    CMP r6, r15, r13                   ; fixnum vs NIL -> trap 3
    CMP r6, r10, r15                   ; general ref vs fixnum -> trap 4
    HALT

type_handler:
    TRAP.CAUSE r21
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT
"""
    emit_test('69_cmp_tagged_types', source, {
        'r1': 0,
        'r2': tag_fixnum(1),
        'r3': 0,
        'r4': tag_fixnum(1),
        'r5': 0,
        'r6': 0x55,
        'r20': 4,
        'r21': 0x04,
    })


# ===========================================================================
# Test 70: CTL_ICACHE_FLUSH (0x0E) invalidates cached instruction lines
# (docs/test_gap_ideas.md P0-3)
# ===========================================================================
def gen_test_70():
    patched_insn = encode_i(Op.LI, 1, 0, 222)
    source = f"""\
    ; Test 70: Call a routine to cache its 64-byte line in lm1_icache, patch
    ; its instruction word in SRAM via STW, flush the I-cache via Supervisor
    ; CTL.WR CTL_ICACHE_FLUSH (0x0E), re-call to observe the patched result,
    ; and verify User-mode CTL.RD/CTL.WR on 0x0E trap TRAP_PRIVILEGE.

    LI  sp, {STACK_TOP}
    LI  fp, {STACK_TOP}
    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, priv_handler
    LI  r15, {TRAP_TABLE + 0x62 * 8}   ; TRAP_PRIVILEGE
    STR r15, r14, 0

    ; 1. First call warms lm1_icache with patch_target's 64-byte line
    CALL.DIRECT patch_target
    MOV r2, r1                         ; r2 = 111

    ; 2. Overwrite first instruction of patch_target (at 0x400) with LI r1, 222
    LI  r10, patch_target
    LI32 r11, {patched_insn}
    STW r10, r11, 0

    ; 3. Supervisor CTL.RD returns 0; Supervisor CTL.WR flushes I-cache
    LI  r5, 0x77
    CTL.RD r5, r0, CTL_ICACHE_FLUSH    ; r5 = 0
    CTL.WR r0, r0, CTL_ICACHE_FLUSH    ; invalidate all 128 I-cache lines

    ; 4. Re-call patch_target -> must refill from SRAM and observe 222
    CALL.DIRECT patch_target
    MOV r3, r1                         ; r3 = 222

    ; 5. Drop to User mode: both CTL.RD and CTL.WR on 0x0E trap TRAP_PRIVILEGE
    LI  r12, 1
    CTL.WR r12, r0, CTL_PRIV_MODE
    LI  r6, 0x66
    CTL.RD r6, r0, CTL_ICACHE_FLUSH    ; priv trap 1 (r6 untouched)
    CTL.WR r0, r0, CTL_ICACHE_FLUSH    ; priv trap 2
    HALT

priv_handler:
    LI  r24, 1
    ADD r20, r20, r24
    ERET.NEXT

    .org 0x400
patch_target:
    LI  r1, 111
    RET
"""
    emit_test('70_icache_flush', source, {
        'r2': 111,
        'r3': 222,
        'r5': 0,
        'r6': 0x66,
        'r20': 2,
    })


# ===========================================================================
# Test 71: Fail-closed double-trap halt preserves original trap_pc/trap_cause
# (docs/test_gap_ideas.md P2-4)
# ===========================================================================
def gen_test_71():
    source = f"""\
    ; Test 71: Trigger a second fault inside an active trap handler (in_trap=1)
    ; with valid handlers installed for both causes. Hardware must halt
    ; fail-closed without entering the second handler and preserve the original
    ; trap_pc (0x60) and trap_cause (0x01).

    LI  r1, {TRAP_TABLE}
    CTL.WR r1, r0, CTL_TRAP_TABLE
    LI  r14, handler_1
    LI  r15, {TRAP_TABLE + 0x01 * 8}   ; TRAP_NOT_FIXNUM
    STR r15, r14, 0
    LI  r14, div_handler
    LI  r15, {TRAP_TABLE + 0x03 * 8}   ; TRAP_DIVIDE_BY_ZERO
    STR r15, r14, 0

    LI  r1, 0x1111                     ; odd -> non-fixnum
    LI  r2, 0
    LI  r4, 0
    LI  r5, {tag_fixnum(5)}
    BR  first_fault

    .org 0x60
first_fault:
    ADD.FIX r6, r1, r5                 ; TRAP_NOT_FIXNUM at PC = 0x60
    LI  r1, 0x7777                     ; must never execute
    HALT

handler_1:
    LI  r2, 0x2222
    DIV r3, r1, r0                     ; nested TRAP_DIVIDE_BY_ZERO -> double-trap halt!
    LI  r2, 0x7777                     ; must never execute
    HALT

div_handler:
    LI  r4, 0x4444                     ; must NEVER be entered
    HALT
"""
    emit_test('71_double_trap_halt', source, {
        'r1': 0x1111,
        'r2': 0x2222,
        'r4': 0,
        'stop_trap': 0x03,
        'trap_cause': 0x01,
        'trap_pc': 0x60,
    })


# ===========================================================================
# Main
# ===========================================================================

if __name__ == '__main__':
    os.makedirs(TB_DIR, exist_ok=True)
    print("Generating gap tests...")
    gen_test_30()
    gen_test_31()
    gen_test_32()
    gen_test_33()
    gen_test_34()
    gen_test_35()
    gen_test_36()
    gen_test_37()
    gen_test_38()
    gen_test_39()
    gen_test_40()
    gen_test_41()
    gen_test_42()
    gen_test_45()
    gen_test_46()
    gen_test_47()
    gen_test_48()
    gen_test_49()
    gen_test_50()
    gen_test_51()
    gen_test_52()
    gen_test_53()
    gen_test_54()
    gen_test_55()
    gen_test_56()
    gen_test_57()
    gen_test_58()
    gen_test_59()
    gen_test_60()
    gen_test_61()
    gen_test_62()
    gen_test_63()
    gen_test_64()
    gen_test_65()
    gen_test_66()
    gen_test_67()
    gen_test_68()
    gen_test_69()
    gen_test_70()
    gen_test_71()
    print("Done. All gap tests generated.")
