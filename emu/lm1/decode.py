# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""LM-1 instruction decoder.

Decodes a 32-bit instruction word into an Instruction namedtuple.
Encoding follows spec/07-encoding.md.
"""

from __future__ import annotations
from dataclasses import dataclass
from enum import IntEnum

# ---------------------------------------------------------------------------
# Opcode constants  (bits 31:26, 6 bits)
# ---------------------------------------------------------------------------

class Op(IntEnum):
    # Family 1 — Tagged Arithmetic & Type Tests
    TST           = 0b000000  # 0
    TST_SHAPE     = 0b000001  # 1
    ARITH_FIX     = 0b000010  # 2   (func selects ADD/SUB/MUL/DIV)
    ADD_FIX_IMM   = 0b000011  # 3
    CMP_TAGGED    = 0b000100  # 4   (func=0 CMP, func=1 EQ)

    # Sub-word memory access & tagged/raw conversion
    LDW           = 0b000101  # 5   32-bit load (zero-extended)
    STW           = 0b000110  # 6   32-bit store
    FIX_CONV      = 0b000111  # 7   FIX.TAG / FIX.UNTAG / MOV

    # Family 2 — Allocation
    ALLOC         = 0b001000  # 8
    ALLOC_CONS    = 0b001001  # 9
    ALLOCV        = 0b001010  # 10
    ALLOC_CLOSURE = 0b001011  # 11

    # Hardware control registers & untraced raw stack
    CTL_RD        = 0b001100  # 12  CTL.RD Rd, Rs_idx, #ctl_id
    CTL_WR        = 0b001101  # 13  CTL.WR Rs_val, Rs_idx, #ctl_id
    LDR_RAW       = 0b001110  # 14  LDR.RAW Rd, #slot
    STR_RAW       = 0b001111  # 15  STR.RAW Rs, #slot

    # Family 3 — Field Access
    LD            = 0b010000  # 16
    LD_CAR_CDR    = 0b010001  # 17  (imm16 selects car=0 / cdr=1)
    ST            = 0b010010  # 18
    ST_WB         = 0b010011  # 19
    ST_CAR_CDR    = 0b010100  # 20  (field selects car=0 / cdr=1)

    # Family 8 — Capability Mode (REQUIRED)
    CAP           = 0b010101  # 21  MKCAP / CHKCAP / NARROW / SEAL / UNSEAL

    # Untraced raw stack pointer adjust
    ADJ_RSP       = 0b010110  # 22  ADJ.RSP #slots

    # Family 4 — Dispatch, beyond its own opcode range
    CALL_REG      = 0b010111  # 23  call to the address in a register

    # Family 4 — Dispatch
    CALL_IC       = 0b011000  # 24
    IC_INSTALL    = 0b011001  # 25
    CALL_DIRECT   = 0b011010  # 26
    CALL_CLOSURE  = 0b011011  # 27
    RET           = 0b011100  # 28
    TAILCALL_IC   = 0b011101  # 29
    TAILCALL_DIR  = 0b011110  # 30
    JR            = 0b011111  # 31  Jump Register (absolute jump to Rs1)

    # Family 5 — Prefetch (no-ops in emulator)
    PREFETCH_REF  = 0b100000  # 32
    PREFETCH_FLD  = 0b100001  # 33
    PREFETCH_CDR  = 0b100010  # 34
    GATHER_PRE    = 0b100011  # 35

    # Family 6 — Concurrency
    SEND          = 0b100100  # 36
    RECV          = 0b100101  # 37
    CAS_TAGGED    = 0b100110  # 38
    FAA_FENCE     = 0b100111  # 39  (func distinguishes FAA vs FENCE.GC)

    # Family 7 — Region / Bulk
    ENQ_SCAN      = 0b101000  # 40
    ENQ_COPY      = 0b101001  # 41
    ENQ_FIXUP     = 0b101010  # 42
    ENQ_COMPACT   = 0b101011  # 43

    # Scalar — Supplementary
    LDB           = 0b101100  # 44  byte load (zero-extended)
    STB           = 0b101101  # 45  byte store
    LDH           = 0b101110  # 46  halfword load (zero-extended)
    STH           = 0b101111  # 47  halfword store
    ARITH_RAW     = 0b110000  # 48  (func: ADD=0,SUB=1,MUL=2,DIV=3,MOD=4)
    BITWISE       = 0b110001  # 49  (func: AND=0,OR=1,XOR=2,SHL=3,SHR=4,ASR=5,NOT=6)
    LDR           = 0b110010  # 50
    STR           = 0b110011  # 51
    BR            = 0b110100  # 52  (unconditional)
    BR_COND       = 0b110101  # 53  (Rs2/func encodes condition)
    PUSH_POP      = 0b110110  # 54
    LI            = 0b110111  # 55
    LUI           = 0b111000  # 56
    PUSH_MULTI    = 0b111001  # 57  (Format I: rd=bank, imm16=register mask)
    POP_MULTI     = 0b111010  # 58  (Format I: rd=bank, imm16=register mask)
    LI32          = 0b111011  # 59  (Format I: rd=dest, next word = 32-bit immediate)

    # System
    TRAP          = 0b111100  # 60
    ERET          = 0b111101  # 61
    SYS_INFO      = 0b111110  # 62  (TILE.ID, THREAD.ID, CYCLE)
    HALT_NOP      = 0b111111  # 63

# Sub-function codes for ARITH_RAW
FUNC_ADD = 0
FUNC_SUB = 1
FUNC_MUL = 2
FUNC_DIV = 3
FUNC_MOD = 4

# Sub-function codes for BITWISE
FUNC_AND = 0
FUNC_OR  = 1
FUNC_XOR = 2
FUNC_SHL = 3
FUNC_SHR = 4
FUNC_ASR = 5
FUNC_NOT = 6

# Sub-function codes for ARITH_FIX
FUNC_ADD_FIX = 0
FUNC_SUB_FIX = 1
FUNC_MUL_FIX = 2
FUNC_DIV_FIX = 3

# Sub-function codes for CMP_TAGGED
FUNC_CMP = 0
FUNC_EQ  = 1

# Sub-function codes for FIX_CONV (opcode 000111)
FUNC_FIX_TAG   = 0
FUNC_FIX_UNTAG = 1
FUNC_MOV       = 2

# Sub-function codes for CAP (opcode 010101, Family 8)
FUNC_MKCAP  = 0
FUNC_CHKCAP = 1
FUNC_NARROW = 2
FUNC_SEAL   = 3
FUNC_UNSEAL = 4

# Capability permission mask bits (spec/02-isa.md § 10.1)
PERM_R         = 0x01
PERM_W         = 0x02
PERM_X         = 0x04
PERM_STORE_REF = 0x08
PERM_SEAL      = 0x10

# Branch condition codes (encoded in Rs2 field of BR_COND)
BR_T      = 0   # branch if truthy
BR_NIL    = 1   # branch if nil
BR_FIX_LT = 2   # branch if fixnum <
BR_FIX_EQ = 3   # branch if fixnum ==
BR_FIX_GT = 4   # branch if fixnum >
BR_EQ     = 5   # branch if word-equal

# PUSH/POP sub-functions (in func)
FUNC_PUSH       = 0
FUNC_POP        = 1
FUNC_PUSH_RAW   = 2
FUNC_POP_RAW    = 3

# Hardware control register IDs (CTL.RD / CTL.WR imm16)
CTL_TRAP_TABLE   = 0x00
CTL_TEMPLATE     = 0x01
CTL_CARD_BASE    = 0x02
CTL_CARD_SHIFT   = 0x03
CTL_GEN_BOUNDARY = 0x04
CTL_QUEUE_BASE   = 0x05
CTL_THREAD_START = 0x06
CTL_THREAD_ARG   = 0x07
CTL_THREAD_CTRL  = 0x08
CTL_PRIV_MODE    = 0x09
CTL_RAW_MASK     = 0x0A
CTL_RSP          = 0x0B
CTL_RSP_BASE     = 0x0C
CTL_RSP_LIMIT    = 0x0D
CTL_ICACHE_FLUSH = 0x0E
CTL_SHARED_BASE  = 0x10
CTL_SHARED_LIMIT = 0x11
CTL_LEND_BASE    = 0x12
CTL_LEND_LIMIT   = 0x13
CTL_LEND_COMMIT  = 0x14
CTL_MANAGED_GRANT = 0x15
CTL_BOOT_ADDR    = 0x18
CTL_BOOT_LEN     = 0x19
CTL_BOOT_ARG     = 0x1A
CTL_LINK_STATUS  = 0x1B
CTL_MAX_IMPL     = 0x1B


def valid_ctl_id(ctl_id: int) -> bool:
    """Whether CTL_ID names an implemented hardware control register."""
    return (
        ctl_id <= CTL_ICACHE_FLUSH
        or (CTL_SHARED_BASE <= ctl_id <= CTL_MANAGED_GRANT)
        or (CTL_BOOT_ADDR <= ctl_id <= CTL_LINK_STATUS)
    )

# FAA/FENCE.GC: func 0x1F is FENCE.GC, func 0 FAA
FUNC_FENCE_GC   = 0x1F

# OP_ENQ_COMPACT sub-functions (imm16, spec/07-encoding.md § 5.7)
FUNC_ENQ_COMPACT  = 0
FUNC_POLL_ENGINE  = 1
FUNC_AWAIT_ENGINE = 2

# SYS_INFO sub-functions
FUNC_TILE_ID   = 0
FUNC_THREAD_ID = 1
FUNC_CYCLE     = 2
FUNC_TRAP_CAUSE = 3
FUNC_TRAP_PC    = 4
FUNC_CARD_BASE     = 5
FUNC_CARD_SHIFT    = 6
FUNC_GEN_BOUNDARY  = 7
FUNC_QUEUE_BASE    = 8
FUNC_GC_STATUS     = 9
FUNC_PERF_CTR      = 10
FUNC_SCAN_COUNT      = 11
FUNC_SCAN_HEAD_OBJ   = 12
FUNC_SCAN_HEAD_FIELD = 13
FUNC_SCAN_POP_REF    = 14
FUNC_INSTRET         = 15   # the last assigned: sub-codes above it are reserved

# The performance counters SYS_INFO 10 reads, by the number in bits 4:0 of
# its immediate (spec/02-isa.md section 11.6); a number past them reads 0.
CTR_ALLOC_COUNT       = 0
CTR_ALLOC_BYTES       = 1
CTR_BARRIER_FIRES     = 2
CTR_BARRIER_FILTERED  = 3
CTR_IC_HITS           = 4
CTR_IC_MISSES         = 5
CTR_GC_CYCLES         = 6
CTR_NURSERY_OVERFLOWS = 7
CTR_MEMORY_STALLS     = 8
PERF_COUNTERS         = 9

# HALT_NOP sub-functions (bits 25:21)
FUNC_HALT = 0
FUNC_NOP  = 1

# ERET sub-functions (func field): resume at the saved PC, or after it
FUNC_ERET      = 0
FUNC_ERET_NEXT = 1

# ---------------------------------------------------------------------------
# Reserved encodings
# ---------------------------------------------------------------------------

def reserved(inst: "Instruction") -> bool:
    """Whether INST carries a value of a selecting field that names no
    instruction: a func, cond, bank, sub-code, or car/cdr or halt/nop
    selector the spec does not assign (spec/07-encoding.md section 2).
    Such an encoding traps TRAP_UNIMPLEMENTED before it does anything.  An
    opcode no instruction has traps the same way, from the executor's last
    case, and so does a system trap code no system trap has."""
    op = inst.opcode
    if op == Op.ARITH_FIX:
        return inst.func > FUNC_DIV_FIX
    if op == Op.CMP_TAGGED:
        return inst.func > FUNC_EQ
    if op == Op.FIX_CONV:
        return inst.func > FUNC_MOV
    if op in (Op.CTL_RD, Op.CTL_WR):
        return not valid_ctl_id(inst.raw & 0xFFFF)
    if op == Op.LD_CAR_CDR:
        return (inst.raw & 0xFFFF) > 1
    if op == Op.ST_CAR_CDR:
        return inst.rs2 > 1
    if op == Op.CAP:
        return inst.func > FUNC_UNSEAL
    if op == Op.FAA_FENCE:
        return inst.func not in (0, FUNC_FENCE_GC)
    if op == Op.ENQ_COMPACT:
        return (inst.raw & 0xFFFF) > FUNC_AWAIT_ENGINE
    if op == Op.ARITH_RAW:
        return inst.func > FUNC_MOD
    if op == Op.BITWISE:
        return inst.func > FUNC_NOT
    if op == Op.BR_COND:
        return inst.rs1 > BR_EQ
    if op == Op.PUSH_POP:
        return inst.func > FUNC_POP_RAW
    if op in (Op.PUSH_MULTI, Op.POP_MULTI):
        return inst.rd > 1          # two banks of 16 registers
    if op == Op.ERET:
        return inst.func > FUNC_ERET_NEXT
    if op == Op.SYS_INFO:
        return inst.rs1 > FUNC_INSTRET
    if op == Op.HALT_NOP:
        return inst.rd > FUNC_NOP
    return False

# ---------------------------------------------------------------------------
# Decoded instruction
# ---------------------------------------------------------------------------

@dataclass(slots=True)
class Instruction:
    """Decoded instruction fields."""
    opcode: int       # 6-bit opcode (Op enum value)
    rd: int           # destination register (5 bits)
    rs1: int          # source register 1 (5 bits)
    rs2: int          # source register 2 (5 bits)
    func: int         # function selector (5 bits)
    imm16: int        # 16-bit signed immediate
    imm11: int        # 11-bit field (Format S)
    raw26: int        # raw 26-bit payload (Format X)
    raw: int          # the original 32-bit word

def _sign_extend(value: int, bits: int) -> int:
    """Sign-extend a `bits`-wide integer to a Python int."""
    sign_bit = 1 << (bits - 1)
    return (value ^ sign_bit) - sign_bit

def decode(word: int) -> Instruction:
    """Decode a 32-bit instruction word into its fields.

    All fields are extracted regardless of format; the executor
    picks the relevant fields based on the opcode.
    """
    opcode = (word >> 26) & 0x3F

    # Format R fields
    rd   = (word >> 21) & 0x1F
    rs1  = (word >> 16) & 0x1F
    rs2  = (word >> 11) & 0x1F
    func = (word >> 6)  & 0x1F

    # Format I fields (imm16 = bits 15:0, sign-extended)
    imm16_raw = word & 0xFFFF
    imm16 = _sign_extend(imm16_raw, 16)

    # Format S fields (imm11 = bits 10:0)
    imm11 = word & 0x7FF

    # Format X (raw payload)
    raw26 = word & 0x03FF_FFFF

    return Instruction(
        opcode=opcode,
        rd=rd, rs1=rs1, rs2=rs2, func=func,
        imm16=imm16, imm11=imm11, raw26=raw26,
        raw=word,
    )

# ---------------------------------------------------------------------------
# Instruction encoding helpers (for tests / hand-assembly)
# ---------------------------------------------------------------------------

def encode_r(opcode: int, rd: int, rs1: int, rs2: int, func: int = 0, aux: int = 0) -> int:
    """Encode a Format R instruction (optional 6-bit aux in bits 5:0)."""
    return (
        ((opcode & 0x3F) << 26)
        | ((rd & 0x1F) << 21)
        | ((rs1 & 0x1F) << 16)
        | ((rs2 & 0x1F) << 11)
        | ((func & 0x1F) << 6)
        | (aux & 0x3F)
    )

def encode_i(opcode: int, rd: int, rs1: int, imm16: int) -> int:
    """Encode a Format I instruction."""
    return (
        ((opcode & 0x3F) << 26)
        | ((rd & 0x1F) << 21)
        | ((rs1 & 0x1F) << 16)
        | (imm16 & 0xFFFF)
    )

def encode_s(opcode: int, rs: int, rt: int, field: int, imm11: int = 0) -> int:
    """Encode a Format S instruction."""
    return (
        ((opcode & 0x3F) << 26)
        | ((rs & 0x1F) << 21)
        | ((rt & 0x1F) << 16)
        | ((field & 0x1F) << 11)
        | (imm11 & 0x7FF)
    )

def encode_b(opcode: int, rs1: int, rs2: int, offset16: int) -> int:
    """Encode a Format B instruction."""
    return (
        ((opcode & 0x3F) << 26)
        | ((rs1 & 0x1F) << 21)
        | ((rs2 & 0x1F) << 16)
        | (offset16 & 0xFFFF)
    )

def encode_x(opcode: int, payload26: int) -> int:
    """Encode a Format X instruction with a raw 26-bit payload."""
    return ((opcode & 0x3F) << 26) | (payload26 & 0x03FF_FFFF)
