// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// LM-1 chiplet module: instruction execution, traps and the run loops.
//
// Model::step is one turn of the reference's run loop (Emulator.run in
// emu/lm1/execute.py): fetch, execute, answer a trap, then advance the PC
// and the counters.  execute() follows Emulator._execute case by case, in
// the same order of effects, so a fault part way through an instruction
// leaves the state the reference leaves.
#include <algorithm>
#include <cstring>
#include <iterator>

#include "memory.h"
#include "model.h"

namespace lm1 {

namespace {

// Opcodes (bits 31:26, emu/lm1/decode.py).
enum Op : unsigned {
    OP_TST = 0, OP_TST_SHAPE = 1, OP_ARITH_FIX = 2, OP_ADD_FIX_IMM = 3, OP_CMP_TAGGED = 4,
    OP_LDW = 5, OP_STW = 6, OP_FIX_CONV = 7,
    OP_ALLOC = 8, OP_ALLOC_CONS = 9, OP_ALLOCV = 10, OP_ALLOC_CLOSURE = 11,
    OP_CTL_RD = 12, OP_CTL_WR = 13, OP_LDR_RAW = 14, OP_STR_RAW = 15,
    OP_LD = 16, OP_LD_CAR_CDR = 17, OP_ST = 18, OP_ST_WB = 19, OP_ST_CAR_CDR = 20,
    OP_CAP = 21, OP_ADJ_RSP = 22, OP_CALL_REG = 23,
    OP_CALL_IC = 24, OP_IC_INSTALL = 25, OP_CALL_DIRECT = 26, OP_CALL_CLOSURE = 27,
    OP_RET = 28, OP_TAILCALL_IC = 29, OP_TAILCALL_DIR = 30, OP_JR = 31,
    OP_PREFETCH_REF = 32, OP_PREFETCH_FLD = 33, OP_PREFETCH_CDR = 34, OP_GATHER_PRE = 35,
    OP_SEND = 36, OP_RECV = 37, OP_CAS_TAGGED = 38, OP_FAA_FENCE = 39,
    OP_ENQ_SCAN = 40, OP_ENQ_COPY = 41, OP_ENQ_FIXUP = 42, OP_ENQ_COMPACT = 43,
    OP_LDB = 44, OP_STB = 45, OP_LDH = 46, OP_STH = 47,
    OP_ARITH_RAW = 48, OP_BITWISE = 49, OP_LDR = 50, OP_STR = 51, OP_BR = 52, OP_BR_COND = 53,
    OP_PUSH_POP = 54, OP_LI = 55, OP_LUI = 56, OP_PUSH_MULTI = 57, OP_POP_MULTI = 58,
    OP_LI32 = 59,
    OP_TRAP = 60, OP_ERET = 61, OP_SYS_INFO = 62, OP_HALT_NOP = 63
};

constexpr unsigned CTL_PRIV_MODE = 0x09;
constexpr unsigned CTL_RSP_LIMIT = 0x0D;
constexpr unsigned CTL_ICACHE_FLUSH = 0x0E;

inline bool valid_ctl_id(unsigned id) {
    return (id <= CTL_ICACHE_FLUSH) || (id >= 0x10 && id <= 0x15) || (id >= 0x18 && id <= 0x1B);
}

// System traps: the core's configuration traps, START_THREAD, and the emulator's bridge
// to its host's console and block device (design/emulator.md section 7).
enum : uint32_t {
    EMU_TRAP_PUTCHAR = 0x80, EMU_TRAP_GETCHAR = 0x81, EMU_TRAP_BLOCK_IO = 0x82,
    EMU_TRAP_MEM_BYTE = 0x84, EMU_TRAP_SET_TRAP_TABLE = 0x90, EMU_TRAP_SET_TEMPLATE = 0x91,
    EMU_TRAP_SET_CARD_BASE = 0x92, EMU_TRAP_SET_CARD_SHIFT = 0x93,
    EMU_TRAP_SET_GEN_BOUNDARY = 0x94, EMU_TRAP_SET_QUEUE_BASE = 0x95,
    EMU_TRAP_START_THREAD = 0x96, EMU_TRAP_DEBUG_PRINT = 0x9F
};

// ERET's func: 0 resumes at the saved PC, 1 (ERET.NEXT) after it.
constexpr unsigned FUNC_ERET_NEXT = 1;
constexpr unsigned FUNC_FENCE_GC = 0x1F;

struct Inst {
    unsigned op, rd, rs1, rs2, func;
    i64 imm16;     // sign-extended
    u64 raw26;
};

inline Inst decode(u64 raw) {
    Inst d;
    d.op = unsigned(raw >> 26) & 0x3F;
    d.rd = unsigned(raw >> 21) & 0x1F;
    d.rs1 = unsigned(raw >> 16) & 0x1F;
    d.rs2 = unsigned(raw >> 11) & 0x1F;
    d.func = unsigned(raw >> 6) & 0x1F;
    d.imm16 = int16_t(uint16_t(raw & 0xFFFF));
    d.raw26 = raw & 0x03FFFFFFull;
    return d;
}

// Whether an instruction carries a value of a selecting field that names no
// instruction (spec/07-encoding.md section 2, emu/lm1/decode.py reserved):
// it traps TRAP_UNIMPLEMENTED before it does anything.
inline bool reserved(const Inst &in) {
    switch (in.op) {
    case OP_ARITH_FIX: return in.func > 3;
    case OP_CMP_TAGGED: return in.func > 1;
    case OP_FIX_CONV: return in.func > 2;
    case OP_CTL_RD: case OP_CTL_WR: return !valid_ctl_id(unsigned(u64(in.imm16) & 0xFFFF));
    case OP_LD_CAR_CDR: return (u64(in.imm16) & 0xFFFF) > 1;
    case OP_ST_CAR_CDR: return in.rs2 > 1;
    case OP_CAP: return in.func > 4;
    case OP_FAA_FENCE: return in.func != 0 && in.func != FUNC_FENCE_GC;
    case OP_ENQ_COMPACT: return (u64(in.imm16) & 0xFFFF) > 2;
    case OP_ARITH_RAW: return in.func > 4;
    case OP_BITWISE: return in.func > 6;
    case OP_BR_COND: return in.rs1 > 5;
    case OP_PUSH_POP: return in.func > 3;
    case OP_PUSH_MULTI: case OP_POP_MULTI: return in.rd > 1;  // two banks of 16
    case OP_ERET: return in.func > FUNC_ERET_NEXT;
    case OP_SYS_INFO: return in.rs1 > 15;  // 15, INSTRET, is the last assigned
    case OP_HALT_NOP: return in.rd > 1;
    default: return false;
    }
}

inline u64 cap_fast_perms(u64 ref_w) {
    switch ((ref_w >> 61) & 3u) {
    case 0: return 0x0F;   // unrestricted: R | W | X | STORE_REF
    case 1: return 0x05;   // fast-path RO: R | X
    case 2: return 0x02;   // fast-path WO: W
    default: return 0x0F;  // explicit R+W: R | W | X | STORE_REF
    }
}

inline u64 cap_bounded_eff_perms(u64 ref_w, u64 desc_perms) {
    const bool r_bit = (ref_w & CAP_R_BIT) != 0;
    const bool w_bit = (ref_w & CAP_W_BIT) != 0;
    u64 eff = desc_perms & (PERM_X | PERM_SEAL);
    if (r_bit && (desc_perms & PERM_R)) eff |= PERM_R;
    if (w_bit && (desc_perms & PERM_W)) eff |= PERM_W;
    if (w_bit && (desc_perms & PERM_STORE_REF)) eff |= PERM_STORE_REF;
    return eff;
}

inline u64 make_cap_ref(u64 desc_addr, u64 perms, bool sealed) {
    u64 r = make_ref(desc_addr, false) | CAP_BOUNDED_BIT;
    if (!sealed) {
        if (perms & PERM_R) r |= CAP_R_BIT;
        if (perms & PERM_W) r |= CAP_W_BIT;
    }
    return r;
}

inline u64 propagate_ro_word(bool is_ro, u64 val) {
    if (!is_ro || !is_any_ref(val)) return val;
    if (val & CAP_BOUNDED_BIT) return val & ~CAP_W_BIT;
    return (val & ~REF_CAP_MASK) | CAP_R_BIT;
}

// The value of a fixnum, or the raw word when it is not one, as the
// reference decodes the emulator's byte-access trap's arguments.
inline i128 descriptor_value(u64 desc) {
    return is_fixnum(desc) ? i128(untag_fixnum(desc)) : i128(desc);
}

class Executor {
public:
    Executor(Model &m, Tile &tile, Thread &t) : m_(m), tile_(tile), t_(t) {}

    Flow raise(uint32_t code) {
        m_.trap.code = code;
        m_.trap.resumes = false;
        m_.trap.alloc_bytes = 0;
        return Flow::Trap;
    }

    Flow execute(const Inst &in, u64 &next_pc);

private:
    Flow write_barrier(u64 store_addr, u64 stored);
    Flow bump_alloc(i128 total_bytes, u64 &addr);
    Flow alloc_object(unsigned rd, i128 total_bytes, u64 tmpl_idx, i64 n_words,
                      bool init, u64 init_value);
    Flow alloc_cons(unsigned rd, u64 car, u64 cdr);
    Flow alloc_cap_desc(unsigned rd, u64 target_ref, u64 base, u64 len, u64 w4);
    Flow resolve_seal_type(unsigned rs2_idx, u64 rs2_val, u64 &seal_type);
    Flow resolve_cap_source(u64 cap_ref, u64 &target, u64 &base, u64 &len,
                            u64 &perms, bool &sealed);
    Flow user_raw_addr(unsigned base_reg, u64 base_val, i64 imm16,
                       unsigned width_bytes, bool is_store, u64 &out_addr);
    Flow push_frame(u64 return_addr);
    Flow pop_frame(u64 &return_addr);
    Flow system_trap(uint32_t code);
    Flow queue_of(u64 desc, i64 &value, Queue *&queue);
    Flow block_io();
    Flow shape_of(u64 receiver, u64 &shape);
    // A value a tagged store may write into the shared heap: one that is no
    // reference, or a reference into the shared heap, whose metadata bits
    // the store clears (spec/05-memory-gc.md section 4.5).
    bool shared_value(u64 &v) const {
        if (!is_any_ref(v)) return true;
        if (!in_shared_heap(m_, ref_address(v))) return false;
        v &= ~REF_METADATA;
        return true;
    }

    u64 &reg(unsigned i) { return t_.regs[i & 31]; }
    bool is_raw(unsigned i) const { return ((t_.raw_mask >> (i & 31)) & 1u) != 0; }
    void set_raw(unsigned i) { t_.raw_mask |= (uint32_t(1) << (i & 31)); }
    void clear_raw(unsigned i) { t_.raw_mask &= ~(uint32_t(1) << (i & 31)); }
    static bool imm_is_forged(u64 v) { u64 tag = v & 7; return tag == 1 || tag == 3 || tag == 7; }
    void set_imm_raw(unsigned i, u64 v) {
        if (t_.priv_mode && imm_is_forged(v)) set_raw(i);
        else clear_raw(i);
    }
    uint32_t tile_index() const { return uint32_t(&tile_ - m_.tiles.data()); }

    Model &m_;
    Tile &tile_;
    Thread &t_;
};

// The card-table barrier of ST.WB, ST.CAR, ST.CDR and CAS.TAGGED: a young
// ref stored into an old word marks the card holding that word, in the
// model's table and in the one the runtime configured in memory
// (spec/02-isa.md section 5.4, spec/05-memory-gc.md section 4.2).
Flow Executor::write_barrier(u64 store_addr, u64 stored) {
    // A store that is no young ref into an old word is filtered.
    if (!is_any_ref(stored) || store_addr < tile_.gen_boundary ||
        ref_address(stored) >= tile_.gen_boundary) {
        tile_.perf[CTR_BARRIER_FILTERED] += 1;
        return Flow::Next;
    }
    tile_.perf[CTR_BARRIER_FIRES] += 1;
    m_.marks += 1;
    u64 card_idx = tile_.card_shift < 64 ? store_addr >> tile_.card_shift : 0;
    if (tile_.card_table_base != 0) {
        if (!store_byte(m_, tile_, u128(tile_.card_table_base) + card_idx, 0xFF)) return Flow::Stop;
    }
    if (card_idx < tile_.cards.size()) tile_.cards[card_idx] = 0xFF;
    return Flow::Next;
}

Flow Executor::bump_alloc(i128 total_bytes, u64 &addr) {
    addr = t_.regs[REG_NP];
    i128 new_np = i128(addr) + total_bytes;
    if (new_np > i128(t_.regs[REG_NL])) {
        Flow f = raise(TRAP_NURSERY_OVERFLOW);
        m_.trap.alloc_bytes = total_bytes > i128(~0ull) ? ~0ull : u64(total_bytes);
        return f;
    }
    t_.regs[REG_NP] = u64(new_np);
    return Flow::Next;
}

Flow Executor::alloc_object(unsigned rd, i128 total_bytes, u64 tmpl_idx, i64 n_words,
                            bool init, u64 init_value) {
    u64 addr;
    Flow f = bump_alloc(total_bytes, addr);
    if (f != Flow::Next) return f;
    // The header comes from the template, with the object's size patched in.
    u64 tmpl = tmpl_idx < HEADER_TEMPLATES ? tile_.templates[tmpl_idx] : 0;
    u64 hdr = (tmpl & ~(0xFFFFull << 8)) | ((u64(n_words) & 0xFFFF) << 8);
    if (!store_word(m_, tile_, addr, hdr)) return Flow::Stop;
    for (i64 i = 1; i <= n_words; ++i) {
        if (!store_word(m_, tile_, u128(addr) + u128(i) * 8, 0)) return Flow::Stop;
    }
    if (init && !store_word(m_, tile_, u128(addr) + 8, init_value)) return Flow::Stop;
    reg(rd) = make_ref(addr, false);
    clear_raw(rd);
    tile_.perf[CTR_ALLOC_COUNT] += 1;
    tile_.perf[CTR_ALLOC_BYTES] += u64(total_bytes);
    return Flow::Next;
}

Flow Executor::alloc_cons(unsigned rd, u64 car, u64 cdr) {
    u64 addr;
    Flow f = bump_alloc(24, addr);
    if (f != Flow::Next) return f;
    // Template 0 with the cons's two payload words as its size.
    u64 hdr = (tile_.templates[0] & ~(0xFFFFull << 8)) | (u64(2) << 8);
    if (!store_word(m_, tile_, addr, hdr)) return Flow::Stop;
    if (!store_word(m_, tile_, u128(addr) + 8, car)) return Flow::Stop;
    if (!store_word(m_, tile_, u128(addr) + 16, cdr)) return Flow::Stop;
    reg(rd) = make_ref(addr, true);
    clear_raw(rd);
    tile_.perf[CTR_ALLOC_COUNT] += 1;
    tile_.perf[CTR_ALLOC_BYTES] += 24;
    return Flow::Next;
}

Flow Executor::alloc_cap_desc(unsigned rd, u64 target_ref, u64 base, u64 len, u64 w4) {
    u64 addr;
    Flow f = bump_alloc(40, addr);
    if (f != Flow::Next) return f;
    u64 tmpl4 = tile_.templates[4];
    u64 hdr = (is_header(tmpl4) && header_subtype(tmpl4) == HDR_CAP_DESC)
                  ? ((tmpl4 & ~(0xFFFFull << 8)) | (u64(4) << 8))
                  : make_header(HDR_CAP_DESC, 4, 0);
    if (!store_word(m_, tile_, addr, hdr)) return Flow::Stop;
    if (!store_word(m_, tile_, u128(addr) + 8, target_ref & ~REF_CAP_MASK)) return Flow::Stop;
    if (!store_word(m_, tile_, u128(addr) + 16, base)) return Flow::Stop;
    if (!store_word(m_, tile_, u128(addr) + 24, len)) return Flow::Stop;
    if (!store_word(m_, tile_, u128(addr) + 32, w4)) return Flow::Stop;
    reg(rd) = make_cap_ref(addr, w4 & 0x1F, ((w4 >> 5) & 1u) != 0);
    clear_raw(rd);
    tile_.perf[CTR_ALLOC_COUNT] += 1;
    tile_.perf[CTR_ALLOC_BYTES] += 40;
    return Flow::Next;
}

Flow Executor::resolve_seal_type(unsigned rs2_idx, u64 rs2_val, u64 &seal_type) {
    if (is_any_ref(rs2_val) && !(t_.priv_mode && is_raw(rs2_idx)) && (rs2_val & CAP_BOUNDED_BIT)) {
        u64 d = ref_address(rs2_val);
        u64 base_t, w4_t;
        if (!load_word(m_, tile_, u128(d) + 16, base_t)) return Flow::Stop;
        if (!load_word(m_, tile_, u128(d) + 32, w4_t)) return Flow::Stop;
        if (((w4_t >> 5) & 1u) != 0 || (w4_t & PERM_SEAL) == 0) return raise(TRAP_CAPABILITY_VIOL);
        seal_type = base_t & 0xFFFFFFFFull;
        return Flow::Next;
    }
    if (!t_.priv_mode) {
        seal_type = rs2_val & 0xFFFFFFFFull;
        return Flow::Next;
    }
    return raise(TRAP_CAPABILITY_VIOL);
}

Flow Executor::resolve_cap_source(u64 cap_ref, u64 &target, u64 &base, u64 &len,
                                  u64 &perms, bool &sealed) {
    if (cap_ref & CAP_BOUNDED_BIT) {
        u64 d = ref_address(cap_ref), w4;
        if (!load_word(m_, tile_, u128(d) + 8, target)) return Flow::Stop;
        if (!load_word(m_, tile_, u128(d) + 16, base)) return Flow::Stop;
        if (!load_word(m_, tile_, u128(d) + 24, len)) return Flow::Stop;
        if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
        sealed = ((w4 >> 5) & 1u) != 0;
        perms = cap_bounded_eff_perms(cap_ref, w4 & 0x1F);
        target &= ~REF_CAP_MASK;
        return Flow::Next;
    }
    sealed = false;
    target = cap_ref & ~REF_CAP_MASK;
    base = 0;
    perms = cap_fast_perms(cap_ref);
    u64 w0;
    if (!load_word(m_, tile_, ref_address(cap_ref), w0)) return Flow::Stop;
    if (is_header(w0)) {
        if (header_subtype(w0) == HDR_EXTENDED) {
            u64 w1;
            if (!load_word(m_, tile_, u128(ref_address(cap_ref)) + 8, w1)) return Flow::Stop;
            len = w1 >> 16;
        } else {
            len = header_size(w0);
        }
    } else {
        len = 0;
    }
    return Flow::Next;
}

Flow Executor::user_raw_addr(unsigned base_reg, u64 base_val, i64 imm16,
                             unsigned width_bytes, bool is_store, u64 &out_addr) {
    if (is_raw(base_reg) || !is_any_ref(base_val) || (base_val & CAP_BOUNDED_BIT) == 0)
        return raise(TRAP_CAPABILITY_VIOL);
    u64 d = ref_address(base_val), target, base, len, w4;
    if (!load_word(m_, tile_, u128(d) + 8, target)) return Flow::Stop;
    if (!load_word(m_, tile_, u128(d) + 16, base)) return Flow::Stop;
    if (!load_word(m_, tile_, u128(d) + 24, len)) return Flow::Stop;
    if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
    const bool sealed = ((w4 >> 5) & 1u) != 0;
    const u64 eff = cap_bounded_eff_perms(base_val, w4 & 0x1F);
    if (sealed || (is_store ? (eff & PERM_W) == 0 : (eff & PERM_R) == 0))
        return raise(TRAP_CAPABILITY_VIOL);
    if (imm16 < 0 || u64(imm16) + width_bytes > len || !is_any_ref(target))
        return raise(TRAP_CAPABILITY_VIOL);
    if (base + u64(imm16) < base) return raise(TRAP_CAPABILITY_VIOL);
    u64 target_addr = ref_address(target);
    u64 w0;
    if (!load_word(m_, tile_, target_addr, w0)) return Flow::Stop;
    if (is_store && is_header(w0) && header_subtype(w0) == HDR_CAP_DESC)
        return raise(TRAP_CAPABILITY_VIOL);
    const u64 payload_base = (is_header(w0) && header_subtype(w0) == HDR_EXTENDED) ? 16 : 8;
    u64 eff_raw = target_addr + payload_base + base + u64(imm16);
    if (width_bytes == 2) eff_raw &= ~1ull;
    else if (width_bytes == 4) eff_raw &= ~3ull;
    else if (width_bytes == 8) eff_raw &= ~7ull;
    out_addr = eff_raw;
    return Flow::Next;
}

// A call frame: LR then FP pushed, LR set to the return address, FP to SP.
Flow Executor::push_frame(u64 return_addr) {
    u64 *r = t_.regs;
    r[REG_SP] -= 8;
    if (!store_word(m_, tile_, r[REG_SP], r[REG_LR])) return Flow::Stop;
    r[REG_SP] -= 8;
    if (!store_word(m_, tile_, r[REG_SP], r[REG_FP])) return Flow::Stop;
    r[REG_LR] = return_addr;
    r[REG_FP] = r[REG_SP];
    return Flow::Next;
}

Flow Executor::pop_frame(u64 &return_addr) {
    u64 *r = t_.regs;
    return_addr = r[REG_LR];
    r[REG_SP] = r[REG_FP];
    u64 v;
    if (!load_word(m_, tile_, r[REG_SP], v)) return Flow::Stop;
    r[REG_FP] = v;
    r[REG_SP] += 8;
    if (!load_word(m_, tile_, r[REG_SP], v)) return Flow::Stop;
    r[REG_LR] = v;
    r[REG_SP] += 8;
    return Flow::Next;
}

// The queue a descriptor names (spec/02-isa.md section 8, the reference's
// _descriptor and _queue_of): a descriptor that is not a fixnum traps
// TRAP_NOT_FIXNUM, and one naming a tile the model lacks, or a negative
// value, TRAP_NO_ROUTE.
Flow Executor::queue_of(u64 desc, i64 &value, Queue *&queue) {
    if (!is_fixnum(desc)) return raise(TRAP_NOT_FIXNUM);
    value = untag_fixnum(desc);
    Tile *tile = value >> 2 == i64(tile_.id) ? &tile_ : m_.tile_by_id(value >> 2);
    if (tile == nullptr) return raise(TRAP_NO_ROUTE);
    queue = &tile->queues[value & 3];
    return Flow::Next;
}

// The shape a receiver's header names, 0 for a header-less word.
Flow Executor::shape_of(u64 receiver, u64 &shape) {
    u64 hdr;
    if (!load_word(m_, tile_, ref_address(receiver), hdr)) return Flow::Stop;
    shape = is_header(hdr) ? header_shape_id(hdr) : 0;
    return Flow::Next;
}

Flow Executor::block_io() {
    u64 func = t_.regs[1], block = t_.regs[2], mem_addr = t_.regs[3];
    if (m_.host.block_io == nullptr) {  // no block device attached
        t_.regs[0] = tag_fixnum(-1);
        clear_raw(0);
        return Flow::Next;
    }
    uint8_t data[BLOCK_SIZE];
    if (func == 0) {
        int r = m_.host.block_io(m_.host.context, tile_index(), 0, block, data, BLOCK_SIZE);
        if (r == LM1C_HOST_FAIL) return m_.host_failure();
        if (r != LM1C_HOST_OK) { t_.regs[0] = tag_fixnum(-1); clear_raw(0); return Flow::Next; }
        for (u64 i = 0; i < BLOCK_SIZE; ++i) {
            if (!store_byte(m_, tile_, mem_addr + i, data[i])) return Flow::Stop;
        }
        t_.regs[0] = tag_fixnum(0);
        clear_raw(0);
    } else if (func == 1) {
        for (u64 i = 0; i < BLOCK_SIZE; ++i) {
            u64 b;
            if (!load_byte(m_, tile_, mem_addr + i, b)) return Flow::Stop;
            data[i] = uint8_t(b);
        }
        int r = m_.host.block_io(m_.host.context, tile_index(), 1, block, data, BLOCK_SIZE);
        if (r == LM1C_HOST_FAIL) return m_.host_failure();
        t_.regs[0] = tag_fixnum(r == LM1C_HOST_OK ? 0 : -1);
        clear_raw(0);
    } else {
        t_.regs[0] = tag_fixnum(-2);  // no such sub-function
        clear_raw(0);
    }
    return Flow::Next;
}

// TRAP #code for a code from 0x80 up (Emulator._system_trap): the
// configuration traps and the emulator's host bridge; any other code is
// reserved and traps TRAP_UNIMPLEMENTED, a fault that saves the TRAP's PC.
Flow Executor::system_trap(uint32_t code) {
    u64 *r = t_.regs;
    switch (code) {
    case EMU_TRAP_PUTCHAR: {
        if (m_.host.put_char == nullptr) return raise(code);  // no console
        u64 val = r[1];
        u64 ch;
        if (is_fixnum(val)) ch = u64(untag_fixnum(val)) & 0xFF;
        else if ((val & 0xFF) == 0x35) ch = (val >> 8) & 0x1FFFFF;  // a character
        else ch = val & 0xFF;
        if (m_.host.put_char(m_.host.context, tile_index(), uint32_t(ch)) != LM1C_HOST_OK)
            return m_.host_failure();
        return Flow::Next;
    }
    case EMU_TRAP_GETCHAR: {
        if (m_.host.get_char == nullptr) return raise(code);  // no console
        int64_t ch = -1;
        if (m_.host.get_char(m_.host.context, tile_index(), &ch) != LM1C_HOST_OK)
            return m_.host_failure();
        r[0] = tag_fixnum(ch < 0 ? -1 : ch);
        clear_raw(0);
        return Flow::Next;
    }
    case EMU_TRAP_BLOCK_IO:
        return block_io();
    case EMU_TRAP_SET_TRAP_TABLE:
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        t_.trap_table_base = r[1];
        return Flow::Next;
    case EMU_TRAP_SET_TEMPLATE:
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        tile_.templates[r[1] & 0xFF] = r[2];
        return Flow::Next;
    case EMU_TRAP_SET_CARD_BASE:
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        tile_.card_table_base = r[1];
        return Flow::Next;
    case EMU_TRAP_SET_CARD_SHIFT:
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        tile_.card_shift = r[1] & 0x3F;
        card_table_reset(tile_);
        return Flow::Next;
    case EMU_TRAP_SET_GEN_BOUNDARY:
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        tile_.gen_boundary = r[1];
        return Flow::Next;
    case EMU_TRAP_SET_QUEUE_BASE:  // recorded; the modeled queues are not in memory
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        tile_.queue_base = r[1];
        return Flow::Next;
    case EMU_TRAP_START_THREAD: {
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        // The core's hardware thread r1 bits 1:0, when it is halted, starts
        // at the PC in r2; a thread that runs, or one the core does not
        // have, is left as it is.
        const u64 tid = r[1] & 3;
        if (tid < tile_.threads.size() && tile_.threads[tid].halted) {
            Thread &started = tile_.threads[tid];
            started.halted = false;
            started.pc = r[2];
        }
        return Flow::Next;
    }
    case EMU_TRAP_MEM_BYTE: {
        // r1 = 0 to load or 1 to store, r2 = address, r3 = offset, r4 = value
        i128 sub = descriptor_value(r[1]);
        u64 addr = r[2] + u64(descriptor_value(r[3]));
        if (sub == 0) {
            u64 b;
            if (!load_byte(m_, tile_, addr, b)) return Flow::Stop;
            r[1] = tag_fixnum(i64(b));
            clear_raw(1);
        } else if (sub == 1) {
            u64 val = u64(descriptor_value(r[4]));
            if (!store_byte(m_, tile_, addr, val & 0xFF)) return Flow::Stop;
            r[1] = tag_fixnum(0);
            clear_raw(1);
        }
        return Flow::Next;
    }
    case EMU_TRAP_DEBUG_PRINT: {
        // r1 = address of a byte string, r2 = its length.  The string is
        // read in full before anything is written.
        if (m_.host.put_char == nullptr) return raise(code);  // no console
        u64 addr = r[1], length = r[2];
        std::string text;
        for (u64 i = 0; i < length; ++i) {
            u64 b;
            if (!load_byte(m_, tile_, addr + i, b)) return Flow::Stop;
            text.push_back(char(b));
        }
        for (unsigned char c : text) {
            if (m_.host.put_char(m_.host.context, tile_index(), c) != LM1C_HOST_OK)
                return m_.host_failure();
        }
        return Flow::Next;
    }
    default:
        return raise(TRAP_UNIMPLEMENTED);
    }
}

Flow Executor::execute(const Inst &in, u64 &next_pc) {
    u64 *r = t_.regs;
    if (reserved(in)) return raise(TRAP_UNIMPLEMENTED);
    switch (in.op) {

    // ---- Scalar arithmetic (raw, untagged 64-bit) ----
    case OP_ARITH_RAW: {
        u64 a = r[in.rs1], b = r[in.rs2];
        switch (in.func) {
        case 0: r[in.rd] = a + b; break;
        case 1: r[in.rd] = a - b; break;
        case 2: r[in.rd] = a * b; break;
        case 3: if (b == 0) return raise(TRAP_DIVIDE_BY_ZERO); r[in.rd] = a / b; break;
        case 4: if (b == 0) return raise(TRAP_DIVIDE_BY_ZERO); r[in.rd] = a % b; break;
        default: break;
        }
        set_raw(in.rd);
        return Flow::Next;
    }

    case OP_BITWISE: {
        u64 a = r[in.rs1], b = r[in.rs2];
        unsigned shift = unsigned(b & 63);
        switch (in.func) {
        case 0: r[in.rd] = a & b; break;
        case 1: r[in.rd] = a | b; break;
        case 2: r[in.rd] = a ^ b; break;
        case 3: r[in.rd] = a << shift; break;
        case 4: r[in.rd] = a >> shift; break;
        case 5: r[in.rd] = u64(i64(a) >> shift); break;
        case 6: r[in.rd] = ~a; break;
        default: break;
        }
        set_raw(in.rd);
        return Flow::Next;
    }

    // ---- Tagged/raw conversion & verbatim copy ----
    case OP_FIX_CONV: {
        u64 v = r[in.rs1];
        if (in.func == 0) {  // FIX.TAG
            if (((v >> 63) & 1u) != ((v >> 62) & 1u)) return raise(TRAP_FIXNUM_OVERFLOW);
            r[in.rd] = v << 1;
            clear_raw(in.rd);
        } else if (in.func == 1) {  // FIX.UNTAG
            if ((t_.priv_mode && is_raw(in.rs1)) || !is_fixnum(v)) return raise(TRAP_NOT_FIXNUM);
            r[in.rd] = u64(i64(v) >> 1);
            set_raw(in.rd);
        } else if (in.func == 2) {  // MOV
            r[in.rd] = v;
            if (is_raw(in.rs1)) set_raw(in.rd);
            else clear_raw(in.rd);
        }
        return Flow::Next;
    }

    // ---- Hardware Control Registers (CTL.RD / CTL.WR) ----
    case OP_CTL_RD: {
        const unsigned ctl_id = unsigned(u64(in.imm16) & 0xFFFF);
        if (t_.priv_mode && (ctl_id < CTL_PRIV_MODE || ctl_id > CTL_RSP_LIMIT))
            return raise(TRAP_PRIVILEGE);
        const u64 idx = r[in.rs1];
        u64 v = 0;
        switch (ctl_id) {
        case 0x00: v = t_.trap_table_base; break;
        case 0x01: v = tile_.templates[idx & 0xFF]; break;
        case 0x02: v = tile_.card_table_base; break;
        case 0x03: v = tile_.card_shift; break;
        case 0x04: v = tile_.gen_boundary; break;
        case 0x05: v = tile_.queue_base; break;
        case 0x06: v = 0; break;
        case 0x07: v = tile_.thread_args[idx & 3]; break;
        case 0x08: {
            u64 mask = 0;
            for (size_t i = 0; i < tile_.threads.size() && i < 64; ++i) {
                if (!tile_.threads[i].halted) mask |= (u64(1) << i);
            }
            v = mask;
            break;
        }
        case 0x09: v = t_.priv_mode ? 1 : 0; break;
        case 0x0A: v = t_.raw_mask; break;
        case 0x0B: v = t_.rsp; break;
        case 0x0C: v = t_.rsp_base; break;
        case 0x0D: v = t_.rsp_limit; break;
        case 0x0E: v = 0; break;  // CTL_ICACHE_FLUSH (Supervisor read returns 0)
        case 0x10: v = m_.link.shared_ranges[idx & (LINK_SHARED_SLOTS - 1)].base; break;
        case 0x11: v = m_.link.shared_ranges[idx & (LINK_SHARED_SLOTS - 1)].limit; break;
        case 0x12: v = idx < m_.link.lend_staged.size() ? m_.link.lend_staged[size_t(idx)].base : 0; break;
        case 0x13: v = idx < m_.link.lend_staged.size() ? m_.link.lend_staged[size_t(idx)].limit : 0; break;
        case 0x14: v = (u64(1) << 8) | (m_.config.lend_ranges & 0xFF); break;
        case 0x15: v = m_.standin.grant_record_addr; break;
        case 0x18: v = m_.link.boot_addr; break;
        case 0x19: v = m_.link.boot_len; break;
        case 0x1A: v = m_.link.boot_arg; break;
        case 0x1B: {
            u64 st = 0;
            if (m_.link.boot == Boot::Running || m_.link.runtime_ready) st |= u64(1) << 0;
            if (m_.link.stop_req) st |= u64(1) << 1;
            if (m_.link.told_stopped || m_.link.stop_req || m_.link.runtime_stopped) st |= u64(1) << 2;
            if (!m_.tiles.empty() && m_.tiles[0].queues[0].size() > 0) st |= u64(1) << 3;
            if (m_.config.runtime != 0) st |= u64(1) << 4;
            v = st;
            break;
        }
        default: return raise(TRAP_UNIMPLEMENTED);
        }
        r[in.rd] = v;
        set_raw(in.rd);
        return Flow::Next;
    }

    case OP_CTL_WR: {
        const unsigned ctl_id = unsigned(u64(in.imm16) & 0xFFFF);
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        const u64 val = r[in.rd];
        const u64 idx = r[in.rs1];
        switch (ctl_id) {
        case 0x00: t_.trap_table_base = val; break;
        case 0x01: tile_.templates[idx & 0xFF] = val; break;
        case 0x02: tile_.card_table_base = val; break;
        case 0x03:
            tile_.card_shift = val & 0x3F;
            card_table_reset(tile_);
            break;
        case 0x04: tile_.gen_boundary = val; break;
        case 0x05: tile_.queue_base = val; break;
        case 0x06: {
            const u64 tid = idx & 3;
            if (tid < tile_.threads.size() && tile_.threads[tid].halted) {
                Thread &started = tile_.threads[tid];
                started.halted = false;
                started.pc = val;
            }
            break;
        }
        case 0x07: tile_.thread_args[idx & 3] = val; break;
        case 0x08: break;  // no-op in Slice 1
        case 0x09:
            t_.priv_mode = (val & 1u) != 0;
            t_.in_trap = false;
            break;
        case 0x0A: t_.raw_mask = uint32_t(val); break;
        case 0x0B: t_.rsp = val; break;
        case 0x0C: t_.rsp_base = val; break;
        case 0x0D: t_.rsp_limit = val; break;
        case 0x0E: break;  // CTL_ICACHE_FLUSH (no separate I-cache in C++ model)
        case 0x10: m_.link.shared_ranges[idx & (LINK_SHARED_SLOTS - 1)].base = val; break;
        case 0x11: m_.link.shared_ranges[idx & (LINK_SHARED_SLOTS - 1)].limit = val; break;
        case 0x12:
            if (idx < m_.link.lend_staged.size()) m_.link.lend_staged[size_t(idx)].base = val;
            break;
        case 0x13:
            if (idx < m_.link.lend_staged.size()) m_.link.lend_staged[size_t(idx)].limit = val;
            break;
        case 0x14:
            if (idx < m_.link.ranges.size() && idx < m_.link.lend_staged.size()) {
                m_.link.ranges[size_t(idx)] = LentRange{
                    m_.link.lend_staged[size_t(idx)].base,
                    m_.link.lend_staged[size_t(idx)].limit,
                    (val & 1u) != 0,
                };
            }
            break;
        case 0x15:
            m_.standin.grant_record_addr = val;
            m_.standin.grant_pending = (val != 0);
            break;
        case 0x18: case 0x19: case 0x1A:
            break;  // read-only boot sideband registers
        case 0x1B:
            m_.link.runtime_ready = (val & 1u) != 0;
            m_.link.runtime_stopped = (val & 4u) != 0;
            break;
        default: return raise(TRAP_UNIMPLEMENTED);
        }
        return Flow::Next;
    }

    // ---- Untraced raw stack indexed access & pointer adjust ----
    case OP_LDR_RAW: {
        i128 exact = i128(t_.rsp) + i128(in.imm16) * 8;
        if (exact < i128(t_.rsp_base)) return raise(TRAP_STACK_OVERFLOW);
        if (exact + 8 > i128(t_.rsp_limit)) return raise(TRAP_STACK_UNDERFLOW);
        u64 v;
        if (!load_word(m_, tile_, u64(exact), v)) return Flow::Stop;
        r[in.rd] = v;
        set_raw(in.rd);
        return Flow::Next;
    }
    case OP_STR_RAW: {
        i128 exact = i128(t_.rsp) + i128(in.imm16) * 8;
        if (exact < i128(t_.rsp_base)) return raise(TRAP_STACK_OVERFLOW);
        if (exact + 8 > i128(t_.rsp_limit)) return raise(TRAP_STACK_UNDERFLOW);
        if (!store_word(m_, tile_, u64(exact), r[in.rd])) return Flow::Stop;
        return Flow::Next;
    }
    case OP_ADJ_RSP: {
        i128 exact = i128(t_.rsp) + i128(in.imm16) * 8;
        if (exact < i128(t_.rsp_base)) return raise(TRAP_STACK_OVERFLOW);
        if (exact > i128(t_.rsp_limit)) return raise(TRAP_STACK_UNDERFLOW);
        t_.rsp = u64(exact);
        return Flow::Next;
    }

    // ---- Raw loads and stores ----
    case OP_LDR: {
        u64 addr;
        if (t_.priv_mode) {
            Flow f = user_raw_addr(in.rs1, r[in.rs1], in.imm16, 8, false, addr);
            if (f != Flow::Next) return f;
        } else {
            addr = (r[in.rs1] + u64(in.imm16)) & ~7ull;
        }
        u64 v;
        if (!load_word(m_, tile_, addr, v)) return Flow::Stop;
        r[in.rd] = v;
        set_raw(in.rd);
        return Flow::Next;
    }
    case OP_STR: {
        u64 addr;
        if (t_.priv_mode) {
            Flow f = user_raw_addr(in.rd, r[in.rd], in.imm16, 8, true, addr);
            if (f != Flow::Next) return f;
        } else {
            addr = (r[in.rd] + u64(in.imm16)) & ~7ull;  // Format S: Rs in rd
        }
        if (!store_word(m_, tile_, addr, r[in.rs1])) return Flow::Stop;
        return Flow::Next;
    }
    case OP_LDB: case OP_LDH: case OP_LDW: {
        unsigned width = in.op == OP_LDB ? 8 : in.op == OP_LDH ? 16 : 32;
        u64 addr;
        if (t_.priv_mode) {
            Flow f = user_raw_addr(in.rs1, r[in.rs1], in.imm16, width / 8, false, addr);
            if (f != Flow::Next) return f;
        } else {
            addr = r[in.rs1] + u64(in.imm16);
            if (width == 16) addr &= ~1ull;
            if (width == 32) addr &= ~3ull;
        }
        u64 v;
        if (!load_bits(m_, tile_, addr, width, v)) return Flow::Stop;
        r[in.rd] = v;
        set_raw(in.rd);
        return Flow::Next;
    }
    case OP_STB: case OP_STH: case OP_STW: {
        unsigned width = in.op == OP_STB ? 8 : in.op == OP_STH ? 16 : 32;
        u64 addr;
        if (t_.priv_mode) {
            Flow f = user_raw_addr(in.rd, r[in.rd], in.imm16, width / 8, true, addr);
            if (f != Flow::Next) return f;
        } else {
            addr = r[in.rd] + u64(in.imm16);
            if (width == 16) addr &= ~1ull;
            if (width == 32) addr &= ~3ull;
        }
        if (!store_bits(m_, tile_, addr, width, r[in.rs1])) return Flow::Stop;
        return Flow::Next;
    }

    // ---- Immediates ----
    case OP_LI: {
        u64 v = u64(in.imm16);
        r[in.rd] = v;
        set_imm_raw(in.rd, v);
        return Flow::Next;
    }
    case OP_LI32: {
        u64 imm;
        if (!load_u32(m_, tile_, next_pc, imm)) return Flow::Stop;
        r[in.rd] = imm;
        set_imm_raw(in.rd, imm);
        next_pc += 4;  // skip the immediate word
        return Flow::Next;
    }
    case OP_LUI: {
        u64 v = (u64(in.imm16) & 0xFFFF) << 16;
        r[in.rd] = v;
        set_imm_raw(in.rd, v);
        return Flow::Next;
    }

    // ---- Branches ----
    case OP_BR:
        next_pc = t_.pc + u64(in.imm16) * 4;
        return Flow::Next;
    case OP_BR_COND: {
        // B format: bits 25:21 hold the register, bits 20:16 the condition.
        u64 v = r[in.rd];
        bool raw_block = t_.priv_mode && is_raw(in.rd);
        bool taken = false;
        switch (in.rs1) {
        case 0: taken = v != NIL && v != 0; break;                          // BR.T
        case 1: taken = v == NIL; break;                                    // BR.NIL
        case 2: taken = !raw_block && is_fixnum(v) && i64(v) < 0; break;    // BR.FIX.LT
        case 3: taken = !raw_block && v == 0; break;                        // BR.FIX.EQ
        case 4: taken = !raw_block && is_fixnum(v) && i64(v) > 0; break;    // BR.FIX.GT
        case 5: taken = v == 0; break;                                      // BR.EQ
        default: break;
        }
        if (taken) next_pc = t_.pc + u64(in.imm16) * 4;
        return Flow::Next;
    }

    // ---- Stack ----
    case OP_PUSH_POP:
        if (in.func == 0) {
            if (t_.priv_mode && is_raw(in.rd)) return raise(TRAP_NOT_REF);
            r[REG_SP] -= 8;
            if (!store_word(m_, tile_, r[REG_SP], r[in.rd])) return Flow::Stop;
        } else if (in.func == 1) {
            u64 v;
            if (!load_word(m_, tile_, r[REG_SP], v)) return Flow::Stop;
            r[in.rd] = v;
            clear_raw(in.rd);
            r[REG_SP] += 8;
        } else if (in.func == 2) {  // PUSH.RAW
            i128 new_rsp = i128(t_.rsp) - 8;
            if (new_rsp < i128(t_.rsp_base)) return raise(TRAP_STACK_OVERFLOW);
            if (t_.rsp > t_.rsp_limit) return raise(TRAP_STACK_UNDERFLOW);
            if (!store_word(m_, tile_, u64(new_rsp), r[in.rd])) return Flow::Stop;
            t_.rsp = u64(new_rsp);
        } else if (in.func == 3) {  // POP.RAW
            if (t_.rsp < t_.rsp_base) return raise(TRAP_STACK_OVERFLOW);
            if (i128(t_.rsp) + 8 > i128(t_.rsp_limit)) return raise(TRAP_STACK_UNDERFLOW);
            u64 v;
            if (!load_word(m_, tile_, t_.rsp, v)) return Flow::Stop;
            r[in.rd] = v;
            set_raw(in.rd);
            t_.rsp += 8;
        }
        return Flow::Next;
    case OP_PUSH_MULTI: {
        // Format I: rd = bank of 16 registers, 0 or 1, imm16 = register mask.
        unsigned base = in.rd * 16;
        u64 mask = u64(in.imm16) & 0xFFFF;
        u64 bank_raw = (u64(t_.raw_mask) >> base) & 0xFFFF;
        if (t_.priv_mode && (bank_raw & mask) != 0) return raise(TRAP_NOT_REF);
        for (unsigned i = 0; i < 16; ++i) {
            if (mask & (1u << i)) {
                r[REG_SP] -= 8;
                if (!store_word(m_, tile_, r[REG_SP], r[base + i])) return Flow::Stop;
            }
        }
        return Flow::Next;
    }
    case OP_POP_MULTI: {
        unsigned base = in.rd * 16;
        u64 mask = u64(in.imm16) & 0xFFFF;
        for (int i = 15; i >= 0; --i) {
            if (mask & (1u << i)) {
                u64 v;
                if (!load_word(m_, tile_, r[REG_SP], v)) return Flow::Stop;
                r[base + unsigned(i)] = v;
                clear_raw(base + unsigned(i));
                r[REG_SP] += 8;
            }
        }
        return Flow::Next;
    }

    // ---- System ----
    case OP_TRAP: {
        uint32_t code = uint32_t(in.raw26 & 0xFF);
        if (code >= SYSTEM_TRAPS) return system_trap(code);
        // A trap for the trap table: the instruction's whole work, so it
        // resumes after itself, as a system call returns.
        raise(code);
        m_.trap.resumes = true;
        m_.trap.resume_pc = next_pc;
        return Flow::Trap;
    }
    case OP_ERET:
        // ERET (func 0) resumes at the saved PC, so a fault runs again;
        // ERET.NEXT (func 1) resumes after it (spec/03-core.md section 6.3).
        if (!t_.in_trap) return raise(TRAP_UNIMPLEMENTED);
        t_.in_trap = false;
        t_.priv_mode = t_.saved_priv_mode;
        next_pc = in.func == FUNC_ERET_NEXT ? t_.trap_pc + 4 : t_.trap_pc;
        return Flow::Next;
    case OP_SYS_INFO: {
        // Bits 25:21 name Rd, bits 20:16 select what is read.
        u64 v;
        switch (in.rs1) {
        case 0: v = t_.tile_id; break;
        case 1: v = t_.thread_id; break;
        case 2: v = tile_.cycles; break;  // the cycles the core spent before this instruction
        case 3: v = t_.trap_cause; break;
        case 4: v = t_.trap_pc; break;
        case 5: v = tile_.card_table_base; break;
        case 6: v = tile_.card_shift; break;
        case 7: v = tile_.gen_boundary; break;
        case 8: v = tile_.queue_base; break;
        case 10: {
            const u64 ctr = u64(in.imm16) & 0x1F;
            v = ctr < PERF_COUNTERS ? tile_.perf[ctr] : 0;
            break;
        }
        case 15: v = t_.instret; break;  // the instructions retired before this one
        default:
            v = 0;  // GC status and scan results: no engines are modeled
            break;
        }
        r[in.rd] = v;
        set_raw(in.rd);
        return Flow::Next;
    }
    case OP_HALT_NOP:
        if (((in.raw26 >> 21) & 0x1F) == 0) t_.halted = true;  // else NOP
        return Flow::Next;

    // ---- Tagged arithmetic ----
    case OP_ARITH_FIX: {
        u64 a = r[in.rs1], b = r[in.rs2];
        if ((t_.priv_mode && (is_raw(in.rs1) || is_raw(in.rs2))) || !is_fixnum(a) || !is_fixnum(b))
            return raise(TRAP_NOT_FIXNUM);
        switch (in.func) {
        case 0: {
            i64 s;
            if (__builtin_add_overflow(i64(a), i64(b), &s)) return raise(TRAP_FIXNUM_OVERFLOW);
            r[in.rd] = u64(s);
            break;
        }
        case 1: {
            i64 s;
            if (__builtin_sub_overflow(i64(a), i64(b), &s)) return raise(TRAP_FIXNUM_OVERFLOW);
            r[in.rd] = u64(s);
            break;
        }
        case 2: {
            // untag(a) times the tagged b is the tagged product.
            i64 p;
            if (__builtin_mul_overflow(untag_fixnum(a), i64(b), &p))
                return raise(TRAP_FIXNUM_OVERFLOW);
            r[in.rd] = u64(p);
            break;
        }
        case 3: {
            if (b == 0) return raise(TRAP_DIVIDE_BY_ZERO);
            i64 va = untag_fixnum(a), vb = untag_fixnum(b);
            u64 q = (va < 0 ? 0 - u64(va) : u64(va)) / (vb < 0 ? 0 - u64(vb) : u64(vb));
            bool negative = (va < 0) != (vb < 0);
            if (!negative && q >= u64(FIXNUM_LIMIT)) return raise(TRAP_FIXNUM_OVERFLOW);
            r[in.rd] = tag_fixnum(negative ? -i64(q) : i64(q));
            break;
        }
        default:
            break;
        }
        clear_raw(in.rd);
        return Flow::Next;
    }
    case OP_ADD_FIX_IMM: {
        u64 a = r[in.rs1];
        if ((t_.priv_mode && is_raw(in.rs1)) || !is_fixnum(a)) return raise(TRAP_NOT_FIXNUM);
        i64 s;
        if (__builtin_add_overflow(i64(a), in.imm16, &s)) return raise(TRAP_FIXNUM_OVERFLOW);
        r[in.rd] = u64(s);
        clear_raw(in.rd);
        return Flow::Next;
    }
    case OP_CMP_TAGGED: {
        u64 a = r[in.rs1], b = r[in.rs2];
        if (t_.priv_mode && (is_raw(in.rs1) || is_raw(in.rs2))) return raise(TRAP_NOT_REF);
        if (in.func == 0) {
            if (is_fixnum(a) && is_fixnum(b)) {
                i64 va = i64(a), vb = i64(b);
                r[in.rd] = tag_fixnum(va < vb ? -1 : va == vb ? 0 : 1);
            } else if ((a & 7) == (b & 7)) {
                r[in.rd] = tag_fixnum(a == b ? 0 : 1);
            } else {
                return raise(TRAP_TYPE_MISMATCH);
            }
        } else if (in.func == 1) {
            r[in.rd] = a == b ? T : NIL;
        }
        clear_raw(in.rd);
        return Flow::Next;
    }
    case OP_TST: {
        if (t_.priv_mode && is_raw(in.rs1)) return raise(TRAP_NOT_REF);
        u64 v = r[in.rs1];
        bool m = false;
        switch (u64(in.imm16) & 7) {
        case 0: m = is_fixnum(v); break;
        case 1: m = (v & 3) == 1; break;
        case 2: m = (v & 7) == 3; break;
        case 3: m = (v & 7) == 5; break;
        case 4: m = v == NIL; break;
        case 5: m = (v & 0xFF) == 0x35; break;
        case 6: m = (v & 0xFF) == 0x3D; break;
        case 7: m = (v & 7) == 7; break;
        }
        r[in.rd] = m ? T : NIL;
        clear_raw(in.rd);
        return Flow::Next;
    }

    case OP_PREFETCH_REF: case OP_PREFETCH_FLD: case OP_PREFETCH_CDR: case OP_GATHER_PRE:
        return Flow::Next;

    // ---- Allocation ----
    case OP_ALLOC: {
        unsigned rd = unsigned(in.raw26 >> 21) & 0x1F;
        i64 n_words = i64(in.raw26 >> 16) & 0x1F;
        return alloc_object(rd, i128(1 + n_words) * 8, in.raw26 & 0xFFFF, n_words, false, 0);
    }
    case OP_ALLOC_CONS: {
        unsigned rd = unsigned(in.raw26 >> 21) & 0x1F;
        if (t_.priv_mode && ((in.rs1 != 0 && is_raw(in.rs1)) || (in.rs2 != 0 && is_raw(in.rs2))))
            return raise(TRAP_NOT_REF);
        u64 car = in.rs1 != 0 ? r[in.rs1] : NIL;  // register 0 stands for nil
        u64 cdr = in.rs2 != 0 ? r[in.rs2] : NIL;
        return alloc_cons(rd, car, cdr);
    }
    case OP_ALLOCV: {
        unsigned rd = unsigned(in.raw26 >> 21) & 0x1F;
        unsigned rs_len = unsigned(in.raw26 >> 16) & 0x1F;
        u64 length = r[rs_len];
        if ((t_.priv_mode && is_raw(rs_len)) || !is_fixnum(length)) return raise(TRAP_NOT_FIXNUM);
        // Rev 0.2: valid length runs 0 .. (2^48 - 2); size = len + 1.
        // size <= 65,535 uses 1-word header; size > 65,535 uses 2-word extended header.
        const i64 len = untag_fixnum(length);
        constexpr i64 MAX_ALLOCV_LEN = (i64(1) << 48) - 2;
        if (len < 0 || len > MAX_ALLOCV_LEN) return raise(TRAP_BAD_LENGTH);
        const u64 size = u64(len) + 1;
        const u64 tmpl_idx = in.raw26 & 0xFFFF;
        if (size <= 0xFFFF) {
            return alloc_object(rd, (1 + i128(size)) * 8, tmpl_idx, i64(size), true, length);
        }
        const i128 total_bytes = (2 + i128(size)) * 8;
        u64 addr;
        Flow f = bump_alloc(total_bytes, addr);
        if (f != Flow::Next) return f;
        const u64 tmpl = tmpl_idx < HEADER_TEMPLATES ? tile_.templates[tmpl_idx] : 0;
        const u64 w0 = (tmpl & 0xFFFFFFFFFF000000ull) | (0xFFFFull << 8) | (HDR_EXTENDED << 3) | 0b111;
        const u64 w1 = (size << 16) | (header_subtype(tmpl) << 3) | 0b111;
        if (!store_word(m_, tile_, addr, w0)) return Flow::Stop;
        if (!store_word(m_, tile_, u128(addr) + 8, w1)) return Flow::Stop;
        for (u64 i = 0; i < size; ++i) {
            if (!store_word(m_, tile_, u128(addr) + 16 + u128(i) * 8, 0)) return Flow::Stop;
        }
        if (!store_word(m_, tile_, u128(addr) + 16, length)) return Flow::Stop;
        reg(rd) = make_ref(addr, false);
        clear_raw(rd);
        tile_.perf[CTR_ALLOC_COUNT] += 1;
        tile_.perf[CTR_ALLOC_BYTES] += u64(total_bytes);
        return Flow::Next;
    }
    case OP_ALLOC_CLOSURE: {
        unsigned rd = unsigned(in.raw26 >> 21) & 0x1F;
        u64 code_ptr = r[(in.raw26 >> 16) & 0x1F];
        i64 n_words = 1 + (i64(in.raw26 >> 11) & 0x1F);  // the code entry, then the env
        return alloc_object(rd, i128(1 + n_words) * 8, 1, n_words, true, code_ptr);
    }

    // ---- Family 8: Capability Mode (REQUIRED) ----
    case OP_CAP: {
        switch (in.func) {
        case 0: {  // MKCAP Rd, Rs_ref, Rs_bounds, Rs_perms (Supervisor only)
            if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
            u64 src = r[in.rs1];
            if (!is_any_ref(src)) return raise(TRAP_NOT_REF);
            u64 target = src & ~REF_CAP_MASK;
            if (src & CAP_BOUNDED_BIT) {
                if (!load_word(m_, tile_, u128(ref_address(src)) + 8, target)) return Flow::Stop;
                if (!is_any_ref(target)) return raise(TRAP_NOT_REF);
                target &= ~REF_CAP_MASK;
            }
            const u64 bounds = r[in.rs2];
            const u64 base = bounds & 0xFFFFFFFFull;
            const u64 len = (bounds >> 32) & 0xFFFFFFFFull;
            const unsigned rs_perms = unsigned((in.raw26 >> 1) & 0x1F);
            const u64 perms = r[rs_perms] & 0x1F;
            return alloc_cap_desc(in.rd, target, base, len, perms);
        }
        case 1: {  // CHKCAP Rs_cap, #perm
            u64 cap = r[in.rs1];
            if ((t_.priv_mode && is_raw(in.rs1)) || !is_any_ref(cap)) return raise(TRAP_NOT_REF);
            bool sealed = false;
            u64 eff_perms = 0;
            if (cap & CAP_BOUNDED_BIT) {
                u64 w4;
                if (!load_word(m_, tile_, u128(ref_address(cap)) + 32, w4)) return Flow::Stop;
                sealed = ((w4 >> 5) & 1u) != 0;
                eff_perms = cap_bounded_eff_perms(cap, w4 & 0x1F);
            } else {
                eff_perms = cap_fast_perms(cap);
            }
            const u64 req = in.rs2 & 0x1F;
            if (sealed || (eff_perms & req) != req) return raise(TRAP_CAPABILITY_VIOL);
            return Flow::Next;
        }
        case 2: {  // NARROW Rd, Rs_cap, Rs_new_bounds [, #perm_clear]
            u64 cap = r[in.rs1];
            if ((t_.priv_mode && is_raw(in.rs1)) || !is_any_ref(cap)) return raise(TRAP_NOT_REF);
            const u64 bounds = r[in.rs2];
            const u64 rel_base = bounds & 0xFFFFFFFFull;
            const u64 new_len = (bounds >> 32) & 0xFFFFFFFFull;
            const u64 perm_clear = (in.raw26 >> 1) & 0x1F;
            u64 target, old_base, old_len, old_perms;
            bool sealed;
            Flow f = resolve_cap_source(cap, target, old_base, old_len, old_perms, sealed);
            if (f != Flow::Next) return f;
            if (sealed || (rel_base + new_len > old_len)) return raise(TRAP_CAPABILITY_VIOL);
            const u64 final_base = old_base + rel_base;
            if (final_base < old_base) return raise(TRAP_CAPABILITY_VIOL);
            const u64 final_perms = old_perms & ~perm_clear;
            return alloc_cap_desc(in.rd, target, final_base, new_len, final_perms);
        }
        case 3: {  // SEAL Rd, Rs_cap, Rs_type
            u64 cap = r[in.rs1];
            if ((t_.priv_mode && is_raw(in.rs1)) || !is_any_ref(cap)) return raise(TRAP_NOT_REF);
            u64 seal_type = 0;
            Flow f = resolve_seal_type(in.rs2, r[in.rs2], seal_type);
            if (f != Flow::Next) return f;
            u64 target, old_base, old_len, old_perms;
            bool sealed;
            f = resolve_cap_source(cap, target, old_base, old_len, old_perms, sealed);
            if (f != Flow::Next) return f;
            if (sealed) return raise(TRAP_CAPABILITY_VIOL);
            const u64 w4 = (seal_type << 32) | (u64(1) << 5) | (old_perms & 0x1F);
            return alloc_cap_desc(in.rd, target, old_base, old_len, w4);
        }
        case 4: {  // UNSEAL Rd, Rs_cap, Rs_type
            u64 cap = r[in.rs1];
            if ((t_.priv_mode && is_raw(in.rs1)) || !is_any_ref(cap)) return raise(TRAP_NOT_REF);
            if ((cap & CAP_BOUNDED_BIT) == 0) return raise(TRAP_CAPABILITY_VIOL);
            u64 seal_type = 0;
            Flow f = resolve_seal_type(in.rs2, r[in.rs2], seal_type);
            if (f != Flow::Next) return f;
            const u64 d = ref_address(cap);
            u64 target, old_base, old_len, old_w4;
            if (!load_word(m_, tile_, u128(d) + 8, target)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 16, old_base)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 24, old_len)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 32, old_w4)) return Flow::Stop;
            if (((old_w4 >> 5) & 1u) == 0 || ((old_w4 >> 32) & 0xFFFFFFFFull) != seal_type)
                return raise(TRAP_CAPABILITY_VIOL);
            const u64 w4 = old_w4 & 0x1F;
            return alloc_cap_desc(in.rd, target & ~REF_CAP_MASK, old_base, old_len, w4);
        }
        default:
            return raise(TRAP_UNIMPLEMENTED);
        }
    }

    // ---- Tagged field access ----
    case OP_LD: case OP_LD_CAR_CDR: {
        u64 obj = r[in.rs1];
        if ((t_.priv_mode && is_raw(in.rs1)) || !is_any_ref(obj)) return raise(TRAP_NOT_REF);
        const u64 field = in.op == OP_LD ? (u64(in.imm16) & 0x1F) : (u64(in.imm16) & 1);
        u64 target_ref = obj;
        u64 base_off = 0;
        bool is_ro = false;
        if (obj & CAP_BOUNDED_BIT) {
            const u64 d = ref_address(obj);
            u64 len = 0, w4 = 0;
            if (!load_word(m_, tile_, u128(d) + 8, target_ref)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 16, base_off)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 24, len)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
            const bool sealed = ((w4 >> 5) & 1u) != 0;
            const u64 eff = cap_bounded_eff_perms(obj, w4 & 0x1F);
            if (sealed || (eff & PERM_R) == 0) return raise(TRAP_CAPABILITY_VIOL);
            if (in.op == OP_LD_CAR_CDR) {
                if (!is_cons_ref(target_ref)) return raise(TRAP_NOT_CONS);
                if (field >= len || base_off + field < base_off) return raise(TRAP_CAPABILITY_VIOL);
            } else {
                if (field >= len || base_off + field < base_off) return raise(TRAP_CAPABILITY_VIOL);
                if (!is_any_ref(target_ref)) return raise(TRAP_NOT_REF);
            }
            is_ro = (eff & PERM_W) == 0;
        } else {
            const u64 perms = cap_fast_perms(obj);
            if ((perms & PERM_R) == 0) return raise(TRAP_CAPABILITY_VIOL);
            is_ro = (perms & PERM_W) == 0;
        }
        const u64 target_addr = ref_address(target_ref);
        u64 payload_base = 8;
        if (in.op == OP_LD) {
            u64 w0;
            if (!load_word(m_, tile_, target_addr, w0)) return Flow::Stop;
            if (is_header(w0) && header_subtype(w0) == HDR_EXTENDED) payload_base = 16;
        }
        const u64 field_addr = target_addr + payload_base + (base_off + field) * 8;
        u64 v;
        if (!load_word(m_, tile_, field_addr, v)) return Flow::Stop;
        // A reference loaded from the shared heap names the shared heap, or
        // the load traps and leaves its destination as it was.
        if (shared_route(m_, field_addr) && is_any_ref(v) && !in_shared_heap(m_, ref_address(v)))
            return raise(TRAP_SHARED_REF);
        r[in.rd] = propagate_ro_word(is_ro, v);
        clear_raw(in.rd);
        return Flow::Next;
    }
    case OP_ST: case OP_ST_WB: case OP_ST_CAR_CDR: {
        // Format S: Rs (the object) in rd, Rt (the value) in rs1, the field
        // in rs2.  ST stores without the barrier; ST.WB, ST.CAR and ST.CDR
        // run it after the store.
        u64 obj = r[in.rd], val = r[in.rs1];
        if ((t_.priv_mode && (is_raw(in.rd) || is_raw(in.rs1))) || !is_any_ref(obj))
            return raise(TRAP_NOT_REF);
        const u64 field = in.op == OP_ST_CAR_CDR ? (u64(in.rs2) & 1) : u64(in.rs2);
        u64 target_ref = obj;
        u64 base_off = 0;
        if (obj & CAP_BOUNDED_BIT) {
            const u64 d = ref_address(obj);
            u64 len = 0, w4 = 0;
            if (!load_word(m_, tile_, u128(d) + 8, target_ref)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 16, base_off)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 24, len)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
            const bool sealed = ((w4 >> 5) & 1u) != 0;
            const u64 eff = cap_bounded_eff_perms(obj, w4 & 0x1F);
            if (sealed || (eff & PERM_W) == 0 || (is_any_ref(val) && (eff & PERM_STORE_REF) == 0))
                return raise(TRAP_CAPABILITY_VIOL);
            if (in.op == OP_ST_CAR_CDR) {
                if (!is_cons_ref(target_ref)) return raise(TRAP_NOT_CONS);
                if (field >= len || base_off + field < base_off) return raise(TRAP_CAPABILITY_VIOL);
            } else {
                if (field >= len || base_off + field < base_off) return raise(TRAP_CAPABILITY_VIOL);
                if (!is_any_ref(target_ref)) return raise(TRAP_NOT_REF);
            }
        } else {
            const u64 perms = cap_fast_perms(obj);
            if ((perms & PERM_W) == 0 || (is_any_ref(val) && (perms & PERM_STORE_REF) == 0))
                return raise(TRAP_CAPABILITY_VIOL);
        }
        const u64 target_addr = ref_address(target_ref);
        u64 w0;
        if (!load_word(m_, tile_, target_addr, w0)) return Flow::Stop;
        if (is_header(w0) && header_subtype(w0) == HDR_CAP_DESC)
            return raise(TRAP_CAPABILITY_VIOL);
        const u64 payload_base = (in.op != OP_ST_CAR_CDR && is_header(w0) && header_subtype(w0) == HDR_EXTENDED) ? 16 : 8;
        const u64 field_addr = target_addr + payload_base + (base_off + field) * 8;
        const bool shared = shared_route(m_, field_addr);
        if (shared && !shared_value(val)) return raise(TRAP_SHARED_STORE);
        if (!store_word(m_, tile_, field_addr, val)) return Flow::Stop;
        if (in.op == OP_ST) return Flow::Next;
        if (shared) {
            standin_barrier(m_, field_addr, val);
            return Flow::Next;
        }
        return write_barrier(field_addr, val);
    }
    case OP_TST_SHAPE: {
        if (t_.priv_mode && is_raw(in.rs1)) return raise(TRAP_NOT_REF);
        u64 v = r[in.rs1];
        u64 shape_test = u64(in.imm16) & 0xFFFF;
        if (is_any_ref(v)) {
            u64 target_ref = v;
            if (v & CAP_BOUNDED_BIT) {
                const u64 d = ref_address(v);
                u64 w4 = 0;
                if (!load_word(m_, tile_, u128(d) + 8, target_ref)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
                const bool sealed = ((w4 >> 5) & 1u) != 0;
                const u64 eff = cap_bounded_eff_perms(v, w4 & 0x1F);
                if (sealed || (eff & PERM_R) == 0) return raise(TRAP_CAPABILITY_VIOL);
                if (!is_any_ref(target_ref)) {
                    r[in.rd] = NIL;
                    clear_raw(in.rd);
                    return Flow::Next;
                }
            } else {
                if ((cap_fast_perms(v) & PERM_R) == 0) return raise(TRAP_CAPABILITY_VIOL);
            }
            u64 hdr;
            if (!load_word(m_, tile_, ref_address(target_ref), hdr)) return Flow::Stop;
            r[in.rd] = is_header(hdr) && (header_shape_id(hdr) & 0xFFFF) == shape_test ? T : NIL;
        } else {
            r[in.rd] = NIL;
        }
        clear_raw(in.rd);
        return Flow::Next;
    }

    // ---- Dispatch ----
    case OP_CALL_IC: case OP_TAILCALL_IC: {
        u64 receiver = r[in.rd];
        if ((t_.priv_mode && is_raw(in.rd)) || !is_any_ref(receiver)) return raise(TRAP_NOT_REF);
        u64 target_ref = receiver;
        if (receiver & CAP_BOUNDED_BIT) {
            const u64 d = ref_address(receiver);
            u64 w4 = 0;
            if (!load_word(m_, tile_, u128(d) + 8, target_ref)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
            // Sealed entry capability with PERM_X may be invoked.
            if ((w4 & PERM_X) == 0) return raise(TRAP_CAPABILITY_VIOL);
            if (!is_any_ref(target_ref)) return raise(TRAP_NOT_REF);
        } else {
            if ((cap_fast_perms(receiver) & PERM_X) == 0) return raise(TRAP_CAPABILITY_VIOL);
        }
        u64 shape;
        if (shape_of(target_ref, shape) != Flow::Next) return Flow::Stop;
        auto hit = tile_.ic.find(IcKey{t_.pc, shape});  // the call site is the PC
        if (hit == tile_.ic.end()) {
            tile_.perf[CTR_IC_MISSES] += 1;
            return raise(TRAP_IC_MISS);
        }
        tile_.perf[CTR_IC_HITS] += 1;
        if (in.op == OP_CALL_IC) {
            Flow f = push_frame(next_pc);
            if (f != Flow::Next) return f;
        }
        next_pc = hit->second;
        return Flow::Next;
    }
    case OP_IC_INSTALL: {
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        // Format R: Rs1 = receiver, Rs2 = code entry, Rd = call-site PC.
        u64 receiver = r[in.rs1], code_entry = r[in.rs2], callsite = r[in.rd];
        u64 shape = 0;
        if (is_any_ref(receiver) && shape_of(receiver, shape) != Flow::Next) return Flow::Stop;
        tile_.ic[IcKey{callsite, shape}] = code_entry;
        return Flow::Next;
    }
    case OP_CALL_DIRECT: {
        Flow f = push_frame(next_pc);
        if (f != Flow::Next) return f;
        next_pc = t_.pc + u64(in.imm16) * 4;
        return Flow::Next;
    }
    case OP_CALL_CLOSURE: {
        u64 closure = r[in.rd];
        if (t_.priv_mode && is_raw(in.rd)) return raise(TRAP_NOT_REF);
        if (!is_any_ref(closure)) return raise(TRAP_NOT_CLOSURE);
        u64 target_ref = closure;
        if (closure & CAP_BOUNDED_BIT) {
            const u64 d = ref_address(closure);
            u64 w4 = 0;
            if (!load_word(m_, tile_, u128(d) + 8, target_ref)) return Flow::Stop;
            if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
            // Sealed entry capability with PERM_X may be invoked.
            if ((w4 & PERM_X) == 0) return raise(TRAP_CAPABILITY_VIOL);
            if (!is_any_ref(target_ref)) return raise(TRAP_NOT_CLOSURE);
        } else {
            if ((cap_fast_perms(closure) & PERM_X) == 0) return raise(TRAP_CAPABILITY_VIOL);
        }
        u64 caddr = ref_address(target_ref), hdr, code_entry;
        if (!load_word(m_, tile_, caddr, hdr)) return Flow::Stop;
        if (!is_header(hdr) || header_subtype(hdr) != HDR_CLOSURE) return raise(TRAP_NOT_CLOSURE);
        if (!load_word(m_, tile_, caddr + 8, code_entry)) return Flow::Stop;
        Flow f = push_frame(next_pc);
        if (f != Flow::Next) return f;
        next_pc = code_entry;
        return Flow::Next;
    }
    case OP_CALL_REG: {
        // The target, read and capability-checked before the frame changes LR, FP and SP.
        u64 target = r[in.rd];
        if (t_.priv_mode) {
            if (is_raw(in.rd)) return raise(TRAP_NOT_REF);
            if (!is_any_ref(target)) return raise(TRAP_CAPABILITY_VIOL);
            if (target & CAP_BOUNDED_BIT) {
                const u64 d = ref_address(target);
                u64 target_ref = 0, base_off = 0, len = 0, w4 = 0;
                if (!load_word(m_, tile_, u128(d) + 8, target_ref)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 16, base_off)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 24, len)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
                const bool sealed = ((w4 >> 5) & 1u) != 0;
                const u64 tgt_addr = ref_address(target_ref);
                const u64 eff_pc = tgt_addr + base_off;
                if (sealed || (w4 & PERM_X) == 0 || !is_any_ref(target_ref) ||
                    len < 4 || eff_pc < tgt_addr)
                    return raise(TRAP_CAPABILITY_VIOL);
                target = eff_pc;
            } else {
                if ((cap_fast_perms(target) & PERM_X) == 0)
                    return raise(TRAP_CAPABILITY_VIOL);
                target = ref_address(target);
            }
        }
        Flow f = push_frame(next_pc);
        if (f != Flow::Next) return f;
        next_pc = target;
        return Flow::Next;
    }
    case OP_RET: {
        u64 ret;
        Flow f = pop_frame(ret);
        if (f != Flow::Next) return f;
        next_pc = ret;
        return Flow::Next;
    }
    case OP_JR: {
        u64 target = r[in.rd];
        if (t_.priv_mode) {
            if (is_raw(in.rd)) return raise(TRAP_NOT_REF);
            if (!is_any_ref(target)) return raise(TRAP_CAPABILITY_VIOL);
            if (target & CAP_BOUNDED_BIT) {
                const u64 d = ref_address(target);
                u64 target_ref = 0, base_off = 0, len = 0, w4 = 0;
                if (!load_word(m_, tile_, u128(d) + 8, target_ref)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 16, base_off)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 24, len)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
                const bool sealed = ((w4 >> 5) & 1u) != 0;
                const u64 tgt_addr = ref_address(target_ref);
                const u64 eff_pc = tgt_addr + base_off;
                if (sealed || (w4 & PERM_X) == 0 || !is_any_ref(target_ref) ||
                    len < 4 || eff_pc < tgt_addr)
                    return raise(TRAP_CAPABILITY_VIOL);
                target = eff_pc;
            } else {
                if ((cap_fast_perms(target) & PERM_X) == 0)
                    return raise(TRAP_CAPABILITY_VIOL);
                target = ref_address(target);
            }
        }
        next_pc = target;
        return Flow::Next;
    }
    case OP_TAILCALL_DIR:
        next_pc = t_.pc + u64(in.imm16) * 4;
        return Flow::Next;

    // ---- Messaging and atomics ----
    case OP_SEND: {
        // Format S: Rs (bits 25:21) holds the queue descriptor, a fixnum
        // tile * 4 + queue, and Rt (bits 20:16) the value.
        if (t_.priv_mode && is_raw(in.rd)) return raise(TRAP_NOT_FIXNUM);
        if (!is_fixnum(r[in.rd])) return raise(TRAP_NOT_FIXNUM);
        if (t_.priv_mode && is_raw(in.rs1)) return raise(TRAP_NOT_REF);
        i64 desc;
        Queue *q;
        if (queue_of(r[in.rd], desc, q) != Flow::Next) return Flow::Trap;
        if (q->full()) return raise(TRAP_QUEUE_FULL);
        q->push(r[in.rs1]);
        return Flow::Next;
    }
    case OP_RECV: {
        if (t_.priv_mode && is_raw(in.rs1)) return raise(TRAP_NOT_FIXNUM);
        i64 desc;
        Queue *q;
        if (queue_of(r[in.rs1], desc, q) != Flow::Next) return Flow::Trap;
        bool any = q->size() > 0;
        if (in.func != 0) {
            // TRY.RECV: Rd gets the value or nil, the register named by func
            // gets t or nil.
            if (any) { r[in.rd] = q->pop(); r[in.func] = T; }
            else { r[in.rd] = NIL; r[in.func] = NIL; }
            clear_raw(in.rd);
            clear_raw(in.func);
        } else if (any) {
            r[in.rd] = q->pop();
            clear_raw(in.rd);
        } else {
            // RECV on an empty queue stalls the thread until the queue holds
            // a word, to run the RECV again.
            t_.stalled = true;
            t_.stall_queue = desc;
            next_pc = t_.pc;
        }
        return Flow::Next;
    }
    case OP_CAS_TAGGED: {
        // Format X: Rd, Rs_addr (bits 20:16), Rs_expected (15:11),
        // Rt_new (10:6).
        if (t_.priv_mode && (is_raw(in.rs1) || is_raw(in.rs2) || is_raw(in.func)))
            return raise(TRAP_NOT_REF);
        u64 a = r[in.rs1];
        u64 exp = r[in.rs2];
        u64 nv = r[in.func];
        if (t_.priv_mode && !is_any_ref(a)) return raise(TRAP_CAPABILITY_VIOL);
        u64 addr = 0;
        if (is_any_ref(a)) {
            if (a & CAP_BOUNDED_BIT) {
                const u64 d = ref_address(a);
                u64 target_ref = 0, base_off = 0, len = 0, w4 = 0;
                if (!load_word(m_, tile_, u128(d) + 8, target_ref)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 16, base_off)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 24, len)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
                const bool sealed = ((w4 >> 5) & 1u) != 0;
                const u64 eff = cap_bounded_eff_perms(a, w4 & 0x1F);
                if (sealed || (eff & PERM_R) == 0 || (eff & PERM_W) == 0 ||
                    (is_any_ref(nv) && (eff & PERM_STORE_REF) == 0) ||
                    !is_any_ref(target_ref) || len < 1)
                    return raise(TRAP_CAPABILITY_VIOL);
                const u64 target_addr = ref_address(target_ref);
                u64 w0;
                if (!load_word(m_, tile_, target_addr, w0)) return Flow::Stop;
                if (is_header(w0) && header_subtype(w0) == HDR_CAP_DESC)
                    return raise(TRAP_CAPABILITY_VIOL);
                const u64 payload_base = (is_header(w0) && header_subtype(w0) == HDR_EXTENDED) ? 16 : 8;
                addr = target_addr + payload_base + base_off * 8;
            } else {
                const u64 perms = cap_fast_perms(a);
                if ((perms & PERM_R) == 0 || (perms & PERM_W) == 0 ||
                    (is_any_ref(nv) && (perms & PERM_STORE_REF) == 0))
                    return raise(TRAP_CAPABILITY_VIOL);
                addr = ref_address(a);
            }
        } else {
            addr = a & ~7ull;
        }
        const bool shared = shared_route(m_, addr);
        u64 old;
        if (!load_word(m_, tile_, addr, old)) return Flow::Stop;
        if (is_header(old) && header_subtype(old) == HDR_CAP_DESC)
            return raise(TRAP_CAPABILITY_VIOL);
        if (shared && is_any_ref(old) && !in_shared_heap(m_, ref_address(old)))
            return raise(TRAP_SHARED_REF);
        if (old == exp) {
            if (shared && !shared_value(nv)) return raise(TRAP_SHARED_STORE);
            if (!store_word(m_, tile_, addr, nv)) return Flow::Stop;
            if (shared) standin_barrier(m_, addr, nv);
            else if (is_any_ref(nv) && write_barrier(addr, nv) != Flow::Next) return Flow::Stop;
            r[in.rd] = T;
        } else {
            r[in.rd] = NIL;
        }
        clear_raw(in.rd);
        return Flow::Next;
    }
    case OP_FAA_FENCE: {
        if (in.func == 0x1F) return Flow::Next;  // FENCE.GC: nothing is pending
        if (t_.priv_mode && is_raw(in.rs1)) return raise(TRAP_NOT_REF);
        if (t_.priv_mode && is_raw(in.rs2)) return raise(TRAP_NOT_FIXNUM);
        u64 a = r[in.rs1];
        u64 delta = r[in.rs2];
        if (t_.priv_mode && !is_any_ref(a)) return raise(TRAP_CAPABILITY_VIOL);
        u64 addr = 0;
        if (is_any_ref(a)) {
            if (a & CAP_BOUNDED_BIT) {
                const u64 d = ref_address(a);
                u64 target_ref = 0, base_off = 0, len = 0, w4 = 0;
                if (!load_word(m_, tile_, u128(d) + 8, target_ref)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 16, base_off)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 24, len)) return Flow::Stop;
                if (!load_word(m_, tile_, u128(d) + 32, w4)) return Flow::Stop;
                const bool sealed = ((w4 >> 5) & 1u) != 0;
                const u64 eff = cap_bounded_eff_perms(a, w4 & 0x1F);
                if (sealed || (eff & PERM_R) == 0 || (eff & PERM_W) == 0 ||
                    !is_any_ref(target_ref) || len < 1)
                    return raise(TRAP_CAPABILITY_VIOL);
                const u64 target_addr = ref_address(target_ref);
                u64 w0;
                if (!load_word(m_, tile_, target_addr, w0)) return Flow::Stop;
                if (is_header(w0) && header_subtype(w0) == HDR_CAP_DESC)
                    return raise(TRAP_CAPABILITY_VIOL);
                const u64 payload_base = (is_header(w0) && header_subtype(w0) == HDR_EXTENDED) ? 16 : 8;
                addr = target_addr + payload_base + base_off * 8;
            } else {
                const u64 perms = cap_fast_perms(a);
                if ((perms & PERM_R) == 0 || (perms & PERM_W) == 0)
                    return raise(TRAP_CAPABILITY_VIOL);
                addr = ref_address(a);
            }
        } else {
            addr = a & ~7ull;
        }
        u64 old;
        if (!load_word(m_, tile_, addr, old)) return Flow::Stop;
        if (is_header(old) && header_subtype(old) == HDR_CAP_DESC)
            return raise(TRAP_CAPABILITY_VIOL);
        if (!is_fixnum(old) || !is_fixnum(delta)) return raise(TRAP_NOT_FIXNUM);
        if (!store_word(m_, tile_, addr, old + delta)) return Flow::Stop;
        r[in.rd] = old;
        clear_raw(in.rd);
        return Flow::Next;
    }

    // ---- Movement engine enqueue / poll / await ----
    case OP_ENQ_SCAN: case OP_ENQ_COPY: case OP_ENQ_FIXUP:
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        return raise(TRAP_UNIMPLEMENTED);

    case OP_ENQ_COMPACT: {
        const u64 sub = u64(in.imm16) & 0xFFFF;
        if (sub == 1) {
            // POLL.ENGINE Rd, Rs_descriptor: no async engine active in C++ model
            r[in.rd] = T;
            clear_raw(in.rd);
            return Flow::Next;
        }
        if (sub == 2) {
            // AWAIT.ENGINE Rs_descriptor: engine already idle
            return Flow::Next;
        }
        // sub == 0: ENQ.COMPACT (Supervisor only)
        if (t_.priv_mode) return raise(TRAP_PRIVILEGE);
        return raise(TRAP_UNIMPLEMENTED);
    }

    default:
        return raise(TRAP_UNIMPLEMENTED);
    }
}

}  // namespace

Model::Model(const Config &config_)
    : config(config_), first_tile_id(config_.tile_id),
      queue_depth(size_t(config_.queue_depth)) {
    init_tiles();
    link.ranges.assign(size_t(config.lend_ranges), LentRange{});
    link.lend_staged.assign(size_t(config.lend_ranges), Extent{});
}

void Model::init_tiles() {
    // Each tile starts over, so nothing of an earlier run survives: memory,
    // threads, tables and counters alike.  Once the tiles exist their
    // storage is reused, so a reset allocates nothing.
    tiles.resize(size_t(config.tiles));
    // The cluster's shared memory and the bump pointer of an old
    // generation in it, which every tile's collection advances
    shared.assign(config.tile_mem < config.mem ? size_t(config.mem / 8) : 0, 0);
    shared_oldgen_ptr = config.oldgen_base;
    for (size_t i = 0; i < tiles.size(); ++i) {
        Tile &tile = tiles[i];
        tile.id = config.tile_id + i;
        tile.mem_size = config.mem;
        tile.mem.assign(size_t(config.tile_mem / 8), 0);
        tile.current = 0;
        std::fill(std::begin(tile.templates), std::end(tile.templates), 0);
        tile.gc_count = 0;
        tile.instruction_count = 0;
        tile.cycles = 0;
        std::fill(std::begin(tile.perf), std::end(tile.perf), 0);
        tile.card_table_base = 0;
        tile.queue_base = 0;
        std::fill(std::begin(tile.thread_args), std::end(tile.thread_args), 0);
        tile.ic.clear();
        tile.nursery_base = config.nursery_base;
        tile.nursery_size = config.nursery_size;
        tile.oldgen_base = config.oldgen_base;
        tile.oldgen_size = config.oldgen_size;
        tile.oldgen_ptr = config.oldgen_base;
        tile.card_shift = config.card_shift;
        // The barrier counts addresses at or above the boundary as old, so
        // it starts at the nursery's end, with old-gen above.
        tile.gen_boundary = config.nursery_base + config.nursery_size;
        card_table_reset(tile);
        for (Queue &q : tile.queues) q.reset(queue_depth);
        // The tile's threads share its nursery as the runtime divides it
        // (spec/04-soc.md section 4.3): each bumps its own pointer through a
        // chunk of it, nursery_chunk bytes and at most an equal slice.
        u64 n = config.threads;
        u64 slice = (config.nursery_size / n) & ~7ull;
        tile.nursery_chunk = std::min(config.nursery_chunk, slice);
        tile.threads.assign(size_t(n), Thread{});
        for (u64 tid = 0; tid < n; ++tid) {
            Thread &t = tile.threads[size_t(tid)];
            t.tile_id = tile.id;
            t.thread_id = tid;
        }
        fresh_chunks(tile);
        // The default templates: a cons, a closure and a vector.
        tile.templates[0] = make_header(HDR_CONS, 2, 0);
        tile.templates[1] = make_header(HDR_CLOSURE, 0, 1);
        tile.templates[2] = make_header(HDR_VECTOR, 0, 2);
    }
    profile_restart();
}

void Model::reset_chiplet() {
    init_tiles();
    // LM-1's runtime loses everything it keeps in LM-1's memory.  The test
    // hook's record of the stand-in's writes is the test's, not LM-1's, so
    // it outlives the reset that ends a recovery test's hold.
    bool tracing = standin.tracing;
    std::vector<std::pair<u64, u64>> trace = std::move(standin.trace);
    standin = Standin{};
    standin.tracing = tracing;
    standin.trace = std::move(trace);
    for (Tile &tile : tiles) {
        for (Thread &t : tile.threads) t.halted = true;
    }
    trap = {};
    stop = {};
    // The lend table keeps its storage; its entries are cleared.
    std::vector<LentRange> ranges = std::move(link.ranges);
    std::vector<Extent> lend_staged = std::move(link.lend_staged);
    link = Link{};
    ranges.assign(size_t(config.lend_ranges), LentRange{});
    lend_staged.assign(size_t(config.lend_ranges), Extent{});
    link.ranges = std::move(ranges);
    link.lend_staged = std::move(lend_staged);
}

Tile *Model::tile_by_id(i64 id) {
    if (id < 0 || u64(id) < first_tile_id) return nullptr;
    u64 index = u64(id) - first_tile_id;
    return index < tiles.size() ? &tiles[size_t(index)] : nullptr;
}

const Tile *Model::tile_by_id(i64 id) const {
    return const_cast<Model *>(this)->tile_by_id(id);
}

Flow Model::memory_fault(u128 address) {
    stop.stop = LM1C_STOP_MEMORY;
    stop.address = address > ~0ull ? ~0ull : u64(address);
    return Flow::Stop;
}

Flow Model::host_failure() {
    stop.stop = LM1C_STOP_HOST;
    return Flow::Stop;
}

void Model::fresh_chunks(Tile &tile) {
    for (size_t tid = 0; tid < tile.threads.size(); ++tid) {
        Thread &t = tile.threads[tid];
        t.slice_base = tile.nursery_base + tid * tile.nursery_chunk;
        t.regs[REG_NP] = t.slice_base;
        t.regs[REG_NL] = t.slice_base + tile.nursery_chunk;
    }
    tile.nursery_free = tile.nursery_base + tile.threads.size() * tile.nursery_chunk;
}

void card_table_reset(Tile &tile) {
    u64 entries = tile.card_shift < 64 ? tile.mem_size >> tile.card_shift : 0;
    tile.cards.assign(size_t(entries), 0);
}

// Charges the core the cycles of an instruction that READ data memory or not
// and raised a trap or not, by the timing model (timing.h, spec/02-isa.md
// section 11.6), and counts its memory stall cycles and nursery overflow
// (Emulator._charge).  The reads that wait are those of the loads, the
// header reads and the atomics; the stack's, POP's, POP.MULTI's and RET's,
// come from the stack cache and wait none.
static void charge(Model &m, Tile &tile, const Inst &in, bool read, bool trapped) {
    bool waits = false;
    switch (in.op) {
    case OP_LD: case OP_LD_CAR_CDR: case OP_LDR: case OP_LDR_RAW: case OP_LDB: case OP_LDH: case OP_LDW:
    case OP_TST_SHAPE: case OP_CALL_IC: case OP_TAILCALL_IC: case OP_IC_INSTALL:
    case OP_CALL_CLOSURE: case OP_CAS_TAGGED: case OP_FAA_FENCE:
        waits = read;
        break;
    default:
        break;
    }
    const u64 latency = waits ? timing::MEMORY_LATENCY : 0;
    u64 cycles;
    if (trapped) {
        cycles = timing::ISSUE + latency + timing::TRAP_ENTRY;
        if (m.trap.code == TRAP_NURSERY_OVERFLOW) tile.perf[CTR_NURSERY_OVERFLOWS] += 1;
    } else {
        cycles = timing::ISSUE;
        if (in.op == OP_ARITH_FIX && in.func == 2) cycles = timing::MUL;           // MUL.FIX
        if (in.op == OP_ARITH_FIX && in.func == 3) cycles = timing::DIV;           // DIV.FIX
        if (in.op == OP_ARITH_RAW && in.func == 2) cycles = timing::MUL;           // MUL
        if (in.op == OP_ARITH_RAW && (in.func == 3 || in.func == 4)) cycles = timing::DIV;  // DIV, MOD
        if (in.op == OP_ALLOCV) cycles = timing::ALLOCV;
        cycles += latency + timing::BARRIER_MARK * m.marks;
    }
    tile.cycles += cycles;
    tile.perf[CTR_MEMORY_STALLS] += latency;
}

// One step of a thread, a turn of the reference's run loop.  A trap below
// 0x80 vectors through the thread's trap table (Emulator._take_trap): ERET
// resumes a fault at the faulting instruction and an explicit TRAP after
// itself.  TRAP_NURSERY_OVERFLOW with no handler in the table is answered as
// the runtime answers it (spec/04-soc.md section 4.3), after which the
// allocation is retried: a fresh chunk for the thread from the nursery's
// free space, the allocation's size at least, while any is left, and a minor
// collection only when none is.  When the thread's chunk is already empty
// and no thread has taken free space since the last collection, no
// collection makes room, and the trap stands.
//
// Once fetched, the instruction has issued, and the timing model charges the
// core its cycles whatever becomes of it (charge, Emulator._step).  It
// retires, and adds one to the thread's INSTRET, when it has done its work:
// a fault and a RECV that waits retire nothing, and an explicit TRAP retires
// before its trap is taken, whether a handler answers it or not.
Flow Model::step(Tile &tile, Thread &t) {
    u64 raw;
    if (!load_u32(*this, tile, t.pc, raw)) return Flow::Stop;
    tile.instruction_count += 1;
    u64 next_pc = t.pc + 4;
    const Inst inst = decode(raw);
    const u64 reads = data_reads;
    marks = 0;
    Executor ex(*this, tile, t);
    Flow f = ex.execute(inst, next_pc);
    if ((f == Flow::Next && !t.stalled) || (f == Flow::Trap && trap.resumes)) t.instret += 1;
    if (f != Flow::Stop) charge(*this, tile, inst, data_reads != reads, f == Flow::Trap);
    if (f == Flow::Trap) {
        uint32_t code = trap.code;
        if (t.in_trap) {
            // Fail-closed double-trap halt (spec/03-core.md § 6.1):
            // halt without overwriting original trap_pc, trap_cause, or saved_priv_mode.
            stop.stop = LM1C_STOP_TRAP;
            stop.trap = code;
            return Flow::Stop;
        }
        bool handled_by_table = false;
        if (code == TRAP_NURSERY_OVERFLOW && t.trap_table_base != 0) {
            u64 handler;
            if (!load_word(*this, tile, u128(t.trap_table_base) + u128(code) * 8, handler))
                return Flow::Stop;
            handled_by_table = handler != 0;
        }
        if (code == TRAP_NURSERY_OVERFLOW && !handled_by_table) {
            const u128 need = (u128(trap.alloc_bytes) + 7) & ~u128(7);
            const u128 chunk = std::max<u128>(tile.nursery_chunk, need);
            if (u128(tile.nursery_free) + chunk <= u128(tile.nursery_base) + tile.nursery_size) {
                t.slice_base = tile.nursery_free;
                t.regs[REG_NP] = tile.nursery_free;
                t.regs[REG_NL] = u64(tile.nursery_free + chunk);
                tile.nursery_free = u64(tile.nursery_free + chunk);
            } else {
                const u64 fresh = tile.nursery_base + tile.threads.size() * tile.nursery_chunk;
                if (t.regs[REG_NP] == t.slice_base && tile.nursery_free == fresh) {
                    stop.stop = LM1C_STOP_TRAP;
                    stop.trap = code;
                    return Flow::Stop;
                }
                Flow c = collect(tile);
                if (c != Flow::Next) return c;
            }
            next_pc = t.pc;
        } else if (t.trap_table_base != 0 && code < SYSTEM_TRAPS) {
            t.trap_pc = trap.resumes ? trap.resume_pc : t.pc;
            t.trap_cause = code;
            t.in_trap = true;
            t.saved_priv_mode = t.priv_mode;
            t.priv_mode = false;
            u64 handler;
            if (!load_word(*this, tile, u128(t.trap_table_base) + u128(code) * 8, handler))
                return Flow::Stop;
            if (handler == 0) {
                stop.stop = LM1C_STOP_TRAP;
                stop.trap = code;
                return Flow::Stop;
            }
            next_pc = handler;
        } else {
            stop.stop = LM1C_STOP_TRAP;
            stop.trap = code;
            return Flow::Stop;
        }
    } else if (f == Flow::Stop) {
        return f;
    }
    t.pc = next_pc;
    if (config.profile != 0) profile_sample(tile, t);
    return Flow::Next;
}

}  // namespace lm1
