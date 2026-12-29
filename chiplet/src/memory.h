// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// LM-1 chiplet module: access to the memory a tile reaches.
//
// Each helper mirrors a method of the reference's Memory (emu/lm1/memory.py):
// a word access uses the word holding the address and ignores its low
// bits, and a sub-word access shifts within that word.  The tile's own
// memory lies below tile_mem and its cluster's shared memory above it
// (word_ptr).  An address outside memory, including one that a sum carried
// past 2^64, ends the run with a memory fault and returns false.
#ifndef LM1_CHIPLET_MEMORY_H
#define LM1_CHIPLET_MEMORY_H

#include "model.h"

namespace lm1 {

// An access to the shared heap of managed data, which lies in MegaPad's
// memory across the link (spec/05-memory-gc.md section 12.1): the hardware's
// shared-heap ranges classify an address before the tile's own memory does,
// and the access goes through the host-memory port.  It reaches MegaPad
// only inside a step of the chiplet module; elsewhere, and outside the
// ranges, it returns false.  A word access uses the aligned word; a
// sub-word store writes its WIDTH bits at the address.
bool link_access(Model &m, u128 addr, unsigned width, bool write, u64 &value);

inline bool shared_route(const Model &m, u128 addr) {
    return m.in_step && m.link_host != nullptr && addr <= ~0ull && in_shared_heap(m, u64(addr));
}

// Host-link address routing: shared-heap ranges (standin blocks + CTL_SHARED
// slots) always route across the link; addresses below TILE_SRAM_ALIAS_BASE
// that lie outside LM-1's local [0, tile.mem_size) also route across the link
// so booted LM-1 code can directly reach MegaPad CHIPCTRL, queues, and lent
// working memory at MegaPad's exact physical addresses.
inline bool host_link_route(const Model &m, const Tile &tile, u128 addr) {
    if (!m.in_step || m.link_host == nullptr || addr > ~0ull) return false;
    const u64 a = u64(addr);
    if (in_shared_heap(m, a)) return true;
    return a >= tile.mem_size && a < TILE_SRAM_ALIAS_BASE;
}

// A data read counts in Model::data_reads, which the timing model's memory
// latency follows; an instruction fetch, load_u32, does not.
inline bool load_word(Model &m, Tile &tile, u128 addr, u64 &out) {
    m.data_reads += 1;
    if (host_link_route(m, tile, addr)) {
        if (link_access(m, addr, 64, false, out)) return true;
        m.memory_fault(addr);
        return false;
    }
    const u64 *w = word_ptr(m, tile, addr);
    if (w == nullptr) { m.memory_fault(addr); return false; }
    out = *w;
    return true;
}

inline bool store_word(Model &m, Tile &tile, u128 addr, u64 value) {
    if (host_link_route(m, tile, addr)) {
        if (link_access(m, addr, 64, true, value)) return true;
        m.memory_fault(addr);
        return false;
    }
    u64 *w = word_ptr(m, tile, addr);
    if (w == nullptr) { m.memory_fault(addr); return false; }
    *w = value;
    return true;
}

// Instructions: the low half of a word at an address with bit 2 clear, the
// high half with it set.
inline bool load_u32(Model &m, Tile &tile, u128 addr, u64 &out) {
    const u64 *w = word_ptr(m, tile, addr);
    if (w == nullptr) { m.memory_fault(addr); return false; }
    out = (u64(addr) & 4) ? *w >> 32 : *w & 0xFFFFFFFFull;
    return true;
}

// A field of WIDTH bits at the address's byte offset within its word.  As
// in the reference, a field that would cross the word's top keeps only the
// bits inside the word.
inline bool load_bits(Model &m, Tile &tile, u128 addr, unsigned width, u64 &out) {
    m.data_reads += 1;
    unsigned shift = unsigned(u64(addr) & 7) * 8;
    u64 field = width == 64 ? ~0ull : (1ull << width) - 1;
    if (host_link_route(m, tile, addr)) {
        u64 w;
        if (!link_access(m, addr, width, false, w)) { m.memory_fault(addr); return false; }
        out = (w >> shift) & field;
        return true;
    }
    const u64 *w = word_ptr(m, tile, addr);
    if (w == nullptr) { m.memory_fault(addr); return false; }
    out = (*w >> shift) & field;
    return true;
}

inline bool store_bits(Model &m, Tile &tile, u128 addr, unsigned width, u64 value) {
    if (host_link_route(m, tile, addr)) {
        u64 v = value;
        if (link_access(m, addr, width, true, v)) return true;
        m.memory_fault(addr);
        return false;
    }
    u64 *w = word_ptr(m, tile, addr);
    if (w == nullptr) { m.memory_fault(addr); return false; }
    unsigned shift = unsigned(u64(addr) & 7) * 8;
    u64 field = (1ull << width) - 1;
    *w = (*w & ~(field << shift)) | ((value & field) << shift);
    return true;
}

inline bool load_byte(Model &m, Tile &tile, u128 addr, u64 &out) { return load_bits(m, tile, addr, 8, out); }
inline bool store_byte(Model &m, Tile &tile, u128 addr, u64 value) { return store_bits(m, tile, addr, 8, value); }

}  // namespace lm1

#endif
