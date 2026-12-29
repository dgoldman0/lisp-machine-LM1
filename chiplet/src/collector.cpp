// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// LM-1 chiplet module: the minor collection.
//
// On the chip, LM-1's runtime answers TRAP_NURSERY_OVERFLOW with a minor
// collection (spec/02-isa.md section 4.1, spec/05-memory-gc.md section
// 5.1).  Until that runtime runs on the model, the model stands in for it
// as the reference emulator does (Emulator._gc_collect), with the same
// Cheney copy in the same order, so both promote every object to the same
// address: each thread's registers and then its stack, the words of every
// dirty card, and then the copies themselves.
#include "memory.h"
#include "model.h"

namespace lm1 {

namespace {

class Collector {
public:
    Collector(Model &m, Tile &tile) : m_(m), tile_(tile) {}

    // A word that refers into the nursery is copied to old-gen once, and
    // every later reference to it finds the forwarding pointer left in its
    // header.  Other words come back unchanged.
    Flow forward(u64 w, u64 &out) {
        out = w;
        if (!is_any_ref(w)) return Flow::Next;
        u64 addr = ref_address(w);
        if (!(tile_.nursery_base <= addr && u128(addr) < u128(tile_.nursery_base) + tile_.nursery_size))
            return Flow::Next;
        u64 meta_and_tag = w & ~REF_ADDR_MASK;
        u64 hdr;
        if (!load_word(m_, tile_, addr, hdr)) return Flow::Stop;
        if ((hdr & 3) == 1 || (hdr & 7) == 3) {  // already forwarded
            out = ref_address(hdr) | meta_and_tag;
            return Flow::Next;
        }
        if (!is_header(hdr)) return Flow::Next;  // not an object
        u64 total_words;
        if (header_subtype(hdr) == HDR_EXTENDED) {
            u64 hdr1;
            if (!load_word(m_, tile_, u128(addr) + 8, hdr1)) return Flow::Stop;
            total_words = 2 + (hdr1 >> 16);
        } else {
            total_words = 1 + header_size(hdr);
        }
        u128 total_bytes = u128(total_words) * 8;
        u64 new_addr = oldgen_ptr(m_, tile_);
        if (u128(new_addr) + total_bytes > u128(tile_.oldgen_base) + tile_.oldgen_size) {
            m_.stop.stop = LM1C_STOP_OLDGEN;
            m_.stop.address = total_bytes > ~0ull ? ~0ull : u64(total_bytes);
            return Flow::Stop;
        }
        oldgen_ptr(m_, tile_) += u64(total_bytes);
        for (u64 i = 0; i < total_words; ++i) {
            u64 v;
            if (!load_word(m_, tile_, u128(addr) + u128(i) * 8, v)) return Flow::Stop;
            if (!store_word(m_, tile_, u128(new_addr) + u128(i) * 8, v)) return Flow::Stop;
        }
        if (!store_word(m_, tile_, addr, make_ref(new_addr, false))) return Flow::Stop;
        out = (new_addr & REF_ADDR_MASK) | meta_and_tag;
        return Flow::Next;
    }

    // Forwards the word at ADDR in place.
    Flow forward_at(u128 addr) {
        u64 w, f;
        if (!load_word(m_, tile_, addr, w)) return Flow::Stop;
        if (forward(w, f) != Flow::Next) return Flow::Stop;
        if (!store_word(m_, tile_, addr, f)) return Flow::Stop;
        return Flow::Next;
    }

    Flow run() {
        u64 scan_start = oldgen_ptr(m_, tile_);

        // Roots: each thread's registers, then the stack it grows down to
        // its SP from just below the nursery, the emulator's convention.
        for (Thread &t : tile_.threads) {
            for (unsigned i = 0; i < REGS; ++i) {
                u64 f;
                if (forward(t.regs[i], f) != Flow::Next) return Flow::Stop;
                t.regs[i] = f;
            }
            for (u128 sp = t.regs[REG_SP]; sp < tile_.nursery_base; sp += 8) {
                if (forward_at(sp) != Flow::Next) return Flow::Stop;
            }
        }

        // Dirty cards hold every old-to-young ref the barrier saw.  Each is
        // scanned word by word and then cleared, here and in the table the
        // runtime configured in memory.
        u64 card_size = u64(1) << tile_.card_shift;
        for (size_t idx = 0; idx < tile_.cards.size(); ++idx) {
            if (tile_.cards[idx] != 0xFF) continue;
            u64 a = u64(idx) << tile_.card_shift;
            for (u64 end = a + card_size; a < end; a += 8) {
                if (forward_at(a) != Flow::Next) return Flow::Stop;
            }
            tile_.cards[idx] = 0;
            if (tile_.card_table_base != 0 &&
                !store_byte(m_, tile_, u128(tile_.card_table_base) + idx, 0))
                return Flow::Stop;
        }

        // Cheney scan: the copies' fields, as the copying goes on.
        u128 scan = scan_start;
        while (scan < oldgen_ptr(m_, tile_)) {
            u64 w;
            if (!load_word(m_, tile_, scan, w)) return Flow::Stop;
            if (is_header(w)) {
                u64 sub = header_subtype(w);
                u64 hdr_words = 1;
                u64 n = header_size(w);
                if (sub == HDR_EXTENDED) {
                    u64 w1;
                    if (!load_word(m_, tile_, scan + 8, w1)) return Flow::Stop;
                    hdr_words = 2;
                    sub = header_subtype(w1);
                    n = w1 >> 16;
                }
                const u128 payload = scan + u128(hdr_words) * 8;
                if (sub == HDR_CAP_DESC) {
                    // Capability descriptor: payload word 0 is traced target_ref;
                    // words 1..3 (base_offset, length, perms_and_seal_type) are raw.
                    if (n >= 1) {
                        if (forward_at(payload) != Flow::Next) return Flow::Stop;
                    }
                } else if (sub == HDR_BYTEVEC || sub == HDR_BIGNUM ||
                           sub == HDR_DOUBLE || sub == HDR_FOREIGN) {
                    // Payload holds raw words (plus fixnum length for bytevector/string).
                } else if (sub == HDR_RECORD) {
                    // Record: payload word 0 is fixnum count t, followed by t traced fields.
                    if (n >= 1) {
                        u64 cnt_word;
                        if (!load_word(m_, tile_, payload, cnt_word)) return Flow::Stop;
                        if (is_fixnum(cnt_word)) {
                            const i64 t_cnt = untag_fixnum(cnt_word);
                            const u64 limit = (t_cnt > 0 && u64(t_cnt) < n)
                                                  ? u64(t_cnt)
                                                  : (t_cnt > 0 ? n - 1 : 0);
                            for (u64 i = 1; i <= limit; ++i) {
                                if (forward_at(payload + u128(i) * 8) != Flow::Next)
                                    return Flow::Stop;
                            }
                        }
                    }
                } else {
                    for (u64 i = 0; i < n; ++i) {
                        if (forward_at(payload + u128(i) * 8) != Flow::Next) return Flow::Stop;
                    }
                }
                scan += u128(hdr_words + n) * 8;
            } else {
                scan += 8;
            }
        }

        // Every thread has a fresh chunk of an empty nursery.
        m_.fresh_chunks(tile_);
        tile_.gc_count += 1;
        return Flow::Next;
    }

private:
    Model &m_;
    Tile &tile_;
};

}  // namespace

Flow Model::collect(Tile &tile) {
    return Collector(*this, tile).run();
}

}  // namespace lm1
