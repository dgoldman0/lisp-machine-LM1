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

    // Whether ADDR lies in a card currently marked dirty (0xFF).
    bool word_in_dirty_card(u128 addr) const {
        const u64 idx = tile_.card_shift < 64 ? u64(addr >> tile_.card_shift) : 0;
        return idx < tile_.cards.size() && tile_.cards[size_t(idx)] == 0xFF;
    }

    // Whether any card intersecting [START, END) is marked dirty (0xFF).
    bool range_has_dirty_card(u128 start, u128 end) const {
        if (start >= end || tile_.cards.empty()) return false;
        const u64 first = tile_.card_shift < 64 ? u64(start >> tile_.card_shift) : 0;
        u64 last = tile_.card_shift < 64 ? u64((end - 1) >> tile_.card_shift) : 0;
        if (first >= tile_.cards.size()) return false;
        if (last >= tile_.cards.size()) last = tile_.cards.size() - 1;
        for (u64 c = first; c <= last; ++c) {
            if (tile_.cards[size_t(c)] == 0xFF) return true;
        }
        return false;
    }

    // Scans only the traced payload slots of the object whose header W sits at
    // ADDR, advancing NEXT_ADDR past the object.  When ONLY_DIRTY_CARDS is
    // true, only traced slots residing in dirty cards are forwarded.  If the
    // header claims more words than fit before LIMIT_END, sets HANDLED=false
    // without advancing NEXT_ADDR so corrupted words outside valid heaps never
    // fault.
    Flow scan_object_traced_slots(u128 addr, u64 w, u128 limit_end,
                                  bool only_dirty_cards,
                                  u128 &next_addr, bool &handled) {
        handled = false;
        u64 sub = header_subtype(w);
        u64 hdr_words = 1;
        u64 n = header_size(w);
        if (sub == HDR_EXTENDED) {
            if (addr + 16 > limit_end) return Flow::Next;
            u64 w1;
            if (!load_word(m_, tile_, addr + 8, w1)) return Flow::Stop;
            hdr_words = 2;
            sub = header_subtype(w1);
            n = w1 >> 16;
        }
        const u128 avail_words = (limit_end - addr) / 8;
        if (u128(hdr_words) + u128(n) > avail_words) return Flow::Next;
        const u128 payload = addr + u128(hdr_words) * 8;
        next_addr = addr + u128(hdr_words + n) * 8;
        handled = true;

        if (only_dirty_cards && !range_has_dirty_card(payload, next_addr))
            return Flow::Next;

        auto scan_slot = [&](u128 slot_addr) -> Flow {
            if (only_dirty_cards && !word_in_dirty_card(slot_addr)) return Flow::Next;
            return forward_at(slot_addr);
        };

        if (sub == HDR_CAP_DESC) {
            // Capability descriptor: payload word 0 is traced target_ref;
            // words 1..3 (base_offset, length, perms_and_seal_type) are raw.
            if (n >= 1) {
                if (scan_slot(payload) != Flow::Next) return Flow::Stop;
            }
        } else if (sub == HDR_BYTEVEC || sub == HDR_BIGNUM ||
                   sub == HDR_DOUBLE || sub == HDR_FOREIGN) {
            // Payload holds raw words (plus fixnum length for bytevector/string).
        } else if (sub == HDR_RECORD) {
            // Record: payload word 0 is fixnum count t, followed by t traced
            // fields and then raw fields.
            if (n >= 1) {
                u64 cnt_word;
                if (!load_word(m_, tile_, payload, cnt_word)) return Flow::Stop;
                if (is_fixnum(cnt_word)) {
                    const i64 t_cnt = untag_fixnum(cnt_word);
                    const u64 limit = (t_cnt > 0 && u64(t_cnt) < n)
                                          ? u64(t_cnt)
                                          : (t_cnt > 0 ? n - 1 : 0);
                    for (u64 i = 1; i <= limit; ++i) {
                        if (scan_slot(payload + u128(i) * 8) != Flow::Next)
                            return Flow::Stop;
                    }
                }
            }
        } else {
            for (u64 i = 0; i < n; ++i) {
                if (scan_slot(payload + u128(i) * 8) != Flow::Next) return Flow::Stop;
            }
        }
        return Flow::Next;
    }

    Flow run() {
        u64 scan_start = oldgen_ptr(m_, tile_);

        // Roots: each thread's tagged registers (skipping RAW_MASK bits), then
        // its tagged stack below the nursery while excluding the untraced raw
        // stack range [rsp_base, rsp_limit).
        for (Thread &t : tile_.threads) {
            for (unsigned i = 0; i < REGS; ++i) {
                if (((t.raw_mask >> i) & 1u) != 0) continue;
                u64 f;
                if (forward(t.regs[i], f) != Flow::Next) return Flow::Stop;
                t.regs[i] = f;
            }
            const bool has_raw_stack = t.rsp_base < t.rsp_limit;
            for (u128 sp = t.regs[REG_SP]; sp < tile_.nursery_base; sp += 8) {
                if (has_raw_stack && sp + 8 > t.rsp_base && sp < t.rsp_limit) continue;
                if (forward_at(sp) != Flow::Next) return Flow::Stop;
            }
        }

        // Dirty cards hold every old-to-young ref the barrier saw.
        // First walk promoted old-gen objects [oldgen_base, scan_start) by
        // their headers so raw fields (HDR_RECORD, HDR_CAP_DESC, HDR_BYTEVEC,
        // HDR_BIGNUM, HDR_DOUBLE, HDR_FOREIGN) are never treated as refs even
        // when their header lies in an earlier clean card.
        if (range_has_dirty_card(tile_.oldgen_base, scan_start)) {
            u128 p = tile_.oldgen_base;
            while (p < scan_start) {
                u64 w;
                if (!load_word(m_, tile_, p, w)) return Flow::Stop;
                if (is_header(w)) {
                    u128 next_p = p;
                    bool handled = false;
                    if (scan_object_traced_slots(p, w, scan_start, true, next_p, handled) != Flow::Next)
                        return Flow::Stop;
                    if (handled) {
                        p = next_p;
                        continue;
                    }
                }
                if (word_in_dirty_card(p)) {
                    if (forward_at(p) != Flow::Next) return Flow::Stop;
                }
                p += 8;
            }
        }

        // For any dirty card whose address range lies outside old-gen's
        // [oldgen_base, oldgen_ptr) (e.g. manually placed test objects or raw
        // slots), walk words in the dirty card while still respecting object
        // headers so raw fields are preserved there too.
        const u64 card_size = u64(1) << tile_.card_shift;
        u128 covered_until = 0;
        for (size_t idx = 0; idx < tile_.cards.size(); ++idx) {
            if (tile_.cards[idx] != 0xFF) continue;
            const u128 card_start = u128(idx) << tile_.card_shift;
            const u128 card_end = std::min<u128>(card_start + card_size, tile_.mem_size);
            u128 a = std::max(card_start, covered_until);
            while (a < card_end) {
                const u128 og_end = oldgen_ptr(m_, tile_);
                if (a >= tile_.oldgen_base && a < og_end) {
                    a = std::min(card_end, og_end);
                    continue;
                }
                const u128 seg_limit = (a < tile_.oldgen_base)
                                           ? std::min<u128>(tile_.oldgen_base, tile_.mem_size)
                                           : u128(tile_.mem_size);
                u64 w;
                if (!load_word(m_, tile_, a, w)) return Flow::Stop;
                if (is_header(w)) {
                    u128 next_a = a;
                    bool handled = false;
                    if (scan_object_traced_slots(a, w, seg_limit, true, next_a, handled) != Flow::Next)
                        return Flow::Stop;
                    if (handled) {
                        a = next_a;
                        if (next_a > covered_until) covered_until = next_a;
                        continue;
                    }
                }
                if (forward_at(a) != Flow::Next) return Flow::Stop;
                a += 8;
            }
        }

        // Clear all dirty cards in the model's table and in memory.
        for (size_t idx = 0; idx < tile_.cards.size(); ++idx) {
            if (tile_.cards[idx] != 0xFF) continue;
            tile_.cards[idx] = 0;
            if (tile_.card_table_base != 0 &&
                !store_byte(m_, tile_, u128(tile_.card_table_base) + idx, 0))
                return Flow::Stop;
        }

        // Cheney scan: the copies' traced fields, as the copying goes on.
        u128 scan = scan_start;
        while (scan < oldgen_ptr(m_, tile_)) {
            u64 w;
            if (!load_word(m_, tile_, scan, w)) return Flow::Stop;
            if (is_header(w)) {
                u128 next_scan = scan;
                bool handled = false;
                if (scan_object_traced_slots(scan, w, oldgen_ptr(m_, tile_),
                                             false, next_scan, handled) != Flow::Next)
                    return Flow::Stop;
                if (handled) {
                    scan = next_scan;
                    continue;
                }
            }
            scan += 8;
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
