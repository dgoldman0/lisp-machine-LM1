#!/usr/bin/env python3
"""
Generate the memory-model tests of the cluster bench (tb/cluster/lm1_cluster_tb.sv),
which use a cluster's shared memory: spec/05-memory-gc.md section 6.

Each test is a program for each tile, written as <name>.t<k>.hex (one 64-bit word
per line, from address 0 to the program's last word; the bench zeroes the rest of
the tile's memory), or as <name>.hex when every tile runs the same program, and
<name>.expected.  The expected file's first
line, builds=<tiles>x<latency>,..., names the bench builds that run it: the tiles of
the cluster and the crossbar's latency in cycles.  Its other lines,
t<tile>.r<n>=<value> and t<tile>.h<thread>.r<n>=<value>, give the registers each
thread must hold once every tile has halted.

The tiles reach the cluster's shared memory from address 0x8000, the first address
past their own 32 KiB (TILE_MEM_LOG2 12), and the shared memory starts zeroed.

Tests:
  01_every_tile:  every tile stores its own block of shared memory at once, meets the
                  others at a barrier of FAAs, and sums every tile's block; twice, the
                  second time over new values, so a stale or lost word changes a sum
  02_byte_lanes:  the tiles store bytes side by side in one word, halfwords in a
                  second and 32-bit halves in two more, round after round, each
                  checking its own lanes after each store; the words end with every
                  tile's last lanes
  03_atomics:     the tiles race FAAs on one counter, CAS increments on another, and
                  plain increments under a CAS spinlock on a third; every count comes
                  out whole, and the old values the FAAs returned are each one once
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'emu'))
from lm1.asm import Assembler
from lm1.word import tag_fixnum

TESTS_DIR = os.path.join(os.path.dirname(__file__), 'shared')
TILE_MEM_LOG2 = 12          # each tile's own memory: 4096 words, 32 KiB
SHARED = 0x8000             # the cluster's shared memory, as every tile addresses it
TILES = 8


def image(source: str) -> list[int]:
    binary = Assembler().assemble(source)
    while len(binary) % 8:
        binary += b'\x00'
    words = [int.from_bytes(binary[i:i + 8], 'little') for i in range(0, len(binary), 8)]
    if len(words) > (1 << TILE_MEM_LOG2):
        raise ValueError("the program does not fit a tile's memory")
    return words


def write_image(path: str, source: str) -> None:
    with open(path, 'w') as f:
        for w in image(source):
            f.write(f'{w:016x}\n')


def emit_test(name: str, builds: list[str], sources: list[str],
              expected: dict[str, int]) -> None:
    """SOURCES holds one program for every tile, or one program per tile from
    tile 0 on; a tile past them gets the bench's HALT."""
    os.makedirs(TESTS_DIR, exist_ok=True)
    if len(sources) == 1:
        write_image(os.path.join(TESTS_DIR, f'{name}.hex'), sources[0])
    else:
        for tile, source in enumerate(sources):
            write_image(os.path.join(TESTS_DIR, f'{name}.t{tile}.hex'), source)
    with open(os.path.join(TESTS_DIR, f'{name}.expected'), 'w') as f:
        f.write('builds=' + ','.join(builds) + '\n')
        for key, val in sorted(expected.items()):
            f.write(f'{key}=0x{val:x}\n')
    print(f'  {name}: generated')


def barrier(label: str, word: int, count: int) -> str:
    """Each tile adds fixnum 1 to the counter at WORD with FAA, then waits until
    it reads fixnum COUNT.  Uses r26 to r29."""
    return f"""\
    LI  r26, {word}
    LI  r27, {tag_fixnum(1)}
    FAA r28, r26, r27
    LI  r27, {tag_fixnum(count)}
{label}:
    LDR r28, r26, 0
    SUB r29, r28, r27
    BR.EQ r29, {label}_done
    BR  {label}
{label}_done:"""


# ===========================================================================
# Test 01: every tile at once
# ===========================================================================
BLOCK = 0x100               # bytes of each tile's block
WORDS = BLOCK // 8
BLOCKS = SHARED + 0x100     # tile t's block at BLOCKS + t * BLOCK
SECOND = 100000             # added to every value the second time


def gen_test_01():
    def round_(n: int, extra: int) -> str:
        return f"""\
    ; --- round {n}: the own block, words t * 1000 + i + {extra} ---
    MOV r5, r2
    LI  r6, 0
    LI  r7, {extra}
    ADD r7, r7, r8          ; t * 1000 + extra
fill{n}:
    ADD r9, r7, r6
    STR r5, r9, 0
    LI  r10, 8
    ADD r5, r5, r10
    LI  r10, 1
    ADD r6, r6, r10
    LI  r10, {WORDS}
    SUB r10, r6, r10
    BR.EQ r10, filled{n}
    BR  fill{n}
filled{n}:
{barrier(f'meet{n}', SHARED + 8 * (n - 1), TILES)}
    ; --- every tile's block, summed ---
    LI  r5, {BLOCKS}
    LI  r6, 0
    LI  r11, 0
sum{n}:
    LDR r9, r5, 0
    ADD r11, r11, r9
    LI  r10, 8
    ADD r5, r5, r10
    LI  r10, 1
    ADD r6, r6, r10
    LI  r10, {WORDS * TILES}
    SUB r10, r6, r10
    BR.EQ r10, summed{n}
    BR  sum{n}
summed{n}:
    MOV r{19 + n}, r11"""

    source = f"""\
    ; Every tile stores {WORDS} words of its own block of shared memory, all
    ; tiles at once, meets the others at a barrier, and sums all {TILES} blocks.
    ; Then it does it again over new values.  Every store has its answer before
    ; the tile's FAA on the barrier, so a tile that reads the barrier full reads
    ; every block whole (spec/05-memory-gc.md section 6.1).
    TILE.ID r1
    LI  r2, {BLOCKS}
    LI  r3, 8
    SHL r4, r1, r3          ; t * {BLOCK}
    ADD r2, r2, r4          ; the own block
    LI  r3, 1000
    MUL r8, r1, r3          ; t * 1000
{round_(1, 0)}
{round_(2, SECOND)}
    HALT
"""
    base = sum(t * 1000 + i for t in range(TILES) for i in range(WORDS))
    expected = {}
    for t in range(TILES):
        expected[f't{t}.r20'] = base
        expected[f't{t}.r21'] = base + SECOND * WORDS * TILES
    emit_test('01_every_tile', ['8x1', '8x4'], [source], expected)


# ===========================================================================
# Test 02: bytes side by side
# ===========================================================================
BYTE_WORD = SHARED + 0x40       # byte t of it is tile t's
HALF_WORD = SHARED + 0x48       # halfword t of it is tile t's, tiles 0 to 3
WORD_A = SHARED + 0x50          # 32-bit half t - 4 of it is tile t's, tiles 4 and 5
WORD_B = SHARED + 0x58          # 32-bit half t - 6 of it is tile t's, tiles 6 and 7
ROUNDS = 16


def gen_test_02():
    def store_check(n: int, op_st: str, op_ld: str, addr_reg: str, value: str) -> str:
        return f"""\
    {value}
    {op_st} {addr_reg}, r9, 0
    {op_ld} r10, {addr_reg}, 0
    SUB r10, r10, r9
    BR.EQ r10, ok{n}
    LI  r10, 1
    ADD r15, r15, r10       ; a lane that did not hold its store
ok{n}:"""

    source = f"""\
    ; Each round every tile stores its byte of the byte word, a lane no other
    ; tile stores, and reads it back; tiles 0 to 3 do the same with their
    ; halfwords of the halfword word, and tiles 4 to 7 with their 32-bit halves
    ; of two more words.  A narrow store leaves the rest of its word as it
    ; stood (spec/05-memory-gc.md section 6.2), so every read-back matches and
    ; the words end with every tile's last lanes.  r15 counts read-backs that
    ; did not match.
    TILE.ID r1
    LI  r15, 0
    LI  r2, {BYTE_WORD}
    ADD r2, r2, r1          ; the own byte
    LI  r3, 1
    SHL r4, r1, r3          ; 2t
    LI  r3, {HALF_WORD}
    ADD r3, r3, r4          ; the own halfword, tiles 0 to 3
    LI  r4, 4
    SUB r4, r1, r4          ; t - 4
    LI  r5, 2
    SHL r4, r4, r5          ; 4 (t - 4)
    LI  r5, {WORD_A}
    ADD r5, r5, r4          ; the own 32-bit half, tiles 4 to 7
    LI  r6, 0               ; the round
round:
    LI  r7, 4
    SHL r8, r6, r7          ; round * 16
{store_check(1, 'STB', 'LDB', 'r2', 'ADD r9, r8, r1        ; byte: round * 16 + t')}
    LI  r7, 4
    SUB r7, r1, r7
    ADD r7, r7, r7          ; 2 (t - 4), a fixnum
    BR.FIX.LT r7, halves
{store_check(2, 'STW', 'LDW', 'r5', 'LI32 r9, 0x5A000000\n    ADD r9, r9, r8\n    ADD r9, r9, r1        ; 32 bits: 0x5A000000 + round * 16 + t')}
    BR  next
halves:
{store_check(3, 'STH', 'LDH', 'r3', 'LI  r9, 0x0700\n    ADD r9, r9, r8\n    ADD r9, r9, r1        ; halfword: 0x700 + round * 16 + t')}
next:
    LI  r7, 1
    ADD r6, r6, r7
    LI  r7, {ROUNDS}
    SUB r7, r6, r7
    BR.EQ r7, done
    BR  round
done:
{barrier('meet', SHARED, TILES)}
    LI  r9, {BYTE_WORD}
    LDR r20, r9, 0
    LI  r9, {HALF_WORD}
    LDR r21, r9, 0
    LI  r9, {WORD_A}
    LDR r22, r9, 0
    LI  r9, {WORD_B}
    LDR r23, r9, 0
    HALT
"""
    last = (ROUNDS - 1) * 16
    byte_word = sum((last + t) << (8 * t) for t in range(TILES))
    half_word = sum((0x700 + last + t) << (16 * t) for t in range(4))
    word_a = (0x5A000000 + last + 4) | ((0x5A000000 + last + 5) << 32)
    word_b = (0x5A000000 + last + 6) | ((0x5A000000 + last + 7) << 32)
    expected = {}
    for t in range(TILES):
        expected[f't{t}.r15'] = 0
        expected[f't{t}.r20'] = byte_word
        expected[f't{t}.r21'] = half_word
        expected[f't{t}.r22'] = word_a
        expected[f't{t}.r23'] = word_b
    emit_test('02_byte_lanes', ['8x1', '8x4'], [source], expected)


# ===========================================================================
# Test 03: atomics racing across tiles
# ===========================================================================
FAA_COUNTER = SHARED + 0x08
CAS_COUNTER = SHARED + 0x10
LOCK = SHARED + 0x18
LOCKED = SHARED + 0x20
SUMS = SHARED + 0x100           # tile t's sum of FAA's old values at SUMS + 8t
N_FAA = 64
N_CAS = 32
N_LOCK = 32


def gen_test_03():
    source = f"""\
    ; Every tile races the others: {N_FAA} FAAs of fixnum 1 on one counter,
    ; {N_CAS} CAS increments on another, retried when another tile got there
    ; first, and {N_LOCK} plain load-add-store increments of a third word, each
    ; under a spinlock taken with CAS.TAGGED and released with a store.  Each
    ; atomic is one element of the cluster's order (spec/05-memory-gc.md
    ; section 6.2), so every count comes out whole, and the old values the
    ; FAAs returned are each value from 0 once: their sum is fixed.
    TILE.ID r1
    LI  r2, {FAA_COUNTER}
    LI  r3, {tag_fixnum(1)}
    LI  r4, 0               ; the FAAs done
    LI  r5, 0               ; the sum of the old values they returned
faa:
    FAA r6, r2, r3
    ADD r5, r5, r6
    LI  r7, 1
    ADD r4, r4, r7
    LI  r7, {N_FAA}
    SUB r7, r4, r7
    BR.EQ r7, faa_done
    BR  faa
faa_done:
    LI  r2, {SUMS}
    LI  r7, 3
    SHL r8, r1, r7
    ADD r2, r2, r8
    STR r2, r5, 0           ; the own sum, for every tile to add up

    LI  r2, {CAS_COUNTER}
    LI  r4, 0
cas:
    LDR r6, r2, 0
    ADD.FIX.IMM r7, r6, {tag_fixnum(1)}
    CAS.TAGGED r8, r2, r6, r7
    BR.NIL r8, cas          ; another tile stored first: again
    LI  r7, 1
    ADD r4, r4, r7
    LI  r7, {N_CAS}
    SUB r7, r4, r7
    BR.EQ r7, cas_done
    BR  cas
cas_done:

    LI  r2, {LOCK}
    LI  r3, {LOCKED}
    LI  r9, 0               ; the lock free
    LI  r10, {tag_fixnum(1)}  ; the lock held
    LI  r4, 0
lock:
    CAS.TAGGED r8, r2, r9, r10
    BR.NIL r8, lock         ; held by another tile: again
    LDR r6, r3, 0
    LI  r7, 1
    ADD r6, r6, r7
    STR r3, r6, 0
    STR r2, r9, 0           ; release
    ADD r4, r4, r7
    LI  r7, {N_LOCK}
    SUB r7, r4, r7
    BR.EQ r7, lock_done
    BR  lock
lock_done:

{barrier('meet', SHARED, TILES)}
    LI  r2, {FAA_COUNTER}
    LDR r20, r2, 0
    LI  r2, {CAS_COUNTER}
    LDR r21, r2, 0
    LI  r2, {LOCKED}
    LDR r22, r2, 0
    LI  r2, {SUMS}
    LI  r4, 0
    LI  r23, 0
sums:
    LDR r6, r2, 0
    ADD r23, r23, r6
    LI  r7, 8
    ADD r2, r2, r7
    LI  r7, 1
    ADD r4, r4, r7
    LI  r7, {TILES}
    SUB r7, r4, r7
    BR.EQ r7, sums_done
    BR  sums
sums_done:
    HALT
"""
    total = TILES * N_FAA
    expected = {}
    for t in range(TILES):
        expected[f't{t}.r20'] = tag_fixnum(total)
        expected[f't{t}.r21'] = tag_fixnum(TILES * N_CAS)
        expected[f't{t}.r22'] = TILES * N_LOCK
        expected[f't{t}.r23'] = sum(tag_fixnum(v) for v in range(total))
    emit_test('03_atomics', ['8x1', '8x4'], [source], expected)


if __name__ == '__main__':
    print('Generating shared-memory tests...')
    gen_test_01()
    gen_test_02()
    gen_test_03()
    print('Done.')
