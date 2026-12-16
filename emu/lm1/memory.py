# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""LM-1 memory subsystem.

Byte-addressable memory backed by arrays of 64-bit words, with word-aligned
reads and writes plus sub-word accessors.

A tile's addresses below its split reach its own memory, and those from the
split to the memory's size reach its cluster's shared memory, the same words
for every tile of the cluster at the same addresses (spec/05-memory-gc.md
section 6).  A tile alone keeps the shared words to itself, and a memory
whose split is its size has no shared part.
"""

from __future__ import annotations

import array

from .word import WORD_MASK


def shared_words(size_bytes: int) -> array.array:
    """The words of a cluster's shared memory, indexed by their addresses, so
    a tile reaches word i of it at address 8i; the words below the tiles' own
    memories' end go unused."""
    assert size_bytes % 8 == 0, "Memory size must be a multiple of 8"
    return array.array("Q", bytes(size_bytes))


class Memory:
    """A tile's memory: its own words below the split, and its cluster's
    shared words from the split to the memory's size.

    The size and the split are given in bytes and must be multiples of 8.
    SHARED, from shared_words, holds the cluster's shared words; a memory
    with shared addresses and no SHARED makes its own.
    """

    __slots__ = ("_data", "_shared", "_split", "_end", "_size", "reads")

    def __init__(self, size_bytes: int, split: int | None = None,
                 shared: array.array | None = None):
        assert size_bytes % 8 == 0, "Memory size must be a multiple of 8"
        split = size_bytes if split is None else min(split, size_bytes)
        assert split % 8 == 0, "The split must be a multiple of 8"
        self._size = size_bytes
        # Data reads so far, which the timing model's memory latency follows
        # (lm1/timing.py); instruction fetches are not data reads.
        self.reads = 0
        # 'Q' = unsigned long long (uint64): the tile's own words
        self._data = array.array("Q", bytes(split))
        self._split = split >> 3          # the first shared word
        self._end = size_bytes >> 3       # the first word past the memory
        if split == size_bytes:
            self._shared = None
        elif shared is None:
            self._shared = shared_words(size_bytes)
        else:
            assert len(shared) >= self._end, "the shared words cover the memory"
            self._shared = shared

    @property
    def size(self) -> int:
        return self._size

    @property
    def split(self) -> int:
        """The first address of the cluster's shared memory."""
        return self._split << 3

    def _shared_words(self, i: int) -> array.array:
        """The shared words, for word I at or past the split; a word past
        the memory raises IndexError, as an index past an array does."""
        if self._shared is None or i >= self._end:
            raise IndexError("address outside memory")
        return self._shared

    def own_bytes(self) -> bytes:
        """The tile's own memory, as bytes."""
        return self._data.tobytes()

    def shared_bytes(self) -> bytes:
        """The shared memory, from the split to the size, as bytes."""
        if self._shared is None:
            return b""
        return self._shared[self._split:self._end].tobytes()

    # -- word access (8-byte aligned) ---

    def load_word(self, addr: int) -> int:
        """Load a 64-bit word.  addr must be 8-byte aligned."""
        self.reads += 1
        i = addr >> 3
        if i < self._split:
            return self._data[i]
        return self._shared_words(i)[i]

    def store_word(self, addr: int, value: int) -> None:
        """Store a 64-bit word.  addr must be 8-byte aligned."""
        i = addr >> 3
        if i < self._split:
            self._data[i] = value & WORD_MASK
        else:
            self._shared_words(i)[i] = value & WORD_MASK

    # -- 32-bit access (4-byte aligned, for instruction fetch) ---

    def load_u32(self, addr: int) -> int:
        """Load a 32-bit value from a 4-byte-aligned address.

        Instructions are 32-bit; two fit in one 64-bit word.
        Low 32 bits of a word are at the even 4-byte offset,
        high 32 bits at the odd 4-byte offset (little-endian within word).
        """
        i = addr >> 3
        word = self._data[i] if i < self._split else self._shared_words(i)[i]
        if addr & 4:
            return (word >> 32) & 0xFFFF_FFFF
        return word & 0xFFFF_FFFF

    def store_u32(self, addr: int, value: int) -> None:
        """Store a 32-bit value at a 4-byte-aligned address."""
        i = addr >> 3
        data = self._data if i < self._split else self._shared_words(i)
        val32 = value & 0xFFFF_FFFF
        if addr & 4:
            data[i] = (data[i] & 0x0000_0000_FFFF_FFFF) | (val32 << 32)
        else:
            data[i] = (data[i] & 0xFFFF_FFFF_0000_0000) | val32

    # -- narrow access: a field of the mask's width at the byte offset ---

    def _load_field(self, addr: int, field: int) -> int:
        self.reads += 1
        i = addr >> 3
        word = self._data[i] if i < self._split else self._shared_words(i)[i]
        return (word >> ((addr & 7) * 8)) & field

    def _store_field(self, addr: int, field: int, value: int) -> None:
        i = addr >> 3
        data = self._data if i < self._split else self._shared_words(i)
        shift = (addr & 7) * 8
        mask = ~(field << shift) & WORD_MASK
        data[i] = (data[i] & mask) | ((value & field) << shift)

    def load_byte(self, addr: int) -> int:
        return self._load_field(addr, 0xFF)

    def store_byte(self, addr: int, value: int) -> None:
        self._store_field(addr, 0xFF, value)

    def load_u16(self, addr: int) -> int:
        return self._load_field(addr, 0xFFFF)

    def store_u16(self, addr: int, value: int) -> None:
        self._store_field(addr, 0xFFFF, value)

    # -- 32-bit data access (may be at non-instruction-aligned addresses) ---

    def load_u32_data(self, addr: int) -> int:
        return self._load_field(addr, 0xFFFF_FFFF)

    def store_u32_data(self, addr: int, value: int) -> None:
        self._store_field(addr, 0xFFFF_FFFF, value)

    # -- bulk operations ---

    def load_binary(self, base_addr: int, data: bytes) -> None:
        """Load raw bytes into memory at base_addr."""
        for i, b in enumerate(data):
            self.store_byte(base_addr + i, b)

    def load_words(self, base_addr: int, words: list[int]) -> None:
        """Load a list of 64-bit words starting at base_addr (must be 8-aligned)."""
        idx = base_addr >> 3
        data, split = self._data, self._split
        for w in words:
            if idx < split:
                data[idx] = w & WORD_MASK
            else:
                self._shared_words(idx)[idx] = w & WORD_MASK
            idx += 1

    def load_instructions(self, base_addr: int, instructions: list[int]) -> None:
        """Load a list of 32-bit instructions starting at base_addr (must be 4-aligned)."""
        for i, inst in enumerate(instructions):
            self.store_u32(base_addr + i * 4, inst)

    def dump(self, addr: int, count: int) -> list[int]:
        """Return `count` 64-bit words starting at addr."""
        out = []
        for k in range(count):
            i = (addr >> 3) + k
            out.append(self._data[i] if i < self._split else self._shared_words(i)[i])
        return out
