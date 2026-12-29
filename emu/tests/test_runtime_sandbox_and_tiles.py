# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""Tests for Wave 2 Track 1:
  - Non-blocking multi-class control startup (OFFER 1/2/3 + ASK 4 + LEND 4)
  - Borrowed Tile Work client (CLASS_TILE = 4) & Lisp builtins + 8-puzzle search
  - Part 9c LM-1 Sandbox Engine (CLASS_SANDBOX = 2, version 1): all 55 scalar
    opcodes + all 16 typed-value opcodes + canonical value-codec.md round-trips.

Batches:
  - runtime_tiles:   multi-class startup ordering/refusal + borrowed tile work
  - runtime_sandbox: Part 9c scalar & typed-value sandbox VM parity tests
"""

from __future__ import annotations

import struct
from typing import Callable

from lm1 import chiplet
from lm1.runtime_image import (
    CLASS_MANAGED, CLASS_SANDBOX, CLASS_TASK, CLASS_TILE,
    MAGIC_CHIPCTRL, MAGIC_SBXREQ01, MAGIC_SBXRES01,
    OP_ASK, OP_CANCEL, OP_LEND, OP_OFFER,
    PING_MAGIC,
    SBOX_CLASS_CANCELLED, SBOX_CLASS_GUEST_TRAP, SBOX_CLASS_HOST_FAILURE,
    SBOX_CLASS_OK, SBOX_CLASS_RESOURCE_EXHAUSTED,
    SBOX_EXHAUST_CALL_FRAMES, SBOX_EXHAUST_COPY_BYTES,
    SBOX_EXHAUST_DATA_STACK, SBOX_EXHAUST_INSTRUCTION_UNITS,
    SBOX_EXHAUST_LOOP_FRAMES, SBOX_EXHAUST_OUTPUT_ARENA_BYTES,
    SBOX_EXHAUST_OUTPUT_ARENA_NODES, SBOX_EXHAUST_OUTPUT_RESULT_BYTES,
    SBOX_EXHAUST_OUTPUT_RESULT_NODES, SBOX_EXHAUST_VALUE_OPS,
    SBOX_OP_RUN,
    SBOX_TRAP_BAD_OPCODE, SBOX_TRAP_DIVIDE_BY_ZERO, SBOX_TRAP_DIVIDE_OVERFLOW,
    SBOX_TRAP_DUPLICATE_MAP_KEY, SBOX_TRAP_EXPLICIT_ABORT,
    SBOX_TRAP_INVALID_LENGTH, SBOX_TRAP_INVALID_UTF8,
    SBOX_TRAP_INVALID_VALUE_HANDLE, SBOX_TRAP_LOOP_ARITHMETIC_OVERFLOW,
    SBOX_TRAP_LOOP_ZERO_STEP, SBOX_TRAP_MAP_KEY_ORDER,
    SBOX_TRAP_MEMORY_MISALIGNED, SBOX_TRAP_MEMORY_OUT_OF_BOUNDS,
    SBOX_TRAP_MEMORY_READ_ONLY, SBOX_TRAP_SHIFT_RANGE,
    SBOX_TRAP_VALUE_INDEX_RANGE, SBOX_TRAP_VALUE_TYPE_MISMATCH,
    ST_CANCELLED, ST_OK, ST_REFUSED, ST_UNSUPPORTED,
    TASK_OP_EVAL_LISP, TASK_OP_PING,
    TILE_OP_RUN, TILE_RES_BASE, TILE_RES_LEN,
    build_runtime_image,
)
from lm1.testing.harness import test
from lm1.word import NIL, T, WORD_MASK, is_fixnum, tag_fixnum, untag_fixnum

READ, WRITE = 1, 2
OK, REFUSED = chiplet.LINK_OK, chiplet.LINK_REFUSED
REPLY_BIT = 1 << 16

# Host external memory layout (>= 0x0010_0000, routes automatically across host link).
HOST_EXT_BASE       = 0x0010_0000
HOST_IMAGE_ADDR     = 0x0010_0000  # up to 128 KiB
HOST_CHIPCTRL       = 0x0012_0000
HOST_CTRL_TO_RING   = 0x0012_1000
HOST_CTRL_TO_HEAD   = 0x0012_1800
HOST_CTRL_FROM_RING = 0x0012_2000
HOST_CTRL_FROM_HEAD = 0x0012_2800

HOST_TASK_GRANT     = 0x0012_3000
HOST_TASK_TO_RING   = 0x0012_4000
HOST_TASK_TO_HEAD   = 0x0012_4800
HOST_TASK_FROM_RING = 0x0012_5000
HOST_TASK_FROM_HEAD = 0x0012_5800
HOST_TASK_WORK_MEM  = 0x0012_6000  # 16 KiB
HOST_TASK_IN_BUF    = 0x0013_0000  # 16 KiB
HOST_TASK_OUT_BUF   = 0x0013_4000  # 4 KiB

HOST_MD_GRANT       = 0x0014_0000
HOST_MD_TO_RING     = 0x0014_1000
HOST_MD_TO_HEAD     = 0x0014_1800
HOST_MD_FROM_RING   = 0x0014_2000
HOST_MD_FROM_HEAD   = 0x0014_2800
HOST_MD_HEAP_BLOCK  = 0x0015_0000  # 64 KiB

HOST_SBOX_GRANT     = 0x0016_0000
HOST_SBOX_TO_RING   = 0x0016_1000
HOST_SBOX_TO_HEAD   = 0x0016_1800
HOST_SBOX_FROM_RING = 0x0016_2000
HOST_SBOX_FROM_HEAD = 0x0016_2800
HOST_SBOX_WORK_MEM  = 0x0016_4000  # 64 KiB
HOST_SBOX_IN_BUF    = 0x0018_0000  # 64 KiB
HOST_SBOX_OUT_BUF   = 0x0019_0000  # 64 KiB

HOST_TILE_GRANT     = 0x001A_0000
HOST_TILE_TO_RING   = 0x001A_1000
HOST_TILE_TO_HEAD   = 0x001A_1800
HOST_TILE_FROM_RING = 0x001A_2000
HOST_TILE_FROM_HEAD = 0x001A_2800
HOST_TILE_WORK_MEM  = 0x001A_4000  # 16 KiB

HOST_EXT_LIMIT      = 0x001C_0000


class _QueuePairHost:
    def __init__(self, host: "MultiClassHost", to_ring: int, to_head: int,
                 from_ring: int, from_head: int, cap: int = 8, notify: int = 0):
        self.host = host
        self.to_ring = to_ring
        self.to_head = to_head
        self.from_ring = from_ring
        self.from_head = from_head
        self.cap = cap
        self.notify = notify
        self.to_tail = 0
        self.from_head_val = 0

    def write_pair_record(self, addr: int) -> None:
        caps = (self.cap & 0xFFFF_FFFF) | ((self.cap & 0xFFFF_FFFF) << 32)
        self.host.put_words(
            addr,
            self.to_ring, self.to_head,
            self.from_ring, self.from_head,
            caps, self.notify,
        )

    def push_to_chiplet(self, header: int, tag: int, in_addr: int = 0, in_len: int = 0,
                        out_addr: int = 0, out_len: int = 0, arg0: int = 0, arg1: int = 0) -> None:
        slot = self.to_ring + 64 + 64 * (self.to_tail & (self.cap - 1))
        self.host.put_words(slot, header, tag, in_addr, in_len, out_addr, out_len, arg0, arg1)
        self.to_tail += 1
        self.host.put_words(self.to_ring, self.to_tail)
        self.host.ring(self.notify)

    def pop_from_chiplet(self) -> list[tuple[int, ...]]:
        tail = self.host.get_word(self.from_ring)
        entries = []
        while self.from_head_val < tail:
            slot = self.from_ring + 64 + 64 * (self.from_head_val & (self.cap - 1))
            entry = tuple(self.host.get_word(slot + 8 * k) for k in range(8))
            entries.append(entry)
            self.from_head_val += 1
        if entries:
            self.host.put_words(self.from_head, self.from_head_val)
        return entries


class MultiClassHost:
    """Behavioral MegaPad host supporting Classes 1, 2, 3, and 4 simultaneously."""

    def __init__(
        self,
        config: str = "mem=512K",
        *,
        load_base: int = 0,
        refuse_classes: set[int] | None = None,
        refuse_lend: bool = False,
        reverse_ctrl_replies: bool = False,
        tile_handler: Callable[["MultiClassHost", int, int, int, int, int, int], tuple[int, int]] | None = None,
    ):
        self.memory: dict[int, int] = {}
        self.lent: list[tuple[int, int, int]] = [(HOST_EXT_BASE, HOST_EXT_LIMIT, READ | WRITE)]
        self.rung: list[int] = []
        self.ready = False
        self.stopped = False
        self.pending: set[int] = set()
        self.load_base = load_base
        self.refuse_classes = set(refuse_classes or ())
        self.refuse_lend = refuse_lend
        self.reverse_ctrl_replies = reverse_ctrl_replies
        self.tile_handler = tile_handler
        self.next_tag = 200

        # Recorded control traffic
        self.ctrl_requests: list[tuple[int, int, int, int, int, int]] = []  # (op, tag, cls, ver, arg1, len)
        self.lends: list[tuple[int, int, int, int, int]] = []  # (tag, base, length, cls, rights)
        self.tile_calls: list[tuple[int, int, int, int]] = []  # (kid, count, in_len, out_addr)

        self.module = chiplet.Module(
            config,
            mem=self._mem,
            doorbell=self.rung.append,
            status=self._status,
        )
        self.model = self.module.model

        self.ctrl = _QueuePairHost(
            self, HOST_CTRL_TO_RING, HOST_CTRL_TO_HEAD,
            HOST_CTRL_FROM_RING, HOST_CTRL_FROM_HEAD,
        )
        self.task = _QueuePairHost(
            self, HOST_TASK_TO_RING, HOST_TASK_TO_HEAD,
            HOST_TASK_FROM_RING, HOST_TASK_FROM_HEAD,
        )
        self.md_grant = _QueuePairHost(
            self, HOST_MD_TO_RING, HOST_MD_TO_HEAD,
            HOST_MD_FROM_RING, HOST_MD_FROM_HEAD,
        )
        self.sbox = _QueuePairHost(
            self, HOST_SBOX_TO_RING, HOST_SBOX_TO_HEAD,
            HOST_SBOX_FROM_RING, HOST_SBOX_FROM_HEAD,
        )
        self.tile = _QueuePairHost(
            self, HOST_TILE_TO_RING, HOST_TILE_TO_HEAD,
            HOST_TILE_FROM_RING, HOST_TILE_FROM_HEAD,
        )

        # CHIPCTRL
        self.put_words(HOST_CHIPCTRL, MAGIC_CHIPCTRL, 1)
        self.ctrl.write_pair_record(HOST_CHIPCTRL + 0x10)

        # Grant records
        self.md_grant.write_pair_record(HOST_MD_GRANT)
        self.put_words(HOST_MD_GRANT + 0x30, HOST_MD_HEAP_BLOCK, 0x10000)

        self.sbox.write_pair_record(HOST_SBOX_GRANT)
        self.put_words(HOST_SBOX_GRANT + 0x30, HOST_SBOX_WORK_MEM, 65536)

        self.task.write_pair_record(HOST_TASK_GRANT)
        self.put_words(HOST_TASK_GRANT + 0x30, HOST_TASK_WORK_MEM, 16384)

        self.tile.write_pair_record(HOST_TILE_GRANT)
        self.put_words(HOST_TILE_GRANT + 0x30, HOST_TILE_WORK_MEM, 16384)

    def _mem(self, addr, size, length, wen, words):
        burst = length > 0
        aligned = (size == 3 and addr % 8 == 0) if burst else addr % (1 << size) == 0
        span = 8 * (length + 1) if burst else 1 << size
        right = WRITE if wen else READ
        admitted = aligned and any(
            (rights & right) and base <= addr and addr + span <= limit
            for base, limit, rights in self.lent
        )
        if not admitted:
            return REFUSED, 0
        for k in range(length + 1):
            at = (addr & ~7) + 8 * k
            if not wen:
                words[k] = self.memory.get(at, 0)
            elif burst or size == 3:
                self.memory[at] = words[k]
            else:
                shift = 8 * (addr & 7)
                mask = (1 << (8 << size)) - 1
                old = self.memory.get(at, 0)
                self.memory[at] = (old & ~(mask << shift)) | ((words[k] & mask) << shift)
        return OK, length + 1

    def _status(self, ready, stopped):
        self.ready, self.stopped = ready, stopped

    def put_words(self, addr: int, *vals: int) -> None:
        for k, v in enumerate(vals):
            self.memory[addr + 8 * k] = v & WORD_MASK

    def get_word(self, addr: int) -> int:
        return self.memory.get(addr & ~7, 0)

    def put_bytes(self, addr: int, data: bytes) -> None:
        for i, b in enumerate(data):
            wa = (addr + i) & ~7
            shift = ((addr + i) & 7) * 8
            old = self.memory.get(wa, 0)
            self.memory[wa] = (old & ~(0xFF << shift)) | (b << shift)

    def get_bytes(self, addr: int, length: int) -> bytes:
        out = bytearray(length)
        for i in range(length):
            wa = (addr + i) & ~7
            shift = ((addr + i) & 7) * 8
            out[i] = (self.memory.get(wa, 0) >> shift) & 0xFF
        return bytes(out)

    def ring(self, src: int) -> None:
        self.pending.add(src)

    def step_once(self, budget: int = 4096) -> bool:
        for src in sorted(self.pending):
            if not self.module.doorbell(src):
                break
            self.pending.discard(src)
        more = self.module.step(budget)
        if self.module.host_error is not None:
            raise self.module.host_error
        return more

    def _service_control(self) -> None:
        entries = self.ctrl.pop_from_chiplet()
        if not entries:
            return
        replies: list[tuple[int, int, int, int]] = []
        for e in entries:
            header, tag, in_addr, in_len, _, out_len, arg0, arg1 = e
            op = header & 0xFFFF
            if (header & REPLY_BIT) != 0:
                continue
            if op == OP_OFFER:
                cls = arg0 & 0xFFFF_FFFF
                ver = (arg0 >> 32) & 0xFFFF_FFFF
                self.ctrl_requests.append((op, tag, cls, ver, arg1 & 0xFFFF_FFFF, out_len))
                if cls in self.refuse_classes or ver != 1:
                    replies.append((OP_OFFER | REPLY_BIT | (ST_REFUSED << 32), tag, 0, 0))
                elif cls == CLASS_MANAGED:
                    replies.append((OP_OFFER | REPLY_BIT | (ST_OK << 32), tag, HOST_MD_GRANT, 64))
                elif cls == CLASS_SANDBOX:
                    replies.append((OP_OFFER | REPLY_BIT | (ST_OK << 32), tag, HOST_SBOX_GRANT, 64))
                elif cls == CLASS_TASK:
                    replies.append((OP_OFFER | REPLY_BIT | (ST_OK << 32), tag, HOST_TASK_GRANT, 64))
                else:
                    replies.append((OP_OFFER | REPLY_BIT | (ST_REFUSED << 32), tag, 0, 0))
            elif op == OP_ASK:
                cls = arg0 & 0xFFFF_FFFF
                ver = (arg0 >> 32) & 0xFFFF_FFFF
                self.ctrl_requests.append((op, tag, cls, ver, arg1 & 0xFFFF_FFFF, out_len))
                if cls == CLASS_TILE and ver == 1 and cls not in self.refuse_classes:
                    replies.append((OP_ASK | REPLY_BIT | (ST_OK << 32), tag, HOST_TILE_GRANT, 64))
                else:
                    replies.append((OP_ASK | REPLY_BIT | (ST_REFUSED << 32), tag, 0, 0))
            elif op == OP_LEND:
                rights = arg0 & 3
                cls = (arg0 >> 32) & 0xFFFF_FFFF
                self.lends.append((tag, in_addr, in_len, cls, rights))
                st = ST_REFUSED if self.refuse_lend else ST_OK
                replies.append((OP_LEND | REPLY_BIT | (st << 32), tag, 0, 0))
        if self.reverse_ctrl_replies:
            replies.reverse()
        for hdr, tag, ia, il in replies:
            self.ctrl.push_to_chiplet(hdr, tag, in_addr=ia, in_len=il)

    def _service_tile(self) -> None:
        for e in self.tile.pop_from_chiplet():
            header, tag, in_addr, in_len, out_addr, out_len, arg0, arg1 = e
            op = header & 0xFFFF
            if (header & REPLY_BIT) != 0:
                continue
            if op != TILE_OP_RUN:
                self.tile.push_to_chiplet(op | REPLY_BIT | (ST_UNSUPPORTED << 32), tag)
                continue
            kid, count = arg0, arg1
            self.tile_calls.append((kid, count, in_len, out_addr))
            if self.tile_handler is not None:
                status, images = self.tile_handler(self, kid, count, in_addr, in_len, out_addr, out_len)
            else:
                status, images = 0x100, 0
            self.tile.push_to_chiplet(
                TILE_OP_RUN | REPLY_BIT | (status << 32),
                tag,
                out_len=images * 256 if status == 0 else 0,
                arg0=images,
            )

    def settle(self, limit: int = 40000, budget: int = 8192) -> None:
        for _ in range(limit):
            more = self.step_once(budget)
            self._service_control()
            self._service_tile()
            if not more and not self.pending:
                return
        raise AssertionError("MultiClassHost never settled")

    def boot_runtime(self) -> bytes:
        img = build_runtime_image(load_base=self.load_base)
        self.put_bytes(HOST_IMAGE_ADDR, img)
        self.module.release(HOST_IMAGE_ADDR, len(img), HOST_CHIPCTRL)
        self.settle()
        assert self.model.link(chiplet.LINK_BOOT) == chiplet.BOOT_RUNNING
        assert self.model.link(chiplet.LINK_FAULTS) == 0, self.model.first_fault()
        return img

    def eval_lisp(self, source: str, *args: int) -> tuple[int, int]:
        tag = self.next_tag
        self.next_tag += 1
        raw = source.encode("ascii")
        self.put_bytes(HOST_TASK_IN_BUF, raw)
        out_addr = HOST_TASK_OUT_BUF if len(args) >= 2 else 0
        if len(args) >= 2:
            self.put_words(HOST_TASK_OUT_BUF, *args)
        arg0 = args[0] if len(args) == 1 else 0
        self.task.push_to_chiplet(
            TASK_OP_EVAL_LISP, tag,
            in_addr=HOST_TASK_IN_BUF, in_len=len(raw),
            out_addr=out_addr, out_len=len(args) * 8 if len(args) >= 2 else 0,
            arg0=arg0, arg1=len(args),
        )
        self.settle(limit=80000, budget=8192)
        assert self.model.link(chiplet.LINK_FAULTS) == 0, self.model.first_fault()
        replies = self.task.pop_from_chiplet()
        assert len(replies) == 1
        rep = replies[0]
        assert (rep[0] & REPLY_BIT) != 0 and rep[1] == tag
        return (rep[0] >> 32) & 0xFFFF_FFFF, rep[6]

    def run_sandbox(
        self,
        req_bytes: bytes,
        *,
        out_len: int = 8192,
    ) -> dict:
        tag = self.next_tag
        self.next_tag += 1
        self.put_bytes(HOST_SBOX_IN_BUF, req_bytes)
        self.put_bytes(HOST_SBOX_OUT_BUF, b"\xA5" * min(out_len, 4096))
        self.sbox.push_to_chiplet(
            SBOX_OP_RUN, tag,
            in_addr=HOST_SBOX_IN_BUF, in_len=len(req_bytes),
            out_addr=HOST_SBOX_OUT_BUF, out_len=out_len,
        )
        self.settle(limit=80000, budget=8192)
        assert self.model.link(chiplet.LINK_FAULTS) == 0, self.model.first_fault()
        replies = self.sbox.pop_from_chiplet()
        assert len(replies) == 1
        rep = replies[0]
        assert (rep[0] & REPLY_BIT) != 0 and (rep[0] & 0xFFFF) == SBOX_OP_RUN and rep[1] == tag
        qstatus = (rep[0] >> 32) & 0xFFFF_FFFF
        assert qstatus == ST_OK, f"Expected queue ST_OK, got {qstatus}"
        hdr = self.get_bytes(HOST_SBOX_OUT_BUF, 96)
        fields = struct.unpack("<12Q", hdr)
        assert fields[0] == MAGIC_SBXRES01, hex(fields[0])
        total_bytes, cls, detail, aux, u_inst, u_vops, u_copy, pay_len, res_cnt = fields[1:10]
        assert total_bytes == 96 + pay_len
        assert fields[10] == 0 and fields[11] == 0
        payload = self.get_bytes(HOST_SBOX_OUT_BUF + 96, pay_len) if pay_len else b""
        return {
            "class": cls,
            "detail": detail,
            "aux": aux,
            "usage_inst": u_inst,
            "usage_vops": u_vops,
            "usage_copy": u_copy,
            "payload": payload,
            "result_count": res_cnt,
            "total_bytes": total_bytes,
        }


# ---------------------------------------------------------------------------
# Helpers for building decoded plan.f instruction records & value-codec.md bytes
# ---------------------------------------------------------------------------

def dec_inst(opcode: int, pop: int = 0, push: int = 0, cost: int = 1,
             operand: int = 0, lit_or_callee: int = 0, height: int = 0, depth: int = 0) -> bytes:
    """Encode one 32-byte plan.f decoded instruction record."""
    cell0 = (opcode & 0xFF) | ((pop & 0xFFFF) << 8) | ((push & 0xFFFF) << 24) | ((cost & 0xFFFFFF) << 40)
    cell1 = operand & WORD_MASK
    cell2 = lit_or_callee & WORD_MASK
    cell3 = (height & 0xFFFFFFFFFF) | ((depth & 0xFFFFFF) << 40)
    return struct.pack("<4Q", cell0, cell1, cell2, cell3)


def make_sbx_req(
    instrs: list[bytes],
    *,
    typed: bool = False,
    entry_pc: int = 0,
    entry_locals: int = 0,
    entry_params: int = 0,
    entry_results: int = 1,
    limit_inst: int = 100000,
    limit_vops: int = 1024,
    limit_copy: int = 65536,
    limit_stack: int = 256,
    limit_calls: int = 64,
    limit_loops: int = 64,
    limit_mem: int = 128,
    limit_out_nodes: int = 64,
    limit_out_bytes: int = 8192,
    init_mem: bytes = b"",
    input_bytes: bytes | None = None,
    scalar_inputs: tuple[int, ...] = (),
) -> bytes:
    """Build a 176-byte SBXREQ01 envelope + decoded instructions + init_mem + input."""
    flags = 1 if typed else 0
    if typed:
        entry_params = 1
        entry_results = 1
        in_data = input_bytes if input_bytes is not None else val_null()
    else:
        in_data = b"".join(struct.pack("<q", v) if v < 0 else struct.pack("<Q", v) for v in scalar_inputs)
        entry_params = len(scalar_inputs)

    instr_blob = b"".join(instrs)
    instr_off = 176
    init_mem_off = instr_off + len(instr_blob)
    input_off = init_mem_off + len(init_mem)
    hdr = struct.pack(
        "<22Q",
        MAGIC_SBXREQ01,
        flags,
        entry_pc,
        entry_locals,
        entry_params,
        entry_results,
        limit_inst,
        limit_vops,
        limit_copy,
        limit_stack,
        limit_calls,
        limit_loops,
        limit_mem,
        limit_out_nodes,
        limit_out_bytes,
        len(instrs),
        instr_off,
        init_mem_off,
        len(init_mem),
        input_off,
        len(in_data),
        0,  # pad to 176 bytes (22 * 8 = 176)
    )
    assert len(hdr) == 176
    return hdr + instr_blob + init_mem + in_data


def _val_hdr(tag: int, count: int, plen: int) -> bytes:
    return struct.pack("<BBHIQ", tag, 0, 0, count, plen)

def val_null() -> bytes:
    return _val_hdr(0, 0, 0)

def val_bool(b: bool) -> bytes:
    return _val_hdr(1, 0, 8) + struct.pack("<Q", 0xFFFF_FFFF_FFFF_FFFF if b else 0)

def val_i64(n: int) -> bytes:
    return _val_hdr(2, 0, 8) + struct.pack("<Q", n & WORD_MASK)

def val_bytes(b: bytes) -> bytes:
    return _val_hdr(3, 0, len(b)) + b

def val_utf8(s: str) -> bytes:
    raw = s.encode("utf-8")
    return _val_hdr(4, 0, len(raw)) + raw

def val_list(items: list[bytes]) -> bytes:
    body = b"".join(items)
    return _val_hdr(5, len(items), len(body)) + body

def val_map(entries: list[tuple[str, bytes]]) -> bytes:
    # Entries must be in strict ascending UTF-8 raw byte order.
    body = b"".join(val_utf8(k) + v for k, v in entries)
    return _val_hdr(6, len(entries), len(body)) + body


# ============================================================================
# Batch runtime_tiles: Multi-class startup & Borrowed Tile Work Client
# ============================================================================

@test("runtime.multiclass_startup_arbitrary_order_and_refused", batch="runtime_tiles")
def test_multiclass_startup_arbitrary_order_and_refused():
    """Startup issues OFFER(1/2/3) + ASK(4) non-blockingly, accepts replies in
    reverse/arbitrary order, commits CTL_LEND + sends OP_LEND(4), and tolerates
    REFUSED for any subset of classes without hanging."""
    # 1. Reverse control reply order with runtime=1 (all 4 classes offered/asked!)
    host = MultiClassHost("mem=512K,runtime=1", reverse_ctrl_replies=True)
    host.boot_runtime()

    req_summary = [(op, tag, cls, ver) for op, tag, cls, ver, _, _ in host.ctrl_requests]
    assert req_summary == [
        (OP_OFFER, 1, CLASS_MANAGED, 1),
        (OP_OFFER, 2, CLASS_SANDBOX, 1),
        (OP_OFFER, 3, CLASS_TASK, 1),
        (OP_ASK, 4, CLASS_TILE, 1),
    ], req_summary

    # Verify LM-1 programmed hardware lend range 0 and sent OP_LEND (TAG=5, CLASS_TILE=4, WRITE=2)
    assert host.model.lend_range(0) == (TILE_RES_BASE, TILE_RES_BASE + TILE_RES_LEN, True)
    assert host.lends == [(5, TILE_RES_BASE, TILE_RES_LEN, CLASS_TILE, 2)], host.lends
    assert host.model.md(chiplet.MD_PHASE) == 2

    # Both TASK and TILE and SANDBOX are ready!
    st, res = host.eval_lisp("(tile-ready?)")
    assert st == ST_OK and res == T
    sbx = host.run_sandbox(make_sbx_req([dec_inst(0x01, 0, 1, 1, lit_or_callee=42), dec_inst(0x06, 0, 0, 1)]))
    assert sbx["class"] == SBOX_CLASS_OK and struct.unpack("<q", sbx["payload"])[0] == 42

    # 2. Refuse CLASS_TILE -> (tile-ready?) is nil, TASK & SANDBOX still work!
    h_notile = MultiClassHost("mem=512K", refuse_classes={CLASS_TILE})
    h_notile.boot_runtime()
    assert h_notile.lends == []
    st, res = h_notile.eval_lisp("(tile-ready?)")
    assert st == ST_OK and res == NIL
    st, res = h_notile.eval_lisp("(tile-score 1 4 32)")
    assert st == ST_OK and untag_fixnum(res) == -ST_REFUSED

    # 3. Refuse OP_LEND -> (tile-ready?) stays nil!
    h_nolend = MultiClassHost("mem=512K", refuse_lend=True)
    h_nolend.boot_runtime()
    assert len(h_nolend.lends) == 1
    st, res = h_nolend.eval_lisp("(tile-ready?)")
    assert st == ST_OK and res == NIL

    # 4. Refuse CLASS_TASK -> SANDBOX still works cleanly!
    h_notask = MultiClassHost("mem=512K", refuse_classes={CLASS_TASK})
    h_notask.boot_runtime()
    sbx2 = host.run_sandbox(make_sbx_req([dec_inst(0x01, 0, 1, 1, lit_or_callee=77), dec_inst(0x06, 0, 0, 1)]))
    assert sbx2["class"] == SBOX_CLASS_OK and struct.unpack("<q", sbx2["payload"])[0] == 77


@test("runtime.tile_work_end_to_end_and_errors", batch="runtime_tiles")
def test_tile_work_end_to_end_and_errors():
    """End-to-end Borrowed Tile Work: LM-1 writes candidates into TILE_MEM_ADDR,
    calls (tile-score), mock MegaPad relays 256-byte INT32 images via lent_write
    into LM-1 SRAM, and LM-1 reads signed 32-bit scores via (tile-get-i32)."""

    def mock_kernel(host: MultiClassHost, kid: int, count: int, in_addr: int,
                    in_len: int, out_addr: int, out_len: int) -> tuple[int, int]:
        assert in_addr == HOST_TILE_WORK_MEM
        assert out_addr == TILE_RES_BASE and out_len == TILE_RES_LEN
        if kid == 999:
            return 0x100, 0  # TILE-E-KERNEL
        if in_len < count * 8:
            return 0x101, 0  # TILE-E-INPUT
        # Kernel 1: signed score per candidate = sum(first 4 bytes) - sum(next 4 bytes) * 10
        # Kernel 2: returns fixed extreme INT32 values for sign-extension verification
        raw = host.get_bytes(in_addr, in_len)
        scores: list[int] = []
        if kid == 2:
            scores = [0, 1, -1, -42, 2147483647, -2147483648]
        else:
            for c in range(count):
                row = raw[c * 8:(c + 1) * 8]
                scores.append(sum(row[:4]) - sum(row[4:8]) * 10)
        # Pack into 256-byte (64 x INT32) images and write through lent_write!
        images = (len(scores) + 63) // 64
        for g in range(images):
            chunk = scores[g * 64:(g + 1) * 64]
            chunk += [0] * (64 - len(chunk))
            img_bytes = struct.pack("<64i", *chunk)
            rc = host.module.lent_write(out_addr + g * 256, img_bytes)
            assert rc == OK, f"lent_write failed with {rc}"
        return ST_OK, images

    host = MultiClassHost("mem=512K", tile_handler=mock_kernel)
    host.boot_runtime()

    # 1. Bitwise builtins
    for expr, want in (
        ("(bit-and 255 15)", 15),
        ("(bit-or 240 15)", 255),
        ("(bit-xor 255 170)", 85),
        ("(shl 1 32)", 1 << 32),
        ("(shr (shl 9 32) 32)", 9),
        ("(bit-and (shr 36621642193 16) 15)", (36621642193 >> 16) & 15),
    ):
        st, res = host.eval_lisp(expr)
        assert st == ST_OK and untag_fixnum(res) == want, (expr, st, res)

    # 2. Normal scoring + negative scores + multi-image (70 candidates -> 2 images!)
    src = """
        (tile-mem-clear 640)
        ; Candidate 0: bytes [10,20,30,40, 1,0,0,0] -> 100 - 10 = 90
        (tile-put-byte 0 10) (tile-put-byte 1 20) (tile-put-byte 2 30) (tile-put-byte 3 40)
        (tile-put-byte 4 1)
        ; Candidate 1: bytes [5,0,0,0, 10,0,0,0] -> 5 - 100 = -95
        (tile-put-byte 8 5) (tile-put-byte 12 10)
        ; Candidate 65 (in second 256-byte image!): word with byte0=7, byte4=2 -> 7 - 20 = -13
        (tile-put-word (* 65 8) (+ 7 (shl 2 32)))
        (let ((imgs (tile-score 1 70 (* 70 8))))
          (+ (* imgs 100000)
             (+ (* (+ (tile-get-i32 0) 200) 1000)
                (+ (+ (tile-get-i32 1) 200)
                   (* (+ (tile-get-i32 65) 200) 1000000)))))
    """
    st, res = host.eval_lisp(src)
    expected = 2 * 100000 + (90 + 200) * 1000 + (-95 + 200) + (-13 + 200) * 1000000
    assert st == ST_OK and untag_fixnum(res) == expected, (st, untag_fixnum(res), expected)

    # 3. INT32_MIN / INT32_MAX sign extension via kernel 2
    st, res = host.eval_lisp("""
        (tile-score 2 6 48)
        (list (tile-get-i32 0) (tile-get-i32 1) (tile-get-i32 2)
              (tile-get-i32 3) (tile-get-i32 4) (tile-get-i32 5))
    """)
    assert st == ST_OK
    st, r4 = host.eval_lisp("(progn (tile-score 2 6 48) (tile-get-i32 4))")
    assert st == ST_OK and untag_fixnum(r4) == 2147483647
    st, r5 = host.eval_lisp("(progn (tile-score 2 6 48) (tile-get-i32 5))")
    assert st == ST_OK and untag_fixnum(r5) == -2147483648

    # 4. Error propagation: bad kernel (-0x100 = -256) and bad input (-0x101 = -257)
    st, res = host.eval_lisp("(tile-score 999 4 32)")
    assert st == ST_OK and untag_fixnum(res) == -0x100
    st, res = host.eval_lisp("(tile-score 1 10 16)")
    assert st == ST_OK and untag_fixnum(res) == -0x101


@test("runtime.tile_work_8puzzle_lisp_search", batch="runtime_tiles")
def test_tile_work_8puzzle_lisp_search():
    """36-bit bit-packed 8-puzzle Lisp search loop calling MegaPad's borrowed
    tile kernel via (tile-score) to compute Manhattan distances and solve a
    scrambled 3x3 board down to the goal state."""
    # Board representation: 9 cells (idx 0..8), 4 bits per cell (36 bits total!).
    # Goal: pos 0..7 hold tiles 1..8, pos 8 holds 0 (blank).
    GOAL_POS = {1: 0, 2: 1, 3: 2, 4: 3, 5: 4, 6: 5, 7: 6, 8: 7}

    def manhattan_kernel(host: MultiClassHost, kid: int, count: int, in_addr: int,
                         in_len: int, out_addr: int, out_len: int) -> tuple[int, int]:
        assert kid == 1 and in_len >= count * 16
        raw = host.get_bytes(in_addr, count * 16)
        scores = []
        for c in range(count):
            dist = 0
            for pos in range(9):
                tile = raw[c * 16 + pos]
                if tile != 0:
                    gpos = GOAL_POS[tile]
                    dist += abs(pos // 3 - gpos // 3) + abs(pos % 3 - gpos % 3)
            scores.append(dist)
        scores += [0] * (64 - len(scores))
        assert host.module.lent_write(out_addr, struct.pack("<64i", *scores)) == OK
        return ST_OK, 1

    host = MultiClassHost("mem=512K", tile_handler=manhattan_kernel)
    host.boot_runtime()

    def pack_board(cells: list[int]) -> int:
        v = 0
        for i, t in enumerate(cells):
            v |= (t & 0xF) << (i * 4)
        return v

    goal = pack_board([1, 2, 3, 4, 5, 6, 7, 8, 0])
    # 5 moves from goal:
    # goal: [1,2,3, 4,5,6, 7,8,0]
    # up:   [1,2,3, 4,5,0, 7,8,6]
    # left: [1,2,3, 4,0,5, 7,8,6]
    # up:   [1,0,3, 4,2,5, 7,8,6]
    # left: [0,1,3, 4,2,5, 7,8,6]
    # down: [4,1,3, 0,2,5, 7,8,6]
    start = pack_board([4, 1, 3, 0, 2, 5, 7, 8, 6])

    lisp_solver = f"""
        (defun get-cell (b pos)
          (bit-and (shr b (* pos 4)) 15))

        (defun set-cell (b pos val)
          (let* ((sh (* pos 4))
                 (old (get-cell b pos)))
            (bit-or (bit-xor b (shl old sh)) (shl val sh))))

        (defun swap-cells (b p1 p2)
          (let* ((v1 (get-cell b p1))
                 (v2 (get-cell b p2)))
            (set-cell (set-cell b p1 v2) p2 v1)))

        (defun find-blank (b)
          (let ((i 0) (found -1))
            (while (and (< i 9) (< found 0))
              (if (= (get-cell b i) 0)
                (set! found i)
                (set! i (+ i 1))))
            found))

        (defun neighbors (b)
          (let* ((z (find-blank b))
                 (r (/ z 3))
                 (c (mod z 3))
                 (res nil))
            (when (> r 0) (set! res (cons (swap-cells b z (- z 3)) res)))
            (when (< r 2) (set! res (cons (swap-cells b z (+ z 3)) res)))
            (when (> c 0) (set! res (cons (swap-cells b z (- z 1)) res)))
            (when (< c 2) (set! res (cons (swap-cells b z (+ z 1)) res)))
            res))

        (defun stage-board (idx b)
          (let ((base (* idx 16)) (p 0))
            (while (< p 9)
              (tile-put-byte (+ base p) (get-cell b p))
              (set! p (+ p 1)))))

        (defun solve (cur goal)
          (let ((steps 0) (prev -1))
            (while (and (not (= cur goal)) (< steps 20))
              (let* ((cands (neighbors cur))
                     (c-list cands)
                     (n 0))
                (tile-mem-clear 64)
                (while (consp c-list)
                  (stage-board n (car c-list))
                  (set! n (+ n 1))
                  (set! c-list (cdr c-list)))
                (tile-score 1 n (* n 16))
                (let ((i 0) (best-b nil) (best-h 999) (cl cands))
                  (while (< i n)
                    (let ((cand (car cl))
                          (h (tile-get-i32 i)))
                      (when (and (not (= cand prev)) (< h best-h))
                        (set! best-h h)
                        (set! best-b cand)))
                    (set! i (+ i 1))
                    (set! cl (cdr cl)))
                  (set! prev cur)
                  (set! cur best-b)
                  (set! steps (+ steps 1)))))
            (if (= cur goal) steps -1)))
    """
    st, res = host.eval_lisp(lisp_solver, tag_fixnum(start), tag_fixnum(goal))
    assert st == ST_OK and is_fixnum(res)
    assert untag_fixnum(res) == 5, f"Expected 5 moves to solve 8-puzzle, got {untag_fixnum(res)}"
    assert len(host.tile_calls) == 5


# ============================================================================
# Batch runtime_sandbox: Part 9c LM-1 Sandbox Engine (CLASS_SANDBOX = 2)
# ============================================================================

@test("runtime.sandbox_scalar_arithmetic_and_64bit_extremes", batch="runtime_sandbox")
def test_sandbox_scalar_arithmetic_and_64bit_extremes():
    """Verify all 11 stack ops and all 31 64-bit ALU/cmp/bitwise/shift opcodes
    including INT64_MIN/MAX, signed truncated-toward-zero division, Forth -1/0
    booleans, and exact divide/shift traps before charging."""
    host = MultiClassHost("mem=512K")
    host.boot_runtime()

    INT64_MIN = -(1 << 63)
    INT64_MAX = (1 << 63) - 1
    U64_MIN = 1 << 63
    U64_MAX = (1 << 64) - 1

    # 1. Stack ops: 1 2 SWAP -> (2 1); 3 OVER -> (2 1 3 1); ROT -> (2 3 1 1);
    #    4 5 NIP -> (2 3 1 1 5); TUCK -> (2 3 1 5 1 5); 2DROP -> (2 3 1 5);
    #    2SWAP -> (1 5 2 3); 2OVER -> (1 5 2 3 1 5); 2DUP -> (1 5 2 3 1 5 1 5);
    #    DROP DUP -> (1 5 2 3 1 5 1 1)  (8 results!)
    stack_prog = [
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=2),
        dec_inst(0x12, 2, 2, 1),  # SWAP -> 2 1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=3),
        dec_inst(0x13, 2, 3, 1),  # OVER -> 2 1 3 1
        dec_inst(0x14, 3, 3, 1),  # ROT  -> 2 3 1 1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=4),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x15, 2, 1, 1),  # NIP  -> 2 3 1 1 5
        dec_inst(0x16, 2, 3, 1),  # TUCK -> 2 3 1 5 1 5
        dec_inst(0x17, 2, 0, 1),  # 2DROP-> 2 3 1 5
        dec_inst(0x19, 4, 4, 1),  # 2SWAP-> 1 5 2 3
        dec_inst(0x1A, 4, 6, 1),  # 2OVER-> 1 5 2 3 1 5
        dec_inst(0x18, 2, 4, 1),  # 2DUP -> 1 5 2 3 1 5 1 5
        dec_inst(0x10, 1, 0, 1),  # DROP -> 1 5 2 3 1 5 1
        dec_inst(0x11, 1, 2, 1),  # DUP  -> 1 5 2 3 1 5 1 1
        dec_inst(0x06, 0, 0, 1),  # RETURN
    ]
    res = host.run_sandbox(make_sbx_req(stack_prog, entry_results=8))
    assert res["class"] == SBOX_CLASS_OK and res["result_count"] == 8
    assert struct.unpack("<8q", res["payload"]) == (1, 5, 2, 3, 1, 5, 1, 1)
    assert res["usage_inst"] == 17

    # 2. Arithmetic, signed truncated division, INT64_MIN/MAX extremes
    arith_prog = [
        dec_inst(0x01, 0, 1, 1, lit_or_callee=7),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=3),
        dec_inst(0x20, 2, 1, 1),  # ADD = 10
        dec_inst(0x01, 0, 1, 1, lit_or_callee=7),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=3),
        dec_inst(0x21, 2, 1, 1),  # SUB = 4
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-7),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=3),
        dec_inst(0x22, 2, 1, 1),  # MUL = -21
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-7),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=2),
        dec_inst(0x23, 2, 1, 2),  # DIV-S = -3
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-7),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=2),
        dec_inst(0x24, 2, 1, 2),  # REM-S = -1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=7),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-2),
        dec_inst(0x25, 2, 2, 3),  # DIVMOD-S -> rem=1, quot=-3
        dec_inst(0x01, 0, 1, 1, lit_or_callee=U64_MIN),
        dec_inst(0x26, 1, 1, 1),  # NEG(INT64_MIN) = INT64_MIN
        dec_inst(0x01, 0, 1, 1, lit_or_callee=U64_MIN),
        dec_inst(0x27, 1, 1, 1),  # ABS(INT64_MIN) = INT64_MIN
        dec_inst(0x01, 0, 1, 1, lit_or_callee=INT64_MAX),
        dec_inst(0x2A, 1, 1, 1),  # INC(INT64_MAX) = INT64_MIN
        dec_inst(0x01, 0, 1, 1, lit_or_callee=U64_MIN),
        dec_inst(0x2B, 1, 1, 1),  # DEC(INT64_MIN) = INT64_MAX
        dec_inst(0x01, 0, 1, 1, lit_or_callee=U64_MIN),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=INT64_MAX),
        dec_inst(0x28, 2, 1, 1),  # MIN-S = INT64_MIN
        dec_inst(0x01, 0, 1, 1, lit_or_callee=U64_MIN),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=INT64_MAX),
        dec_inst(0x29, 2, 1, 1),  # MAX-S = INT64_MAX
        dec_inst(0x01, 0, 1, 1, lit_or_callee=U64_MIN),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-2),
        dec_inst(0x23, 2, 1, 2),  # INT64_MIN / -2 = +2^62
        dec_inst(0x06, 0, 0, 1),  # RETURN
    ]
    res = host.run_sandbox(make_sbx_req(arith_prog, entry_results=14))
    assert res["class"] == SBOX_CLASS_OK
    assert struct.unpack("<14q", res["payload"]) == (
        10, 4, -21, -3, -1, 1, -3,
        INT64_MIN, INT64_MIN, INT64_MIN, INT64_MAX,
        INT64_MIN, INT64_MAX, 1 << 62,
    )

    # 3. All 13 comparisons + 6 bitwise/shift ops
    cmp_prog = [
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x2C, 2, 1, 1),  # EQ -> -1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x2D, 2, 1, 1),  # NE -> 0
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
        dec_inst(0x2E, 2, 1, 1),  # LT-S(-1, 1) -> -1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
        dec_inst(0x32, 2, 1, 1),  # LT-U(-1, 1) -> 0
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
        dec_inst(0x34, 2, 1, 1),  # GT-U(-1, 1) -> -1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x36, 1, 1, 1),  # ZERO?(0) -> -1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=U64_MIN),
        dec_inst(0x37, 1, 1, 1),  # NEGATIVE?(INT64_MIN) -> -1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=U64_MIN),
        dec_inst(0x38, 1, 1, 1),  # POSITIVE?(INT64_MIN) -> 0
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
        dec_inst(0x38, 1, 1, 1),  # POSITIVE?(1) -> -1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0xF0),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0x3C),
        dec_inst(0x39, 2, 1, 1),  # AND -> 0x30
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0xF0),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0x0F),
        dec_inst(0x3A, 2, 1, 1),  # OR -> 0xFF
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0xFF),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0xAA),
        dec_inst(0x3B, 2, 1, 1),  # XOR -> 0x55
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x3C, 1, 1, 1),  # NOT(0) -> -1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=63),
        dec_inst(0x3D, 2, 1, 1),  # SHL(1, 63) -> INT64_MIN
        dec_inst(0x01, 0, 1, 1, lit_or_callee=U64_MAX),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
        dec_inst(0x3E, 2, 1, 1),  # SHR-U(-1, 1) -> INT64_MAX
        dec_inst(0x06, 0, 0, 1),
    ]
    res = host.run_sandbox(make_sbx_req(cmp_prog, entry_results=15))
    assert res["class"] == SBOX_CLASS_OK
    assert struct.unpack("<15q", res["payload"]) == (
        -1, 0, -1, 0, -1, -1, -1, 0, -1,
        0x30, 0xFF, 0x55, -1, INT64_MIN, INT64_MAX,
    )

    # 4. Traps BEFORE charging (usage_inst == 2 from the two LIT.I64 only!)
    for op, a, b, want_trap in (
        (0x23, 7, 0, SBOX_TRAP_DIVIDE_BY_ZERO),
        (0x24, 7, 0, SBOX_TRAP_DIVIDE_BY_ZERO),
        (0x25, 7, 0, SBOX_TRAP_DIVIDE_BY_ZERO),
        (0x23, U64_MIN, -1, SBOX_TRAP_DIVIDE_OVERFLOW),
        (0x24, U64_MIN, -1, SBOX_TRAP_DIVIDE_OVERFLOW),
        (0x25, U64_MIN, -1, SBOX_TRAP_DIVIDE_OVERFLOW),
        (0x3D, 1, 64, SBOX_TRAP_SHIFT_RANGE),
        (0x3D, 1, -1, SBOX_TRAP_SHIFT_RANGE),
        (0x3E, 1, 64, SBOX_TRAP_SHIFT_RANGE),
    ):
        prog = [
            dec_inst(0x01, 0, 1, 1, lit_or_callee=a),
            dec_inst(0x01, 0, 1, 1, lit_or_callee=b),
            dec_inst(op, 2, 2 if op == 0x25 else 1, 3 if op == 0x25 else 2),
            dec_inst(0x06, 0, 0, 1),
        ]
        r = host.run_sandbox(make_sbx_req(prog, entry_results=2 if op == 0x25 else 1))
        assert (r["class"], r["detail"], r["usage_inst"]) == (SBOX_CLASS_GUEST_TRAP, want_trap, 2), (op, r)


@test("runtime.sandbox_control_calls_locals_loops_and_exhaustion", batch="runtime_sandbox")
def test_sandbox_control_calls_locals_loops_and_exhaustion():
    """Verify CALL/RETURN recursion with locals, counted loops (LOOP.ENTER,
    LOOP.NEXT, LOOP.NEXT.BY +/- step, zero-trip, traps 24/25), ABORT aux,
    and instruction/stack/call/loop exhaustion codes (1, 4, 5, 6)."""
    host = MultiClassHost("mem=512K")
    host.boot_runtime()

    # 1. Recursive fact(n) using CALL/RETURN, BR.ZERO, LOCAL.TEE/GET
    # fn 0 (fact, pc=0, params=1, results=1, locals=1):
    #   0: LOCAL.TEE 0       ( n -- n )
    #   1: LIT 1
    #   2: I64.LE.S          ( n <= 1 )
    #   3: BR.ZERO 7
    #   4: DROP
    #   5: LIT 1
    #   6: RETURN
    #   7: LOCAL.GET 0
    #   8: I64.DEC
    #   9: CALL 0 (start=0, locals=1, cost=2+ceil(1/8)=3)
    #  10: LOCAL.GET 0
    #  11: I64.MUL
    #  12: RETURN
    fact_prog = [
        dec_inst(0x0A, 1, 1, 1, operand=0),                   # 0: LOCAL.TEE 0
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),             # 1: LIT 1
        dec_inst(0x2F, 2, 1, 1),                              # 2: LE.S
        dec_inst(0x03, 1, 0, 1, operand=6),                   # 3: BR.ZERO -> 6
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),             # 4: LIT 1
        dec_inst(0x06, 0, 0, 1),                              # 5: RETURN
        dec_inst(0x08, 0, 1, 1, operand=0),                   # 6: LOCAL.GET 0
        dec_inst(0x2B, 1, 1, 1),                              # 7: DEC
        dec_inst(0x05, 1, 1, 3, operand=0, lit_or_callee=(1 << 32) | 0),  # 8: CALL fact
        dec_inst(0x08, 0, 1, 1, operand=0),                   # 9: LOCAL.GET 0
        dec_inst(0x22, 2, 1, 1),                              # 10: MUL
        dec_inst(0x06, 0, 0, 1),                              # 11: RETURN
    ]
    # Note: on entry fact(10) leaves 10 on stack; LOCAL.TEE leaves 10, LE.S consumes (10,1) -> 0
    # Fix base case: after LE.S stack is empty! So at pc=4 LIT 1 -> stack has 1 -> RETURN!
    res = host.run_sandbox(make_sbx_req(fact_prog, entry_locals=1, scalar_inputs=(10,)))
    assert res["class"] == SBOX_CLASS_OK
    assert struct.unpack("<q", res["payload"])[0] == 3628800

    # Call-frame exhaustion on fact(10) with limit_calls = 5 -> EXHAUST_CALL_FRAMES (5)
    res_cf = host.run_sandbox(make_sbx_req(fact_prog, entry_locals=1, scalar_inputs=(10,), limit_calls=5))
    assert (res_cf["class"], res_cf["detail"]) == (SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_CALL_FRAMES)

    # 2. Loops: sum 0..9 step +3 (= 0+3+6+9 = 18) AND countdown 0..-10 step -4 (= 0-4-8 = -12)
    loop_prog = [
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),             # 0: acc = 0
        dec_inst(0x01, 0, 1, 1, lit_or_callee=10),            # 1: limit = 10
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),             # 2: index = 0
        dec_inst(0x0B, 2, 0, 2, operand=8),                   # 3: LOOP.ENTER exit=8
        dec_inst(0x0E, 0, 1, 1),                              # 4: LOOP.INDEX
        dec_inst(0x20, 2, 1, 1),                              # 5: ADD
        dec_inst(0x01, 0, 1, 1, lit_or_callee=3),             # 6: step = 3
        dec_inst(0x0D, 1, 0, 2, operand=4),                   # 7: LOOP.NEXT.BY body=4
        # Countdown loop: limit=-10, start=0, step=-4
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),             # 8: acc2 = 0
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-10),           # 9: limit = -10
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),             # 10: index = 0
        dec_inst(0x0B, 2, 0, 2, operand=16),                  # 11: LOOP.ENTER exit=16
        dec_inst(0x0E, 0, 1, 1),                              # 12: LOOP.INDEX
        dec_inst(0x20, 2, 1, 1),                              # 13: ADD
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-4),            # 14: step = -4
        dec_inst(0x0D, 1, 0, 2, operand=12),                  # 15: LOOP.NEXT.BY body=12
        dec_inst(0x06, 0, 0, 1),                              # 16: RETURN
    ]
    res = host.run_sandbox(make_sbx_req(loop_prog, entry_results=2))
    assert res["class"] == SBOX_CLASS_OK
    assert struct.unpack("<2q", res["payload"]) == (18, -12)

    # Loop frame exhaustion (limit_loops = 0)
    res_lf = host.run_sandbox(make_sbx_req(loop_prog, entry_results=2, limit_loops=0))
    assert (res_lf["class"], res_lf["detail"]) == (SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_LOOP_FRAMES)

    # Zero-trip loop succeeds even with limit_loops = 0!
    zerotrip = [
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x0B, 2, 0, 2, operand=6),
        dec_inst(0x2A, 1, 1, 1),
        dec_inst(0x0C, 0, 0, 2, operand=4),
        dec_inst(0x06, 0, 0, 1),
    ]
    res_zt = host.run_sandbox(make_sbx_req(zerotrip, limit_loops=0))
    assert res_zt["class"] == SBOX_CLASS_OK and struct.unpack("<q", res_zt["payload"])[0] == 5

    # Loop zero-step trap (24) & signed overflow trap (25)
    zstep = [
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x0B, 2, 0, 2, operand=5),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x0D, 1, 0, 2, operand=3),
        dec_inst(0x06, 0, 0, 1),
    ]
    r_zs = host.run_sandbox(make_sbx_req(zstep, entry_results=0))
    assert (r_zs["class"], r_zs["detail"]) == (SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_LOOP_ZERO_STEP)

    lov = [
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1 << 63),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=(1 << 63) - 2),
        dec_inst(0x0B, 2, 0, 2, operand=5),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x0D, 1, 0, 2, operand=3),
        dec_inst(0x06, 0, 0, 1),
    ]
    r_lov = host.run_sandbox(make_sbx_req(lov, entry_results=0))
    assert (r_lov["class"], r_lov["detail"]) == (SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_LOOP_ARITHMETIC_OVERFLOW)

    # ABORT with aux = 513
    ab_prog = [dec_inst(0x00, 0, 0, 1), dec_inst(0x07, 0, 0, 1, operand=513)]
    r_ab = host.run_sandbox(make_sbx_req(ab_prog, entry_results=0))
    assert (r_ab["class"], r_ab["detail"], r_ab["aux"], r_ab["usage_inst"]) == (
        SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_EXPLICIT_ABORT, 513, 2,
    )

    # Instruction exhaustion (infinite loop) & data stack exhaustion
    spin = [dec_inst(0x00, 0, 0, 1), dec_inst(0x02, 0, 0, 1, operand=0)]
    r_sp = host.run_sandbox(make_sbx_req(spin, entry_results=0, limit_inst=25))
    assert (r_sp["class"], r_sp["detail"], r_sp["usage_inst"]) == (
        SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_INSTRUCTION_UNITS, 25,
    )

    deep = [dec_inst(0x01, 0, 1, 1, lit_or_callee=i) for i in range(6)] + [dec_inst(0x06, 0, 0, 1)]
    r_ds = host.run_sandbox(make_sbx_req(deep, entry_results=6, limit_stack=4))
    assert (r_ds["class"], r_ds["detail"], r_ds["usage_inst"]) == (
        SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_DATA_STACK, 4,
    )

    # Bad opcode (0x50 IMPORT.CALL) -> TRAP_BAD_OPCODE (1)
    r_bad = host.run_sandbox(make_sbx_req([dec_inst(0x50, 0, 0, 1)], entry_results=0))
    assert (r_bad["class"], r_bad["detail"]) == (SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_BAD_OPCODE)

    # Non-zero entry_pc (entry at pc=5 calling helper at pc=0)
    nonzero_entry = [
        # fn 0 (helper, pc=0): double(x) -> 2*x + 5 (locals=1)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=2),
        dec_inst(0x22, 2, 1, 1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=5),
        dec_inst(0x20, 2, 1, 1),
        dec_inst(0x06, 0, 0, 1),
        # fn 1 (entry, pc=5): CALL helper(x), add 10, RETURN
        dec_inst(0x05, 1, 1, 3, operand=0, lit_or_callee=(1 << 32) | 0),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=10),
        dec_inst(0x20, 2, 1, 1),
        dec_inst(0x06, 0, 0, 1),
    ]
    r_ne = host.run_sandbox(make_sbx_req(nonzero_entry, entry_pc=5, scalar_inputs=(7,)))
    assert r_ne["class"] == SBOX_CLASS_OK and struct.unpack("<q", r_ne["payload"])[0] == 29

    # Unknown op on SBOX_PAIR -> ST_UNSUPPORTED; pre-queued OP_CANCEL -> ST_CANCELLED;
    # mid-run OP_CANCEL on spinning VM -> SBXRES01 CLASS_CANCELLED (8)!
    host.sbox.push_to_chiplet(0x1FF, tag=900)
    host.settle()
    reps = host.sbox.pop_from_chiplet()
    assert len(reps) == 1 and ((reps[0][0] >> 32) & 0xFFFF_FFFF) == ST_UNSUPPORTED

    host.sbox.push_to_chiplet(OP_CANCEL, tag=901)
    host.sbox.push_to_chiplet(SBOX_OP_RUN, tag=901, in_addr=HOST_SBOX_IN_BUF, in_len=176,
                              out_addr=HOST_SBOX_OUT_BUF, out_len=1024)
    host.settle()
    reps = host.sbox.pop_from_chiplet()
    assert len(reps) == 1 and ((reps[0][0] >> 32) & 0xFFFF_FFFF) == ST_CANCELLED

    # Mid-run cancel: push spinning program (huge budget) + OP_CANCEL right behind it!
    spin_big = make_sbx_req(spin, entry_results=0, limit_inst=1000000)
    host.put_bytes(HOST_SBOX_IN_BUF, spin_big)
    host.sbox.push_to_chiplet(SBOX_OP_RUN, tag=902, in_addr=HOST_SBOX_IN_BUF, in_len=len(spin_big),
                              out_addr=HOST_SBOX_OUT_BUF, out_len=1024)
    host.sbox.push_to_chiplet(OP_CANCEL, tag=902)
    host.settle(limit=40000, budget=8192)
    reps = host.sbox.pop_from_chiplet()
    assert len(reps) == 1 and ((reps[0][0] >> 32) & 0xFFFF_FFFF) == ST_OK
    hdr = struct.unpack("<12Q", host.get_bytes(HOST_SBOX_OUT_BUF, 96))
    assert hdr[0] == MAGIC_SBXRES01 and hdr[2] == SBOX_CLASS_CANCELLED and hdr[3] == 1


@test("runtime.sandbox_linear_memory_and_traps", batch="runtime_sandbox")
def test_sandbox_linear_memory_and_traps():
    """Verify MEM.SIZE, LOAD8/STORE8, LOAD64/STORE64, overlap-safe MEM.MOVE,
    MEM.FILL, read-only INIT_MEM, OOB, misaligned, and negative-length traps."""
    host = MultiClassHost("mem=512K")
    host.boot_runtime()

    # 1. Read-only init_mem prefix [0..8) = b"ABCDEFGH", writable [8..64)
    mem_prog = [
        dec_inst(0x40, 0, 1, 1),                              # MEM.SIZE -> 64
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x41, 1, 1, 2),                              # LOAD8(0) -> ord('A') = 65
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
        dec_inst(0x45, 3, 0, 2),                              # MEM.MOVE(0 -> 8, 8) (cost 2+1=3)
        # Overlapping forward move: [8..16) -> [11..19), then backward move: [11..19) -> [8..16)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=11),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
        dec_inst(0x45, 3, 0, 2),                              # MEM.MOVE(8 -> 11, 8)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=11),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
        dec_inst(0x45, 3, 0, 2),                              # MEM.MOVE(11 -> 8, 8)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
        dec_inst(0x43, 1, 1, 2),                              # LOAD64(8) == u64("ABCDEFGH")
        # FILL [24..40) with 0x5A, then STORE64(-2, 48), LOAD64(48)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=24),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=16),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0x5A),
        dec_inst(0x46, 3, 0, 2),                              # MEM.FILL(24, 16, 0x5A) (cost 2+2=4)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=39),
        dec_inst(0x41, 1, 1, 2),                              # LOAD8(39) -> 0x5A
        dec_inst(0x01, 0, 1, 1, lit_or_callee=-2),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=48),
        dec_inst(0x44, 2, 0, 2),                              # STORE64(-2, 48)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=48),
        dec_inst(0x43, 1, 1, 2),                              # LOAD64(48) -> -2
        dec_inst(0x06, 0, 0, 1),
    ]
    r = host.run_sandbox(make_sbx_req(mem_prog, entry_results=5, limit_mem=64, init_mem=b"ABCDEFGH"))
    assert r["class"] == SBOX_CLASS_OK
    want_w = int.from_bytes(b"ABCDEFGH", "little")
    assert struct.unpack("<5q", r["payload"]) == (64, 65, want_w, 0x5A, -2)

    # 2. Memory traps: RO, OOB, misaligned, neg-len
    trap_cases = [
        # Write into read-only init_mem -> TRAP_MEMORY_READ_ONLY (13)
        ([dec_inst(0x01, 0, 1, 1, lit_or_callee=1), dec_inst(0x01, 0, 1, 1, lit_or_callee=4),
          dec_inst(0x42, 2, 0, 2), dec_inst(0x06, 0, 0, 1)], b"ABCDEFGH", SBOX_TRAP_MEMORY_READ_ONLY),
        # Load OOB -> TRAP_MEMORY_OUT_OF_BOUNDS (11)
        ([dec_inst(0x01, 0, 1, 1, lit_or_callee=64), dec_inst(0x41, 1, 1, 2), dec_inst(0x06, 0, 0, 1)],
         b"", SBOX_TRAP_MEMORY_OUT_OF_BOUNDS),
        # Store OOB negative -> TRAP_MEMORY_OUT_OF_BOUNDS (11)
        ([dec_inst(0x01, 0, 1, 1, lit_or_callee=1), dec_inst(0x01, 0, 1, 1, lit_or_callee=-1),
          dec_inst(0x42, 2, 0, 2), dec_inst(0x06, 0, 0, 1)], b"", SBOX_TRAP_MEMORY_OUT_OF_BOUNDS),
        # Load64 misaligned -> TRAP_MEMORY_MISALIGNED (12)
        ([dec_inst(0x01, 0, 1, 1, lit_or_callee=4), dec_inst(0x43, 1, 1, 2), dec_inst(0x06, 0, 0, 1)],
         b"", SBOX_TRAP_MEMORY_MISALIGNED),
        # Store64 negative misaligned (-1) -> TRAP_MEMORY_MISALIGNED (12) before OOB!
        ([dec_inst(0x01, 0, 1, 1, lit_or_callee=1), dec_inst(0x01, 0, 1, 1, lit_or_callee=-1),
          dec_inst(0x44, 2, 0, 2), dec_inst(0x06, 0, 0, 1)], b"", SBOX_TRAP_MEMORY_MISALIGNED),
        # Move negative len -> TRAP_INVALID_LENGTH (22)
        ([dec_inst(0x01, 0, 1, 1, lit_or_callee=0), dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
          dec_inst(0x01, 0, 1, 1, lit_or_callee=-1), dec_inst(0x45, 3, 0, 2), dec_inst(0x06, 0, 0, 1)],
         b"", SBOX_TRAP_INVALID_LENGTH),
        # Move src OOB -> TRAP_MEMORY_OUT_OF_BOUNDS (11)
        ([dec_inst(0x01, 0, 1, 1, lit_or_callee=60), dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
          dec_inst(0x01, 0, 1, 1, lit_or_callee=8), dec_inst(0x45, 3, 0, 2), dec_inst(0x06, 0, 0, 1)],
         b"", SBOX_TRAP_MEMORY_OUT_OF_BOUNDS),
        # Move dst OOB -> TRAP_MEMORY_READ_ONLY (13) (matches vm.f!)
        ([dec_inst(0x01, 0, 1, 1, lit_or_callee=0), dec_inst(0x01, 0, 1, 1, lit_or_callee=60),
          dec_inst(0x01, 0, 1, 1, lit_or_callee=8), dec_inst(0x45, 3, 0, 2), dec_inst(0x06, 0, 0, 1)],
         b"", SBOX_TRAP_MEMORY_READ_ONLY),
        # Fill dst OOB -> TRAP_MEMORY_READ_ONLY (13) (matches vm.f!)
        ([dec_inst(0x01, 0, 1, 1, lit_or_callee=60), dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
          dec_inst(0x01, 0, 1, 1, lit_or_callee=1), dec_inst(0x46, 3, 0, 2), dec_inst(0x06, 0, 0, 1)],
         b"", SBOX_TRAP_MEMORY_READ_ONLY),
    ]
    for prog, imem, want_trap in trap_cases:
        res = host.run_sandbox(make_sbx_req(prog, entry_results=0, limit_mem=64, init_mem=imem))
        assert (res["class"], res["detail"]) == (SBOX_CLASS_GUEST_TRAP, want_trap), (want_trap, res)


@test("runtime.sandbox_typed_values_codec_and_all_opcodes", batch="runtime_sandbox")
def test_sandbox_typed_values_codec_and_all_opcodes():
    """Verify canonical value-codec.md golden vectors, all 16 typed-value
    opcodes (0x60..0x68, 0x70..0x76), exact UTF-8 & MAP-order traps, exact
    value-op/copy/arena/result exhaustions, and coexistence with EVAL_LISP."""
    host = MultiClassHost("mem=512K")
    host.boot_runtime()

    # 1. Golden canonical byte vectors from value-codec.md §9.1 round-trip verbatim!
    echo_prog = [dec_inst(0x06, 0, 0, 1)]  # RETURN input root directly
    goldens = [
        bytes.fromhex("00000000000000000000000000000000"),  # NULL
        bytes.fromhex("010000000000000008000000000000000000000000000000"),  # BOOL false
        bytes.fromhex("05000000000000000000000000000000"),  # empty LIST
        val_map([]),                                        # empty MAP
        val_bytes(b""),                                     # empty BYTES
        val_utf8(""),                                       # empty UTF8
        bytes.fromhex(
            "05000000020000002900000000000000"
            "020000000000000008000000000000000100000000000000"
            "0400000000000000010000000000000061"
        ),  # LIST[I64(1), UTF8("a")]
        val_map([
            ("alpha", val_i64(-(1 << 63))),
            ("beta", val_bool(True)),
            ("gamma", val_bytes(b"\x00\xFF\x42")),
            ("é€😀", val_list([val_null(), val_utf8("ok")])),
        ]),
    ]
    for g in goldens:
        r = host.run_sandbox(make_sbx_req(echo_prog, typed=True, input_bytes=g))
        assert r["class"] == SBOX_CLASS_OK and r["result_count"] == 1
        assert r["payload"] == g, (g.hex(), r["payload"].hex())

    # 2. V.I64.GET + ADD + V.NEW.I64 (including INT64_MIN!)
    inc_prog = [
        dec_inst(0x62, 1, 1, 2),                  # V.I64.GET
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
        dec_inst(0x20, 2, 1, 1),                  # ADD
        dec_inst(0x72, 1, 1, 2),                  # V.NEW.I64
        dec_inst(0x06, 0, 0, 1),
    ]
    r = host.run_sandbox(make_sbx_req(inc_prog, typed=True, input_bytes=val_i64(-(1 << 63))))
    assert r["class"] == SBOX_CLASS_OK and r["payload"] == val_i64(-(1 << 63) + 1)
    assert (r["usage_inst"], r["usage_vops"], r["usage_copy"]) == (7, 2, 0)

    # Type mismatch: V.I64.GET on BOOL -> TRAP_VALUE_TYPE_MISMATCH (15)
    r_tm = host.run_sandbox(make_sbx_req(inc_prog, typed=True, input_bytes=val_bool(True)))
    assert (r_tm["class"], r_tm["detail"], r_tm["usage_inst"]) == (
        SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_VALUE_TYPE_MISMATCH, 0,
    )

    # 3. V.BOOL.GET + NOT + V.NEW.BOOL + invalid bool (2) -> trap 15
    bool_prog = [
        dec_inst(0x61, 1, 1, 2),
        dec_inst(0x3C, 1, 1, 1),
        dec_inst(0x71, 1, 1, 2),
        dec_inst(0x06, 0, 0, 1),
    ]
    r = host.run_sandbox(make_sbx_req(bool_prog, typed=True, input_bytes=val_bool(True)))
    assert r["class"] == SBOX_CLASS_OK and r["payload"] == val_bool(False)

    bad_bool = [
        dec_inst(0x10, 1, 0, 1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=2),
        dec_inst(0x71, 1, 1, 2),
        dec_inst(0x06, 0, 0, 1),
    ]
    r_bb = host.run_sandbox(make_sbx_req(bad_bool, typed=True))
    assert (r_bb["class"], r_bb["detail"]) == (SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_VALUE_TYPE_MISMATCH)

    # 4. V.TYPE, V.LEN, V.LIST.GET (+ OOB trap 16), V.MAP.KEY, V.MAP.VALUE
    map_in = val_map([("a", val_i64(10)), ("b", val_bool(True)), ("cc", val_utf8("hi")), ("d", val_i64(40)), ("e", val_i64(50))])
    # V.MAP.FIND("b") on 5-entry map:
    #   lo=0, hi=5 -> mid=2 ("cc", len 2): "b" < "cc" -> hi=2
    #   lo=0, hi=2 -> mid=1 ("b", len 1): match!
    #   compared_entries = 2, compared_key_bytes = 2 + 1 = 3
    #   V.MAP.FIND cost = 4 + ceil(1/8) + 2 + ceil(3/8) = 4 + 1 + 2 + 1 = 8!
    find_prog = [
        dec_inst(0x01, 0, 1, 1, lit_or_callee=ord("b")),  # 1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),         # 1
        dec_inst(0x42, 2, 0, 2),                          # 2: MEM.STORE8('b', 0)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),         # 1: key_off=0
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),         # 1: key_len=1
        dec_inst(0x14, 3, 3, 1),                          # 1: ROT -> (0, 1, map)
        dec_inst(0x67, 3, 2, 4),                          # 8: V.MAP.FIND -> (val, -1)
        dec_inst(0x03, 1, 0, 1, operand=10),              # 1: BR.ZERO -> miss
        dec_inst(0x06, 0, 0, 1),                          # 1: RETURN val
        dec_inst(0x00, 0, 0, 1),                          # 9: pad
        dec_inst(0x10, 1, 0, 1),                          # 10: DROP 0
        dec_inst(0x70, 0, 1, 2),                          # 11: V.NEW.NULL
        dec_inst(0x06, 0, 0, 1),                          # 12: RETURN
    ]
    r_hit = host.run_sandbox(make_sbx_req(find_prog, typed=True, input_bytes=map_in))
    assert r_hit["class"] == SBOX_CLASS_OK and r_hit["payload"] == val_bool(True)
    # Exact instruction cost: 1+1+2+1+1+1+8+1+1 = 17, value_ops = 1, copy = 0!
    assert (r_hit["usage_inst"], r_hit["usage_vops"], r_hit["usage_copy"]) == (17, 1, 0)

    # Miss on "z" -> returns NULL
    find_prog[0] = dec_inst(0x01, 0, 1, 1, lit_or_callee=ord("z"))
    r_miss = host.run_sandbox(make_sbx_req(find_prog, typed=True, input_bytes=map_in))
    assert r_miss["class"] == SBOX_CLASS_OK and r_miss["payload"] == val_null()
    assert r_miss["usage_vops"] == 2  # V.MAP.FIND + V.NEW.NULL

    # V.MAP.KEY(2) -> "cc", V.MAP.VALUE(3) -> 40
    mk_prog = [dec_inst(0x01, 0, 1, 1, lit_or_callee=2), dec_inst(0x12, 2, 2, 1),
               dec_inst(0x65, 2, 1, 3), dec_inst(0x06, 0, 0, 1)]
    assert host.run_sandbox(make_sbx_req(mk_prog, typed=True, input_bytes=map_in))["payload"] == val_utf8("cc")
    mv_prog = [dec_inst(0x01, 0, 1, 1, lit_or_callee=3), dec_inst(0x12, 2, 2, 1),
               dec_inst(0x66, 2, 1, 3), dec_inst(0x06, 0, 0, 1)]
    assert host.run_sandbox(make_sbx_req(mv_prog, typed=True, input_bytes=map_in))["payload"] == val_i64(40)

    # V.LIST.GET hit & OOB (16)
    list_in = val_list([val_i64(11), val_i64(22)])
    lg_prog = [dec_inst(0x01, 0, 1, 1, lit_or_callee=1), dec_inst(0x12, 2, 2, 1),
               dec_inst(0x64, 2, 1, 3), dec_inst(0x06, 0, 0, 1)]
    assert host.run_sandbox(make_sbx_req(lg_prog, typed=True, input_bytes=list_in))["payload"] == val_i64(22)
    lg_prog[0] = dec_inst(0x01, 0, 1, 1, lit_or_callee=5)
    r_oob = host.run_sandbox(make_sbx_req(lg_prog, typed=True, input_bytes=list_in))
    assert (r_oob["class"], r_oob["detail"]) == (SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_VALUE_INDEX_RANGE)

    # 5. V.BLOB.COPY + V.NEW.BYTES + copy_bytes accounting + exhaustion (3)
    blob_prog = [
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1),   # val_off = 1
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),   # mem_off = 0
        dec_inst(0x14, 3, 3, 1),                    # (1, 0, val)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=3),   # len = 3
        dec_inst(0x12, 2, 2, 1),                    # (1, 0, 3, val)
        dec_inst(0x68, 4, 0, 4),                    # V.BLOB.COPY (cost 4+1=5, copy=3)
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=3),
        dec_inst(0x73, 2, 1, 4),                    # V.NEW.BYTES (cost 4+1=5, copy=3)
        dec_inst(0x06, 0, 0, 1),
    ]
    r_bc = host.run_sandbox(make_sbx_req(blob_prog, typed=True, input_bytes=val_bytes(b"hello!")))
    assert r_bc["class"] == SBOX_CLASS_OK and r_bc["payload"] == val_bytes(b"ell")
    assert (r_bc["usage_vops"], r_bc["usage_copy"]) == (2, 6)

    # Copy exhaustion when limit_copy = 5 (V.BLOB.COPY takes 3, V.NEW.BYTES needs 3 -> exhaust 3!)
    r_ce = host.run_sandbox(make_sbx_req(blob_prog, typed=True, input_bytes=val_bytes(b"hello!"), limit_copy=5))
    assert (r_ce["class"], r_ce["detail"], r_ce["usage_copy"]) == (
        SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_COPY_BYTES, 3,
    )

    # 6. V.NEW.UTF8 valid & invalid sequences (overlong, surrogate, stray cont, >U+10FFFF)
    for bad_utf8 in (b"\xC0\x80", b"\xED\xA0\x80", b"\x80", b"\xE2\x82", b"\xF5\x80\x80\x80", b"\xFF"):
        u_prog = [
            dec_inst(0x10, 1, 0, 1),
            dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
            dec_inst(0x01, 0, 1, 1, lit_or_callee=len(bad_utf8)),
            dec_inst(0x74, 2, 1, 4),
            dec_inst(0x06, 0, 0, 1),
        ]
        r_u = host.run_sandbox(make_sbx_req(u_prog, typed=True, init_mem=bad_utf8))
        assert (r_u["class"], r_u["detail"]) == (SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_INVALID_UTF8), bad_utf8

    good_utf8 = "é€😀".encode("utf-8")
    u_ok = [
        dec_inst(0x10, 1, 0, 1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=len(good_utf8)),
        dec_inst(0x74, 2, 1, 4),
        dec_inst(0x06, 0, 0, 1),
    ]
    r_uo = host.run_sandbox(make_sbx_req(u_ok, typed=True, init_mem=good_utf8))
    assert r_uo["class"] == SBOX_CLASS_OK and r_uo["payload"] == val_utf8("é€😀")

    # 7. V.NEW.LIST (DAG sharing input handle twice!) & V.NEW.MAP (ok, dup key 18, unsorted 27)
    dag_list = [
        dec_inst(0x11, 1, 2, 1),                    # DUP input handle
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x44, 2, 0, 2),                    # STORE64 at 0
        dec_inst(0x01, 0, 1, 1, lit_or_callee=8),
        dec_inst(0x44, 2, 0, 2),                    # STORE64 at 8
        dec_inst(0x01, 0, 1, 1, lit_or_callee=0),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=2),
        dec_inst(0x75, 2, 1, 4),                    # V.NEW.LIST(0, 2) -> [in, in]
        dec_inst(0x06, 0, 0, 1),
    ]
    r_dl = host.run_sandbox(make_sbx_req(dag_list, typed=True, input_bytes=val_i64(77)))
    assert r_dl["class"] == SBOX_CLASS_OK and r_dl["payload"] == val_list([val_i64(77), val_i64(77)])

    # V.NEW.MAP: valid ["a": 7, "b": 7], duplicate ["a": 7, "a": 7] -> 18, unsorted ["b": 7, "a": 7] -> 27
    def make_map_prog(k0_off: int, k1_off: int) -> list[bytes]:
        # init_mem = b"ab" (0='a', 1='b'); writable starts at 16
        return [
            dec_inst(0x01, 0, 1, 1, lit_or_callee=k0_off),
            dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
            dec_inst(0x74, 2, 1, 4),                # k0 = V.NEW.UTF8
            dec_inst(0x01, 0, 1, 1, lit_or_callee=16),
            dec_inst(0x44, 2, 0, 2),                # pairs[0].k = k0
            dec_inst(0x11, 1, 2, 1),                # DUP input val
            dec_inst(0x01, 0, 1, 1, lit_or_callee=24),
            dec_inst(0x44, 2, 0, 2),                # pairs[0].v = val
            dec_inst(0x01, 0, 1, 1, lit_or_callee=k1_off),
            dec_inst(0x01, 0, 1, 1, lit_or_callee=1),
            dec_inst(0x74, 2, 1, 4),                # k1 = V.NEW.UTF8
            dec_inst(0x01, 0, 1, 1, lit_or_callee=32),
            dec_inst(0x44, 2, 0, 2),                # pairs[1].k = k1
            dec_inst(0x01, 0, 1, 1, lit_or_callee=40),
            dec_inst(0x44, 2, 0, 2),                # pairs[1].v = val
            dec_inst(0x01, 0, 1, 1, lit_or_callee=16),
            dec_inst(0x01, 0, 1, 1, lit_or_callee=2),
            dec_inst(0x76, 2, 1, 4),                # V.NEW.MAP(16, 2)
            dec_inst(0x06, 0, 0, 1),
        ]

    r_mok = host.run_sandbox(make_sbx_req(make_map_prog(0, 1), typed=True, input_bytes=val_i64(7), init_mem=b"ab"))
    assert r_mok["class"] == SBOX_CLASS_OK
    assert r_mok["payload"] == val_map([("a", val_i64(7)), ("b", val_i64(7))])

    r_mdup = host.run_sandbox(make_sbx_req(make_map_prog(0, 0), typed=True, input_bytes=val_i64(7), init_mem=b"ab"))
    assert (r_mdup["class"], r_mdup["detail"]) == (SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_DUPLICATE_MAP_KEY)

    r_mord = host.run_sandbox(make_sbx_req(make_map_prog(1, 0), typed=True, input_bytes=val_i64(7), init_mem=b"ab"))
    assert (r_mord["class"], r_mord["detail"]) == (SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_MAP_KEY_ORDER)

    # 8. Forged handle trap (14), value_ops exhaustion (2), arena nodes (7), arena bytes (8),
    #    expanded result nodes (9), expanded result bytes (10)
    forged = [dec_inst(0x10, 1, 0, 1), dec_inst(0x01, 0, 1, 1, lit_or_callee=12345),
              dec_inst(0x60, 1, 1, 2), dec_inst(0x06, 0, 0, 1)]
    r_fh = host.run_sandbox(make_sbx_req(forged, typed=True))
    assert (r_fh["class"], r_fh["detail"]) == (SBOX_CLASS_GUEST_TRAP, SBOX_TRAP_INVALID_VALUE_HANDLE)

    r_vo = host.run_sandbox(make_sbx_req(inc_prog, typed=True, input_bytes=val_i64(5), limit_vops=1))
    assert (r_vo["class"], r_vo["detail"]) == (SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_VALUE_OPS)

    many_i64 = [
        dec_inst(0x10, 1, 0, 1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=1), dec_inst(0x72, 1, 1, 2), dec_inst(0x10, 1, 0, 1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=2), dec_inst(0x72, 1, 1, 2), dec_inst(0x10, 1, 0, 1),
        dec_inst(0x01, 0, 1, 1, lit_or_callee=3), dec_inst(0x72, 1, 1, 2),
        dec_inst(0x06, 0, 0, 1),
    ]
    r_an = host.run_sandbox(make_sbx_req(many_i64, typed=True, limit_out_nodes=2))
    assert (r_an["class"], r_an["detail"]) == (SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_OUTPUT_ARENA_NODES)

    r_ab = host.run_sandbox(make_sbx_req(many_i64, typed=True, limit_out_bytes=40))
    assert (r_ab["class"], r_ab["detail"]) == (SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_OUTPUT_ARENA_BYTES)

    # DAG result exhaustion: arena creates 1 list node (<= limit_out_nodes=2),
    # but expanded list [in, in] has 3 nodes (> limit_out_nodes=2) -> EXHAUST_OUTPUT_RESULT_NODES (9)!
    r_rn = host.run_sandbox(make_sbx_req(dag_list, typed=True, input_bytes=val_i64(77), limit_out_nodes=2))
    assert (r_rn["class"], r_rn["detail"]) == (SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_OUTPUT_RESULT_NODES)

    # DAG expanded bytes: own=32 <= 60, but expanded = 32 + 24 + 24 = 80 > 60 -> EXHAUST_OUTPUT_RESULT_BYTES (10)!
    r_rb = host.run_sandbox(make_sbx_req(dag_list, typed=True, input_bytes=val_i64(77), limit_out_bytes=60))
    assert (r_rb["class"], r_rb["detail"]) == (SBOX_CLASS_RESOURCE_EXHAUSTED, SBOX_EXHAUST_OUTPUT_RESULT_BYTES)

    # 9. Malformed input codec rejected cleanly -> HOST_FAILURE, runtime recovers!
    r_badin = host.run_sandbox(make_sbx_req(echo_prog, typed=True, input_bytes=b"\x01\x00\x00\x00\x00\x00\x00\x00\x08\x00\x00\x00\x00\x00\x00\x00\x02\x00\x00\x00\x00\x00\x00\x00"))
    assert r_badin["class"] == SBOX_CLASS_HOST_FAILURE

    # Runtime stays completely healthy across interleaved TASK + SANDBOX calls!
    st, lres = host.eval_lisp("(+ 19 23)")
    assert st == ST_OK and untag_fixnum(lres) == 42
    r_ok2 = host.run_sandbox(make_sbx_req(inc_prog, typed=True, input_bytes=val_i64(41)))
    assert r_ok2["class"] == SBOX_CLASS_OK and r_ok2["payload"] == val_i64(42)
