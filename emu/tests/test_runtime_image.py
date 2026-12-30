# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""Tests for Rev 0.2 link/boot CTL registers, host-link routing, coexistence,
and the bootable LM-1 Lisp runtime image (Part 8f).

Batches:
  - runtime_ctl:   Rev 0.2 CTL registers 0x10..0x15, 0x18..0x1B, privilege
                   enforcement, save/restore, tile SRAM alias, host-link routing
  - runtime_image: Booting build_runtime_image() over a behavioral MegaPad host
                   implementing CHIPCTRL, control/work queues, grants, lent
                   memory, PING, EVAL_LISP (all Uroko Slice 4 closures + edge
                   cases + error recovery), EXEC_CODE (normal + User-mode fault
                   recovery), and runtime=1 + boot_len > 0 coexistence.
"""

from __future__ import annotations

from lm1 import chiplet
from lm1.asm import Assembler
from lm1.decode import (
    CTL_BOOT_ADDR, CTL_BOOT_ARG, CTL_BOOT_LEN, CTL_ICACHE_FLUSH, CTL_LEND_BASE,
    CTL_LEND_COMMIT, CTL_LEND_LIMIT, CTL_LINK_STATUS, CTL_MANAGED_GRANT,
    CTL_PRIV_MODE, CTL_SHARED_BASE, CTL_SHARED_LIMIT, CTL_TRAP_TABLE,
    Op, encode_i, encode_x,
)
from lm1.runtime_image import (
    CLASS_MANAGED, CLASS_SANDBOX, CLASS_TASK, ERR_ARITY, ERR_EVAL, ERR_PARSE, ERR_TRAP,
    MAGIC_CHIPCTRL, MEMORY_MAP, OP_CANCEL, OP_OFFER, PING_MAGIC,
    ST_FAILED, ST_OK, ST_UNSUPPORTED,
    TASK_OP_EVAL_LISP, TASK_OP_EXEC_CODE, TASK_OP_PING,
    build_runtime_image,
)
from lm1.testing.harness import test
from lm1.traps import LM1Trap, TRAP_CAPABILITY_VIOLATION, TRAP_DIVIDE_BY_ZERO, TRAP_PRIVILEGE, TRAP_UNIMPLEMENTED
from lm1.word import (
    HDR_CONS, NIL, T, WORD_MASK, is_fixnum, make_header, make_ref,
    tag_fixnum, untag_fixnum,
)

READ, WRITE = 1, 2
OK, REFUSED, MEM_ERROR = chiplet.LINK_OK, chiplet.LINK_REFUSED, chiplet.LINK_MEM_ERROR
REPLY_BIT = 1 << 16

# Host physical memory layout in MegaPad external memory (>= 0x0010_0000,
# outside LM-1's 512 KiB local SRAM so accesses route automatically over the link).
HOST_EXT_BASE   = 0x0010_0000
HOST_IMAGE_ADDR = 0x0010_0000
HOST_CHIPCTRL   = 0x0012_0000
# Control queue pair (cap = 8)
HOST_CTRL_TO_RING   = 0x0012_1000
HOST_CTRL_TO_HEAD   = 0x0012_1800
HOST_CTRL_FROM_RING = 0x0012_2000
HOST_CTRL_FROM_HEAD = 0x0012_2800
# Class 3 Task grant record & work queue pair (cap = 8)
HOST_TASK_GRANT     = 0x0012_3000
HOST_TASK_TO_RING   = 0x0012_4000
HOST_TASK_TO_HEAD   = 0x0012_4800
HOST_TASK_FROM_RING = 0x0012_5000
HOST_TASK_FROM_HEAD = 0x0012_5800
HOST_TASK_WORK_MEM  = 0x0012_6000  # 16 KiB working memory
HOST_TASK_IN_BUF    = 0x0013_0000  # 16 KiB input buffer (Lisp source / code)
HOST_TASK_OUT_BUF   = 0x0013_4000  # 4 KiB output/args buffer
# Class 1 Managed Data grant record, work queue pair, control records, & 64 KiB heap block
HOST_MD_GRANT       = 0x0014_0000
HOST_MD_TO_RING     = 0x0014_1000
HOST_MD_TO_HEAD     = 0x0014_1800
HOST_MD_FROM_RING   = 0x0014_2000
HOST_MD_FROM_HEAD   = 0x0014_2800
HOST_MD_RECORDS     = 0x0014_3000  # MC block, core table, lm1_block, handle_dir, blocks, shapes
HOST_MD_HEAP_BLOCK  = 0x0015_0000  # 64 KiB shared heap block (0x150000..0x160000)
HOST_EXT_LIMIT      = 0x0018_0000


def _asm_words(source: str, base: int = 0) -> list[int]:
    data = Assembler().assemble(source, base=base)
    if len(data) % 8:
        data += b"\x00" * (8 - len(data) % 8)
    return [int.from_bytes(data[i:i + 8], "little") for i in range(0, len(data), 8)]


# ---------------------------------------------------------------------------
# Behavioral MegaPad Host implementing the CHIPCTRL + Queue + Grant contract
# ---------------------------------------------------------------------------

class QueuePairHost:
    """Host side of one chiplet-link queue pair."""

    def __init__(self, host: "TaskHost", to_ring: int, to_head: int,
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
            self.to_ring,
            self.to_head,
            self.from_ring,
            self.from_head,
            caps,
            self.notify,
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


class TaskHost:
    """Behavioral MegaPad host for booting and driving the LM-1 Lisp runtime."""

    def __init__(self, config: str = "mem=512K", *, load_base: int = 0):
        self.memory: dict[int, int] = {}
        self.lent: list[tuple[int, int, int]] = [
            (HOST_EXT_BASE, HOST_EXT_LIMIT, READ | WRITE),
        ]
        self.rung: list[int] = []
        self.ready = False
        self.stopped = False
        self.pending: set[int] = set()
        self.offers: list[tuple[int, int, int, int, int]] = []  # (tag, cls, ver, entries, mem_len)
        self.next_tag = 100
        self.load_base = load_base
        self.module = chiplet.Module(
            config,
            mem=self._mem,
            doorbell=self.rung.append,
            status=self._status,
        )
        self.model = self.module.model

        # Queue pairs
        self.ctrl = QueuePairHost(
            self, HOST_CTRL_TO_RING, HOST_CTRL_TO_HEAD,
            HOST_CTRL_FROM_RING, HOST_CTRL_FROM_HEAD, cap=8, notify=0,
        )
        self.task = QueuePairHost(
            self, HOST_TASK_TO_RING, HOST_TASK_TO_HEAD,
            HOST_TASK_FROM_RING, HOST_TASK_FROM_HEAD, cap=8, notify=0,
        )
        self.md_grant = QueuePairHost(
            self, HOST_MD_TO_RING, HOST_MD_TO_HEAD,
            HOST_MD_FROM_RING, HOST_MD_FROM_HEAD, cap=8, notify=0,
        )

        # Write CHIPCTRL
        self.put_words(HOST_CHIPCTRL, MAGIC_CHIPCTRL, 1)
        self.ctrl.write_pair_record(HOST_CHIPCTRL + 0x10)

        # Write Class 3 Task GRANT record
        self.task.write_pair_record(HOST_TASK_GRANT)
        self.put_words(HOST_TASK_GRANT + 0x30, HOST_TASK_WORK_MEM, 16384)

        # Write Class 1 Managed Data GRANT record
        self.md_grant.write_pair_record(HOST_MD_GRANT)
        self.put_words(HOST_MD_GRANT + 0x30, HOST_MD_HEAP_BLOCK, 0x10000)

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

    def ring(self, src: int) -> None:
        self.pending.add(src)

    def step_once(self, budget: int = 2048) -> bool:
        for src in sorted(self.pending):
            if not self.module.doorbell(src):
                break
            self.pending.discard(src)
        more = self.module.step(budget)
        if self.module.host_error is not None:
            raise self.module.host_error
        return more

    def _service_control_offers(self) -> None:
        for e in self.ctrl.pop_from_chiplet():
            header, tag, _, _, _, out_len, arg0, arg1 = e
            op = header & 0xFFFF
            if (header & REPLY_BIT) == 0 and op == OP_OFFER:
                cls = arg0 & 0xFFFF_FFFF
                ver = (arg0 >> 32) & 0xFFFF_FFFF
                self.offers.append((tag, cls, ver, arg1 & 0xFFFF_FFFF, out_len))
                if cls == CLASS_MANAGED and ver == 1:
                    self.ctrl.push_to_chiplet(
                        OP_OFFER | REPLY_BIT | (ST_OK << 32),
                        tag, in_addr=HOST_MD_GRANT, in_len=64,
                    )
                elif cls == CLASS_TASK and ver == 1:
                    self.ctrl.push_to_chiplet(
                        OP_OFFER | REPLY_BIT | (ST_OK << 32),
                        tag, in_addr=HOST_TASK_GRANT, in_len=64,
                    )
                else:
                    self.ctrl.push_to_chiplet(
                        OP_OFFER | REPLY_BIT | (4 << 32), tag,
                    )

    def settle(self, limit: int = 5000, budget: int = 2048) -> None:
        for _ in range(limit):
            more = self.step_once(budget)
            self._service_control_offers()
            if not more and not self.pending:
                # Re-check if servicing an offer queued a doorbell
                if not self.pending:
                    return
        raise AssertionError("TaskHost never settled (possible infinite spin)")

    def boot_runtime(self) -> bytes:
        img = build_runtime_image(load_base=self.load_base)
        self.put_bytes(HOST_IMAGE_ADDR, img)
        self.module.release(HOST_IMAGE_ADDR, len(img), HOST_CHIPCTRL)
        self.settle()
        assert self.model.link(chiplet.LINK_BOOT) == chiplet.BOOT_RUNNING
        assert self.model.link(chiplet.LINK_FAULTS) == 0, self.model.first_fault()
        return img

    def send_task(self, op: int, *, in_bytes: bytes = b"", out_words: tuple[int, ...] = (),
                  arg0: int = 0, arg1: int = 0) -> tuple[int, int, int, int]:
        """Send one task request and return (status, tag_out, rep_arg0, rep_arg1)."""
        tag = self.next_tag
        self.next_tag += 1
        in_addr = HOST_TASK_IN_BUF if in_bytes else 0
        if in_bytes:
            self.put_bytes(HOST_TASK_IN_BUF, in_bytes)
        out_addr = HOST_TASK_OUT_BUF if out_words else 0
        if out_words:
            self.put_words(HOST_TASK_OUT_BUF, *out_words)
        self.task.push_to_chiplet(
            op, tag,
            in_addr=in_addr, in_len=len(in_bytes),
            out_addr=out_addr, out_len=len(out_words) * 8,
            arg0=arg0, arg1=arg1,
        )
        self.settle(limit=20000, budget=4096)
        assert self.model.link(chiplet.LINK_FAULTS) == 0, self.model.first_fault()
        replies = self.task.pop_from_chiplet()
        assert len(replies) == 1, f"Expected 1 reply, got {replies}"
        rep = replies[0]
        assert (rep[0] & REPLY_BIT) != 0
        assert (rep[0] & 0xFFFF) == op
        assert rep[1] == tag
        status = (rep[0] >> 32) & 0xFFFF_FFFF
        return status, rep[1], rep[6], rep[7]

    def eval_lisp(self, source: str, *args: int) -> tuple[int, int]:
        """Evaluate Lisp source with 0..8 tagged args; return (status, rep_arg0)."""
        raw = source.encode("ascii")
        if len(args) == 0:
            st, _, a0, _ = self.send_task(TASK_OP_EVAL_LISP, in_bytes=raw, arg0=0, arg1=0)
        elif len(args) == 1:
            st, _, a0, _ = self.send_task(TASK_OP_EVAL_LISP, in_bytes=raw, arg0=args[0], arg1=1)
        else:
            st, _, a0, _ = self.send_task(
                TASK_OP_EVAL_LISP, in_bytes=raw, out_words=args, arg0=0, arg1=len(args),
            )
        return st, a0

    def exec_code(self, asm_source: str, arg0: int = 0, arg1: int = 0) -> tuple[int, int, int]:
        """Assemble code snippet and run via TASK_OP_EXEC_CODE; return (status, arg0, arg1)."""
        code = Assembler().assemble(asm_source, base=0)
        st, _, a0, a1 = self.send_task(TASK_OP_EXEC_CODE, in_bytes=code, arg0=arg0, arg1=arg1)
        return st, a0, a1


# ============================================================================
# Batch runtime_ctl: Rev 0.2 CTL registers, privilege, save/restore, routing
# ============================================================================

@test("ctl.rev02_link_and_boot_registers", batch="runtime_ctl")
def test_ctl_rev02_link_and_boot_registers():
    """Supervisor can read/write CTL 0x10..0x15 and 0x18..0x1B; lend commit
    updates the lend table; save/restore preserves all state."""
    prog = _asm_words("""
        ; Shared heap slot 3
        LI r2, 3
        LI32 r3, 0x00150000
        LI32 r4, 0x00160000
        CTL.WR r3, r2, CTL_SHARED_BASE
        CTL.WR r4, r2, CTL_SHARED_LIMIT
        CTL.RD r5, r2, CTL_SHARED_BASE
        CTL.RD r6, r2, CTL_SHARED_LIMIT

        ; Stage & commit lend range slot 1
        LI r2, 1
        LI32 r3, 0x20000
        LI32 r4, 0x24000
        CTL.WR r3, r2, CTL_LEND_BASE
        CTL.WR r4, r2, CTL_LEND_LIMIT
        LI r7, 1
        CTL.WR r7, r2, CTL_LEND_COMMIT
        CTL.RD r8, CTL_LEND_COMMIT

        ; Boot sideband & link status
        CTL.RD r9, CTL_BOOT_ADDR
        CTL.RD r10, CTL_BOOT_LEN
        CTL.RD r11, CTL_BOOT_ARG
        CTL.RD r12, CTL_LINK_STATUS
        HALT
    """)
    host = TaskHost("mem=512K,lend_ranges=3")
    host.put_words(HOST_IMAGE_ADDR, *prog)
    host.module.release(HOST_IMAGE_ADDR, len(prog) * 8, HOST_CHIPCTRL)
    host.settle()
    m = host.model
    assert m.reg(0, 0, 5) == 0x0015_0000
    assert m.reg(0, 0, 6) == 0x0016_0000
    assert m.reg(0, 0, 8) == ((1 << 8) | 3)
    assert m.lend_range(1) == (0x20000, 0x24000, True)
    assert m.reg(0, 0, 9) == HOST_IMAGE_ADDR
    assert m.reg(0, 0, 10) == len(prog) * 8
    assert m.reg(0, 0, 11) == HOST_CHIPCTRL
    # Bit 0 = ready (1), bit 4 = runtime (0)
    assert (m.reg(0, 0, 12) & 0x1F) == 0x01

    # Save / restore round-trip preserves shared_ranges, lend_staged, and ranges.
    blob = host.module.save()
    host2 = TaskHost("mem=512K,lend_ranges=3")
    assert host2.module.restore(blob)
    assert host2.module.save() == blob
    assert host2.model.lend_range(1) == (0x20000, 0x24000, True)


@test("ctl.rev02_user_privilege_and_reserved", batch="runtime_ctl")
def test_ctl_rev02_user_privilege_and_reserved():
    """CTL_ICACHE_FLUSH (0x0E) and Rev 0.2 CTL registers 0x10..0x15, 0x18..0x1B
    trap TRAP_PRIVILEGE in User mode for both CTL.RD and CTL.WR; Supervisor
    CTL_ICACHE_FLUSH reads 0 and writes cleanly; holes 0x0F, 0x16, 0x17, 0x1C
    trap TRAP_UNIMPLEMENTED."""
    emu = chiplet.Emulator(mem_size=64 * 1024)
    emu.mem.load_instructions(0, [
        encode_i(Op.LI, 2, 0, 0x55),
        encode_i(Op.CTL_RD, 2, 0, CTL_ICACHE_FLUSH),
        encode_i(Op.CTL_WR, 2, 0, CTL_ICACHE_FLUSH),
        encode_x(Op.HALT_NOP, 0),
    ])
    emu.thread.pc = 0
    emu.run(max_instructions=20)
    assert emu.thread.halted and emu.thread.regs[2] == 0

    priv_ids = (
        CTL_ICACHE_FLUSH,
        CTL_SHARED_BASE, CTL_SHARED_LIMIT,
        CTL_LEND_BASE, CTL_LEND_LIMIT, CTL_LEND_COMMIT, CTL_MANAGED_GRANT,
        CTL_BOOT_ADDR, CTL_BOOT_LEN, CTL_BOOT_ARG, CTL_LINK_STATUS,
    )
    for op in (Op.CTL_RD, Op.CTL_WR):
        for cid in priv_ids:
            emu = chiplet.Emulator(mem_size=64 * 1024)
            emu.mem.load_instructions(0, [
                encode_i(Op.LI, 1, 0, 1),
                encode_i(Op.CTL_WR, 1, 0, CTL_PRIV_MODE),
                encode_i(op, 2, 0, cid),
                encode_x(Op.HALT_NOP, 0),
            ])
            emu.thread.pc = 0
            try:
                emu.run(max_instructions=20)
            except LM1Trap as exc:
                assert exc.code == TRAP_PRIVILEGE, (op, hex(cid), hex(exc.code))
            else:
                raise AssertionError(f"User mode allowed {op} on ctl {cid:#x}")

    for bad_id in (0x0F, 0x16, 0x17, 0x1C, 0xFF):
        for op in (Op.CTL_RD, Op.CTL_WR):
            emu = chiplet.Emulator(mem_size=64 * 1024)
            emu.mem.load_instructions(0, [encode_i(op, 2, 0, bad_id), encode_x(Op.HALT_NOP, 0)])
            emu.thread.pc = 0
            try:
                emu.run(max_instructions=20)
            except LM1Trap as exc:
                assert exc.code == TRAP_UNIMPLEMENTED, (op, hex(bad_id), hex(exc.code))
            else:
                raise AssertionError(f"Reserved ctl {bad_id:#x} did not trap")


@test("routing.sram_alias_and_host_link_subword", batch="runtime_ctl")
def test_routing_sram_alias_and_host_link_subword():
    """Rev 0.2 tile SRAM alias [0x0001_0000_0000, +mem_size) mirrors local RAM;
    host-link routing bridges 64/32/16/8-bit loads and stores to MegaPad memory,
    including unaligned byte addresses and CTL_SHARED_BASE overlap."""
    prog = _asm_words("""
        ; 1. Write via private tile SRAM alias (0x0001_0000_0000 + 0x4000)
        LI r2, 1
        LI r3, 32
        SHL r2, r2, r3
        LI32 r4, 0x4000
        ADD r2, r2, r4
        LI32 r5, 0x12345678
        STR r2, r5, 0
        LDR r6, r4, 0             ; read back via local 0x4000

        ; 2. Read/write MegaPad external memory (0x0013_0000) across link at 64/32/16/8 bits
        LI32 r7, 0x00130000
        LDR r8, r7, 0             ; 64-bit word read from MegaPad
        LDB r9, r7, 1             ; unaligned byte read (byte 1)
        LDH r10, r7, 2            ; 16-bit halfword read (bytes 2..3)
        LDW r11, r7, 4            ; 32-bit word read (bytes 4..7)

        LI r12, 0xAB
        STB r7, r12, 9            ; sub-word byte store at offset +9
        LI32 r12, 0xCDEF
        STH r7, r12, 10           ; sub-word halfword store at offset +10
        LI32 r12, 0xDEADBEEF
        STW r7, r12, 12           ; sub-word 32-bit store at offset +12

        ; 3. Register CTL_SHARED_BASE[0] over an overlapping low address [0x20000, 0x20100)
        LI r2, 0
        LI32 r3, 0x20000
        LI32 r4, 0x20100
        CTL.WR r3, r2, CTL_SHARED_BASE
        CTL.WR r4, r2, CTL_SHARED_LIMIT
        LDR r13, r3, 0            ; routes across link despite 0x20000 < 512K!
        HALT
    """)
    host = TaskHost("mem=512K")
    host.lent.append((0x20000, 0x20100, READ | WRITE))
    host.put_words(0x20000, 0xCAFE_BABE_1122_3344)
    host.put_words(0x0013_0000, 0x8877_6655_4433_2211, 0x0)
    host.put_words(HOST_IMAGE_ADDR, *prog)
    host.module.release(HOST_IMAGE_ADDR, len(prog) * 8, 0)
    host.settle()
    m = host.model
    assert m.link(chiplet.LINK_FAULTS) == 0, m.first_fault()
    assert m.reg(0, 0, 6) == 0x1234_5678
    assert m.reg(0, 0, 8) == 0x8877_6655_4433_2211
    assert m.reg(0, 0, 9) == 0x22
    assert m.reg(0, 0, 10) == 0x4433
    assert m.reg(0, 0, 11) == 0x8877_6655
    assert host.get_word(0x0013_0008) == 0xDEAD_BEEF_CDEF_AB00
    assert m.reg(0, 0, 13) == 0xCAFE_BABE_1122_3344


# ============================================================================
# Batch runtime_image: Bootable LM-1 Lisp Runtime Image
# ============================================================================

@test("runtime.build_deterministic_and_compact", batch="runtime_image")
def test_runtime_build_deterministic_and_compact():
    """build_runtime_image() is deterministic, 8-byte aligned, fits below
    TRAP_TABLE_BASE, and works at non-zero load_base."""
    img0 = build_runtime_image(0)
    assert img0 == build_runtime_image(0)
    assert len(img0) % 8 == 0
    assert 0 < len(img0) <= MEMORY_MAP["trap_table"][0]
    img400 = build_runtime_image(0x400)
    assert len(img400) == len(img0)
    assert img400 != img0  # relocated absolute label references


@test("runtime.ping_and_unsupported", batch="runtime_image")
def test_runtime_ping_and_unsupported():
    """Booted runtime offers CLASS_TASK, answers TASK_OP_PING with exact echo
    and 0x4C4D3100, and answers unknown ops with ST_UNSUPPORTED."""
    host = TaskHost("mem=512K")
    host.boot_runtime()
    assert [(cls, ver) for _, cls, ver, _, _ in host.offers] == [
        (CLASS_SANDBOX, 1),
        (CLASS_TASK, 1),
    ]

    st, _, a0, a1 = host.send_task(TASK_OP_PING, arg0=0x1234_5678_9ABC_DEF0)
    assert (st, a0, a1) == (ST_OK, 0x1234_5678_9ABC_DEF0, PING_MAGIC)

    st, _, _, _ = host.send_task(0x1FF, arg0=99)
    assert st == ST_UNSUPPORTED

    # Also verify booting at a non-zero load_base=0x400.
    host2 = TaskHost("mem=512K,load_base=0x400", load_base=0x400)
    host2.boot_runtime()
    st, _, a0, a1 = host2.send_task(TASK_OP_PING, arg0=0xCAFE)
    assert (st, a0, a1) == (ST_OK, 0xCAFE, PING_MAGIC)


@test("runtime.eval_lisp_uroko_slice4_closures", batch="runtime_image")
def test_runtime_eval_lisp_uroko_slice4_closures():
    """TASK_OP_EVAL_LISP executes all Uroko Slice 4 closures (square, clamp-pos,
    fact, fib, sum-pair, compose-sq, quot-sq, compose-quad) on-chip."""
    host = TaskHost("mem=512K")
    host.boot_runtime()

    # square
    st, res = host.eval_lisp("(defun square (x) (* x x))", tag_fixnum(9))
    assert st == ST_OK and untag_fixnum(res) == 81
    st, res = host.eval_lisp("(defun square (x) (* x x))", tag_fixnum(-12))
    assert st == ST_OK and untag_fixnum(res) == 144

    # clamp-pos with negative, zero, and positive inputs
    clamp_src = "(defun clamp-pos (x) (if (< x 0) 0 x))"
    for x, want in ((-5, 0), (-100000, 0), (0, 0), (42, 42)):
        st, res = host.eval_lisp(clamp_src, tag_fixnum(x))
        assert st == ST_OK and untag_fixnum(res) == want, (x, st, untag_fixnum(res))

    # fact(7) = 5040
    fact_src = "(defun fact (n) (if (<= n 1) 1 (* n (fact (- n 1)))))"
    st, res = host.eval_lisp(fact_src, tag_fixnum(7))
    assert st == ST_OK and untag_fixnum(res) == 5040

    # fib(10) = 55
    fib_src = "(defun fib (n) (if (< n 2) n (+ (fib (- n 1)) (fib (- n 2)))))"
    st, res = host.eval_lisp(fib_src, tag_fixnum(10))
    assert st == ST_OK and untag_fixnum(res) == 55

    # sum-pair with 2 args via OUT_ADDR
    sum_pair_src = "(defun sum-pair (p0 p1) (+ p0 p1))"
    st, res = host.eval_lisp(sum_pair_src, tag_fixnum(19), tag_fixnum(23))
    assert st == ST_OK and untag_fixnum(res) == 42
    st, res = host.eval_lisp(sum_pair_src, tag_fixnum(-7), tag_fixnum(50))
    assert st == ST_OK and untag_fixnum(res) == 43

    # sum-pair reading a MegaPad external-memory cons cell across the host link!
    cons_addr = HOST_MD_HEAP_BLOCK + 0x100
    host.put_words(cons_addr, make_header(HDR_CONS, 2, 0), tag_fixnum(-7), tag_fixnum(50))
    cons_ref = make_ref(cons_addr, cons=True)
    st, res = host.eval_lisp("(defun sum-pair (p) (+ (car p) (cdr p)))", cons_ref)
    assert st == ST_OK and untag_fixnum(res) == 43

    # compose-sq: square(square(3)) = 81
    compose_sq_src = """
        (defun square (x) (* x x))
        (defun compose-sq (x) (square (square x)))
    """
    st, res = host.eval_lisp(compose_sq_src, tag_fixnum(3))
    assert st == ST_OK and untag_fixnum(res) == 81

    # quot-sq: (a / b)^2
    quot_sq_src = """
        (defun square (x) (* x x))
        (defun quot-sq (a b) (let* ((q (/ a b))) (square q)))
    """
    st, res = host.eval_lisp(quot_sq_src, tag_fixnum(17), tag_fixnum(5))
    assert st == ST_OK and untag_fixnum(res) == 9
    st, res = host.eval_lisp(quot_sq_src, tag_fixnum(-17), tag_fixnum(5))
    assert st == ST_OK and untag_fixnum(res) == 9

    # compose-quad: multi-defun nested composition with let* (p0, p1, v0, v1)
    compose_quad_src = """
        ; Uroko-style multi-function composition
        (defun square (x) (* x x))
        (defun add-pair (p0 p1) (+ p0 p1))
        (defun compose-quad (p0 p1)
          (let* ((v0 (square p0))
                 (v1 (square p1)))
            (add-pair v0 v1)))
    """
    st, res = host.eval_lisp(compose_quad_src, tag_fixnum(3), tag_fixnum(-4))
    assert st == ST_OK and untag_fixnum(res) == 25


@test("runtime.eval_lisp_forms_negatives_and_error_recovery", batch="runtime_image")
def test_runtime_eval_lisp_forms_negatives_and_error_recovery():
    """TASK_OP_EVAL_LISP supports negative literals, let/let*, cond, and/or,
    while, quote, lambda/funcall, list ops, nursery reset across repeated calls,
    and clean recovery from syntax/eval/arity/trap errors."""
    host = TaskHost("mem=512K")
    host.boot_runtime()

    cases = [
        ("(+ -7 -5)", -12),
        ("(- -100000 5)", -100005),
        ("(- 42)", -42),
        ("(+ -1099511627776 1099511627818)", 42),
        ("(let* ((a 10) (b (+ a -3)) (c (* b 2))) c)", 14),
        # Parallel let: inner b sees outer a=10, not shadowed a=99
        ("(let ((a 10)) (let ((a 99) (b a)) (+ a b)))", 109),
        ("(let ((i 1) (s 0)) (while (<= i 10) (set! s (+ s i)) (set! i (+ i 1))) s)", 55),
        ("(cond ((< 5 3) 1) ((= 5 5) 2) (t 3))", 2),
        ("(and 1 2 3)", 3),
        ("(or 0 99)", 0),  # 0 is truthy in Lisp (only nil is falsy)
        ("(or nil 77)", 77),
        ("(car '(10 20 30))", 10),
        ("(car (cdr '(10 20 30)))", 20),
        ("(let ((p (cons 1 2))) (set-car! p 10) (set-cdr! p 32) (+ (car p) (cdr p)))", 42),
        ("(let ((make-adder (lambda (n) (lambda (x) (+ n x))))) (let ((add5 (funcall make-adder 5))) (funcall add5 37)))", 42),
        ("(mod 17 5)", 2),
    ]
    for expr, want in cases:
        st, res = host.eval_lisp(expr)
        assert st == ST_OK and is_fixnum(res) and untag_fixnum(res) == want, (expr, st, hex(res))

    # Predicates returning T / NIL
    for expr, want in (
        ("(null nil)", T),
        ("(null 0)", NIL),
        ("(not nil)", T),
        ("(fixnump -5)", T),
        ("(fixnump '(1))", NIL),
        ("(consp '(1 2))", T),
        ("(consp nil)", NIL),
        ("(eq 'foo 'foo)", T),
        ("(eq 'foo 'bar)", NIL),
    ):
        st, res = host.eval_lisp(expr)
        assert st == ST_OK and res == want, (expr, st, hex(res))

    # Error recovery: parse, unbound, arity, divide-by-zero, hardware overflow trap
    for bad_src, args, want_err in (
        ("(+ 1 2", (), ERR_PARSE),
        (")", (), ERR_PARSE),
        ("'", (), ERR_PARSE),
        ("unbound-symbol", (), ERR_EVAL),
        ("(defun f (x) x)", (tag_fixnum(1), tag_fixnum(2)), ERR_ARITY),
        ("(car 42)", (), ERR_ARITY),
        ("(/ 10 0)", (), ERR_TRAP),
        ("(* 4611686018427387900 2)", (), ERR_TRAP),
    ):
        st, err = host.eval_lisp(bad_src, *args)
        assert st == ST_FAILED and err == want_err, (bad_src, st, err, want_err)

    # Runtime stays healthy after all errors AND resets nursery across 25 requests.
    for k in range(25):
        st, res = host.eval_lisp(
            f"(let ((i 0) (xs nil)) (while (< i 40) (set! xs (cons i xs)) (set! i (+ i 1))) (+ (car xs) {k}))"
        )
        assert st == ST_OK and untag_fixnum(res) == 39 + k, (k, st, res)


@test("runtime.exec_code_sandbox_and_fault_recovery", batch="runtime_image")
def test_runtime_exec_code_sandbox_and_fault_recovery():
    """TASK_OP_EXEC_CODE executes code inside a Family 8 RX capability in
    User/Capability mode, returns r1 on normal RET, and recovers cleanly from
    privilege, capability, divide-by-zero, and forged-trap faults."""
    host = TaskHost("mem=512K")
    host.boot_runtime()

    # 1. Normal execution: r1 + r2
    st, a0, a1 = host.exec_code(
        "ADD.FIX r1, r1, r2\nRET\n",
        arg0=tag_fixnum(17), arg1=tag_fixnum(25),
    )
    assert (st, untag_fixnum(a0), a1) == (ST_OK, 42, 0)

    # 2. Verify code actually runs in User/Capability mode (CTL_PRIV_MODE == 1)
    st, a0, _ = host.exec_code("""
        CTL.RD r1, CTL_PRIV_MODE
        FIX.TAG r1, r1
        RET
    """)
    assert st == ST_OK and untag_fixnum(a0) == 1

    # 3. Privilege violation: reading supervisor CTL_TRAP_TABLE traps 0x62
    st, cause, pc = host.exec_code("CTL.RD r1, CTL_TRAP_TABLE\nRET\n")
    assert st == ST_FAILED and cause == TRAP_PRIVILEGE
    assert pc == MEMORY_MAP["sandbox_code_obj"][0] + 8

    # 4. Capability violation: raw memory read in User mode traps 0x60
    st, cause, _ = host.exec_code("LI32 r3, 0x10800\nLDR r1, r3, 0\nRET\n")
    assert st == ST_FAILED and cause == TRAP_CAPABILITY_VIOLATION

    # 5. Divide by zero traps 0x03
    st, cause, _ = host.exec_code(
        "LI r2, 0\nDIV.FIX r1, r1, r2\nRET\n",
        arg0=tag_fixnum(10),
    )
    assert st == ST_FAILED and cause == TRAP_DIVIDE_BY_ZERO

    # 6. Forged TRAP 0x7F from User code is rejected as a fault (not clean return)
    st, cause, _ = host.exec_code("LI r1, 84\nTRAP 0x7F\nRET\n")
    assert st == ST_FAILED and cause == 0x7F

    # 7. Invalid code lengths (0 or non-multiple of 4) return FAILED cleanly
    st, _, err, _ = host.send_task(TASK_OP_EXEC_CODE, in_bytes=b"")
    assert st == ST_FAILED and err == ERR_ARITY
    st, _, err, _ = host.send_task(TASK_OP_EXEC_CODE, in_bytes=b"\x00\x01\x02")
    assert st == ST_FAILED and err == ERR_ARITY

    # 8. Both EXEC_CODE and EVAL_LISP continue working after all faults!
    st, a0, _ = host.exec_code(
        "MUL.FIX r1, r1, r2\nRET\n",
        arg0=tag_fixnum(-6), arg1=tag_fixnum(7),
    )
    assert st == ST_OK and untag_fixnum(a0) == -42
    st, res = host.eval_lisp("(+ 100 -58)")
    assert st == ST_OK and untag_fixnum(res) == 42


@test("runtime.coexistence_managed_data_and_task", batch="runtime_image")
def test_runtime_coexistence_managed_data_and_task():
    """With runtime=1 and boot_len > 0, the booted Lisp runtime offers BOTH
    Class 1 (MANAGED) and Class 3 (TASK), hands the Class-1 grant record to
    managed.cpp via CTL_MANAGED_GRANT, and both serve requests concurrently
    without stealing doorbells or spinning."""
    host = TaskHost("mem=512K,runtime=1")
    host.boot_runtime()

    # Offers received in order: Class 1 (MANAGED), Class 2 (SANDBOX), Class 3 (TASK)
    offered = [(cls, ver) for _, cls, ver, _, _ in host.offers]
    assert offered == [(CLASS_MANAGED, 1), (CLASS_SANDBOX, 1), (CLASS_TASK, 1)], host.offers

    # managed.cpp stand-in received the grant record and reached MdPhase::Granted (2)
    assert host.model.md(chiplet.MD_PHASE) == 2
    assert host.model.md(chiplet.MD_BLOCKS) == 1
    assert host.model.md(chiplet.MD_HEAP_BYTES) == 0x10000

    # Set up minimal valid Managed Data records and send OP_ATTACH (0x100) on Class-1 grant pair
    mc = HOST_MD_RECORDS
    core_table = mc + 0x100
    lm1_block = mc + 0x200
    handle_dir = mc + 0x400
    blocks = mc + 0x500
    shapes = mc + 0x600
    magic_managed = int.from_bytes(b"MANAGED\x00", "little")
    host.put_words(
        mc,
        magic_managed, 1, 1, core_table, lm1_block, handle_dir,
        0, 0, blocks, shapes,
    )
    host.put_words(core_table, 0)                         # core 0 WINDOW = CLOSED
    host.put_words(handle_dir, 64, 0)                     # 64 slots, 0 segments
    host.put_words(blocks, 1, 4, HOST_MD_HEAP_BLOCK, 0x10000)
    host.put_words(shapes, 0, 0)

    host.md_grant.push_to_chiplet(0x100, tag=777, in_addr=mc, in_len=0x80, arg0=0)
    host.settle()
    md_replies = host.md_grant.pop_from_chiplet()
    assert len(md_replies) == 1
    assert (md_replies[0][0] >> 32) == ST_OK and md_replies[0][1] == 777
    assert host.model.md(chiplet.MD_PHASE) == 3           # MdPhase::Serving!

    # Concurrently, the booted Lisp runtime answers PING & EVAL_LISP (reading a
    # cons cell located inside the Class-1 shared heap block!).
    st, _, a0, a1 = host.send_task(TASK_OP_PING, arg0=0x55AA)
    assert (st, a0, a1) == (ST_OK, 0x55AA, PING_MAGIC)

    shared_cons = HOST_MD_HEAP_BLOCK + 0x200
    host.put_words(shared_cons, make_header(HDR_CONS, 2, 0), tag_fixnum(19), tag_fixnum(23))
    st, res = host.eval_lisp(
        "(defun sum-shared (p) (+ (car p) (cdr p)))",
        make_ref(shared_cons, cons=True),
    )
    assert st == ST_OK and untag_fixnum(res) == 42

    # Idle module rests cleanly (work_waits == False, no infinite spin).
    assert not host.step_once()
