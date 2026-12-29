# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""Bootable LM-1 Lisp & Sandbox runtime image builder.

Assembles ``lm1/runtime/boot.s`` together with the compiled on-chip Lisp
reader/evaluator from ``lm1/runtime/eval.lisp`` and the Part 9c neutral
sandbox engine from ``lm1/runtime/sandbox.lisp`` into a self-contained
little-endian binary image ready for MegaPad ``CHIP-BOOT``.

Public API:
    build_runtime_image(load_base: int = 0) -> bytes

CLI usage:
    python3 -m lm1.runtime_image -o /path/to/runtime.bin [--load-base 0]
"""

from __future__ import annotations

import argparse
from functools import lru_cache
from pathlib import Path

from .asm import Assembler
from .compiler import Compiler, parse

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNTIME_DIR = REPO_ROOT / "runtime"
BOOT_ASM_PATH = RUNTIME_DIR / "boot.s"
EVAL_LISP_PATH = RUNTIME_DIR / "eval.lisp"
SANDBOX_LISP_PATH = RUNTIME_DIR / "sandbox.lisp"

# Runtime memory map constants (all strictly within 512 KiB = 0x80000).
MEMORY_MAP: dict[str, tuple[int, int]] = {
    "trap_table":        (0x18000, 0x18800),
    "runtime_state":     (0x18800, 0x19000),
    "sup_raw_stack":     (0x19000, 0x1A000),
    "sup_tagged_stack":  (0x1A000, 0x1F000),
    "source_buffer":     (0x1F000, 0x23000),
    "symbol_pool":       (0x23000, 0x27000),
    "symbol_index":      (0x27000, 0x28000),
    "sandbox_code_obj":  (0x28000, 0x2C000),
    "user_raw_stack":    (0x2C000, 0x2E000),
    "user_tagged_stack": (0x2E000, 0x34000),
    "host_args_cancel":  (0x34000, 0x34400),
    "tile_result_buf":   (0x35000, 0x37800),
    "task_nursery":      (0x38000, 0x54000),
    "user_nursery":      (0x54000, 0x5C000),
    "sbox_vm_arenas":    (0x5C000, 0x70000),
    "sbox_guest_mem":    (0x70000, 0x80000),
}

# Borrowed Tile Work lent SRAM result region (40 * 256 B score images).
TILE_RES_BASE = 0x35000
TILE_RES_LEN = 0x2800

# Wire protocol constants shared with MegaPad.
MAGIC_CHIPCTRL = int.from_bytes(b"CHIPCTRL", "little")
MAGIC_SBXREQ01 = int.from_bytes(b"SBXREQ01", "big")  # 0x5342585245513031
MAGIC_SBXRES01 = int.from_bytes(b"SBXRES01", "big")  # 0x5342585245533031
OP_CANCEL = 1
OP_OFFER = 2
OP_LEND = 3
OP_ASK = 4
CLASS_MANAGED = 1
CLASS_SANDBOX = 2
CLASS_TASK = 3
CLASS_TILE = 4
TASK_OP_EVAL_LISP = 0x100
TASK_OP_EXEC_CODE = 0x101
TASK_OP_PING = 0x102
SBOX_OP_RUN = 0x100
TILE_OP_RUN = 0x100
PING_MAGIC = 0x4C4D3100
ST_OK = 0
ST_UNSUPPORTED = 1
ST_CANCELLED = 2
ST_FAILED = 3
ST_REFUSED = 4
ERR_PARSE = 1
ERR_EVAL = 2
ERR_ARITY = 3
ERR_TRAP = 4
ERR_OOM = 5

# Part 9c Sandbox result classes, trap codes, and exhaustion codes (matching vm.f).
SBOX_CLASS_OK = 0
SBOX_CLASS_GUEST_TRAP = 4
SBOX_CLASS_RESOURCE_EXHAUSTED = 5
SBOX_CLASS_CANCELLED = 8
SBOX_CLASS_HOST_FAILURE = 9

SBOX_TRAP_BAD_OPCODE = 1
SBOX_TRAP_BAD_INSTRUCTION_POINTER = 2
SBOX_TRAP_BAD_BRANCH_TARGET = 3
SBOX_TRAP_BAD_CALL_TARGET = 4
SBOX_TRAP_DATA_STACK_UNDERFLOW = 5
SBOX_TRAP_CALL_STACK_UNDERFLOW = 6
SBOX_TRAP_BAD_EXIT_SHAPE = 7
SBOX_TRAP_DIVIDE_BY_ZERO = 8
SBOX_TRAP_DIVIDE_OVERFLOW = 9
SBOX_TRAP_SHIFT_RANGE = 10
SBOX_TRAP_MEMORY_OUT_OF_BOUNDS = 11
SBOX_TRAP_MEMORY_MISALIGNED = 12
SBOX_TRAP_MEMORY_READ_ONLY = 13
SBOX_TRAP_INVALID_VALUE_HANDLE = 14
SBOX_TRAP_VALUE_TYPE_MISMATCH = 15
SBOX_TRAP_VALUE_INDEX_RANGE = 16
SBOX_TRAP_INVALID_UTF8 = 17
SBOX_TRAP_DUPLICATE_MAP_KEY = 18
SBOX_TRAP_INVALID_RESULT_GRAPH = 19
SBOX_TRAP_EXPLICIT_ABORT = 20
SBOX_TRAP_LOCAL_INDEX_RANGE = 21
SBOX_TRAP_INVALID_LENGTH = 22
SBOX_TRAP_LOOP_STACK_UNDERFLOW = 23
SBOX_TRAP_LOOP_ZERO_STEP = 24
SBOX_TRAP_LOOP_ARITHMETIC_OVERFLOW = 25
SBOX_TRAP_LOOP_STATE_INVALID = 26
SBOX_TRAP_MAP_KEY_ORDER = 27

SBOX_EXHAUST_INSTRUCTION_UNITS = 1
SBOX_EXHAUST_VALUE_OPS = 2
SBOX_EXHAUST_COPY_BYTES = 3
SBOX_EXHAUST_DATA_STACK = 4
SBOX_EXHAUST_CALL_FRAMES = 5
SBOX_EXHAUST_LOOP_FRAMES = 6
SBOX_EXHAUST_OUTPUT_ARENA_NODES = 7
SBOX_EXHAUST_OUTPUT_ARENA_BYTES = 8
SBOX_EXHAUST_OUTPUT_RESULT_NODES = 9
SBOX_EXHAUST_OUTPUT_RESULT_BYTES = 10


def build_runtime_source() -> str:
    """Return the combined LM-1 assembly source (boot.s + eval.lisp + sandbox.lisp)."""
    boot_src = BOOT_ASM_PATH.read_text(encoding="utf-8")
    eval_src = EVAL_LISP_PATH.read_text(encoding="utf-8")
    sandbox_src = SANDBOX_LISP_PATH.read_text(encoding="utf-8")
    cc = Compiler()
    cc.compile_toplevel(parse(eval_src))
    cc.compile_toplevel(parse(sandbox_src))
    lisp_asm = cc.get_output()
    return f"{boot_src}\n\n; ===== Compiled Lisp Evaluator & Sandbox Engine =====\n{lisp_asm}"


@lru_cache(maxsize=16)
def build_runtime_image(load_base: int = 0) -> bytes:
    """Build and return the deterministic bootable LM-1 runtime binary.

    The returned byte sequence is padded to an 8-byte boundary (whole 64-bit
    words) and assembled for execution starting at ``load_base``.
    """
    if load_base < 0 or (load_base & 7) != 0:
        raise ValueError(f"load_base must be a non-negative multiple of 8, got {load_base:#x}")
    source = build_runtime_source()
    asm = Assembler()
    raw = asm.assemble(source, base=load_base)
    # Pad to whole 64-bit words for MegaPad CHIP-BOOT burst fetches.
    rem = len(raw) & 7
    if rem:
        raw = raw + b"\x00" * (8 - rem)
    trap_base = MEMORY_MAP["trap_table"][0]
    if load_base + len(raw) > trap_base:
        raise RuntimeError(
            f"Runtime image [{load_base:#x}, {load_base + len(raw):#x}) overlaps "
            f"trap table at {trap_base:#x}"
        )
    return raw


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python3 -m lm1.runtime_image",
        description="Build the bootable LM-1 Lisp & Sandbox runtime binary image.",
    )
    parser.add_argument(
        "-o", "--output", type=Path, required=True,
        help="Output path for the little-endian runtime binary.",
    )
    parser.add_argument(
        "--load-base", type=lambda s: int(s, 0), default=0,
        help="Base load address in LM-1 memory (default: 0).",
    )
    args = parser.parse_args(argv)
    data = build_runtime_image(load_base=args.load_base)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(data)
    print(f"Wrote {len(data)} bytes ({len(data) // 8} words) to {args.output} "
          f"(load_base={args.load_base:#x})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
