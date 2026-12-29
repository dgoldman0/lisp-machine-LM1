# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""Bootable LM-1 Lisp runtime image builder.

Assembles ``lm1/runtime/boot.s`` together with the compiled on-chip Lisp
reader and evaluator from ``lm1/runtime/eval.lisp`` into a self-contained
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

# Runtime memory map constants (all within 512 KiB = 0x80000).
MEMORY_MAP: dict[str, tuple[int, int]] = {
    "trap_table":       (0x10000, 0x10800),
    "runtime_state":    (0x10800, 0x11000),
    "sup_raw_stack":    (0x11000, 0x12000),
    "sup_tagged_stack": (0x12000, 0x17000),
    "source_buffer":    (0x17000, 0x1B000),
    "symbol_pool":      (0x1B000, 0x1F000),
    "symbol_index":     (0x1F000, 0x20000),
    "sandbox_code_obj": (0x20000, 0x24000),
    "user_raw_stack":   (0x24000, 0x26000),
    "user_tagged_stack": (0x26000, 0x2C000),
    "host_args_cancel": (0x2C000, 0x2C200),
    "task_nursery":     (0x30000, 0x70000),
    "user_nursery":     (0x70000, 0x80000),
}

# Wire protocol constants shared with MegaPad.
MAGIC_CHIPCTRL = int.from_bytes(b"CHIPCTRL", "little")
OP_CANCEL = 1
OP_OFFER = 2
CLASS_MANAGED = 1
CLASS_TASK = 3
TASK_OP_EVAL_LISP = 0x100
TASK_OP_EXEC_CODE = 0x101
TASK_OP_PING = 0x102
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


def build_runtime_source() -> str:
    """Return the combined LM-1 assembly source (boot.s + compiled eval.lisp)."""
    boot_src = BOOT_ASM_PATH.read_text(encoding="utf-8")
    eval_src = EVAL_LISP_PATH.read_text(encoding="utf-8")
    cc = Compiler()
    cc.compile_toplevel(parse(eval_src))
    eval_asm = cc.get_output()
    return f"{boot_src}\n\n; ===== Compiled On-Chip Lisp Reader & Evaluator =====\n{eval_asm}"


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
        description="Build the bootable LM-1 Lisp runtime binary image.",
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
